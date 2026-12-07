#include "ring_process.h"
#include "ring_s3_exit.h"
#include "main.h" // 所有引脚信息更改在main.h里改宏
#include "isr.h"  // 需要 zf_common 的 int16 定义，必须放在 main.h 之后

// *************************** 例程硬件连接说明 ***************************
/*

            连接好电机、主板、驱动板、摄像头、编码器
            (请确保全部正确连接后在使用此例程，所有外设均会使用)
*/
// *************************** 例程测试说明 ***************************
/*
            本例程包含功能：
            1.初始化摄像头并采集图像进行大津法二值化
            2.初始化屏幕并显示关键信息
            3.根据偏差计算最基本的舵机打角
            4.运用最基本pid参数和pid算法使电机旋转 (pid参数在pid.c中)


            注意！注意！注意！注意！
            注意！注意！注意！注意！
            注意！注意！注意！注意！

            1.请仔细阅读main.h的所有注释，确保所有宏都和自己的硬件连接对应
            2.若屏幕显示二值化后的图像有缺陷，可能不能正常走直线，
            可以自行更改二值化算法或找光环境良好且均匀的环境测试例程（例程不提供更多的二值化算法）

*/

// **************************** 代码区域 ****************************

// 舵机动作角度中值
const float servo_motor_duty_middle = (SERVO_MOTOR_R_MAX + SERVO_MOTOR_L_MAX) / 2.f;

//float dir_kp = 0.5;      // 方向比例，原来的0.5搬到这里
//float dir_kd = 0.8;      // 方向微分，新增的
//float last_mid_err = 0;  // 上一次的偏差，Kd要用

void Init()
{

    // 初始化flash, 储存参数. 一个扇区有8页, 一页可以储存4096字节, 一个参数占4个字节, 因此一页最多只能存64个参数
    flash_init();

    // tft180_set_dir(TFT180_CROSSWISE);                                           // 需要先横屏 不然显示不下
    tft180_init();

    // mt9v03x摄像头初始化
    while (1)
    {
        if (mt9v03x_init())
            tft180_show_string(0, 16, "mt9v03x reinit.");
        else
            break;
        system_delay_ms(1000);
    }
    tft180_show_string(0, 16, "init success.");

    // 编码器初始化
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B); // 初始化编码器模块与引脚 正交解码编码器模式
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B); // 初始化编码器模块与引脚 正交解码编码器模式

    // 电机初始化
    pwm_init(MOTOR1_PWM, 17000, 0); // PWM 通道初始化频率 17KHz 占空比初始为 0
    gpio_init(MOTOR1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL); // GPIO 初始化为输出 默认上拉输出高
    pwm_init(MOTOR2_PWM, 17000, 0); // PWM 通道初始化频率 17KHz 占空比初始为 0
    gpio_init(MOTOR2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL); // GPIO 初始化为输出 默认上拉输出高

    // 舵机
    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, 0);

    // 按键扫描周期 10 ms
    key_init(10);

    // PID初始化
    My_Pid_Init();

    // 定时器0初始化，10ms可调
    pit_ms_init(PIT_CH0, 10);
}

uint8_t image[MT9V03X_H][MT9V03X_W];
short hist_gram[256];
uint8_t left_line[MT9V03X_H];
uint8_t mid_line[MT9V03X_H];
uint8_t right_line[MT9V03X_H];

// 加权前瞻：以85行为中心，取75~95行；行号越小，看得越远。
// 调前瞻只需修改中心行；半径控制参与平均的范围。
#define STEER_LOOKAHEAD_ROW 80
#define STEER_WINDOW_RADIUS 15

#if STEER_WINDOW_RADIUS < 0 || STEER_LOOKAHEAD_ROW - STEER_WINDOW_RADIUS < 0 || STEER_LOOKAHEAD_ROW + STEER_WINDOW_RADIUS >= MT9V03X_H
#error "Steering window must be inside the camera image"
#endif

// 转向参数：直道 / 弯道两套（只在普通巡线时切换；环岛、十字沿用弯道增益）
#define STEER_GAIN          0.40f  // 保留：环岛/十字等特殊状态用的单一增益
#define STEER_GAIN_STRAIGHT 0.40f  // 直道增益（小一点更平顺）
#define STEER_GAIN_CURVE    0.65f  // 弯道增益
#define STEER_KD_STRAIGHT   0.50f  // 直道 D 项：抑制直道上的高频摆动
#define STEER_KD_CURVE      0.00f  // 弯道 D 项：误差持续同向，D 会变成额外增益
#define STEER_KD_LP         0.50f  // D 项一阶低通（越小越稳、越滞后）

/* 判弯：用实测边界的二次拟合曲率，不用中线（中线可能是补出来的直线）。 */
#define STEER_CURVE_FIT_TOP     45     // 曲率拟合行带（行号小 = 更远）
#define STEER_CURVE_FIT_BOTTOM  100
#define STEER_CURVE_A_ON        0.005f // 曲率超过它 → 弯道档
#define STEER_CURVE_A_OFF       0.003f // 低于它 → 回直道档（迟滞）
/* 拟合区内单边补线行数达到它 → 直接判弯道档 */
#define STEER_SINGLE_ROWS_ON    5

/* 曲率前馈（只作用于曲率变化量）：
 * 入弯时曲率在增大 → 提前给角；弯中曲率稳定 → 前馈自动消失，不与反馈抢方向。
 * 方向反了把 SIGN 改成 -1；入弯还晚就加大 K；抖就减小 LP。 */
#define STEER_FF_ENABLE         1
#define STEER_FF_K              240.0f  // 每单位曲率变化给多少度
#define STEER_FF_MAX            8.0f    // 前馈限幅（度）
#define STEER_FF_LP             0.50f   // 前馈一阶低通
#define STEER_FF_SIGN           (-1.0f) // 方向系数
#define STEER_CONFIRM_FRAMES    5       // 退出弯道档需要连续多少帧

static float   steer_d_lp;         // D 项低通值
static float   steer_err_prev;     // 上一帧误差
static uint8_t steer_d_ok;         // 上一帧误差是否有效
static float   steer_curv_prev;    // 上一帧带符号曲率（供前馈差分）
static uint8_t steer_curv_prev_ok; // 上一帧曲率是否有效
static float   steer_ff;           // 当前前馈舵量（度）
static uint8_t steer_curve_cnt;    // 迟滞计数 0..STEER_CONFIRM_FRAMES
static uint8_t steer_curve_active; // 1 = 弯道档


// 三角权重：中心行权重11，两端权重1；只累计有效行并重新归一化。
// 双边实测和单边补线均参与；全段无效时返回0，保持上一舵机指令。
static int control_rows, control_error, fit_single;
static int get_weighted_mid_error(float *error)
{
    control_rows = 0;
    control_error = 0;
    int weighted_error = 0;
    int weight_sum = 0;
    for (int row = STEER_LOOKAHEAD_ROW - STEER_WINDOW_RADIUS;
         row <= STEER_LOOKAHEAD_ROW + STEER_WINDOW_RADIUS; ++row)
    {
        int distance = row - STEER_LOOKAHEAD_ROW;
        int weight;
        if (!img_line_valid[row]) continue;
        if (distance < 0) distance = -distance;
        weight = STEER_WINDOW_RADIUS + 1 - distance;
        ++control_rows;
        weighted_error += ((int)(MT9V03X_W / 2) - mid_line[row]) * weight;
        weight_sum += weight;
    }
    /* 单边补线统计范围与曲率拟合区一致（STEER_CURVE_FIT_TOP..BOTTOM）：
     * 两个判据看同一段路。补线说明该行有一侧边界丢了，直道上不该出现。 */
    fit_single = 0;
    for (int row = STEER_CURVE_FIT_TOP; row <= STEER_CURVE_FIT_BOTTOM && row < MT9V03X_H; ++row)
        if (img_line_valid[row] == 1) ++fit_single;
    if (weight_sum == 0) return 0;
    *error = (float)weighted_error / weight_sum;
    control_error = (int)*error;
    return 1;
}

#define IMAGE_DISPLAY_W 125
#define IMAGE_DISPLAY_H 100
// 在屏幕分辨率上合成标线，避免单像素中线被缩放采样跳过。
static uint16_t display_image[IMAGE_DISPLAY_H][IMAGE_DISPLAY_W];

/* Five-bit rows, centered on the measured camera coordinate. */
static void draw_ring_mark(s1_point_t point,const uint8_t shape[5],uint16_t color)
{
    if(!point.valid)return;
    int cx=point.x*IMAGE_DISPLAY_W/MT9V03X_W;
    int cy=point.y*IMAGE_DISPLAY_H/MT9V03X_H;
    for(int dy=0;dy<5;++dy)for(int dx=0;dx<5;++dx){
        int x=cx+dx-2,y=cy+dy-2;
        if((shape[dy] & (16u>>dx)) && x>=0 && x<IMAGE_DISPLAY_W && y>=0 && y<IMAGE_DISPLAY_H)
            display_image[y][x]=color;
    }
}

static void display_track_image(void)
{
    int valid_rows = 0, single_rows = 0;
    for (int row = 0; row < MT9V03X_H; ++row)
    {
        if (img_line_valid[row]) ++valid_rows;
        if (img_line_valid[row] == 1) ++single_rows;
    }
    for (int y = 0; y < IMAGE_DISPLAY_H; ++y)
    {
        int row = y * MT9V03X_H / IMAGE_DISPLAY_H;
        for (int x = 0; x < IMAGE_DISPLAY_W; ++x)
            display_image[y][x] = image[row][x * MT9V03X_W / IMAGE_DISPLAY_W] ?
                                  RGB565_WHITE : RGB565_BLACK;
        if (img_edge_valid[row] & 1)
            display_image[y][left_line[row] * IMAGE_DISPLAY_W / MT9V03X_W] = RGB565_BLUE;
        if (img_edge_valid[row] & 2)
            display_image[y][right_line[row] * IMAGE_DISPLAY_W / MT9V03X_W] = RGB565_BLUE;
        if (cross_draw_flags[row] & 1)
            display_image[y][cross_draw_left[row] * IMAGE_DISPLAY_W / MT9V03X_W] = RGB565_GREEN;
        if (cross_draw_flags[row] & 2)
            display_image[y][cross_draw_right[row] * IMAGE_DISPLAY_W / MT9V03X_W] = RGB565_GREEN;
        if (img_line_valid[row])
        {
            int center = mid_line[row] * IMAGE_DISPLAY_W / MT9V03X_W;
            /* 青色 = 当前真的在用"直道档"：普通巡线 + 曲率判定为直。
             * 这样颜色和实际参数完全一致，不会再出现"曲率十几却还是青色"。 */
            int straight_gear = (ring_current_state() == 0) &&
                                (cross_path_state == 0) &&
                                (!steer_curve_active);
            uint16_t color = straight_gear ? RGB565_CYAN :
                             zebra_draw_flags[row] ? RGB565_GREEN :
                             (img_line_valid[row] >= 2 ? RGB565_RED : RGB565_YELLOW);
            for (int x = center - 1; x <= center + 1; ++x)
                if (x >= 0 && x < IMAGE_DISPLAY_W) display_image[y][x] = color;
        }
    }
    // 仅显示本帧角点：候选黄色，四角确认后绿色。
    /* 右侧边缘两套行带标记（每套上下两条同色短横线）：
     *   靠外 6 像素（品红）：转向控制行 STEER_LOOKAHEAD_ROW ± STEER_WINDOW_RADIUS
     *   靠里 6 像素（黄）  ：判弯曲率拟合行 STEER_CURVE_FIT_TOP..BOTTOM */
    {
        int ctl_top = STEER_LOOKAHEAD_ROW - STEER_WINDOW_RADIUS;
        int ctl_bot = STEER_LOOKAHEAD_ROW + STEER_WINDOW_RADIUS;
        int y_ct = ctl_top * IMAGE_DISPLAY_H / MT9V03X_H;
        int y_cb = ctl_bot * IMAGE_DISPLAY_H / MT9V03X_H;
        int y_kt = STEER_CURVE_FIT_TOP    * IMAGE_DISPLAY_H / MT9V03X_H;
        int y_kb = STEER_CURVE_FIT_BOTTOM * IMAGE_DISPLAY_H / MT9V03X_H;
        for (int x = IMAGE_DISPLAY_W - 6; x < IMAGE_DISPLAY_W; ++x)
        {
            if (y_ct >= 0 && y_ct < IMAGE_DISPLAY_H) display_image[y_ct][x] = RGB565_MAGENTA;
            if (y_cb >= 0 && y_cb < IMAGE_DISPLAY_H) display_image[y_cb][x] = RGB565_MAGENTA;
        }
        for (int x = IMAGE_DISPLAY_W - 12; x < IMAGE_DISPLAY_W - 6; ++x)
        {
            if (y_kt >= 0 && y_kt < IMAGE_DISPLAY_H) display_image[y_kt][x] = RGB565_YELLOW;
            if (y_kb >= 0 && y_kb < IMAGE_DISPLAY_H) display_image[y_kb][x] = RGB565_YELLOW;
        }
    }
    for (int i = 0; i < 4; ++i)
    {
        if (!(img_cross.corner_mask & (1 << i))) continue;
        int cx = img_cross.corner_x[i] * IMAGE_DISPLAY_W / MT9V03X_W;
        int cy = img_cross.corner_y[i] * IMAGE_DISPLAY_H / MT9V03X_H;
        for (int y = cy - 2; y <= cy + 2; ++y)
            for (int x = cx - 2; x <= cx + 2; ++x)
                if (x >= 0 && x < IMAGE_DISPLAY_W && y >= 0 && y < IMAGE_DISPLAY_H)
                    display_image[y][x] = img_cross.detected ? RGB565_GREEN : RGB565_YELLOW;
    }
    // 仅标记本帧已确认的位置，不把短暂保持的状态画在旧位置。
    if (img_zebra.detected && img_zebra.candidate)
    {
        int l = img_zebra.left * IMAGE_DISPLAY_W / MT9V03X_W;
        int r = img_zebra.right * IMAGE_DISPLAY_W / MT9V03X_W;
        int t = img_zebra.top * IMAGE_DISPLAY_H / MT9V03X_H;
        int b = img_zebra.bottom * IMAGE_DISPLAY_H / MT9V03X_H;
        for (int x = l; x <= r; ++x)
            display_image[t][x] = display_image[b][x] = RGB565_GREEN;
        for (int y = t; y <= b; ++y)
            display_image[y][l] = display_image[y][r] = RGB565_GREEN;
    }
    const ring_marks_t *points=ring_frame_marks();
    static const uint8_t up[]={4,14,31,0,0},down[]={0,0,31,14,4};
    static const uint8_t diamond[]={4,10,17,10,4},plus[]={4,4,31,4,4};
    static const uint8_t box[]={31,17,17,17,31};
    /* Display the virtual boundary only; never paint into the camera frame. */
    if(points->anchor.valid && points->shoulder.valid &&
       points->shoulder.y>points->anchor.y){
        for(int row=points->anchor.y;row<=points->shoulder.y;++row){
            int x=points->anchor.x+(points->shoulder.x-points->anchor.x)*
                  (row-points->anchor.y)/(points->shoulder.y-points->anchor.y);
            if(row>=0 && row<MT9V03X_H && x>=0 && x<MT9V03X_W)
                display_image[row*IMAGE_DISPLAY_H/MT9V03X_H][x*IMAGE_DISPLAY_W/MT9V03X_W]=RGB565_GREEN;
        }
    }
    draw_ring_mark(points->candidate,box,RGB565_YELLOW);
    draw_ring_mark(points->anchor,box,RGB565_GREEN);
    draw_ring_mark(points->shoulder,plus,RGB565_BLUE);
    draw_ring_mark(points->middle,diamond,RGB565_MAGENTA);
    draw_ring_mark(points->lower,down,RGB565_GREEN);
    draw_ring_mark(points->upper,up,RGB565_CYAN);
    /* 第一行先清空，避免不同布局互相残留。 */
    tft180_show_string(0,112,"                ");
    if(ring_current_state()){
        tft180_show_string(0,112,"C:");
        tft180_show_int(16,112,control_rows,3);
        tft180_show_string(40,112," E:");
        tft180_show_int(64,112,control_error,4);
        tft180_show_string(96,112,"   ");
    }else{
        tft180_show_string(0, 112, "X:");
        tft180_show_int(16, 112, img_cross.detected, 1);
        tft180_show_string(40, 112, "P:");
        tft180_show_int(56, 112, cross_path_state, 1);
        tft180_show_string(80, 112, "M:");
        tft180_show_int(96, 112, img_cross.corner_mask, 2);
    }
    /* 第二行右侧：0 = 普通巡线；L1~L5 = 左侧环岛；R1~R5 = 右侧环岛 */
    {
        char rb[4];
        int st = (int)ring_current_state();
        rb[0] = ' '; rb[1] = ' '; rb[2] = ' '; rb[3] = 0;
        if (st == 0) rb[0] = '0';
        else
        {
            rb[0] = (ring_side_value() < 0) ? 'R' : 'L';
            rb[1] = (char)('0' + (st > 5 ? 5 : st));
        }
        tft180_show_string(104, 128, rb);
    }
    // 一次发送合成画面，避免先擦掉旧线、后叠加新线造成额外闪烁。
    tft180_show_rgb565_image(0, 0, (const uint16 *)display_image,
                            IMAGE_DISPLAY_W, IMAGE_DISPLAY_H,
                            IMAGE_DISPLAY_W, IMAGE_DISPLAY_H, 0);
    // V: 有效中线行数，S: 其中单边补偿行数（总计120行）。
    tft180_show_string(0, 128, "V:");
    tft180_show_int(16, 128, valid_rows, 3);
    tft180_show_string(56, 128, "S:");
    tft180_show_int(72, 128, single_rows, 3);
    tft180_show_string(64, 144, "Z:");
    tft180_show_int(80, 144, zebra_pass_count, 1);
    tft180_show_int(96, 144, img_zebra.detected ? 2 : img_zebra.candidate, 1);
}

#define DISPLAY_FRAME_INTERVAL 4u

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M); // 不可删除
    debug_init();                  // 调试端口初始化
    system_delay_ms(300);          // 等待主板其他外设上电完成

    Init();
    interrupt_global_enable(0);

    unsigned display_due = DISPLAY_FRAME_INTERVAL;
    while (1)
    {
        /* C15(KEY1) → 一键复位：斑马线、十字、环岛状态全部清零，舵机回中。 */
        if (key_get_state(KEY_1) != KEY_RELEASE)
        {
            key_clear_state(KEY_1);
            zebra_reset_counters();
            cross_reset_counters();
            ring_reset_all();
            enc_distance = 0.0f;
            pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(servo_motor_duty_middle));
        }

        //  mt9v03x摄像头
        if (mt9v03x_finish_flag)
        {
            /* Claim the ready buffer and its notification together. */
            uint32_t saved_mask = __get_PRIMASK();
            __disable_irq();
            const void *frame = mt9v03x_image;
            mt9v03x_finish_flag = 0;
            __set_PRIMASK(saved_mask);
            memcpy(image, frame, sizeof(uint8_t) * MT9V03X_H * MT9V03X_W);
            /* A completed buffer may have been returned to CSI during the copy. */
            if (mt9v03x_finish_flag) continue;
            // 获取直方图
            get_hist_gram((uint8_t *)image, MT9V03X_H, MT9V03X_W, hist_gram);
            unsigned char threshold = get_threshold_otsu(hist_gram);
            // 二值化处理
            binaryzation_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, threshold);
            // 边界线寻找
            auxiliary_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, threshold, left_line, mid_line, right_line);

            zebra_detect((const uint8_t *)image, MT9V03X_H, MT9V03X_W,
                         left_line, right_line);
            track_special_process((const uint8_t *)image, MT9V03X_H, MT9V03X_W,
                          left_line, mid_line, right_line,
                          STEER_LOOKAHEAD_ROW-STEER_WINDOW_RADIUS,
                          STEER_LOOKAHEAD_ROW+STEER_WINDOW_RADIUS);

            uint8_t zebra_eligible = !ring_current_state() && !cross_path_state;
            if (!zebra_eligible) img_zebra.candidate = 0;
            zebra_process((const uint8_t *)image, MT9V03X_H, MT9V03X_W,
                          left_line, mid_line, right_line);
            zebra_race_update(zebra_eligible);

            // 使用一段有效中线的加权偏差；全段无效时保持上一舵机指令。
            float mid_err;
            /* State 4 also steers from its valid island-based midline. */
            if (get_weighted_mid_error(&mid_err))
            {
                float steer_kp, steer_kd, err_d = 0.0f;
                int curv_ok = 0;
                float curv = 0.0f;
                float curv_signed = 0.0f;   /* 带符号，供前馈用 */
                int run_state_normal = (ring_current_state() == 0 && cross_path_state == 0) ? 1 : 0;
                if (run_state_normal)
                {
                    /* 普通巡线：直道 / 弯道两套参数。
                     * 判弯 = 左/右【实测边界】曲率幅值的较大值 或 单边补线行数；
                     * 前馈 = 左右带符号曲率的平均值。 */
                    {
                        int ok_l = 0, ok_r = 0, n = 0;
                        float cl = edge_curvature(left_line,  1, MT9V03X_H, MT9V03X_W,
                                                  STEER_CURVE_FIT_TOP, STEER_CURVE_FIT_BOTTOM, &ok_l);
                        float cr = edge_curvature(right_line, 2, MT9V03X_H, MT9V03X_W,
                                                  STEER_CURVE_FIT_TOP, STEER_CURVE_FIT_BOTTOM, &ok_r);
                        float al = cl < 0.0f ? -cl : cl;
                        float ar = cr < 0.0f ? -cr : cr;
                        curv_ok = (ok_l || ok_r) ? 1 : 0;
                        if (ok_l) { curv = al; curv_signed += cl; ++n; }
                        if (ok_r) { if (ar > curv) curv = ar; curv_signed += cr; ++n; }
                        if (n) curv_signed /= (float)n;
                    }
                    /* 进弯道档：曲率是主判据；曲率不可信时才退回"单边补线多"。
                     * 退出只认曲率——边线补线在出弯后还会持续一阵，用它当判据会
                     * 导致"出弯了还在按弯道档打角"。 */
                    if ((curv_ok && curv >= STEER_CURVE_A_ON) ||
                        (!curv_ok && fit_single >= STEER_SINGLE_ROWS_ON))
                    {
                        steer_curve_cnt = STEER_CONFIRM_FRAMES;
                    }
                    else if (curv_ok && curv <= STEER_CURVE_A_OFF)
                    {
                        if (steer_curve_cnt > 0) --steer_curve_cnt;
                    }
                    steer_curve_active = (steer_curve_cnt >= STEER_CONFIRM_FRAMES) ? 1 : 0;
                    steer_kp = steer_curve_active ? STEER_GAIN_CURVE : STEER_GAIN_STRAIGHT;
                    steer_kd = steer_curve_active ? STEER_KD_CURVE  : STEER_KD_STRAIGHT;
                }
                else
                {
                    /* 环岛 / 十字：沿用原来的单一增益，D 项关闭 */
                    steer_kp = STEER_GAIN;
                    steer_kd = 0.0f;
                    steer_curve_cnt = 0;
                    steer_curve_active = 0;
                }

                /* D 项：只在连续两帧误差都有效时才产生，并对差分做一次低通 */
                if (steer_d_ok)
                {
                    steer_d_lp += ((mid_err - steer_err_prev) - steer_d_lp) * STEER_KD_LP;
                    err_d = steer_d_lp;
                }
                steer_err_prev = mid_err;

                /* 曲率前馈：只在【弯度变大】时给（入弯），弯中稳定时为 0。
                 * 出弯（弯度变小）不给反向脉冲，否则会把车甩到另一侧。
                 * 用幅值比较判断"变大/变小"，左右弯都通用。 */
                float ff_duty = 0.0f;
#if STEER_FF_ENABLE
                if (run_state_normal && curv_ok && steer_curv_prev_ok)
                {
                    float mag      = (curv_signed < 0.0f) ? -curv_signed : curv_signed;
                    float mag_prev = (steer_curv_prev < 0.0f) ? -steer_curv_prev : steer_curv_prev;
                    float tgt = 0.0f;
                    if (mag > mag_prev)
                    {
                        float dir = (curv_signed < 0.0f) ? -1.0f : 1.0f;
                        tgt = STEER_FF_SIGN * dir * STEER_FF_K * (mag - mag_prev);
                        if (tgt >  STEER_FF_MAX) tgt =  STEER_FF_MAX;
                        if (tgt < -STEER_FF_MAX) tgt = -STEER_FF_MAX;
                    }
                    steer_ff += (tgt - steer_ff) * STEER_FF_LP;
                }
                else
                {
                    steer_ff += (0.0f - steer_ff) * STEER_FF_LP;   /* 不可信时回零 */
                }
                ff_duty = steer_ff;
#endif

                //舵机根据误差乘以系数打角（前馈直接叠加到舵量上）
                float tmp_duty = servo_motor_duty_middle -
                                 (mid_err * steer_kp + err_d * steer_kd) * SERVO_DIR
                                 + ff_duty;
                // 限幅
                tmp_duty = MAX(tmp_duty,MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
                tmp_duty = MIN(tmp_duty,MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
                pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(tmp_duty));
                steer_d_ok = 1;

                /* 记录本帧带符号曲率，供下一帧做差分（前馈用） */
                steer_curv_prev = curv_signed;
                steer_curv_prev_ok = (run_state_normal && curv_ok) ? 1 : 0;
            }
            else
            {
                /* 本帧没有有效中线：清掉 D 项与前馈历史，下一帧重新起算 */
                steer_d_ok = 0;
                steer_curv_prev_ok = 0;
                steer_ff = 0.0f;
            }
						//float mid_err = (MT9V03X_W/2) - mid_line[MT9V03X_H-MT9V03X_H/4];
						// 方向PD控制
						//float dir_out = dir_kp * mid_err + dir_kd * (mid_err - last_mid_err);
						//last_mid_err = mid_err;

						//float tmp_duty = servo_motor_duty_middle - dir_out * SERVO_DIR;
						
						
            if (display_due < DISPLAY_FRAME_INTERVAL) ++display_due;
            if (display_due == DISPLAY_FRAME_INTERVAL && !mt9v03x_finish_flag)
            {
                display_track_image();
                tft180_show_float(0, 144, speed_pwm, 4, 2);
                display_due = 0;
            }
        }
    }
}
