#include <stdio.h>
#include "ring_process.h"
/* 红砖检测仍在调试，暂时关闭。
#include "brick_detect.h"
static brick_mark_t brick_mark;
*/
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
volatile float motor_diff_steer;

//float dir_kp = 0.5;      // 方向比例，原来的0.5搬到这里
//float dir_kd = 0.8;      // 方向微分，新增的
//float last_mid_err = 0;  // 上一次的偏差，Kd要用

typedef struct {
    char label;
    int row, fit_top, fit_bottom;
    float target, pwm_limit, diff_limit, curve_p, curve_d, ring_p, ff_max;
} drive_profile_t;

static const drive_profile_t profiles[] = {
    //     row   fit     target   PWM    diff   curve P/D   ring P  FF
    {'L',  75,  75,100,   220,   2600,  0.02f, 0.40f,0.50f, 0.35f, 2.0f},
    {'M',  75,  70, 95,   240,   2800,  0.04f, 0.45f,0.50f, 0.45f, 2.0f},
    {'H',  72,  67, 92,   260,   3000,  0.04f, 0.50f,0.60f, 0.45f, 3.0f}
};
static const drive_profile_t *gear;
volatile float motor_diff_limit;
volatile uint8_t straight_boost_ticks;
static void select_gear(const drive_profile_t *next);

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
    select_gear(&profiles[1]); // Power on in M (240)
    My_Pid_Init();

    // 定时器0初始化，10ms可调
    gpio_init(C27, GPI, GPIO_HIGH, GPI_PULL_UP);
    pit_ms_init(PIT_CH0, 10);
}

uint8_t image[MT9V03X_H][MT9V03X_W];
short hist_gram[256];
uint8_t left_line[MT9V03X_H];
uint8_t mid_line[MT9V03X_H];
uint8_t right_line[MT9V03X_H];

// 加权前瞻：以85行为中心，取75~95行；行号越小，看得越远。
// 调前瞻只需修改中心行；半径控制参与平均的范围。
// 1 盲盒赛，0 资格赛（第二次斑马线后停车）
#define BLIND_BOX_ENABLE 1
#define BLIND_BOX_STOP_DISTANCE 0u  // 进入状态3后追加的两轮平均编码器计数，0 立即制动

#define STEER_WINDOW_RADIUS 15


#define STEER_GAIN_STRAIGHT   0.30f   // 直道增益
#define STEER_CURVE_A_ON      0.0035f  // 曲率超过它 → 弯道档

/* ===== 基本不用动 ===== */
#define STEER_FF_CURV_SCALE    62.5f   // 曲率×它归一化，1.0 = 给满 FF_MAX
#define STEER_KD_STRAIGHT      0.50f   // 直道 D 项，抑制高频摆动
#define STEER_KD_LP            0.50f   // D 项一阶低通
#define STEER_CURVE_A_OFF      0.0016f // 低于它回直道档（= 0.4×A_ON）
#define STEER_FF_LP            0.70f   // 前馈一阶低通
#define STEER_FF_SIGN          (-1.0f) // 前馈方向
#define STEER_FB_JUMP          10.0f   // 反馈单帧最大变化（削尖峰）

static float   steer_d_lp;         // D 项低通值
static float   steer_err_prev;     // 上一帧误差
static uint8_t steer_d_ok;         // 上一帧误差是否有效
static float   steer_ff;           // 当前前馈舵量（度）
static int8_t steer_ff_side, steer_ff_pending;
static uint8_t steer_ff_count, steer_ff_handed_off;

/* feedback 和 target 都使用舵机角度坐标，便于直接比较方向。 */
static float steer_entry_assist(int enabled, int fit_ok, float magnitude,
                               float target, float feedback)
{
    if (!enabled || gear->ff_max <= 0.0f)
    {
        steer_ff_side = steer_ff_pending = 0;
        steer_ff_count = steer_ff_handed_off = 0;
        return steer_ff = 0.0f;
    }

    int side = target > 0.0f ? 1 : -1;
    int active = fit_ok && magnitude >= STEER_CURVE_A_ON;
    if (steer_ff_side && fit_ok &&
        (magnitude <= STEER_CURVE_A_OFF || (active && side != steer_ff_side)))
    {
        int candidate = active ? side : 0;
        if (candidate != steer_ff_pending)
        {
            steer_ff_pending = candidate;
            steer_ff_count = 0;
        }
        /* S 弯少等一帧，确认直道仍需要三帧。 */
        if (++steer_ff_count >= (candidate == 0 ? 3 : 2))
        {
            steer_ff_side = candidate;
            steer_ff_count = steer_ff_handed_off = 0;
            steer_ff = 0.0f;
        }
    }
    else
        steer_ff_count = 0;

    if (!steer_ff_side && active)
        steer_ff_side = side;

    float remaining = 0.0f;
    if (active && side == steer_ff_side && !steer_ff_handed_off)
    {
        float covered = MAX(0.0f, feedback * side);
        remaining = target * side - covered;
        if (remaining <= 0.0f)
        {
            steer_ff_handed_off = 1;
            return steer_ff = 0.0f;
        }
    }
    if (active && side != steer_ff_side)
        return steer_ff = 0.0f;

    /* 建立辅助时滤波，反馈接手时立即扣掉已提供的角度。 */
    steer_ff += (remaining * steer_ff_side - steer_ff) * STEER_FF_LP;
    if (active && steer_ff * side > remaining)
        steer_ff = remaining * side;
    return steer_ff;
}
static uint8_t steer_curve_now;    // 1 = 当前弯道档（带迟滞，供参数切换与着色）
static float   steer_fb_last;      // 上一帧反馈舵量（限速用）
static uint8_t steer_fb_ok;        // 上一帧反馈舵量是否有效
static void select_gear(const drive_profile_t *next)
{
    if (gear == next) return;
    if (next->row < STEER_WINDOW_RADIUS || next->row + STEER_WINDOW_RADIUS >= MT9V03X_H)
        return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    straight_boost_ticks = 0;
    gear = next;
    speed_target = next->target;
    speed_OUTMAX = speed_pid_l.outmax = speed_pid_r.outmax = next->pwm_limit;
    motor_diff_limit = next->diff_limit;
    __set_PRIMASK(mask);
    // Do not differentiate errors from two different lookahead windows.
    steer_d_ok = 0;
    steer_entry_assist(0, 0, 0.0f, 0.0f, 0.0f);
}

static void poll_gear_keys(void)
{
    static const key_index_enum keys[] = {KEY_4, KEY_3, KEY_2}; // C12, C13, C14
    for (unsigned i = 0; i < 3; ++i) {
        if (key_get_state(keys[i]) != KEY_RELEASE) {
            key_clear_state(keys[i]);
            select_gear(&profiles[i]);
        }
    }
}



// 三角权重：中心行权重11，两端权重1；只累计有效行并重新归一化。
// 双边实测和单边补线均参与；全段无效时返回0，保持上一舵机指令。
static int control_rows, control_error;
static int get_weighted_mid_error(float *error)
{
    control_rows = 0;
    control_error = 0;
    int weighted_error = 0;
    int weight_sum = 0;
    for (int row = gear->row - STEER_WINDOW_RADIUS;
         row <= gear->row + STEER_WINDOW_RADIUS; ++row)
    {
        int distance = row - gear->row;
        int weight;
        if (!img_line_valid[row]) continue;
        if (distance < 0) distance = -distance;
        weight = STEER_WINDOW_RADIUS + 1 - distance;
        ++control_rows;
        weighted_error += ((int)(MT9V03X_W / 2) - mid_line[row]) * weight;
        weight_sum += weight;
    }
    /* A shallow exit can put the entire normal offset below the window.
     * Tag 4 in S4 identifies the measured-edge phase, not the locked line. */
    if (weight_sum == 0 && ring_current_state() == 4)
    {
        for (int row = gear->row + STEER_WINDOW_RADIUS + 1;
             row < MT9V03X_H; ++row)
        {
            if (img_line_valid[row] != 4) continue;
            int weight = MT9V03X_H - row;
            weighted_error += ((int)(MT9V03X_W / 2) - mid_line[row]) * weight;
            weight_sum += weight;
            ++control_rows;
        }
    }
    if (weight_sum == 0) return 0;
    *error = (float)weighted_error / weight_sum;
    control_error = (int)*error;
    return 1;
}

#define IMAGE_DISPLAY_W 125
#define IMAGE_DISPLAY_H 96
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
            /* 青色 = 判为直道（曲率低于门限且不在环岛/十字），弯道为红/黄 */
            int straight_gear = (ring_current_state() == 0) &&
                                (cross_path_state == 0) &&
                                (!steer_curve_now);
            uint16_t color = straight_gear ? RGB565_CYAN :
                             zebra_draw_flags[row] ? RGB565_GREEN :
                             (img_line_valid[row] >= 2 ? RGB565_RED : RGB565_YELLOW);
            for (int x = center - 1; x <= center + 1; ++x)
                if (x >= 0 && x < IMAGE_DISPLAY_W) display_image[y][x] = color;
        }
    }
    // 仅显示本帧角点：候选黄色，四角确认后绿色。
    /* 右侧边缘两套行带标记（每套上下两条同色短横线）：
     *   靠外 6 像素（品红）：转向控制行 gear->row ± STEER_WINDOW_RADIUS
     *   靠里 6 像素（黄）  ：判弯曲率拟合行 gear->fit_top..gear->fit_bottom */
    {
        int ctl_top = gear->row - STEER_WINDOW_RADIUS;
        int ctl_bot = gear->row + STEER_WINDOW_RADIUS;
        int y_ct = ctl_top * IMAGE_DISPLAY_H / MT9V03X_H;
        int y_cb = ctl_bot * IMAGE_DISPLAY_H / MT9V03X_H;
        int y_kt = gear->fit_top    * IMAGE_DISPLAY_H / MT9V03X_H;
        int y_kb = gear->fit_bottom * IMAGE_DISPLAY_H / MT9V03X_H;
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
    /* 红砖检测仍在调试，暂时关闭画框。
    if (brick_mark.level)
    {
        int l = brick_mark.left * IMAGE_DISPLAY_W / MT9V03X_W;
        int r = brick_mark.right * IMAGE_DISPLAY_W / MT9V03X_W;
        int t = brick_mark.top * IMAGE_DISPLAY_H / MT9V03X_H;
        int b = brick_mark.bottom * IMAGE_DISPLAY_H / MT9V03X_H;
        uint16_t color = brick_mark.level == 2 ? RGB565_MAGENTA : RGB565_YELLOW;
        for (int x = l; x <= r; ++x)
            display_image[t][x] = display_image[b][x] = color;
        for (int y = t; y <= b; ++y)
            display_image[y][l] = display_image[y][r] = color;
    }
    */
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
    tft180_show_string(0,96,"              ");
    if(ring_current_state()){
        tft180_show_string(0,96,"C:");
        tft180_show_int(16,96,control_rows,3);
        tft180_show_string(40,96," E:");
        tft180_show_int(64,96,control_error,4);
    }else{
        tft180_show_string(0, 96, "X:");
        if(cross_entry_guard()) tft180_show_string(16,96,"?");
        else tft180_show_int(16, 96, img_cross.detected, 1);
        tft180_show_string(40, 96, "P:");
        tft180_show_int(56, 96, cross_path_state, 1);
        tft180_show_string(72, 96, "M:");
        tft180_show_int(88, 96, img_cross.corner_mask, 2);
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
        tft180_show_string(104, 112, rb);
    }
    // 一次发送合成画面，避免先擦掉旧线、后叠加新线造成额外闪烁。
    tft180_show_rgb565_image(0, 0, (const uint16 *)display_image,
                            IMAGE_DISPLAY_W, IMAGE_DISPLAY_H,
                            IMAGE_DISPLAY_W, IMAGE_DISPLAY_H, 0);
    // V: 有效中线行数，S: 其中单边补偿行数（总计120行）。
    {
        char line[17];
        uint32 pwm, sample;
        int left, right, target;
        uint8_t boost_mode;
        do {
            sample = motor_sample_id;
            left = encoder_data_1;
            right = encoder_data_2;
            target = motor_target_display;
            boost_mode = boost_mode_display;
            pwm = motor_pwm_snapshot;
        } while (sample != motor_sample_id);
        snprintf(line, sizeof line, "V%3d S%3d Z%d%d", (int)valid_rows, (int)single_rows,
                 (int)zebra_pass_count, img_zebra.detected ? 2 : (int)img_zebra.candidate);
        tft180_show_string(0, 112, line);
        char mode[3] = {gear->label, boost_mode ? 'X' : 'N', 0};
        tft180_show_string(112, 96, mode);
        snprintf(line, sizeof line, "L%4d R%4d T%3d", left, right, target);
        tft180_show_string(0, 128, line);
        /* Lowercase wheel labels indicate reverse braking. M is the forward PI limit. */
        snprintf(line, sizeof line, (pwm >> 31) ? "l%4u r%4uM%4u" : "L%4u R%4uM%4u",
                 (unsigned)((pwm >> 16) & 0x7fffu), (unsigned)(pwm & 0xffffu),
                 (unsigned)speed_pid_l.outmax);
        tft180_show_string(0, 144, line);
    }
}

#define DISPLAY_FRAME_INTERVAL 4u

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M); // 不可删除
    debug_init();                  // 调试端口初始化
    system_delay_ms(300);          // 等待主板其他外设上电完成

    blind_box_config(BLIND_BOX_ENABLE, BLIND_BOX_STOP_DISTANCE);
    Init();
    interrupt_global_enable(0);

    unsigned display_due = DISPLAY_FRAME_INTERVAL;
    while (1)
    {
        /* C15(KEY1) → 一键复位：斑马线、十字、环岛状态全部清零，舵机回中。 */
        if (key_get_state(KEY_1) != KEY_RELEASE)
        {
            key_clear_state(KEY_1);
            straight_boost_ticks = 0;
            zebra_reset_counters();
            cross_reset_counters();
            ring_reset_all();
            steer_entry_assist(0, 0, 0.0f, 0.0f, 0.0f);
            enc_distance = 0.0f;
            pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(servo_motor_duty_middle));
            motor_diff_steer = 0.0f;
        }

        else poll_gear_keys();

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
                          gear->row-STEER_WINDOW_RADIUS,
                          gear->row+STEER_WINDOW_RADIUS);

            uint8_t zebra_eligible = !ring_current_state() && !cross_path_state;
            /* 红砖检测仍在调试，暂时关闭每帧调用。
            brick_mark = brick_detect((const uint8_t *)image, MT9V03X_H, MT9V03X_W,
                                      left_line, right_line, img_edge_valid,
                                      zebra_eligible && !img_zebra.candidate);
            */
            if (!zebra_eligible) img_zebra.candidate = 0;
            zebra_process((const uint8_t *)image, MT9V03X_H, MT9V03X_W,
                          left_line, mid_line, right_line);
            zebra_race_update(zebra_eligible);

            // 使用一段有效中线的加权偏差；全段无效时保持上一舵机指令。
            float mid_err;
            /* State 4 also steers from its valid island-based midline. */
            if (get_weighted_mid_error(&mid_err))
            {
                int curv_ok = 0;
                float curv_signed = 0.0f;   /* 左右带符号曲率的平均值 */
                float curv_mag = 0.0f;      /* 幅值：判弯 + 屏幕着色 */
                /* 十字不做特殊处理：十字前后往往紧接弯道，判弯/前馈照常工作。
                 * 只有环岛保留独特处理（它自己的补线 + 单一增益，前馈关闭）。 */
                int curv_enabled = (ring_current_state() == 0) ? 1 : 0;

                /* 曲率只来自实测边界 */
                if (curv_enabled)
                {
                    int ok_l = 0, ok_r = 0, n = 0;
                    float cl = edge_curvature(left_line,  1, MT9V03X_H, MT9V03X_W,
                                              gear->fit_top, gear->fit_bottom, &ok_l);
                    float cr = edge_curvature(right_line, 2, MT9V03X_H, MT9V03X_W,
                                              gear->fit_top, gear->fit_bottom, &ok_r);
                    curv_ok = (ok_l || ok_r) ? 1 : 0;
                    if (ok_l) { curv_signed += cl; ++n; }
                    if (ok_r) { curv_signed += cr; ++n; }
                    if (n) curv_signed /= (float)n;
                    curv_mag = (curv_signed < 0.0f) ? -curv_signed : curv_signed;
                    /* 带迟滞的弯道判定：超过 A_ON 进弯道档，低于 A_OFF 回直道档；
                     * 曲率不可信的帧不改变档位（避免边界丢失时误切）。 */
                    if (curv_ok)
                    {
                        if (!steer_curve_now)
                        {
                            if (curv_mag >= STEER_CURVE_A_ON) steer_curve_now = 1;
                        }
                        else
                        {
                            if (curv_mag <= STEER_CURVE_A_OFF) steer_curve_now = 0;
                        }
                    }
                }
                else
                {
                    steer_curve_now = 0;
                }

                /* D 项：只在连续两帧误差都有效时才产生，并对差分做一次低通 */
                float err_d = 0.0f;
                if (steer_d_ok)
                {
                    steer_d_lp += ((mid_err - steer_err_prev) - steer_d_lp) * STEER_KD_LP;
                    err_d = steer_d_lp;
                }
                steer_err_prev = mid_err;

                /* 参数选择：直道/弯道两套；只有十字用 SPECIAL 且关 D */
                float steer_kp, steer_kd;
                if (curv_enabled)
                {
                    steer_kp = steer_curve_now ? gear->curve_p : STEER_GAIN_STRAIGHT;
                    steer_kd = steer_curve_now ? gear->curve_d    : STEER_KD_STRAIGHT;
                }
                else
                {
                    steer_kp = gear->ring_p;
                    steer_kd = 0.5f;
                }

                /* 反馈部分只削"异常跳变"：正常入弯每帧 4~6 不受影响，
                 * 单帧毛刺（跳十几）被截到 8。前馈走另一条路，不参与限速。 */
                {
                    float fb = mid_err * steer_kp + err_d * steer_kd;
                    if (!steer_fb_ok)
                    {
                        steer_fb_last = fb;
                        steer_fb_ok = 1;
                    }
                    else
                    {
                        float d = fb - steer_fb_last;
                        if (d >  STEER_FB_JUMP) d =  STEER_FB_JUMP;
                        if (d < -STEER_FB_JUMP) d = -STEER_FB_JUMP;
                        steer_fb_last += d;
                    }
                }

                float feedback = -steer_fb_last * SERVO_DIR;
                float curvature = MAX(-1.0f, MIN(1.0f, curv_signed * STEER_FF_CURV_SCALE));
                float target = STEER_FF_SIGN * gear->ff_max * curvature;
                float assist = steer_entry_assist(curv_enabled, curv_ok, curv_mag,
                                                  target, feedback);
                float tmp_duty = servo_motor_duty_middle + feedback + assist;
                // 限幅
                tmp_duty = MAX(tmp_duty,MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
                tmp_duty = MIN(tmp_duty,MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
                pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(tmp_duty));
                motor_diff_steer = (servo_motor_duty_middle - tmp_duty) * SERVO_DIR;
                steer_d_ok = 1;
                // Refresh for five 10 ms ticks only with a valid straight frame.
                straight_boost_ticks = (curv_ok && !steer_curve_now &&
                    !ring_current_state() && !cross_path_state && !cross_entry_guard() &&
                    !img_zebra.candidate && !img_zebra.detected) ? 5u : 0u;
            }
            else
            {
                /* 本帧没有有效中线：清掉全部历史，下一帧重新起算 */
                steer_d_ok = 0;
                straight_boost_ticks = 0;
                steer_fb_ok = 0;
                steer_ff = 0.0f;
                steer_ff_count = 0;
                motor_diff_steer = 0.0f;
                steer_curve_now = 0;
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
                display_due = 0;
            }
        }
    }
}
