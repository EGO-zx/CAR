#include "ring_s1.h"
#include "ring_side.h"
#include <string.h>

static int absolute(int v){return v<0?-v:v;}

/* ---- 方向辅助：+1 左侧环岛（外边界在右），-1 右侧环岛（外边界在左） ---- */
#define RSIDE (g_ring_side < 0 ? -1 : 1)
static int outer_ok(const uint8_t *f,int y){return (f[y] & (RSIDE>0 ? 2 : 1))!=0;}
static int inner_ok(const uint8_t *f,int y){return (f[y] & (RSIDE>0 ? 1 : 2))!=0;}
static int is_right_side(void){return RSIDE<0;}
static int white(const uint8_t *im,int h,int w,int x,int y)
{return x>=0 && x<w && y>=0 && y<h && im[y*w+x]!=0;}
static void set_point(s1_point_t *p,int x,int y)
{p->x=(int16_t)x;p->y=(int16_t)y;p->valid=1;}

/* 同一内岛右轮廓，从下往上：x增大 -> 最大值平台 -> x减小。
 * 必须两侧都有连续趋势支持，不接受孤立尖峰、断边或单调斜线。 */
static s1_point_t arc_corner(const int16_t *edge,int h,int window)
{
    s1_point_t best={0,0,0};
    for(int y=window;y<h-window;++y){
        if(edge[y]<0)continue;
        int end=y;
        while(end+1<h && edge[end+1]==edge[y])++end;
        if(end+window>=h)break;
        int ok=1,rising=0,falling=0;
        for(int k=1;k<=window;++k){
            int above=edge[y-k],anear=edge[y-k+1];
            int below=edge[end+k],bnear=edge[end+k-1];
            if(above<0 || below<0){ok=0;break;}
            if(is_right_side()){
                /* 右环：内岛的左轮廓，极值是 x 的极小值。
                 * 向峰值 x 递减（above>=anear），过峰值后递增（below<=bnear）。 */
                if(above<anear || below<bnear ||
                   above-anear>S1_ARC_MAX_STEP || below-bnear>S1_ARC_MAX_STEP){ok=0;break;}
                if(anear<above)++falling;
                if(bnear<below)++rising;
            }else{
                /* 左环：内岛的右轮廓，极值是 x 的极大值。 */
                if(above>anear || below>bnear ||
                   anear-above>S1_ARC_MAX_STEP || bnear-below>S1_ARC_MAX_STEP){ok=0;break;}
                if(anear>above)++falling;
                if(bnear>below)++rising;
            }
        }
        if(ok && rising>=2 && falling>=2){
            int r1,r2,better;
            if(is_right_side()){ r1=edge[y-window]-edge[y]; r2=edge[end+window]-edge[y]; better=(!best.valid || edge[y]<best.x); }
            else               { r1=edge[y]-edge[y-window]; r2=edge[y]-edge[end+window]; better=(!best.valid || edge[y]>best.x); }
            if(r1>=S1_ARC_RISE && r2>=S1_ARC_RISE && better)set_point(&best,edge[y],(y+end)/2);
        }
        y=end;
    }
    return best;
}

/* 借鉴十字：从白色参考横线纵扫黑边，再判断横向转折和纵向边界。
 * 左侧下角：左侧轮廓连续，右侧向下退；角下左黑右白。
 * 左侧上角：左侧轮廓连续，右侧向上退；角上左黑右白。
 */
static s1_point_t corner(const uint8_t *im,int h,int w,int ref,int upper,
                          int xmin,int xmax)
{
    int16_t edge[256];
    s1_point_t p={0,0,0};
    int best=-1;
    for(int x=0;x<w;++x){
        edge[x]=-1;
        if(!white(im,h,w,x,ref))continue;
        for(int y=ref+(upper?-1:1);y>0 && y<h-1;y+=upper?-1:1)
            if(!white(im,h,w,x,y) && !white(im,h,w,x,y+(upper?-1:1)))
            {edge[x]=(int16_t)y;break;}
    }
    if(xmin<6)xmin=6;
    if(xmax>w-7)xmax=w-7;
    /* 候选遍历方向也镜像：同样分数时，左环取最小 x，右环取最大 x，
     * 保证镜像图上的结果严格镜像。 */
    int xstep = is_right_side() ? -1 : 1;
    for(int x = (is_right_side() ? xmax : xmin);
        is_right_side() ? (x>=xmin) : (x<=xmax); x+=xstep){
        int y=edge[x],outer=0,retreat=0,arm=0,polarity=0;
        if(y<4 || y>=h-4)continue;
        for(int k=1;k<=6;++k){
            int a=edge[x-k],b=edge[x+k];
            int out_side = is_right_side() ? b : a;
            int in_side  = is_right_side() ? a : b;
            if(out_side>=0 && absolute(out_side-y)<=2+k)++outer;
            if(k>=3 && (in_side<0 || (upper?y-in_side:in_side-y)>=5))++retreat;
            int yy=y+(upper?-k:k);
            /* 横臂：确认这里是"竖直边界"。左环看"左黑右白"，
             * 右环看"左白右黑"，否则右环的 arm 恒为 0，角点永远不合格。 */
            for(int dx=-3;dx<=3;++dx){
                if(yy<0 || yy>=h)continue;
                int black_left = !white(im,h,w,x+dx-1,yy) && white(im,h,w,x+dx+1,yy);
                int black_right=  white(im,h,w,x+dx-1,yy) && !white(im,h,w,x+dx+1,yy);
                if(is_right_side()?black_right:black_left){++arm;break;}
            }
        }
        /* 在角点黑区一侧取小块检查，不只依赖单像素。
         * 下角上白下黑；上角上黑下白。 */
        int dx0 = is_right_side() ? 1 : -3, dx1 = is_right_side() ? 3 : -1;
        for(int dx=dx0;dx<=dx1;++dx)for(int dy=1;dy<=3;++dy){
            int above=white(im,h,w,x+dx,y-dy),below=white(im,h,w,x+dx,y+dy);
            if(upper?(!above && below):(above && !below))++polarity;
        }
        if(outer<4 || retreat<3 || arm<3 || polarity<6)continue;
        int score=outer+retreat+arm+polarity;
        if(score>best){best=score;set_point(&p,x,y);}
    }
    return p;
}

s1_point_t ring_find_upper(const uint8_t *image,int rows,int cols,
                           int reference_row,int xmin,int xmax)
{
    s1_point_t missing={0,0,0};
    if(!image || rows<8 || rows>256 || cols<16 || cols>256 ||
       reference_row<1 || reference_row>=rows)return missing;
    return corner(image,rows,cols,reference_row,1,xmin,xmax);
}

static s1_point_t find_middle(const uint8_t *im,int h,int w,int ref,int *top_out,int entry_search)
{
    /* 从下方白区逐列向上找白-黑-白，同一连续黑段组构成内岛候选。
     * 允许黑块贴左画框；拒绝触顶未重新进入白区的背景。
     * 邻列黑段必须重叠，且上下轮廓变化<=6像素。 */
    int count=0,prevtop=-1,prevbottom=-1,extent=0,bestextent=0;
    int rightmost=-1,island_top=0;
    int16_t working_edge[256],island_edge[256];
    for(int y=0;y<h;++y)working_edge[y]=island_edge[y]=-1;
    int x_begin = is_right_side() ? (w-w*3/4) : 2;
    int x_end   = is_right_side() ? (w-2) : (w*3/4);
    /* 扫描方向也要镜像：左环从左往右扫，内岛尖端在序列末尾自然结束；
     * 右环从右往左扫，否则内岛与右边框相连时序列会一直延伸到边框，
     * 选中的列不是内岛左轮廓，arc_corner 找不到极值。 */
    int step = is_right_side() ? -1 : 1;
    for(int x = (is_right_side() ? (x_end-1) : x_begin);
        is_right_side() ? (x>=x_begin) : (x<x_end); x+=step){
        int bottom=-1,top=-1;
        if(white(im,h,w,x,ref)){
            int y=ref-1;
            while(y>1 && white(im,h,w,x,y))--y;
            if(y>1){bottom=y;while(y>1 && !white(im,h,w,x,y))--y; if(y>1)top=y+1;}
        }
        if(top<0 || bottom-top+1<3 || !white(im,h,w,x,top-2)){
            count=extent=0;prevtop=prevbottom=-1;continue;
        }
        if(!count || top>prevbottom || bottom<prevtop || absolute(top-prevtop)>6 || absolute(bottom-prevbottom)>6){
            count=extent=0;
            for(int y=0;y<h;++y)working_edge[y]=-1;
        }
        ++count;extent+=bottom-top+1;prevtop=top;prevbottom=bottom;
        for(int y=top;y<=bottom;++y)working_edge[y]=(int16_t)x;
        if(count>=6 && extent>bestextent){
            bestextent=extent;rightmost=x;island_top=top;
            memcpy(island_edge,working_edge,(unsigned)h*sizeof(island_edge[0]));
        }
    }
    if(rightmost<0){s1_point_t none={0,0,0};return none;}
    *top_out=island_top;
    s1_point_t point=arc_corner(island_edge,h,S1_ARC_WINDOW);
    /* A distant arc may span only a few rows. Still require two measured
     * steps and a two-pixel retreat on each side of the same peak. */
    if(entry_search && !point.valid)point=arc_corner(island_edge,h,2);
    return point;
}

void ring_s1_detect(const uint8_t *im,int h,int w,const uint8_t *left,
                    const uint8_t *right,const uint8_t *flags,s1_result_t *o)
{
    if(!o)return;
    memset(o,0,sizeof(*o));o->lower_missing=1;
    if(!im || !left || !right || !flags || h<=S1_LAST_ROW || h>256 || w<32 || w>256)return;

    /* 预识别：外侧边界允许少量短缺口，但整体拟合必须接近直线；内侧必须有大段开口。 */
    const uint8_t *outer = (RSIDE>0) ? right : left;
    int n=0,sy=0,sx=0,syy=0,syx=0,run=0,bestlen=0,start=0,beststart=0;
    int previous=-1,gap=0;
    for(int y=S1_FIRST_ROW;y<=S1_LAST_ROW;++y){
        if(outer_ok(flags,y)){
            if(previous>=0 && absolute(outer[y]-outer[previous])>S1_RIGHT_STEP*(y-previous))return;
            previous=y;
            gap=0;
            ++n;sy+=y;sx+=outer[y];syy+=y*y;syx+=y*outer[y];
        }else if(++gap>2)return;
        if(!inner_ok(flags,y)){
            if(!run)start=y;
            if(++run>bestlen){bestlen=run;beststart=start;}
        }else run=0;
    }
    if(n<S1_MIN_OUTER_ROWS || bestlen<S1_LOST_ROWS)return;
    if(!outer_ok(flags,S1_REF_ROW_A) && !outer_ok(flags,S1_REF_ROW_B))return;
    int denominator=n*syy-sy*sy;
    int slope=(n*syx-sy*sx)*256/denominator,origin=(sx*256-slope*sy)/n;
    for(int y=S1_FIRST_ROW;y<=S1_LAST_ROW;++y)
        if(outer_ok(flags,y) && absolute(outer[y]*256-origin-slope*y)>S1_LINE_RESIDUAL*256)return;
    o->preidentified=1;
    int ref=beststart+bestlen/2;
    if(is_right_side())o->lower=corner(im,h,w,ref,0,w-1-w*3/4,w-7);
    else o->lower=corner(im,h,w,ref,0,6,w*3/4);
    o->lower_missing=!o->lower.valid;

    int island_top=0;
    o->middle=find_middle(im,h,w,ref,&island_top,1);
    if(!o->middle.valid)return;
    int rightmost=o->middle.x;
    /* 在内岛最右端上方白区找上角，横向只允许靠近中点。 */
    int upper_ref=island_top-2;
    if(upper_ref>1)o->upper=corner(im,h,w,upper_ref,1,
        rightmost-S1_UPPER_X_RANGE,rightmost+S1_UPPER_X_RANGE);
    /* Enforce order only when an upper corner is measured this frame. */
    if(o->upper.valid && o->middle.y<=o->upper.y){o->middle.valid=0;return;}
    if(!o->lower.valid || o->middle.y>=o->lower.y)return;
    o->confirmed=1;
}

void ring_s1_state_reset(s1_state_t *state)
{
    if(state)memset(state,0,sizeof(*state));
}

static int point_in_frame(s1_point_t p,int h,int w)
{
    return p.valid && p.x>=0 && p.x<w && p.y>=0 && p.y<h;
}

int ring_s1_enter(s1_state_t *state,int h,int w,const s1_result_t *entry)
{
    if(!state || state->state || !entry || !entry->confirmed ||
       h<=S1_LAST_ROW || h>256 || w<32 || w>256 ||
       !point_in_frame(entry->lower,h,w) || !point_in_frame(entry->middle,h,w) ||
       (entry->upper.valid && (!point_in_frame(entry->upper,h,w) ||
        entry->middle.y<=entry->upper.y)) ||
       entry->middle.y>=entry->lower.y)return 0;
    state->rows=(uint16_t)h;state->cols=(uint16_t)w;
    state->upper_tracking=entry->upper.valid && entry->middle.y>=h-S2_BOTTOM_MARGIN;
    state->last_lower=entry->lower;state->last_upper=entry->upper;
    state->state=1;
    return 1;
}

/* 不依赖内岛/中点提供上点参考行，围绕上一帧位置关联同一上角。
 * 下点只搜索原位置附近。 */
static s1_point_t track_corner(const uint8_t *im,int h,int w,
                               s1_point_t previous,int upper)
{
    s1_point_t best={0,0,0};
    if(!previous.valid)return best;
    int distance=32767;
    int first,last,xmin,xmax;
    {
        first=previous.y-S2_TRACK_RANGE;
        last=previous.y+S2_TRACK_RANGE+2;
        if(first<1)first=1;
        if(last>h-2)last=h-2;
        xmin=previous.x-S2_TRACK_RANGE;xmax=previous.x+S2_TRACK_RANGE;
    }
    for(int ref=first;ref<=last;ref+=2){
        s1_point_t p=corner(im,h,w,ref,upper,xmin,xmax);
        if(!p.valid)continue;
        int dx=absolute(p.x-previous.x),dy=absolute(p.y-previous.y);
        if(dx>S2_TRACK_RANGE || dy>S2_TRACK_RANGE || (!upper && p.y<previous.y-2))continue;
        if(dx+dy<distance){best=p;distance=dx+dy;}
    }
    return best;
}

uint8_t ring_s1_update(s1_state_t *state,const uint8_t *im,
                        int h,int w,s1_result_t *o)
{
    if(o)memset(o,0,sizeof(*o));
    if(!state)return 0;
    if(state->state!=1 && state->state!=2)return state->state;
    if(!o || !im || h!=state->rows || w!=state->cols ||
       h<=S1_LAST_ROW || h>256 || w<32 || w>256){
        return state->state;
    }
    if(state->state==2){
        o->upper=track_corner(im,h,w,state->last_upper,1);
        if(o->upper.valid)state->last_upper=o->upper;
        return state->state;
    }
    o->lower=track_corner(im,h,w,state->last_lower,0);
    o->lower_missing=!o->lower.valid;
    /* 从画面底部白区向上找内岛，避免沿用入口参考行漏掉下移的中点。 */
    int island_top=0;
    o->middle=find_middle(im,h,w,h-2,&island_top,0);
    if(!state->upper_tracking){
        /* 交接前仍使用原状态1方法：中点限制上点横向搜索范围。 */
        int upper_ref=island_top-2;
        if(o->middle.valid && upper_ref>1)
            o->upper=corner(im,h,w,upper_ref,1,
                o->middle.x-S1_UPPER_X_RANGE,o->middle.x+S1_UPPER_X_RANGE);
        if(!o->upper.valid)
            o->upper=track_corner(im,h,w,state->last_upper,1);
        if(o->middle.valid && o->upper.valid && o->upper.y<o->middle.y &&
           o->middle.y>=h-S2_BOTTOM_MARGIN){
            state->upper_tracking=1;
            state->last_upper=o->upper;
        }
    }else{
        /* 已交接后，中点消失不再阻断上点搜索；只使用真实检出的新位置。 */
        o->upper=track_corner(im,h,w,state->last_upper,1);
    }
    /* With no measured upper, preserve the original middle detection. */
    if(o->upper.valid && o->middle.y<=o->upper.y)o->middle.valid=0;
    o->confirmed=o->lower.valid && o->middle.valid && o->upper.valid &&
                 o->upper.y<o->middle.y && o->middle.y<o->lower.y;
    if(o->lower.valid)state->last_lower=o->lower;
    if(o->upper.valid)state->last_upper=o->upper;
    return state->state;
}

void ring_s1_apply(int h,int w,const uint8_t *left,const uint8_t *right,
                   const uint8_t *flags,const uint16_t *track_width,uint8_t *mid,uint8_t *valid)
{
    if(!valid || h<1 || h>256)return;
    memset(valid,0,(unsigned)h);
    if(!left || !right || !flags || !track_width || !mid || w<1 || w>256)return;
    for(int y=0;y<h;++y){
        int width=track_width[y],r=right[y],l=left[y],m;
        if(width<S1_MIN_WIDTH || width>w*2)continue;
        /* 按环岛方向优先外侧边界补线，缺了用另一侧：
         *   左环：右边界 − 半宽，缺则 左边界 + 半宽
         *   右环：左边界 + 半宽，缺则 右边界 − 半宽 */
        if(RSIDE>0){
            if((flags[y]&2) && r<w)      m=r-width/2;
            else if((flags[y]&1) && l<w) m=l+width/2;
            else continue;
        }else{
            if((flags[y]&1) && l<w)      m=l+width/2;
            else if((flags[y]&2) && r<w) m=r-width/2;
            else continue;
        }
        if(m<0)m=0;
        if(m>=w)m=w-1;
        mid[y]=(uint8_t)m;valid[y]=4;
    }
}
