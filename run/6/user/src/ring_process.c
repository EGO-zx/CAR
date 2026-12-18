#include "ring_process.h"
#include "ring_side.h"

/* 0 未确定，+1 左环，-1 右环。仅确认入口后锁定方向。 */
int8_t g_ring_side = 0;
int8_t ring_side_value(void) { return g_ring_side; }

#include "img_process.h"
#include "ring_s3.h"
#include "ring_s4.h"
#include <string.h>

/* Slanted junction: each near lip may appear at a different image row. */
#define CROSS_OPEN_ROWS     5   /* consecutive rows beyond the lip */
#define CROSS_OPEN_STEP    12   /* outward displacement in pixels */
#define CROSS_OPEN_GAP     20   /* maximum vertical separation of the lips */
#define CROSS_OPEN_TOP     28   /* exclude distant background */
#define CROSS_OPEN_HOLD    1   /* bridge brief losses, no delay on clean rings */
#define CROSS_OPEN_RAMP    6   /* rows allowed for a sloping lip */
#define FOLD_TOP       35
#define FOLD_BOTTOM   105
#define FOLD_ARM       10  /* measured rows on each side of the tip */
#define FOLD_RISE       8  /* minimum horizontal travel per arm */
#define FOLD_PAIR_GAP  48  /* separation from opposite opening lip */
static uint8_t cross_guard,opening_hold;
uint8_t cross_entry_guard(void) { return cross_guard; }

static ring_marks_t marks;
const ring_marks_t *ring_frame_marks(void) { return &marks; }
static s1_state_t ring;
static s2_tracker_t island_tracker;
static s2_result_t island;
static s3_entry_t entry3;
static s3_exit_tracker_t exit3;
static s4_search_t search;
uint8_t ring_current_state(void) { return ring.state; }

/* Average four consecutive fully measured straight frames. Zero means
 * that a row did not have two measured edges throughout calibration. */
static uint16_t fixed_width[256];
static uint16_t width_sum[256];
static uint8_t straight_samples;

/* State 1 calibration stores twice the half-width for ring_s1_apply. */
static uint16_t s1_bridge_width[256];

static int bridge_half_at(int y,int a,int b,const uint16_t *samples,int cols)
{
    int half=samples[a]/2;
    if(a!=b)half+=((int)samples[b]/2-half)*(y-a)/(b-a);
    if(half<S1_MIN_WIDTH/2)half=S1_MIN_WIDTH/2;
    if(half>=cols)half=cols-1;
    return half;
}

static void s1_bridge_apply(int rows,int cols,const s1_result_t *o,
    const uint8_t *left,const uint8_t *right,uint8_t *mid)
{
    uint16_t samples[256]={0};
    int first=-1,second=-1,previous=-1,last=-1;
    if(o->middle.valid && o->lower.valid && o->middle.y>=0 &&
       o->lower.y<rows && o->middle.y<o->lower.y &&
       o->middle.x>=0 && o->middle.x<cols && o->lower.x>=0 && o->lower.x<cols){
        for(int y=o->middle.y;y<=o->lower.y;++y){
            int l=o->middle.x+(o->lower.x-o->middle.x)*(y-o->middle.y)/
                (o->lower.y-o->middle.y);
            int outer;
            (g_ring_side<0?cross_draw_right:cross_draw_left)[y]=(uint8_t)l;
            cross_draw_flags[y]=g_ring_side<0?2:1;
            /* 方向对称：左环用右侧实测边界，右环用左侧实测边界，
             * 半宽 = 外侧边界到内岛线的距离，两侧公式一致。 */
            if(g_ring_side<0){
                outer=left[y];
                if(!(img_edge_valid[y]&1) || outer<0 || outer>=l || l-outer<S1_MIN_WIDTH)continue;
                samples[y]=(uint16_t)(2*((l-outer+1)/2));
            }else{
                outer=right[y];
                if(!(img_edge_valid[y]&2) || outer>=cols || outer-l<S1_MIN_WIDTH)continue;
                samples[y]=(uint16_t)(2*(outer-(l+outer)/2));
            }
            if(first<0)first=y;
            else if(second<0)second=y;
            previous=last;
            last=y;
        }
    }
    if(first>=0){
        /* Interpolate holes and extend the nearest measured slope at each end. */
        int a=first,b=second<0?first:second;
        for(int y=0;y<rows;++y){
            while(y>b && b<last){
                a=b;
                do{++b;}while(!samples[b]);
            }
            if(y>last && previous>=0){a=previous;b=last;}
            s1_bridge_width[y]=samples[y]?samples[y]:
                (uint16_t)(2*bridge_half_at(y,a,b,samples,cols));
        }
    }
    ring_s1_apply(rows,cols,left,right,img_edge_valid,s1_bridge_width,mid,img_line_valid);
    /* A bridge row with rejected geometry must not steer from that row. */
    for(int y=0;y<rows;++y)
        if(cross_draw_flags[y] && !samples[y])img_line_valid[y]=0;
}

static void measure_straight(int rows,const uint8_t *left,const uint8_t *right)
{
    if(straight_samples>=4 || rows<=110)return;
    for(int y=60;y<=110;++y){
        int l=left[60]+((int)left[110]-left[60])*(y-60)/50;
        int r=right[60]+((int)right[110]-right[60])*(y-60)/50;
        if(img_edge_valid[y]!=3 || right[y]-left[y]<6 ||
           left[y]<l-3 || left[y]>l+3 || right[y]<r-3 || right[y]>r+3){
            straight_samples=0;
            return;
        }
    }
    for(int y=0;y<rows;++y){
        int width=(int)right[y]-left[y];
        if(img_edge_valid[y]!=3 || width<6)width_sum[y]=0;
        else if(!straight_samples)width_sum[y]=width;
        else if(width_sum[y])width_sum[y]+=width;
    }
    if(++straight_samples==4)
        for(int y=0;y<rows;++y)fixed_width[y]=(width_sum[y]+2)/4;
}

/* Left opening ROI: left eighth of the image, bottom quarter. */
static uint8_t opening_seen,closed_frames;

static void s2_bridge_apply(const uint8_t *image,int rows,int cols,s1_point_t upper,
                            const uint8_t *left,const uint8_t *right,uint8_t *mid)
{
    int bottom=rows-1;
    int left_ring=g_ring_side>0;
    int outer_bit=left_ring?2:1;
    int inner_bit=left_ring?1:2;
    const uint8_t *outer=left_ring?right:left;
    const uint8_t *inner=left_ring?left:right;
    uint8_t *draw=left_ring?cross_draw_right:cross_draw_left;

    uint8_t fallback_mid[256],fallback_valid[256];
    int fallback_ready=0;

    int end=outer[bottom];
    int inside=end+(left_ring?-1:1);
    if(!upper.valid || upper.y<0 || upper.y>=bottom || upper.x<0 || upper.x>=cols ||
       !(img_edge_valid[bottom]&outer_bit) || end>=cols || inside<0 || inside>=cols ||
       image[bottom*cols+end] || !image[bottom*cols+inside]){
        ring_s2_apply(image,rows,cols,&island,s1_bridge_width,mid,img_line_valid);
        return;
    }

    for(int y=upper.y;y<=bottom;++y){
        int boundary=upper.x+(end-upper.x)*(y-upper.y)/(bottom-upper.y);
        draw[y]=(uint8_t)boundary;
        cross_draw_flags[y]=(uint8_t)outer_bit;
        int width=left_ring?boundary-inner[y]:inner[y]-boundary;
        if(!(img_edge_valid[y]&inner_bit) || inner[y]>=cols){
            if(!fallback_ready){
                ring_s2_apply(image,rows,cols,&island,s1_bridge_width,fallback_mid,fallback_valid);
                fallback_ready=1;
            }
            img_line_valid[y]=fallback_valid[y];
            if(fallback_valid[y])mid[y]=fallback_mid[y];
        }else if(width>=S1_MIN_WIDTH){
            mid[y]=(uint8_t)((boundary+inner[y])/2);
            img_line_valid[y]=5;
        }
    }
}

static int opening_closed(const uint8_t *image,int rows,int cols)
{
    int white_run=0;
    int occupied=island.found;
    /* 方向对称：左环看图像左侧 1/8，右环看右侧 1/8，判据与阈值完全一致 */
    int x0 = (g_ring_side < 0) ? (cols - cols/8) : 0;
    int x1 = (g_ring_side < 0) ? cols : (cols/8);
    for(int y=3*rows/4;y<rows;++y){
        white_run=0;
        for(int x=x0;x<x1;++x){
            int pos=y*cols+x;
            if(image[pos]){
                if(++white_run>=3)opening_seen=1;
                occupied=0;
            }else white_run=0;
            if(!(island_tracker.previous[pos>>3] & (1u<<(pos&7))))occupied=0;
        }
    }
    if(!opening_seen || !occupied){closed_frames=0;return 0;}
    return ++closed_frames>=S2_CONFIRM_FRAMES;
}

static void finish_ring(void)
{
    g_ring_side=0;
    opening_seen=closed_frames=0;
    ring_s1_state_reset(&ring);
    ring_s2_reset(&island_tracker);
    ring_s3_entry_reset(&entry3);
    ring_s3_exit_reset(&exit3);
    memset(&search,0,sizeof(search));
    memset(s1_bridge_width,0,sizeof(s1_bridge_width));
}

/* 复位环岛状态机与全部缓存，相当于重新上电后的初始状态。 */
void ring_reset_all(void)
{
    finish_ring();
    cross_guard=opening_hold=0;
}

/* Re-seed from the measured shoulder below a confirmed exit corner.
 * 方向对称：左环用左边界当内岛边、外侧看右边界；右环完全镜像。 */
static void reacquire_at_exit(const uint8_t *image,int rows,int cols,
    const uint8_t *left,const uint8_t *right,const s3_exit_result_t *junction)
{
    if(island.found || !junction->confirmed)return;

    if(g_ring_side<0){
        /* 右侧环岛：内岛在右，用右侧实测边界当岛边，左侧边界在出口拐点附近 */
        for(int y=junction->corner_y+2;y<rows;++y){
            int x=right[y],l=left[y];
            if((img_edge_valid[y]&3)!=3 || x+2>=cols || l<0 || x-l<12 ||
               l<junction->corner_x-16 || l>junction->corner_x+16)continue;
            /* 岛边在右：x 与 x+1 为黑，x-1 为白 */
            if(image[y*cols+x] || image[y*cols+x+1] || !image[y*cols+x-1])continue;
            /* T 横臂在右侧 */
            if(junction->bar_row>=0 && (junction->bar_row>=rows || x>=cols-S3_T_ARM_MIN ||
               !image[junction->bar_row*cols+x+S3_T_ARM_MIN]))continue;
            ring_s2_seed(&island_tracker,rows,cols,x,y);
            if(!ring_s2_detect(&island_tracker,image,rows,cols,&island))
                ring_s2_reset(&island_tracker);
            return;
        }
        return;
    }

    for(int y=junction->corner_y+2;y<rows;++y){
        int x=left[y],r=right[y];
        if((img_edge_valid[y]&3)!=3 || x<2 || r>=cols || r-x<12 ||
           r<junction->corner_x-16 || r>junction->corner_x+16)continue;
        if(image[y*cols+x] || image[y*cols+x-1] || !image[y*cols+x+1])continue;
        /* Only the legacy T branch supplies a horizontal arm. */
        if(junction->bar_row>=0 && (junction->bar_row>=rows || x<S3_T_ARM_MIN ||
           !image[junction->bar_row*cols+x-S3_T_ARM_MIN]))continue;
        ring_s2_seed(&island_tracker,rows,cols,x,y);
        if(!ring_s2_detect(&island_tracker,image,rows,cols,&island))
            ring_s2_reset(&island_tracker);
        return;
    }
}

/* Only mask an opening if the opposite edge stays straight. */
static int side_precheck(const uint8_t *outer,const uint8_t *flags,int rows,
                         int out_bit,int in_bit)
{
    int y,n=0,run=0,best=0,prev=-1,gap=0;
    int sy=0,sx=0,syy=0,syx=0,den,slope,origin,worst=0;

    for(y=S1_FIRST_ROW;y<=S1_LAST_ROW && y<rows;++y){
        if(flags[y] & out_bit){
            int d;
            if(prev>=0){
                d=outer[y]-outer[prev]; if(d<0)d=-d;
                if(d>S1_RIGHT_STEP*(y-prev))return 0;
            }
            prev=y; gap=0; ++n;
            sy+=y; sx+=outer[y]; syy+=y*y; syx+=y*outer[y];
        }else if(++gap>2)return 0;
        if(!(flags[y] & in_bit)){ ++run; if(run>best)best=run; } else run=0;
    }
    if(n<S1_MIN_OUTER_ROWS || best<S1_LOST_ROWS)return 0;
    if(!(flags[S1_REF_ROW_A] & out_bit) && !(flags[S1_REF_ROW_B] & out_bit))return 0;
    den=n*syy-sy*sy;
    if(den==0)return 0;
    slope=(n*syx-sy*sx)*256/den;
    origin=(sx*256-slope*sy)/n;
    for(y=S1_FIRST_ROW;y<=S1_LAST_ROW && y<rows;++y){
        int d;
        if(!(flags[y] & out_bit))continue;
        d=outer[y]*256-origin-slope*y;
        if(d<0)d=-d;
        d/=256;
        if(d>worst)worst=d;
    }
    if(worst>S1_LINE_RESIDUAL)return 0;
    return 100-worst;
}

/* Reject a sudden false inner edge using the same geometry on either side. */
static int filter_opening(int side,int rows,const uint8_t *left,const uint8_t *right,
                          const uint8_t *raw,uint8_t *filtered)
{
    const uint8_t *outer=side>0?right:left;
    int inner_bit=side>0?1:2;
    if(straight_samples<4 || rows<=S1_LAST_ROW)return 0;
    enum { MIN_WIDENING=12, NORMAL_WIDTH_ERROR=6, TRANSITION_ROWS=3 };
    int first=-1,changed=0;
    memcpy(filtered,raw,(unsigned)rows);
    for(int y=S1_FIRST_ROW;y<=S1_LAST_ROW+1;++y){
        if(y<=S1_LAST_ROW && raw[y]==3 && fixed_width[y]>=S1_MIN_WIDTH){
            int extra=(int)right[y]-left[y]-fixed_width[y];
            if(extra>=MIN_WIDENING && extra>=fixed_width[y]/6){
                if(first<0)first=y;
                continue;
            }
        }
        if(first<0)continue;
        int start=first,end=y-1;
        first=-1;
        if(y-start<S1_LOST_ROWS)continue;

        int abrupt=0;
        for(int direction=-1;direction<=1 && !abrupt;direction+=2){
            int edge=direction<0?start:end;
            for(int d=1;d<=TRANSITION_ROWS;++d){
                int near=edge+direction*d;
                if(near<0 || near>=rows || raw[near]!=3 ||
                   fixed_width[near]<S1_MIN_WIDTH)continue;
                int error=(int)right[near]-left[near]-fixed_width[near];
                int outer_delta=(int)outer[near]-outer[edge];
                if(error>=-NORMAL_WIDTH_ERROR && error<=NORMAL_WIDTH_ERROR &&
                   outer_delta>=-S1_RIGHT_STEP*d && outer_delta<=S1_RIGHT_STEP*d){
                    abrupt=1;
                    break;
                }
            }
        }
        if(!abrupt)continue;
        for(int row=start;row<=end;++row)filtered[row]&=(uint8_t)~inner_bit;
        changed=1;
    }
    return changed && side_precheck(outer,filtered,rows,3-inner_bit,inner_bit)>0;
}

/* Scan up from a measured shoulder. Check actual connected white pixels
 * beyond it: an invalid edge flag alone may mean a black/occluded row.
 * Use the same signed distances on both sides; reject whole-lane shifts. */
static int open_lip(const uint8_t *image,int cols,int y,int dir,
                    const uint8_t *edge,const uint8_t *other)
{
    int bit=dir<0?1:2;
    if(!(img_edge_valid[y]&bit) || !(img_edge_valid[y+1]&bit))return 0;
    int x=edge[y],delta=x-edge[y+1];
    if(x<3 || x>=cols-3)return 0;
    if(delta < -S1_RIGHT_STEP || delta>S1_RIGHT_STEP)return 0;
    /* Anchor the lip at the first outward motion. Do not count the
     * ramp length as extra tolerance on the distance between lips. */
    if((img_edge_valid[y-1]&bit) && dir*((int)edge[y-1]-x)<=0)return 0;
    int room=dir<0?x+1:cols-x;
    int step=room<CROSS_OPEN_STEP?room:CROSS_OPEN_STEP;
    if(step<6)return 0;
    int good=0;
    for(int k=1;k<=CROSS_OPEN_RAMP+CROSS_OPEN_ROWS && y-k>=CROSS_OPEN_TOP;++k){
        int row=y-k;
        const uint8_t *line=image+row*cols;
        /* Require widening, not a translation of the whole lane. */
        int ok=!(img_edge_valid[row]&bit) || dir*((int)edge[row]-x)>=step;
        if((img_edge_valid[y]&img_edge_valid[row]&(3-bit)) &&
           dir*((int)other[row]-other[y])>=step)ok=0;
        if(ok){
            int black=0;
            for(int d=-3;d<step;++d)
                if(!line[x+dir*d] && ++black>1){ok=0;break;}
        }
        if(ok){
            if(++good>=CROSS_OPEN_ROWS)return 1;
        }else{
            good=0;
            if(k>=CROSS_OPEN_RAMP)return 0;
        }
    }
    return 0;
}

static int paired_openings(const uint8_t *image,int rows,int cols,
                           const uint8_t *left,const uint8_t *right)
{
    int l=-1,r=-1;
    for(int y=rows-2;y>=CROSS_OPEN_TOP+CROSS_OPEN_ROWS;--y){
        if(open_lip(image,cols,y,-1,left,right))l=y;
        if(open_lip(image,cols,y, 1,right,left))r=y;
        if(l>=0 && r>=0 && (l>=S1_FIRST_ROW || r>=S1_FIRST_ROW) &&
           l-r<=CROSS_OPEN_GAP && r-l<=CROSS_OPEN_GAP)return 1;
    }
    return 0;
}

/* Normalize both outer edges so the tip is a minimum. Require motion
 * near the tip as well as along each arm, not just a smooth bend. */
static int fold_arm(const uint8_t *edge,int bit,int dir,int y,int dy)
{
    int last=0,rising=0;
    for(int k=1;k<=FOLD_ARM;++k){
        int row=y+dy*k;
        if(!(img_edge_valid[row]&bit))return 0;
        int distance=dir*((int)edge[row]-edge[y]);
        int step=distance-last;
        if(distance < -1 || step < -1 || step>5)return 0;
        if(step>0)++rising;
        if(k==FOLD_ARM/2 && distance<FOLD_RISE/2)return 0;
        last=distance;
    }
    return rising>=FOLD_ARM/2 && last>=FOLD_RISE;
}

static int outer_fold(const uint8_t *image,int rows,int cols,int side,
                      const uint8_t *left,const uint8_t *right)
{
    const uint8_t *outer=side>0?right:left;
    const uint8_t *inner=side>0?left:right;
    int bit=side>0?2:1;
    for(int y=FOLD_TOP+FOLD_ARM;y+FOLD_ARM<=FOLD_BOTTOM && y+FOLD_ARM<rows;++y){
        if(!(img_edge_valid[y]&bit) ||
           !fold_arm(outer,bit,side,y,-1) || !fold_arm(outer,bit,side,y,1))continue;
        /* The opposite lip must belong to the same near-field junction. */
        for(int lip=y+FOLD_PAIR_GAP;lip>=y-FOLD_PAIR_GAP && lip>=S1_FIRST_ROW;--lip){
            if(lip+1<rows && open_lip(image,cols,lip,-side,inner,outer))return 1;
        }
    }
    return 0;
}

void track_special_process(const uint8_t *image,uint8_t rows,uint8_t cols,
    const uint8_t *left,uint8_t *mid,const uint8_t *right,
    uint8_t control_first,uint8_t control_last)
{
    cross_guard=0;
    memset(&marks,0,sizeof(marks));
    /* Do not retain S1 bridge overlays after changing state. */
    memset(cross_draw_flags,0,sizeof(cross_draw_flags));
    s1_result_t observation={0};
    const uint16_t *width=fixed_width;
    /* Only S1 is reversible. Decide before S1 draws or advances to S2. */
    if(ring.state==1 && outer_fold(image,rows,cols,g_ring_side,left,right)){
        finish_ring();
        opening_hold=CROSS_OPEN_HOLD+1;
        cross_process(image,rows,cols,left,mid,right,control_first,control_last);
        if(cross_path_state)opening_hold=0;
        else cross_guard=1;
        return;
    }
    if(ring.state==0){
        uint8_t lf[256],rf[256];
        const uint8_t *entry_flags=NULL;
        int side=0;
        g_ring_side=0;
        if(cross_path_state==0){
            s1_result_t l,r;
            int lo=filter_opening(1,rows,left,right,img_edge_valid,lf);
            int ro=filter_opening(-1,rows,left,right,img_edge_valid,rf);
            /* Both probes read the same raw frame. Only the winner may enter. */
            g_ring_side=1;
            ring_s1_detect(image,rows,cols,left,right,lo?lf:img_edge_valid,&l);
            g_ring_side=-1;
            ring_s1_detect(image,rows,cols,left,right,ro?rf:img_edge_valid,&r);
            g_ring_side=0;
            if(l.confirmed!=r.confirmed)side=l.confirmed?1:-1;
            else if(!l.confirmed && l.preidentified!=r.preidentified)
                side=l.preidentified?1:-1;
            else if(!l.preidentified && !r.preidentified && lo!=ro)
                side=lo?1:-1;
            if(side){
                observation=side>0?l:r;
                if(side>0 && lo)entry_flags=lf;
                if(side<0 && ro)entry_flags=rf;
            }else{
                /* Ambiguous geometry: keep regular/cross guidance, skip calibration. */
                observation.preidentified=l.preidentified || r.preidentified;
            }
        }
        /* Probe both rings before cross reconstruction. Commit at most one
         * path per frame: a confirmed or active cross owns the centerline.
         * When a tracked cross ends, side is zero until the next frame. */
        cross_process(image,rows,cols,left,mid,right,control_first,control_last);
        if(cross_path_state){
            opening_hold=0;
            if(straight_samples<4)straight_samples=0;
            return;
        }
        /* Incomplete junction: veto entry only, never synthesize a cross. */
        /* Collect evidence before S1 becomes eligible. A partial view on
         * the next frame must not erase a recently observed pair. */
        if(paired_openings(image,rows,cols,left,right) ||
           (side && observation.preidentified && outer_fold(image,rows,cols,side,left,right)))
            opening_hold=CROSS_OPEN_HOLD+1;
        else if(opening_hold)--opening_hold;
        if(opening_hold && side && observation.preidentified){
            cross_guard=1;
            if(straight_samples<4)straight_samples=0;
            return;
        }
        if(side){
            marks.upper=observation.upper; marks.middle=observation.middle; marks.lower=observation.lower;
            if(ring_s1_enter(&ring,rows,cols,&observation))g_ring_side=(int8_t)side;
        }
        if(ring.state==0){
            if(entry_flags){
                for(int y=S1_FIRST_ROW;y<=S1_LAST_ROW;++y){
                    if(entry_flags[y]==img_edge_valid[y])continue;
                    int center=side>0?(int)right[y]-fixed_width[y]/2:(int)left[y]+fixed_width[y]/2;
                    if(center<0 || center>=cols || !image[y*cols+center])continue;
                    img_edge_valid[y]=entry_flags[y];
                    mid[y]=(uint8_t)center;
                    img_line_valid[y]=1;
                }
            }
            if(!observation.preidentified)measure_straight(rows,left,right);
            else if(straight_samples<4)straight_samples=0;
            return;
        }
        if(straight_samples<4)straight_samples=0;
        memset(s1_bridge_width,0,sizeof(s1_bridge_width));
        memset(&img_cross,0,sizeof(img_cross));
        memset(cross_draw_flags,0,sizeof(cross_draw_flags));
    }else if(ring.state<=2){
        ring_s1_update(&ring,image,rows,cols,&observation);
        marks.upper=observation.upper; marks.middle=observation.middle; marks.lower=observation.lower;
    }

    if(ring.state<=4)ring_s2_detect(&island_tracker,image,rows,cols,&island);
    if(ring.state==1 && observation.middle.valid &&
       (!island.found || !island.edge_valid[observation.middle.y] ||
        island.edge[observation.middle.y]!=observation.middle.x)){
        /* Seed from the measured middle while visible, including the entry frame. */
        ring_s2_seed(&island_tracker,rows,cols,observation.middle.x,observation.middle.y);
        ring_s2_detect(&island_tracker,image,rows,cols,&island);
    }
    if(ring.state==1 && opening_closed(image,rows,cols))ring.state=2;
    if(ring.state==2 && ring_s3_entry_update(&entry3,observation.upper.valid)){
        ring.state=3;
        blind_box_enter_s3(); // 同帧检查出口前记录入环事件
    }
    if(ring.state==3 || ring.state==RING_STATE_4){
        int row=rows-1;
        while(row>=control_first && (!img_line_valid[row] || mid[row]>=cols ||
              !image[row*cols+mid[row]]))--row;
        s3_exit_result_t exit_result;
        /* Keep confirming the exit in S4: after three lost island frames the
         * component tracker needs a fresh seed, not just another detect call. */
        if(ring_s3_exit_update(&exit3,3,image,rows,cols,
                row>=control_first?mid[row]:-1,row,&exit_result)){
            reacquire_at_exit(image,rows,cols,left,right,&exit_result);
            if(ring.state==3){
                ring.state=RING_STATE_4;
            }
        }
        if(exit_result.corner_valid)
            marks.shoulder=(s1_point_t){exit_result.corner_x,exit_result.corner_y,1};
    }

    switch(ring.state){
    case 1: s1_bridge_apply(rows,cols,&observation,left,right,mid);break;
    case 2: s2_bridge_apply(image,rows,cols,observation.upper,left,right,mid);break;
    case 3:
        /* Keep the ordinary centerline computed before special-track processing. */
        break;
    case RING_STATE_4:
    case RING_STATE_5:
        ring_s4_s5_process(&search,&ring.state,image,rows,cols,&island,marks.shoulder,left,right,
                           img_edge_valid,width,mid,img_line_valid);
        marks.upper=search.upper; marks.candidate=search.candidate;
        marks.anchor=search.anchor;
        if(ring.state==0)finish_ring();
        break;
    }
}
