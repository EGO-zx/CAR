#include "ring_s4.h"
#include "ring_side.h"
#include <string.h>

/* Trace the white approach from the current near-field driving corridor.
 * Stop at a break: isolated bright patches above the road have no lane span. */
static void approach_spans(const uint8_t *image,int rows,int cols,
                           const uint8_t *mid,const uint8_t *valid,
                           int16_t left[256],int16_t right[256])
{
    int seed=rows-1;
    for(int y=0;y<rows;++y){left[y]=-1;right[y]=-1;}
    if(!mid || !valid)return;
    while(seed>=rows*3/4 && (!valid[seed] || mid[seed]>=cols ||
          !image[seed*cols+mid[seed]]))--seed;
    if(seed<rows*3/4)return;
    int l=mid[seed],r=l;
    for(int y=seed;y>=0;--y){
        const uint8_t *row=image+y*cols;
        int x=(l+r)/2;
        if(!row[x]){
            int d=1;
            while(x-d>=l || x+d<=r){
                if(x-d>=l && row[x-d]){x-=d;break;}
                if(x+d<=r && row[x+d]){x+=d;break;}
                ++d;
            }
            if(!row[x])break;
        }
        l=r=x;
        while(l>0 && row[l-1])--l;
        while(r+1<cols && row[r+1])++r;
        if(r-l<5)break;
        left[y]=(int16_t)l;right[y]=(int16_t)r;
    }
}

/* The shared corner detector needs six columns on each side. At entry
 * the black arm can still be clipped by the frame. Check its visible tip. */
static int clipped_upper(const uint8_t *image,int cols,int x,int y,int inward)
{
    int arm=0;
    for(int k=0;k<4;++k){
        const uint8_t *row=image+(y-k)*cols;
        if(!row[x-inward] && row[x+inward] && row[x+2*inward])++arm;
    }
    if(arm<3)return 0;
    for(int k=1;k<=3;++k){
        const uint8_t *row=image+(y+k)*cols;
        if(!row[x-inward] || !row[x] || !row[x+inward])return 0;
    }
    return 1;
}

/* The connected road must open outward below the tip. At the frame
 * edge only the visible part of the five-pixel step can be measured. */
static int upper_step(const int16_t *edge,int rows,int cols,int x,int y,int inward)
{
    if(y<0 || y+3>=rows)return 0;
    int before=x+inward;
    int available=inward>0?before:cols-1-before;
    int required=available<5?available:5;
    for(int k=1;k<=3;++k){
        int after=edge[y+k];
        if(after<0 || (before-after)*inward<required)return 0;
    }
    return 1;
}

static s1_point_t search_upper(const uint8_t *image,int rows,int cols,
                               const s2_result_t *island,s1_point_t previous,
                               s1_point_t *candidate,const uint8_t *mid,const uint8_t *valid)
{
    s1_point_t missing={0,0,0},best={0,0,0};
    *candidate=missing;
    if(!image || rows<16 || rows>256 || cols<32 || cols>256)return missing;
    int16_t lane_left[256],lane_right[256];
    approach_spans(image,rows,cols,mid,valid,lane_left,lane_right);
    int limit=rows-1;
    if(island && island->found && island->rows==rows && island->cols==cols){
        for(int y=0;y<rows;++y){
            if(island->edge_valid[y]){limit=y;break;}
        }
    }

    int right_side = (g_ring_side < 0);
    const int16_t *edge=right_side?lane_right:lane_left;
    int inward=right_side?-1:1;
    int first_detection=!previous.valid;
    int first_x=1,last_x=cols-2;
    int first_y=4,last_y=limit-1;
    if(first_detection){
        if(right_side)first_x=cols-cols/2;
        else last_x=cols/2-1;
        /* Exclude the S5 exit band only on first acquisition. */
        int entry_bottom=rows-S5_BOTTOM_MARGIN-1;
        if(last_y>entry_bottom)last_y=entry_bottom;
    }else if(previous.valid){
        int radius=S2_TRACK_RANGE+4;
        if(previous.x-radius>first_x)first_x=previous.x-radius;
        if(previous.x+radius<last_x)last_x=previous.x+radius;
        if(previous.y-radius>first_y)first_y=previous.y-radius;
        if(previous.y+radius<last_y)last_y=previous.y+radius;
    }
    if(last_y>rows-4)last_y=rows-4;
    int best_distance=rows+cols;
    for(int y=last_y;y>=first_y;--y){
        const uint8_t *row=image+y*cols;
        for(int col=first_x;col<=last_x;++col){
            int x=right_side?last_x-(col-first_x):col;
            /* 粗定位：黑段的"内侧端"——左环是右端（左黑右白），
             * 右环是左端（左白右黑）；两者都要求下方为白区。 */
            if(right_side){
                if(row[x] || row[x+1] || !row[x-1] || !image[(y+1)*cols+x])continue;
            }else{
                if(row[x] || row[x-1] || !row[x+1] || !image[(y+1)*cols+x])continue;
            }
            if(edge[y]!=x+inward || !upper_step(edge,rows,cols,x,y,inward))continue;
            s1_point_t seed={(int16_t)x,(int16_t)y,1};
            if(!candidate->valid)*candidate=seed;

            /* 从候选下方的白区向上扫。限制角点离候选的横纵距离，
             * 远处黑块的转折不能用来确认这个候选。 */
            int ref=y+3;
            if(ref>limit)ref=limit;
            if(!image[ref*cols+x])ref=y+1;
            int margin=right_side?cols-1-x:x;
            s1_point_t measured;
            if(margin<6){
                if(!clipped_upper(image,cols,x,y,right_side?-1:1))continue;
                measured=seed;
            }else{
                measured=ring_find_upper(image,rows,cols,ref,x-4,x+4);
            }
            if(!measured.valid || measured.y<y-3 || measured.y>y+3)continue;
            /* The shared score can tie across the horizontal lip. Keep the
             * verified endpoint instead of moving several columns along it. */
            if(measured.y==y)measured=seed;
            else if(edge[measured.y]!=measured.x+inward ||
                    !upper_step(edge,rows,cols,measured.x,measured.y,inward))continue;
            if(first_detection && (measured.x<first_x || measured.x>last_x || measured.y>last_y))continue;
            int below=measured.y+1;
            if(lane_left[below]<0 || measured.x<lane_left[below] || measured.x>lane_right[below])continue;
            if(!previous.valid){*candidate=seed;return measured;}
            int dx=measured.x-previous.x,dy=measured.y-previous.y;
            if(dx < -S2_TRACK_RANGE || dx>S2_TRACK_RANGE ||
                            dy < -S2_TRACK_RANGE || dy>S2_TRACK_RANGE)continue;
            int distance=(dx<0?-dx:dx)+(dy<0?-dy:dy);
            if(distance<best_distance){
                best_distance=distance;best=measured;*candidate=seed;
                if(distance==0)return best;
            }
        }
    }
    return best;
}

/* The virtual boundary covers only the anchor-to-shoulder segment. */
static void apply_exit_bridge(const uint8_t *image,int rows,int cols,s1_point_t shoulder,
    const uint16_t *width,
    uint8_t *mid,uint8_t *valid,s1_point_t *anchor)
{
    if(anchor)memset(anchor,0,sizeof(*anchor));
    if(!valid || rows<1 || rows>256)return;
    int16_t ll[256],rr[256];
    if(!image || !mid || !width || !anchor || cols<32 || cols>256 ||
       !shoulder.valid || shoulder.x<3 || shoulder.x>=cols ||
       shoulder.y<8 || shoulder.y>=rows){memset(valid,0,(unsigned)rows);return;}
    approach_spans(image,rows,cols,mid,valid,ll,rr);
    memset(valid,0,(unsigned)rows);
    /* Use the black-to-white transition at the image edge. */
    int bx=g_ring_side<0?cols-1:0;
    int by=-1;
    if((g_ring_side<0 && bx<=shoulder.x) ||
       (g_ring_side>=0 && bx>=shoulder.x))return;
    for(int y=shoulder.y-S4_BRIDGE_MIN_HEIGHT;y>=2;--y){
        if(y+3>=rows || ll[y+1]<0 || bx<ll[y+1] || bx>rr[y+1])continue;
        if(image[y*cols+bx] || image[(y-1)*cols+bx] || image[(y-2)*cols+bx] ||
           !image[(y+1)*cols+bx] || !image[(y+2)*cols+bx] || !image[(y+3)*cols+bx])continue;
        by=y;
        break;
    }
    if(by<0)return;
    /* 最多容忍两个不相邻的坏点，且向赛道内侧一像素须仍在白区。 */
    int direction=shoulder.x>bx?1:-1;
    int span=(shoulder.x-bx)*direction;
    int bad_points=0,previous_bad=0;
    for(int step=1;step<span;++step){
        int x=bx+step*direction;
        int y=by+((shoulder.y-by)*step+span-1)/span;
        int bad=ll[y]<0 || x<ll[y] || x>rr[y] || !image[y*cols+x];
        if(bad){
            int inside=x-direction;
            if(previous_bad || ++bad_points>2 || ll[y]<0 ||
               inside<ll[y] || inside>rr[y] || !image[y*cols+inside])return;
        }
        previous_bad=bad;
    }
    *anchor=(s1_point_t){bx,by,1};
    int inward=g_ring_side<0?1:-1;
    for(int y=by+1;y<=shoulder.y;++y){
        int boundary=bx+(shoulder.x-bx)*(y-by)/(shoulder.y-by);
        int m=boundary+inward*(width[y]/2);
        if(width[y]<6 || width[y]>cols*2 || m<0 || m>=cols ||
           ll[y]<0 || m<ll[y] || m>rr[y])continue;
        int clear=1;
        for(int x=boundary+inward;x!=m+inward;x+=inward)
            if(!image[y*cols+x]){clear=0;break;}
        if(clear){mid[y]=(uint8_t)m;valid[y]=6;}
    }
}

/* Last black row above the road at the outer frame. Require three
 * adjacent columns below row 90 on a 120-row image. */
static int exit_edge_below_threshold(const uint8_t *image,int rows,int cols)
{
    const int threshold=rows*3/4;
    int inward=g_ring_side<0?1:-1;
    int side=inward>0?0:cols-1;
    int support=0;
    for(int offset=0;offset<8;++offset){
        int x=side+offset*inward;
        int y=rows-1;
        while(y>threshold && image[y*cols+x])--y;
        if(y<=threshold || image[(y-1)*cols+x] || image[(y-2)*cols+x]){
            support=0;
            continue;
        }
        if(++support<3)continue;
        if(y<rows-1)return 1;

        /* A fast turn can carry the intersection onto the bottom edge. */
        int white=0;
        const uint8_t *bottom=image+(rows-1)*cols;
        for(int i=offset+1;i<cols;++i){
            if(bottom[side+i*inward]){
                if(++white>=6)return 1;
            }else white=0;
        }
    }
    return 0;
}

/* Preserve both endpoints. Extrapolate only where the lane interior stays white. */
static void locked_line(const s4_search_t *search,const uint8_t *image,int rows,int cols,
    const uint16_t *width,uint8_t *mid,uint8_t *valid)
{
    s1_point_t a=search->saved_anchor,b=search->saved_shoulder;
    int inward=g_ring_side<0?1:-1;
    memset(valid,0,(unsigned)rows);
    for(int y=a.y+1;y<rows;++y){
        int edge=a.x+(b.x-a.x)*(y-a.y)/(b.y-a.y);
        int center=edge+inward*(width[y]/2);
        if(width[y]<6 || width[y]>2*cols || center<0 || center>=cols)continue;
        int x=edge+inward;
        if(x<0)x=0;
        if(x>=cols)x=cols-1;
        while(x!=center && image[y*cols+x])x+=inward;
        if(x==center && image[y*cols+center]){
            mid[y]=(uint8_t)center;
            valid[y]=6;
        }
    }
}

/* Offset the outer contour by the calibrated half-width in image pixels.
 * On each output row, the inward envelope of equal-radius circles gives
 * the normal offset, including rows below a shallow visible edge. */
static void normal_midline(const uint8_t *image,int rows,int cols,
                           const uint16_t *width,uint8_t *mid,uint8_t *valid)
{
    int16_t left[256],right[256];
    approach_spans(image,rows,cols,mid,valid,left,right);
    memset(valid,0,(unsigned)rows);
    int mirror=g_ring_side<0;
    int16_t edge[256];
    for(int y=0;y<rows;++y){
        /* Work in left-ring coordinates. The frame itself is not an edge. */
        edge[y]=-1;
        if(left[y]<0)continue;
        int x=mirror?cols-left[y]:right[y]+1;
        if(x<cols)edge[y]=(int16_t)x;
    }

    for(int y=0;y<rows;++y){
        if(left[y]<0 || width[y]<S1_MIN_WIDTH || width[y]>2*cols)continue;
        int radius=width[y]/2;
        int dx=radius,center=cols;
        for(int dy=0;dy<=radius && dy<rows;++dy){
            /* dx = floor(sqrt(radius^2 - dy^2)), monotone in dy. */
            while(dx*dx+dy*dy>radius*radius)--dx;
            for(int sign=-1;sign<=1;sign+=2){
                int src=y+sign*dy;
                if(src<0 || src>=rows || edge[src]<0)continue;
                if((src==0 || edge[src-1]<0) && (src+1==rows || edge[src+1]<0))continue;
                int candidate=edge[src]-dx;
                if(candidate<center)center=candidate;
            }
        }
        if(center<0 || center>=cols)continue;
        int x=mirror?cols-1-center:center;
        if(x<left[y] || x>right[y])continue;
        mid[y]=(uint8_t)x;
        valid[y]=4;
    }
}

/* Count measured two-edge rows before S5 replaces the ordinary midline. */
#define S5_RECOVERY_MIN_ROWS 24
static int s5_lane_recovered(int rows,const uint8_t *flags,const uint8_t *valid)
{
    int count=0;
    if(!flags || !valid)return 0;
    for(int y=rows/2;y<rows;++y){
        if(valid[y]==2 && (flags[y]&3u)==3u && ++count>=S5_RECOVERY_MIN_ROWS)return 1;
    }
    return 0;
}

void ring_s4_s5_process(s4_search_t *search,uint8_t *state,
    const uint8_t *image,int rows,int cols,const s2_result_t *island,s1_point_t shoulder,
    const uint8_t *left,const uint8_t *right,const uint8_t *flags,const uint16_t *width,
    uint8_t *mid,uint8_t *valid)
{
    if(!search || !state)return;
    memset(&search->anchor,0,sizeof(search->anchor));
    if(*state!=RING_STATE_4 && *state!=RING_STATE_5){
        memset(search,0,sizeof(*search));
        return;
    }
    int entering_s5=0;
    if(*state==RING_STATE_4){
        if(rows!=search->rows || cols!=search->cols){
            memset(search,0,sizeof(*search));
            if(rows>0 && rows<=256 && cols>0 && cols<=256){
                search->rows=(uint16_t)rows;
                search->cols=(uint16_t)cols;
            }
        }
        if(!image || !width || !mid || !valid || !flags || !left || !right ||
           rows<16 || rows>256 || cols<32 || cols>256)return;
        if(search->phase==S4_DYNAMIC){
            if(shoulder.valid){
                /* Keep ordinary guidance until a usable bridge exists. */
                uint8_t bridge_mid[256],bridge_valid[256];
                memcpy(bridge_mid,mid,rows);
                memcpy(bridge_valid,valid,rows);
                apply_exit_bridge(image,rows,cols,shoulder,width,bridge_mid,bridge_valid,&search->anchor);
                if(search->anchor.valid && memchr(bridge_valid,6,rows)){
                    search->saved_anchor=search->anchor;
                    search->saved_shoulder=shoulder;
                    memcpy(mid,bridge_mid,rows);
                    memcpy(valid,bridge_valid,rows);
                    return;
                }
                if(search->saved_anchor.valid)
                    locked_line(search,image,rows,cols,width,mid,valid);
                return;
            }
            if(!search->saved_anchor.valid)return;
            search->phase=S4_LOCKED;
        }
        if(search->phase==S4_LOCKED){
            locked_line(search,image,rows,cols,width,mid,valid);
            if(exit_edge_below_threshold(image,rows,cols))search->phase=S4_REACQUIRE;
            return;
        }
        s1_point_t previous=search->upper;
        search->upper=search_upper(image,rows,cols,island,previous,&search->candidate,mid,valid);
        if(search->upper.valid){
            int dx=search->upper.x-previous.x,dy=search->upper.y-previous.y;
            if(!previous.valid || dx < -S2_TRACK_RANGE || dx>S2_TRACK_RANGE ||
               dy < -S2_TRACK_RANGE || dy>S2_TRACK_RANGE)search->matches=0;
            if(++search->matches>=S4_UPPER_CONFIRM_FRAMES){
                *state=RING_STATE_5;
                entering_s5=1;
                search->last_upper=search->upper;
                search->missing_frames=0;
            }
        }else search->matches=0;
    }else if(image && rows==search->rows && cols==search->cols &&
             rows>=16 && rows<=256 && cols>=32 && cols<=256 && search->last_upper.valid){
        search->upper=search_upper(image,rows,cols,NULL,search->last_upper,&search->candidate,mid,valid);
        if(search->upper.valid){
            search->last_upper=search->upper;
            search->missing_frames=0;
        }else if(search->missing_frames<S5_MISSING_FRAMES){
            ++search->missing_frames;
        }
    }else{
        search->upper.valid=0;
        search->candidate.valid=0;
        search->missing_frames=0;
    }
    {
        if(*state==RING_STATE_5 && !entering_s5 &&
           ((search->upper.valid && search->upper.y>=rows-S5_BOTTOM_MARGIN) ||
            (search->missing_frames>=S5_MISSING_FRAMES &&
             ((search->last_upper.valid && search->last_upper.y>=rows-S5_MISSING_BOTTOM_MARGIN) ||
              s5_lane_recovered(rows,flags,valid))))){
            *state=RING_STATE_NORMAL;
            memset(search,0,sizeof(*search));
            return; /* 本帧普通巡线已经生成中线，直接交还控制。 */
        }
        if(*state==RING_STATE_4){
            normal_midline(image,rows,cols,width,mid,valid);
            return;
        }
        /* S5 follows the measured outer edge row by row. */
        uint8_t outer_flags[256]={0};
        if(flags && rows>0 && rows<=256){
            int outer_bit=g_ring_side<0?1:2;
            for(int y=0;y<rows;++y)outer_flags[y]=flags[y]&outer_bit;
        }
        ring_s1_apply(rows,cols,left,right,outer_flags,width,mid,valid);
    }
}
