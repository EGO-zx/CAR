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

static s1_point_t search_upper(const uint8_t *image,int rows,int cols,
                               const s2_result_t *island,s1_point_t previous,
                               s1_point_t *candidate,int tracking,const uint8_t *mid,const uint8_t *valid)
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
    int first_x = right_side ? (cols/4) : 6;
    int last_x  = right_side ? (cols-7) : (cols*3/4);
    int first_y=4,last_y=limit-1;
    int first_detection=!tracking && !previous.valid;
    if(first_detection && last_y>=rows/2)last_y=rows/2-1;
    if(tracking && previous.valid){
        first_x=previous.x-S2_TRACK_RANGE-4;
        last_x=previous.x+S2_TRACK_RANGE+4;
        first_y=previous.y-S2_TRACK_RANGE-3;
        last_y=previous.y+S2_TRACK_RANGE+3;
        if(first_x<6)first_x=6;
        if(last_x>cols-7)last_x=cols-7;
        if(first_y<4)first_y=4;
        if(last_y>=limit)last_y=limit-1;
    }
    int best_distance=rows+cols;
    for(int y=last_y;y>=first_y;--y){
        const uint8_t *row=image+y*cols;
        for(int x=first_x;x<=last_x && x<cols-6;++x){
            /* 粗定位：黑段的"内侧端"——左环是右端（左黑右白），
             * 右环是左端（左白右黑）；两者都要求下方为白区。 */
            if(right_side){
                if(row[x] || row[x+1] || !row[x-1] || !image[(y+1)*cols+x])continue;
            }else{
                if(row[x] || row[x-1] || !row[x+1] || !image[(y+1)*cols+x])continue;
            }
            if(lane_left[y+1]<0 || x<lane_left[y+1] || x>lane_right[y+1])continue;
            s1_point_t seed={(int16_t)x,(int16_t)y,1};
            if(!candidate->valid)*candidate=seed;

            /* 从候选下方的白区向上扫。限制角点离候选的横纵距离，
             * 远处黑块的转折不能用来确认这个候选。 */
            int ref=y+3;
            if(ref>limit)ref=limit;
            if(!image[ref*cols+x])ref=y+1;
            s1_point_t measured=ring_find_upper(image,rows,cols,ref,x-4,x+4);
            if(!measured.valid || measured.y<y-3 || measured.y>y+3)continue;
            if(first_detection && measured.y>=rows/2)continue;
            int below=measured.y+1;
            if(lane_left[below]<0 || measured.x<lane_left[below] || measured.x>lane_right[below])continue;
            if(!previous.valid){*candidate=seed;return measured;}
            int dx=measured.x-previous.x,dy=measured.y-previous.y;
            if(tracking && (dx < -S2_TRACK_RANGE || dx>S2_TRACK_RANGE ||
                            dy < -S2_TRACK_RANGE || dy>S2_TRACK_RANGE))continue;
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

/* 临时图像纵向半宽，俯视标定后替换。 */
#define S4_UPPER_HALF_WIDTH 35

/* Find an upper edge near the previous measurement, with white below it. */
static int upper_edge_at(const uint8_t *image,int rows,int cols,int x,int y,int radius)
{
    for(int d=0;d<=radius;++d){
        for(int sign=-1;sign<=1;sign+=2){
            int row=y+sign*d;
            if(row<2 || row+3>=rows)continue;
            if(!image[row*cols+x] && !image[(row-1)*cols+x] &&
               !image[(row-2)*cols+x] && image[(row+1)*cols+x] &&
               image[(row+2)*cols+x] && image[(row+3)*cols+x])return row;
        }
    }
    return -1;
}

static void apply_upper_boundary(const uint8_t *image,int rows,int cols,
    s1_point_t anchor,s1_point_t *previous,uint8_t *mid,uint8_t *valid)
{
    enum { TRACE_LENGTH=24, SEARCH_X=6, SEARCH_Y=8, MIN_POINTS=4 };
    int exit_direction=g_ring_side<0?1:-1;
    s1_point_t reference=anchor.valid?anchor:*previous;
    if(!reference.valid)return;

    int seed_x=-1,seed_y=-1,best_score=cols+rows;
    int search_x=anchor.valid?0:SEARCH_X;
    for(int dx=-search_x;dx<=search_x;++dx){
        int x=reference.x+dx;
        if(x<0 || x>=cols)continue;
        int y=upper_edge_at(image,rows,cols,x,reference.y,SEARCH_Y);
        if(y<0)continue;
        int score=2*(dx<0?-dx:dx)+2*(y<reference.y?reference.y-y:y-reference.y);
        if(dx*exit_direction<0)++score;
        if(score<best_score){seed_x=x;seed_y=y;best_score=score;}
    }
    if(seed_x<0)return;

    int16_t edge[256];
    for(int x=0;x<cols;++x)edge[x]=-1;
    edge[seed_x]=(int16_t)seed_y;
    int points=1;
    int preferred=anchor.valid?-exit_direction:exit_direction;
    for(int direction=preferred;;direction=-direction){
        int y=seed_y;
        for(int step=1;step<=TRACE_LENGTH;++step){
            int x=seed_x+direction*step;
            if(x<0 || x>=cols)break;
            y=upper_edge_at(image,rows,cols,x,y,3);
            if(y<0)break;
            edge[x]=(int16_t)y;
            ++points;
        }
        if(direction!=preferred || anchor.valid)break;
    }
    if(points<MIN_POINTS)return;

    /* Follow the nearby part of this edge in the exit direction. */
    int next_x=seed_x;
    for(int step=1;step<=3;++step){
        int x=seed_x+exit_direction*step;
        if(x<0 || x>=cols || edge[x]<0)break;
        next_x=x;
    }
    *previous=(s1_point_t){(int16_t)next_x,edge[next_x],1};

    uint16_t x_sum[256]={0},count[256]={0};
    for(int x=0;x<cols;++x){
        if(edge[x]<0)continue;
        int center=edge[x]+S4_UPPER_HALF_WIDTH;
        if(center>=rows)continue;
        int y=edge[x]+1;
        while(y<=center && image[y*cols+x])++y;
        if(y<=center)continue;
        x_sum[center]+=(uint16_t)x;
        ++count[center];
    }
    for(int y=0;y<rows;++y){
        if(!count[y] || valid[y])continue;
        int center=x_sum[y]/count[y];
        if(image[y*cols+center]){
            mid[y]=(uint8_t)center;
            valid[y]=6;
        }
    }
}

void ring_s4_bridge_apply(const uint8_t *image,int rows,int cols,s1_point_t shoulder,
    const uint16_t *width,
    uint8_t *mid,uint8_t *valid,s1_point_t *anchor,s1_point_t *upper_edge)
{
    apply_exit_bridge(image,rows,cols,shoulder,width,mid,valid,anchor);
    if(!image || !mid || !valid || !anchor || !upper_edge ||
       rows<1 || rows>256 || cols<1 || cols>256)return;

    apply_upper_boundary(image,rows,cols,*anchor,upper_edge,mid,valid);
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
        s1_point_t previous=search->upper;
        search->upper=search_upper(image,rows,cols,island,previous,&search->candidate,0,mid,valid);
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
        search->upper=search_upper(image,rows,cols,NULL,search->last_upper,&search->candidate,1,mid,valid);
        if(search->upper.valid){
            search->last_upper=search->upper;
            search->missing_frames=0;
        }else ++search->missing_frames;
    }else{
        search->upper.valid=0;
        search->candidate.valid=0;
        search->missing_frames=0;
    }
    if(*state==RING_STATE_5){
        if(!entering_s5 &&
           ((search->upper.valid && search->upper.y>=rows-S5_BOTTOM_MARGIN) ||
            search->missing_frames>=S5_MISSING_FRAMES)){
            *state=RING_STATE_NORMAL;
            memset(search,0,sizeof(*search));
            return; /* 本帧普通巡线已经生成中线，直接交还控制。 */
        }
        /* S5 uses only the measured outer edge of the exit road. */
        uint8_t outer_flags[256]={0};
        if(flags && rows>0 && rows<=256){
            int outer_bit=g_ring_side<0?1:2;
            for(int y=0;y<rows;++y)outer_flags[y]=flags[y]&outer_bit;
        }
        ring_s1_apply(rows,cols,left,right,outer_flags,width,mid,valid);
    }else{
        ring_s4_bridge_apply(image,rows,cols,shoulder,width,mid,valid,
                             &search->anchor,&search->upper_edge);
    }
}
