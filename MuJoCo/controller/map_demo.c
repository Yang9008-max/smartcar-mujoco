/* 进阶例子，仅用于已测绘的 standard 场地，从固定车库正向发车。
 * 运行时可读的信息与 user.c 相同，地图在编译时生成，不查询模拟器位置。
 * 不要把预先量过的赛道几何用于未知比赛场地。
 */
#include "smartcar.h"
#include "standard_map.h"
#include "../../vision_lab/vision.h"
#include <math.h>
#include <string.h>

typedef struct {float x,y;} Pt;
static Pt est;
static float yaw,travel,prev_speed,prev_rate;
static int initialized;
static uint32_t last_frame;
static int have_frame;
static float sq(float x){return x*x;}
static float sat(float x,float lo,float hi){return x<lo?lo:x>hi?hi:x;}
static Pt node(int k)
{
    if(k<0)return (Pt){k*GRID,0.f};
    k%=NPTS;
    return (Pt){map_mm[k][0]*.001f,map_mm[k][1]*.001f};
}
static Pt at(float s)
{
    if(s<0.f)return (Pt){s,0.f};
    int k=(int)(s/GRID);
    float t=s/GRID-k;
    Pt a=node(k),b=node(k+1);
    return (Pt){a.x+t*(b.x-a.x),a.y+t*(b.y-a.y)};
}
void sc_reset(void)
{
    est=(Pt){START_X,0.f};
    travel=START_X;
    yaw=prev_speed=prev_rate=0.f;
    initialized=have_frame=0;
    last_frame=0;
}
void sc_vision(const uint8_t g[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in,SCVision *v)
{
    (void)in;
    Config c=default_config();
    c.look=87;c.far_width=30;c.near_width=156;c.ref_x2=188;
    Result frame;
    analyze((const uint8_t *)g,&c,&frame);
    v->valid=frame.quality==TRACK;
    v->threshold=frame.global_threshold;
    v->look_y=c.look;v->error_px=frame.error_mpx*.001f;v->confidence=frame.seen/9.f;
    int stripes=0,red=0;
    for(int y=24;y<=114;y++){
        const int threshold=frame.global_threshold;
        if(threshold<0)break;
        int changes=0,red_before=red;
        for(int x=1;x<SC_W;x++){
            const uint8_t *p=rgb[y][x];
            if(p[0]>90 && p[0]>2*p[1] && p[0]>2*p[2])red++;
            if((g[y][x]>threshold)!=(g[y][x-1]>threshold))changes++;
        }
        if(changes>9)stripes++;
        if(changes>5 || red-red_before>3)continue;
        int lo,hi;
        if(!scan_one_row(g[y],94,threshold,&lo,&hi) || hi-lo<18)continue;
        if(lo>1)v->left[y]=(int16_t)lo;
        if(hi<SC_W-2)v->right[y]=(int16_t)hi;
        if(lo>1 && hi<SC_W-2)v->mid2[y]=(int16_t)(lo+hi);
        else v->flags|=SC_CLIPPED;
    }
    if(stripes>=3)v->flags|=SC_STRIPE;
    if(red>40)v->flags|=SC_BRICK;
    if(frame.total_seen==0)v->flags|=SC_GAP_CANDIDATE;
}

/* Match observed edges to the expected half-width of the local road.
 * A bounded nearest-point search avoids snapping across the crossover.
 * Pinhole and ground plane are the assumed calibration, not simulator depth. */
static void correct_edges(const SCVision *v)
{
    const float c=cosf(yaw),s=sinf(yaw);
    const float sin_pitch=.48480962f,cos_pitch=.87461971f,f=101.8598f;
    float dx=0,dy=0,da=0;
    int count=0;
    int begin=(int)floorf(travel/GRID);
    for(int row=44;row<=110;row+=6){
        float r=row-59.5f;
        float scale=.290f/(sin_pitch*f+cos_pitch*r);
        float fx=.092f+scale*(cos_pitch*f-sin_pitch*r);
        for(int edge=0;edge<2;edge++){
            int x=edge?v->right[row]:v->left[row];
            if(x<2 || x>SC_W-3)continue;
            float fy=-(x+(edge?.5f:-.5f)-94.f)*scale;
            float relx=c*fx-s*fy,rely=s*fx+c*fy;
            Pt q={est.x+relx,est.y+rely};
            float best=1.f,nx=0,ny=0;
            for(int k=begin-2;k<=begin+50;k++){
                Pt p=node(k);
                float d=sq(q.x-p.x)+sq(q.y-p.y);
                if(d<best){best=d;nx=q.x-p.x;ny=q.y-p.y;}
            }
            float dist=sqrtf(best),error=HALF_ROAD-dist;
            if(fabsf(error)>.048f || dist<.01f)continue;
            nx/=dist;ny/=dist;
            dx+=error*nx;dy+=error*ny;da+=error*(relx*ny-rely*nx);
            count++;
        }
    }
    if(count>=5){
        est.x+=.13f*dx/count;est.y+=.13f*dy/count;
        yaw+=.12f*da/count;
    }
}

/* 入口到砖阵之前是直道。用多行中点分别测横向和偏航，抑制断路中的积分漂移。
 * 斑马线和砖块影响的行不参加，斜坡仅用小增益。 */
static void align_straight(const SCVision *v)
{
    float n=0,ss=0,sqf=0,sd=0,sfd=0;
    for(int r=47;r<=112;r+=2){
        if(v->mid2[r]<0)continue;
        float dv=r-59.5f;
        float scale=.290f/(101.8598f*.4848096f+dv*.8746197f);
        float fw=.092f+(101.8598f*.8746197f-dv*.4848096f)*scale;
        float w=(v->right[r]-v->left[r]+1)*scale;
        if(w<.33f || w>.59f)continue;
        float y=(v->mid2[r]*.5f-94.f)*scale;
        n+=1;ss+=fw;sqf+=fw*fw;sd+=y;sfd+=fw*y;
    }
    if(n<6)return;
    float den=n*sqf-ss*ss;
    if(den>.65f){
        float heading=sat((n*sfd-ss*sd)/den,-.18f,.18f);
        yaw+=.09f*sat(heading-atan2f(sinf(yaw),cosf(yaw)),-.05f,.05f);
    }
    float ey=(sd-ss*sinf(yaw))/n-est.y;
    est.y+=.19f*sat(ey,-.03f,.03f);
}
void sc_control(const SCInput *in,const SCVision *v,SCDrive *u)
{
    /* 平地直跑对照量尺和轮速积分。软轮胎的有效滚动半径小于标称半径。 */
    const float rolling_scale=.99264f;
    float wheel=.5f*rolling_scale*(in->left_mps+in->right_mps);
    if(initialized){
        float delta=.5f*(prev_rate+in->gyro_z)*in->dt;
        float ds=.5f*(prev_speed+wheel)*in->dt;
        float a=yaw+.5f*delta;
        est.x+=ds*cosf(a);est.y+=ds*sinf(a);yaw+=delta;
        travel+=ds;
    }
    prev_speed=wheel;prev_rate=in->gyro_z;initialized=1;
    float local=travel<0.f?travel:fmodf(travel,TOTAL);
    int fresh=!have_frame || ((uint32_t)(in->frame_id-last_frame)>0u &&
                      (uint32_t)(in->frame_id-last_frame)<0x80000000u);
    if(fresh && (uint32_t)(in->now_us-in->capture_us)<40000u){
        have_frame=1;last_frame=in->frame_id;
        /* 坡面不是水平面。障碍物边缘和环岛外的白路也不是当前路边。 */
        if(local>-.02f && local<6.43f)
            align_straight(v);
        if(local>=6.43f && local<PVC_END-.86f && !(v->flags&(SC_STRIPE|SC_BRICK)))
            correct_edges(v);
    }
    /* 将惯导估计局部投影回连续路径。这里的 est 是上面估出来的位置。 */
    int idx=(int)floorf(travel/GRID);float best=1.f,nearest=travel;
    for(int k=idx-5;k<=idx+6;k++){
        Pt a=node(k),b=node(k+1);
        float vx=b.x-a.x,vy=b.y-a.y;
        float part=sat(((est.x-a.x)*vx+(est.y-a.y)*vy)/(sq(vx)+sq(vy)+1e-10f),0,1);
        float d=sq(a.x+part*vx-est.x)+sq(a.y+part*vy-est.y);
        if(d<best){best=d;nearest=(k+part)*GRID;}
    }
    travel=nearest;local=travel<0.f?travel:fmodf(travel,TOTAL);
    int gap=local>PVC_END-.47f;
    Pt target=at(travel+(gap?.205f:.232f));
    float x=target.x-est.x,y=target.y-est.y;
    float left=-x*sinf(yaw)+y*cosf(yaw);
    u->steer_rad=atan2f(.328f*left,sq(x)+sq(y));
    u->speed_mps=gap?.50f:(local>1.28f&&local<3.47f)?.56f:.69f;
    u->stop=(best>.055f || (uint32_t)(in->now_us-in->capture_us)>110000u);
}

