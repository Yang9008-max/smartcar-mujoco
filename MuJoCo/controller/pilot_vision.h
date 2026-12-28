/* Local camera evidence for pilot.c, independent of world pose, route and clock.
 * All lengths are metres in a car-fixed plane. First index = row (down).
 * This header contains static functions for a single translation unit. */
#ifndef PILOT_VISION_H
#define PILOT_VISION_H
#include "smartcar.h"
#include "../../vision_lab/vision.h"
#include <math.h>
#include <string.h>

/* 尺寸、角度须独立测量。此处不从仿真器读取相机内外参。 */
#include "port/profile.h"
#ifndef PV_MONO
#define PV_MONO 0
#endif
#ifndef PV_FIXED_HOLD
#define PV_FIXED_HOLD 0
#endif

enum { PV_FIRST=35, PV_LAST=114, PV_LOOK=87, PV_TOP=10, PV_BOTTOM=75 };
enum { PV_LEFT=32,PV_RIGHT=64,PV_TURNING=128,PV_TRANSFER=256,PV_EXIT=512,PV_APPROACH=1024,
       PV_BOTH=2048,PV_LONG=4096,PV_START=8192,PV_HALT=16384,PV_REJOIN=32768 };
typedef struct {
    /* Distance to the termination of a straight, or zero when unconfirmed. */
    float end_m;
    /* Signed spacing of two parallel portals as seen at start. */
    float spacing;
    /* Tangency distance and radius per side, [0] left and [1] right. */
    float ahead[2], radius[2];
    int stripe, red, wide, bottom, transverse, center_white, blue,usable;
} Evidence;
static uint8_t pavement[SC_H][SC_W];
#ifdef PV_DEBUG
/* 仅教学导出版本留一份分割过程。常规 pilot.c 不占用这块内存。 */
static uint8_t classes[SC_H][SC_W];
static float island_y[2];
#endif
static float metres[SC_H],forward_x[SC_H];
static float square_p(float x){return x*x;}
static float clip_p(float x,float low,float high){return x<low?low:x>high?high:x;}
static float lateral_y(float column,int row){return (94.0f-column)*metres[row];}

static void optical_setup(void)
{
    /* Ground plane camera model. Recalibrate if pose, FOV or size changes. */
    const float rad=.01745329252f;
    const float f=60.f/tanf(.5f*PV_FOV*rad),s=sinf(PV_PITCH*rad),c=cosf(PV_PITCH*rad);
    for(int y=PV_TOP;y<SC_H;y++){
        float dv=y-59.5f;
        float denom=f*s+dv*c;
        metres[y]=denom>1.f?(PV_HEIGHT-.00045f)/denom:1.f;
        forward_x[y]=PV_CAM_X+(f*c-dv*s)*metres[y];
    }
}

/* At the starting position look for two parallel white segments with roughly
 * equal apparent widths. Measuring the difference cancels part of the yaw error.
 * An adjacent strip is a hypothesis. It does not establish a safe path. */
static float portal_spacing(void)
{
    float sum=0,single=0;int count=0,partial=0;
    for(int y=24;y<=33;y++){
        int l,r;
        if(!scan_one_row(pavement[y],94,0,&l,&r))continue;
        float w=(r-l+1)*metres[y];
        if(w<.36f||w>.56f)continue;
        for(int sign=-1;sign<=1;sign+=2){
            int i=sign<0?l-1:r+1;
            while(i>=0 && i<SC_W && !pavement[y][i])i+=sign;
            int u,v;
            if(!scan_one_row(pavement[y],i,0,&u,&v))continue;
            /* 环口贴在断口边时，邻道外沿可能被环岛扩宽或截出画面。
             * 只用两条相向内沿的净距 + 当前宽度估计中心距，出场时再核对航向和横移。 */
            if(u<=1||v>=SC_W-2){
                int gap=sign<0?l-v-1:u-r-1;
                float distance=w+gap*metres[y];
                if(distance>.63f && distance<.99f && abs(v-u)>10){
                    single+=sign<0?distance:-distance;partial++;
                }
                continue;
            }
            float span=(v-u+1)*metres[y],d=(l+r-u-v)*.5f*metres[y];
            if(fabsf(span-w)>.070f||fabsf(d)<.63f||fabsf(d)>.99f)continue;
            sum+=d;count++;
        }
    }
    return count>=4?sum/count:partial>=6?single/partial:0;
}

/* A straight, transverse cutoff. A lone missing centre seed is insufficient. */
static float detect_end(void)
{
    int lo=SC_H,hi=0,count=0;
    float result=0;
    for(int x=70;x<=118;x+=8){
        int y=PV_LAST;
        while(y>39 && pavement[y][x])--y;
        if(y<45||y>104)continue;
        int dark=0;
        for(int row=y;row>y-16;row--)dark+=!pavement[row][x];
        if(dark<15)continue;
        if(y<lo)lo=y;
        if(y>hi)hi=y;
        count++;result+=forward_x[y];
    }
    return count>=6 && hi-lo<=4 ?result/count:0;
}

/* 从车库接近入口时，白带在上、蓝布在下，与出口相反。 */
static float detect_start(void)
{
    float sum=0;
    int n=0,lo=SC_H,hi=0;
    for(int x=76;x<=112;x+=6){
        int y=PV_LAST;
        while(y>=40 && !pavement[y][x])y--;
        if(y<40||y>103)continue;
        int votes=0;
        for(int j=y-6;j<=y;j++)votes+=pavement[j][x]!=0;
        if(votes<6)continue;
        if(y>hi)hi=y;
        if(y<lo)lo=y;
        sum+=forward_x[y];n++;
    }
    return n>=5 && hi-lo<=5?sum/n:0;
}

/* Recover the desired centre from one visible boundary. Use a tangent fitted
 * over a small metric interval and displace it along its normal by half-width.
 * Neighbourhoods with abrupt changes or too little support vote zero. */
static int boundary_vote(const int16_t edge[SC_H],int right,float half,float *vote)
{
    float zsum=0,wt=0;
    for(int y=PV_FIRST+5;y<=PV_LAST-5;y++){
        if(edge[y]<1)continue;
        float sx=0,sy=0,sxx=0,sxy=0,syy=0;
        float x0=forward_x[y],y0=lateral_y(edge[y],y);
        int n=0;
        for(int k=y-5;k<=y+5;k++){
            if(edge[k]<1)continue;
            float x=forward_x[k]-x0,z=lateral_y(edge[k],k)-y0;
            if(fabsf(z)>fabsf(x)*2.3f+.014f)continue;
            sx+=x;sy+=z;sxx+=x*x;syy+=z*z;sxy+=x*z;n++;
        }
        if(n<9)continue;
        float den=sxx-sx*sx/n;
        if(den<.00008f)continue;
        float k=(sxy-sx*sy/n)/den;
        if(fabsf(k)>2.1f || (syy-sy*sy/n-k*k*den)>.000045f*n)continue;
        float dy=(right?half:-half)/sqrtf(1+k*k);
        float cx=x0-k*dy;
        float dx=forward_x[PV_LOOK]-cx;
        if(fabsf(dx)>.082f)continue;
        float z=y0+(sy-k*sx)/n+dy+k*dx;
        if(fabsf(z)>.24f)continue;
        float w=square_p(1-fabsf(dx)/.082f);
        zsum+=w*z;wt+=w;
    }
    if(wt<.80f)return 0;
    *vote=zsum/wt;
    return 1;
}

static void read_road(const uint8_t g[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
                      SCVision *v,Evidence *e,float half)
{
    /* RGB 用通道比例。纯灰度对照程序只看灰度缓冲，完全不读 RGB。 */
    (void)g;(void)rgb;v->threshold=-1;v->look_y=PV_LOOK;
#ifdef PV_DEBUG
    memset(classes,0,sizeof(classes));
    memset(island_y,0,sizeof(island_y));
#endif
#if PV_MONO
    int threshold=otsu((const uint8_t*)g,PV_TOP,PV_LAST);
    v->threshold=(int)clip_p((float)threshold,108.f,162.f);
#if defined(PV_PACE) && defined(PACE_SHADOW)
    /* 可选的暗光练习。只在本机标定的灰度区间内有成片中间亮度时启用。
     * 不读取天气、仿真光照或时间。保持原图，黑屏和过曝检测仍按原值。 */
    int middle=0;
    for(int row=0;row<SC_H;row++)
        for(int col=0;col<SC_W;col++)
            middle+=g[row][col]>=76 && g[row][col]<=105;
    if(middle>=685)v->threshold=PACE_SHADOW;
#endif
#endif
    for(int y=PV_TOP;y<SC_H;y++){
        int flips=0,last=0;
        for(int x=0;x<SC_W;x++){
#if PV_MONO
            int red=0,road=g[y][x]>v->threshold;
            e->usable+=g[y][x]>5 && g[y][x]<250;
            e->blue+=!road;
#else
            const uint8_t *c=rgb[y][x];
            e->usable+=c[2]>5 && c[2]<250;
            int red=c[0]>75 && c[0]>1.8f*c[1] && c[0]>1.8f*c[2];
            int road=c[0]>64 && 10*c[0]>=8*c[2];
            e->blue+=c[2]>c[0]+30;
#endif
            if(x>=84 && x<104)e->center_white+=road;
            pavement[y][x]=(uint8_t)road;
#ifdef PV_DEBUG
            classes[y][x]=(uint8_t)(red?3:road?2:1);
#endif
            if(y>=PV_FIRST)e->red+=red;
            flips+=road!=last;last=road;
        }
        if(y<PV_FIRST||y>PV_LAST)continue;
        if(flips>9){e->stripe++;continue;}
        int l,r;
        if(!scan_one_row(pavement[y],94,0,&l,&r) || r-l<12)continue;
        if(y>100)e->bottom++;
        if(l>1)v->left[y]=(int16_t)l;else v->flags|=SC_CLIPPED;
        if(r<SC_W-2)v->right[y]=(int16_t)r;else v->flags|=SC_CLIPPED;
        float expected=(r-l+1)*metres[y];
        if(l>1&&r<SC_W-2&&expected>.32f&&expected<.585f)
            v->mid2[y]=(int16_t)(l+r);
        if((l<=2&&r>=SC_W-3)||expected>.65f)e->wide++;
        if(l<=2&&r>=SC_W-3&&y>56&&y<=97)e->transverse++;
    }
    if(e->stripe>=3)v->flags|=SC_STRIPE;
    if(e->red>=30)v->flags|=SC_BRICK;
    if(e->wide>=6)v->flags|=SC_WIDE;
    if(!e->stripe && !e->red && e->bottom>=10)e->end_m=detect_end();
    if(e->end_m>0)v->flags|=SC_GAP_CANDIDATE;
    float sum=0,wt=0;
    for(int y=PV_LOOK-5;y<=PV_LOOK+5;y++)if(v->mid2[y]!=-1){
        int weight=6-abs(y-PV_LOOK);
        sum+=weight*(.5f*v->mid2[y]-94.f);wt+=weight;
    }
    if(wt>=16){
        v->valid=1;v->error_px=sum/wt;v->confidence=wt/36;return;
    }
    float ly=0,ry=0;
    int left=boundary_vote(v->left,0,half,&ly),right=boundary_vote(v->right,1,half,&ry);
    if(left&&right&&fabsf(ly-ry)<.045f){
        v->valid=1;v->confidence=.75f;v->error_px=-.5f*(ly+ry)/metres[PV_LOOK];
    }else if((left!=right) && e->transverse<6){
        v->valid=1;v->confidence=.54f;
        v->error_px=-(left?ly:ry)/metres[PV_LOOK];
    }
}

/* Find CLOSED blue components. A ring island is roughly round in metres, not
 * necessarily round in pixels. The label 2 is temporary; call this last. */
static void islands(Evidence *e)
{
    static uint16_t queue[(PV_BOTTOM-PV_TOP+1)*SC_W];
    for(int row=PV_TOP;row<=PV_BOTTOM;++row)for(int col=0;col<SC_W;++col){
        if(pavement[row][col])continue;
        int head=0,tail=1,clipped=0;
        float gx_min=10,gx_max=-10,gy_min=10,gy_max=-10;
        int top=SC_H,bottom=0;
        queue[0]=(uint16_t)(row*SC_W+col);pavement[row][col]=2;
        while(head<tail){
            int q=queue[head++],x=q%SC_W,y=q/SC_W;
            if(x==0||x==SC_W-1||y==PV_TOP||y==PV_BOTTOM)clipped=1;
            if(!clipped){
                float px=forward_x[y],py=lateral_y(x,y);
                if(px<gx_min)gx_min=px;
                if(px>gx_max)gx_max=px;
                if(py<gy_min)gy_min=py;
                if(py>gy_max)gy_max=py;
                if(y<top)top=y;
                if(y>bottom)bottom=y;
            }
            static const int addx[4]={-1,1,0,0},addy[4]={0,0,-1,1};
            for(int k=0;k<4;k++){
                int u=x+addx[k],w=y+addy[k];
                if(u<0||u>=SC_W||w<PV_TOP||w>PV_BOTTOM||pavement[w][u])continue;
                pavement[w][u]=2;queue[tail++]=(uint16_t)(w*SC_W+u);
            }
        }
        if(clipped || tail<100 || bottom-top<5)continue;
        float x=.5f*(gx_min+gx_max),y=.5f*(gy_min+gy_max);
        float rx=.5f*(gx_max-gx_min),ry=.5f*(gy_max-gy_min);
        if(x<1.02f||x>1.85f||fabsf(y)<.36f||fabsf(y)>.79f)continue;
        if(rx<.17f||ry<.22f||ry>.46f||fabsf(rx-ry)>.12f)continue;
        if(fabsf(fabsf(y)-ry-.23f)>.14f)continue;
        int side=y>0?0:1;
        e->ahead[side]=x;e->radius[side]=ry+.232f;
#ifdef PV_DEBUG
        island_y[side]=y;
        for(int j=0;j<tail;j++)classes[queue[j]/SC_W][queue[j]%SC_W]=(uint8_t)(4+side);
#endif
    }
}
#endif

