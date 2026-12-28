/* 第二份可替换的纯视觉例子。仅使用相机，局部循迹与失效停车。
 * 用平面几何把单侧路沿沿法线平移。没有赛道表，不承担换环及断路导航。
 * 标定基于标准版相机，改变相机或路宽后要重新量参数。
 */
#include "smartcar.h"
#include "../../vision_lab/vision.h"
#include <math.h>
#include <string.h>

enum { FIRST=39, LAST=114, LOOK=87 };
static float scale[SC_H],forward[SC_H];
static float last_angle,blind_time;
static uint32_t handled;
static int received;
static float clamp_f(float x,float lo,float hi){return x<lo?lo:x>hi?hi:x;}
static float left_m(int x,int y){return (94.f-x)*scale[y];}
static float sq(float x){return x*x;}

void sc_reset(void)
{
    for(int y=FIRST;y<=LAST;++y){
        float f=101.8598f, s=.48480962f, c=.87461971f, v=y-59.5f;
        scale[y]=.290f/(f*s+v*c);
        forward[y]=.092f+scale[y]*(f*c-v*s);
    }
    last_angle=blind_time=0.f;received=0;handled=0;
}

/* 把第 y 行附近同一侧路沿拟合成局部直线，跳过断裂点。
 * 地面坐标 X 向前，Y 向左。right_side=1 时向左内移半个路宽。
 * 把偏移后的点沿当前切向补到同一个前瞻距离。 */
static int center_sample(const int16_t *edge,int y,int right_side,float *answer,float *w)
{
    if(edge[y]<0)return 0;
    float ax=0,ay=0,ax2=0,axy=0,ay2=0;
    int n=0;
    float x0=forward[y],y0=left_m(edge[y],y);
    int start=y-7<FIRST?FIRST:y-7,end=y+7>LAST?LAST:y+7;
    for(int k=start;k<=end;k++){
        if(edge[k]<0)continue;
        float x=forward[k]-x0,z=left_m(edge[k],k)-y0;
        if(fabsf(z)>2.3f*fabsf(x)+.018f)continue;
        ax+=x;ay+=z;ax2+=x*x;ay2+=z*z;axy+=x*z;n++;
    }
    if(n<9)return 0;
    float den=ax2-ax*ax/n;
    if(den<.0001f)return 0;
    float slope=(axy-ax*ay/n)/den;
    float residual=ay2-ay*ay/n-slope*slope*den;
    if(fabsf(slope)>1.9f || residual/n>.000065f)return 0;
    float b=y0+(ay-slope*ax)/n;
    float len=sqrtf(1.f+slope*slope);
    float off=(right_side?1.f:-1.f)*.230f;
    float cx=x0-off*slope/len;
    float cy=b+off/len;
    float dx=forward[LOOK]-cx;
    if(fabsf(dx)>.079f)return 0;
    *answer=cy+slope*dx;
    *w=sq(1.f-fabsf(dx)/.08f);
    return fabsf(*answer)<.23f;
}
static int estimate(const int16_t *line,int right,float *mean)
{
    float sum=0,w=0;
    int n=0;
    for(int y=FIRST;y<=LAST;y++){
        float val,weight;
        if(!center_sample(line,y,right,&val,&weight))continue;
        sum+=weight*val;w+=weight;n++;
    }
    if(n<4 || w<.95f)return 0;
    *mean=sum/w;
    return 1;
}

void sc_vision(const uint8_t g[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in,SCVision *v)
{
    int t=otsu((const uint8_t *)g,FIRST,LAST);
    v->threshold=t;v->look_y=LOOK;
    if(t<0 || (uint32_t)(in->now_us-in->capture_us)>90000u)return;
    int striped=0,red=0,wide=0;
    for(int y=LAST;y>=FIRST;y--){
        uint8_t row[SC_W];int jumps=0;
        for(int x=0;x<SC_W;x++){
            const uint8_t *p=rgb[y][x];
            int brick=(p[0]>80 && p[0]>1.8f*p[1] && p[0]>1.8f*p[2]);
            red+=brick;
            /* 红色只辅助保持路面连通，不能据此认为障碍处可以通行。 */
            row[x]=(uint8_t)(g[y][x]>t || brick);
            if(x>0 && row[x]!=row[x-1])jumps++;
        }
        if(jumps>9){striped++;continue;}
        int l=-1,r=-1;
        if(!scan_one_row(row,94,0,&l,&r))continue;
        if(r-l<16)continue;
        if(l<=1 && r>=SC_W-2){wide++;continue;}
        if(l>1)v->left[y]=(int16_t)l;else v->flags|=SC_CLIPPED;
        if(r<SC_W-2)v->right[y]=(int16_t)r;else v->flags|=SC_CLIPPED;
        if(l>1 && r<SC_W-2){
            float measured=(r-l+1)*scale[y];
            if(measured>.32f && measured<.61f)v->mid2[y]=(int16_t)(l+r);
            else if(measured>=.61f)wide++;
        }
    }
    if(striped>=3)v->flags|=SC_STRIPE;
    if(red>40)v->flags|=SC_BRICK;
    if(wide>=4)v->flags|=SC_WIDE;
    float left=0,right=0;
    int a=estimate(v->left,0,&left),b=estimate(v->right,1,&right);
    /* 两条边都在时优先保留中点。斜坡上单应假设不成立，左右对称性仍可利用。 */
    float mid=0.f,wt=0.f;
    for(int y=LOOK-4;y<=LOOK+4;y++){
        if(v->mid2[y]<0)continue;
        float weight=5-fabsf((float)(y-LOOK));
        mid+=weight*(v->mid2[y]*.5f-94.f);wt+=weight;
    }
    if(wt>=15 && !(v->flags&SC_WIDE)){
        v->valid=1;v->error_px=mid/wt;v->confidence=wt/25.f;
    }else if(a && b && fabsf(left-right)<.047f){
        v->valid=1;v->error_px=-.5f*(left+right)/scale[LOOK];v->confidence=.78f;
    }else if(a!=b && !(v->flags&SC_WIDE)){
        v->valid=1;v->error_px=-(a?left:right)/scale[LOOK];v->confidence=.54f;
    }
    if(!v->valid && !striped && !wide && !red)v->flags|=SC_GAP_CANDIDATE;
}

void sc_control(const SCInput *in,const SCVision *v,SCDrive *u)
{
    int fresh=!received || ((uint32_t)(in->frame_id-handled)>0u &&
                          (uint32_t)(in->frame_id-handled)<0x80000000u);
    if(fresh){received=1;handled=in->frame_id;}
    if(fresh && v->valid){
        float left=-v->error_px*scale[LOOK];
        float angle=atan2f(.328f*left,sq(forward[LOOK])+sq(left));
        float blend=clamp_f(in->dt/.045f,.2f,1.f);
        last_angle+=blend*(angle-last_angle);blind_time=0;
    }else blind_time+=in->dt;
    u->speed_mps=v->valid?.56f:.37f;
    u->steer_rad=last_angle;
    u->stop=blind_time>.19f;
}
