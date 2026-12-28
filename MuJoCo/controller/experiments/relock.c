/* 基于 calibrated.c。一圈后重新见到入口白带，拟合入口方向和横向偏移。
 * 不用真值、帧号、时长、特定地图或现场坐标。保留原有的四帧及 16 cm 门限。
 * 假设短断口返回同一直入口，底部刚被白带覆盖，相机安装与平地标定一致。 */
#define PV_RELOCK 1
#include "calibrated.c"

enum { Z_RELOCK=1<<23 };

static void relock(const SCInput *in,SCVision *v)
{
    /* 只在满足 REACQUIRE -> TRACK_ROAD 条件的这一帧尝试。
     * 斑马线可能同时在远处出现，read_road 已剔除多跳变的行。 */
    if(p.mode!=REACQUIRE || !p.fresh || obs.bottom<11 ||
       p.path<=p.stop_at-.38f || fabsf(in->gyro_z)>.18f || tr.entry_n<4)return;

    /* 车体系 X 向前、Y 向左。分别投影到地面，再拟合 Y=kX+b。
     * 左右真实边必须都在视野中，排除补线、过宽的岔口和过窄的条纹。 */
    float sx=0,sy=0,sxx=0,sxy=0,syy=0,xlo=1,xhi=0;
    int n=0;
    for(int r=PV_FIRST;r<=PV_LAST;r++){
        float x=forward_x[r];
        if(x<.31f || x>.67f || v->mid2[r]<0 || v->left[r]<0 || v->right[r]<0)continue;
        float width=(v->right[r]-v->left[r]+1)*metres[r];
        if(width<.405f || width>.55f)continue;
        float y=lateral_y(.5f*v->mid2[r],r);
        xlo=fminf(xlo,x);xhi=fmaxf(xhi,x);
        sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;syy+=y*y;n++;
    }
    if(n<18 || xhi-xlo<.20f)return;
    float den=sxx-sx*sx/n;
    if(den<.01f)return;
    float k=(sxy-sx*sy/n)/den,b=(sy-k*sx)/n;
    float mse=(syy-sy*sy/n-k*k*den)/n;
    if(fabsf(k)>.16f || fabsf(b)>.12f || mse>square_p(.005f))return;

    /* 直线朝左倾斜，说明车头相对直线偏右。入口底边此时仅近似
     * 位于第 111 行。用图像年龄把曝光时估计外推到控制时刻。 */
    float age=(uint32_t)(in->now_us-in->capture_us)*1e-6f;
    float yaw=-atanf(k),ds=p.last_speed*age;
    tr.pos.y=-b*cosf(yaw)+ds*sinf(yaw);
    tr.pos.x=tr.entry_x+(ds-forward_x[111])*cosf(yaw);
    p.yaw=yaw+in->gyro_z*age;
    p.lock=0;
    /* 这一步不改累计行程 p.path，也不清除计圈与已观测的入口间距。 */
    v->flags|=Z_RELOCK;
}
