#include "speed_pid.h"
#include "board.h"
#include <string.h>
#include <math.h>
#if defined(__FAST_MATH__)
#error "Disable fast-math for nonfinite checks"
#endif
void qj_speed_init(QJLoops *s){if(s)memset(s,0,sizeof *s);}
static float clip(float x,float lim){return fminf(fmaxf(x,-lim),lim);}
static int advance_one(QJLoop *s,const QJGains *c,QJWheel *out,float ref,int32_t ticks,
                       float mpc,uint32_t us)
{
    float raw=qj_mps(ticks,mpc,us);
    if(!(fabsf(ref)<=5.f && fabsf(raw)<60.f))return 0;
    float dt=(float)us*1.e-6f;
    float change=dt/(dt+c->tau_speed)*(raw-s->measured);
    s->measured+=change;
    s->derivative+=(change/dt-s->derivative)*dt/(dt+c->tau_d);
    float err=ref-s->measured;
    float p=c->kp*err;
    float d=-c->kd*s->derivative;  /* 对测量值微分，避免设定阶跃直接产生微分冲击 */
    float sum=clip(s->sum+c->ki*err*dt,c->max_integral);
    float wanted=p+sum+d;
    if(!isfinite(wanted))return 0;
    if((wanted>c->max_torque && err>0.f)||(wanted< -c->max_torque && err<0.f))
        sum=s->sum;                /* 饱和时允许朝脱离饱和方向积分 */
    s->sum=sum;
    float applied=clip(p+sum+d,c->max_torque);
    *out=(QJWheel){raw,s->measured,err,p,sum,d,applied,(uint32_t)(fabsf(wanted)>=c->max_torque)};
    return 1;
}
uint32_t qj_speed_step(QJLoops *s,const QJGains *c,const QJWheelInput *u,QJPair *y)
{
    if(!y)return 1;
    memset(y,0,sizeof *y);
    if(!s||!c||!u || !u->elapsed_us || u->elapsed_us>50000u ||
       !(isfinite(c->kp)&&c->kp>=0.f && isfinite(c->ki)&&c->ki>=0.f &&
         isfinite(c->kd)&&c->kd>=0.f && c->max_torque>0.f && isfinite(c->max_torque) &&
         c->max_integral>=0.f && c->max_integral<=c->max_torque &&
         c->tau_speed>=0.f && isfinite(c->tau_speed) && c->tau_d>=0.f && isfinite(c->tau_d))){
        qj_speed_init(s);return 1;
    }
    if(!advance_one(&s->left,c,&y->left,u->left_ref,u->left_delta,c->left_m_per_count,u->elapsed_us)||
       !advance_one(&s->right,c,&y->right,u->right_ref,u->right_delta,c->right_m_per_count,u->elapsed_us)){
        memset(y,0,sizeof *y);qj_speed_init(s);return 2;
    }
    return 0;
}

