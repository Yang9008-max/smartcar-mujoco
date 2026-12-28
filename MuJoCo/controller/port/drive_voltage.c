#include "drive_voltage.h"
#include <math.h>
#include <string.h>
#ifdef __FAST_MATH__
#error "Disable fast-math for nonfinite checks"
#endif
static float clip_d(float x,float lim){return fminf(lim,fmaxf(-lim,x));}
static float request(const QJMotorSpec *m,const QJWheel *w,float vbus,uint32_t *flag)
{
    float amps=w->torque/(m->efficiency*m->gear*m->k_si);
    float back_emf=m->k_si*m->gear*w->mps/m->radius_m;
    float want=(back_emf+m->resistance_ohm*clip_d(amps,m->max_current_a))/vbus;
    if(fabsf(want)>m->max_duty || fabsf(amps)>m->max_current_a)*flag=1;
    return clip_d(want,m->max_duty);
}
uint32_t qj_voltage(const QJMotorSpec *m,const QJPair *w,const float *v,QJVoltage *out)
{
    if(!out)return 1;
    memset(out,0,sizeof *out);
    if(!m||!w||!v || !(*v>=1.f && *v<=60.f && m->radius_m>.001f && m->radius_m<.2f &&
        m->gear>.1f && m->gear<200.f && m->efficiency>.01f && m->efficiency<=1.f &&
        m->k_si>.00001f && m->k_si<=1.f && m->resistance_ohm>.001f && m->resistance_ohm<100.f &&
        m->max_current_a>.01f && m->max_current_a<=100.f && m->max_duty>0.f && m->max_duty<=1.f &&
        fabsf(w->left.mps)<60.f && fabsf(w->right.mps)<60.f &&
        fabsf(w->left.torque)<5.f && fabsf(w->right.torque)<5.f))return 1;
    out->left_duty =request(m,&w->left, *v,&out->limited);
    out->right_duty=request(m,&w->right,*v,&out->limited);
    return 0;
}

