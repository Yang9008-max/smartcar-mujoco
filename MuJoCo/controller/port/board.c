/* C99，无操作系统依赖。故障锁存，只有操作员重新发车才调用 qj_begin。 */
#include "board.h"
#include "../cycle.h"
#include <math.h>
#if defined(__FAST_MATH__)
#error "This port checks NaN/Inf. Disable fast-math."
#endif
#ifdef QJ_GRAY_ONLY
extern int qj_gray_driver_v1(void);
#endif
static struct {
    QJCal cal;
    uint32_t status,previous_us,last_fresh_us,last_id,previous_capture_us;
    int active,received,braked;
} qj;

static int valid_cal(const QJCal *c)
{
    if(!c)return 0;
#ifdef QJ_SPORT_SIM
    const float max_wheel=4.8f;  /* 单独的仿真工况，参数未经硬件标定。 */
#else
    const float max_wheel=4.f;
#endif
    if(!(c->wheelbase_m>=.10f && c->wheelbase_m<=.35f &&
         c->rear_track_m>=.10f && c->rear_track_m<=.35f &&
         c->left_rad>.01f && c->left_rad<=.60f &&
         c->right_rad>.01f && c->right_rad<=.60f &&
         c->wheel_limit_mps>0.f && c->wheel_limit_mps<=max_wheel))return 0;
    if(c->left_us<100 || c->right_us<100 || c->left_us>5000 || c->right_us>5000)return 0;
    return (c->left_us<c->center_us && c->center_us<c->right_us) ||
           (c->left_us>c->center_us && c->center_us>c->right_us);
}
static int finite_inputs(const SCInput *s)
{
    return isfinite(s->gyro_x)&&isfinite(s->gyro_y)&&isfinite(s->gyro_z)&&
           isfinite(s->accel_x)&&isfinite(s->accel_y)&&isfinite(s->accel_z)&&
           isfinite(s->left_mps)&&isfinite(s->right_mps)&&isfinite(s->steer_rad)&&
           isfinite(s->beacon_rad)&&isfinite(s->dt);
}
float qj_mps(int32_t ticks,float signed_metres_per_tick,uint32_t elapsed_us)
{
    if(!elapsed_us || !isfinite(signed_metres_per_tick) || !signed_metres_per_tick)return NAN;
    return (float)ticks*signed_metres_per_tick*(1e6f/(float)elapsed_us);
}
float qj_rad_s(float dps){return dps*.017453292519943295f;}
uint32_t qj_expired(uint32_t now_us,uint32_t last_us){return (uint32_t)(now_us-last_us)>90000u;}

uint32_t qj_mix(const QJCal *c,const SCDrive *d,QJTarget *v)
{
    if(!v)return QJ_SENSOR;
    memset(v,0,sizeof *v);v->brake=1;
    if(!valid_cal(c))return QJ_BAD_CAL;
    if(!d || !isfinite(d->speed_mps)||!isfinite(d->steer_rad)||fabsf(d->speed_mps)>20.f)
        return QJ_ALGORITHM;
    float a=fminf(c->left_rad,fmaxf(-c->right_rad,d->steer_rad));
    float u=d->stop?0.f:d->speed_mps;
    /* 单前轮左正，左转时内侧左后轮更慢。先限转角，再按相同比例限速。 */
    float k=(.5f*c->rear_track_m/c->wheelbase_m)*tanf(a);
    float l=u*(1.f-k),r=u*(1.f+k);
    float peak=fmaxf(fabsf(l),fabsf(r));
    float s=peak>c->wheel_limit_mps?c->wheel_limit_mps/peak:1.f;
    v->left_mps=l*s;v->right_mps=r*s;v->steer_rad=a;
    float alpha=a>=0.f?a/c->left_rad:-a/c->right_rad;
    float end=(float)(a>=0.f?c->left_us:c->right_us);
    v->servo_us=(uint32_t)((float)c->center_us+alpha*(end-(float)c->center_us)+.5f);
    v->limited=(s<1.f || d->steer_rad!=a);v->brake=(d->stop!=0);
    return QJ_OK;
}
void qj_disarm(void)
{
    memset(&qj,0,sizeof qj);
    qj.status=QJ_DISARMED;
}
uint32_t qj_begin(const QJCal *cal)
{
    qj_disarm();
    if(!valid_cal(cal))return qj.status=QJ_BAD_CAL;
#ifdef QJ_GRAY_ONLY
    if(qj_gray_driver_v1()!=1)return qj.status=QJ_CAMERA;
#endif
    qj.cal=*cal;sc_reset();qj.active=1;
    return qj.status=QJ_OK;
}
static uint32_t fault(QJResult *out,uint32_t code)
{
    qj.active=0;qj.status=code;
    if(out){
        memset(out,0,sizeof *out);out->fault=code;
        out->target.brake=1;out->request.stop=1;
        out->vision.look_y=87;out->vision.threshold=-1;
        for(int i=0;i<SC_H;i++)out->vision.mid2[i]=out->vision.left[i]=out->vision.right[i]=-1;
    }
    return code;
}
uint32_t qj_step(const uint8_t *gray,const uint8_t *rgb,const SCInput *s,QJResult *out)
{
    if(!qj.active)return fault(out,qj.status?qj.status:QJ_DISARMED);
    if(!out || !s || !finite_inputs(s))return fault(out,QJ_SENSOR);
    if(!gray)return fault(out,QJ_CAMERA);
#ifdef QJ_GRAY_ONLY
    rgb=NULL;
#else
    if(!rgb)return fault(out,QJ_CAMERA);
#endif
    if(s->dt<=0 || s->dt>.090f)return fault(out,QJ_CLOCK);
    if(qj_expired(s->now_us,s->capture_us))return fault(out,QJ_CAMERA);
    if(qj.received){
        uint32_t delta=s->now_us-qj.previous_us;
        if(!delta||qj_expired(s->now_us,qj.previous_us))return fault(out,QJ_WATCHDOG);
        if(fabsf(s->dt-(float)delta*1.e-6f)>.0005f)return fault(out,QJ_CLOCK);
        if(s->frame_id==qj.last_id){
            if(s->capture_us!=qj.previous_capture_us || qj_expired(s->now_us,qj.last_fresh_us))
                return fault(out,QJ_CAMERA);
        }else{
            uint32_t seq=s->frame_id-qj.last_id,stamp=s->capture_us-qj.previous_capture_us;
            if(seq>=0x80000000u || !stamp || stamp>=0x80000000u)return fault(out,QJ_CAMERA);
            qj.last_fresh_us=s->now_us;
        }
    }else qj.last_fresh_us=s->now_us;
    qj.received=1;qj.last_id=s->frame_id;qj.previous_us=s->now_us;
    qj.previous_capture_us=s->capture_us;
    qj_cycle(gray,rgb,s,&out->vision,&out->request);
    if(out->vision.look_y<0||out->vision.look_y>=SC_H||!isfinite(out->vision.error_px)||
       !isfinite(out->vision.confidence))return fault(out,QJ_ALGORITHM);
    /* 控制器已经请求制动后不会因下一帧图像恢复而自行重启。 */
    if(qj.braked && !out->request.stop)return fault(out,QJ_STOPPED);
    if(out->request.stop)qj.braked=1;
    uint32_t rc=qj_mix(&qj.cal,&out->request,&out->target);
    if(rc)return fault(out,rc);
    out->fault=0;return QJ_OK;
}

