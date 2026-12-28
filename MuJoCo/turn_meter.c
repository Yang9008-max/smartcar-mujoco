#include "turn_meter.h"
#include <math.h>

unsigned qj_turn_meter(const SCInput *in,float bias,QJTurn *out)
{
    if(!out)return 0;
    *out=(QJTurn){0};
    if(!in || !isfinite(in->left_mps) || !isfinite(in->right_mps) ||
       !isfinite(in->gyro_z) || !isfinite(bias))return 0;
    float v=.5f*in->left_mps+.5f*in->right_mps;
    float w=in->gyro_z-bias;
    float k=fabsf(v)>=.30f ? w/v : 0.f;
    if(!isfinite(k) || !isfinite(w) || !isfinite(v*w))return 0;
    unsigned ok=QJ_MOTION_OK;
    out->mps=v;out->yaw_rate_rad_s=w;out->ay_mps2=v*w;
    /* 0.30 m/s 仅是本观测器避免除以小数的门限。 */
    if(fabsf(v)>=.30f){
        out->k_inv_m=k;
        ok|=QJ_CURVE_OK;
    }
    uint32_t age=in->now_us-in->capture_us;
    if(age<=90000u){
        out->frame_travel_m=v*((float)age*1.e-6f);
        ok|=QJ_FRAME_OK;
    }
    return ok;
}
