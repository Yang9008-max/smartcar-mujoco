/* 相机黑屏后的额外制动斜率对照。仅供桌面试验，须另行编译此文件。
 * 位于 qj_step 和轮速环之间，不更改驾驶器的故障锁存逻辑。 */
#include "port/board.h"
#include <math.h>
typedef struct {float last_mps; unsigned int braking;} StopLab;

unsigned int stop_lab_step(StopLab *state,const QJCal *cal,const SCInput *s,
                           QJResult *out,float rate)
{
    /* 与 pilot_vision.h 的 PV_HALT 对应。正常行驶和正常终点停车原样通过。 */
    if(!state||!cal||!s||!out||!(rate>0.f && rate<=6.f))return QJ_BAD_CAL;
    if(out->fault)return out->fault;
    if(out->vision.flags&(1<<14))state->braking=1;
    if(state->braking){
        float v=fmaxf(0.f,state->last_mps-rate*s->dt);
        v=fminf(v,out->request.speed_mps);
        if(out->request.stop || v<.015f){v=0.f;out->request.stop=1;}
        out->request.speed_mps=v;
        unsigned int err=qj_mix(cal,&out->request,&out->target);
        if(err)return err;
    }
    state->last_mps=out->request.stop?0.f:out->request.speed_mps;
    return QJ_OK;
}
