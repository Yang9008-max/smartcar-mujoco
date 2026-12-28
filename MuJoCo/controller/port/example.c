/* 便携算法接入示例。无 GPIO 副作用，不是可烧录固件。
 * 视觉任务和驱动任务之间使用一次性原子快照或短临界区传递 Command。
 * 下例没有实现抢占、定时器中断和任何硬件保护。
 */
#include "board.h"
#include "speed_pid.h"
#include "drive_voltage.h"
#include <math.h>
#include <string.h>

typedef struct {
    QJTarget target;
    uint32_t completed_us,valid;
} Command;
typedef struct {
    QJLoops speed;
    uint32_t fault;
} DriveState;
typedef struct {
    QJVoltage pwm;
    uint32_t servo_us,enable;
} Actuation;

/* 只在驱动关闭且两任务都没有运行时初始化。cal 必须来自实测。 */
uint32_t example_begin(const QJCal *cal, DriveState *state,Command *published)
{
    if(!state || !published)return QJ_SENSOR;
    memset(published,0,sizeof *published);
    qj_speed_init(&state->speed);
    state->fault=qj_begin(cal);
    return state->fault;
}
/* 100 Hz。用 frame_id、capture_us 标识同一帧。返回之后再释放 DMA 缓冲。 */
uint32_t example_image(const uint8_t *gray,const SCInput *imu_encoder,
                       uint32_t (*clock_us)(void),Command *next,QJResult *result)
{
    if(!next)return QJ_SENSOR;
    memset(next,0,sizeof *next);
    if(!clock_us || !imu_encoder || !result){qj_disarm();return QJ_SENSOR;}
    uint32_t rc=qj_step(gray,NULL,imu_encoder,result);
    if(rc)return rc;
    next->completed_us=clock_us();
    if(qj_expired(next->completed_us,imu_encoder->capture_us)){
        qj_disarm();return QJ_WATCHDOG;
    }
    next->target=result->target;next->valid=1;return QJ_OK;
}
/* 500 Hz。接到失效、超时、急停或 ADC 故障必须由 BSP 关断驱动并锁存。
 * 正常 stop 的左右目标为 0，先走速度环制动，静止后由 BSP 解除使能。
 * ADC 状态应包含所选硬件的欠压、过压、限流、过温等判据。 */
uint32_t example_tick(DriveState *state, const Command *snapshot,
                      const QJGains *gains,const QJMotorSpec *spec,
                      uint32_t now_us,uint32_t elapsed_us,int32_t dl,int32_t dr,
                      float bus_v,uint32_t hardware_ok,Actuation *out)
{
    if(!out)return QJ_SENSOR;
    memset(out,0,sizeof *out);
    if(!state)return QJ_SENSOR;
    if(state->fault)return state->fault;
    if(!hardware_ok || !isfinite(bus_v))return state->fault=QJ_SENSOR;
    if(!snapshot || !snapshot->valid || qj_expired(now_us,snapshot->completed_us))
        return state->fault=QJ_WATCHDOG;
    if(elapsed_us<1000 || elapsed_us>4000)return state->fault=QJ_CLOCK;
    QJTarget q=snapshot->target;
    QJWheelInput u={q.brake?0.f:q.left_mps,q.brake?0.f:q.right_mps,dl,dr,elapsed_us};
    QJPair wheels;
    if(qj_speed_step(&state->speed,gains,&u,&wheels) ||
       qj_voltage(spec,&wheels,&bus_v,&out->pwm))return state->fault=QJ_SENSOR;
    out->servo_us=q.servo_us;
    out->enable=1;
    return QJ_OK;
}

