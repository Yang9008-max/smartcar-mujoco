#ifndef QJ_SPEED_PID_H
#define QJ_SPEED_PID_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* 0=左后轮，1=右后轮。输出轮轴力矩 N m，不能直接写占空比。 */
typedef struct {
    float kp,ki,kd;
    float max_torque,max_integral,tau_speed,tau_d;
    float left_m_per_count,right_m_per_count; /* 按编码器安装方向带符号 */
} QJGains;
typedef struct {
    float left_ref,right_ref;
    int32_t left_delta,right_delta;
    uint32_t elapsed_us;
} QJWheelInput;
typedef struct {
    float raw,mps,error,p,i,d,torque;
    uint32_t limited;
} QJWheel;
typedef struct { QJWheel left,right; } QJPair;
typedef struct { float sum,measured,derivative; } QJLoop;
typedef struct { QJLoop left,right; } QJLoops;
void qj_speed_init(QJLoops *state);
uint32_t qj_speed_step(QJLoops *state,const QJGains *cfg,const QJWheelInput *input,QJPair *out);
#ifdef __cplusplus
}
#endif
#endif

