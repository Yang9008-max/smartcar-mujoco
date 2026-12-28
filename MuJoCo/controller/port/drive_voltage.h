#ifndef QJ_DRIVE_VOLTAGE_H
#define QJ_DRIVE_VOLTAGE_H
#include "speed_pid.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    float radius_m,gear,efficiency,k_si,resistance_ohm,max_current_a,max_duty;
} QJMotorSpec;
typedef struct { float left_duty,right_duty; uint32_t limited; } QJVoltage;
/* H 桥平均电压前馈。输入测得的母线电压与编码器滤波值，输出有符号占空比。
 * 不能替代硬件限流、欠压保护或停车逻辑。 */
uint32_t qj_voltage(const QJMotorSpec *motor,const QJPair *wheels,const float *bus_v,QJVoltage *out);
#ifdef __cplusplus
}
#endif
#endif

