/* 赛后或车上旁路记录。只读相机时间戳、轮速、Z 轴角速度，不写车辆指令。 */
#ifndef QJ_TURN_METER_H
#define QJ_TURN_METER_H
#include "controller/smartcar.h"
#ifdef __cplusplus
extern "C" {
#endif
/* 位掩码，可同时成立。1 表示速度、角速度和横向加速度估计可用。
 * 2 表示速度绝对值达到 0.30 m/s，可计算曲率。4 表示图像时间差不超过
 * 90 ms，可估计这一段行程。返回 0 时整条数据无效。 */
enum { QJ_MOTION_OK=1, QJ_CURVE_OK=2, QJ_FRAME_OK=4 };
typedef struct {
    float mps;               /* 后轴中心的估计速度 */
    float yaw_rate_rad_s;    /* 扣除静止零偏，左转为正 */
    float k_inv_m;           /* 当前运动的有符号曲率，低速时无效 */
    float ay_mps2;           /* v * omega，近似平面匀速转弯的横向加速度 */
    float frame_travel_m;    /* 图像曝光至现在，按当前速度近似 */
} QJTurn;
unsigned qj_turn_meter(const SCInput *in,float gyro_bias_rad_s,QJTurn *out);
#ifdef __cplusplus
}
#endif
#endif
