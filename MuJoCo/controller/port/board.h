#ifndef QJ_BOARD_H
#define QJ_BOARD_H
#include "../smartcar.h"
#ifdef __cplusplus
extern "C" {
#endif
/* 接口只返回目标。没有任何 GPIO、PWM、DMA 或定时器副作用。一个控制器仅有一份状态。 */
typedef struct {
    float wheelbase_m, rear_track_m;           /* 前后轴距，后轮中心距 */
    float left_rad, right_rad;                 /* 左、右最大可用轮角的绝对值 */
    float wheel_limit_mps;                     /* 任一后轮的绝对速度上限 */
    uint32_t left_us, center_us, right_us;      /* 左、回正、右三个实测脉宽 */
} QJCal;
typedef struct {
    float left_mps, right_mps, steer_rad;       /* 已换算、限幅的目标 */
    uint32_t servo_us, brake, limited;
} QJTarget;
typedef struct {
    SCVision vision;
    SCDrive request;
    QJTarget target;
    uint32_t fault;
} QJResult;
enum { QJ_OK=0, QJ_DISARMED=1, QJ_BAD_CAL=2, QJ_SENSOR=3, QJ_CLOCK=4,
       QJ_CAMERA=5, QJ_ALGORITHM=6, QJ_WATCHDOG=7, QJ_STOPPED=8 };

/* 首次使用和故障后都需要显式调用。先保持驱动关闭。 */
void qj_disarm(void);
uint32_t qj_begin(const QJCal *cal);
/* 输入左上角起，灰度 188*120。仅灰度专用构建允许 rgb=NULL。
 * 同一缓冲区在调用返回前不可交给 DMA 覆盖。 */
uint32_t qj_step(const uint8_t *gray,const uint8_t *rgb,const SCInput *in,QJResult *out);
/* 无图像时也需在独立驱动任务中检查最后一次提交的时间和停车标志。
 * 此函数无状态。超时后由驱动任务关断，任务同步后再在算法线程调用 qj_disarm。 */
uint32_t qj_expired(uint32_t now_us,uint32_t last_completed_us);
uint32_t qj_mix(const QJCal *cal,const SCDrive *d,QJTarget *out);
float qj_mps(int32_t ticks,float signed_metres_per_tick,uint32_t elapsed_us);
float qj_rad_s(float degrees_per_second);
#ifdef __cplusplus
}
#endif
#endif

