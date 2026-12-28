#ifndef QJTY_SMARTCAR_H
#define QJTY_SMARTCAR_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* 用户这一侧只有相机、编码器、惯导、舵角和可选信标。无坐标、赛道中心线或元素真值。
 * RGB 是 R,G,B 三字节交错，灰度与 RGB 均左上角起，逐行紧密排列。 */
enum { SC_W=188, SC_H=120, SC_VERSION=1 };
enum { SC_STRIPE=1, SC_BRICK=2, SC_WIDE=4, SC_CLIPPED=8, SC_GAP_CANDIDATE=16 };
typedef struct {
    uint32_t frame_id, capture_us, now_us;
    float dt;                                /* 本次控制与上次控制的时间差 s */
    float left_mps, right_mps;               /* 后轮编码器的轮缘线速度 */
    float gyro_x, gyro_y, gyro_z;             /* rad/s，右手系，左转为 +Z */
    float accel_x, accel_y, accel_z;          /* m/s²，比力，静止朝上约 +9.81 */
    float steer_rad;                         /* 实际前轮转角，左正 */
    int32_t beacon_valid;
    float beacon_rad;                        /* 仅开门架时有理想方向，左正 */
} SCInput;

typedef struct {
    int32_t valid, look_y, flags, threshold;
    float error_px, confidence;              /* 路在参考列右边，误差为正 */
    int16_t left[SC_H],right[SC_H],mid2[SC_H]; /* 缺测为 -1，mid2 存列号的两倍 */
} SCVision;

typedef struct {
    float speed_mps;                         /* 后轴中点线速度，前进为正 */
    float steer_rad;                         /* 左转为正，限定 ±0.59 rad */
    int32_t stop;                            /* 1 请求制动 */
} SCDrive;

/* 按 E 复制 user.c 为 mine.c，修改副本。每次试验先复位一次，随后每帧调用视觉、控制两步。 */
void sc_reset(void);
void sc_vision(const uint8_t gray[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in,SCVision *out);
void sc_control(const SCInput *in,const SCVision *vision,SCDrive *drive);

#ifdef __cplusplus
}
#endif
#endif
