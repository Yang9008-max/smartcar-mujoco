/* 标准练习场的 2S 供电试验。降一点弯速，给压降和舵机延迟留出余量。
 * 绝对距离依赖预跑，脉宽和速度来自模拟模型。 */
#ifndef SPORT_FAST
#define SPORT_FAST 2.14f
#endif
#ifndef SPORT_RING
#define SPORT_RING 1.97f
#endif
#ifndef SPORT_SHIFT
#define SPORT_SHIFT 2.65f
#endif
#ifndef SPORT_ACCEL
#define SPORT_ACCEL 5.1f
#endif
#ifndef SPORT_BRAKE
#define SPORT_BRAKE 4.1f
#endif
#include "field_gray.c"

