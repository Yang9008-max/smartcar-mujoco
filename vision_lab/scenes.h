#ifndef SCENES_H
#define SCENES_H
#include "vision.h"

/* 合成教学帧，只用于解释失效方式，不能用于估计比赛成绩。 */
enum { STRAIGHT, RIGHT, LEFT, S_CURVE, SHADOW, CROSS, GAP, BRICK, RING, ZEBRA,
       SIDE_TRACK, BLACK_FRAME, WHITE_FRAME, N_SCENES };
void render_frame(uint8_t *dst, int scene, int shift, int light);
const char *scene_name(int id);
#endif
