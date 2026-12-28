#ifndef TRACE_H
#define TRACE_H
#include "vision.h"
enum { MAX_POINTS = 2 * (W + H) };
typedef struct {
    int x[MAX_POINTS], y[MAX_POINTS];
    int count;
} Contour;

/* 八邻域跟边的观察实验。追的是白区轮廓，未必是应该行驶的路径。 */
void trace_border(const uint8_t *gray, const Result *r, int right, Contour *out);
#endif
