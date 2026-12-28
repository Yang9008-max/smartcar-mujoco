#ifndef WIDTH_FIT_H
#define WIDTH_FIT_H
#include "vision.h"

/* 在车放正、路面平整的直道上停稳后调用。只估计像素路宽，不能生成地面距离。
 * 代码没有用原来的宽度门限，避免错误先验把本来可观测的行过滤掉。 */
enum WidthStatus {
    WF_OK, WF_LOW_CONTRAST, WF_TOO_FEW, WF_BAD_FIT, WF_OFF_CENTER, WF_RANGE
};
typedef struct {
    int threshold, count, first, last;
    int far_px, near_px, uncapped_near_px;  /* 第 24 行和第 114 行。近处外推值可能超出 188 */
    int mid_x2, drift_x2;                  /* 观测到的中位列和前后变化，单位为半像素 */
    int median_error_mpx;                  /* 宽度残差绝对值的中位数，单位为千分之一像素 */
} WidthFit;

enum WidthStatus estimate_width(const uint8_t *gray,WidthFit *result);
#endif

