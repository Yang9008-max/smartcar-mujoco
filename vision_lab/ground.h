#ifndef GROUND_H
#define GROUND_H
/* 单应矩阵只适用于同一平面。像素点按远左、远右、近右、近左排列。
 * 地面原点为标定矩形近边中点，X 向右、Y 向前，单位由实测宽深决定。
 * 它不在车轴上。要接底盘还需测量原点与车轴的刚体变换。 */
int calibrate(const double uv[8], double width, double depth,
              double img_to_floor[9], double floor_to_img[9]);
int project_xy(const double m[9], double x, double y, double *u, double *v);
#endif
