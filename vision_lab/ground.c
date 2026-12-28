#include "ground.h"

static double mag(double x) { return x < 0 ? -x : x; }

/* 8 个线性方程，令最后一个系数 h22=1，用带列主元的消元法求其余 8 个。
 * 适合本实验的数值范围。通用工业标定建议使用带归一化的稳健求解方法。 */
static int solve(const double src[8], const double dst[8], double h[9])
{
    double a[8][9] = {{0}};
    for (int i = 0; i < 4; ++i) {
        double x = src[2*i], y = src[2*i+1];
        for (int j = 0; j < 2; ++j) {
            double *p = a[2*i+j];
            double b = dst[2*i+j];
            p[3*j] = x;
            p[3*j+1] = y;
            p[3*j+2] = 1;
            p[6] = -b*x;
            p[7] = -b*y;
            p[8] = b;
        }
    }
    for (int col = 0; col < 8; ++col) {
        int pivot = col;
        for (int r = col+1; r < 8; ++r)
            if (mag(a[r][col]) > mag(a[pivot][col])) pivot = r;
        if (!(mag(a[pivot][col]) > 1e-10)) return 0;
        for (int j = col; j <= 8; ++j) {
            double t = a[pivot][j];
            a[pivot][j] = a[col][j];
            a[col][j] = t;
        }
        double v = a[col][col];
        for (int j = col; j <= 8; ++j) a[col][j] /= v;
        for (int r = 0; r < 8; ++r) if (r != col) {
            double f = a[r][col];
            for (int j = col; j <= 8; ++j) a[r][j] -= a[col][j] * f;
        }
    }
    for (int i = 0; i < 8; ++i) h[i] = a[i][8];
    h[8] = 1;
    return 1;
}

int project_xy(const double m[9], double x, double y, double *u, double *v)
{
    double d = m[6]*x + m[7]*y + m[8];
    if (!(mag(d) > 1e-8)) return 0;
    *u = (m[0]*x + m[1]*y + m[2]) / d;
    *v = (m[3]*x + m[4]*y + m[5]) / d;
    return mag(*u) < 1e8 && mag(*v) < 1e8;
}

int calibrate(const double uv[8], double width, double depth,
              double to_floor[9], double to_img[9])
{
    if (!(width > 0 && depth > 0 && width < 100000 && depth < 100000)) return 0;
    /* 排除重合点、自交、反序、几乎共线。远边应在图里更靠上。 */
    for (int i = 0; i < 4; ++i) {
        int a = 2*i, b = (a+2)%8, c = (a+4)%8;
        double cross = (uv[b]-uv[a]) * (uv[c+1]-uv[b+1])
                     - (uv[b+1]-uv[a+1]) * (uv[c]-uv[b]);
        if (!(cross > 4)) return 0;
    }
    if (!(uv[1]+uv[3] < uv[5]+uv[7] && uv[0] < uv[2] && uv[6] < uv[4])) return 0;
    double w = width/2;
    double xy[8] = { -w,depth, w,depth, w,0, -w,0 };
    return solve(uv, xy, to_floor) && solve(xy, uv, to_img);
}
