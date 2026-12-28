/* 只供 calibrate_width.py 在 PC 读取同一份宽度标定函数。 */
#include "user.c"
#include "width_fit.h"
#if defined(_WIN32)
__declspec(dllexport)
#endif
int qjty_width_probe(const uint8_t *g,int *out,int size)
{
    if(!g||!out||size<10)return -1;
    WidthFit f;
    int status=estimate_width(g,&f);
    out[0]=f.threshold;out[1]=f.count;out[2]=f.first;out[3]=f.last;
    out[4]=f.far_px;out[5]=f.near_px;out[6]=f.uncapped_near_px;
    out[7]=f.mid_x2;out[8]=f.drift_x2;out[9]=f.median_error_mpx;
    return status;
}

