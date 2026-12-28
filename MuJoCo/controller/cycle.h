/* 同一份初始化和调用顺序供模拟器、上板接口和离线回放使用。 */
#ifndef QJ_CYCLE_H
#define QJ_CYCLE_H
#include "smartcar.h"
#include <string.h>

static inline void qj_cycle(const uint8_t *g,const uint8_t *rgb,const SCInput *in,SCVision *v,SCDrive *d)
{
    memset(v,0,sizeof(*v));memset(d,0,sizeof(*d));
    v->look_y=87;v->threshold=-1;
    for(int y=0;y<SC_H;y++)v->left[y]=v->right[y]=v->mid2[y]=-1;
    sc_vision((const uint8_t (*)[SC_W])g,(const uint8_t (*)[SC_W][3])rgb,in,v);
    sc_control(in,v,d);
}
#endif

