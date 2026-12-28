/* 可改的起点。该程序只做局部循迹，遇到长时间无效的帧会停车。
 * 完整赛道上的八字、断路、重入需要单独决策。这里不读取地图或真值。 */
#include "smartcar.h"
#include "../../vision_lab/vision.h"
#include <math.h>

/* 仅在离线标定对照中覆盖两个宽度，其余逻辑保持一致。 */
#ifndef SC_FAR_PX
#define SC_FAR_PX 30
#endif
#ifndef SC_NEAR_PX
#define SC_NEAR_PX 156
#endif

static float miss_seconds, previous_steer;
static uint32_t last_id;
static int received;
void sc_reset(void)
{
    miss_seconds=previous_steer=0.0f;
    received=0;last_id=0;
}

void sc_vision(const uint8_t gray[SC_H][SC_W], const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in, SCVision *out)
{
    /* 先给模拟相机标一条直道。第 24 行约 30 px，第 114 行约 156 px。
     * 换了相机高度、俯角或 FOV 后必须复标。 */
    Config cfg=default_config();
    cfg.far_width=SC_FAR_PX;
    cfg.near_width=SC_NEAR_PX;
    cfg.look=87;
    cfg.ref_x2=188;  /* 当前渲染帧直道标定值 94.0 px */
    Result r;
    analyze((const uint8_t *)gray,&cfg,&r);

    out->look_y=cfg.look;
    out->threshold=r.row[cfg.look].threshold;
    out->valid=(r.quality==TRACK);
    out->confidence=(float)r.seen/9.0f;
    out->error_px=(float)r.error_mpx/1000.f;
    int zebra_rows=0,red=0;
    for(int y=TOP;y<=BOTTOM;y++){
        const Scan s=r.row[y];
        out->left[y]=(int16_t)s.left;
        out->right[y]=(int16_t)s.right;
        out->mid2[y]=(int16_t)s.mid_x2;
        if(y>65 && s.kind==TOO_WIDE)out->flags|=SC_WIDE;
        if(s.kind==LEFT_ONLY || s.kind==RIGHT_ONLY)out->flags|=SC_CLIPPED;
        int jumps=0;
        for(int x=1;x<SC_W;x++){
            const uint8_t *p=rgb[y][x];
            if(p[0]>95 && p[0]>p[1]*2 && p[0]>p[2]*2)red++;
            if((gray[y][x]>120)!=(gray[y][x-1]>120))jumps++;
        }
        if(jumps>=10)zebra_rows++;
    }
    if(zebra_rows>=3)out->flags|=SC_STRIPE;
    if(red>=35)out->flags|=SC_BRICK;
    if(!r.total_seen && !(out->flags&(SC_STRIPE|SC_WIDE|SC_BRICK)))out->flags|=SC_GAP_CANDIDATE;
    if((uint32_t)(in->now_us-in->capture_us)>90000u)out->valid=0;
}

void sc_control(const SCInput *in,const SCVision *v,SCDrive *u)
{
    /* 只处理新帧。连续无法测量时，不把 error_px=0 误认为直行指令。 */
    int fresh=!received || ((uint32_t)(in->frame_id-last_id)>0u &&
                          (uint32_t)(in->frame_id-last_id)<0x80000000u);
    if(fresh){last_id=in->frame_id;received=1;}
    if(v->valid && fresh && (uint32_t)(in->now_us-in->capture_us)<=90000u){
        miss_seconds=0;
        /* 87 行的前视距离约 0.39 m。用平地几何把像素误差换成转角。
         * 路在右侧时 error_px 为正，舵角应为负。 */
        const float focal=101.86f, h=.29f, pitch=.50614548f;
        float dv=(float)v->look_y-59.5f;
        float scale=h/(focal*sinf(pitch)+dv*cosf(pitch));
        float forward=.092f+(focal*cosf(pitch)-dv*sinf(pitch))*scale;
        float left=-v->error_px*scale;
        float steer=atan2f(2.0f*.164f*left,forward*forward+left*left);
        previous_steer=steer;
        u->speed_mps=.62f;
        u->steer_rad=steer;
        u->stop=0;
    }else{
        miss_seconds+=in->dt;
        u->speed_mps=.32f;
        u->steer_rad=previous_steer;
        u->stop=(miss_seconds>.15f);
    }
}
