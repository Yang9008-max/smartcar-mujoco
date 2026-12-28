/* 终点练习：识别三次斑马线，第三次由 C 自己收油、制动。
 * 只用图像、轮速和惯导。和其他练习一样，sc_vision 只读一张原帧。
 * 启动时使用 --driver-stop。裁判的过线时刻、位置和圈数不传给控制器。
 */
#include "../smartcar.h"
#define sc_reset pilot_reset
#define sc_vision pilot_vision
#define sc_control pilot_control
#include "../pilot.c"
#undef sc_reset
#undef sc_vision
#undef sc_control
#ifdef PV_WRAPPED_ENTRY
#define sc_reset entry_reset
#define sc_vision entry_vision
#define sc_control entry_control
#endif

/* flags 的 16、17 位记录已确认的不同斑马线次数。
 * 同一条线连续出现几十帧，必须经过断路接管才能再次计数。 */
enum { Z_CONFIRMED=1<<18, Z_SLOW=1<<19, Z_PARKED=1<<20 };
#ifndef Z_PASSES
#define Z_PASSES 3
#endif
typedef struct {
    int visits,armed,observations,away,done;
    float line_s,last_s,last_cmd;
} StripeStop;
static StripeStop z;
#ifdef PV_ENTRY_SCAN
static void scan_beyond_stripes(const SCInput *in,SCVision *v);
#endif

/* 一行内有多次宽度相近的亮暗变换，竖向还要有足够厚度。
 * 左右边缘的两个跳变不计。排除在窗口边上被截断的条纹。
 * 用两端的平地距离求均值，避免把像素中点当作物理中点。 */
static float stripe_range(void)
{
    int top=-1,bottom=-1;
    for(int y=42;y<=114;y++){
        int last=-1,n=0;
        for(int x=13;x<=175;x++){
            /* islands() 可能把部分背景改标为 2，只有 1 代表路面。 */
            if((pavement[y][x]==1)==(pavement[y][x-1]==1))continue;
            if(last>=0){
                float span=(x-last)*metres[y];
                if(span>=.012f && span<=.040f)n++;
            }
            last=x;
        }
        if(n>=9){if(top<0)top=y;bottom=y;}
    }
    if(top<=42 || bottom>=114 || bottom-top<4)return 0;
    float span=forward_x[top]-forward_x[bottom];
    if(span<.050f || span>.135f)return 0;
    return .5f*(forward_x[top]+forward_x[bottom]);
}
static void line_vote(const SCInput *in,SCVision *v)
{
    if(!z.armed || !p.fresh || !(v->flags&SC_STRIPE) || fabsf(in->gyro_z)>.30f)return;
    float range=stripe_range();
    if(!range)return;
    float age=(uint32_t)(in->now_us-in->capture_us)*1e-6f;
    float est=p.path+range-p.last_speed*age;
    if(p.path-z.last_s>.10f || fabsf(est-z.line_s)>.055f)z.observations=0;
    z.last_s=p.path;
    ++z.observations;
    z.line_s+=(est-z.line_s)/z.observations;
    if(z.observations>=4){
        ++z.visits;
        z.armed=0;v->flags|=Z_CONFIRMED;
    }
}
void sc_reset(void)
{
    pilot_reset();memset(&z,0,sizeof(z));z.armed=1;
}
void sc_vision(const uint8_t g[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in,SCVision *v)
{
    pilot_vision(g,rgb,in,v);
    if(p.mode==HALT)return;
    if(p.mode==TURN_BACK || p.mode==OUTSIDE)z.away=1;
    if(z.away && p.mode==TRACK_ROAD){
        z.away=0;z.armed=1;z.observations=0;
    }
#ifdef PV_ENTRY_SCAN
    scan_beyond_stripes(in,v);
    if((p.mode==TRACK_ROAD || p.mode==APPROACH) && z.visits<Z_PASSES)line_vote(in,v);
#else
    if(p.mode==TRACK_ROAD && z.visits<Z_PASSES)line_vote(in,v);
#endif
    v->flags|=z.visits<<16;
    if(z.done)v->flags|=Z_PARKED;
    else if(z.visits==Z_PASSES && z.line_s-p.path<.15f)v->flags|=Z_SLOW;
}
void sc_control(const SCInput *in,const SCVision *v,SCDrive *u)
{
    pilot_control(in,v,u);
    if(p.mode==HALT)return;
    if(z.visits==Z_PASSES){
#ifdef PV_SPORT
        float left=z.line_s+.028f-p.path;
        float target=sqrtf(2.f*2.15f*fmaxf(0,left));
        float cap=fmaxf(target,z.last_cmd-2.40f*in->dt);
#else
        /* 速度目标在预计过线后 1 cm 降到零，执行器还会走一小段。
         * 使后轴过线后仍在 10 cm 胶带纵向范围内。标定、轮速误差都会改变停车点。
         * 保留视觉转向。限制减速度，避免突然抱死时后轴离地。 */
        float left=z.line_s+.010f-p.path;
        float target=sqrtf(2.f*1.40f*fmaxf(0,left));
        float cap=fmaxf(target,z.last_cmd-1.45f*in->dt);
#endif
        u->speed_mps=fminf(u->speed_mps,cap);
        if(u->speed_mps<.018f || z.done){
            z.done=1;u->stop=1;u->speed_mps=0;u->steer_rad=0;
        }
    }
    z.last_cmd=u->speed_mps;
}
