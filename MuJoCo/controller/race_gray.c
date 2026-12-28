/* 仅用于已预跑的 standard 练习场。编译本文件时不要再编译 board_gray.c。
 * 运行时仅收灰度图、编码器和 IMU。分段速度表依赖已知的场地顺序与距离，
 * 不能带着表直接换场。无独立测量的实车禁止使用这些速度、脉宽和轮端力矩。
 */
#ifndef QJ_SPORT_SIM
#error "Use pid_run.py --sport for the marked-course simulation"
#endif
#define PV_SPORT 1
#ifndef SPORT_FAST
#define SPORT_FAST 2.22f
#endif
#ifndef SPORT_RING
#define SPORT_RING 2.02f
#endif
#ifndef SPORT_GAP
#define SPORT_GAP 1.54f
#endif
#ifndef SPORT_ACCEL
#define SPORT_ACCEL 5.20f
#endif
#ifndef SPORT_BRAKE
#define SPORT_BRAKE 4.30f
#endif
#ifndef SPORT_SHIFT
#define SPORT_SHIFT 2.73f
#endif
#define SPORT_LIMIT 4.32f
#define SPORT_RAMP .78f
#include "smartcar.h"
static int sport_heading_hold(void);
#ifdef PV_ROAD
static void sport_localize(const SCInput *in,SCVision *v);
#endif
#include "board_gray.c"

static float sport_setpoint(float fallback)
{
    /* 只有短距掉头经过该配置验证。 */
    if(p.mode==START)return 1.30f;
    if(p.mode==APPROACH||p.mode==LOOP||p.mode==LEAVE)return SPORT_RING;
    if(p.mode==EXIT_LINE||p.mode==TURN_BACK||p.mode==REACQUIRE)return SPORT_GAP;
    if(p.mode!=TRACK_ROAD)return fallback;
    float s=SPORT_FAST;
    if(p.path<p.ban_until+.22f && cosf(p.yaw)>.95f && fabsf(tr.pos.y)<.13f)s=1.25f;
    if(!z.visits)return s;
    /* 条纹由相机确认，轮速积分从最后一次确认的位置算起。 */
    float a=p.path-z.line_s;
    if(z.visits==Z_PASSES)return fminf(s,1.f);
    if(a<.34f)return 1.45f;
    if(a<2.51f)return SPORT_RAMP;
    /* 预跑后得到的加速区间。终点前按 v² = v_end² + 2 b d 提前减速。
     * 单位分别为起点 m、制动完成位置 m、末速度 m/s 和区间速度上限 m/s。 */
    static const float segments[][4]={
        {2.51f,6.15f,SPORT_FAST,SPORT_LIMIT},
        {14.12f,15.93f,SPORT_FAST,SPORT_LIMIT},
        {17.75f,22.02f,SPORT_FAST,SPORT_SHIFT},
        {23.77f,26.60f,SPORT_FAST,SPORT_LIMIT},
        {47.15f,51.2f,1.85f,SPORT_LIMIT}
    };
    for(unsigned j=0;j<sizeof segments/sizeof segments[0];j++){
        const float *q=segments[j];
        if(a>=q[0] && a<q[1]){
            float left=q[1]-a;
            return fminf(q[3],sqrtf(q[2]*q[2]+2.f*SPORT_BRAKE*left));
        }
    }
    return s;
}
static int sport_heading_hold(void)
{
    float ds=p.path-z.line_s;
    return p.mode==TRACK_ROAD && z.visits>0 && z.visits<Z_PASSES && ds>2.40f && ds<5.84f;
}
static float sport_angle(float angle)
{
    /* 这一段已知为交错砖直道，灰度下红砖容易被误认为路边。
     * 只在该段用惯导航向和推算横向偏差保直，不沿着砖的内沿蛇行。 */
    if(sport_heading_hold())return clip_p(-.76f*wrap_p(p.yaw)-.68f*tr.pos.y,-.047f,.047f);
    return angle;
}
#ifdef PV_ROAD
#include "port/straight_vision.h"
#endif

