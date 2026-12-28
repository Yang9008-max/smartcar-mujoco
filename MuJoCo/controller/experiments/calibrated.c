/* 先静止校零，再用 entry.c 跑全程。只读传感器，不知道注入的零偏。
 * 末尾的制动斜坡用于比较本模型的行驶距离与接地，两者都需要实车复测。
 */
#ifdef PV_WRAPPED_GRADE
#include "grade.c"
#define DRIVE_RESET grade_reset
#define DRIVE_VISION grade_vision
#define DRIVE_CONTROL grade_control
#else
#define PV_WRAPPED_ENTRY 1
#include "entry.c"
#define DRIVE_RESET entry_reset
#define DRIVE_VISION entry_vision
#define DRIVE_CONTROL entry_control
#endif
#undef sc_reset
#undef sc_vision
#undef sc_control
#ifdef PV_RELOCK
static void relock(const SCInput *in,SCVision *v);
#endif
#ifdef PV_HOME
static void home_reset(void);
static void home_observe(const SCInput *s,SCVision *v);
static void home_drive(const SCInput *s,SCDrive *u);
static int home_active(void);
#endif
#ifdef PV_DOOR
static float behind_post(void);
static void cross_sill(const SCInput *in,SCDrive *u);
#endif

enum { Z_STILL=1<<21, Z_COAST=1<<22 };
static struct {
    int ready,failed;
    float integral,elapsed,waiting,offset,command,turn;
    SCInput corrected;
} cal;

void sc_reset(void)
{
    DRIVE_RESET();
    memset(&cal,0,sizeof(cal));
#ifdef PV_LOOK_AHEAD
    look_reset();
#endif
#ifdef PV_HOME
    home_reset();
#endif
}
void sc_vision(const uint8_t gray[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in,SCVision *v)
{
    cal.corrected=*in;
    if(!cal.ready){
        /* 仅在车库静止时允许启动这段标定。两轮或角速度明显异常时重新计时。
         * 单靠 IMU 无法区分足够慢的真实旋转和偏置。 */
        cal.waiting+=in->dt;
        if(fabsf(in->left_mps)>.030f || fabsf(in->right_mps)>.030f ||
           fabsf(in->gyro_z)>.05236f){
            cal.integral=cal.elapsed=0;
        }else{
            cal.integral+=in->dt*in->gyro_z;
            cal.elapsed+=in->dt;
        }
        if(cal.waiting>3.f)cal.failed=1;
        if(cal.failed){v->flags=PV_HALT;return;}
        if(cal.elapsed<1.f){v->flags=Z_STILL;return;}
        cal.offset=cal.integral/cal.elapsed;
        cal.ready=1;
    }
    cal.corrected.gyro_z-=cal.offset;
    DRIVE_VISION(gray,rgb,&cal.corrected,v);
#ifdef PV_DOOR
    if(p.mode==START && p.fresh && !obs.spacing)obs.spacing=behind_post();
#endif
#ifdef PV_RELOCK
    relock(&cal.corrected,v);
#endif
#ifdef PV_HOME
    home_observe(&cal.corrected,v);
#endif
#ifdef PV_SPORT
    if(sport_heading_hold())v->flags|=1<<26;
#endif
#ifdef PV_ROAD
    sport_localize(&cal.corrected,v);
#endif
    if(p.mode==HALT && cal.command>.02f)v->flags|=Z_COAST;
}
void sc_control(const SCInput *in,const SCVision *v,SCDrive *u)
{
    if(!cal.ready){
        u->steer_rad=u->speed_mps=0;u->stop=cal.failed;
        return;
    }
#ifdef PV_HOME
    if(home_active())home_drive(&cal.corrected,u);
    else
#endif
    DRIVE_CONTROL(&cal.corrected,v,u);
#ifdef PV_DOOR
    if(p.mode!=HALT && !u->stop)cross_sill(&cal.corrected,u);
#endif
    if(p.mode==HALT){
        /* 摄像头失效后锁存停车，禁止图像恢复后自动再起步。
         * 这里是针对低速模型的减速对照，需留足实际制动空间。 */
        float speed=fmaxf(0,cal.command-1.65f*in->dt);
        u->speed_mps=speed;u->stop=speed<.015f;
        u->steer_rad=cal.turn+clip_p(-cal.turn,-in->dt,in->dt);
    }
    cal.command=u->speed_mps;cal.turn=u->steer_rad;
}

#ifdef SC_DESKTOP
/* 仅 PC 教学用，完成本次控制后单向导出内部估计。单片机不需要此函数。 */
#if defined(_WIN32)
__declspec(dllexport)
#endif
int qjty_return_trace_v1(float *f,int capacity)
{
    if(!f || capacity<9)return 0;
    f[0]=cal.offset*180.f/PI_F;
    f[1]=p.yaw;
    f[2]=tr.pos.y;
    f[3]=p.spacing;
    f[4]=obs.end_m;
    f[5]=(float)p.end_hits;
    f[6]=tr.pos.x-obs.end_m-tr.entry_x;
    f[7]=p.spacing-tr.pos.y;
    f[8]=(float)p.mode;
    return 9;
}
#endif
