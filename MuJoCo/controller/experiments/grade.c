/* 直道陡坡。复用 entry.c，只用轮速、图像与 IMU 判断俯仰和可信区域。
 * 不输入坡的位置、角度、真实姿态或下一帧。假定地面较平，进坡前已对准直道。
 */
#define PV_WRAPPED_ENTRY 1
#include "entry.c"
#undef sc_reset
#undef sc_vision
#undef sc_control
#ifdef PV_WRAPPED_GRADE
#define sc_reset grade_reset
#define sc_vision grade_vision
#define sc_control grade_control
#endif

enum { GRADE_HOLD=1<<24, NEAR_ROW=107 };
static struct {
    int initialized,active;
#ifdef PV_PACE
    float peak_tilt;
#endif
    float nose,gy,heading,level,elapsed;
    float far_valid,far_error;
} slope;

void sc_reset(void)
{
    entry_reset();
    memset(&slope,0,sizeof(slope));
}

static void tilt_filter(const SCInput *s)
{
    /* 车头朝上时陀螺 Y 为负。梯形积分，模长接近重力时用比力方向慢速纠漂。
     * 加减速会干扰比力，不能直接把 atan2 当成瞬时俯仰。 */
    float ax=s->accel_x,az=s->accel_z;
    if(slope.initialized)slope.nose-=.5f*(slope.gy+s->gyro_y)*s->dt;
    slope.initialized=1;slope.gy=s->gyro_y;
    if(az>5.f && fabsf(ax*ax+az*az-96.2361f)<13.f && fabsf(s->gyro_y)<.30f){
        float r=clip_p(atan2f(ax,az)-slope.nose,-.07f,.07f);
        slope.nose+=fminf(2.f*s->dt,1.f)*r;
    }
}

static void near_edges(SCVision *v)
{
    int n=0;
    float sum=0,lo=188,hi=0;
    for(int y=NEAR_ROW-4;y<=NEAR_ROW+4;y++){
        if(v->left[y]<0 || v->right[y]<0 || v->mid2[y]<0)continue;
        float w=(v->right[y]-v->left[y]+1)*metres[y];
        if(w<.38f || w>.54f)continue;
        float mid=.5f*v->mid2[y];
        sum+=mid;n++;lo=fminf(lo,mid);hi=fmaxf(hi,mid);
    }
    v->flags|=GRADE_HOLD;v->look_y=NEAR_ROW;
    v->valid=n>=6 && hi-lo<=4.f && fabsf(sum/n-94.f)<22.f;
    v->confidence=v->valid?n/9.f:0;
    v->error_px=v->valid?sum/n-94.f:0;
}

void sc_vision(const uint8_t gray[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *s,SCVision *v)
{
    tilt_filter(s);
    float old=p.path;
    entry_vision(gray,rgb,s,v);
    slope.far_valid=(float)v->valid;
    slope.far_error=v->error_px;
    if(p.mode!=TRACK_ROAD || z.visits==Z_PASSES){
        slope.active=0;
        return;
    }
    if(!slope.active && fabsf(slope.nose)>.28f && fabsf(s->gyro_z)<.4f){
#ifdef PV_PACE
        slope.peak_tilt=0;
#endif
        slope.active=slope.nose>0?1:2;
        slope.heading=p.yaw;slope.level=slope.elapsed=0;
    }
    if(!slope.active)return;
    /* 轮速积分是沿坡面走的距离。只修正平面位置，不改轮上累计里程。 */
    float extra=(p.path-old)*(1.f-cosf(slope.nose));
    tr.pos.x-=extra*cosf(p.yaw);tr.pos.y-=extra*sinf(p.yaw);
    slope.elapsed+=s->dt;
    if(fabsf(slope.nose)<.10f && fabsf(s->gyro_y)<.25f)slope.level+=s->dt;
    else slope.level=0;
    /* 平顶不能当作坡已结束。上坡后仍慢行，等看见下坡并重新回平。
     * 若平顶持续很长且已重新看见直路，恢复普通直道判断。 */
    if(slope.nose<-.12f)slope.active=2;
    if((slope.active==2 && slope.level>=.24f) ||
       (slope.active==1 && slope.level>=2.4f && v->valid)){
        slope.active=0;return;
    }
    if(slope.elapsed>6.f){p.mode=HALT;v->valid=0;v->flags|=PV_HALT;return;}
    near_edges(v);
}

void sc_control(const SCInput *s,const SCVision *v,SCDrive *u)
{
    if(!slope.active || p.mode!=TRACK_ROAD){
        entry_control(s,v,u);
        return;
    }
    /* 只在直道坡上短时保向，保留失帧、黑屏、超时保护。
     * 近场双边只做小幅修正。单边补线或远处相邻白带不能在这里触发转向。 */
    remember();
    float angle=heading_control(slope.heading);
    if(p.fresh && v->valid)angle+=clip_p(-.004f*v->error_px,-.035f,.035f);
    p.lock=slope.heading;p.blind=0;p.end_hits=0;
    float da=STEER_RATE*s->dt,ds=SPEED_RATE*s->dt;
    float target=slope.active==2?.24f:slope.nose>.15f?.46f:.30f;
#ifdef PV_PACE
    /* 同一中等坡度可能在两圈分别落在 0.28 rad 门限两侧。
     * 保向分支仍生效，见过更陡的坡则保持原有低速直到完全回平。 */
    slope.peak_tilt=fmaxf(slope.peak_tilt,fabsf(slope.nose));
    if(slope.peak_tilt<.35f && p.fresh)target=.705f;
#endif
    p.speed_target+=clip_p(target-p.speed_target,-ds,ds);
    u->speed_mps=z.last_cmd=p.speed_target;
    u->steer_rad=p.prev_angle+clip_p(angle-p.prev_angle,-da,da);
    p.prev_angle=u->steer_rad;
    u->stop=0;
}

#ifdef SC_DESKTOP
/* 控制完成后才导出未筛选的原始结果，在同一张图上比较。 */
#if defined(_WIN32)
__declspec(dllexport)
#endif
int qjty_grade_trace_v1(float *f,int capacity)
{
    if(!f || capacity<4)return 0;
    f[0]=slope.nose*180.f/PI_F;f[1]=(float)slope.active;
    f[2]=slope.far_valid;f[3]=slope.far_error;
    return 4;
}
#endif
