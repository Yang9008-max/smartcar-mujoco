/* 长断路回程的最后一段。白路尚在一米以外时就开始找双边。
 * 不使用门架方位、场地名、已知入口坐标或离线标签。只在自建外绕线末端工作。
 * 假设已回到入口前方，入口是平直白带，车与它的夹角不大。
 */
#define PV_HOME 1
#include "relock.c"

enum { Z_HOME=1<<25 };
typedef struct {float near,y,angle;int rows;} LineFit;
static struct {
    int active,votes;
    float last,path0,blind;
    LineFit seen;
} dock;

static void home_reset(void){memset(&dock,0,sizeof(dock));}
static int home_active(void){return p.mode==OUTSIDE && dock.active;}

/* 枚举每个白段，最靠近光轴且宽度合适的那个才投票。
 * 若只从第 94 列开始扫，车偏得多时种子还在蓝布里。 */
static int stripe_pair(int row,float *target)
{
    float best=.49f;int found=0;
    for(int x=0;x<SC_W;){
        if(!pavement[row][x]){x++;continue;}
        int l=x;
        while(x<SC_W && pavement[row][x])x++;
        if(l<=1 || x>=SC_W-1)continue;
        float w=(x-l)*metres[row];
        if(w<.385f || w>.54f)continue;
        float y=lateral_y(.5f*(l+x-1),row);
        if(fabsf(y)<best){best=fabsf(y);*target=y;found=1;}
    }
    return found;
}

/* 拟合车体系下的 Y = kX + b。投影距离越远，逐行量化误差越大。
 * 用近端起一小段，避免斑马线之后的坡和远处的其它路。 */
static int entrance_fit(const SCInput *s,LineFit *fit)
{
    float first=0,last=0,sx=0,sy=0,sxx=0,sxy=0,syy=0;
    int n=0;
    for(int row=PV_LAST;row>=20;row--){
        float x=forward_x[row],y=0;
        if(x>1.92f || (n && x-first>.45f))break;
        if(!stripe_pair(row,&y))continue;
        if(!n)first=x;
        if(n && fabsf(y-sy/n)>.16f)continue;
        sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;syy+=y*y;
        n++;last=x;
    }
    if(n<5 || last-first<.225f)return 0;
    float den=sxx-sx*sx/n;
    if(den<.015f)return 0;
    float k=(sxy-sx*sy/n)/den,b=(sy-k*sx)/n;
    float mse=(syy-sy*sy/n-k*k*den)/n;
    if(fabsf(k)>.34f || fabsf(b)>.50f || mse>square_p(.011f))return 0;
    float age=(uint32_t)(s->now_us-s->capture_us)*1e-6f;
    float yaw=-atanf(k),ds=p.last_speed*age;
    fit->near=(first-ds)*cosf(yaw)-(k*first+b)*sinf(yaw);
    fit->angle=yaw+s->gyro_z*age;
    fit->y=-b*cosf(yaw)+ds*sinf(yaw);
    fit->rows=n;
    return 1;
}

static void home_observe(const SCInput *s,SCVision *v)
{
    if(p.mode!=OUTSIDE){home_reset();return;}
    float left=(tr.used-tr.at)*LINK_STEP;
    dock.seen.rows=0;
    if(!dock.active && (left>1.66f || cosf(p.yaw)<.958f))return;
    dock.blind+=s->dt;
    if(p.fresh && entrance_fit(s,&dock.seen)){
        LineFit a=dock.seen;
        if(!dock.active){
            if(fabsf(a.y-dock.last)>.06f || dock.blind>.15f)dock.votes=0;
            dock.last=a.y;dock.blind=0;
            if(++dock.votes>=3 && a.near>.58f && a.near<1.66f && fabsf(left-a.near)<.44f){
                /* 改的是根据传感器推算的局部位姿，仿真车的位置不变。 */
                dock.active=1;dock.path0=p.path;
                tr.pos.y=a.y;tr.pos.x=tr.entry_x-a.near;p.yaw=a.angle;
            }
        }else if(fabsf(a.y-tr.pos.y)<.09f && fabsf(wrap_p(a.angle-p.yaw))<.10f){
            tr.pos.y+=.22f*(a.y-tr.pos.y);
            p.yaw+=.22f*wrap_p(a.angle-p.yaw);
            dock.blind=0;
        }
    }
    if(dock.active)v->flags|=Z_HOME;
    if((!dock.active && left<.68f) || (dock.active && (dock.blind>.48f || p.path-dock.path0>2.f))){
        p.mode=HALT;v->flags|=PV_HALT;v->valid=0;dock.active=0;
    }
}

static void home_drive(const SCInput *s,SCDrive *u)
{
    /* 在实测直线上取前方约 41 cm 的追踪点。先对正，后交还路沿循迹。 */
    const float look=.41f;
    float lateral=-tr.pos.y*cosf(p.yaw)-look*sinf(p.yaw);
    float goal=atan2f((2.f*PV_WHEELBASE)*lateral,look*look+tr.pos.y*tr.pos.y);
    float da=STEER_RATE*s->dt,ds=SPEED_RATE*s->dt;
    float dock_speed=.40f;
#ifdef PV_PACE
    if(p.fresh && dock.blind<.02f && dock.seen.rows>=18 && fabsf(p.yaw)<.12f && fabsf(tr.pos.y)<.055f)
        dock_speed=1.32f;
    else if(dock.blind<.08f)dock_speed=.85f;
#endif
#if defined(QJ_TANGENT) && QJ_TANGENT
    /* 刚看见入口时优先把方向拉正，再在限制内提高接回速度。 */
    if(tr.join_radius>0.f){
        dock_speed=fabsf(p.yaw)>.20f?1.14f:1.39f;
        /* 持续看见双边、车头和后轴均已靠近入口轴线时才允许恢复正常断路速度。 */
        if(dock.blind<.020f && dock.seen.rows>=18 && fabsf(p.yaw)<.10f && fabsf(tr.pos.y)<.040f)
            dock_speed=SPORT_GAP;
    }
#endif
    p.speed_target+=clip_p(dock_speed-p.speed_target,-ds,ds);
    u->speed_mps=z.last_cmd=p.speed_target;
    u->steer_rad=p.prev_angle+clip_p(clip_p(goal,-.44f,.44f)-p.prev_angle,-da,da);
    p.prev_angle=u->steer_rad;u->stop=0;
    if(p.fresh && obs.bottom>=10 && fabsf(tr.pos.y)<.09f && fabsf(p.yaw)<.22f){
        p.mode=TRACK_ROAD;p.blind=0;p.end_hits=0;p.lock=0;
        p.ban_until=p.path+.75f;
        tr.count=tr.overflow=0;tr.min_x=tr.pos.x=tr.entry_x-forward_x[109];
    }
}

#ifdef SC_DESKTOP
#if defined(_WIN32)
__declspec(dllexport)
#endif
int qjty_home_trace_v1(float *f,int capacity)
{
    if(!f || capacity<5)return 0;
    f[0]=(float)dock.active;f[1]=(float)dock.seen.rows;
    f[2]=dock.seen.y;f[3]=dock.seen.angle*180.f/PI_F;f[4]=dock.seen.near;
    return 5;
}
#endif
