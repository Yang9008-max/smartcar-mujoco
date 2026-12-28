/* 自主试跑。不给预跑里程表、地图、布局编号或裁判坐标。
 * 使用本车的相机标定、路宽和两个典型断口的假设。只限仿真。 */
#ifndef QJ_SPORT_SIM
#error "Run with pid_run.py --explore"
#endif
#define PV_SPORT 1
#define PV_ROAD 1
#define PV_LOOK_AHEAD 1
#ifndef QJ_TANGENT
#define QJ_TANGENT 1
#endif
#ifndef SPORT_RING
#define SPORT_RING 1.97f
#endif
#ifndef SPORT_GAP
#define SPORT_GAP 1.53f
#endif
#ifndef SPORT_ACCEL
#define SPORT_ACCEL 4.7f
#endif
#ifndef SPORT_BRAKE
#define SPORT_BRAKE 4.35f
#endif
#ifndef EXP_BEND
#define EXP_BEND 2.18f
#endif
#ifndef EXP_RISE
#define EXP_RISE .78f
#endif
#ifndef EXP_MAX
#define EXP_MAX 3.52f
#endif
#include "smartcar.h"
static int sport_heading_hold(void);
static void sport_localize(const SCInput *,SCVision *);
static void look_reset(void);
#include "board_gray.c"

static struct {
    float wall,wall_yaw,wall_corr,road_width,cap;
    int stage,rise_votes,brick_votes;
    float since_level,slow;
} explore;
static void look_reset(void){
    memset(&explore,0,sizeof explore);
    explore.road_width=.464f;
    explore.cap=1.3f;
#ifdef PV_PACE
    pace_reset();
#endif
}
static int sport_heading_hold(void){
    return p.mode==TRACK_ROAD && explore.wall>.001f;
}
/* 用左右边界的宽度和偏移区分变宽的坡道、直道和单侧遮挡。
 * 横截面越远，视角、抖动和标定误差越大。估计范围只用于局部限速。 */
static void sport_localize(const SCInput *in,SCVision *v)
{
    if(p.mode!=TRACK_ROAD){
#ifdef PV_PACE
        pace_off_road(in,v);
#endif
        explore.wall=0;
        explore.stage=explore.brick_votes=explore.rise_votes=0;
        explore.cap=1.35f;
        return;
    }
    if(!p.fresh){explore.cap=fminf(explore.cap,EXP_BEND);return;}
    float d=fmaxf(.001f,p.last_speed*in->dt),half=explore.road_width*.5f;
    float clear=.26f,narrow=2.f,near_y=0,width_sum=0,lo=3.f,hi=0;
    float sx=0,sy=0,sxx=0,syy=0,sxy=0;
    int opening=0,closed=0,near_n=0,bad=0,n=0,near_w=0;
    float w=in->gyro_z;
    for(int r=PV_LAST;r>=PV_FIRST;r--){
        float x=forward_x[r];
        if(v->left[r]<0 || v->right[r]<0){
            bad++;continue;
        }
        float l=lateral_y(v->left[r]-.5f,r),b=lateral_y(v->right[r]+.5f,r);
        float width=l-b,y=.5f*(l+b);
        int full=width>.423f && width<.505f;
        int brick=width>.285f && width<.399f && fabsf(y)>.026f && fabsf(y)<.104f &&
            fabsf((y>0?l:-b)-half)<.041f;
        if(x>.54f && width>.534f && width<.91f && fabsf(y)<.047f)opening++;
        if(brick){
            y=y>0?l-half:b+half;
            if(fabsf(y)<.041f){closed++;narrow=fminf(narrow,x);}
        }
        if((full||brick) && fabsf(y)<.05f+.018f*x && bad<4)clear=x;
        else if(x>.37f)bad++;
        if(x>.31f && x<.60f && (full||brick) && fabsf(y)<.06f){
            near_y+=y;near_n++;
        }
        if(x<.31f||x>.74f||!full||fabsf(y)>.08f)continue;
        sx+=x;sy+=y;sxx+=x*x;syy+=y*y;sxy+=x*y;n++;
        lo=fminf(lo,x);hi=fmaxf(hi,x);
        if(x<.54f){width_sum+=width;near_w++;}
    }
    float den=n?sxx-sx*sx/n:0;
    if(n>=13 && hi-lo>.10f && den>.009f && fabsf(w)<.30f){
        float k=(sxy-sx*sy/n)/den,b=(sy-k*sx)/n;
        float mse=(syy-sy*sy/n-k*k*den)/n;
        if(fabsf(k)<.13f && fabsf(b)<.075f && mse<square_p(.004f)){
            if(near_w>=14 && !opening && !explore.stage && !closed)
                explore.road_width+=.035f*(width_sum/near_w-explore.road_width);
            /* 交叉口和坡道也可能出现多次亮暗跳变。只有在等候入口条纹，
             * 或刚确认这条线且后轴仍在附近时，才允许更新入口坐标。
             * z.armed 仅由起步和离开断路后的状态切换置位。 */
            int near_entry=z.armed || (z.visits>0 && p.path-z.line_s<.15f);
            if(near_entry && (v->flags&SC_STRIPE) && cosf(p.yaw)>.96f){
                float age=(uint32_t)(in->now_us-in->capture_us)*1.e-6f;
                float yaw=-atanf(k);
                float y=-b*cosf(yaw)+p.last_speed*age*sinf(yaw);
                p.yaw+=.2f*wrap_p(yaw+w*age-p.yaw);
                tr.pos.y+=.2f*(y-tr.pos.y);
                p.lock=p.yaw-wrap_p(p.yaw);
                v->flags|=1<<27;
            }
        }
    }
    if(opening>=4 && fabsf(w)<.38f && !obs.transverse && !obs.ahead[0] && !obs.ahead[1])explore.rise_votes++;
    else explore.rise_votes=0;
    if(!explore.stage && (explore.rise_votes>=3 ||
       (fabsf(slope.nose)>.095f && fabsf(w)<.55f))){
        explore.stage=1;explore.since_level=explore.slow=0;
    }
    if(explore.stage){
        explore.slow+=d;
        if(slope.nose<-.07f)explore.stage=2;
        if(fabsf(slope.nose)<.056f && fabsf(in->gyro_y)<.38f)explore.since_level+=d;
        else explore.since_level=0;
        if((explore.stage==2 && explore.since_level>.058f)||
           (explore.since_level>1.1f && !opening)||explore.slow>3.8f)explore.stage=0;
    }
    if(closed>=4 && narrow<.76f && fabsf(w)<.44f && !explore.stage)explore.brick_votes++;
    else explore.brick_votes=0;
    if(explore.wall>0)explore.wall=fmaxf(0,explore.wall-d);
    if(explore.brick_votes>=2){
        if(!explore.wall)explore.wall_yaw=p.yaw;
        explore.wall=.39f;
    }
    if(explore.wall){
        v->flags|=1<<30;
        if(near_n>8)explore.wall_corr=clip_p(1.28f*near_y/near_n,-.045f,.045f);
        else explore.wall_corr=heading_control(explore.wall_yaw);
    }
    if(explore.stage)v->flags|=1<<28;
    float limit=EXP_BEND;
    if(!explore.stage && fabsf(w)<.46f && clear>.48f && !obs.end_m && !obs.wide && !obs.stripe){
        limit=sqrtf(square_p(EXP_BEND)+2.f*3.95f*(clear-.40f));
        v->flags|=1<<29;
    }
    if(!v->valid && !explore.wall)limit=fminf(limit,1.98f);
    if(obs.end_m)limit=SPORT_GAP;
    if(explore.stage)limit=EXP_RISE;
#ifdef PV_PACE
    limit=pace_road(in,v,clear,limit,opening);
#endif
    explore.cap=fminf(limit,EXP_MAX);
}
static float sport_angle(float a){
    return sport_heading_hold()?explore.wall_corr:a;
}
#ifdef PV_PACE
static float explore_setpoint(float fallback)
#else
static float sport_setpoint(float fallback)
#endif
{
    if(p.mode==START)return 1.3f;
    if(p.mode==APPROACH||p.mode==LOOP)return SPORT_RING;
    if(p.mode==LEAVE)return obs.end_m?SPORT_GAP:1.88f;
    if(p.mode==OUTSIDE){
#if QJ_TANGENT
        if(tr.join_radius>0.f){
            /* 于切点前约一个前瞻距离完成减速。只按推算的剩余直线长度
             * 和规划半径限速，蓝布上的整段直线不必都按最急弯速度跑。 */
            /* 仿真限速假设，换地面需要重新测附着。 */
            float curve2=fminf(1.84f*1.84f,5.45f*tr.join_radius);
            if(tr.at<tr.join_begin){
                float remain=sqrtf(dist2_p(tr.pos,tr.link[tr.join_begin]));
                curve2+=2.f*3.2f*fmaxf(0.f,remain-.26f);
            }
            return fminf(2.14f,sqrtf(curve2));
        }
#endif
        float left=(tr.used-tr.at)*LINK_STEP;
        return left>2.2f?1.30f:left>1.52f?.87f:fallback;
    }
    if(p.mode==TURN_BACK||p.mode==EXIT_LINE||p.mode==REACQUIRE)return SPORT_GAP;
    if(p.mode!=TRACK_ROAD)return fallback;
    if(z.visits==Z_PASSES)return 1.f;
    /* 入口仅靠眼前条纹确认，在相机还看不全后方路面时不加速。 */
    if(z.armed || !z.visits || p.path<z.line_s+.10f)return fminf(1.40f,explore.cap);
    return explore.cap;
}

