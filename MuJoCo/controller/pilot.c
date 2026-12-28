/* 进阶练习。无赛道坐标表。用图像找蓝色岛心、两段平行路面和路面终止线，
 * 用编码器与 IMU 做短距离切换。本例的环境假设见 视觉驾驶.md。
 * 保留先后约束：图像决定何时进入下一个动作，里程只决定动作做多久。
 */
#include <stdlib.h>
#include "pilot_vision.h"
#define PI_F 3.14159265359f
#include "pilot_gap.h"
enum Mode {START,TRACK_ROAD,APPROACH,LOOP,LEAVE,EXIT_LINE,TURN_BACK,REACQUIRE,OUTSIDE,HALT};
typedef struct {
    enum Mode mode;
    float yaw,path,last_w,last_speed;
    float lock,goal,stop_at,turn_at,turn_yaw,radius;
    float prev_angle,blind,spacing,spacing_sum,half;
    float stale,first_end,ban_until,speed_target;
    float approach[2],sizes[2],last_seen;
    int votes[2],side,both,spacing_hits,done,end_hits,clocked,initialized,fresh;
    uint32_t last_frame;
} Pilot;
static Pilot p;
static Evidence obs;
static float wrap_p(float a){return atan2f(sinf(a),cosf(a));}
static float heading_control(float desired){return clip_p(1.08f*wrap_p(desired-p.yaw),-.38f,.38f);}
static float image_control(float error){
    float y=-error*metres[PV_LOOK],x=forward_x[PV_LOOK];
    return atan2f((2.f*PV_WHEELBASE)*y,x*x+y*y);
}

/* 实测本模型给一个很大的舵角阶跃，会在入环时短暂失去前轮接触。
 * 斜坡限幅后还要把打舵所需的路程算回切点，否则换环会明显偏晚。 */
#ifdef PV_SPORT
#define STEER_RATE 3.4f
#define SPEED_RATE 3.3f
static float sport_setpoint(float s);
static float sport_angle(float angle);
#define RING_LEAD SPORT_RING
#define GAP_LEAD SPORT_GAP
#else
#define STEER_RATE 1.0f
#define SPEED_RATE 1.4f
#define RING_LEAD .50f
#define GAP_LEAD .46f
#endif
static float steer_time(void){return atanf(PV_WHEELBASE/p.radius)/STEER_RATE;}
static float lead_distance(float speed){return speed*(.035f+.5f*steer_time());}

void sc_reset(void)
{
    memset(&p,0,sizeof(p));memset(&obs,0,sizeof(obs));memset(&tr,0,sizeof(tr));
    p.half=.230f;optical_setup();
}

static void integrate(const SCInput *in)
{
    float speed=.5f*PV_ODOMETRY*(in->left_mps+in->right_mps);
    if(p.initialized){
        float angle=.5f*(p.last_w+in->gyro_z)*in->dt;
        float ds=.5f*(p.last_speed+speed)*in->dt;
        tr.pos.x+=ds*cosf(p.yaw+.5f*angle);
        tr.pos.y+=ds*sinf(p.yaw+.5f*angle);
        p.yaw+=angle;
        p.path+=ds;
    }
    p.initialized=1;p.last_speed=speed;p.last_w=in->gyro_z;
    p.fresh=!p.clocked||((uint32_t)(in->frame_id-p.last_frame)>0 &&
           (uint32_t)(in->frame_id-p.last_frame)<0x80000000u);
    if(p.fresh){p.last_frame=in->frame_id;p.clocked=1;}
    if((uint32_t)(in->now_us-in->capture_us)>90000u)p.fresh=0;
    p.stale=p.fresh?0:p.stale+in->dt;
    if(p.stale>.125f || (uint32_t)(in->now_us-in->capture_us)>125000u)p.mode=HALT;
}
void sc_vision(const uint8_t g[SC_H][SC_W],const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in,SCVision *v)
{
    integrate(in);
    memset(&obs,0,sizeof(obs));
    v->look_y=PV_LOOK;
    if(p.mode==HALT){v->flags=PV_HALT;return;}
    if(!p.fresh)return;
    read_road(g,rgb,v,&obs,p.half);
    if(obs.usable<64){p.mode=HALT;v->flags=PV_HALT;v->valid=0;return;}
    if(p.mode==START){
        v->flags|=PV_START;
        obs.spacing=portal_spacing();
        float start=detect_start();
        if(start>0){tr.entry_sum+=tr.pos.x+start;tr.entry_n++;}
        /* 黑屏、白屏和只有背景的图像不能作为起步依据。 */
        if(obs.center_white<20||obs.blue<24){p.mode=HALT;v->flags|=PV_HALT;v->valid=0;return;}
    }
    float ring_rate=.25f;
#ifdef PV_PACE
    /* 连续短弯后的舵已回正，车身角速度仍有滞后。增加候选搜索机会。
     * 仍需同侧闭合岛、几何一致和至少四次实测才会转向。 */
    if(fabsf(p.prev_angle)<.060f)ring_rate=.43f;
#endif
    if((p.mode==TRACK_ROAD||p.mode==APPROACH) && p.path>p.ban_until &&
        fabsf(in->gyro_z)<ring_rate && !(v->flags&(SC_STRIPE|SC_BRICK))){
        islands(&obs);
        if(obs.ahead[0]>0)v->flags|=PV_LEFT;
        if(obs.ahead[1]>0)v->flags|=PV_RIGHT;
    }
    if(p.mode==APPROACH || p.mode==LOOP){
        v->flags|=p.side>0?PV_LEFT:PV_RIGHT;
        if(p.both)v->flags|=PV_BOTH;
    }
    if(p.mode==APPROACH)v->flags|=PV_APPROACH;
    if(p.mode==LOOP||p.mode==TURN_BACK)v->flags|=PV_TURNING;
    if(p.mode==EXIT_LINE||p.mode==TURN_BACK||p.mode==REACQUIRE)v->flags|=PV_TRANSFER;
    if(p.mode==REACQUIRE)v->flags|=PV_REJOIN;
    if(p.mode==OUTSIDE)v->flags|=PV_TRANSFER|PV_LONG;
    if(p.mode==LEAVE)v->flags|=PV_EXIT;
    /* During a deliberate manoeuvre the straight in the frame is not the
     * chosen branch. Keep raw edges but never claim an edge-only centre. */
    if(p.mode==LOOP||p.mode==EXIT_LINE||p.mode==TURN_BACK||p.mode==REACQUIRE||p.mode==OUTSIDE||
       (p.mode==APPROACH&&p.goal-p.path<.60f))v->valid=0;
}

/* Collect repeated image observations of the same island and estimate its
 * tangency by the forward position of the fitted centre in the car frame. */
static void ring_evidence(void)
{
    if(p.mode==TRACK_ROAD && p.path-p.last_seen>.23f){
        for(int i=0;i<2;i++){p.votes[i]=0;p.approach[i]=p.sizes[i]=0;}
    }
    for(int i=0;i<2;i++){
        if(!obs.ahead[i])continue;
        if(p.votes[i]&&fabsf(p.approach[i]/p.votes[i]-p.path-obs.ahead[i])>.2f)continue;
        p.votes[i]++;p.last_seen=p.path;p.approach[i]+=p.path+obs.ahead[i];
        p.sizes[i]+=obs.radius[i];
    }
    if(p.votes[0]<4&&p.votes[1]<4)return;
    if(p.mode==TRACK_ROAD){p.mode=APPROACH;p.lock=p.yaw;}
    p.both=p.votes[0]>=4&&p.votes[1]>=4;
    p.side=p.votes[0]>=4?1:-1;
    int n=p.votes[0]+p.votes[1];
    p.goal=(p.approach[0]+p.approach[1])/n;
    p.radius=clip_p((p.sizes[0]+p.sizes[1])/n,.50f,.68f);
}

/* Integrate gyroscope heading, use distance only for a soft feedforward
 * reference. The actual angle decides whether one revolution is complete. */
static float curved(float angle)
{
    float desired=(p.path-p.turn_at)/p.radius;
    float actual=p.side*(p.yaw-p.turn_yaw);
    float corr=clip_p(desired-actual,-.12f,.12f);
    float coast=p.last_speed*(.051f+.50f*steer_time());
    /* 八字换向时还需从回正过渡到反向转舵。 */
    if(p.mode==LOOP && p.both && !p.done)coast+=p.last_speed*.50f*atanf(PV_WHEELBASE/p.radius)/STEER_RATE;
    if(actual>=angle-coast/p.radius){
        if(p.mode==LOOP && p.both && !p.done){
            p.done=1;
            p.turn_yaw+=p.side*2.f*PI_F;
            p.turn_at=p.path+p.last_speed*(.016f+steer_time());
            p.side=-p.side;
        }else if(p.mode==LOOP){
            p.mode=LEAVE;p.stop_at=p.path+.58f;p.ban_until=p.path+1.50f;
            return heading_control(p.lock);
        }else{
            p.mode=REACQUIRE;p.stop_at=p.path+.58f;
            return heading_control(p.lock);
        }
    }
    return p.side*(atanf(PV_WHEELBASE/p.radius)+.32f*corr);
}

void sc_control(const SCInput *in,const SCVision *v,SCDrive *u)
{
    float angle=0,speed=.59f;
    if(p.mode==START){
        if(obs.spacing && p.path<.38f){p.spacing_sum+=obs.spacing;p.spacing_hits++;}
        if(p.spacing_hits>=4)p.spacing=p.spacing_sum/p.spacing_hits;
        if(obs.bottom>=10 && p.path>.3f && v->valid){
            p.mode=TRACK_ROAD;p.ban_until=p.path+.85f;p.blind=0;
            tr.min_x=tr.pos.x;
            if(tr.entry_n)tr.entry_x=tr.entry_sum/tr.entry_n;
        }else if(p.path>4.20f)p.mode=HALT;
        angle=heading_control(0);
    }
    if(p.mode>=TRACK_ROAD && p.mode<=LEAVE)remember();
    if((p.mode==TRACK_ROAD||p.mode==APPROACH)&&p.fresh)ring_evidence();
    if(p.mode==TRACK_ROAD){
#ifdef PV_PACE
        if(pace_exit_seen(in)){
#else
        if(obs.end_m>0&&fabsf(in->gyro_z)<.22f){
            if(!p.end_hits)p.first_end=p.path+obs.end_m;
            if(fabsf(p.path+obs.end_m-p.first_end)<.10f)p.end_hits++;
            else p.end_hits=0;
        }else p.end_hits=0;
        if(p.end_hits>=4){
#endif
            p.lock=p.yaw;p.turn_at=p.path+obs.end_m+.40f;
            if(fabsf(p.spacing)>.62f&&fabsf(p.spacing)<.98f && cosf(p.yaw)<-.96f
#if defined(QJ_TANGENT) && QJ_TANGENT
                && fabsf(sinf(p.yaw))<.064f
#endif
                && fabsf(p.spacing-tr.pos.y)<.16f
                && tr.entry_n>=4 && fabsf(tr.pos.x-obs.end_m-tr.entry_x)<.22f){
                p.mode=EXIT_LINE;p.side=p.spacing>0?1:-1;p.radius=.5f*fabsf(p.spacing);
            }else if(plan_outside(p.yaw,obs.end_m)){
                p.mode=OUTSIDE;p.stop_at=p.path+tr.used*LINK_STEP+.25f;
            }else p.mode=HALT;
        }
        if(v->valid&&p.fresh){
            angle=image_control(v->error_px);p.blind=0;
            /* 保存最近一次近似直行的航向，和下方进入保向的阈值一致。 */
            if(fabsf(angle)<.095f)p.lock=p.yaw;
        }else{
            p.blind+=in->dt;
            angle=fabsf(p.prev_angle)<.095f?heading_control(p.lock):p.prev_angle;
            speed=.49f;
            if(p.blind>1.9f)p.mode=HALT;
        }
    }
    if(p.mode==APPROACH){
        speed=.51f;
        if(p.goal-p.path>.80f && v->valid){angle=image_control(v->error_px);p.lock=p.yaw;}
        else angle=heading_control(p.lock);
        if(p.path>=p.goal-lead_distance(RING_LEAD)){
            p.mode=LOOP;p.turn_yaw=p.yaw;p.turn_at=p.goal;p.done=0;
        }
    }
    if(p.mode==LOOP){speed=.50f;angle=curved(2.f*PI_F);}
    if(p.mode==LEAVE){
        angle=heading_control(p.lock);speed=.52f;
        /* 短接直道时，若仍等足 58 cm，等到恢复扫线时出口可能已在相机下方。
         * 允许横向断边证据提前结束保持，仍须经过正常的多帧出口确认。 */
        if(p.path>=p.stop_at || (!PV_FIXED_HOLD && obs.end_m>0 && fabsf(in->gyro_z)<.22f)){
            p.mode=TRACK_ROAD;p.blind=0;p.end_hits=0;
        }
    }
    if(p.mode==EXIT_LINE){
        angle=heading_control(p.lock);speed=.48f;
        if(p.path>=p.turn_at-lead_distance(GAP_LEAD)){
            p.mode=TURN_BACK;p.turn_yaw=p.yaw;p.lock+=p.side*PI_F;
        }
    }
    if(p.mode==TURN_BACK){speed=.46f;angle=curved(PI_F);}
    if(p.mode==REACQUIRE){
        angle=heading_control(p.lock);speed=.45f;
        if(obs.bottom>=11 && p.path>p.stop_at-.38f){
            p.mode=TRACK_ROAD;p.blind=0;p.end_hits=0;p.ban_until=p.path+.75f;
            tr.count=tr.overflow=0;tr.min_x=tr.pos.x;
        }else if(p.path>p.stop_at+.18f)p.mode=HALT;
    }
    if(p.mode==OUTSIDE){
        speed=.46f;
        if(!follow_link(p.yaw,&angle)||p.path>p.stop_at)p.mode=HALT;
        else if(tr.used-tr.at<26 && obs.bottom>=10){
            p.mode=TRACK_ROAD;p.blind=0;p.end_hits=0;p.ban_until=p.path+.75f;
            tr.count=tr.overflow=0;tr.min_x=tr.pos.x;
            /* 每圈在重见入口时重新对齐局部坐标，避免累计漂移。 */
            tr.pos.x=tr.entry_x-forward_x[109];
            tr.pos.y=0;p.yaw=0;p.lock=0;
        }
    }
#ifdef PV_SPORT
    speed=sport_setpoint(speed);
    angle=sport_angle(angle);
    float ds=(speed>p.speed_target?SPORT_ACCEL:SPORT_BRAKE)*in->dt,da=STEER_RATE*in->dt;
#else
    float ds=SPEED_RATE*in->dt,da=STEER_RATE*in->dt;
#endif
    p.speed_target+=clip_p(speed-p.speed_target,-ds,ds);
    u->speed_mps=p.speed_target;
    u->steer_rad=p.prev_angle+clip_p(clip_p(angle,-.59f,.59f)-p.prev_angle,-da,da);
    u->stop=p.mode==HALT;
    p.prev_angle=u->steer_rad;
}

