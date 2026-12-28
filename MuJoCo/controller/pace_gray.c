/* 两圈提速试验。IMU / 轮速 / 灰度图，2S 仿真。保留 explore 的识别和停车。
 * 编译本入口即可，不可同 explore_gray.c 分别编译后再链接。 */
#define PV_PACE 1
#ifndef EXP_BEND
#define EXP_BEND 2.23f
#endif
#ifndef EXP_RISE
#define EXP_RISE .765f
#endif
#ifndef SPORT_RING
#define SPORT_RING 2.03f
#endif
#ifndef SPORT_GAP
#define SPORT_GAP 1.72f
#endif
#ifndef PACE_CLIMB
#define PACE_CLIMB .755f
#endif
#ifndef PACE_DESCENT
#define PACE_DESCENT 1.21f
#endif
#ifndef PACE_RING_AY
#define PACE_RING_AY 8.26f
#endif
#ifndef PACE_CRUISE
#define PACE_CRUISE 2.83f
#endif
#ifndef PACE_CROSS
#define PACE_CROSS 3.0f
#endif
#ifndef PACE_FRONT
#define PACE_FRONT .37f
#endif
#ifndef PACE_BRAKE
#define PACE_BRAKE 3.95f
#endif
#ifndef EXP_MAX
#define EXP_MAX 4.06f
#endif
#ifndef PACE_STRIPE
#define PACE_STRIPE 1.68f
#endif
#ifndef PACE_FAR
#define PACE_FAR 1.95f
#endif
#ifndef PACE_TIGHT
#define PACE_TIGHT 2.12f
#endif
#ifndef PACE_RADIUS
#define PACE_RADIUS .54f
#endif
#ifndef PACE_CONFIRM
#define PACE_CONFIRM 1
#endif
#include "smartcar.h"
static void pace_reset(void);
static int pace_exit_seen(const SCInput *);
static void pace_off_road(const SCInput *,const SCVision *);
static float pace_road(const SCInput *,const SCVision *,float,float,int);
#include "explore_gray.c"

static struct {
    int climbing,descending,through,votes,early;
    float tight_until,across,exit_until;
    unsigned int end_bits;
    int extended_hits,extra_confirm;
#ifdef QJ_PACE_REPORT
    float clear,k,far_x,tight_r;
#endif
} pace;

static void pace_reset(void)
{
    memset(&pace,0,sizeof pace);
}

/* 最近五帧至少四次指向同一个出口，最后一帧必须有候选。出弯舵已回正时
 * 可积累观测，但要等角速度降下来才交给原来的断口几何判定。 */
static int pace_exit_seen(const SCInput *in)
{
    float rate=fabsf(in->gyro_z);
    int aligned=rate<.22f || (rate<.61f && fabsf(p.prev_angle)<.055f);
    /* 个别行受背景纹理干扰会有多次跳变。与 read_road 使用相同的
     * 三行门限才判为条纹。孤立坏行可以漏一帧，绝不能给出口加票。 */
    if(!p.fresh || !aligned || obs.stripe>=3 || obs.transverse){
        pace.end_bits=0;pace.exit_until=0;
    }
    int seen=obs.end_m>0 && p.fresh && aligned && !obs.stripe && !obs.transverse;
    if(seen){
        float end=p.path+obs.end_m;
        if(!pace.end_bits || fabsf(end-p.first_end)>=.10f){
            pace.end_bits=0;pace.exit_until=0;
            p.first_end=end;
        }
    }
    pace.end_bits=((pace.end_bits<<1)|(unsigned)seen)&(PACE_CONFIRM?511u:31u);
    /* 补充统计不能延长已经确认的接管资格。连续五帧没看到就撤销。 */
    if(!(pace.end_bits&31u))pace.exit_until=0.f;
    p.end_hits=0;
    for(unsigned b=pace.end_bits&31u;b;b>>=1)p.end_hits+=(int)(b&1u);
    /* 偶发缺边时，末两帧连续看见、车身已直行、仍有刹车距离，
     * 才使用九帧中的五票。位置冲突、横道、条纹及重复帧仍立即清空。
     * 低帧率时九帧横跨的距离过长，保留原来的五帧判据。 */
    pace.extended_hits=p.end_hits;
    for(unsigned b=pace.end_bits>>5;b;b>>=1)pace.extended_hits+=(int)(b&1u);
    pace.extra_confirm=PACE_CONFIRM && p.end_hits<4 && pace.extended_hits>=5 &&
        (pace.end_bits&3u)==3u && in->dt>.001f && in->dt<=.012f &&
        rate<.19f && fabsf(p.prev_angle)<.025f && obs.end_m>=.48f &&
        fabsf(p.path+obs.end_m-p.first_end)<.055f;
    /* 四票已齐但车身尚在回正，可以保留最多 22 cm。
     * 放行这一帧依然要看到同一断口，不能按历史位置盲目离开赛道。 */
    if(seen && (p.end_hits>=4 || pace.extra_confirm))pace.exit_until=p.path+.22f;
    return seen && p.path<pace.exit_until && (rate<.22f || (rate<.39f && fabsf(p.prev_angle)<.022f));
}

/* 出环时车头尚未完全回正。提前查看远处路宽是否逐渐增大，
 * 仅用于预减速，正式确认坡道仍由原本的视觉和姿态条件负责。 */
static int pace_widening(const SCVision *v)
{
    int n=0;
    for(int r=PV_FIRST;r<PV_FIRST+10;r++){
        if(v->left[r]<0 || v->right[r]<0)continue;
        float y=lateral_y(.5f*(v->left[r]+v->right[r]),r);
        float width=(v->right[r]-v->left[r]+1)*metres[r];
        if(fabsf(y)<.085f && width>explore.road_width+.045f && width<.74f)n++;
    }
    return n>=2;
}

static void pace_off_road(const SCInput *in,const SCVision *v)
{
    pace_reset();
    if(p.mode==LEAVE && p.fresh && fabsf(in->gyro_z)<.8f && !obs.transverse)
        pace.early=pace_widening(v);
}

/* 原扫线只到第 35 行（约 1.14 m）。继续检查远处是否两侧平行、中心稳定。
 * islands 会把背景从 0 置为 2，只能把值 1 当成白路面。中途断开马上停止。 */
static float pace_extend(float clear)
{
    for(int r=PV_FIRST-1;r>=PV_TOP && forward_x[r]<PACE_FAR;r--){
        int l=94,b=94;
        if(pavement[r][94]!=1)break;
        while(l>0 && pavement[r][l-1]==1)l--;
        while(b<SC_W-1 && pavement[r][b+1]==1)b++;
        float y=lateral_y(.5f*(l+b),r),width=(b-l+1)*metres[r];
        if(fabsf(y)>.058f || fabsf(width-explore.road_width)>.043f)break;
        clear=forward_x[r];
    }
    return clear;
}

/* 近处边界落在图像外时，检查更远处能否同时看到两条边，以及
 * 正前方是否为连续路面。只有多帧满足才允许穿过，不能把断口当成十字。 */
static float pace_level(const SCInput *in,const SCVision *v,float clear,float limit)
{
    float w=fabsf(in->gyro_z);
    int row_ok=0,far=0,through=1;
    float k=0,far_x=0;
    for(int r=PV_FIRST;r<=PV_LAST;r++){
        float x=forward_x[r];
        if(pavement[r][94]!=1)through=0;
        if(v->left[r]<0||v->right[r]<0)continue;
        float y=lateral_y(.5f*(v->left[r]+v->right[r]),r);
        float width=(v->right[r]-v->left[r]+1)*metres[r];
        if(x>.66f && width>.42f && width<.515f && fabsf(y)<.042f){
            far++;far_x=fmaxf(far_x,x);
        }
        if(x>.43f && x<.64f && width>.42f && width<.565f){
            row_ok++;
            k=fmaxf(k,fabsf(2.f*y)/(x*x+y*y));
        }
    }
    int busy=obs.end_m || obs.stripe>=3 || obs.ahead[0] || obs.ahead[1] ||
             fabsf(slope.nose)>.065f || !p.fresh;
    if(!busy && through && obs.transverse>=4 && w<.22f){
        /* 十字开始进入画面，越过整片白色横道检查后面的路面。 */
        for(int r=PV_FIRST-1;r>=25;r--){
            if(pavement[r][94]!=1)break;
            int l=94,b=94;
            while(l>0 && pavement[r][l-1]==1)l--;
            while(b<SC_W-1 && pavement[r][b+1]==1)b++;
            if(fabsf((b-l+1)*metres[r]-explore.road_width)<.045f &&
               fabsf(lateral_y(.5f*(l+b),r))<.054f){
                far++;far_x=fmaxf(far_x,forward_x[r]);
            }
        }
    }
    if(!busy && through && obs.transverse>=4 && far>=5 && w<.22f){
        if(pace.through<3)pace.through++;
    }else pace.through=0;
#ifdef QJ_PACE_REPORT
    pace.far_x=far_x;
#endif
    if(pace.through>=2)pace.across=p.path+.18f;
    if(busy || !through || w>.3f)pace.across=0.f;
    if(pace.across>p.path && far_x>.66f){
        float exit_cap=sqrtf(square_p(PACE_TIGHT)+7.0f*(far_x-.66f));
        return fmaxf(limit,fminf(PACE_CROSS,exit_cap));
    }
    if(busy || !v->valid)return limit;
    if(w<.46f && clear>.48f && !obs.wide){
        if(clear>1.11f && w<.23f && fabsf(p.prev_angle)<.043f && far>=9)
            clear=pace_extend(clear);
#ifdef QJ_PACE_REPORT
        pace.clear=clear;
#endif
        limit=sqrtf(square_p(EXP_BEND)+2.f*PACE_BRAKE*(clear-PACE_FRONT));
    }
    /* 由地面反投影估计不同前瞻点所需曲率，选最大的一个限制横向加速度。 */
    if(!explore.wall && v->confidence>.85f && !obs.wide && row_ok>=18 &&
       w<1.12f*fmaxf(p.last_speed,.2f) && fabsf(p.prev_angle)<.176f){
        float corner=sqrtf(7.25f/fmaxf(.1f,k));
#ifdef QJ_PACE_REPORT
        pace.k=k;
#endif
        limit=fmaxf(limit,fminf(PACE_CRUISE,corner));
    }
    return limit;
}

/* 刚入急弯时内沿容易超出画面。将外沿投到地面，拟合圆心 (cx,cy)。
 * 在均值附近拟合 x²+y²=2cx·x+2cy·y+c，避免直线的病态解。
 * 只接受弯前、外侧、横向有足够变化的连续样本。返回中心线半径。 */
static float pace_radius(const int16_t *edge,int side)
{
    float sx=0,sy=0,lo=2.f,hi=-2.f;
    int n=0;
    for(int r=PV_LAST;r>=PV_FIRST;r--){
        float x=forward_x[r];
        if(x<.30f || x>1.02f || edge[r]<1)continue;
        float y=lateral_y(edge[r],r);
        lo=fminf(lo,y);hi=fmaxf(hi,y);
        sx+=x;sy+=y;n++;
    }
    if(n<14 || hi-lo<.145f || hi-lo>.35f)return 0;
    float mx=sx/n,my=sy/n,xx=0,yy=0,xy=0,xz=0,yz=0,zz=0;
    for(int r=PV_LAST;r>=PV_FIRST;r--){
        float x=forward_x[r];
        if(x<.30f || x>1.02f || edge[r]<1)continue;
        float y=lateral_y(edge[r],r)-my;
        x-=mx;
        float z=x*x+y*y;
        xx+=x*x;yy+=y*y;xy+=x*y;xz+=x*z;yz+=y*z;zz+=z*z;
    }
    float det=xx*yy-xy*xy;
    if(det<.00012f)return 0;
    float a=(yy*xz-xy*yz)*.5f/det,b=(xx*yz-xy*xz)*.5f/det;
    float mean=(xx+yy)/n,rad2=mean+a*a+b*b;
    float error=zz-n*mean*mean-2.f*(a*xz+b*yz);
    if(error>n*4.f*rad2*square_p(.0037f) || a+mx<.14f || a+mx>.46f ||
       side*(b+my)<.34f || side*(b+my)>.85f)return 0;
    return sqrtf(rad2)-.5f*explore.road_width;
}

static float pace_road(const SCInput *in,const SCVision *v,float clear,float limit,int opening)
{
#ifdef QJ_PACE_REPORT
    pace.clear=pace.k=pace.far_x=pace.tight_r=0;
#endif
    if(!explore.stage){
        pace.climbing=pace.descending=0;
        float w=fabsf(in->gyro_z);
        /* 出环后还在回正，暂时未达到连续三帧的坡道确认条件。 */
        if((opening>=3 || (p.ban_until>p.path && pace_widening(v))) &&
           w<.85f && !obs.transverse && !obs.ahead[0] && !obs.ahead[1] &&
           !z.armed && z.visits && p.path-z.line_s>.26f)
            return fminf(limit,1.f);
        int tight=0;
        if(w<1.55f && v->valid && !obs.end_m && !obs.transverse && !obs.stripe){
            float l=pace_radius(v->right,1),r=pace_radius(v->left,-1);
#ifdef QJ_PACE_REPORT
            pace.tight_r=l>0?l:r;
#endif
            if((l>.39f && l<PACE_RADIUS) || (r>.39f && r<PACE_RADIUS))tight=1;
        }
        if(tight){
            if(pace.votes<4)pace.votes++;
            if(pace.votes>=3)pace.tight_until=p.path+.86f;
        }else if(pace.votes)pace.votes--;
        if(pace.tight_until>0){
            if(p.path<pace.tight_until || (w>2.15f && p.path<pace.tight_until+1.05f)){
                /* 已确认急弯而短暂只剩单边时维持低弯速，避免在弯中猛刹。 */
                if(!v->valid && !obs.end_m && p.blind<.17f && w>2.f && (v->flags&SC_CLIPPED))
                    return PACE_TIGHT;
                return fminf(limit,PACE_TIGHT);
            }
            pace.tight_until=0;
        }
        return pace_level(in,v,clear,limit);
    }
    pace.through=0;
    /* 预判到坡口，进坡后松速。平顶段保持低速，直到后轴也转入下坡。
     * 陀螺积分俯仰由 grade.c 维护，不能直接从加速中的 ax 推断坡度。 */
    if(slope.nose>.09f)pace.climbing=1;
    if(explore.stage==2 && slope.nose<-.14f && fabsf(in->gyro_y)<.3f)
        pace.descending=1;
    if(explore.stage==1 && !pace.climbing)return PACE_CLIMB;
    if(explore.stage==2 && pace.descending)return PACE_DESCENT;
    return limit;
}

/* 长绕行的点列是本车刚用传感器规划的。每隔 3 个点取一条弦，
 * 以相邻弦的夹角估计曲率，按前方曲率和到达距离限制速度。 */
static float pace_link(void)
{
    float left=(tr.used-tr.at)*LINK_STEP;
    float v2=square_p(1.12f)+5.f*fmaxf(0.f,left-1.65f);
    v2=fminf(v2,square_p(2.24f));
    for(int i=tr.at;i+6<tr.used && i<tr.at+80;i+=3){
        PointP a=tr.link[i],b=tr.link[i+3],c=tr.link[i+6];
        float cross=fabsf((b.x-a.x)*(c.y-b.y)-(b.y-a.y)*(c.x-b.x));
        float lens=dist2_p(a,b)*dist2_p(b,c)*dist2_p(a,c);
        if(cross<.00001f || lens<1.e-11f)continue;
        float radius=.5f*sqrtf(lens)/cross;
        float d=fmaxf(0.f,(i-tr.at)*LINK_STEP-.40f);
        v2=fminf(v2,5.1f*radius+5.6f*d);
    }
    return sqrtf(v2);
}

static float sport_setpoint(float fallback)
{
    float base=explore_setpoint(fallback);
    if(p.mode==OUTSIDE && p.fresh
#if QJ_TANGENT
       && tr.join_radius==0.f
#endif
    )return pace_link();
    /* 第三次确认计时线后仍由 finish.c 按剩余距离制动。 */
    if(p.mode==TRACK_ROAD && z.visits==Z_PASSES && p.fresh)return 1.34f;
    if(!p.fresh){pace.through=0;pace.across=0;}
    /* 小环换向时按入环视觉估计的半径降速，给内侧后轮留余量。 */
    if(p.mode==APPROACH || p.mode==LOOP)
        base=fminf(base,sqrtf(7.22f*p.radius));
    if(p.mode==TRACK_ROAD && (z.armed || !z.visits || p.path<z.line_s+.23f)){
        int finish=z.armed ? z.visits>=Z_PASSES-1 : z.visits>=Z_PASSES;
        if(!finish && p.fresh && !explore.stage && !obs.end_m)
            return fminf(PACE_STRIPE,explore.cap);
    }
    if(p.mode==APPROACH || p.mode==EXIT_LINE){
        float left=(p.mode==APPROACH?p.goal:p.turn_at)-p.path;
        return fminf(2.96f,sqrtf(base*base+6.5f*fmaxf(0.f,left-.35f)));
    }
    if(p.mode==LEAVE && !obs.end_m)return pace.early?1.f:fminf(1.96f,SPORT_RING);
    if(p.mode==LOOP){
        /* 以实际转角规划进出环，不把接近换向的速度抬高。
         * 半径来自相机，陀螺积分来自 pilot.c。 */
        float a=p.side*(p.yaw-p.turn_yaw);
        float rise=clip_p((a-.57f)/.57f,0.f,1.f);
        float fall=clip_p((5.62f-a)/.81f,0.f,1.f);
        float peak=fminf(2.21f,sqrtf(PACE_RING_AY*p.radius));
        return base+fminf(rise,fall)*fmaxf(0.f,peak-base);
    }
    return base;
}

#ifdef QJ_PACE_REPORT
/* 桌面回放专用。只允许在控制完成后读取，不会注入任何裁判量。 */
int qj_exit_window(void){return pace.extended_hits+100*pace.extra_confirm;}
int qj_pace_report(float *f,int n)
{
    if(!f || n<18)return 0;
    f[0]=(float)p.mode;f[1]=pace.clear;f[2]=pace.k;f[3]=pace.far_x;
    f[4]=pace.tight_r;f[5]=(float)(pace.tight_until>0.f);
    f[6]=(float)(pace.across>p.path);f[7]=explore.cap;
    f[8]=(float)explore.stage;f[9]=slope.nose;f[10]=(float)pace.descending;
    f[11]=p.radius;f[12]=p.side*(p.yaw-p.turn_yaw);f[13]=obs.end_m;
    f[14]=(float)p.end_hits;f[15]=(float)(p.path<pace.exit_until);
    f[16]=(float)z.visits;f[17]=explore.road_width;
    return 18;
}
#endif
