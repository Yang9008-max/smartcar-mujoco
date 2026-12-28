/* 断路练习。只存本圈轮速和陀螺仪推算出的轨迹。没有读场景文件。
 * 假设起步时已正对入口，外侧有足够蓝布。长外绕要求出入方向相近，
 * QJ_TANGENT 还可以连接离场与入场方向接近相反的相邻断口。
 * 未见过的路、墙或电缆都无法由这张稀疏轨迹推断出来。
 */
#ifndef PILOT_GAP_H
#define PILOT_GAP_H

#define TRACE_N 1600
#define LINK_N 900
#define LINK_STEP .021f
typedef struct { float x,y; } PointP;
typedef struct {
    PointP pos,trail[TRACE_N],link[LINK_N];
    int count,used,at,overflow,entry_n;
    float entry_sum,entry_x,min_x;
#if defined(QJ_TANGENT) && QJ_TANGENT
    float join_radius;
    int join_begin;
#endif
} TraceP;
static TraceP tr;
static float dist2_p(PointP a,PointP b){
    return square_p(a.x-b.x)+square_p(a.y-b.y);
}

static void remember(void)
{
    if(tr.count && dist2_p(tr.trail[tr.count-1],tr.pos)<square_p(.050f))return;
    if(tr.count>=TRACE_N){tr.overflow=1;return;}
    if(tr.pos.x<tr.min_x)tr.min_x=tr.pos.x;
    tr.trail[tr.count++]=tr.pos;
}

static int add_link(PointP q)
{
    if(tr.used>=LINK_N)return 0;
    tr.link[tr.used++]=q;return 1;
}
static int straight_link(float x,float y)
{
    PointP start=tr.link[tr.used-1],goal={x,y};
    int n=(int)ceilf(sqrtf(dist2_p(start,goal))/LINK_STEP);
    if(n>LINK_N-tr.used)return 0;
    for(int k=1;k<=n;k++){
        float f=(float)k/n;
        if(!add_link((PointP){start.x+(x-start.x)*f,start.y+(y-start.y)*f}))return 0;
    }
    return 1;
}
static int arc_link(float heading,float angle,float radius)
{
    PointP a=tr.link[tr.used-1];
    float r=angle>0?radius:-radius;
    int n=(int)ceilf(fabsf(angle)*radius/LINK_STEP);
    for(int k=1;k<=n;k++){
        float b=heading+(angle*k)/n;
        if(!add_link((PointP){a.x+r*(sinf(b)-sinf(heading)),a.y-r*(cosf(b)-cosf(heading))}))return 0;
    }
    return 1;
}

/* 每隔约 4 cm 检查规划路径。白路半宽 23 cm、车半宽约 9 cm，另留约 7 cm。
 * 两个断口与本车合法进出重叠的部分由单独的直进直出段处理。
 */
static int corridor_open(int leave,int enter)
{
    if(leave>=enter)return 0;
    for(int i=leave;i<=enter;i+=2){
        for(int j=0;j<tr.count;j++){
            if(dist2_p(tr.link[i],tr.trail[j])<square_p(.39f))return 0;
        }
    }
    return 1;
}
#if defined(QJ_TANGENT) && QJ_TANGENT
/* 入口方向定义为局部 +X。本圈累计姿态与相机量出的出口余量是唯一定位依据。
 * 生成一条从当前方向出发、与入口方向相切的圆弧。只接受相邻、近反向的两口。
 * 车体系和场地坐标在镜像情况下共用同一套符号。 */
static int tangent_link(float yaw,float edge)
{
    if(tr.overflow || tr.entry_n<4 || tr.count<20 || !(edge>.05f && edge<1.6f))return 0;
    float side=tr.pos.y>0?1.f:-1.f;
    float h=side*tr.pos.y,alpha=side*atan2f(-sinf(yaw),-cosf(yaw));
    float s=sinf(alpha),c=cosf(alpha);
    if(c<.88f || h<.47f || h>2.50f || fabsf(tr.pos.x-edge*c-tr.entry_x)>1.4f)return 0;
    /* 末端至少留出 0.82 m 正对入口的直道，以便寻找白路。
     * 直行 d 后只剩 h-d sin(alpha) 的横向间隔。
     * 圆弧横向位移为 R(1+cos(alpha))，纵向位移为 R sin(alpha)。 */
    float d=fmaxf(edge+.29f,tr.pos.x-tr.entry_x+.82f+h*s/(1.f+c));
    float radius=(h-d*s)/(1.f+c);
    if(radius<.295f || radius>1.1f || d>2.45f)return 0;
    tr.used=tr.at=0;
    if(!add_link(tr.pos)||!straight_link(tr.pos.x-d*c,tr.pos.y-side*d*s))return 0;
    tr.join_begin=tr.used-1;
    int leave=(int)ceilf((edge+.43f)/LINK_STEP);
    if(!arc_link(yaw,side*(PI_F-alpha),radius))return 0;
    PointP end=tr.link[tr.used-1];
    if(fabsf(end.y)>.003f||end.x>tr.entry_x-.70f)return 0;
    if(!straight_link(tr.entry_x+.09f,0.f))return 0;
    /* 轨迹从车头刚看到白路时开始记录，包含入口外约 0.3 m 的蓝布。
     * 和长断路分支一样，最后的合法进场直道单独处理。 */
    int enter=tr.used-1-(int)ceilf(.88f/LINK_STEP);
    if(!corridor_open(leave,enter))return 0;
    tr.join_radius=radius;
    return 1;
}
#endif
static int plan_outside(float yaw,float edge)
{
    if(tr.overflow||tr.entry_n<4||tr.count<20)return 0;
#if defined(QJ_TANGENT) && QJ_TANGENT
    tr.join_radius=0.f;
    if(cosf(yaw)<0.f)return tangent_link(yaw,edge);
#endif
    /* 坐标原点为本次发车位置。+x 沿最初的车头方向。 */
    float side=tr.pos.y>0?1.f:-1.f;
    float span=fabsf(tr.pos.y),ahead=tr.pos.x+edge;
    if(cosf(yaw)<.988f||span<1.6f||span>7.0f)return 0;
    /* 往已经走过的白路后方退，留出半个车身和四分之一圆弧。 */
    float outer=tr.min_x-.20f;
    if(outer<.55f||ahead<=outer+.55f)return 0;
    tr.used=tr.at=0;
    if(!add_link(tr.pos)||!straight_link(ahead+.13f,tr.pos.y))return 0;
    if(!arc_link(0,side*PI_F,.38f))return 0;
    int leave=tr.used-1-(int)(.70f/LINK_STEP);
    if(!straight_link(outer,tr.link[tr.used-1].y))return 0;
    if(!arc_link(side*PI_F,side*PI_F*.5f,.50f))return 0;
    if(!straight_link(outer-.50f,side*.50f))return 0;
    if(!arc_link(-side*PI_F*.5f,side*PI_F*.5f,.50f))return 0;
    if(!straight_link(tr.entry_x+.09f,0))return 0;
    int enter=tr.used-1-(int)(.88f/LINK_STEP);
    if(leave<0||enter>=tr.used)return 0;
    return corridor_open(leave,enter);
}

/* 沿本次刚生成的连接线跟踪。仅在当前位置附近更新索引，防止吸到旁边的路。 */
static int follow_link(float yaw,float *steer)
{
    float best=10.f;
    int match=tr.at;
    for(int k=tr.at;k<tr.used && k<=tr.at+12;k++){
        float d=dist2_p(tr.link[k],tr.pos);
        if(d<best){best=d;match=k;}
    }
    if(best>.020f||match+2>=tr.used)return 0;
    tr.at=match;
    int k=match+12;
    if(k>=tr.used)k=tr.used-1;
    float dx=tr.link[k].x-tr.pos.x,dy=tr.link[k].y-tr.pos.y;
    float lateral=dy*cosf(yaw)-dx*sinf(yaw);
    *steer=atan2f((2.f*PV_WHEELBASE)*lateral,dx*dx+dy*dy);
    return 1;
}
#endif
