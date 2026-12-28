/* 共用的灰度控制器。PC、ARM 和实物工程各编译这一个入口，不能另编译它包含的 .c。 */
#include "port/profile.h"
#define PV_MONO 1
#include "experiments/terrain.c"

/* 只有确实完全不读取 RGB 的控制器才实现此标志函数。 */
int qj_gray_driver_v1(void){return 1;}

/* 仅供离线对照使用。输入相机单帧时，绕过出库、校零和计圈，复用实际的
 * read_road 扫线。不要和运行中的驾驶器交错调用，它们共用暂存区。 */
void qj_line_probe(const uint8_t gray[SC_H][SC_W], SCVision *v)
{
    Evidence one={0};
    memset(v,0,sizeof *v);
    for(int i=0;i<SC_H;i++)v->left[i]=v->right[i]=v->mid2[i]=-1;
    optical_setup();
    read_road(gray,NULL,v,&one,.230f);
}

#ifdef QJ_GAP_REPORT
/* 单向读取刚结束的控制周期。仅离线复算使用，不参与控制。 */
int qj_gap_report(float *dst,int n){
    if(!dst||n<20)return 0;
    dst[0]=(float)p.mode;dst[1]=p.path;dst[2]=p.yaw;
    dst[3]=tr.pos.x;dst[4]=tr.pos.y;dst[5]=tr.entry_x;
    dst[6]=cal.offset;dst[7]=cal.corrected.gyro_z;dst[8]=p.last_speed;
    dst[9]=p.spacing;dst[10]=obs.end_m;dst[11]=(float)p.end_hits;
    dst[12]=p.radius;dst[13]=p.turn_at;dst[14]=p.lock;dst[15]=(float)p.side;
#if defined(QJ_TANGENT) && QJ_TANGENT
    if(p.mode==OUTSIDE && tr.join_radius>0.f)dst[12]=tr.join_radius;
#endif
    dst[16]=(float)tr.used;dst[17]=(float)tr.at;dst[18]=(float)dock.active;
    dst[19]=(float)dock.seen.rows;
    return 20;
}
#endif

