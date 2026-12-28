/* 可复现实验：在入口直道，近处的斑马线和远处的圆环可以同时出现。
 * 基线 finish.c 暂停找环。此版只改变搜索条件，计圈与驾驶沿用基线。
 * 不假定肯定有环，不指定左右，不读场地编号。
 */
#define PV_ENTRY_SCAN 1
#include "finish.c"

static void scan_beyond_stripes(const SCInput *in,SCVision *v)
{
    /* 普通分支当 SC_STRIPE 为真一定未运行 islands。防止重复改写连通区。 */
    if(!p.fresh || !(v->flags&SC_STRIPE) || (v->flags&SC_BRICK))return;
    if(p.mode!=TRACK_ROAD && p.mode!=APPROACH)return;
    if(fabsf(in->gyro_z)>=.25f || !z.armed || z.visits>=Z_PASSES-1)return;
    /* 胶带留下的封闭暗区极薄、很小，不能通过 islands 的物理尺寸检查。
     * 入口观察与正常观察共用 ring_evidence 的四票门限，照常推算切点。 */
    islands(&obs);
    if(obs.ahead[0]>0)v->flags|=PV_LEFT;
    if(obs.ahead[1]>0)v->flags|=PV_RIGHT;
}
