/* 入口计时线旁的环岛复测。放入控制器副本的 experiments 目录，作为 entry.c 编译。
 * 计时线和环岛各自投票。时间线确认后，允许已看到的候选继续收集证据。
 * 正常巡线、终点和重复画面不延长搜索。 */
#define PV_ENTRY_SCAN 1
#include "finish.c"

static void scan_beyond_stripes(const SCInput *in,SCVision *v)
{
    if(!p.fresh || !(v->flags&SC_STRIPE) || (v->flags&SC_BRICK))return;
    if(p.mode!=TRACK_ROAD && p.mode!=APPROACH)return;
    if(fabsf(in->gyro_z)>=.25f)return;
    int waiting=z.armed && z.visits<Z_PASSES-1;
    int follow=!z.armed && z.visits>0 && z.visits<Z_PASSES &&
        p.mode==TRACK_ROAD && (p.votes[0] || p.votes[1]) &&
        p.path>=z.last_s && p.path-z.last_s<=.18f &&
        z.line_s-p.path>.25f;
    if(!waiting && !follow)return;
    /* 再从本帧图像找一次闭合暗区，仍然由 ring_evidence 做位置和四票检查。 */
    islands(&obs);
    if(obs.ahead[0]>0)v->flags|=PV_LEFT;
    if(obs.ahead[1]>0)v->flags|=PV_RIGHT;
}
