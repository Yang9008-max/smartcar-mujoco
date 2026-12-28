/* 对照讲解专用。用和 pilot.c 相同的代码输出中间结果，不读仿真器真值。 */
#define PV_DEBUG 1
#include "../pilot.c"
#if defined(_WIN32)
#define EXPLAIN_API __declspec(dllexport)
#else
#define EXPLAIN_API __attribute__((visibility("default")))
#endif

/* 调用者在 sc_step 之后取一份快照，标签是 188x120 字节，数值共 26 个 float。 */
EXPLAIN_API void pv_evidence(uint8_t *labels,float *values)
{
    const float sample[]={
        p.mode,p.side,p.both,p.votes[0],p.votes[1],
        obs.ahead[0],island_y[0],obs.radius[0],
        obs.ahead[1],island_y[1],obs.radius[1],
        p.radius,p.goal-p.path,obs.end_m,p.end_hits,
        obs.spacing,p.spacing,obs.stripe,obs.red,obs.transverse,
        obs.bottom,p.yaw,p.path,p.blind,p.stale,p.fresh
    };
    if(p.fresh)memcpy(labels,classes,sizeof(classes));
    else memset(labels,0,sizeof(classes));
    memcpy(values,sample,sizeof(sample));
}

