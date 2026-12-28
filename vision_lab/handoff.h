#ifndef HANDOFF_H
#define HANDOFF_H
#include <stdint.h>

/* 这是接管逻辑的桌面练习，不输出电机命令。调用方必须另做超时看门狗。
 * 以下入口/出口证据来自任务层，不是单行算法能直接给出的结论。 */
enum { FOLLOW, GAP_NAV, REACQUIRE, FAULT };
typedef struct {
    uint32_t id, capture_ms;
    int track_ok;       /* 前瞻带可用 */
    int exit_evidence;  /* 出口几何 + 赛程上下文确认，如同向道路的截断 */
    int route_ready;    /* 已确认到正确入口的可行驶路径，沿途不压其它 PVC */
    int entry_match;    /* 入口的方位、朝向、投影宽度和行进方向均符合预期 */
} Evidence;
typedef struct {
    uint32_t last_id, gap_since;
    int state, has_frame, exits, matches, missing;
} Handoff;

void handoff_init(Handoff *h, int at_garage, uint32_t now);
int handoff_update(Handoff *h, const Evidence *e, uint32_t now);
#endif
