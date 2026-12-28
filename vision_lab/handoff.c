#include "handoff.h"

/* 只是回放测试的数值，不是比赛门限。实车按速度、帧率、制动距离重新算。 */
enum { MAX_AGE_MS = 45, MAX_NAV_MS = 3000,
       EXIT_FRAMES = 2, ENTRY_FRAMES = 3, MISS_FRAMES = 4 };

void handoff_init(Handoff *h, int at_garage, uint32_t now)
{
    *h = (Handoff){0};
    h->state = at_garage ? GAP_NAV : FOLLOW;
    h->gap_since = now;
}

int handoff_update(Handoff *h, const Evidence *e, uint32_t now)
{
    if (h->state == FAULT) return FAULT; /* 需人工确认后复位 */
    if (!e || now - e->capture_ms > MAX_AGE_MS ||
        (h->state != FOLLOW && now - h->gap_since > MAX_NAV_MS))
        return h->state = FAULT;

    if (h->has_frame) {
        uint32_t delta = e->id - h->last_id;
        if (delta == 0 || delta > UINT32_MAX / 2) return h->state;
        if (delta > 1) h->matches = h->exits = 0; /* 跳帧不能算连续确认 */
    }
    h->has_frame = 1;
    h->last_id = e->id;
    if (h->state == FOLLOW) {
        h->exits = e->exit_evidence ? h->exits + 1 : 0;
        h->missing = e->track_ok ? 0 : h->missing + 1;
        if (h->exits >= EXIT_FRAMES) {
            if (!e->route_ready) return h->state = FAULT;
            h->state = GAP_NAV;
            h->gap_since = now;
            h->matches = h->missing = h->exits = 0;
        } else if (h->missing >= MISS_FRAMES) {
            h->state = FAULT; /* 未知原因丢线，不允许自动认作断路 */
        }
    } else {
        if (!e->route_ready) return h->state = FAULT;
        if (e->entry_match && e->track_ok) {
            h->state = REACQUIRE;
            if (++h->matches >= ENTRY_FRAMES) {
                h->state = FOLLOW;
                h->matches = 0;
            }
        } else {
            h->state = GAP_NAV;
            h->matches = 0;
        }
    }
    return h->state;
}
