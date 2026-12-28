#include "trace.h"

/* 从北开始顺时针排列。y 朝下，左边界从西往北找，右边界镜像。 */
static const int dx[8] = { 0, 1, 1, 1, 0,-1,-1,-1 };
static const int dy[8] = {-1,-1, 0, 1, 1, 1, 0,-1 };

static int direction(int x, int y)
{
    for (int i = 0; i < 8; ++i)
        if (dx[i] == x && dy[i] == y) return i;
    return -1;
}

void trace_border(const uint8_t *g, const Result *r, int right, Contour *p)
{
    p->count = 0;
    int y = BOTTOM;
    while (y >= TOP && r->row[y].kind != OBSERVED) --y;
    if (y < TOP) return;
    int x = right ? r->row[y].right : r->row[y].left;
    int step = right ? -1 : 1;
    int back = right ? 2 : 6; /* 起点外侧的第一个黑点 */
    const int start_x = x, start_y = y, start_back = back;
    while (p->count < MAX_POINTS) {
        p->x[p->count] = x;
        p->y[p->count] = y;
        ++p->count;
        /* 碰到画框后停止，不把画框虚构成真实路沿。 */
        if (x == 0 || x == W-1 || y <= TOP || y > start_y) break;
        int hit = -1;
        for (int k = 0; k < 8; ++k) {
            int dir = (back + step * k + 8) % 8;
            int u = x + dx[dir], v = y + dy[dir];
            if (v < TOP || v > start_y) continue;
            int th = r->row[v].threshold;
            if (th >= 0 && g[v*W+u] > th) {
                hit = dir;
                break;
            }
        }
        if (hit == -1) break;
        /* 保存“命中前刚扫过的黑点”相对新白点的方向。
         * 下一轮从这个方向开始重新旋转，不能每一步都从北开始。 */
        int prev = (hit - step + 8) % 8;
        back = direction(dx[prev]-dx[hit], dy[prev]-dy[hit]);
        if (back < 0) break;
        x += dx[hit];
        y += dy[hit];
        if (x == start_x && y == start_y && back == start_back) break;
    }
}
