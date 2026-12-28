#include "vision.h"

/* 第 1 课。先假定 seed 在亮路面内，从一个白点向两边走。
 * 输入整行的第一个地址，而非二维数组的行号。成功才写左右边界。 */
int scan_one_row(const uint8_t *line, int seed, int threshold, int *left, int *right)
{
    if (seed < 0 || seed >= W || line[seed] <= threshold) return 0;
    int l = seed, r = seed;
    while (l > 0     && line[l - 1] > threshold) --l;
    while (r < W - 1 && line[r + 1] > threshold) ++r;
    *left = l;
    *right = r;
    return 1;
}

static int abs_i(int n) { return n < 0 ? -n : n; }

Config default_config(void)
{
    Config c = { TH_AUTO, 130, 64, 52, 146, W - 1 };
    return c;
}

int width_at(const Config *c, int y)
{
    /* 直道上做两点近似即可起步，有条件就换成逐行标定表。 */
    int range = BOTTOM - TOP;
    return (c->near_width * (y - TOP) + c->far_width * (BOTTOM - y) + range/2) / range;
}

/* 第 2 课。只使用包含路面的行。最大化两组亮度的类间方差。
 * 不用 32 位整数做平方。并列时取第一个最优平台的中间值。
 * 若 ROI 基本没有反差，返回 -1 表示无法分割。 */
int otsu(const uint8_t *g, int first, int last)
{
    int hist[256] = {0};
    int count = 0, sum = 0;
    if (first < 0 || last >= H || first > last) return -1;
    for (int y = first; y <= last; ++y) {
        for (int x = 0; x < W; ++x) {
            int v = g[y * W + x];
            ++hist[v];
            ++count;
            sum += v;
        }
    }
    int a = 0, sum_a = 0, lo = -1, hi = -1;
    double best = -1.0;
    for (int t = 0; t < 255; ++t) {
        a += hist[t];
        sum_a += t * hist[t];
        int b = count - a;
        if (a == 0 || b == 0) continue;
        double delta = (double)sum_a / a - (double)(sum - sum_a) / b;
        double score = (double)a * b * delta * delta;
        if (score > best) {
            best = score;
            lo = hi = t;
        } else if (score == best && t == hi + 1) {
            hi = t;
        }
    }
    /* 除以 count² 后的单位是灰度级²。36 仅为实验防噪门限。 */
    if (lo < 0 || best < 36.0 * count * count) return -1;
    return (lo + hi) / 2;
}

static void thresholds(const uint8_t *g, const Config *c, Result *out)
{
    out->global_threshold = otsu(g, TOP, BOTTOM);
    for (int begin = TOP; begin <= BOTTOM; begin += 13) {
        int end = begin + 12;
        if (end > BOTTOM) end = BOTTOM;
        int t = out->global_threshold;
        if (c->mode == TH_FIXED) t = c->fixed;
        if (c->mode == TH_BANDS) {
            int local = otsu(g, begin, end);
            if (local >= 0) t = local;
        }
        for (int y = begin; y <= end; ++y) out->row[y].threshold = t;
    }
}

/* 第 3 课。以较近一行的中点作为下一行种子。仅接受与种子、标定路宽
 * 一致的连通亮段。图框边缘并不是实测路沿。这里不会跨越大块黑区。 */
static void measure(const uint8_t *line, int expected, int last_x2, int started, Scan *s)
{
    int l, r;
    int t = s->threshold;
    s->kind = LOST;
    if (t < 0 || !scan_one_row(line, last_x2 / 2, t, &l, &r)) return;

    int width = r - l + 1;
    if ((l == 0 && r == W - 1) || width * 100 > expected * 135) {
        s->kind = TOO_WIDE;
        return;
    }
    if (l == 0 || r == W - 1) {
        /* 只能看到单边时，只允许依赖已建立的轨迹。不把推测送去计算误差。 */
        if (!started || width * 2 < expected || width > expected + 8) return;
        int x2 = l == 0 ? 2 * r - expected + 1 : 2 * l + expected - 1;
        if (x2 < 0 || x2 > 2 * (W - 1) || abs_i(x2 - last_x2) > 16) return;
        s->kind = l == 0 ? RIGHT_ONLY : LEFT_ONLY;
        s->left = l == 0 ? -1 : l;
        s->right = r == W - 1 ? -1 : r;
        s->mid_x2 = x2;
        return;
    }
    /* 拒绝窄斑、单行大跳变。首行允许车辆已有一定的横向偏移。 */
    if (width * 100 < expected * 65 || abs_i(l + r - last_x2) > (started ? 16 : 84)) {
        s->kind = AMBIGUOUS;
        return;
    }
    s->left = l;
    s->right = r;
    s->mid_x2 = l + r;
    s->kind = OBSERVED;
}

/* 第 4 课。只融合前瞻带内实测的双边，权重 1,2,3,4,5,4,3,2,1。
 * 阈值、路宽和跳变门限都需要用自己的车重新验收。 */
static void fuse(const Config *c, Result *r)
{
    int sum = 0, weights = 0;
    for (int dy = -HALF_BAND; dy <= HALF_BAND; ++dy) {
        const Scan *s = &r->row[c->look + dy];
        if (s->kind != OBSERVED) continue;
        int w = HALF_BAND + 1 - abs_i(dy);
        sum += w * (s->mid_x2 - c->ref_x2);
        weights += w;
        ++r->seen;
    }
    if (r->seen >= 6 && r->row[c->look].kind == OBSERVED) {
        r->error_mpx = 500 * sum / weights; /* mid_x2 已经乘过 2，故乘 500 */
        r->quality = TRACK;
    } else {
        r->quality = r->total_seen ? PARTIAL : NO_TRACK;
    }
}

void analyze(const uint8_t *g, const Config *c, Result *r)
{
    r->error_mpx = r->total_seen = r->seen = 0;
    r->global_threshold = r->stop_y = -1;
    r->quality = NO_TRACK;
    for (int y = 0; y < H; ++y) {
        Scan *s = &r->row[y];
        s->left = s->right = s->mid_x2 = s->threshold = -1;
        s->kind = SKIPPED;
    }
    if (c->look < TOP + HALF_BAND || c->look > BOTTOM - HALF_BAND ||
        c->ref_x2 < 0 || c->ref_x2 > 2 * (W-1) ||
        c->far_width < 4 || c->near_width < 4 || c->far_width > W ||
        c->near_width > W || c->fixed < 0 || c->fixed > 255 ||
        c->mode < TH_AUTO || c->mode > TH_BANDS) return;
    thresholds(g, c, r);
    int seed2 = c->ref_x2;
    int misses = 0;
    for (int y = BOTTOM; y >= TOP; --y) {
        Scan *s = &r->row[y];
        measure(g + y * W, width_at(c, y), seed2, r->total_seen > 0, s);
        if (s->kind == OBSERVED) {
            ++r->total_seen;
            seed2 = s->mid_x2;
            misses = 0;
        } else {
            if (s->kind == LEFT_ONLY || s->kind == RIGHT_ONLY) seed2 = s->mid_x2;
            ++misses;
            /* 首行可能被车壳遮挡，允许从下往上找一小段。中途连续缺线
             * 只保留几行搜索机会，不能把远处的另一段白路当作当前赛道。 */
            if (misses >= (r->total_seen ? 5 : 14)) {
                r->stop_y = y;
                break;
            }
        }
    }
    fuse(c, r);
}
