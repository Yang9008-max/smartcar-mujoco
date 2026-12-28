#ifndef TRACK_VISION_H
#define TRACK_VISION_H
#include <stdint.h>

/* 练习图为 188×120、无行填充的灰度图。原点左上，右为 +x，下为 +y。
 * 这个分辨率只是实验约定。算法和赛题都没有指定具体相机型号。 */
enum { W = 188, H = 120, TOP = 24, BOTTOM = 114, HALF_BAND = 4 };
enum { TH_AUTO, TH_FIXED, TH_BANDS };
enum { SKIPPED, OBSERVED, LEFT_ONLY, RIGHT_ONLY, LOST, TOO_WIDE, AMBIGUOUS };
enum { NO_TRACK, PARTIAL, TRACK };

typedef struct {
    int mode, fixed;             /* 全局大津 / 手动 / 分带大津，灰度阈值 */
    int look;                    /* 前瞻行，范围 [TOP+4, BOTTOM-4] */
    int far_width, near_width;   /* 在 TOP 和 BOTTOM 行标定的直道路宽，单位 px */
    int ref_x2;                  /* 参考列 ×2，187 表示 93.5 px */
} Config;

typedef struct {
    int left, right;            /* 最左/右的白点列号，缺失用 -1 表示 */
    int mid_x2;                 /* 中点 ×2，避免丢掉 0.5 像素 */
    int kind;                   /* 实测、单边估计、丢失等，绝不把估计画成实测 */
    int threshold;
} Scan;

typedef struct {
    Scan row[H];
    int quality;                 /* TRACK 才给误差，PARTIAL 和 NO_TRACK 必须拒用 */
    int seen;                    /* 前瞻 9 行中，双边都能看见的行数 */
    int total_seen;              /* 整个 ROI 的有效双边行数 */
    int global_threshold;
    int error_mpx;               /* 带符号的千分之一像素，正值表示路在画面右边 */
    int stop_y;                  /* 搜索因连续失败而停止的行，-1 表示扫到 TOP */
} Result;

Config default_config(void);
int width_at(const Config *cfg, int y);
int scan_one_row(const uint8_t *line, int seed, int threshold, int *left, int *right);
int otsu(const uint8_t *gray, int first, int last);
void analyze(const uint8_t *gray, const Config *cfg, Result *out);

#endif
