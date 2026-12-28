/* 只为离线练习页提供一层薄接口。车上不需要这个文件。 */
#include "scenes.h"
#include "trace.h"
#include "ground.h"
#include "handoff.h"
#include "width_fit.h"

static uint8_t canvas[W*H];
static Result out;
static Contour lines[2];
static double quad[8], to_floor[9], to_img[9];
static int calibrated;
static Handoff machine;

uint8_t *buffer_ptr(void) { return canvas; }
void sample(int scene,int shift,int light) { render_frame(canvas, scene, shift, light); }

static WidthFit fit;
int fit_width(void){return estimate_width(canvas,&fit);}
int width_metric(int key)
{
    switch(key){
        case 0:return fit.threshold;
        case 1:return fit.count;
        case 2:return fit.first;
        case 3:return fit.last;
        case 4:return fit.far_px;
        case 5:return fit.near_px;
        case 6:return fit.uncapped_near_px;
        case 7:return fit.mid_x2;
        case 8:return fit.drift_x2;
        case 9:return fit.median_error_mpx;
        default:return -1;
    }
}

void compute(int mode, int fixed, int look, int far_w, int near_w, int ref_x2)
{
    Config c = {mode, fixed, look, far_w, near_w, ref_x2};
    analyze(canvas, &c, &out);
    trace_border(canvas, &out, 0, &lines[0]);
    trace_border(canvas, &out, 1, &lines[1]);
}

int value(int key)
{
    switch (key) {
        case 0: return out.quality;
        case 1: return out.seen;
        case 2: return out.total_seen;
        case 3: return out.global_threshold;
        case 4: return out.error_mpx;
        case 5: return out.stop_y;
        default: return -1;
    }
}

int row_at(int y, int key)
{
    if (y < 0 || y >= H) return -1;
    const Scan *s = &out.row[y];
    switch (key) {
        case 0: return s->left;
        case 1: return s->right;
        case 2: return s->mid_x2;
        case 3: return s->kind;
        case 4: return s->threshold;
        default: return -1;
    }
}

/* 轮廓坐标打包为像素偏移，负数表示结束。 */
int point_at(int side,int i)
{
    if (side<0 || side>1 || i<0 || i>=lines[side].count) return -1;
    return lines[side].y[i]*W + lines[side].x[i];
}

void set_corner(int i,double x,double y)
{
    if (i<0 || i>=4) return;
    quad[2*i] = x;
    quad[2*i+1] = y;
    calibrated = 0;
}

int fit_floor(double width, double depth)
{
    calibrated = calibrate(quad, width, depth, to_floor, to_img);
    return calibrated;
}

double matrix_at(int inverse, int i)
{
    if (!calibrated || i<0 || i>8) return 0;
    return inverse ? to_img[i] : to_floor[i];
}

int ground_pixel(double x, double y)
{
    double u, v;
    if (!calibrated || !project_xy(to_img, x, y, &u, &v)) return -1;
    if (u<0 || u>W-1 || v<0 || v>H-1) return -1;
    return canvas[(int)(v+0.5)*W + (int)(u+0.5)];
}

void start_mode(int garage, uint32_t now) { handoff_init(&machine,garage,now); }
int tick(uint32_t id, uint32_t stamp, uint32_t now, int flags)
{
    Evidence e = {id,stamp,flags&1,flags&2,flags&4,flags&8};
    return handoff_update(&machine,&e,now);
}
