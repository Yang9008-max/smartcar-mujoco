#include "scenes.h"
#include "trace.h"
#include "ground.h"
#include "handoff.h"
#include "width_fit.h"
#include <stdio.h>
#include <assert.h>
#include <string.h>
#include <math.h>
#ifdef NDEBUG
#error Assertions must be enabled for this test suite.
#endif

static uint8_t g[H*W];
static Result r;
static Contour p;

static int process(int id, int shift, Config cfg)
{
    render_frame(g, id, shift, 0);
    analyze(g, &cfg, &r);
    return r.quality;
}

static void test_rows(void)
{
    int l, rr;
    memset(g, 0, sizeof g);
    memset(g+47, 200, 94);
    assert(scan_one_row(g, 93, 120, &l, &rr) && l==47 && rr==140);
    assert(!scan_one_row(g, 46, 120, &l, &rr));
    assert(!scan_one_row(g, -1, 120, &l, &rr));
    assert(!scan_one_row(g, W, 120, &l, &rr));
    assert(!scan_one_row(g, 100, 200, &l, &rr));
    assert(otsu(g, 0, 0)==99);
    assert(otsu(g, 1, H-1)==-1);
    assert(otsu(g, 0, H)==-1);
    assert(otsu(g, -1, H-1)==-1);
    assert(otsu(g, 5, 4)==-1);
    puts("PASS  one-row scan, Otsu, bounds and equality");
}

static void test_vision(void)
{
    Config c = default_config();
    assert(process(STRAIGHT, 0, c)==TRACK);
    assert(r.error_mpx==0 && r.seen==9);
    assert(r.row[64].left==47 && r.row[64].right==140);
    for (int shift=-15; shift<=15; ++shift) {
        assert(process(STRAIGHT, shift, c)==TRACK && r.error_mpx == shift*1000);
    }
    assert(process(RIGHT, 0, c)==TRACK && r.error_mpx==14280);
    assert(process(LEFT, 0, c)==TRACK && r.error_mpx==-14280);
    c.look = 42;
    assert(process(S_CURVE, 0, c)==TRACK && r.error_mpx==11600);
    c.look = 86;
    assert(process(S_CURVE, 0, c)==TRACK && r.error_mpx==-6000);
    c = default_config();
    assert(process(SIDE_TRACK, 0, c)==TRACK && r.error_mpx==0);
    for (int i=SHADOW; i<=ZEBRA; ++i)
        assert(process(i, 0, c)==PARTIAL && !r.seen && r.stop_y>=c.look);
    assert(process(WHITE_FRAME, 0, c)==NO_TRACK);
    assert(process(BLACK_FRAME, 0, c)==NO_TRACK);
    c.mode = TH_FIXED;
    c.fixed = 245;
    assert(process(STRAIGHT, 0, c)==NO_TRACK);
    c.fixed = 10;
    assert(process(STRAIGHT, 0, c)==NO_TRACK);
    c.mode = TH_BANDS;
    assert(process(SHADOW, 0, c)==TRACK && r.error_mpx==0);
    c.look = TOP;
    assert(process(STRAIGHT, 0, c)==NO_TRACK);
    c = default_config();
    c.ref_x2 = -1;
    assert(process(STRAIGHT, 0, c)==NO_TRACK);
    puts("PASS  13 scenes, sign and magnitude, lookahead, loss and recovery");
}

static void test_trace(void)
{
    Config c = default_config();
    process(STRAIGHT, 0, c);
    for (int right=0; right<2; ++right) {
        trace_border(g, &r, right, &p);
        assert(p.count == BOTTOM - TOP + 1);
        for (int i=0; i<p.count; ++i) {
            Scan *s = &r.row[BOTTOM-i];
            assert(p.y[i]==BOTTOM-i && p.x[i]==(right ? s->right : s->left));
        }
    }
    process(CROSS, 0, c);
    trace_border(g, &r, 0, &p);
    assert(p.count>1 && p.x[p.count-1]==0);
    process(WHITE_FRAME, 0, c);
    trace_border(g, &r, 0, &p);
    assert(!p.count);
    puts("PASS  Moore trace, frame edge and missing seed");
}

static void test_floor(void)
{
    const double uv[] = {68,24, 119,24, 166,114, 21,114};
    double a[9], b[9], x,y,s,t;
    assert(calibrate(uv, 45, 100, a,b));
    assert(project_xy(a,93.5,114,&x,&y));
    assert(fabs(x)<1e-8 && fabs(y)<1e-8);
    assert(project_xy(a,68,24,&x,&y));
    assert(fabs(x+22.5)<1e-8 && fabs(y-100)<1e-8);
    for (int i=-20;i<=20;++i) for(int j=0;j<=100;++j) {
        assert(project_xy(b,i,j,&s,&t));
        assert(project_xy(a,s,t,&x,&y));
        assert(fabs(x-i)<1e-7 && fabs(y-j)<1e-7);
    }
    double bad[] = {0,0, 1,1, 2,2, 3,3};
    assert(!calibrate(bad,45,100,a,b));
    assert(!calibrate(uv,0,100,a,b));
    assert(!project_xy((double [9]){0},1,1,&x,&y));
    puts("PASS  calibration, degenerate inputs and 4141 round trips");
}

static void test_handoff(void)
{
    Handoff h;
    handoff_init(&h,0,0);
    Evidence e = {1,10,0,0,1,0};
    assert(handoff_update(&h,&e,10)==FOLLOW);
    e.exit_evidence=1;
    e.id=2;
    assert(handoff_update(&h,&e,11)==FOLLOW);
    assert(handoff_update(&h,&e,12)==FOLLOW);
    e.id=3;
    assert(handoff_update(&h,&e,13)==GAP_NAV);
    e.exit_evidence=0;
    e.track_ok=1;
    e.id=4;
    assert(handoff_update(&h,&e,14)==GAP_NAV);
    e.entry_match=1;
    for (e.id=5; e.id<=6; ++e.id)
        assert(handoff_update(&h,&e,16)==REACQUIRE);
    e.id=9; /* 中间缺帧，不可直接累加到 3 */
    assert(handoff_update(&h,&e,17)==REACQUIRE && h.matches==1);
    e.id=10;
    assert(handoff_update(&h,&e,18)==REACQUIRE);
    e.id=11;
    assert(handoff_update(&h,&e,19)==FOLLOW);
    assert(handoff_update(&h,&e,100)==FAULT);
    handoff_init(&h,1,0);
    e.capture_ms=3010;
    assert(handoff_update(&h,&e,3010)==FAULT);
    handoff_init(&h,0,0);
    e=(Evidence){0,1,0,0,1,0};
    for (int i=0;i<4;++i) { ++e.id; handoff_update(&h,&e,1); }
    assert(h.state==FAULT);
    handoff_init(&h,1,UINT32_MAX-20);
    e=(Evidence){0,UINT32_MAX-2,0,0,1,0};
    assert(handoff_update(&h,&e,6)==GAP_NAV);
    e.route_ready=0; ++e.id;
    assert(handoff_update(&h,&e,7)==FAULT);
    puts("PASS  handoff, occlusion, stale frames, duplicates, time wrap");
}

static void stress(void)
{
    uint32_t seed = 7;
    for (int i=0; i<500; ++i) {
        Config c=default_config();
        c.look=TOP+HALF_BAND+(i%83);
        c.mode=i%3;
        c.fixed=i%256;
        c.ref_x2=(i*11)%(2*W-1);
        c.far_width=4+(i*7)%(W-3);
        c.near_width=4+(i*17)%(W-3);
        if (i%2) {
            for (int j=0; j<W*H; ++j) {
                seed=1664525u*seed+1013904223u;
                g[j]=(uint8_t)(seed>>24);
            }
        } else render_frame(g,i%N_SCENES,i%81-40,i%200-100);
        analyze(g,&c,&r);
        assert(r.seen>=0 && r.seen<=9);
        for (int side=0; side<2; ++side) {
            trace_border(g,&r,side,&p);
            for (int j=0;j<p.count;++j)
                assert(p.x[j]>=0 && p.x[j]<W && p.y[j]>=TOP && p.y[j]<=BOTTOM);
        }
    }
    puts("PASS  500 noisy or extreme frames");
}

static void test_width(void)
{
    WidthFit fit;
    render_frame(g,0,0,0);
    assert(estimate_width(g,&fit)==WF_OK);
    assert(fit.first==24 && fit.last==114 && fit.mid_x2==187);
    assert(fit.far_px>=50 && fit.far_px<=53 && fit.near_px>=145 && fit.near_px<=147);
    memset(g,0,sizeof(g));assert(estimate_width(g,&fit)==WF_LOW_CONTRAST);
    memset(g,255,sizeof(g));assert(estimate_width(g,&fit)==WF_LOW_CONTRAST);
    render_frame(g,1,0,0);assert(estimate_width(g,&fit)!=WF_OK);
    render_frame(g,0,18,0);assert(estimate_width(g,&fit)==WF_OFF_CENTER);
    render_frame(g,0,0,0);
    for(int y=50;y<53;y++)memset(g+y*W,0,W);
    assert(estimate_width(g,&fit)==WF_OK && fit.count==88);
    for(int y=50;y<80;y++)memset(g+y*W,0,W);
    assert(estimate_width(g,&fit)!=WF_OK);
    puts("PASS  straight width fit / both extremes / offset / occlusion");
}
int main(void)
{
    test_rows();
    test_width();
    test_vision();
    test_trace();
    test_floor();
    test_handoff();
    stress();
    return 0;
}
