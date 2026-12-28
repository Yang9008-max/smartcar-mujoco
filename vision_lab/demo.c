/* 标准 C99，读写均为二进制 PGM (P5)。本程序不连接摄像头或电机。 */
#include "scenes.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>

static uint8_t frame[W * H];
static Result result;

static int read_int(FILE *f, int *out)
{
    int ch, v = 0;
    for (;;) {
        ch = fgetc(f);
        if (ch == EOF) return 0;
        if (ch == '#') {
            while ((ch = fgetc(f)) != EOF && ch != '\n') {}
        } else if (!isspace(ch)) break;
    }
    if (!isdigit(ch)) return 0;
    do {
        if (v > 65535) return 0;
        v = v * 10 + ch - '0';
        ch = fgetc(f);
    } while (isdigit(ch));
    if (ch == EOF || !isspace(ch)) return 0;
    if (ch == '\r') {
        ch = fgetc(f);
        if (ch != '\n' && ch != EOF) ungetc(ch, f);
    }
    *out = v;
    return 1;
}

static int load_pgm(const char *name)
{
    FILE *f = fopen(name, "rb");
    if (!f) return 0;
    int w, h, maxval;
    int ok = fgetc(f) == 'P' && fgetc(f) == '5' &&
             read_int(f, &w) && read_int(f, &h) && read_int(f, &maxval) &&
             w == W && h == H && maxval == 255 &&
             fread(frame, 1, sizeof(frame), f) == sizeof(frame);
    fclose(f);
    return ok;
}

static int save_csv(const char *name)
{
    FILE *f = fopen(name, "w");
    if (!f) return 0;
    fprintf(f, "y,threshold,kind,left,right,mid_x2\n");
    for (int y = BOTTOM; y >= TOP; --y) {
        Scan s = result.row[y];
        fprintf(f, "%d,%d,%d,%d,%d,%d\n", y, s.threshold, s.kind,
                s.left, s.right, s.mid_x2);
    }
    int ok = !ferror(f);
    return fclose(f) == 0 && ok;
}

static void report(const char *name, const Config *c)
{
    const char *quality[] = { "NO_TRACK", "PARTIAL", "TRACK" };
    analyze(frame, c, &result);
    const Scan *s = &result.row[c->look];
    printf("%-12s T=%3d y=%3d L=%3d R=%3d seen=%d/9 %-9s error_px=",
           name, s->threshold, c->look, s->left, s->right, result.seen,
           quality[result.quality]);
    if (result.quality == TRACK) printf("%+.3f\n", result.error_mpx / 1000.0);
    else puts("NA");
}

static int number(const char *arg, int min, int max, int *out)
{
    char *end;
    errno = 0;
    long v = strtol(arg, &end, 10);
    if (errno || *arg == '\0' || *end != '\0' || v < min || v > max) return 0;
    *out = (int)v;
    return 1;
}

int main(int argc, char **argv)
{
    Config c = default_config();
    const char *input = NULL, *csv = NULL;
    int scene = -1, shift = 0, light = 0;
    for (int i = 1; i < argc; i += 2) {
        if (i + 1 == argc) goto usage;
        const char *k = argv[i], *v = argv[i + 1];
        if (!strcmp(k, "--pgm")) input = v;
        else if (!strcmp(k, "--csv")) csv = v;
        else if (!strcmp(k, "--scene")) {
            for (scene = 0; scene < N_SCENES; ++scene)
                if (!strcmp(v, scene_name(scene))) break;
            if (scene == N_SCENES) goto usage;
        } else if (!strcmp(k, "--mode")) {
            if (!strcmp(v, "auto")) c.mode = TH_AUTO;
            else if (!strcmp(v, "fixed")) c.mode = TH_FIXED;
            else if (!strcmp(v, "bands")) c.mode = TH_BANDS;
            else goto usage;
        } else if (!strcmp(k, "--threshold")) {
            if (!number(v, 0, 255, &c.fixed)) goto usage;
        } else if (!strcmp(k, "--look")) {
            if (!number(v, TOP + HALF_BAND, BOTTOM - HALF_BAND, &c.look)) goto usage;
        } else if (!strcmp(k, "--shift")) {
            if (!number(v, -60, 60, &shift)) goto usage;
        } else if (!strcmp(k, "--light")) {
            if (!number(v, -255, 255, &light)) goto usage;
        } else if (!strcmp(k, "--far")) {
            if (!number(v, 4, W, &c.far_width)) goto usage;
        } else if (!strcmp(k, "--near")) {
            if (!number(v, 4, W, &c.near_width)) goto usage;
        } else if (!strcmp(k, "--ref2")) {
            if (!number(v, 0, 2*(W-1), &c.ref_x2)) goto usage;
        } else goto usage;
    }
    if ((input && (scene != -1 || shift || light)) || (csv && !input && scene == -1))
        goto usage;
    if (input) {
        if (!load_pgm(input)) {
            fprintf(stderr, "Need a readable binary P5 PGM, %dx%d, maxval 255.\n", W, H);
            return 2;
        }
        report("custom", &c);
    } else {
        for (int n = 0; n < N_SCENES; ++n) if (scene == -1 || n == scene) {
            render_frame(frame, n, shift, light);
            report(scene_name(n), &c);
        }
    }
    if (csv && !save_csv(csv)) {
        fputs("Cannot write CSV.\n", stderr);
        return 3;
    }
    return 0;
usage:
    fputs("demo [--scene NAME | --pgm FILE] [--look 28..110] [--mode auto|fixed|bands]\n"
          "     [--threshold 0..255] [--far PX] [--near PX] [--ref2 0..374]\n"
          "     [--shift -60..60] [--light -255..255] [--csv OUT.csv]\n"
          "Use --shift and --light only with generated scenes. For CSV, select one frame.\n", stderr);
    return 1;
}
