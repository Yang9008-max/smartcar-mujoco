#include "scenes.h"

const char *scene_name(int id)
{
    static const char *const names[] = {
        "straight", "right", "left", "s_curve", "shadow", "cross", "gap",
        "brick", "ring", "zebra", "side_track", "black", "white"
    };
    return id >= 0 && id < N_SCENES ? names[id] : "custom";
}

static int clamp(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

void render_frame(uint8_t *dst, int scene, int shift, int light)
{
    uint32_t rng = 4917u;
    Config model = default_config();
    for (int y = 0; y < H; ++y) {
        int d = BOTTOM - y;
        int bend = (d * d + 90) / 175;
        int offset = shift;
        if (scene == LEFT) offset -= bend;
        if (scene == RIGHT) offset += bend;
        if (scene == S_CURVE) offset += d * (d - 54) / 108;
        if (scene == GAP && y < 52) offset += 24;
        int half = width_at(&model, y) / 2;
        int l = W/2 + offset - half, r = W/2 + offset + half - 1;
        for (int x = 0; x < W; ++x) {
            rng = rng * 1664525u + 1013904223u;
            int noise = (int)(rng >> 28) - 8;
            int road = x >= l && x <= r;
            int value = road ? 202 + y / 12 : 49 + y / 14;
            if (scene == SHADOW && y >= 50 && y <= 75)
                value = road ? 93 : 24;
            if (scene == CROSS && y >= 55 && y <= 75) value = 207;
            if (scene == GAP && y >= 52 && y <= 83) value = 48;
            if (scene == BRICK && y >= 56 && y <= 77 && x >= l + 4 && x < l + half - 4)
                value = 80;
            if (scene == RING) {
                int dx = x - (l - 36), dy = y - 65;
                int rr = dx * dx + dy * dy;
                if (x < l && rr < 44*44 && rr > 17*17) value = 205;
            }
            if (scene == ZEBRA && y >= 56 && y < 72 && road && ((x + 4) / 6) % 2)
                value = 24;
            if (scene == SIDE_TRACK && x > r + 12 && y <= 89) value = 208;
            int v = clamp(value + noise + light);
            if (scene == BLACK_FRAME) v = 0;
            if (scene == WHITE_FRAME) v = 255;
            dst[y * W + x] = (uint8_t)v;
        }
    }
}
