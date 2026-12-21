/* Deterministic renderer-only tests. No sensor or USB device is opened. */
#include "lumi_view.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define VERIFY(cond) do { if (!(cond)) { \
    fprintf(stderr, "viewport contract failed at %d: %s\n", __LINE__, #cond); return 1; \
} } while (0)

static int run_rate(int fps, int dir) {
    lumi_view_state v = {0};
    const double dt = 1.0 / fps;
    const double edge = dir == 1 ? 0.0 : 1920.0;
    int i;
    for (i = 0; i <= 30*fps; ++i) {
        const double t = i * dt;
        const double yaw = dir * (0.2*t + 0.06*sin(9*t));
        VERIFY(lumi_view_step_v1(&v, sizeof(v), t, yaw, 960, 1920, 46, 1) > 0);
        VERIFY(v.x == 960);
    }
    VERIFY(v.held_seconds > 29.9 && !v.moving);
    memset(&v, 0, sizeof(v));
    for (i = 0; i <= 4*fps; ++i) {
        const double t = i * dt;
        const double yaw = dir * (fmod(179.0 + 60*t + 180.0, 360.0) - 180.0);
        VERIFY(lumi_view_step_v1(&v, sizeof(v), t, yaw, 960, 1920, 46, 1) > 0);
    }
    VERIFY(v.x == edge && v.clipped_deg > 210 && v.pending == 0);
    for (i = 1; i <= fps; ++i) {
        const double t = i * dt;
        const double yaw = dir * (59.0 - t);
        VERIFY(lumi_view_step_v1(&v, sizeof(v), 4+t, yaw, edge, 1920, 46, 1) == 1);
        if (t >= 0.40) VERIFY(fabs(v.x - edge) >= 1);
    }
    VERIFY(fabs(v.x-edge) >= 40 && fabs(v.x-edge) <= 47);
    VERIFY(lumi_view_step_v1(&v, sizeof(v), 6.0, 10, 789, 1920, 46, 1) == 2);
    VERIFY(v.x == 789 && !v.moving && v.clipped_deg == 0);
    VERIFY(lumi_view_step_v1(&v, sizeof(v), 6.0, 90, 789, 1920, 46, 1) == 1);
    VERIFY(v.x == 789);
    return 0;
}

int main(void) {
    lumi_view_state s = {0};
    const int rates[] = {30, 60, 90, 120, 144};
    size_t i;
    VERIFY(lumi_view_step_v1(NULL, 0, 0, 0, 0, 0, 1, 1) == -1);
    VERIFY(lumi_view_step_v1(&s, sizeof(s)-1, 0, 0, 0, 0, 1, 1) == -1);
    VERIFY(lumi_view_step_v1(&s, sizeof(s), 0, 0, 100, 0, 1, 1) == 2 && s.x == 0);
    VERIFY(lumi_view_step_v1(&s, sizeof(s), 0.01, NAN, 0, 0, 1, 1) == 0 && !s.valid);
    VERIFY(lumi_view_step_v1(&s, sizeof(s), 0.02, 0, 0, 0, 0, 1) == 0);
    for (i = 0; i < sizeof(rates)/sizeof(rates[0]); ++i) {
        VERIFY(run_rate(rates[i], 1) == 0);
        VERIFY(run_rate(rates[i], -1) == 0);
    }
    puts("Viewport contract passed: drift, reverse, wrap, gap, input validation.");
    return 0;
}
