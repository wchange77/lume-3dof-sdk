/* SPDX-License-Identifier: MIT */
#include "lumi_center.h"
#include <math.h>
#include <string.h>

enum { NEW_VIEW, TRACK, AWAY, DWELL, ALIGN, RELEASE };

size_t lumi_center_size_v1(void) { return sizeof(lumi_center_state); }

int lumi_center_step_v1(lumi_center_state *s, size_t size, double t, double x,
                        double home, double travel, double width, double gain,
                        int enabled, double *out) {
    if (!s || size != sizeof(*s)) return -1;
    if (!out || !isfinite(t) || !isfinite(x) || !isfinite(home) ||
        !isfinite(travel) || !isfinite(width) || !isfinite(gain) ||
        travel < 0 || travel > 1e8 || x < 0 || x > travel || home < 0 ||
        home > travel || width <= 0 || width > 1e8 || gain <= 0 ||
        gain > 1e6 || (enabled != 0 && enabled != 1)) {
        memset(s, 0, sizeof(*s));
        return 0;
    }
    if (!enabled || travel == 0) {
        memset(s, 0, sizeof(*s));
        *out = x;
        return 1;
    }

    /* At most half a degree and 1.25% of the visible screen. Arm only
     * after a real excursion, not when activating near the main screen. */
    const double band = fmin(0.5 * gain, 0.0125 * width);
    const double away = fmax(3 * band, 0.5 * fmin(width, travel));
    const double still = fmin(0.25, 0.0125 * band);
    const double distance = fabs(x - home);
    if (s->phase == NEW_VIEW || s->phase > RELEASE || t <= s->last_time ||
        t - s->last_time > 0.100 || home != s->home || travel != s->travel ||
        width != s->width || gain != s->gain) {
        memset(s, 0, sizeof(*s));
        s->home = home;
        s->travel = travel;
        s->width = width;
        s->gain = gain;
        s->last_x = x;
        s->phase = TRACK;
    }
    const double dx = x - s->last_x;
    s->last_time = t;
    s->last_x = x;

    if (distance >= away) {
        s->phase = AWAY;
        s->correction = 0;
    }
    if (s->phase == AWAY && distance <= band) {
        s->phase = DWELL;
        s->since = t;
        s->anchor = x;
    }
    if (s->phase == DWELL) {
        /* Compare with the start of a window, not just the last frame.
         * A slow sweep must not look stationary at high frame rates. */
        if (distance > band) {
            s->phase = TRACK;
        } else if (fabs(x - s->anchor) > still) {
            s->since = t;
            s->anchor = x;
        } else if (t - s->since >= 0.20) {
            s->phase = ALIGN;
            s->since = t;
            s->anchor = x;
        }
    }
    if (s->phase == ALIGN) {
        if (fabs(x - s->anchor) > still || distance > band) {
            s->phase = RELEASE;
        } else {
            const double u = fmin(1, (t - s->since) / 0.20);
            s->correction = (home - x) * (u * u * (3 - 2 * u));
        }
    }
    if (s->phase == RELEASE) {
        /* Remove the visual offset only as the user moves. Never pay
         * back stored motion on a stationary frame or reverse a step. */
        const double decay = 0.35 * fabs(dx);
        s->correction -= copysign(fmin(decay, fabs(s->correction)), s->correction);
        if (s->correction == 0) s->phase = TRACK;
    }
    *out = fmax(0, fmin(travel, x + s->correction));
    s->correction = *out - x; /* never accumulate invisible travel */
    return 1;
}
