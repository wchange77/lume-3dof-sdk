#include "lumi_view.h"
#include <math.h>
#include <string.h>

static double limit(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
static double delta(double d) {
    if (d >= 180.0) d -= 360.0;
    if (d < -180.0) d += 360.0;
    return d;
}

/* These thresholds tune screen motion. They never classify IMU calibration
   samples and have no effect on absolute pose or persisted bias. */
static const double drift_dps = 0.36;
static const double rest_seconds = 0.26;
static const double max_band_deg = 0.96;

static void observe_motion(lumi_view_state *s, double d, double dt) {
    s->noise_time = fmax(0.0, s->noise_time - dt);
    s->wobble_time = fmax(0.0, s->wobble_time - dt);
    /* A turn followed by small oscillations can keep every short window
       above the speed limit. Independently track the smallest excursion left
       after a bounded drift. A long quiet interval must include reversals
       before it can override the normal slow-pan gate. */
    s->rest_offset += d;
    s->rest_offset -= limit(s->rest_offset, -drift_dps * dt, drift_dps * dt);
    if (fabs(s->rest_offset) > max_band_deg) {
        s->rest_offset = 0;
        s->rest_span = s->path = s->net = 0;
    } else {
        s->rest_span += dt;
        s->path += fabs(d);
        s->net += d;
    }
    double backtrack = s->path - fabs(s->net);
    if (!s->moving && backtrack > 0.010) s->noise_time = 2.60;
    if (s->rest_span >= 0.85) {
        if (backtrack >= 0.10 && fabs(s->net) <= 0.48 * s->rest_span) {
            s->noise_time = 2.60;
            if (backtrack > 0.25) {
                double band = limit(0.42 + 0.58 * backtrack, 0.64, max_band_deg);
                s->wobble_band = s->wobble_time > 0 ? fmax(band, s->wobble_band) : band;
                s->wobble_time = 2.0;
            }
            if (s->moving) {
                s->quiet_time = rest_seconds;
            }
        }
        s->rest_span = s->path = s->net = 0;
    }
}

int lumi_view_step_v1(lumi_view_state *s, size_t size, double t, double yaw,
                      double current, double travel, double gain, double stability) {
    double dt, d, speed, threshold, budget, tau, step, next;
    if (!s || size != sizeof(*s)) return -1;
    if (!isfinite(t) || !isfinite(yaw) || fabs(yaw) > 180.0 ||
        !isfinite(current) || !isfinite(gain) || gain <= 0 || gain > 1e6 ||
        !isfinite(travel) || travel < 0 || travel > 1e8 || !isfinite(stability)) {
        memset(s, 0, sizeof(*s));
        return 0;
    }
    dt = t - s->last_time;
    if (!s->valid || dt < 0 || dt > 0.15) {
        memset(s, 0, sizeof(*s));
        s->valid = 1;
        s->last_time = t;
        s->last_yaw = yaw;
        s->x = limit(current, 0, travel);
        return 2;
    }
    if (dt == 0) { s->last_step = 0; return 1; }
    d = delta(yaw - s->last_yaw);
    speed = fabs(d / dt);
    s->last_time = t;
    s->last_yaw = yaw;
    s->last_step = 0;
    stability = limit(stability, 0, 1);
    threshold = 0.115 + 0.050 * stability;
    observe_motion(s, d, dt);

    /* Rest is a display preference, never evidence of physical zero rate.
       Track small excursions around a reference which can drift at most
       0.36 degrees/second. A coherent movement crosses the narrow band and
       gets a bounded amount of buffered displacement back. */
    if (!s->moving) {
        if (s->intent * d < 0 && fabs(s->intent) > 0.025) s->noise_time = 2.60;
        if (s->noise_time > 0) threshold = 0.41 + 0.10 * stability;
        if (s->wobble_time > 0) threshold = s->wobble_band;
        /* Never accumulate a large release band at a hard edge. */
        if (s->x <= 0 || s->x >= travel) threshold = fmin(threshold, 0.22);
        if (s->intent == 0) s->onset = 0;
        s->intent += d;
        if ((s->x <= 0 && s->intent > 0) || (s->x >= travel && s->intent < 0)) {
            s->clipped_deg += fabs(s->intent);
            s->intent = 0;
        }
        if (fabs(s->intent) <= threshold) {
            budget = limit(s->intent, -drift_dps * dt, drift_dps * dt);
            s->discarded_deg += budget;
            s->onset = limit(s->onset + budget, -0.20, 0.20);
            s->intent -= budget;
            s->held_seconds += dt;
            return 1;
        }
        s->moving = 1;
        d = s->intent + s->onset;
        s->discarded_deg -= s->onset;
        s->intent = s->onset = 0;
        s->rest_offset = s->rest_span = s->path = s->net = 0;
    }
    /* Consecutive quiet windows end normal panning. A reversal by itself cannot
       latch the view. Use elapsed time instead of counting render frames. */
    s->window_time += dt;
    s->window_delta += d;
    if (s->window_time >= 0.09 && s->quiet_time < rest_seconds) {
        if (fabs(s->window_delta) <= 0.395 * s->window_time)
            s->quiet_time += s->window_time;
        else
            s->quiet_time = 0;
        s->window_time = s->window_delta = 0;
    }
    if (s->quiet_time >= rest_seconds) {
        s->moving = 0;
        s->window_time = s->window_delta = s->quiet_time = 0;
    }

    /* Smooth at most a few frames. Do not add a rate extrapolation, which
       would push the image past the landing position when the head stops. */
    tau = (0.016 + 0.030 * stability) / (1.0 + speed / 12.0);
    s->pending += d;
    step = s->moving ? s->pending * (-expm1(-dt / tau)) : s->pending;
    s->pending -= step;
    next = s->x - gain * step;
    /* Saturate the integrated view itself. No invisible travel or queued
       outward smoothing can survive at either edge. */
    s->last_step = (s->x - limit(next, 0, travel)) / gain;
    s->x = limit(next, 0, travel);
    if (s->x <= 0 || s->x >= travel) {
        s->clipped_deg += fabs(next - s->x) / gain + fabs(s->pending);
        s->pending = 0;
        s->moving = 0;
        s->window_time = s->window_delta = s->quiet_time = 0;
        s->rest_offset = s->rest_span = s->path = s->net = 0;
    }
    return 1;
}
