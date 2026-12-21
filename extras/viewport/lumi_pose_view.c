/* SPDX-License-Identifier: MIT */
#include "lumi_pose_view.h"
#include <math.h>
#include <string.h>

#define HISTORY 16u
#define MAX_AGE_NS 50000000u

size_t lumi_pose_view_size_v1(void) { return sizeof(lumi_pose_view); }
size_t lumi_pose_pan_size_v1(void) { return sizeof(lumi_pose_pan); }
size_t lumi_pose_frame_size_v1(void) { return sizeof(lumi_pose_frame); }

static double limit(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static double wrap(double x) {
    double r = fmod(x + 180.0, 360.0);
    return (r < 0.0 ? r + 360.0 : r) - 180.0;
}

static int valid(const lumi_pose_frame *f) {
    return f && f->time_ns && f->report == 3 && f->held <= 1 &&
        isfinite(f->yaw) && isfinite(f->pitch) && isfinite(f->roll) &&
        fabs(f->yaw) <= 180 && fabs(f->pitch) <= 180 && fabs(f->roll) <= 180;
}

static int fresh(const lumi_pose_frame *f, uint64_t now) {
    return valid(f) && now >= f->time_ns && now - f->time_ns <= MAX_AGE_NS;
}

/* Only steady idle intervals can teach the display a temporary background
 * rate. This value is local to one axis and never feeds the IMU estimator. */
static void idle(lumi_pose_axis *s, double d, double dt) {
    if (!s->idle_time) s->low = s->high = s->fast;
    s->low = fmin(s->low, s->fast);
    s->high = fmax(s->high, s->fast);
    s->idle_time += dt;
    s->idle_angle += d;
    if (s->idle_time >= .52) {
        const double mean = s->idle_angle / s->idle_time;
        if (fabs(mean) <= .56 && s->high - s->low < .18) s->reference = mean;
        s->idle_time = s->idle_angle = 0;
    }
}

static double advance(lumi_pose_axis *s, double change, double dt) {
    const double d = wrap(change), rate = d / dt;
    const int abrupt = fabs(d) > fmax(.15, 80 * dt) &&
        (rate * s->previous_rate <= 0 || fabs(rate) > 4 * fabs(s->previous_rate));
    double quick, delta;
    if (abrupt || fabs(d) > fmax(.5, 600 * dt)) {
        memset(s, 0, sizeof(*s));
        s->previous_rate = rate;
        return 0;
    }
    s->previous_rate = rate;
    s->fast += (rate - s->fast) * -expm1(-dt / .016);
    s->reversal_time = fmax(0, s->reversal_time - dt);
    if (!s->active) idle(s, d, dt);
    quick = s->fast - s->reference;
    delta = d - s->reference * dt;
    if (!s->active) {
        const int reversing = s->reversal_time > 0 && quick * s->last_pan < 0 &&
                              fabs(quick) >= .78;
        /* Evidence is used only to open the gate. Never repay ignored motion
         * as a jump when the wearer begins to turn. */
        s->excursion += delta;
        s->excursion -= limit(s->excursion, -.57 * dt, .57 * dt);
        if (fabs(quick) < .94 || fabs(quick - s->direction) > .07) {
            s->direction = quick;
            s->directed_time = 0;
        } else {
            s->directed_time += dt;
        }
        s->active = reversing || fabs(quick) >= 5.5 ||
                    fabs(s->excursion) > .25 || s->directed_time >= .20;
        if (s->active) {
            s->idle_time = s->idle_angle = s->directed_time = s->excursion = s->travel = 0;
            if (reversing) s->reversal_time = 0;
        }
    } else if (fabs(quick) < .63) {
        s->active = 0;
    }
    if (!s->active) return 0;
    s->travel += delta;
    /* A real turn permits one fast reversal. Oscillations cannot keep
     * granting further reversals while the background is drifting. */
    if (fabs(s->travel) > .36) {
        s->last_pan = s->travel;
        s->reversal_time = .22;
    }
    return delta;
}

int lumi_pose_push_v1(lumi_pose_view *s, size_t n, const lumi_pose_frame *sample) {
    lumi_pose_frame f, out;
    uint64_t elapsed = 0;
    int reset;
    if (!s || n != sizeof(*s)) return -1;
    if (!valid(sample) || s->next >= HISTORY || s->count > HISTORY) return 0;
    f = *sample;
    out = f;
    reset = !s->input.time_ns || s->input.generation != f.generation;
    if (!reset) {
        double dt;
        if (f.time_ns <= s->input.time_ns) return 0;
        elapsed = f.time_ns - s->input.time_ns;
        dt = (double)elapsed * 1e-9;
        if (f.held || elapsed > 40000000u) {
            memset(s->axis, 0, sizeof(s->axis));
            out.yaw = s->visible.yaw;
            out.pitch = s->visible.pitch;
            out.roll = s->visible.roll;
        } else {
            out.yaw = wrap(s->visible.yaw + advance(&s->axis[0], f.yaw - s->input.yaw, dt));
            out.pitch = wrap(s->visible.pitch + advance(&s->axis[1], f.pitch - s->input.pitch, dt));
            out.roll = wrap(s->visible.roll + advance(&s->axis[2], f.roll - s->input.roll, dt));
        }
    } else {
        memset(s, 0, sizeof(*s));
    }
    if (f.held || elapsed > 8000000u) s->next = s->count = 0;
    s->input = f;
    s->visible = out;
    if (!f.held) {
        s->history[s->next] = out;
        s->next = (s->next + 1u) % HISTORY;
        if (s->count < HISTORY) ++s->count;
    }
    return reset || elapsed > 40000000u ? 2 : 1;
}

static double mix(double a, double b, double part) {
    return wrap(a + part * wrap(b - a));
}

int lumi_pose_read_v1(const lumi_pose_view *s, size_t n, uint64_t now,
                      uint64_t target, lumi_pose_frame *out) {
    unsigned int i, index;
    lumi_pose_frame x, right;
    if (!s || n != sizeof(*s)) return -1;
    if (!out || s->next >= HISTORY || s->count > HISTORY || target > now || !fresh(&s->visible, now)) return 0;
    x = right = s->visible;
    if (target < x.time_ns && !x.held && s->count >= 2) {
        index = (s->next + HISTORY - 1) % HISTORY;
        for (i = 1; i < s->count; ++i) {
            lumi_pose_frame left;
            index = (index + HISTORY - 1) % HISTORY;
            left = s->history[index];
            if (left.time_ns <= target) {
                if (right.time_ns > left.time_ns && target <= right.time_ns) {
                    double p = (double)(target - left.time_ns) / (double)(right.time_ns - left.time_ns);
                    x.yaw = mix(left.yaw, right.yaw, p);
                    x.pitch = mix(left.pitch, right.pitch, p);
                    x.roll = mix(left.roll, right.roll, p);
                }
                break;
            }
            right = left;
        }
    }
    *out = x;
    return 1;
}

int lumi_pose_pan_v1(lumi_pose_pan *s, size_t n, const lumi_pose_frame *f,
                     uint64_t now, double current, double travel, double gain) {
    int reset;
    if (!s || n != sizeof(*s)) return -1;
    if (!fresh(f, now) || !isfinite(current) || !isfinite(travel) || travel < 0 ||
        travel > 1e8 || !isfinite(gain) || gain <= 0 || gain > 1e6) return 0;
    reset = !s->time_ns || s->generation != f->generation;
    if (!reset && now <= s->time_ns) return 0;
    if (!reset && now - s->time_ns > 100000000u) reset = 1;
    s->x = limit(reset ? current : s->x - gain * wrap(f->yaw - s->last_yaw), 0, travel);
    s->last_yaw = f->yaw;
    s->generation = f->generation;
    s->time_ns = now;
    return reset ? 2 : 1;
}
