/* SPDX-License-Identifier: MIT */
#include "lumi_horizon.h"
#include <math.h>
#include <string.h>

enum { WAITING, OBSERVING, LOCKED };
static const double deg = 57.295779513082320877;
size_t lumi_horizon_size_v1(void) { return sizeof(lumi_horizon_state); }

static double difference(double a, double b) {
    return fabs(remainder(a - b, 360.0));
}

static int clear(lumi_horizon_state *s, double *rotation) {
    memset(s, 0, sizeof(*s));
    *rotation = 0.0;
    return 0;
}

static int horizon(lumi_horizon_state *s, size_t size, double t,
                         double w, double x, double y, double z,
                         double view_pitch, int held, double *rotation, int firmware) {
    if (!s || size != sizeof(*s) || !rotation) return -1;
    const double n = w*w + x*x + y*y + z*z;
    if (!isfinite(t) || t < 0 || !isfinite(view_pitch) || fabs(view_pitch) > 360.0 ||
        !isfinite(n) || fabs(n - 1.0) > 0.03 || (held != 0 && held != 1))
        return clear(s, rotation);

    /* Vertical expressed in the original headset frame. Project the
     * ear-to-ear axis, independent of yaw and sensor mounting pitch.
     * The centered display pose may have an arbitrary pickup rotation. */
    const double gx = 2.0 * (x*z - w*y) / n;
    const double gy = 2.0 * (y*z + w*x) / n;
    const double gz = 1.0 - 2.0 * (x*x + y*y) / n;
    const double side = atan2(-gx, hypot(gy, gz)) * deg;
    const double pitch = atan2(gy, gz) * deg;
    const double yaw = atan2(2.0*(w*z - x*y), n - 2.0*(x*x + z*z)) * deg;
    if (gz < 0.25 || fabs(side) > 65.0) return clear(s, rotation);

    if (s->phase && t == s->last) {
        *rotation = s->rotation;
        return s->phase == LOCKED;
    }
    const double dt = t - s->last;
    if (s->phase && (dt < 0.0 || dt > 0.12 ||
        fabs(side - s->side) > fmax(4.0, 600.0*dt)))
        clear(s, rotation);
    s->last = t;
    s->side = side;
    if (s->phase != LOCKED) {
        *rotation = 0.0;
        /* A steady but sideways frame must never become a new horizon.
         * Check the unfiltered heading too: display smoothing can hold
         * both apparent tilt axes still during a large pan. */
        if (fabs(side) > 6.0 || fabs(pitch) > 55.0) {
            s->phase = WAITING;
            s->continuous_hold = 0;
            return 0;
        }
        if (s->phase != OBSERVING || difference(yaw, s->ref_yaw) > 0.85 ||
            fabs(pitch - s->ref_pitch) > 0.85 || fabs(side - s->ref_side) > 0.85 ||
            difference(view_pitch, s->ref_view) > 0.85) {
            s->phase = OBSERVING;
            s->ref_yaw = yaw; s->ref_pitch = pitch;
            s->ref_side = side; s->ref_view = view_pitch;
            s->since = t;
            s->continuous_hold = 0;
        }
        if (held && !s->continuous_hold) s->held_since = t;
        s->continuous_hold = (unsigned)held;
        if (t - s->since < 1.0 && (!held || t - s->held_since < 0.55)) return 0;
        s->phase = LOCKED;
        s->neutral = side;
        s->smooth = side;
        /* After locking, the startup reference is no longer needed. Use it
         * as an anchor for persistent, sub-threshold vertical settling. */
        s->ref_side = side;
        s->since = t;
        s->rotation = 0;
        return 1;
    }

    /* Absolute observation on every fresh sample. No integration of
     * display deltas and no relearning of a real, held head tilt. */
    s->smooth += (side - s->smooth) * -expm1(-dt / 0.032);
    if (firmware && t - s->since >= .18) {
        const double drift = s->smooth - s->ref_side;
        if (fabs(s->smooth - s->neutral) < .65 && fabs(s->smooth) <= 6. &&
            fabs(drift) <= .48 * (t - s->since)) {
            s->neutral = s->smooth;
        }
        s->since = t;
        s->ref_side = s->smooth;
    }
    const double relative = s->smooth - s->neutral;
    s->rotation = copysign(fmax(0.0, fabs(relative) - 1.0), relative);
    *rotation = s->rotation;
    return 1;
}

int lumi_horizon_step_v1(lumi_horizon_state *s, size_t n, double t,
                         double w, double x, double y, double z,
                         double pitch, int held, double *angle) {
    return horizon(s,n,t,w,x,y,z,pitch,held,angle,0);
}

int lumi_horizon_firmware_step_v1(lumi_horizon_state *s, size_t n, double t,
                                  double w, double x, double y, double z,
                                  double pitch, int held, double *angle) {
    return horizon(s,n,t,w,x,y,z,pitch,held,angle,1);
}
