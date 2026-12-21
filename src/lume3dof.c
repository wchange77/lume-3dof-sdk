/* SPDX-License-Identifier: MIT */
#define LUME3DOF_BUILD
#include "lume3dof.h"

#include <math.h>
#include <stdlib.h>

typedef struct { double x, y, z; } vec;
typedef struct { double w, x, y, z; } quat;

static const double k_gravity = 9.80665;
static const double k_rad = 0.017453292519943295;
static const double k_bias_max_deg_s = 3.0;
static const quat k_identity = {1, 0, 0, 0};

struct lume3dof {
    quat gyro_q, tilt_q, origin, mount;
    vec accel_lp, accel_lp2, rest_accel, gyro_lp, bias, rest_rate, rest_sum;
    uint64_t time;
    double rest_seconds, still_seconds;
    uint32_t flags;
    int started, accel_ready, gyro_ready, learning_suspended;
};

static vec add(vec a, vec b) { return (vec){a.x + b.x, a.y + b.y, a.z + b.z}; }
static vec sub(vec a, vec b) { return (vec){a.x - b.x, a.y - b.y, a.z - b.z}; }
static vec scale(vec a, double s) { return (vec){a.x * s, a.y * s, a.z * s}; }
static double dot(vec a, vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static vec cross(vec a, vec b) {
    return (vec){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static double clamp_d(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static quat qconj(quat q) { return (quat){q.w, -q.x, -q.y, -q.z}; }
static quat mul(quat a, quat b) {
    return (quat){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}
static quat unit(quat q) {
    const double n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!isfinite(n2) || n2 <= 1e-24) return k_identity;
    const double inv = 1.0 / sqrt(n2);
    return (quat){q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}
static vec rotate(quat q, vec v) {
    const vec u = {q.x, q.y, q.z};
    const vec t = scale(cross(u, v), 2.0);
    return add(v, add(scale(t, q.w), cross(u, t)));
}
static quat rate_delta(vec w, double dt) {
    const double half = 0.5 * dt;
    const double h = half * sqrt(dot(w, w));
    if (h < 1e-5) return (quat){1.0 - h * h * 0.5, half * w.x, half * w.y, half * w.z};
    const double gain = half * sin(h) / h;
    return (quat){cos(h), gain * w.x, gain * w.y, gain * w.z};
}
static quat lift_to_up(vec normalized) {
    if (normalized.z < -0.99999999) return (quat){0, 1, 0, 0};
    return unit((quat){1.0 + normalized.z, normalized.y, -normalized.x, 0});
}
static int bounded(vec v, double limit) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z) &&
           fabs(v.x) <= limit && fabs(v.y) <= limit && fabs(v.z) <= limit;
}
static quat raw_orientation(const lume3dof *f) {
    return unit(mul(f->tilt_q, f->gyro_q));
}
static int set_origin(lume3dof *f) {
    const vec forward = rotate(mul(raw_orientation(f), f->mount), (vec){0, 1, 0});
    if (forward.x * forward.x + forward.y * forward.y < 1e-8) return LUME3DOF_NOT_READY;
    const double half = -0.5 * atan2(-forward.x, forward.y);
    f->origin = (quat){cos(half), 0, 0, sin(half)};
    return LUME3DOF_OK;
}

uint32_t lume3dof_abi_version(void) { return 1; }

lume3dof *lume3dof_create(void) {
    lume3dof *f = malloc(sizeof(*f));
    lume3dof_reset(f);
    return f;
}

void lume3dof_destroy(lume3dof *f) { free(f); }

void lume3dof_reset(lume3dof *f) {
    if (f) {
        *f = (lume3dof){
            .gyro_q = k_identity,
            .tilt_q = k_identity,
            .origin = k_identity,
            .mount = k_identity
        };
    }
}

void lume3dof_restart(lume3dof *f) {
    if (!f) return;
    const int suspended = f->learning_suspended;
    const vec bias = f->bias;
    const uint32_t known = f->flags & LUME3DOF_BIAS;
    lume3dof_reset(f);
    f->bias = bias;
    f->flags = known;
    f->learning_suspended = suspended;
}

void lume3dof_set_learning(lume3dof *f, int enabled) {
    if (!f || f->learning_suspended == !enabled) return;
    f->learning_suspended = !enabled;
    f->still_seconds = f->rest_seconds = 0.;
    f->gyro_ready = 0;
    f->flags &= ~LUME3DOF_REST;
}

void lume3dof_set_bias_learning(lume3dof *f, int enabled) {
    lume3dof_set_learning(f, enabled);
}

int lume3dof_read(const lume3dof *f, lume3dof_pose *out) {
    if (!f || !out) return LUME3DOF_BAD_INPUT;
    if (!f->started) return LUME3DOF_NOT_READY;
    const quat q = unit(mul(f->origin, mul(raw_orientation(f), f->mount)));
    *out = (lume3dof_pose){f->time, {q.w, q.x, q.y, q.z}, f->flags};
    return LUME3DOF_OK;
}

int lume3dof_recenter(lume3dof *f) {
    if (!f) return LUME3DOF_BAD_INPUT;
    if (!(f->flags & LUME3DOF_VALID) || set_origin(f) != LUME3DOF_OK) return LUME3DOF_NOT_READY;
    f->flags &= ~LUME3DOF_GAP;
    return LUME3DOF_OK;
}

int lume3dof_recenter_full(lume3dof *f) {
    if (!f) return LUME3DOF_BAD_INPUT;
    if (!(f->flags & LUME3DOF_VALID)) return LUME3DOF_NOT_READY;
    f->origin = k_identity;
    f->mount = qconj(raw_orientation(f));
    f->flags &= ~LUME3DOF_GAP;
    return LUME3DOF_OK;
}

int lume3dof_bias(const lume3dof *f, double out_rad_s[3]) {
    if (!f || !out_rad_s) return LUME3DOF_BAD_INPUT;
    if (!(f->flags & LUME3DOF_BIAS)) return LUME3DOF_NOT_READY;
    out_rad_s[0] = f->bias.x;
    out_rad_s[1] = f->bias.y;
    out_rad_s[2] = f->bias.z;
    return LUME3DOF_OK;
}

int lume3dof_set_bias(lume3dof *f, const double rad_s[3], int lock_it) {
    if (!f || !rad_s) return LUME3DOF_BAD_INPUT;
    const double max_bias = k_bias_max_deg_s * k_rad;
    for (int i = 0; i < 3; i++)
        if (!isfinite(rad_s[i]) || fabs(rad_s[i]) > max_bias) return LUME3DOF_BAD_INPUT;
    f->rest_seconds = f->still_seconds = 0.;
    f->flags &= ~LUME3DOF_REST;
    f->gyro_ready = 0;
    f->bias = (vec){rad_s[0], rad_s[1], rad_s[2]};
    if (lock_it) f->flags |= LUME3DOF_BIAS; else f->flags &= ~LUME3DOF_BIAS;
    return LUME3DOF_OK;
}

int lume3dof_current_bias(const lume3dof *f, double out_rad_s[3]) {
    if (!f || !out_rad_s) return LUME3DOF_BAD_INPUT;
    out_rad_s[0] = f->bias.x; out_rad_s[1] = f->bias.y; out_rad_s[2] = f->bias.z;
    return LUME3DOF_OK;
}

void lume3dof_enu_to_rub_vec3(const double enu[3], double rub[3]) {
    if (!enu || !rub) return;
    const double x = enu[0], y = enu[1], z = enu[2];
    rub[0] = x;
    rub[1] = z;
    rub[2] = -y;
}

void lume3dof_quat_enu_to_rub(const double enu_wxyz[4], double rub_wxyz[4]) {
    if (!enu_wxyz || !rub_wxyz) return;
    const double w = enu_wxyz[0], x = enu_wxyz[1], y = enu_wxyz[2], z = enu_wxyz[3];
    rub_wxyz[0] = w;
    rub_wxyz[1] = x;
    rub_wxyz[2] = z;
    rub_wxyz[3] = -y;
}

/* Gravity is low-passed in the gyro-integrated inertial frame (Laidig & Seel, VQF, 2023),
 * paired with a conservative rest-only gyro bias estimator with tiered factory-offset capture. */
static void update_gravity(lume3dof *f, vec accel, double magnitude, double dt) {
    if (magnitude < 3.0 || magnitude > 35.0) return;
    const vec inertial = rotate(f->gyro_q, scale(accel, 1.0 / magnitude));
    if (!(f->flags & LUME3DOF_VALID)) {
        if (fabs(magnitude - k_gravity) > 1.5) return;
        f->tilt_q = lift_to_up(inertial);
        f->flags |= LUME3DOF_VALID | LUME3DOF_GRAVITY;
        (void)set_origin(f);
        return;
    }

    const vec expected = rotate(f->tilt_q, inertial);
    /* Sharp translation with near-1g magnitude must not look like sustained tilt. */
    if (!(f->flags & LUME3DOF_REST) && fabs(magnitude - k_gravity) > 0.55 &&
        dot(f->gyro_lp, f->gyro_lp) < (3.0 * k_rad) * (3.0 * k_rad) &&
        expected.z < 0.9781476007) {
        return;
    }
    const quat inverse_tilt = qconj(f->tilt_q);
    const vec predicted = rotate(inverse_tilt, (vec){0, 0, 1});
    const vec residual = sub(scale(inertial, magnitude / k_gravity), predicted);
    const double norm = sqrt(dot(residual, residual));
    const vec weighted = add(predicted, scale(residual, norm > 0.45 ? 0.45 / norm : 1.0));
    if (!f->accel_ready) {
        f->accel_lp = f->accel_lp2 = weighted;
        f->accel_ready = 1;
    } else {
        const double alpha = -expm1(-dt / 1.8);
        f->accel_lp = add(f->accel_lp, scale(sub(weighted, f->accel_lp), alpha));
        f->accel_lp2 = add(f->accel_lp2, scale(sub(f->accel_lp, f->accel_lp2), alpha));
    }
    const vec est = rotate(f->tilt_q, f->accel_lp2);
    const double n = sqrt(dot(est, est));
    if (n < 0.5) return;
    f->tilt_q = unit(mul(lift_to_up(scale(est, 1.0 / n)), f->tilt_q));
    f->flags |= LUME3DOF_GRAVITY;
}

/* This heuristic assumes a stationary sensor. During constant yaw it is ambiguous: its low-passed rate stays
 * within 0.05 deg/s of where the still stretch began (a head that merely looks still wanders
 * slowly, whereas a resting device does not), and the estimate is the mean over that stretch.
 * Factory MEMS offsets up to 3.0 deg/s remain accepted; a held estimate is refined while it
 * agrees with readings, and if the sensor sits truly still for 30 s while disagreeing, the
 * stale/wrong estimate is replaced instead of staying locked forever. */
static void update_bias(lume3dof *f, vec gyro, vec accel, double magnitude, double dt) {
    if (!f->gyro_ready) {
        f->gyro_lp = gyro;
        f->gyro_ready = 1;
    } else {
        f->gyro_lp = add(f->gyro_lp, scale(sub(gyro, f->gyro_lp), -expm1(-dt / 0.18)));
    }
    /* Gravity rejection also uses the low-pass rate when learning is off. */
    if (f->learning_suspended) return;
    const vec variation = sub(gyro, f->gyro_lp);
    const double var_sq = dot(variation, variation);
    const double max_bias_rad = k_bias_max_deg_s * k_rad;

    if (dot(f->gyro_lp, f->gyro_lp) > max_bias_rad * max_bias_rad ||
        var_sq > (0.85 * k_rad) * (0.85 * k_rad) ||
        fabs(magnitude - k_gravity) >= 0.45) {
        f->rest_seconds = f->still_seconds = 0.0;
        return;
    }
    const vec change = sub(accel, f->rest_accel);
    const vec wander = sub(f->gyro_lp, f->rest_rate);
    if (f->still_seconds == 0.0 || dot(change, change) > 0.36 ||
        dot(wander, wander) > (0.05 * k_rad) * (0.05 * k_rad)) {
        f->rest_accel = accel;
        f->rest_rate = f->gyro_lp;
        f->rest_sum = (vec){0, 0, 0};
        f->rest_seconds = f->still_seconds = 0.0;
    }
    f->rest_sum = add(f->rest_sum, scale(gyro, dt));
    f->still_seconds += dt;
    const vec mean = scale(f->rest_sum, 1.0 / f->still_seconds);
    const vec mean_rate = sub(f->gyro_lp, f->bias);
    const vec instant_rate = sub(gyro, f->bias);
    const int bias_locked = (f->flags & LUME3DOF_BIAS) != 0;
    const int agrees = !bias_locked ||
        (dot(mean_rate, mean_rate) <= (0.24 * k_rad) * (0.24 * k_rad) &&
         dot(instant_rate, instant_rate) <= (0.44 * k_rad) * (0.44 * k_rad));
    f->rest_seconds = agrees ? f->rest_seconds + dt : 0.0;
    if (f->still_seconds >= 30.0 || (!bias_locked && f->rest_seconds >= 1.5)) {
        f->bias = mean;
    } else if (f->rest_seconds >= 1.5) {
        const double alpha = -expm1(-dt / 0.5);
        f->bias = add(f->bias, scale(sub(mean, f->bias), alpha));
    } else {
        return;
    }
    f->bias.x = clamp_d(f->bias.x, -max_bias_rad, max_bias_rad);
    f->bias.y = clamp_d(f->bias.y, -max_bias_rad, max_bias_rad);
    f->bias.z = clamp_d(f->bias.z, -max_bias_rad, max_bias_rad);
    f->flags |= LUME3DOF_BIAS | LUME3DOF_REST;
}

int lume3dof_update(lume3dof *f, const lume3dof_sample *sample, lume3dof_pose *out) {
    if (!f || !sample || !out) return LUME3DOF_BAD_INPUT;
    const vec gyro = {sample->gyro[0], sample->gyro[1], sample->gyro[2]};
    const vec accel = {sample->accel[0], sample->accel[1], sample->accel[2]};
    if (!bounded(gyro, 100.0) || !bounded(accel, 500.0)) return LUME3DOF_BAD_INPUT;
    if (f->started && sample->time_ns <= f->time) return LUME3DOF_BAD_TIME;
    const uint64_t elapsed = f->started ? sample->time_ns - f->time : 0;
    const double dt = (double)elapsed * 1e-9;
    f->time = sample->time_ns;
    f->started = 1;
    f->flags &= ~(LUME3DOF_GRAVITY | LUME3DOF_REST);
    if (elapsed > LUME3DOF_MAX_INTERVAL_NS) {
        f->rest_seconds = f->still_seconds = 0.0;
        f->accel_ready = f->gyro_ready = 0;
        f->flags |= LUME3DOF_GAP;
        return lume3dof_read(f, out);
    }
    const double magnitude = sqrt(dot(accel, accel));
    if (dt > 0.0) {
        update_bias(f, gyro, accel, magnitude, dt);
        f->gyro_q = unit(mul(f->gyro_q, rate_delta(sub(gyro, f->bias), dt)));
    }
    update_gravity(f, accel, magnitude, dt);
    return lume3dof_read(f, out);
}
