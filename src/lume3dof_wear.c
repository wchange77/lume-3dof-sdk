/* SPDX-License-Identifier: MIT */
#define LUME3DOF_BUILD
#include "lume3dof_wear.h"

#include <math.h>
#include <string.h>

static const double k_pi = 3.14159265358979323846;
static const double k_rad = 0.017453292519943295;
static const double k_gravity = 9.80665;

static const double k_acc_lp_tau_s = 0.05;
static const double k_rest_gyro_rad_s = 0.8 * 0.017453292519943295;
static const double k_rest_accel_delta = 0.10;
static const double k_rest_hold_s = 3.0;
static const double k_pick_rot_rad = 60.0 * 0.017453292519943295;
static const double k_pick_tilt_rad = 25.0 * 0.017453292519943295;
static const double k_settle_gyro_rad_s = 12.0 * 0.017453292519943295;
static const double k_settle_accel_tol = 1.2;
static const double k_settle_hold_s = 0.6;
static const double k_grace_window_s = 10.0;
static const double k_gravity_min = 7.8;
static const double k_gravity_max = 11.8;
static const double k_unworn_acc_min = 6.0;
static const double k_unworn_acc_max = 14.0;
static const double k_inverted_hold_s = 1.0;
static const double k_empty_steady_gyro_rad_s = 15.0 * 0.017453292519943295;

static double dot3(const double a[3], const double b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static double norm3(const double a[3]) {
    return sqrt(dot3(a, a));
}

static double angle_between_units(const double a[3], const double b[3]) {
    double d = dot3(a, b);
    if (d < -1.0) d = -1.0;
    if (d > 1.0) d = 1.0;
    return acos(d);
}

static double wrap_pi(double angle) {
    const double two_pi = 2.0 * k_pi;
    double a = fmod(angle + k_pi, two_pi);
    if (a < 0.0) a += two_pi;
    return a - k_pi;
}

static void clear_pickup_accum(lume3dof_wear *w) {
    w->pick_rot_rad = 0.0;
    w->pick_tilt_rad = 0.0;
    w->calm_for_s = 0.0;
    w->calm_max_gyro_rad_s = 0.0;
}

lume3dof_wear_config lume3dof_wear_default_config(void) {
    return (lume3dof_wear_config){
        .mount_up = {0.0, 0.0, 1.0},
        .upright_max_tilt_deg = 60.0,
        .unworn_min_tilt_deg = 72.0,
        .empty_yaw_deg = 58.0,
        .empty_hold_s = 2.0
    };
}

void lume3dof_wear_init(lume3dof_wear *wear, const lume3dof_wear_config *cfg) {
    if (!wear) return;
    memset(wear, 0, sizeof(*wear));
    wear->cfg = cfg ? *cfg : lume3dof_wear_default_config();
    const double n = norm3(wear->cfg.mount_up);
    if (!isfinite(n) || n <= 1e-6) {
        wear->cfg.mount_up[0] = 0.0;
        wear->cfg.mount_up[1] = 0.0;
        wear->cfg.mount_up[2] = 1.0;
    } else {
        wear->cfg.mount_up[0] /= n;
        wear->cfg.mount_up[1] /= n;
        wear->cfg.mount_up[2] /= n;
    }
    if (!isfinite(wear->cfg.upright_max_tilt_deg) || wear->cfg.upright_max_tilt_deg <= 5.0 ||
        wear->cfg.upright_max_tilt_deg >= 89.0) {
        wear->cfg.upright_max_tilt_deg = 60.0;
    }
    if (!isfinite(wear->cfg.unworn_min_tilt_deg) ||
        wear->cfg.unworn_min_tilt_deg <= wear->cfg.upright_max_tilt_deg ||
        wear->cfg.unworn_min_tilt_deg > 175.0) {
        wear->cfg.unworn_min_tilt_deg = fmax(72.0, wear->cfg.upright_max_tilt_deg + 10.0);
    }
    if (!isfinite(wear->cfg.empty_yaw_deg) || wear->cfg.empty_yaw_deg < 0.0) {
        wear->cfg.empty_yaw_deg = 58.0;
    }
    if (!isfinite(wear->cfg.empty_hold_s) || wear->cfg.empty_hold_s <= 0.1) {
        wear->cfg.empty_hold_s = 2.0;
    }
    memcpy(wear->rest_up, wear->cfg.mount_up, sizeof(wear->rest_up));
    wear->phase = LUME3DOF_WEAR_IDLE;
}

void lume3dof_wear_arm_startup(lume3dof_wear *wear) {
    if (!wear) return;
    wear->startup_pending = 1;
    wear->phase = LUME3DOF_WEAR_IDLE;
    wear->grace_left_s = 0.0;
    clear_pickup_accum(wear);
    wear->rel_yaw_rad = 0.0;
    wear->empty_for_s = 0.0;
    wear->empty_fired = 0;
}

void lume3dof_wear_note_recenter(lume3dof_wear *wear) {
    if (!wear) return;
    wear->startup_pending = 0;
    wear->was_inverted = 0;
    wear->phase = LUME3DOF_WEAR_IDLE;
    wear->grace_left_s = 0.0;
    clear_pickup_accum(wear);
    wear->rel_yaw_rad = 0.0;
    wear->empty_for_s = 0.0;
    wear->empty_fired = 0;
}

void lume3dof_wear_set_empty_yaw_deg(lume3dof_wear *wear, double half_angle_deg) {
    if (!wear || !isfinite(half_angle_deg) || half_angle_deg < 0.0) return;
    wear->cfg.empty_yaw_deg = half_angle_deg;
}

void lume3dof_wear_set_phase(lume3dof_wear *wear, int phase) {
    if (!wear || phase < LUME3DOF_WEAR_IDLE || phase > LUME3DOF_WEAR_GRACE) return;
    wear->phase = (lume3dof_wear_phase)phase;
}

int lume3dof_wear_get_phase(const lume3dof_wear *wear) {
    return wear ? (int)wear->phase : LUME3DOF_WEAR_IDLE;
}

uint32_t lume3dof_wear_update(
    lume3dof_wear *w,
    const lume3dof_sample *sample,
    const double gyro_bias_rad_s[3]) {
    if (!w || !sample) return LUME3DOF_WEAR_EVENT_NONE;
    for (int i = 0; i < 3; ++i) {
        if (!isfinite(sample->gyro[i]) || !isfinite(sample->accel[i]) ||
            fabs(sample->gyro[i]) > 100. || fabs(sample->accel[i]) > 500. ||
            (gyro_bias_rad_s && (!isfinite(gyro_bias_rad_s[i]) || fabs(gyro_bias_rad_s[i]) > 100.))) {
            return LUME3DOF_WEAR_EVENT_NONE;
        }
    }

    double g[3] = {sample->gyro[0], sample->gyro[1], sample->gyro[2]};
    if (gyro_bias_rad_s) {
        for (int i = 0; i < 3; ++i) {
            if (isfinite(gyro_bias_rad_s[i])) g[i] -= gyro_bias_rad_s[i];
        }
    }
    const double a[3] = {sample->accel[0], sample->accel[1], sample->accel[2]};

    double dt = 0.0;
    if (w->has_sample && sample->time_ns <= w->prev_ts_ns)
        return LUME3DOF_WEAR_EVENT_NONE;
    if (w->has_sample && sample->time_ns - w->prev_ts_ns > LUME3DOF_MAX_INTERVAL_NS) {
        const lume3dof_wear_config cfg = w->cfg;
        lume3dof_wear_init(w, &cfg);
    }
    if (!w->has_sample) {
        w->has_sample = 1;
        w->prev_ts_ns = sample->time_ns;
        memcpy(w->acc_lp, a, sizeof(w->acc_lp));
    } else {
        dt = (double)(sample->time_ns - w->prev_ts_ns) * 1e-9;
        w->prev_ts_ns = sample->time_ns;
    }

    const double da[3] = {a[0] - w->acc_lp[0], a[1] - w->acc_lp[1], a[2] - w->acc_lp[2]};
    const double da_mag = norm3(da);
    if (dt > 0.0) {
        const double alpha = fmin(1.0, dt / k_acc_lp_tau_s);
        for (int i = 0; i < 3; ++i) w->acc_lp[i] += alpha * da[i];
    }

    const double gyro_mag = norm3(g);
    const double acc_mag = norm3(a);
    double unit_up[3] = {w->cfg.mount_up[0], w->cfg.mount_up[1], w->cfg.mount_up[2]};
    if (acc_mag > 1e-3) {
        unit_up[0] = a[0] / acc_mag;
        unit_up[1] = a[1] / acc_mag;
        unit_up[2] = a[2] / acc_mag;
    }

    const double up_dot = dot3(unit_up, w->cfg.mount_up);
    const double upright_cos = cos(w->cfg.upright_max_tilt_deg * k_rad);
    const double unworn_cos = cos(w->cfg.unworn_min_tilt_deg * k_rad);
    const int in_gravity_band = acc_mag >= k_gravity_min && acc_mag <= k_gravity_max;
    const int upright = in_gravity_band && up_dot >= upright_cos;

    if (dt > 0.0 && acc_mag >= k_unworn_acc_min && acc_mag <= k_unworn_acc_max && up_dot < unworn_cos) {
        w->inverted_for_s += dt;
        if (w->inverted_for_s >= k_inverted_hold_s) w->was_inverted = 1;
    } else if (dt > 0.0) {
        w->inverted_for_s = 0.0;
    }

    if (dt > 0.0 && gyro_mag < k_rest_gyro_rad_s && da_mag < k_rest_accel_delta) {
        w->rest_for_s += dt;
    } else if (dt > 0.0) {
        w->rest_for_s = 0.0;
    }

    if (w->rest_for_s >= k_rest_hold_s) {
        w->phase = LUME3DOF_WEAR_RESTING;
        memcpy(w->rest_up, unit_up, sizeof(w->rest_up));
        w->grace_left_s = 0.0;
        clear_pickup_accum(w);
    } else if (w->phase == LUME3DOF_WEAR_RESTING && w->rest_for_s == 0.0) {
        w->phase = LUME3DOF_WEAR_MOVING;
        w->grace_left_s = 0.0;
        clear_pickup_accum(w);
    }

    uint32_t events = LUME3DOF_WEAR_EVENT_NONE;

    if (w->startup_pending && upright) {
        w->startup_pending = 0;
        w->was_inverted = 0;
        w->phase = LUME3DOF_WEAR_IDLE;
        w->grace_left_s = 0.0;
        memcpy(w->rest_up, unit_up, sizeof(w->rest_up));
        clear_pickup_accum(w);
        w->rel_yaw_rad = 0.0;
        w->empty_for_s = 0.0;
        w->empty_fired = 0;
        events |= LUME3DOF_WEAR_EVENT_STARTUP_RECENTER;
    }

    if (events == LUME3DOF_WEAR_EVENT_NONE && dt > 0.0) {
        if (w->phase == LUME3DOF_WEAR_GRACE) {
            w->grace_left_s -= dt;
            if (w->grace_left_s <= 0.0) {
                w->grace_left_s = 0.0;
                w->phase = LUME3DOF_WEAR_IDLE;
                clear_pickup_accum(w);
            }
        }

        if (w->phase == LUME3DOF_WEAR_MOVING || w->phase == LUME3DOF_WEAR_GRACE || w->was_inverted) {
            w->pick_rot_rad += gyro_mag * dt;
            const double tilt = angle_between_units(w->rest_up, unit_up);
            if (tilt > w->pick_tilt_rad) w->pick_tilt_rad = tilt;

            const int calm_gravity = fabs(acc_mag - k_gravity) < k_settle_accel_tol;
            if (upright && gyro_mag < k_settle_gyro_rad_s && calm_gravity) {
                w->calm_for_s += dt;
                if (gyro_mag > w->calm_max_gyro_rad_s) w->calm_max_gyro_rad_s = gyro_mag;
            } else {
                w->calm_for_s = 0.0;
                w->calm_max_gyro_rad_s = 0.0;
            }

            if (w->calm_for_s >= k_settle_hold_s) {
                if (!w->was_inverted && w->calm_max_gyro_rad_s < k_rest_gyro_rad_s) {
                    /* Dead-still like a desk: placed back down upright, not worn. */
                    w->calm_for_s = 0.0;
                    w->calm_max_gyro_rad_s = 0.0;
                } else {
                    const int picked = w->was_inverted ||
                                       w->pick_rot_rad >= k_pick_rot_rad ||
                                       w->pick_tilt_rad >= k_pick_tilt_rad;
                    clear_pickup_accum(w);
                    if (picked) {
                        const int from_grace = (w->phase == LUME3DOF_WEAR_GRACE) && !w->was_inverted;
                        w->was_inverted = 0;
                        memcpy(w->rest_up, unit_up, sizeof(w->rest_up));
                        if (from_grace) {
                            /* One-shot grace completed: close so cross-screen scans never renew it. */
                            w->phase = LUME3DOF_WEAR_IDLE;
                            w->grace_left_s = 0.0;
                        } else {
                            w->phase = LUME3DOF_WEAR_GRACE;
                            w->grace_left_s = k_grace_window_s;
                        }
                        w->rel_yaw_rad = 0.0;
                        w->empty_for_s = 0.0;
                        w->empty_fired = 0;
                        events |= LUME3DOF_WEAR_EVENT_PICKUP_RECENTER;
                    } else if (w->phase == LUME3DOF_WEAR_MOVING) {
                        w->phase = LUME3DOF_WEAR_IDLE;
                    }
                }
            }
        }
    }

    /* Empty-view watchdog: integrate true world-vertical yaw (dot(gyro, up)), invariant to PCB tilt. */
    if (events == LUME3DOF_WEAR_EVENT_NONE && dt > 0.0 && w->cfg.empty_yaw_deg > 0.0) {
        const double yaw_rate = dot3(g, unit_up);
        w->rel_yaw_rad = wrap_pi(w->rel_yaw_rad + yaw_rate * dt);
        const double limit_rad = w->cfg.empty_yaw_deg * k_rad;
        if (upright && fabs(w->rel_yaw_rad) > limit_rad) {
            if (gyro_mag < k_empty_steady_gyro_rad_s) {
                w->empty_for_s += dt;
                if (!w->empty_fired && w->empty_for_s >= w->cfg.empty_hold_s) {
                    w->empty_fired = 1;
                    w->rel_yaw_rad = 0.0;
                    w->empty_for_s = 0.0;
                    events |= LUME3DOF_WEAR_EVENT_EMPTY_RECENTER;
                }
            } else {
                w->empty_for_s = 0.0;
            }
        } else {
            w->empty_for_s = 0.0;
            w->empty_fired = 0;
        }
    }

    return events;
}
