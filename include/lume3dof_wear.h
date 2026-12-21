/* SPDX-License-Identifier: MIT */
#ifndef LUME3DOF_WEAR_H
#define LUME3DOF_WEAR_H

#include "lume3dof.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LUME3DOF_WEAR_IDLE = 0,
    LUME3DOF_WEAR_RESTING = 1,
    LUME3DOF_WEAR_MOVING = 2,
    LUME3DOF_WEAR_GRACE = 3
} lume3dof_wear_phase;

enum {
    LUME3DOF_WEAR_EVENT_NONE = 0u,
    LUME3DOF_WEAR_EVENT_STARTUP_RECENTER = 1u,
    LUME3DOF_WEAR_EVENT_PICKUP_RECENTER = 2u,
    LUME3DOF_WEAR_EVENT_EMPTY_RECENTER = 4u
};

typedef struct {
    double mount_up[3];         /* Expected sensor unit up-vector when worn upright (default +Z). */
    double upright_max_tilt_deg;/* Max angle from mount_up considered upright (default 60 deg). */
    double unworn_min_tilt_deg; /* Min angle from mount_up considered inverted/unworn (default 72 deg). */
    double empty_yaw_deg;       /* Steady gaze beyond this half-angle triggers empty-view recenter (0 disables). */
    double empty_hold_s;        /* Hold time before empty-view recenter fires (default 2.0 s). */
} lume3dof_wear_config;

typedef struct {
    lume3dof_wear_config cfg;
    lume3dof_wear_phase phase;
    int has_sample;
    uint64_t prev_ts_ns;
    double acc_lp[3];
    double rest_up[3];
    double rest_for_s;
    double pick_rot_rad;
    double pick_tilt_rad;
    double calm_for_s;
    double calm_max_gyro_rad_s;
    double grace_left_s;
    double inverted_for_s;
    int was_inverted;
    int startup_pending;
    double rel_yaw_rad;
    double empty_for_s;
    int empty_fired;
} lume3dof_wear;

LUME3DOF_API lume3dof_wear_config lume3dof_wear_default_config(void);
LUME3DOF_API void lume3dof_wear_init(lume3dof_wear *wear, const lume3dof_wear_config *cfg);
LUME3DOF_API void lume3dof_wear_arm_startup(lume3dof_wear *wear);
LUME3DOF_API void lume3dof_wear_note_recenter(lume3dof_wear *wear);
LUME3DOF_API void lume3dof_wear_set_empty_yaw_deg(lume3dof_wear *wear, double half_angle_deg);

/* Host extension: product can force MOVING immediately after a fresh
 * connection so a glasses-worn-at-plug startup still performs pickup recenter. */
LUME3DOF_API void lume3dof_wear_set_phase(lume3dof_wear *wear, int phase);
LUME3DOF_API int lume3dof_wear_get_phase(const lume3dof_wear *wear);

/* Feeds one IMU sample (plus optional 3-axis gyro bias in rad/s, or NULL if already debiased).
 * Returns a bitmask of LUME3DOF_WEAR_EVENT_* flags. */
LUME3DOF_API uint32_t lume3dof_wear_update(
    lume3dof_wear *wear,
    const lume3dof_sample *sample,
    const double gyro_bias_rad_s[3]);

#ifdef __cplusplus
}
#endif
#endif
