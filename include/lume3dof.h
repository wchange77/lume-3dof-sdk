/* SPDX-License-Identifier: MIT */
#ifndef LUME3DOF_H
#define LUME3DOF_H

#include <stdint.h>

#if defined(_WIN32)
# if defined(LUME3DOF_STATIC)
#  define LUME3DOF_API
# elif defined(LUME3DOF_BUILD)
#  define LUME3DOF_API __declspec(dllexport)
# else
#  define LUME3DOF_API __declspec(dllimport)
# endif
#else
# define LUME3DOF_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct lume3dof lume3dof;

/* Strictly greater than this interval is a discontinuity. */
#define LUME3DOF_MAX_INTERVAL_NS UINT64_C(50000000)
#define LUME3DOF_VERSION "0.8.0"

enum {
    LUME3DOF_OK = 0,
    LUME3DOF_BAD_INPUT = -1,
    LUME3DOF_BAD_TIME = -2,
    LUME3DOF_NOT_READY = -3
};

enum {
    LUME3DOF_VALID = 1u,
    LUME3DOF_GRAVITY = 2u,
    LUME3DOF_BIAS = 4u,
    LUME3DOF_GAP = 8u,
    LUME3DOF_REST = 16u
};

typedef struct {
    uint64_t time_ns;   /* Monotonic sensor time; zero is allowed. */
    double gyro[3];     /* Body-frame angular rate, rad/s. */
    double accel[3];    /* Body-frame specific force, m/s^2; resting upright is +Z. */
} lume3dof_sample;

typedef struct {
    uint64_t time_ns;
    double wxyz[4];     /* Unit quaternion, right-handed, body to Z-up reference frame. */
    uint32_t flags;     /* LUME3DOF_VALID does not imply absolute compass heading. */
} lume3dof_pose;

LUME3DOF_API uint32_t lume3dof_abi_version(void);
LUME3DOF_API lume3dof *lume3dof_create(void);
LUME3DOF_API void lume3dof_destroy(lume3dof *state);
LUME3DOF_API void lume3dof_reset(lume3dof *state);
/* Like lume3dof_reset, but retains a previously learned gyroscope zero-bias estimate
 * (for unplug/replug or taking glasses off and putting them back on). */
LUME3DOF_API void lume3dof_restart(lume3dof *state);
/* Life cycle: reset returns to the default (automatic estimation on);
 * restart preserves both the current bias and the learning gate.
 * Stationarity cannot be inferred from six axes under steady yaw.
 * Host gate. Disable outside an explicitly confirmed stationary interval.
 * The stored bias remains in use. Changing the gate discards pending samples. */
LUME3DOF_API void lume3dof_set_learning(lume3dof *state, int enabled);
/* Compatibility spelling used by existing Apple hosts. */
LUME3DOF_API void lume3dof_set_bias_learning(lume3dof *state, int enabled);
LUME3DOF_API int lume3dof_update(lume3dof *state, const lume3dof_sample *sample, lume3dof_pose *out);
LUME3DOF_API int lume3dof_read(const lume3dof *state, lume3dof_pose *out);

/* Zeroes heading (yaw) around world +Z without changing tilt or filter state. */
LUME3DOF_API int lume3dof_recenter(lume3dof *state);

/* Captures current full 3D orientation as neutral head-forward.
 * Handles arbitrary fixed PCB tilt (e.g. 15 deg pantoscopic or 45 deg brow-bar mounts)
 * and reclined viewing postures with zero yaw-into-roll cross-talk. */
LUME3DOF_API int lume3dof_recenter_full(lume3dof *state);

/* Copies the current 3-axis gyroscope zero-bias estimate (rad/s).
 * Returns LUME3DOF_NOT_READY before LUME3DOF_BIAS is established. */
LUME3DOF_API int lume3dof_bias(const lume3dof *state, double out_rad_s[3]);

/* Host extension (ABI unchanged): seed a stored/firmware estimate before
 * the first true-rest window. lock_it=0 keeps it provisional so the first
 * validated rest window can replace it; lock_it=1 marks it learned. Disable learning to keep it fixed. */
LUME3DOF_API int lume3dof_set_bias(lume3dof *state, const double rad_s[3], int lock_it);

/* Host extension: read the bias currently used for integration, even
 * while it is still only a provisional seed (flags has no BIAS yet). */
LUME3DOF_API int lume3dof_current_bias(const lume3dof *state, double out_rad_s[3]);

/* Proper SO(3) conversion (-90 deg around +X, det = +1) between:
 *   ENU (+X right, +Y forward, +Z up) and
 *   RUB (+X right, +Y up,      +Z back; OpenGL / Vulkan / Android head frame). */
LUME3DOF_API void lume3dof_enu_to_rub_vec3(const double enu[3], double rub[3]);
LUME3DOF_API void lume3dof_quat_enu_to_rub(const double enu_wxyz[4], double rub_wxyz[4]);

#ifdef __cplusplus
}
#endif
#endif
