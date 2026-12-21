/* SPDX-License-Identifier: MIT */
#ifndef LUME3DOF_TRACKER_H
#define LUME3DOF_TRACKER_H
#include "lume3dof_hid.h"
#ifdef __cplusplus
extern "C" {
#endif

/* One thread, one device, one explicitly selected report type per session.
 * Never infer that a calibrated stream needs another device's correction. */
typedef struct lume3dof_tracker lume3dof_tracker;
enum {
    LUME3DOF_TRACK_RAW7 = 7, LUME3DOF_TRACK_CAL2 = 2, LUME3DOF_TRACK_POSE3 = 3,
    LUME3DOF_TRACK_UNCORRECTED2 = 102
};
enum {
    LUME3DOF_TRACK_TRUSTED = 1u,  /* explicit learned/verified local gyro bias */
    LUME3DOF_TRACK_HELD = 2u,     /* presentation only, never alters fusion */
    LUME3DOF_TRACK_LEARNING = 4u,
    LUME3DOF_TRACK_LEARNED = 8u,  /* new bias this frame */
    LUME3DOF_TRACK_VERIFIED = 16u,/* stable firmware stream, NOT host calibration */
    LUME3DOF_TRACK_REJECTED = 32u,
    LUME3DOF_TRACK_RESTARTED = 64u,
    LUME3DOF_TRACK_DUPLICATE = 128u,
    LUME3DOF_TRACK_STALE = 256u,
    LUME3DOF_TRACK_PENDING = 512u,
    LUME3DOF_TRACK_ADJUSTING = 1024u,
    LUME3DOF_TRACK_SETTLING = 2048u,
    LUME3DOF_TRACK_CENTERED = 4096u, /* new display reference on this frame */
    LUME3DOF_TRACK_YAW_CORRECTED = 8192u /* uniform yaw rate removed from view only */
};
typedef struct {
    uint64_t time_ns;
    double wxyz[4];           /* unheld physical estimate */
    double yaw, pitch, roll;  /* display degrees, intrinsic Z-X-Y, ENU +Y forward */
    double yaw_rate_dps;      /* heading derivative; zero if held, at pole, or firmware pose */
    double gyro_dps[3], accel_g[3], bias_dps[3];
    double trim_dps[3];       /* applied session adjustment, never persistent */
    double hz;
    uint32_t flags, wear_events;
    int32_t counter_delta;    /* -1 when unavailable */
    uint32_t onboard_count;   /* unscaled Report 7 bytes 6..7; zero if absent */
} lume3dof_tracking;

LUME3DOF_API size_t lume3dof_tracking_size(void);
LUME3DOF_API lume3dof_tracker *lume3dof_tracker_create(int mode);
LUME3DOF_API void lume3dof_tracker_destroy(lume3dof_tracker *t);
/* Seed only before the first sample. A seed is specific to device, firmware,
 * report mode, bias basis and algorithm. NULL arrays mean "not provided".
 * trusted=1 requires a validated REST calibration, never a factory estimate. */
LUME3DOF_API int lume3dof_tracker_seed(lume3dof_tracker *t, const double gyro_dps[3],
    const double accel_g[3], int trusted);
/* Call only after explicit confirmation that the device is at rest. A constant
 * very slow yaw is unobservable. Check LEARNED / VERIFIED / REJECTED on every
 * return, including errors. Cancellation preserves the previously held bias. */
LUME3DOF_API void lume3dof_tracker_request_rest(lume3dof_tracker *t, int enabled);
LUME3DOF_API void lume3dof_tracker_restart(lume3dof_tracker *t);
/* Opt in to head-relative display coordinates. The next valid pose becomes
 * neutral. Refresh this reference on a gap, completed rest, or pickup.
 * This operation never modifies wxyz, bias, rest evidence or stored settings.
 * Call again while facing forward to correct arbitrary fixed sensor tilt.
 * At vertical gaze heading is undefined; use wxyz for unrestricted rotations. */
LUME3DOF_API void lume3dof_tracker_request_center(lume3dof_tracker *t);
LUME3DOF_API void lume3dof_tracker_set_hold(lume3dof_tracker *t, int enabled);
/* Optional and off by default. With hold enabled, an explicitly confirmed,
 * newly learned stationary interval can track subsequent slow thermally
 * induced changes. The adjustment freezes on motion, corruption or gaps.
 * Never save this adjustment as calibration. Not an absolute heading source. */
LUME3DOF_API void lume3dof_tracker_set_stationary_trim(lume3dof_tracker *t, int enabled);
/* Off by default. For a trusted RAW7 stream with display hold enabled,
 * suppress a sustained, approximately linear yaw trend after 6 s of evidence.
 * A real uniform turn can be indistinguishable. Disable for precision input.
 * Does not change the quaternion, pitch, roll, gyro bias, trim or persistence.
 * The getter reports the signed deg/s removed from the most recent display
 * update. Read it on the same thread, only after a successful push. */
LUME3DOF_API void lume3dof_tracker_set_yaw_guard(lume3dof_tracker *t, int enabled);
LUME3DOF_API double lume3dof_tracker_yaw_correction_dps(const lume3dof_tracker *t);
/* Monotonic host ns. Use pose data only on OK. A rejected frame never advances
 * pose freshness. Discard the last pose after 50 ms of silence. The first
 * packet after a gap restarts orientation, preserves bias, and requires a
 * new visual anchor. The caller owns device selection, persistence and I/O. */
LUME3DOF_API int lume3dof_tracker_push(lume3dof_tracker *t, const uint8_t *data,
    size_t length, uint64_t host_ns, lume3dof_tracking *out);
#ifdef __cplusplus
}
#endif
#endif
