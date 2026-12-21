/* SPDX-License-Identifier: MIT */
#ifndef LUMI_HORIZON_H
#define LUMI_HORIZON_H
#include "lumi_view.h"
#ifdef __cplusplus
extern "C" {
#endif

/* One zeroed instance per display session. Reset on connection, explicit
 * recenter, loss of tracking and device changes. Do not persist this state. */
typedef struct {
    double last, since, held_since, ref_yaw, ref_pitch, ref_side, ref_view;
    double side, neutral, smooth, rotation;
    unsigned phase, continuous_hold;
} lumi_horizon_state;

LUMI_VIEW_API size_t lumi_horizon_size_v1(void);

/* Pass the original tracking.wxyz in ENU, not a recentered quaternion.
 * +X points along the frame, +Y forward, +Z up. Time is the latest valid
 * sensor sample in monotonic seconds. view_pitch and rotation are degrees.
 * 1 ready, 0 waiting (show level), -1 invalid call (output untouched).
 * Rotation already includes the comfort dead zone. Never subtract a
 * second screen-roll origin. No change to yaw, fusion, bias or settings. */
LUMI_VIEW_API int lumi_horizon_step_v1(lumi_horizon_state *state, size_t size,
    double seconds, double w, double x, double y, double z, double view_pitch,
    int held, double *rotation);

/* For Report 3 only. A fused pose can settle slowly even at rest. Track
 * slow changes of the level reference only inside the level comfort band.
 * Never alternate variants in one session without clearing the state. */
LUMI_VIEW_API int lumi_horizon_firmware_step_v1(lumi_horizon_state *state, size_t size,
    double seconds, double w, double x, double y, double z, double view_pitch,
    int held, double *rotation);
#ifdef __cplusplus
}
#endif
#endif
