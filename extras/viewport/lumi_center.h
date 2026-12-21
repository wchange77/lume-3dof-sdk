/* SPDX-License-Identifier: MIT */
#ifndef LUMI_CENTER_H
#define LUMI_CENTER_H
#include "lumi_view.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Optional render-only assist. One zero-initialized state per viewport.
 * Feed the original bounded position at every fresh frame, never the
 * previously assisted output. Reset on a new session, gap or recenter.
 * Use a monotonic clock in seconds and the real main-screen position.
 * No sensor data or angular reference is updated. */
typedef struct {
    double last_time, last_x, home, travel, width, gain;
    double since, anchor, correction;
    unsigned int phase, reserved;
} lumi_center_state;

LUMI_VIEW_API size_t lumi_center_size_v1(void);
/* 1 = valid (including bypass), 0 = invalid input and reset, -1 = ABI
 * mismatch. On failure, the output is untouched. Passing enabled = 0
 * clears the state and returns the incoming x exactly. */
LUMI_VIEW_API int lumi_center_step_v1(lumi_center_state *state, size_t size,
    double seconds, double x, double home, double travel, double viewport_width,
    double pixels_per_degree, int enabled, double *output);

#ifdef __cplusplus
}
#endif
#endif
