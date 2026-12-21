/* SPDX-License-Identifier: MIT */
#ifndef LUMI_POSE_VIEW_H
#define LUMI_POSE_VIEW_H

#include <stdint.h>
#include "lumi_view.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Optional Report 3 presentation, independent of the tracker ABI.
 * Supply verified display angles in degrees, monotonically increasing host
 * nanoseconds and held = 0/1. Increment generation on center, stream restart,
 * device change or a new coordinate frame. Keep the unmodified pose too.
 * Zero-initialize each state. Serialize push/read or hand off a private copy.
 * Fields other than the returned angles and pan.x are implementation state. */
typedef struct {
    uint64_t time_ns, generation;
    double yaw, pitch, roll;
    uint32_t report, held;
} lumi_pose_frame;

typedef struct {
    double fast, previous_rate, direction, directed_time, excursion;
    double idle_time, idle_angle, reference, low, high;
    double last_pan, reversal_time, travel;
    int active;
} lumi_pose_axis;

typedef struct {
    lumi_pose_axis axis[3];
    lumi_pose_frame input, visible, history[16];
    unsigned int next, count;
} lumi_pose_view;

typedef struct {
    uint64_t time_ns, generation;
    double last_yaw, x;
} lumi_pose_pan;

/* For FFI bindings, verify storage before the first call. */
LUMI_VIEW_API size_t lumi_pose_view_size_v1(void);
LUMI_VIEW_API size_t lumi_pose_pan_size_v1(void);
LUMI_VIEW_API size_t lumi_pose_frame_size_v1(void);

/* Push exactly once per fresh sensor observation. Never submit a pose from a
 * failed decode. Returns 2 on initialization, generation change or gap >40 ms,
 * 1 on acceptance, 0 on rejection, -1 for a state pointer or size mismatch.
 * Rejected samples cannot advance the clock. */
LUMI_VIEW_API int lumi_pose_push_v1(lumi_pose_view *state, size_t size, const lumi_pose_frame *sample);

/* Read a pose at the chosen display time. For a 495 Hz input try now - 3 ms.
 * Only interpolate between fresh poses of one generation. Outside the buffer
 * use the latest sample without extrapolating. Its timestamp is retained for
 * freshness. Returns 1 on success, 0 if missing/stale (>50 ms) or invalid, -1
 * on state mismatch. Output remains untouched on failure. */
LUMI_VIEW_API int lumi_pose_read_v1(const lumi_pose_view *state, size_t size,
    uint64_t now_ns, uint64_t target_ns, lumi_pose_frame *result);

/* Render one projected frame. now_ns is the monotonic callback time, not the
 * interpolated target time. current_px seeds the first frame and rebases.
 * Clip at [0, travel_px], retain subpixels. Do not also run lumi_view_step_v1.
 * Same status convention as push. A render gap >100 ms rebases in place. */
LUMI_VIEW_API int lumi_pose_pan_v1(lumi_pose_pan *state, size_t size, const lumi_pose_frame *frame,
    uint64_t now_ns, double current_px, double travel_px, double px_per_degree);

/* Report 3 display policy with a bounded, session-only check for persistent
 * low-rate motion after startup or a pan. The v1 ABI remains unchanged.
 * Leave all state zeroed initially. An identical slow physical rotation in
 * this ambiguous interval may also be suppressed. Never feed view angles
 * into sensor fusion, calibration, anchors or a stored per-unit bias. */
typedef struct {
    lumi_pose_view view;
    lumi_pose_frame mark;
    double span[12], yaw[12], pitch[12], roll[12];
    double rate, residue, side, elevation, quiet_seconds;
    unsigned int used, steady, established;
    int edge;
    uint64_t edge_ns;
} lumi_pose_view_v2;

LUMI_VIEW_API size_t lumi_pose_view_size_v2(void);
/* Optional feedback from the last rendered frame, in pixels before center
 * assist. Use its input generation and sensor time. Serialize with push.
 * A genuine inward reversal at a screen edge must remain responsive. */
LUMI_VIEW_API int lumi_pose_edge_v2(lumi_pose_view_v2 *state, size_t size,
    uint64_t generation, uint64_t sample_ns, double x, double travel);
LUMI_VIEW_API int lumi_pose_push_v2(lumi_pose_view_v2 *state, size_t size,
    const lumi_pose_frame *sample);
LUMI_VIEW_API int lumi_pose_read_v2(const lumi_pose_view_v2 *state, size_t size,
    uint64_t now_ns, uint64_t target_ns, lumi_pose_frame *result);

#ifdef __cplusplus
}
#endif
#endif
