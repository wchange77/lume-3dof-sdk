/* Desktop viewport control. Separate from sensor fusion, calibration and SDK ABI. */
#ifndef LUMI_VIEW_H
#define LUMI_VIEW_H
#include <stddef.h>
#if defined(_WIN32) && defined(LUMI_VIEW_DLL)
# define LUMI_VIEW_API __declspec(dllexport)
#else
# define LUMI_VIEW_API
#endif

/* Per-renderer, zero-initialized, no pointers, time in seconds and angles in degrees.
   Keep the field order in sync with Lumi.Core.WearView. */
typedef struct lumi_view_state {
    double last_time, last_yaw, x, intent, pending, window_time, window_delta;
    double quiet_time, held_seconds, discarded_deg, clipped_deg, last_step;
    double noise_time, rest_span, rest_offset, path, net, onset, wobble_time, wobble_band;
    unsigned int valid, moving;
} lumi_view_state;

#ifdef __cplusplus
extern "C" {
#endif
/* 1 = updated, 2 = initialized/rebased, 0 = invalid sample, -1 = ABI mismatch.
   The caller supplies the current displayed pixel on reset. No retained pointers. */
LUMI_VIEW_API int lumi_view_step_v1(lumi_view_state *state, size_t size,
    double seconds, double yaw, double current_x, double travel, double gain, double stability);
#ifdef __cplusplus
}
#endif
#endif
