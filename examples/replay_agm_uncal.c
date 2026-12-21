/* SPDX-License-Identifier: MIT */
/* Replay an ACA5251 Report-7 capture (one "<host_recv_ns> <46-byte hex>" per line)
 * through the public HID decoder and lume3dof core:
 *   ./lume3dof_replay_agm_uncal firmware/evidence/agm-uncal-report7-5s.log
 * Expected: 2501 frames decoded/accepted, BIAS and REST set, and learned gyro bias
 * near (-1.32, -0.415, -0.807) deg/s. The input is raw sensor data before bias removal. */
#include "lume3dof.h"
#include "lume3dof_hid.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "capture.h"

static double yaw_deg(const double q[4]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double forward_x = 2.0 * (x * y - w * z);
    const double forward_y = 1.0 - 2.0 * (x * x + z * z);
    return atan2(-forward_x, forward_y) * 57.29577951308232;
}

int main(int argc, char **argv) {
    if (argc != 2) {
        fprintf(stderr, "usage: %s raw7.log\n", argv[0]);
        return 2;
    }
    FILE *fp = fopen(argv[1], "rb");
    if (!fp) {
        perror("open");
        return 2;
    }
    lume3dof *filter = lume3dof_create();
    if (!filter) {
        fclose(fp);
        return 2;
    }
    lume3dof_hid_decoder decoder;
    lume3dof_hid_decoder_init(&decoder);
    lume3dof_pose pose = {0};
    lume3dof_hid_sample sample;
    uint64_t recv_ns = 0;
    int io_error = 0, gaps = 0;
    int lines = 0, decoded = 0, accepted = 0;
    int have_lock_yaw = 0;
    double lock_yaw = 0.0, final_yaw_offset = 0.0, max_yaw_offset = 0.0;

    for (;;) {
        uint8_t frame[50];
        size_t size = 0;
        const int rc = capture_read(fp, &recv_ns, frame, &size);
        if (rc == 0) break;
        if (rc == -2) { io_error = 1; break; }
        ++lines;
        if (rc < 0 || !lume3dof_hid_decode_agm_uncal(
                &decoder, frame, size, recv_ns, &sample)) continue;
        ++decoded;
        /* recv_ns may jitter with host scheduling; the decoded sample.time_ns uses
         * the sequence counter and a calibrated nominal period. */
        if (lume3dof_update(filter, &sample.sample, &pose) == LUME3DOF_OK) {
            if (pose.flags & LUME3DOF_GAP) {
                ++gaps;
                lume3dof_reset(filter);
                have_lock_yaw = 0;
                continue;
            }
            if (!(pose.flags & LUME3DOF_VALID)) continue;
            ++accepted;
            if ((pose.flags & (LUME3DOF_VALID | LUME3DOF_BIAS)) ==
                (LUME3DOF_VALID | LUME3DOF_BIAS)) {
                const double yaw = yaw_deg(pose.wxyz);
                if (!have_lock_yaw) {
                    have_lock_yaw = 1;
                    lock_yaw = yaw;
                }
                double offset = yaw - lock_yaw;
                if (offset > 180.0) offset -= 360.0;
                if (offset < -180.0) offset += 360.0;
                final_yaw_offset = offset;
                if (fabs(offset) > max_yaw_offset) max_yaw_offset = fabs(offset);
            }
        }
    }
    if (fclose(fp)) io_error = 1;

    double bias[3] = {0.0, 0.0, 0.0};
    const int have_bias = lume3dof_bias(filter, bias) == LUME3DOF_OK;
    const double deg = 57.29577951308232;
    printf("frames=%d decoded=%d accepted=%d flags=0x%x bias_ready=%d\n",
           lines, decoded, accepted, pose.flags, have_bias);
    printf("gaps=%d io_error=%d\n", gaps, io_error);
    if (have_bias) printf("bias_deg_s=%.4f %.4f %.4f\n", bias[0] * deg, bias[1] * deg, bias[2] * deg);
    printf("sample_rate_hz=%.2f\n", lume3dof_hid_sample_rate_hz(&decoder));
    if (have_lock_yaw) printf("after_lock_yaw_final_deg=%.5f max_abs_deg=%.5f\n",
           final_yaw_offset, max_yaw_offset);
    lume3dof_destroy(filter);
    return (!io_error && !gaps && decoded == lines && accepted == lines && have_bias) ? 0 : 1;
}
