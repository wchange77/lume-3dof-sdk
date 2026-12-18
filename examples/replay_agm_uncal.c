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

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int parse_hex(const char *hex, unsigned char *out, size_t bytes) {
    if (!hex || !out || strlen(hex) != bytes * 2) return 0;
    for (size_t i = 0; i < bytes; ++i) {
        const int hi = hex_nibble(hex[2 * i]);
        const int lo = hex_nibble(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return 0;
        out[i] = (unsigned char)((hi << 4) | lo);
    }
    return 1;
}

static double yaw_deg(const double q[4]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double forward_x = 1.0 - 2.0 * (y * y + z * z);
    const double forward_y = 2.0 * (x * y + w * z);
    return atan2(forward_y, forward_x) * 57.29577951308232;
}

int main(int argc, char **argv) {
    if (argc != 2) {
        fprintf(stderr, "usage: %s raw7.log\n", argv[0]);
        return 2;
    }
    FILE *fp = fopen(argv[1], "r");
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
    unsigned long long recv_ns = 0;
    char hex[256];
    int lines = 0, decoded = 0, accepted = 0;
    int have_lock_yaw = 0;
    double lock_yaw = 0.0, final_yaw_offset = 0.0, max_yaw_offset = 0.0;

    while (fscanf(fp, "%llu %255s", &recv_ns, hex) == 2) {
        unsigned char frame[LUME3DOF_HID_AGM_UNCAL_PACKET];
        if (!parse_hex(hex, frame, sizeof(frame))) continue;
        ++lines;
        if (!lume3dof_hid_decode_agm_uncal(
                &decoder, frame, sizeof(frame), (uint64_t)recv_ns, &sample)) {
            continue;
        }
        ++decoded;
        /* recv_ns may jitter with host scheduling; the decoded sample.time_ns uses
         * the device hardware timestamp calibrated by the HID decoder. */
        if (lume3dof_update(filter, &sample.sample, &pose) == LUME3DOF_OK) {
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
    fclose(fp);

    double bias[3] = {0.0, 0.0, 0.0};
    const int have_bias = lume3dof_bias(filter, bias) != LUME3DOF_NOT_READY;
    const double deg = 57.29577951308232;
    printf("frames=%d decoded=%d accepted=%d flags=0x%x bias_ready=%d\n",
           lines, decoded, accepted, pose.flags, have_bias);
    printf("bias_deg_s=%.4f %.4f %.4f\n", bias[0] * deg, bias[1] * deg, bias[2] * deg);
    printf("sample_rate_hz=%.2f\n", lume3dof_hid_sample_rate_hz(&decoder));
    printf("after_lock_yaw_final_deg=%.5f max_abs_deg=%.5f\n",
           final_yaw_offset, max_yaw_offset);
    lume3dof_destroy(filter);
    return (decoded == lines && accepted == lines && have_bias) ? 0 : 1;
}
