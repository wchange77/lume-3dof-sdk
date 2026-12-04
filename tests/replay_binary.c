/* SPDX-License-Identifier: MIT */
#define _POSIX_C_SOURCE 200809L
#include "lume3dof.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/* Binary replay format: LUME3D01 followed by little-endian u64 time_ns + ten IEEE-754 doubles
 * (gyro[3], accel[3], reference_wxyz[4]). */
int main(void) {
    char magic[8];
    const uint16_t check = 1;
    if (sizeof(double) != 8 || *(const unsigned char *)&check != 1 ||
        fread(magic, 1, sizeof(magic), stdin) != sizeof(magic) ||
        memcmp(magic, "LUME3D01", sizeof(magic)) != 0) {
        fputs("FAIL fixture format or architecture\n", stderr);
        return 2;
    }
    lume3dof *sdk = lume3dof_create();
    if (!sdk || lume3dof_abi_version() != 1) {
        lume3dof_destroy(sdk);
        return 2;
    }
    uint64_t count = 0, elapsed = 0, ts = 0;
    unsigned histogram[1024] = {0};
    double max_error = 0.0;
    int result = 0;
    for (;;) {
        double values[10];
        const size_t n = fread(&ts, 1, sizeof(ts), stdin);
        if (n == 0 && feof(stdin)) break;
        if (n != sizeof(ts) || fread(values, sizeof(double), 10, stdin) != 10 || count >= 1000000) {
            fputs("FAIL truncated or oversized fixture\n", stderr);
            result = 2;
            break;
        }
        const lume3dof_sample sample = {
            ts,
            {values[0], values[1], values[2]},
            {values[3], values[4], values[5]}
        };
        lume3dof_pose pose;
        struct timespec start, end;
        if (clock_gettime(CLOCK_MONOTONIC, &start) != 0) {
            result = 2;
            break;
        }
        const int rc = lume3dof_update(sdk, &sample, &pose);
        if (clock_gettime(CLOCK_MONOTONIC, &end) != 0) {
            result = 2;
            break;
        }
        const int64_t ns = (int64_t)(end.tv_sec - start.tv_sec) * 1000000000ll +
                           (end.tv_nsec - start.tv_nsec);
        if (rc != LUME3DOF_OK || !(pose.flags & LUME3DOF_VALID) || pose.time_ns != ts || ns < 0) {
            fprintf(stderr, "FAIL pose at sample %" PRIu64 ": %d\n", count, rc);
            result = 1;
            break;
        }
        double norm = 0.0, dot = 0.0;
        for (unsigned i = 0; i < 4; ++i) {
            norm += values[6 + i] * values[6 + i];
            dot += values[6 + i] * pose.wxyz[i];
        }
        if (!isfinite(norm) || fabs(norm - 1.0) > 1e-6 || !isfinite(dot)) {
            fputs("FAIL invalid fixture quaternion\n", stderr);
            result = 2;
            break;
        }
        max_error = fmax(max_error, 2.0 * acos(fmin(1.0, fabs(dot))) * 57.29577951308232);
        elapsed += (uint64_t)ns;
        const uint64_t bin = (uint64_t)ns / 1000ull;
        ++histogram[bin < 1023 ? bin : 1023];
        ++count;
    }
    lume3dof_destroy(sdk);
    if (result) return result;
    if (ferror(stdin) || count == 0) return 2;

    unsigned p50 = 0, p99 = 0;
    uint64_t cumulative = 0;
    for (unsigned b = 0; b < 1024; ++b) {
        cumulative += histogram[b];
        if (p50 == 0 && cumulative >= (50 * count + 99) / 100) p50 = b;
        if (cumulative >= (99 * count + 99) / 100) { p99 = b; break; }
    }
    printf("%s samples=%" PRIu64 " max_cross_target_error_deg=%.6f mean_us=%.3f p50_bucket_us=%u p99_bucket_us=%u%s\n",
           max_error <= 0.02 ? "PASS" : "FAIL", count, max_error,
           (double)elapsed / (1000.0 * (double)count), p50, p99, p99 == 1023 ? "+" : "");
    return max_error <= 0.02 ? 0 : 1;
}
