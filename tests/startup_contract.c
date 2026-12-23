/* SPDX-License-Identifier: MIT */
/* Synthetic packets only. No HID handles, recordings, clocks or device commands. */
#include "lume3dof_tracker.h"
#include <stdio.h>
#include <string.h>

#define REQUIRE(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "startup:%d: %s\n", __LINE__, #expr); \
        return 1; \
    } \
} while (0)

static void put_le(uint8_t *p, uint32_t x, unsigned bytes) {
    for (unsigned i = 0; i < bytes; ++i) p[i] = (uint8_t)(x >> (8 * i));
}

static void seal(uint8_t *p, unsigned last) {
    unsigned sum = 0;
    for (unsigned i = 0; i < last; ++i) sum += p[i];
    p[last] = (uint8_t)sum;
}

static void pose3(uint8_t p[50], unsigned i, uint8_t z) {
    memset(p, 0, 50);
    p[0] = 3;
    p[4] = 0x40;
    p[5] = 0x01; /* Near-unit scalar in Q30. */
    p[19] = z;
    put_le(p + 20, i, 4); /* Vary bytes outside the orientation. */
    seal(p, 25);
}

static int repeated_pose(lume3dof_tracker *t, size_t n) {
    uint8_t p[50];
    lume3dof_tracking v;
    const uint64_t step = UINT64_C(2000000);
    uint64_t now = UINT64_C(1000000000);
    lume3dof_tracker_request_rest(t, 1);
    for (unsigned i = 0; i < 3000; ++i, now += step) {
        if (i == 1500) now += UINT64_C(2000000000);
        pose3(p, i, 0);
        const int rc = lume3dof_tracker_push(t, p, n, now, &v);
        REQUIRE(!(v.flags & (LUME3DOF_TRACK_VERIFIED | LUME3DOF_TRACK_LEARNED)));
        if (i <= 50) {
            REQUIRE(rc == LUME3DOF_OK);
            REQUIRE(!(v.flags & LUME3DOF_TRACK_STALE));
        } else {
            REQUIRE(rc == LUME3DOF_BAD_TIME);
            REQUIRE(v.flags & LUME3DOF_TRACK_STALE);
            REQUIRE(v.time_ns == 0);
        }
    }
    /* A genuine change resumes the tracker once. Readiness belongs to the host. */
    for (unsigned i = 0; i < 100; ++i, now += step) {
        pose3(p, 3000 + i, (uint8_t)(1 + i));
        REQUIRE(lume3dof_tracker_push(t, p, n, now, &v) == LUME3DOF_OK);
        REQUIRE(v.time_ns == now);
        REQUIRE(!(v.flags & LUME3DOF_TRACK_STALE));
        REQUIRE(!!(v.flags & LUME3DOF_TRACK_RESTARTED) == (i == 0));
    }
    return 0;
}

static void sample2(uint8_t p[50], unsigned i, int gravity) {
    memset(p, 0, 50);
    p[0] = 2;
    put_le(p + 3, i, 2);
    if (gravity) put_le(p + 17, UINT32_C(0x3f800000), 4); /* +1 g on Z */
    put_le(p + 45, 2000 * i, 4);
    seal(p, 49);
}

static int empty_motion(lume3dof_tracker *t) {
    lume3dof_tracking v;
    uint8_t p[50];
    uint64_t now = UINT64_C(1000000000);
    const uint64_t step = UINT64_C(2000000);
    for (unsigned i = 0; i < 3006; ++i, now += step) {
        const int gravity = i >= 3000 && i != 3004;
        sample2(p, i, gravity);
        const int rc = lume3dof_tracker_push(t, p, sizeof p, now, &v);
        if (!gravity) {
            REQUIRE(rc == LUME3DOF_BAD_INPUT);
            REQUIRE(v.time_ns == 0);
            REQUIRE(!(v.flags & (LUME3DOF_TRACK_VERIFIED | LUME3DOF_TRACK_LEARNED)));
        } else if (i < 3002) {
            REQUIRE(rc == LUME3DOF_NOT_READY);
            REQUIRE(v.flags & LUME3DOF_TRACK_PENDING);
        } else {
            REQUIRE(rc == LUME3DOF_OK);
            REQUIRE(v.accel_g[2] > .99 && v.accel_g[2] < 1.01);
        }
    }
    return 0;
}

int main(void) {
    const size_t lengths[] = {26, 50};
    for (unsigned i = 0; i < 2; ++i) {
        lume3dof_tracker *t = lume3dof_tracker_create(LUME3DOF_TRACK_POSE3);
        REQUIRE(t);
        int failed = repeated_pose(t, lengths[i]);
        lume3dof_tracker_destroy(t);
        if (failed) return 1;
    }
    puts("PASS Report 3: repeated orientation, gap, single restart and fresh poses");
    const int modes[] = {LUME3DOF_TRACK_CAL2, LUME3DOF_TRACK_UNCORRECTED2};
    for (unsigned i = 0; i < 2; ++i) {
        lume3dof_tracker *t = lume3dof_tracker_create(modes[i]);
        REQUIRE(t);
        int failed = empty_motion(t);
        lume3dof_tracker_destroy(t);
        if (failed) return 1;
    }
    puts("PASS Report 2: moving counters with zero motion, unit detection and recovery");
    return 0;
}
