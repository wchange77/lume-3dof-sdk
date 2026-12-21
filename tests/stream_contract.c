/* SPDX-License-Identifier: MIT */
#include "lume3dof.h"
#include "lume3dof_hid.h"
#include "lume3dof_wear.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(e) do { if (!(e)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #e); return 1; } } while (0)

static void le32(uint8_t *p, uint32_t n) {
    for (unsigned i = 0; i < 4; i++) p[i] = (uint8_t)(n >> (8 * i));
}

static void sample(uint8_t p[64], int id, unsigned index, uint32_t ticks, float z) {
    uint32_t word;
    memset(p, 0, 64);
    p[0] = (uint8_t)id;
    if (id == 7) p[1] = (uint8_t)index;
    else { p[3] = (uint8_t)index; p[4] = (uint8_t)(index >> 8); le32(p + 45, ticks); }
    memcpy(&word, &z, 4);
    le32(p + 17, word);
    p[id == 7 ? 45 : 49] = lume3dof_hid_checksum8(p, id == 7 ? 45 : 49);
}

static int stream_test(void) {
    lume3dof_hid_decoder d;
    lume3dof_hid_sample v;
    uint8_t p[64];
    lume3dof_hid_decoder_init(&d);
    sample(p, 7, 255, 0, 1);
    p[45] ^= 1;
    for (int i = 0; i < 64; ++i) CHECK(!lume3dof_hid_decode_agm_uncal(&d, p, 46, 1, &v));
    CHECK(!d.has_prev_ts && d.checksum_mismatches == 64);
    p[45] ^= 1;
    p[46] = 1;
    CHECK(!lume3dof_hid_decode_agm_uncal(&d, p, 50, 1, &v));
    p[46] = 0;
    CHECK(!lume3dof_hid_decode_agm_uncal(&d, p, 47, 1, &v));
    CHECK(lume3dof_hid_decode_agm_uncal(&d, p, 50, 1, &v));
    CHECK(lume3dof_hid_units_ready(&d) && v.sample.time_ns == 0);
    CHECK(!lume3dof_hid_decode_agm_uncal(&d, p, 46, 2, &v));
    sample(p, 7, 0, 0, 1);
    CHECK(lume3dof_hid_decode_agm_uncal(&d, p, 46, 2000001, &v));
    CHECK(v.sample.time_ns == 2000000);
    sample(p, 7, 1, 0, 1);
    CHECK(!lume3dof_hid_decode_agm_uncal(&d, p, 46, 1000000, &v));
    CHECK(lume3dof_hid_decode_agm_uncal(&d, p, 46, 54000001, &v));
    CHECK(v.sample.time_ns == 54000000);
    sample(p, 2, 0, 0, 1);
    CHECK(!lume3dof_hid_decode(&d, p, 50, 54000002, &v));
    lume3dof_hid_decoder_init(&d);
    sample(p, 2, 0, 0, 2);
    CHECK(!lume3dof_hid_decode(&d, p, 50, 1, &v) && !d.has_prev_ts);
    sample(p, 2, 0, 0, 1);
    CHECK(lume3dof_hid_decode(&d, p, 50, 1, &v));
    CHECK(!lume3dof_hid_units_ready(&d));
    CHECK(!lume3dof_hid_decode(&d, p, 50, 2, &v));
    for (unsigned i = 1; i <= 3; i++) {
        sample(p, 2, i, 1800 * i, 9.80665f);
        CHECK(lume3dof_hid_decode(&d, p, 50, 1 + i * 2000000, &v));
        CHECK(lume3dof_hid_units_ready(&d) == (i == 3));
        CHECK(fabs(v.sample.accel[2] - 9.80665) < 0.00001);
    }
    sample(p, 7, 5, 0, 1);
    CHECK(!lume3dof_hid_decode_agm_uncal(&d, p, 46, 9000000, &v));
    puts("PASS integrity, unit acquisition, rollover, duplicate and decoder isolation");
    return 0;
}

static int timing_test(void) {
    const uint32_t units[] = {2, 1799, 1800, 2000};
    uint8_t p[64];
    for (unsigned j = 0; j < 4; j++) {
        lume3dof_hid_decoder d;
        lume3dof_hid_sample v;
        lume3dof_hid_decoder_init(&d);
        uint32_t ticks = UINT32_MAX - 10000;
        for (unsigned i = 0; i <= 1000; i++) {
            sample(p, 2, (9990 + i) % 10000, ticks, 1);
            CHECK(lume3dof_hid_decode(&d, p, 50, 1 + i * 2000000ull, &v));
            CHECK(v.sample.time_ns == i * 2000000ull);
            ticks += units[j];
        }
        sample(p, 2, 991, ticks - units[j], 1);
        CHECK(lume3dof_hid_decode(&d, p, 50, 2002000001ull, &v));
        CHECK(v.sample.time_ns == 2002000000ull);
        /* A timestamp gap must not disappear behind a contiguous counter. */
        sample(p, 2, 992, ticks + 25 * units[j], 1);
        CHECK(lume3dof_hid_decode(&d, p, 50, 2003000001ull, &v));
        CHECK(v.sample.time_ns > 2052000000ull);
        const uint64_t after_gap = v.sample.time_ns;
        /* With a wrapping 32-bit timer a reset to zero can be valid.
         * A one-million-tick backward jump is unambiguous for all units. */
        sample(p, 2, 993, ticks - 1000000u, 1);
        CHECK(lume3dof_hid_decode(&d, p, 50, 2004000001ull, &v));
        CHECK(v.sample.time_ns > after_gap + LUME3DOF_MAX_INTERVAL_NS);
    }
    puts("PASS 500 Hz startup and steady clock in ms, us, 1799/1800 ticks, resets");
    return 0;
}

static int quaternion_test(void) {
    /* Synthetic -90 degrees around Z. Standard 26 bytes plus OS padding. */
    uint8_t p[64] = {3, 0, 0, 0, 0x2d, 0x41, 0x3c, 0xcd};
    p[16] = 0xd2; p[17] = 0xbe; p[18] = 0xc3; p[19] = 0x33;
    p[25] = lume3dof_hid_checksum8(p, 25);
    lume3dof_pose pose;
    CHECK(lume3dof_hid_decode_quaternion(p, 26, 123, &pose));
    CHECK(pose.time_ns == 123 && pose.flags == LUME3DOF_VALID);
    CHECK(fabs(2.*atan2(pose.wxyz[3], pose.wxyz[0]) + 1.5707963267948966) < 1e-9);
    CHECK(lume3dof_hid_decode_quaternion(p, 50, 124, &pose));
    CHECK(!lume3dof_hid_decode_quaternion(p, 25, 150, &pose));
    p[30] = 1;
    CHECK(!lume3dof_hid_decode_quaternion(p, 50, 151, &pose));
    p[25] ^= 1;
    CHECK(!lume3dof_hid_decode_quaternion(p, 26, 152, &pose));
    memset(p+4, 0, 16);
    p[25] = lume3dof_hid_checksum8(p, 25);
    CHECK(!lume3dof_hid_decode_quaternion(p, 26, 153, &pose));
    CHECK(pose.time_ns == 124);
    puts("PASS firmware quaternion, big-endian sign, checksum, norm and padding");
    return 0;
}

static int gate_test(lume3dof *f) {
    const double bias[3] = {0., 0., .01};
    double b[3] = {0., 0., NAN};
    lume3dof_sample s = {0, {0., 0., .02}, {0., 0., 9.80665}};
    lume3dof_pose p;
    CHECK(lume3dof_set_bias(f, b, 1) == LUME3DOF_BAD_INPUT);
    CHECK(lume3dof_set_bias(f, bias, 0) == 0 && lume3dof_bias(f, b) == LUME3DOF_NOT_READY);
    CHECK(lume3dof_current_bias(f, b) == 0 && b[2] == .01);
    CHECK(lume3dof_set_bias(f, bias, 1) == 0);
    lume3dof_set_learning(f, 0);
    lume3dof_restart(f);
    for (unsigned i = 0; i <= 16000; ++i) {
        s.time_ns = i * 2000000ull;
        CHECK(!lume3dof_update(f, &s, &p));
    }
    CHECK(!lume3dof_bias(f, b) && b[2] == .01 && !(p.flags & LUME3DOF_REST));
    CHECK(fabs(2 * atan2(p.wxyz[3], p.wxyz[0]) - .32) < 1e-9);
    s.time_ns += LUME3DOF_MAX_INTERVAL_NS;
    CHECK(!lume3dof_update(f, &s, &p) && !(p.flags & LUME3DOF_GAP));
    const double z = p.wxyz[3];
    s.time_ns += LUME3DOF_MAX_INTERVAL_NS + 1;
    CHECK(!lume3dof_update(f, &s, &p) && (p.flags & LUME3DOF_GAP));
    CHECK(fabs(p.wxyz[3] - z) < 1e-12);
    lume3dof_reset(f);
    CHECK(lume3dof_bias(f, b) == LUME3DOF_NOT_READY);
    lume3dof_wear w;
    lume3dof_wear_init(&w, NULL);
    lume3dof_wear_set_phase(&w, LUME3DOF_WEAR_MOVING);
    CHECK(lume3dof_wear_get_phase(&w) == LUME3DOF_WEAR_MOVING);
    lume3dof_wear_update(&w, &s, NULL);
    const uint64_t saved = w.prev_ts_ns;
    s.time_ns--;
    CHECK(!lume3dof_wear_update(&w, &s, NULL) && w.prev_ts_ns == saved);
    s.time_ns = saved + 50000001;
    CHECK(!lume3dof_wear_update(&w, &s, NULL) && w.rest_for_s == 0.);
    CHECK(lume3dof_layout_size(4) == sizeof(lume3dof_hid_decoder));
    CHECK(lume3dof_layout_size(6) == sizeof(w));
    puts("PASS frozen bias, deliberate yaw, exact gap boundary and wear lifetime");
    return 0;
}

int main(void) {
    lume3dof *f = lume3dof_create();
    if (!f) return 1;
    const int failed = stream_test() || timing_test() || quaternion_test() || gate_test(f);
    lume3dof_destroy(f);
    return failed;
}
