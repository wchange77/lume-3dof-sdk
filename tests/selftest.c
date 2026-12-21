/* SPDX-License-Identifier: MIT */
#include "selftest.h"
#include "lume3dof.h"
#include "lume3dof_hid.h"
#include "lume3dof_wear.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static const double k_rad = 0.017453292519943295;
static const double k_g = 9.80665;
static const uint64_t k_sample_ns = 2000000ull;

static double angle_error(const lume3dof_pose *p, double w, double x, double y, double z) {
    const double d = fabs(p->wxyz[0] * w + p->wxyz[1] * x + p->wxyz[2] * y + p->wxyz[3] * z);
    return 2.0 * acos(fmin(1.0, d)) / k_rad;
}

static lume3dof_sample upright(void) {
    return (lume3dof_sample){0, {0, 0, 0}, {0, 0, k_g}};
}

static int feed(lume3dof *f, lume3dof_sample *s, lume3dof_pose *p) {
    const int rc = lume3dof_update(f, s, p);
    s->time_ns += k_sample_ns;
    return rc;
}

static int cold_start(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    s.accel[0] = -k_g * sin(25.0 * k_rad);
    s.accel[2] = k_g * cos(25.0 * k_rad);
    if (feed(f, &s, &p) != LUME3DOF_OK) return 0;
    *metric = angle_error(&p, cos(12.5 * k_rad), 0, sin(12.5 * k_rad), 0);
    return (p.flags & LUME3DOF_VALID) && *metric < 0.02;
}

static int moving_start(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    s.gyro[2] = 45.0 * k_rad;
    if (feed(f, &s, &p)) return 0;
    for (int i = 0; i < 1000; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    *metric = angle_error(&p, cos(45.0 * k_rad), 0, 0, sin(45.0 * k_rad));
    return (p.flags & LUME3DOF_VALID) && *metric < 0.1;
}

static int rest_bias_rate(lume3dof *f, double *metric, double rate_deg_s, double total_limit) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    if (feed(f, &s, &p)) return 0;
    s.gyro[2] = rate_deg_s * k_rad;
    int recentered = 0;
    for (int i = 0; i < 60000; ++i) {
        if (feed(f, &s, &p)) return 0;
        if (!recentered && (p.flags & LUME3DOF_BIAS) && total_limit < 0.0) {
            if (lume3dof_recenter(f) != LUME3DOF_OK) return 0;
            recentered = 1;
        }
    }
    double bias[3] = {0, 0, 0};
    if (lume3dof_bias(f, bias) != LUME3DOF_OK) return 0;
    *metric = angle_error(&p, 1, 0, 0, 0);
    const double err_rate = fabs(bias[2] / k_rad - rate_deg_s);
    const double limit = total_limit > 0.0 ? total_limit : 0.1;
    return (p.flags & LUME3DOF_BIAS) && err_rate < 0.05 && *metric < limit;
}

static int rest_bias_015(lume3dof *f, double *metric) { return rest_bias_rate(f, metric, 0.15, 1.0); }
static int rest_bias_060(lume3dof *f, double *metric) { return rest_bias_rate(f, metric, 0.60, 1.0); }
static int rest_bias_180(lume3dof *f, double *metric) { return rest_bias_rate(f, metric, 1.80, -1.0); }
static int rest_bias_250(lume3dof *f, double *metric) { return rest_bias_rate(f, metric, 2.50, -1.0); }

static int without_gravity(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    s.accel[2] = 0.0;
    if (feed(f, &s, &p) || (p.flags & LUME3DOF_VALID)) return 0;
    if (lume3dof_recenter(f) != LUME3DOF_NOT_READY) return 0;
    if (lume3dof_recenter_full(f) != LUME3DOF_NOT_READY) return 0;
    s.accel[2] = k_g;
    if (feed(f, &s, &p)) return 0;
    *metric = angle_error(&p, 1, 0, 0, 0);
    return (p.flags & LUME3DOF_VALID) && *metric < 0.02;
}

static int slow_turn(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    if (feed(f, &s, &p)) return 0;
    for (int i = 0; i < 1000; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    s.gyro[2] = 0.5 * k_rad;
    for (int i = 0; i < 10000; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    *metric = angle_error(&p, cos(5.0 * k_rad), 0, 0, sin(5.0 * k_rad));
    return !(p.flags & LUME3DOF_REST) && *metric < 0.1;
}

/* A head that only looks still: its rate wanders slowly around zero. That is motion, not bias. */
static int wandering_head(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    double yaw = 0.0;
    for (int i = 0; i < 30000; ++i) {
        const double t = i * (k_sample_ns * 1e-9);
        s.gyro[2] = 0.3 * k_rad * sin(2.0 * 3.141592653589793 * t / 6.0);
        if (feed(f, &s, &p)) return 0;
        yaw += s.gyro[2] * (k_sample_ns * 1e-9);
    }
    *metric = angle_error(&p, cos(yaw * 0.5), 0, 0, sin(yaw * 0.5));
    return !(p.flags & LUME3DOF_BIAS) && *metric < 0.1;
}

/* A slow steady turn right after start is taken as bias; once the sensor sits truly still for 30 s
 * the wrong estimate is replaced instead of locking in drift forever. */
static int wrong_bias_recovers(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    s.gyro[2] = 0.5 * k_rad;
    for (int i = 0; i < 1500; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    s.gyro[2] = 0.0;
    for (int i = 0; i < 20000; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    const lume3dof_pose before = p;
    for (int i = 0; i < 10000; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    *metric = angle_error(&p, before.wxyz[0], before.wxyz[1], before.wxyz[2], before.wxyz[3]);
    return (p.flags & LUME3DOF_REST) && *metric < 0.05;
}

/* Taking glasses off and putting them back on restarts pose while keeping learned bias. */
static int restart_keeps_bias(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    s.gyro[2] = 0.3 * k_rad;
    for (int i = 0; i < 2500; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    if (!(p.flags & LUME3DOF_BIAS)) return 0;
    lume3dof_restart(f);
    if (lume3dof_read(f, &p) != LUME3DOF_NOT_READY) return 0;
    for (int i = 0; i < 2500; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    *metric = angle_error(&p, 1, 0, 0, 0);
    return (p.flags & LUME3DOF_BIAS) && *metric < 0.01;
}

static void known_gravity(lume3dof_sample *s, double a) {
    const double c = cos(a), k = 1.0 - c, t = sin(a);
    s->accel[0] = k_g * (-0.8 * t);
    s->accel[1] = k_g * (0.48 * k);
    s->accel[2] = k_g * (c + 0.36 * k);
}

static int compound_return(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    if (feed(f, &s, &p)) return 0;
    double worst = 0.0;
    for (int i = 1; i <= 1000; ++i) {
        const double a = (i <= 500 ? i : 1000 - i) * (80.0 * k_rad / 500.0);
        const double rate = (i <= 500 ? 80.0 : -80.0) * k_rad;
        s.gyro[1] = rate * 0.8;
        s.gyro[2] = rate * 0.6;
        known_gravity(&s, a);
        if (feed(f, &s, &p)) return 0;
        worst = fmax(worst, angle_error(&p, cos(a * 0.5), 0, 0.8 * sin(a * 0.5), 0.6 * sin(a * 0.5)));
    }
    *metric = worst;
    return worst < 0.2 && angle_error(&p, 1, 0, 0, 0) < 0.1;
}

static int translation(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    if (feed(f, &s, &p)) return 0;
    s.accel[0] = 3.5;
    for (int i = 0; i < 1750; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    *metric = angle_error(&p, 1, 0, 0, 0);
    return *metric < 2.0;
}

static int timestamp_and_gap(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    if (feed(f, &s, &p) || feed(f, &s, &p)) return 0;
    const uint64_t saved = p.time_ns;
    s.time_ns = saved;
    if (lume3dof_update(f, &s, &p) != LUME3DOF_BAD_TIME) return 0;
    if (lume3dof_read(f, &p) || p.time_ns != saved) return 0;
    s.time_ns = saved + k_sample_ns;
    s.gyro[1] = NAN;
    if (lume3dof_update(f, &s, &p) != LUME3DOF_BAD_INPUT) return 0;
    if (lume3dof_read(f, &p) || p.time_ns != saved) return 0;
    s.time_ns = saved + 500000000ull;
    s.gyro[1] = 30.0 * k_rad;
    if (feed(f, &s, &p) || !(p.flags & LUME3DOF_GAP)) return 0;
    *metric = angle_error(&p, 1, 0, 0, 0);
    return *metric < 0.1;
}

static int recenter_yaw(lume3dof *f, double *metric) {
    lume3dof_sample s = upright();
    lume3dof_pose p;
    if (lume3dof_read(f, &p) != LUME3DOF_NOT_READY || feed(f, &s, &p)) return 0;
    s.gyro[2] = 90.0 * k_rad;
    for (int i = 0; i < 500; ++i) {
        if (feed(f, &s, &p)) return 0;
    }
    if (lume3dof_recenter(f) || lume3dof_read(f, &p)) return 0;
    *metric = angle_error(&p, 1, 0, 0, 0);
    lume3dof_reset(f);
    return *metric < 0.1 && lume3dof_read(f, &p) == LUME3DOF_NOT_READY;
}

/* 45 deg brow-bar PCB mount: full recenter captures arbitrary tilt and yields pure
 * world-vertical yaw with zero roll/pitch cross-talk during a 90 deg head turn. */
static int tilted_mount_full_recenter(lume3dof *f, double *metric) {
    const double c45 = cos(45.0 * k_rad);
    const double s45 = sin(45.0 * k_rad);
    /* Sensor pitched nose-up 45 deg around +X: world +Z gravity appears as (0, +g*sin45, +g*cos45). */
    lume3dof_sample s = {0, {0, 0, 0}, {0, k_g * s45, k_g * c45}};
    lume3dof_pose p;
    if (feed(f, &s, &p) != LUME3DOF_OK) return 0;
    if (lume3dof_recenter_full(f) != LUME3DOF_OK) return 0;
    if (lume3dof_read(f, &p) != LUME3DOF_OK) return 0;
    if (angle_error(&p, 1, 0, 0, 0) > 1e-4) return 0;

    /* Pure world-vertical left yaw (+90 deg/s around world +Z) projects into the 45 deg
     * sensor frame as (0, +90*sin45, +90*cos45) deg/s. */
    const double rate = 90.0 * k_rad;
    s.gyro[0] = 0.0;
    s.gyro[1] = rate * s45;
    s.gyro[2] = rate * c45;
    for (int i = 0; i < 500; ++i) {
        if (feed(f, &s, &p) != LUME3DOF_OK) return 0;
    }
    /* Expected ENU pose: exact +90 deg rotation around world +Z, zero x/y leakage. */
    *metric = angle_error(&p, cos(45.0 * k_rad), 0.0, 0.0, sin(45.0 * k_rad));
    double rub[4] = {0};
    lume3dof_quat_enu_to_rub(p.wxyz, rub);
    const double rub_err = 2.0 * acos(fmin(1.0, fabs(rub[0] * cos(45.0 * k_rad) + rub[2] * sin(45.0 * k_rad)))) / k_rad;
    /* Subsequent yaw-only recenter preserves the 45 deg mount alignment and zeroes heading. */
    if (lume3dof_recenter(f) != LUME3DOF_OK || lume3dof_read(f, &p) != LUME3DOF_OK) return 0;
    const double post_recenter = angle_error(&p, 1, 0, 0, 0);
    return *metric < 0.05 && rub_err < 0.05 && post_recenter < 0.05;
}

static void put_u16(uint8_t *b, uint16_t v, int le) {
    if (le) { b[0] = (uint8_t)(v & 0xFFu); b[1] = (uint8_t)(v >> 8); }
    else { b[0] = (uint8_t)(v >> 8); b[1] = (uint8_t)(v & 0xFFu); }
}

static void put_u32(uint8_t *b, uint32_t v, int le) {
    if (le) {
        b[0] = (uint8_t)(v & 0xFFu); b[1] = (uint8_t)((v >> 8) & 0xFFu);
        b[2] = (uint8_t)((v >> 16) & 0xFFu); b[3] = (uint8_t)((v >> 24) & 0xFFu);
    } else {
        b[0] = (uint8_t)((v >> 24) & 0xFFu); b[1] = (uint8_t)((v >> 16) & 0xFFu);
        b[2] = (uint8_t)((v >> 8) & 0xFFu); b[3] = (uint8_t)(v & 0xFFu);
    }
}

static void put_f32(uint8_t *b, float f, int le) {
    uint32_t bits = 0;
    memcpy(&bits, &f, sizeof(bits));
    put_u32(b, bits, le);
}

static void build_agm(
    uint8_t out[64], int le,
    float ax, float ay, float az,
    float gx, float gy, float gz,
    float mx, float my, float mz,
    uint32_t ts, uint16_t counter, int bad_csum) {
    memset(out, 0, 64);
    out[0] = LUME3DOF_HID_AGM_REPORT_ID;
    put_u16(out + 3, counter, le);
    put_f32(out + 9, ax, le);
    put_f32(out + 13, ay, le);
    put_f32(out + 17, az, le);
    put_f32(out + 21, gx, le);
    put_f32(out + 25, gy, le);
    put_f32(out + 29, gz, le);
    put_f32(out + 33, mx, le);
    put_f32(out + 37, my, le);
    put_f32(out + 41, mz, le);
    put_u32(out + 45, ts, le);
    const uint8_t c = lume3dof_hid_checksum8(out, 49);
    out[49] = bad_csum ? (uint8_t)(c ^ 0xFFu) : c;
}

static int hid_descriptors_and_codec(lume3dof *f, double *metric) {
    (void)f;
    *metric = 0.0;
    const lume3dof_hid_endpoint imu_eps[] = {
        {0x82, LUME3DOF_USB_DIR_IN, LUME3DOF_USB_XFER_INT, 64, 1},
        {0x02, LUME3DOF_USB_DIR_OUT, LUME3DOF_USB_XFER_INT, 64, 1}
    };
    const lume3dof_hid_endpoint cmd_eps[] = {
        {0x83, LUME3DOF_USB_DIR_IN, LUME3DOF_USB_XFER_INT, 24, 10},
        {0x03, LUME3DOF_USB_DIR_OUT, LUME3DOF_USB_XFER_INT, 24, 10}
    };
    const lume3dof_hid_endpoint kbd_eps[] = {
        {0x81, LUME3DOF_USB_DIR_IN, LUME3DOF_USB_XFER_INT, 8, 1}
    };
    const lume3dof_hid_interface ifaces[] = {
        {0, 0, LUME3DOF_USB_CLASS_HID, 1, 1, kbd_eps, 1},
        {1, 3, LUME3DOF_USB_CLASS_HID, 0, 0, cmd_eps, 2},
        {2, 2, LUME3DOF_USB_CLASS_HID, 0, 0, imu_eps, 2}
    };
    lume3dof_hid_binding b;
    if (!lume3dof_hid_match_interfaces(ifaces, 3, &b) ||
        b.imu_interface_index != 2 || b.cmd_interface_index != 1) return 0;

    lume3dof_hid_interface ambiguous[] = {ifaces[1], ifaces[2], ifaces[2]};
    ambiguous[2].index = 3;
    ambiguous[2].interface_number = 4;
    if (lume3dof_hid_match_interfaces(ambiguous, 3, &b)) return 0;

    /* Same bInterfaceNumber alternate settings must be rejected. */
    const lume3dof_hid_interface same_id[] = {
        {0, 2, LUME3DOF_USB_CLASS_HID, 0, 0, imu_eps, 2},
        {1, 2, LUME3DOF_USB_CLASS_HID, 0, 0, cmd_eps, 2}
    };
    if (lume3dof_hid_match_interfaces(same_id, 2, &b)) return 0;

    uint8_t cmd[24];
    lume3dof_hid_build_enable_agm(1, cmd);
    if (cmd[0] != 0x05 || cmd[1] != 0xAA || cmd[4] != 0x17 || cmd[6] != 0x01 || cmd[23] != 0xCA) return 0;
    uint8_t ack[24] = {0};
    memcpy(ack, cmd, sizeof(ack));
    ack[3] = 3;
    ack[23] = lume3dof_hid_checksum8(ack, 23);
    if (!lume3dof_hid_matches_report_type_ack(ack, 24, 1, 1) ||
        lume3dof_hid_matches_report_type_ack(ack, 24, 1, 2) ||
        lume3dof_hid_is_enable_agm_ack(ack, 7)) return 0;
    if (!lume3dof_hid_is_enable_agm_ack(ack, sizeof(ack))) return 0;
    ack[0] = 0x00;
    if (lume3dof_hid_is_enable_agm_ack(ack, sizeof(ack))) return 0;

    /* Noisy big-endian auto-detection + mandatory checksum + corruption rejection. */
    lume3dof_hid_decoder dec;
    lume3dof_hid_decoder_init(&dec);
    uint8_t pkt[64];
    lume3dof_hid_sample hs;
    for (uint32_t i = 0; i < 4; ++i) {
        build_agm(pkt, 0, 0.0f, 0.0f, 1.0000075f, 0.0f, 0.0f, 180.0f, 950.0f, -800.0f, 900.0f,
                  500u + i * 1000u, (uint16_t)i, 0);
        if (!lume3dof_hid_decode(&dec, pkt, 64, 0, &hs)) return 0;
        if (dec.byte_order != LUME3DOF_ENDIAN_BIG) return 0;
    }
    if (dec.checksum_policy != LUME3DOF_CSUM_ENFORCED) return 0;
    pkt[29] ^= 0x01u;
    if (lume3dof_hid_decode(&dec, pkt, 64, 0, &hs)) return 0;

    /* Bad startup packets never weaken the protocol. */
    lume3dof_hid_decoder_init(&dec);
    for (uint32_t i = 0; i < 12; ++i) {
        build_agm(pkt, 1, 0, 0, 1, 0, 0, 10, 0, 0, 0, 1000u + i * 1000u, (uint16_t)i, 1);
        if (lume3dof_hid_decode(&dec, pkt, 64, 0, &hs)) return 0;
    }
    if (dec.has_prev_ts || dec.checksum_policy != LUME3DOF_CSUM_ENFORCED ||
        dec.checksum_mismatches != 12) return 0;
    build_agm(pkt, 1, 0, 0, 1, 0, 0, 10, 0, 0, NAN, 12000, 13, 0);
    if (lume3dof_hid_decode(&dec, pkt, 64, 0, &hs)) return 0;
    build_agm(pkt, 1, 0, 0, 1, 0, 0, 10, 0, 0, 0, 13000, 14, 0);
    if (!lume3dof_hid_decode(&dec, pkt, 64, 0, &hs) || hs.sample.time_ns != 0) return 0;
    return 1;
}

static int hid_900khz_clock_and_arbiter(lume3dof *f, double *metric) {
    (void)f;
    lume3dof_hid_decoder dec;
    lume3dof_hid_decoder_init(&dec);
    lume3dof_arbiter arb;
    lume3dof_arbiter_init(&arb, 500000000ull, 500000000ull);
    const uint64_t base_recv = 100000000000ull;
    lume3dof_arbiter_reset(&arb, base_recv - 1000000ull);

    uint8_t pkt[64];
    lume3dof_hid_sample hs;
    uint64_t last_ts = 0, max_step = 0;
    /* 10 s @ 500 Hz on a 900 kHz MCU timer (1800 ticks per 2 ms) with huge mag overflow. */
    for (uint32_t i = 0; i <= 5000; ++i) {
        const uint32_t raw_ts = 1000000u + i * 1800u;
        const uint64_t recv_ns = base_recv + (uint64_t)i * 2000000ull;
        build_agm(pkt, 1, 0, 0, 9.81f, 0, 0, 30.0f, -620.0f, 840.0f, -510.0f, raw_ts, (uint16_t)i, 0);
        if (!lume3dof_hid_decode(&dec, pkt, 64, recv_ns, &hs)) return 0;
        uint64_t out_ts = 0;
        if (!lume3dof_arbiter_accept_external(&arb, &hs.sample, recv_ns, recv_ns, &out_ts)) return 0;
        if (i > 600 && last_ts > 0 && (out_ts - last_ts) > max_step) {
            max_step = out_ts - last_ts;
        }
        last_ts = out_ts;
    }
    const double rate_err = fabs(lume3dof_hid_tick_rate_hz(&dec) - 900000.0);
    *metric = (double)max_step * 1e-6; /* ms */
    if (rate_err > 2000.0 || max_step > 3000000ull) return 0;

    /* Momentary repeated hardware timestamp bridged via 16-bit sequence counter. */
    build_agm(pkt, 1, 0, 0, 9.81f, 0, 0, 180.0f, 1200.0f, 2000.0f, -2000.0f,
              1000000u + 5000u * 1800u, 5001u, 0);
    if (!lume3dof_hid_decode(&dec, pkt, 64, base_recv + 5001ull * 2000000ull, &hs) ||
        hs.sample.time_ns == 0) return 0;

    /* Burst drain: fast crystal ahead of now_ns preserves >= 1 ms queued lag. */
    lume3dof_arbiter_reset(&arb, 1000000000ull);
    lume3dof_sample s0 = {1000000ull, {0, 0, 0}, {0, 0, k_g}};
    lume3dof_sample s1 = {10000000ull, {0, 0, 0}, {0, 0, k_g}}; /* +9 ms sample delta */
    uint64_t t0 = 0, t1 = 0;
    if (!lume3dof_arbiter_accept_external(&arb, &s0, 1002000000ull, 1002000000ull, &t0)) return 0;
    /* Packet arrived at 1004 ms, drained at 1009 ms (lag 5 ms); anchor+9ms = 1011 ms > now 1009 ms -> keeps 1004 ms! */
    if (!lume3dof_arbiter_accept_external(&arb, &s1, 1004000000ull, 1009000000ull, &t1)) return 0;
    return t0 == 1002000000ull && t1 == 1004000000ull;
}

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int pack_hex(const char *hex, uint8_t *out, size_t bytes) {
    if (!hex || !out || strlen(hex) != bytes * 2) return 0;
    for (size_t i = 0; i < bytes; ++i) {
        const int hi = hex_nibble(hex[2 * i]);
        const int lo = hex_nibble(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return 0;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return 1;
}

static int hid_agm_uncal_report7(lume3dof *f, double *metric) {
    (void)f;
    *metric = 0.0;
    uint8_t cmd[24];
    lume3dof_hid_build_enable_uncal(0x2A, cmd);
    if (cmd[0] != 0x05 || cmd[1] != 0xAA || cmd[2] != 1 || cmd[3] != 1 ||
        cmd[4] != 0x17 || cmd[5] != 0x2A || cmd[6] != 0x14 || cmd[23] != 0x06) {
        return 0;
    }
    uint8_t ack[24] = {0};
    ack[0] = 0x05; ack[1] = 0xAA; ack[2] = 1; ack[3] = 3;
    ack[4] = 0x17; ack[5] = 0x2A; ack[6] = 0x14;
    ack[23] = lume3dof_hid_checksum8(ack, 23);
    if (!lume3dof_hid_is_enable_uncal_ack(ack, sizeof(ack)) ||
        !lume3dof_hid_is_set_report_type_ack(ack, sizeof(ack), 0x14) ||
        lume3dof_hid_is_set_report_type_ack(ack, sizeof(ack), 0x01)) return 0;
    ack[23] ^= 1;
    if (lume3dof_hid_is_enable_uncal_ack(ack, sizeof(ack))) return 0;

    /* Three real Report-7 frames captured from ACA5251 firmware 1.05.801. */
    static const char *const frames[] = {
        "0741834e8f11bc0bf20000a4bb000095bd002881bf00f2a8bf00d8d6be002c49bf"
        "ee236dc328fe3042803123c1f2",
        "074239568f11b60bf20000b4bb004095bd001481bf00eca9bf00c0dabe005043bf"
        "8c7d6bc330fe2d4200cb2cc10a",
        "0743ef5d8f11c20bf20000bcbb004095bd000c81bf00f2a8bf00c0dabe00084fbf"
        "8c7d6bc330fe2d4200cb2cc19d"
    };
    uint8_t raw[64];
    lume3dof_hid_decoder dec;
    lume3dof_hid_decoder_init(&dec);
    lume3dof_hid_sample hs;
    for (uint32_t i = 0; i < 3; ++i) {
        if (!pack_hex(frames[i], raw, LUME3DOF_HID_AGM_UNCAL_PACKET)) return 0;
        const uint64_t recv = 1000000000ull + (uint64_t)i * 2000000ull;
        if (!lume3dof_hid_decode_agm_uncal(&dec, raw, LUME3DOF_HID_AGM_UNCAL_PACKET, recv, &hs)) {
            return 0;
        }
        if (i == 0) {
            if (hs.raw_counter != 0x41 || hs.raw_timestamp != 0x118f4e83u ||
                hs.sample.time_ns != 0) return 0;
            if (fabs(hs.sample.accel[2] - (-1.009033203125 * k_g)) > 1e-6 ||
                fabs(hs.sample.gyro[0] - (-1.31988525390625 * k_rad)) > 1e-9 ||
                fabs(hs.mag[0] - (-237.14035034179688)) > 1e-6) return 0;
        }
        if (hs.sample.time_ns != (uint64_t)i * k_sample_ns) return 0;
    }
    if (fabs(lume3dof_hid_sample_rate_hz(&dec) - 500.0) > 1e-9) return 0;
    /* Bytes 2..5 jitter/backstep on real hardware. They are diagnostic only;
     * the synthetic clock advances by the reliable 8-bit sequence counter. */
    raw[1] = 0x44;
    raw[2] = 0x01; raw[3] = 0x00; raw[4] = 0x00; raw[5] = 0x00;
    raw[45] = lume3dof_hid_checksum8(raw, LUME3DOF_HID_AGM_UNCAL_PACKET - 1);
    if (!lume3dof_hid_decode_agm_uncal(&dec, raw, LUME3DOF_HID_AGM_UNCAL_PACKET, 1006000000ull, &hs)) {
        return 0;
    }
    if (hs.raw_timestamp != 1u || hs.sample.time_ns != 6000000ull) return 0;
    raw[45] ^= 1; /* Corrupt raw-report checksum. */
    if (lume3dof_hid_decode_agm_uncal(&dec, raw, LUME3DOF_HID_AGM_UNCAL_PACKET, 2000000000ull, &hs)) {
        return 0;
    }
    raw[45] ^= 1; raw[0] = LUME3DOF_HID_AGM_REPORT_ID;
    if (lume3dof_hid_decode_agm_uncal(&dec, raw, LUME3DOF_HID_AGM_UNCAL_PACKET, 2000000000ull, &hs)) {
        return 0;
    }
    raw[0] = LUME3DOF_HID_AGM_UNCAL_REPORT_ID;
    if (lume3dof_hid_decode_agm_uncal(&dec, raw, LUME3DOF_HID_AGM_UNCAL_PACKET - 1, 2000000000ull, &hs)) {
        return 0;
    }
    return 1;
}

static int wear_detector_45deg_and_empty(lume3dof *f, double *metric) {
    (void)f;
    lume3dof_wear w;
    lume3dof_wear_init(&w, NULL);
    lume3dof_wear_arm_startup(&w);

    const double c45 = cos(45.0 * k_rad);
    const double s45 = sin(45.0 * k_rad);
    uint64_t ts = 1000000000ull;
    int startup_hits = 0, pickup_hits = 0, empty_hits = 0;

    /* 1. Startup on a 45 deg brow-bar mounted IMU (az = 6.93 m/s^2) fires startup recenter immediately. */
    lume3dof_sample s = {ts, {0, 0, 0}, {0, k_g * s45, k_g * c45}};
    uint32_t ev = lume3dof_wear_update(&w, &s, NULL);
    if (ev & LUME3DOF_WEAR_EVENT_STARTUP_RECENTER) startup_hits++;
    if (startup_hits != 1) return 0;

    /* 2. Rest upright on desk for 3.5 s -> enters RESTING without firing. */
    for (int i = 0; i < 1750; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        ev = lume3dof_wear_update(&w, &s, NULL);
        if (ev) return 0;
    }
    if (w.phase != LUME3DOF_WEAR_RESTING) return 0;

    /* 3. Small desk bump (< 60 deg rot, < 25 deg tilt) must NOT fire pickup recenter. */
    for (int i = 0; i < 100; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        s.gyro[2] = 25.0 * k_rad;
        if (lume3dof_wear_update(&w, &s, NULL)) return 0;
    }
    s.gyro[2] = 0.0;
    for (int i = 0; i < 1600; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        if (lume3dof_wear_update(&w, &s, NULL)) return 0;
    }
    if (w.phase != LUME3DOF_WEAR_RESTING) return 0;

    /* 4. Pick up (~90 deg rotation) and settle on head (~2 deg/s human micro-sway) -> fires PICKUP once. */
    for (int i = 0; i < 300; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        s.gyro[1] = 150.0 * k_rad * s45;
        s.gyro[2] = 150.0 * k_rad * c45;
        ev = lume3dof_wear_update(&w, &s, NULL);
        if (ev & LUME3DOF_WEAR_EVENT_PICKUP_RECENTER) pickup_hits++;
    }
    for (int i = 0; i < 400; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        const double sway = ((i / 25) % 2 == 0 ? 2.0 : -2.0) * k_rad;
        s.gyro[1] = sway * s45;
        s.gyro[2] = sway * c45;
        ev = lume3dof_wear_update(&w, &s, NULL);
        if (ev & LUME3DOF_WEAR_EVENT_PICKUP_RECENTER) pickup_hits++;
    }
    if (pickup_hits != 1 || w.phase != LUME3DOF_WEAR_GRACE) return 0;

    /* 5. One-shot grace re-settle fires once and closes permanently; immediate +/-38 deg scan does NOT fire. */
    for (int i = 0; i < 250; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        s.gyro[1] = 150.0 * k_rad * s45;
        s.gyro[2] = 150.0 * k_rad * c45;
        if (lume3dof_wear_update(&w, &s, NULL) & LUME3DOF_WEAR_EVENT_PICKUP_RECENTER) pickup_hits++;
    }
    for (int i = 0; i < 400; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        const double sway = ((i / 25) % 2 == 0 ? 2.0 : -2.0) * k_rad;
        s.gyro[1] = sway * s45;
        s.gyro[2] = sway * c45;
        if (lume3dof_wear_update(&w, &s, NULL) & LUME3DOF_WEAR_EVENT_PICKUP_RECENTER) pickup_hits++;
    }
    if (pickup_hits != 2 || w.phase != LUME3DOF_WEAR_IDLE) return 0;

    lume3dof_wear_set_empty_yaw_deg(&w, 110.0);
    for (int i = 0; i < 255; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        const double rate = (i < 127 ? 150.0 : -150.0) * k_rad;
        s.gyro[1] = rate * s45;
        s.gyro[2] = rate * c45;
        if (lume3dof_wear_update(&w, &s, NULL)) return 0;
    }
    for (int i = 0; i < 450; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        const double sway = ((i / 25) % 2 == 0 ? 2.0 : -2.0) * k_rad;
        s.gyro[1] = sway * s45;
        s.gyro[2] = sway * c45;
        if (lume3dof_wear_update(&w, &s, NULL)) return 0;
    }

    /* 6. Empty-view watchdog on the 45 deg mounted IMU: turn 75 deg around world +Z and hold 2.2 s. */
    lume3dof_wear_set_empty_yaw_deg(&w, 58.0);
    for (int i = 0; i < 250; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        s.gyro[1] = 150.0 * k_rad * s45;
        s.gyro[2] = 150.0 * k_rad * c45;
        if (lume3dof_wear_update(&w, &s, NULL) & LUME3DOF_WEAR_EVENT_EMPTY_RECENTER) empty_hits++;
    }
    for (int i = 0; i < 1100; ++i) {
        ts += k_sample_ns;
        s.time_ns = ts;
        s.gyro[1] = 1.0 * k_rad * s45;
        s.gyro[2] = 1.0 * k_rad * c45;
        if (lume3dof_wear_update(&w, &s, NULL) & LUME3DOF_WEAR_EVENT_EMPTY_RECENTER) empty_hits++;
    }
    *metric = (double)(startup_hits + pickup_hits + empty_hits);
    return startup_hits == 1 && pickup_hits == 2 && empty_hits == 1;
}

int lume3dof_selftest(char *out, size_t capacity) {
    const struct {
        const char *name;
        const char *unit;
        int (*run)(lume3dof *, double *);
    } cases[] = {
        {"cold tilt", "deg", cold_start},
        {"moving startup", "deg", moving_start},
        {"120 s bias (0.15 dps)", "deg", rest_bias_015},
        {"0.60 dps offset", "deg", rest_bias_060},
        {"1.80 dps factory offset", "deg", rest_bias_180},
        {"2.50 dps factory offset", "deg", rest_bias_250},
        {"slow deliberate yaw", "deg", slow_turn},
        {"recover gravity", "deg", without_gravity},
        {"compound return", "deg", compound_return},
        {"linear acceleration", "deg", translation},
        {"timestamp and gap", "deg", timestamp_and_gap},
        {"recenter and reset", "deg", recenter_yaw},
        {"45 deg mount recenter", "deg", tilted_mount_full_recenter},
        {"HID match and codec", "err", hid_descriptors_and_codec},
        {"HID 900kHz clock/arbiter", "ms", hid_900khz_clock_and_arbiter},
        {"HID AGM UnCal Report 7", "err", hid_agm_uncal_report7},
        {"wear 45 deg + empty watch", "ev", wear_detector_45deg_and_empty},
        {"wandering head not bias", "deg", wandering_head},
        {"wrong bias recovers (30s)", "deg", wrong_bias_recovers},
        {"restart keeps bias", "deg", restart_keeps_bias}
    };
    int failed = 0;
    size_t used = 0;
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        lume3dof *f = lume3dof_create();
        double metric = -1.0;
        const clock_t start = clock();
        const int ok = f && cases[i].run(f, &metric);
        const double ms = 1000.0 * (double)(clock() - start) / CLOCKS_PER_SEC;
        lume3dof_destroy(f);
        failed += !ok;
        if (used < capacity) {
            const int n = snprintf(out + used, capacity - used, "%s %-26s %.4f %-3s  [%.2f ms CPU]\n",
                                   ok ? "PASS" : "FAIL", cases[i].name, metric, cases[i].unit, ms);
            if (n > 0) used += (size_t)n;
        }
    }
    return failed;
}
