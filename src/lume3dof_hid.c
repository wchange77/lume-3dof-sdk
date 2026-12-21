/* SPDX-License-Identifier: MIT */
#define LUME3DOF_BUILD
#include "lume3dof_hid.h"
#include "lume3dof_wear.h"
#include <limits.h>

size_t lume3dof_layout_size(unsigned kind) {
    switch (kind) {
    case 1: return sizeof(lume3dof_sample);
    case 2: return sizeof(lume3dof_pose);
    case 3: return sizeof(lume3dof_hid_sample);
    case 4: return sizeof(lume3dof_hid_decoder);
    case 5: return sizeof(lume3dof_wear_config);
    case 6: return sizeof(lume3dof_wear);
    default: return 0;
    }
}

#include <math.h>
#include <string.h>

static const double k_gravity = 9.80665;
static const double k_deg_to_rad = 0.017453292519943295;

static const uint8_t k_cmd_report_data_type = 0x17;
static const uint8_t k_report_type_agm = 0x01;
static const uint8_t k_report_type_agm_uncal = 0x14;

static const double k_max_raw_accel_abs = 200.0;
static const double k_min_raw_accel_norm = 0.05;
static const double k_max_raw_gyro_dps = 2500.0;
static const double k_gravity_rel_tol = 0.25;
static const uint32_t k_min_us_delta = 200u;
static const uint32_t k_max_us_delta = 100000u;
static const uint32_t k_min_ms_delta = 1u;
static const uint32_t k_max_ms_delta = 100u;
static const uint64_t k_max_step_ns = 250000000ull;
static const uint64_t k_max_accum_ns = UINT64_MAX / 4ull;
static const uint64_t k_clock_cal_window_ns = 1000000000ull;
static const uint32_t k_clock_cal_min_packets = 150u;
static const uint64_t k_clock_cal_max_jitter_ns = 25000000ull;
static const double k_min_ns_per_tick = 1.0;
static const double k_max_ns_per_tick = 10000000.0;
static const double k_clock_cal_ema_alpha = 0.15;
static const double k_clock_cal_max_rel_step = 0.25;
static const uint16_t k_max_counter_fallback_step = 250u;
static const double k_default_nominal_sample_ns = 2000000.0;
static const uint64_t k_burst_lag_preserve_ns = 1000000ull;
static const double k_max_imu_gyro_rad_s = 200.0;
static const double k_max_imu_accel_mps2 = 500.0;

static uint32_t read_u32(const uint8_t *b, int little_endian) {
    if (little_endian) {
        return (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
               ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    }
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
           ((uint32_t)b[2] << 8) | (uint32_t)b[3];
}

static uint16_t read_u16(const uint8_t *b, int little_endian) {
    if (little_endian) return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
    return (uint16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
}

static float read_f32(const uint8_t *b, int little_endian) {
    uint32_t bits = read_u32(b, little_endian);
    float value = 0.0f;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static int valid_imu_vec(const lume3dof_sample *s) {
    for (int i = 0; i < 3; ++i) {
        if (!isfinite(s->gyro[i]) || !isfinite(s->accel[i]) ||
            fabs(s->gyro[i]) > k_max_imu_gyro_rad_s ||
            fabs(s->accel[i]) > k_max_imu_accel_mps2) {
            return 0;
        }
    }
    const double gn = s->gyro[0] * s->gyro[0] + s->gyro[1] * s->gyro[1] + s->gyro[2] * s->gyro[2];
    const double an = s->accel[0] * s->accel[0] + s->accel[1] * s->accel[1] + s->accel[2] * s->accel[2];
    return isfinite(gn) && isfinite(an);
}

/* Validates 6-DoF accel and gyro bounds only. Magnetometer readings are never used to
 * drop packets because metal desks and electronics routinely drive |mag| above 500 uT. */
static int plausible_agm_floats(float ax, float ay, float az, float gx, float gy, float gz) {
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
        !isfinite(gx) || !isfinite(gy) || !isfinite(gz)) {
        return 0;
    }
    if (fabs((double)ax) > k_max_raw_accel_abs ||
        fabs((double)ay) > k_max_raw_accel_abs ||
        fabs((double)az) > k_max_raw_accel_abs) {
        return 0;
    }
    if (fabs((double)gx) > k_max_raw_gyro_dps ||
        fabs((double)gy) > k_max_raw_gyro_dps ||
        fabs((double)gz) > k_max_raw_gyro_dps) {
        return 0;
    }
    const double norm = sqrt((double)ax * ax + (double)ay * ay + (double)az * az);
    return isfinite(norm) && norm >= k_min_raw_accel_norm;
}

static int matches_byte_order(const uint8_t *pkt, int le) {
    return plausible_agm_floats(
        read_f32(pkt + 9, le), read_f32(pkt + 13, le), read_f32(pkt + 17, le),
        read_f32(pkt + 21, le), read_f32(pkt + 25, le), read_f32(pkt + 29, le));
}

static int near_earth_gravity(const uint8_t *pkt, int le) {
    const double ax = read_f32(pkt + 9, le);
    const double ay = read_f32(pkt + 13, le);
    const double az = read_f32(pkt + 17, le);
    const double norm = sqrt(ax * ax + ay * ay + az * az);
    if (!isfinite(norm)) return 0;
    const double rel_g = fabs(norm - 1.0);
    const double rel_mps2 = fabs(norm - k_gravity) / k_gravity;
    return fmin(rel_g, rel_mps2) <= k_gravity_rel_tol;
}

int lume3dof_hid_match_interfaces(
    const lume3dof_hid_interface *interfaces,
    size_t count,
    lume3dof_hid_binding *out) {
    if (!interfaces || !out || count < 2) return 0;
    int imu_idx = -1, imu_id = -1, imu_in = -1;
    int cmd_idx = -1, cmd_id = -1, cmd_in = -1, cmd_out = -1;

    for (size_t i = 0; i < count; ++i) {
        const lume3dof_hid_interface *iface = &interfaces[i];
        if (iface->interface_class != LUME3DOF_USB_CLASS_HID ||
            iface->interface_subclass != 0 ||
            iface->interface_protocol != 0 ||
            !iface->endpoints) {
            continue;
        }
        if (iface->interface_number != cmd_id && iface->index != cmd_idx) {
            int found_in = -1;
            for (size_t e = 0; e < iface->endpoint_count; ++e) {
                const lume3dof_hid_endpoint *ep = &iface->endpoints[e];
                if (ep->direction == LUME3DOF_USB_DIR_IN &&
                    ep->type == LUME3DOF_USB_XFER_INT &&
                    ep->max_packet_size == LUME3DOF_HID_IMU_MAX_PACKET &&
                    ep->interval_ms >= LUME3DOF_HID_IMU_MIN_INTERVAL_MS &&
                    ep->interval_ms <= LUME3DOF_HID_IMU_MAX_INTERVAL_MS) {
                    found_in = (int)e;
                    break;
                }
            }
            if (found_in >= 0) {
                if (imu_idx >= 0) return 0;
                imu_idx = iface->index;
                imu_id = iface->interface_number;
                imu_in = found_in;
                continue;
            }
        }
        if (iface->index != imu_idx && iface->interface_number != imu_id) {
            int found_in = -1, found_out = -1;
            for (size_t e = 0; e < iface->endpoint_count; ++e) {
                const lume3dof_hid_endpoint *ep = &iface->endpoints[e];
                if (ep->type != LUME3DOF_USB_XFER_INT ||
                    ep->max_packet_size != LUME3DOF_HID_CMD_PACKET) {
                    continue;
                }
                if (found_in < 0 && ep->direction == LUME3DOF_USB_DIR_IN) found_in = (int)e;
                if (found_out < 0 && ep->direction == LUME3DOF_USB_DIR_OUT) found_out = (int)e;
            }
            if (found_in >= 0 && found_out >= 0) {
                if (cmd_idx >= 0) return 0;
                cmd_idx = iface->index;
                cmd_id = iface->interface_number;
                cmd_in = found_in;
                cmd_out = found_out;
            }
        }
    }
    if (imu_idx < 0 || cmd_idx < 0) return 0;
    *out = (lume3dof_hid_binding){
        .imu_interface_index = imu_idx,
        .imu_in_endpoint_index = imu_in,
        .cmd_interface_index = cmd_idx,
        .cmd_in_endpoint_index = cmd_in,
        .cmd_out_endpoint_index = cmd_out
    };
    return 1;
}

uint8_t lume3dof_hid_checksum8(const uint8_t *bytes, size_t len) {
    if (!bytes) return 0;
    unsigned sum = 0;
    for (size_t i = 0; i < len; ++i) sum = (sum + bytes[i]) & 0xFFu;
    return (uint8_t)sum;
}

void lume3dof_hid_build_enable_agm(uint8_t sequence, uint8_t out_packet[24]) {
    lume3dof_hid_build_set_report_type(sequence, k_report_type_agm, out_packet);
}

void lume3dof_hid_build_set_report_type(
    uint8_t sequence, uint8_t report_type, uint8_t out_packet[24]) {
    if (!out_packet) return;
    memset(out_packet, 0, LUME3DOF_HID_CMD_PACKET);
    if (!sequence || (report_type != k_report_type_agm &&
                      report_type != k_report_type_agm_uncal)) return;
    out_packet[0] = 0x05;
    out_packet[1] = 0xAA;
    out_packet[2] = 0x01;
    out_packet[3] = 0x01;
    out_packet[4] = k_cmd_report_data_type;
    out_packet[5] = sequence;
    out_packet[6] = report_type;
    out_packet[LUME3DOF_HID_CMD_PACKET - 1] =
        lume3dof_hid_checksum8(out_packet, LUME3DOF_HID_CMD_PACKET - 1);
}

void lume3dof_hid_build_enable_uncal(uint8_t sequence, uint8_t out_packet[24]) {
    lume3dof_hid_build_set_report_type(sequence, k_report_type_agm_uncal, out_packet);
}

int lume3dof_hid_is_enable_agm_ack(const uint8_t *packet, size_t len) {
    return lume3dof_hid_is_set_report_type_ack(packet, len, k_report_type_agm);
}

int lume3dof_hid_matches_report_type_ack(
    const uint8_t *packet, size_t len, uint8_t report_type, uint8_t sequence) {
    return sequence && lume3dof_hid_is_set_report_type_ack(packet, len, report_type) &&
           packet[5] == sequence;
}

int lume3dof_hid_is_set_report_type_ack(
    const uint8_t *packet, size_t len, uint8_t report_type) {
    if (!packet || len != LUME3DOF_HID_CMD_PACKET) return 0;
    return packet[0] == 0x05 && packet[1] == 0xAA && packet[2] == 1 &&
           packet[5] != 0 && (report_type == k_report_type_agm || report_type == k_report_type_agm_uncal) &&
           packet[3] == 0x03 && packet[4] == k_cmd_report_data_type &&
           packet[6] == report_type &&
           lume3dof_hid_checksum8(packet, LUME3DOF_HID_CMD_PACKET - 1) ==
               packet[LUME3DOF_HID_CMD_PACKET - 1];
}

int lume3dof_hid_is_enable_uncal_ack(const uint8_t *packet, size_t len) {
    return lume3dof_hid_is_set_report_type_ack(
        packet, len, k_report_type_agm_uncal);
}

void lume3dof_hid_decoder_init(lume3dof_hid_decoder *dec) {
    if (!dec) return;
    memset(dec, 0, sizeof(*dec));
    dec->checksum_policy = LUME3DOF_CSUM_ENFORCED;
    dec->nominal_sample_ns = k_default_nominal_sample_ns;
}

double lume3dof_hid_tick_rate_hz(const lume3dof_hid_decoder *dec) {
    if (!dec || dec->ns_per_tick <= 0.0) return 0.0;
    return 1e9 / dec->ns_per_tick;
}

double lume3dof_hid_sample_rate_hz(const lume3dof_hid_decoder *dec) {
    if (!dec || dec->nominal_sample_ns <= 0.0) return 0.0;
    return 1e9 / dec->nominal_sample_ns;
}

int lume3dof_hid_units_ready(const lume3dof_hid_decoder *dec) {
    return dec && (dec->active_report == LUME3DOF_HID_AGM_UNCAL_REPORT_ID ||
                   (dec->active_report == LUME3DOF_HID_AGM_REPORT_ID && dec->accel_scale > 0.));
}

static int packet_size_ok(const uint8_t *p, size_t n, size_t expected) {
    if (n != expected && n != 50 && n != 64) return 0;
    for (size_t i = expected; i < n; ++i) if (p[i] != 0) return 0;
    return 1;
}

size_t lume3dof_hid_windows_payload_length(
    const uint8_t *p, size_t n, size_t capacity, uint8_t expected_id) {
    const size_t wire = expected_id == 7 ? 46 : expected_id == 2 ? 50 :
                        expected_id == 3 ? 26 : 0;
    if (!wire || !p || !n || p[0] != expected_id || n < wire || n > capacity ||
        (capacity != 50 && capacity != 64 && capacity != wire) ||
        (n != wire && n != capacity) ||
        lume3dof_hid_checksum8(p,wire-1) != p[wire-1]) return 0;
    return wire;
}

int lume3dof_hid_decode_quaternion(
    const uint8_t *packet, size_t len, uint64_t recv_ns, lume3dof_pose *out) {
    if (!packet || !out || !packet_size_ok(packet, len, LUME3DOF_HID_QUATERNION_PACKET) ||
        packet[0] != LUME3DOF_HID_QUATERNION_REPORT_ID ||
        lume3dof_hid_checksum8(packet, 25) != packet[25]) return 0;
    lume3dof_pose pose = {recv_ns, {0}, LUME3DOF_VALID};
    double norm = 0.;
    for (int i = 0; i < 4; ++i) {
        const uint32_t raw = read_u32(packet + 4 + 4 * i, 0);
        const double x = (raw >= 0x80000000u ? (double)raw - 4294967296. : (double)raw) / 1073741824.;
        pose.wxyz[i] = x;
        norm += x * x;
    }
    if (fabs(norm - 1.) > .03) return 0;
    norm = sqrt(norm);
    for (int i = 0; i < 4; ++i) pose.wxyz[i] /= norm;
    *out = pose;
    return 1;
}

/* Both supported float protocols have an eight-bit sum. Corruption must never
 * negotiate a new protocol, even in the first packets after reconnect. */
static int check_checksum(lume3dof_hid_decoder *dec, const uint8_t *pkt, size_t len) {
    dec->checksum_policy = LUME3DOF_CSUM_ENFORCED;
    if (lume3dof_hid_checksum8(pkt, len - 1) != pkt[len - 1]) {
        if (dec->checksum_mismatches < INT_MAX) ++dec->checksum_mismatches;
        return 0;
    }
    if (dec->checksum_matches < INT_MAX) ++dec->checksum_matches;
    return 1;
}

/* Returns 1 for LE, 0 for BE, -1 when undecided/invalid. */
static int resolve_byte_order(lume3dof_hid_decoder *dec, const uint8_t *pkt) {
    if (dec->byte_order == LUME3DOF_ENDIAN_LITTLE) return 1;
    if (dec->byte_order == LUME3DOF_ENDIAN_BIG) return 0;

    const int le_ok = matches_byte_order(pkt, 1);
    const int be_ok = matches_byte_order(pkt, 0);
    if (!le_ok && !be_ok) return -1;
    if (le_ok && !be_ok) {
        dec->byte_order = LUME3DOF_ENDIAN_LITTLE;
        dec->has_pending_ambiguous_ts = 0;
        return 1;
    }
    if (be_ok && !le_ok) {
        dec->byte_order = LUME3DOF_ENDIAN_BIG;
        dec->has_pending_ambiguous_ts = 0;
        return 0;
    }
    const int le_grav = near_earth_gravity(pkt, 1);
    const int be_grav = near_earth_gravity(pkt, 0);
    if (le_grav && !be_grav) {
        dec->byte_order = LUME3DOF_ENDIAN_LITTLE;
        dec->has_pending_ambiguous_ts = 0;
        return 1;
    }
    if (be_grav && !le_grav) {
        dec->byte_order = LUME3DOF_ENDIAN_BIG;
        dec->has_pending_ambiguous_ts = 0;
        return 0;
    }
    const uint32_t le_ts = read_u32(pkt + 45, 1);
    const uint32_t be_ts = read_u32(pkt + 45, 0);
    if (!dec->has_pending_ambiguous_ts) {
        dec->has_pending_ambiguous_ts = 1;
        dec->pending_le_ts = le_ts;
        dec->pending_be_ts = be_ts;
        return -1;
    }
    const uint32_t le_delta = (uint32_t)(le_ts - dec->pending_le_ts);
    const uint32_t be_delta = (uint32_t)(be_ts - dec->pending_be_ts);
    dec->pending_le_ts = le_ts;
    dec->pending_be_ts = be_ts;
    const int le_plaus = le_delta >= k_min_ms_delta && le_delta <= k_max_us_delta;
    const int be_plaus = be_delta >= k_min_ms_delta && be_delta <= k_max_us_delta;
    if (le_plaus && !be_plaus) {
        dec->byte_order = LUME3DOF_ENDIAN_LITTLE;
        dec->has_pending_ambiguous_ts = 0;
        return 1;
    }
    if (be_plaus && !le_plaus) {
        dec->byte_order = LUME3DOF_ENDIAN_BIG;
        dec->has_pending_ambiguous_ts = 0;
        return 0;
    }
    return -1;
}

static void reset_clock_cal(lume3dof_hid_decoder *dec, uint64_t recv_ns) {
    dec->cal_start_recv_ns = recv_ns;
    dec->cal_prev_recv_ns = recv_ns;
    dec->cal_accum_ticks = 0;
    dec->cal_packets = 0;
}

static void accumulate_clock_cal(lume3dof_hid_decoder *dec, uint32_t delta_ticks, uint64_t recv_ns, uint16_t samples) {
    if (recv_ns == 0) return;
    if (dec->cal_start_recv_ns == 0 || recv_ns < dec->cal_prev_recv_ns ||
        (recv_ns - dec->cal_prev_recv_ns) > k_clock_cal_max_jitter_ns) {
        reset_clock_cal(dec, recv_ns);
        return;
    }
    dec->cal_prev_recv_ns = recv_ns;
    dec->cal_accum_ticks += delta_ticks;
    dec->cal_packets += samples ? samples : 1;
    const uint64_t elapsed = recv_ns - dec->cal_start_recv_ns;
    if (elapsed >= k_clock_cal_window_ns &&
        dec->cal_packets >= k_clock_cal_min_packets &&
        dec->cal_accum_ticks > 0) {
        const double measured = (double)elapsed / (double)dec->cal_accum_ticks;
        const double measured_sample = (double)elapsed / (double)dec->cal_packets;
        if (isfinite(measured) && measured >= k_min_ns_per_tick && measured <= k_max_ns_per_tick) {
            if (!dec->clock_calibrated) {
                dec->ns_per_tick = measured;
                if (measured_sample >= 200000.0 && measured_sample <= 50000000.0) {
                    dec->nominal_sample_ns = measured_sample;
                }
                dec->clock_calibrated = 1;
            } else {
                const double rel_diff = fabs(measured - dec->ns_per_tick) / dec->ns_per_tick;
                if (rel_diff <= k_clock_cal_max_rel_step) {
                    dec->ns_per_tick = dec->ns_per_tick * (1.0 - k_clock_cal_ema_alpha) +
                                       measured * k_clock_cal_ema_alpha;
                    if (measured_sample >= 200000.0 && measured_sample <= 50000000.0) {
                        dec->nominal_sample_ns =
                            dec->nominal_sample_ns * (1.0 - k_clock_cal_ema_alpha) +
                            measured_sample * k_clock_cal_ema_alpha;
                    }
                }
            }
        }
        reset_clock_cal(dec, recv_ns);
    }
}

static uint64_t advance_step_ns(lume3dof_hid_decoder *dec, double step_ns, uint64_t recv_ns, int reset_cal) {
    if (reset_cal) reset_clock_cal(dec, recv_ns);
    if (!isfinite(step_ns) || step_ns <= 0.0 || step_ns > (double)k_max_step_ns) {
        const uint64_t jumped = dec->accumulated_ns + 2000000000ull;
        dec->accumulated_ns = (jumped > k_max_accum_ns) ? 0ull : jumped;
        dec->accumulated_frac_ns = 0.0;
        return 0ull;
    }
    const double total = step_ns + dec->accumulated_frac_ns;
    const double rounded = floor(total + 0.5);
    const uint64_t whole = (rounded < 1.0) ? 1ull : (uint64_t)rounded;
    double frac = total - (double)whole;
    if (frac < -1.0) frac = -1.0;
    if (frac > 1.0) frac = 1.0;
    dec->accumulated_frac_ns = frac;
    if (dec->accumulated_ns > k_max_accum_ns - whole) {
        dec->accumulated_ns = 0ull;
        dec->accumulated_frac_ns = 0.0;
        return 0ull;
    }
    dec->accumulated_ns += whole;
    return dec->accumulated_ns;
}

/* Returns 1 with *out_ns filled (0 = anchor to host recv_ns), or 0 to drop duplicate sample. */
static int advance_timestamp(
    lume3dof_hid_decoder *dec,
    uint32_t raw_ts,
    uint16_t raw_counter,
    uint64_t recv_ns,
    uint64_t *out_ns) {
    if (!dec->has_prev_ts) {
        dec->has_prev_ts = 1;
        dec->prev_raw_ts = raw_ts;
        dec->prev_counter = raw_counter;
        reset_clock_cal(dec, recv_ns);
        *out_ns = 0ull;
        return 1;
    }
    const uint16_t prev = dec->prev_counter;
    const uint16_t count = (prev >= 9750u && prev < 10000u && raw_counter < 250u)
        ? (uint16_t)(10000u + raw_counter - prev) : (uint16_t)(raw_counter - prev);
    const uint32_t delta = raw_ts - dec->prev_raw_ts; /* natural uint32 wrap */
    const uint64_t pause = dec->cal_prev_recv_ns && recv_ns > dec->cal_prev_recv_ns
        ? recv_ns - dec->cal_prev_recv_ns : 0;
    if (!count && (!delta || dec->has_active_counter)) return 0;
    const int counter_ok = count >= 1 && count <= k_max_counter_fallback_step;
    if (counter_ok) dec->has_active_counter = 1;
    if (!dec->ns_per_tick && delta) {
        if (delta >= k_min_us_delta && delta <= k_max_us_delta) dec->ns_per_tick = 1000.;
        else if (delta >= k_min_ms_delta && delta <= k_max_ms_delta) dec->ns_per_tick = 1000000.;
    }
    double step = (double)delta * dec->ns_per_tick;
    const double expected = (double)count * dec->nominal_sample_ns;
    const int reset = (dec->has_active_counter && !counter_ok) ||
        (delta && (!dec->ns_per_tick || step > LUME3DOF_MAX_INTERVAL_NS)) ||
        (counter_ok && expected > LUME3DOF_MAX_INTERVAL_NS) ||
        pause > LUME3DOF_MAX_INTERVAL_NS;
    dec->prev_counter = raw_counter;
    dec->prev_raw_ts = raw_ts;
    if (reset) {
        /* Never return a second origin. Advance beyond the host gap gate so
         * a discontinuity invalidates the window instead of adding motion. */
        dec->clock_calibrated = 0;
        dec->ns_per_tick = 0;
        dec->nominal_sample_ns = k_default_nominal_sample_ns;
        *out_ns = advance_step_ns(dec, pause > LUME3DOF_MAX_INTERVAL_NS && pause <= k_max_step_ns
            ? (double)pause : 101000000., recv_ns, 1);
        return *out_ns != 0;
    }
    if (counter_ok) {
        /* The 500 Hz family may use 1799/1800 ticks per 2 ms. Before clock
         * calibration use the counter, not a guessed microsecond scale. */
        if (!delta || step < expected * 0.5 || step > expected * 2.0) {
            *out_ns = advance_step_ns(dec, expected, recv_ns, 1);
            return *out_ns != 0;
        }
        if (!dec->clock_calibrated || count != 1) step = expected;
    }
    if (step <= 0. || step > k_max_step_ns) return 0;
    accumulate_clock_cal(dec, delta, recv_ns, count);
    *out_ns = advance_step_ns(dec, step, recv_ns, 0);
    return *out_ns != 0;
}

int lume3dof_hid_decode(
    lume3dof_hid_decoder *dec,
    const uint8_t *packet,
    size_t len,
    uint64_t recv_ns,
    lume3dof_hid_sample *out) {
    if (!dec || !packet || !out ||
        !packet_size_ok(packet, len, LUME3DOF_HID_AGM_PACKET) ||
        (recv_ns && recv_ns < dec->cal_prev_recv_ns)) return 0;
    if (packet[0] != LUME3DOF_HID_AGM_REPORT_ID ||
        (dec->active_report && dec->active_report != packet[0])) return 0;
    if (!check_checksum(dec, packet, LUME3DOF_HID_AGM_PACKET)) return 0;

    lume3dof_hid_decoder next = *dec;
    const int le = resolve_byte_order(&next, packet);
    if (le < 0) {
        if (next.has_pending_ambiguous_ts) *dec = next;
        return 0;
    }

    const float raw_ax = read_f32(packet + 9, le);
    const float raw_ay = read_f32(packet + 13, le);
    const float raw_az = read_f32(packet + 17, le);
    const float raw_gx = read_f32(packet + 21, le);
    const float raw_gy = read_f32(packet + 25, le);
    const float raw_gz = read_f32(packet + 29, le);
    const float raw_mx = read_f32(packet + 33, le);
    const float raw_my = read_f32(packet + 37, le);
    const float raw_mz = read_f32(packet + 41, le);

    if (!plausible_agm_floats(raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz) ||
        !isfinite(raw_mx) || !isfinite(raw_my) || !isfinite(raw_mz)) return 0;

    double scale = dec->accel_scale;
    const double norm = sqrt((double)raw_ax * raw_ax + (double)raw_ay * raw_ay + (double)raw_az * raw_az);
    if (scale <= 0.0) {
        /* Provisional conversion only near 1 g or 9.81 m/s². Do not latch a
         * single impact or a repeated packet as the unit for the connection. */
        const int vote = fabs(norm - 1.) < .15 ? 1 :
                         fabs(norm / k_gravity - 1.) < .15 ? -1 : 0;
        if (!vote) { dec->scale_votes = 0; return 0; }
        scale = vote > 0 ? k_gravity : 1.;
    }
    if (norm * scale <= .2 * k_gravity || norm * scale >= 8. * k_gravity) return 0;

    lume3dof_sample s = {
        .time_ns = 0,
        .gyro = {(double)raw_gx * k_deg_to_rad, (double)raw_gy * k_deg_to_rad, (double)raw_gz * k_deg_to_rad},
        .accel = {(double)raw_ax * scale, (double)raw_ay * scale, (double)raw_az * scale}
    };
    if (!valid_imu_vec(&s)) return 0;

    const uint16_t raw_counter = read_u16(packet + 3, le);
    const uint32_t raw_ts = read_u32(packet + 45, le);
    uint64_t sample_ns = 0;
    if (!advance_timestamp(&next, raw_ts, raw_counter, recv_ns, &sample_ns)) return 0;
    if (next.accel_scale <= 0.) {
        const int vote = scale == k_gravity ? 1 : -1;
        next.scale_votes = (int8_t)(next.scale_votes * vote > 0 ? next.scale_votes + vote : vote);
        if (next.scale_votes * vote >= 3) next.accel_scale = scale;
    }
    next.active_report = packet[0];
    *dec = next;
    s.time_ns = sample_ns;

    *out = (lume3dof_hid_sample){
        .sample = s,
        .mag = {(double)raw_mx, (double)raw_my, (double)raw_mz},
        .raw_timestamp = raw_ts,
        .raw_counter = raw_counter
    };
    return 1;
}

/* Report-7 timing must not trust bytes 2..5 directly: on a 60 s capture that
 * field showed ~26% non-nominal deltas and occasional backward steps, while
 * byte 1 incremented exactly once per delivered frame. Advance a synthetic
 * monotonic clock by sequence delta * calibrated period, using the monotonic
 * host receive clock only for slow rate calibration and pause detection. */
static int uncal_push_elapsed(lume3dof_hid_decoder *dec, double step_ns) {
    if (!isfinite(step_ns) || step_ns <= 0.0 || step_ns >= (double)k_max_accum_ns) return 0;
    const double total = step_ns + dec->accumulated_frac_ns;
    const double rounded = floor(total + 0.5);
    const uint64_t whole = (rounded < 1.0) ? 1ull : (uint64_t)rounded;
    double frac = total - (double)whole;
    if (frac < -1.0) frac = -1.0;
    if (frac > 1.0) frac = 1.0;
    dec->accumulated_frac_ns = frac;
    if (dec->accumulated_ns > k_max_accum_ns - whole) {
        dec->accumulated_ns = 0ull;
        dec->accumulated_frac_ns = 0.0;
        return 0;
    }
    dec->accumulated_ns += whole;
    return 1;
}

static void uncal_calibrate_host_period(
    lume3dof_hid_decoder *dec, uint32_t samples, uint64_t recv_ns) {
    if (recv_ns == 0 || dec->cal_prev_recv_ns == 0 ||
        recv_ns < dec->cal_prev_recv_ns ||
        recv_ns - dec->cal_prev_recv_ns > k_clock_cal_max_jitter_ns) {
        dec->cal_start_recv_ns = recv_ns;
        dec->cal_prev_recv_ns = recv_ns;
        dec->cal_packets = 0;
        return;
    }
    dec->cal_prev_recv_ns = recv_ns;
    dec->cal_packets += samples;
    const uint64_t elapsed = recv_ns - dec->cal_start_recv_ns;
    if (elapsed < k_clock_cal_window_ns || dec->cal_packets < k_clock_cal_min_packets) return;
    const double measured = (double)elapsed / (double)dec->cal_packets;
    if (isfinite(measured) && measured >= 200000.0 && measured <= 50000000.0) {
        if (!dec->clock_calibrated) {
            dec->nominal_sample_ns = measured;
            dec->clock_calibrated = 1;
        } else {
            const double rel_diff = fabs(measured - dec->nominal_sample_ns) / dec->nominal_sample_ns;
            if (rel_diff <= k_clock_cal_max_rel_step) {
                dec->nominal_sample_ns =
                    dec->nominal_sample_ns * (1.0 - k_clock_cal_ema_alpha) +
                    measured * k_clock_cal_ema_alpha;
            }
        }
    }
    dec->cal_start_recv_ns = recv_ns;
    dec->cal_packets = 0;
}

static int advance_uncal_timestamp(
    lume3dof_hid_decoder *dec, uint8_t raw_counter, uint64_t recv_ns, uint64_t *out_ns) {
    if (!dec->has_prev_ts) {
        dec->has_prev_ts = 1;
        dec->prev_counter = raw_counter;
        dec->accumulated_ns = 0ull;
        dec->accumulated_frac_ns = 0.0;
        dec->nominal_sample_ns = k_default_nominal_sample_ns;
        dec->clock_calibrated = 0;
        dec->cal_start_recv_ns = recv_ns;
        dec->cal_prev_recv_ns = recv_ns;
        dec->cal_packets = 0;
        *out_ns = 0ull;
        return 1;
    }
    const uint8_t delta = (uint8_t)(raw_counter - (uint8_t)dec->prev_counter);
    uint64_t recv_delta = 0ull;
    if (recv_ns != 0 && dec->cal_prev_recv_ns != 0 && recv_ns > dec->cal_prev_recv_ns) {
        recv_delta = recv_ns - dec->cal_prev_recv_ns;
    }
    const double nominal = dec->nominal_sample_ns > 0.0
        ? dec->nominal_sample_ns : k_default_nominal_sample_ns;
    const double sequence_elapsed = (double)delta * nominal;
    const int host_paused = recv_delta > LUME3DOF_MAX_INTERVAL_NS;
    if (host_paused) {
        /* Sensor/USB stopped producing; keep the real wall gap so lume3dof sets
         * LUME3DOF_GAP instead of integrating across the pause as if continuous. */
        dec->prev_counter = raw_counter;
        dec->cal_start_recv_ns = recv_ns;
        dec->cal_prev_recv_ns = recv_ns;
        dec->cal_packets = 0;
        if (!uncal_push_elapsed(dec, (double)recv_delta)) return 0;
        *out_ns = dec->accumulated_ns;
        return 1;
    }
    if (delta == 0) return 0; /* duplicate frame */
    dec->prev_counter = raw_counter;
    if (!uncal_push_elapsed(dec, sequence_elapsed)) return 0;
    if (sequence_elapsed > LUME3DOF_MAX_INTERVAL_NS) reset_clock_cal(dec, recv_ns);
    else uncal_calibrate_host_period(dec, delta, recv_ns);
    *out_ns = dec->accumulated_ns;
    return 1;
}

int lume3dof_hid_decode_agm_uncal(
    lume3dof_hid_decoder *dec,
    const uint8_t *packet,
    size_t len,
    uint64_t recv_ns,
    lume3dof_hid_sample *out) {
    if (!dec || !packet || !out ||
        !packet_size_ok(packet, len, LUME3DOF_HID_AGM_UNCAL_PACKET) ||
        (recv_ns && recv_ns < dec->cal_prev_recv_ns)) return 0;
    if (packet[0] != LUME3DOF_HID_AGM_UNCAL_REPORT_ID ||
        (dec->active_report && dec->active_report != packet[0])) return 0;
    if (!check_checksum(dec, packet, LUME3DOF_HID_AGM_UNCAL_PACKET)) return 0;

    const float raw_ax = read_f32(packet + 9, 1);
    const float raw_ay = read_f32(packet + 13, 1);
    const float raw_az = read_f32(packet + 17, 1);
    const float raw_gx = read_f32(packet + 21, 1);
    const float raw_gy = read_f32(packet + 25, 1);
    const float raw_gz = read_f32(packet + 29, 1);
    const float raw_mx = read_f32(packet + 33, 1);
    const float raw_my = read_f32(packet + 37, 1);
    const float raw_mz = read_f32(packet + 41, 1);
    if (!plausible_agm_floats(raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz) ||
        !isfinite(raw_mx) || !isfinite(raw_my) || !isfinite(raw_mz)) return 0;

    lume3dof_sample s = {
        .time_ns = 0,
        .gyro = {(double)raw_gx * k_deg_to_rad,
                 (double)raw_gy * k_deg_to_rad,
                 (double)raw_gz * k_deg_to_rad},
        .accel = {(double)raw_ax * k_gravity,
                  (double)raw_ay * k_gravity,
                  (double)raw_az * k_gravity}
    };
    if (!valid_imu_vec(&s)) return 0;

    const double a2 = (double)raw_ax * raw_ax + (double)raw_ay * raw_ay + (double)raw_az * raw_az;
    if (a2 <= 0.04 || a2 >= 64.) return 0;
    const uint16_t raw_counter = packet[1];
    const uint32_t raw_ts = read_u32(packet + 2, 1);
    uint64_t sample_ns = 0;
    lume3dof_hid_decoder next = *dec;
    if (!advance_uncal_timestamp(&next, (uint8_t)raw_counter, recv_ns, &sample_ns)) return 0;
    next.active_report = packet[0];
    *dec = next;
    s.time_ns = sample_ns;
    *out = (lume3dof_hid_sample){
        .sample = s,
        .mag = {(double)raw_mx, (double)raw_my, (double)raw_mz},
        .raw_timestamp = raw_ts,
        .raw_counter = raw_counter
    };
    return 1;
}

void lume3dof_arbiter_init(
    lume3dof_arbiter *arb,
    uint64_t external_timeout_ns,
    uint64_t max_skew_ns) {
    if (!arb) return;
    memset(arb, 0, sizeof(*arb));
    arb->external_timeout_ns = external_timeout_ns ? external_timeout_ns : 500000000ull;
    arb->max_skew_ns = max_skew_ns ? max_skew_ns : 500000000ull;
}

void lume3dof_arbiter_reset(lume3dof_arbiter *arb, uint64_t initial_ns) {
    if (!arb) return;
    const uint64_t timeout = arb->external_timeout_ns;
    const uint64_t skew = arb->max_skew_ns;
    memset(arb, 0, sizeof(*arb));
    arb->external_timeout_ns = timeout;
    arb->max_skew_ns = skew;
    arb->last_accepted_ns = initial_ns;
}

int lume3dof_arbiter_is_external_active(const lume3dof_arbiter *arb, uint64_t now_ns) {
    if (!arb || !arb->has_external || now_ns < arb->last_external_recv_ns) return 0;
    return (now_ns - arb->last_external_recv_ns) <= arb->external_timeout_ns;
}

static int clamp_monotonic(const lume3dof_arbiter *arb, uint64_t sample_ns, uint64_t now_ns, uint64_t *out_ts) {
    if (sample_ns == 0 || now_ns == 0) return 0;
    const uint64_t ts = sample_ns < now_ns ? sample_ns : now_ns;
    if (ts <= arb->last_accepted_ns) return 0;
    *out_ts = ts;
    return 1;
}

int lume3dof_arbiter_accept_internal(
    lume3dof_arbiter *arb,
    const lume3dof_sample *sample,
    uint64_t now_ns,
    uint64_t *out_ts_ns) {
    if (!arb || !sample || !out_ts_ns) return 0;
    if (lume3dof_arbiter_is_external_active(arb, now_ns)) return 0;
    if (!valid_imu_vec(sample)) return 0;
    uint64_t ts = 0;
    if (!clamp_monotonic(arb, sample->time_ns, now_ns, &ts)) return 0;
    arb->last_accepted_ns = ts;
    *out_ts_ns = ts;
    return 1;
}

int lume3dof_arbiter_accept_external(
    lume3dof_arbiter *arb,
    const lume3dof_sample *sample,
    uint64_t recv_ns,
    uint64_t now_ns,
    uint64_t *out_ts_ns) {
    if (!arb || !sample || !out_ts_ns || recv_ns == 0 || now_ns == 0) return 0;
    if (!valid_imu_vec(sample)) return 0;
    const uint64_t eff_recv = recv_ns < now_ns ? recv_ns : now_ns;
    const int ext_live = lume3dof_arbiter_is_external_active(arb, now_ns);
    const uint64_t sample_ns = sample->time_ns;

    if (sample_ns > 0 && arb->has_last_sample_ns && sample_ns == arb->last_external_sample_ns) {
        return 0;
    }

    int next_has_anchor = arb->has_anchor && ext_live;
    uint64_t next_anchor_sample = arb->anchor_sample_ns;
    uint64_t next_anchor_recv = arb->anchor_recv_ns;
    uint64_t mapped = eff_recv;

    if (sample_ns == 0) {
        mapped = eff_recv;
    } else if (!next_has_anchor) {
        next_has_anchor = 1;
        next_anchor_sample = sample_ns;
        next_anchor_recv = eff_recv;
        mapped = eff_recv;
    } else if (eff_recv < arb->anchor_recv_ns) {
        next_anchor_sample = sample_ns;
        next_anchor_recv = eff_recv;
        mapped = eff_recv;
    } else {
        const uint64_t expected_delta = eff_recv - arb->anchor_recv_ns;
        if (expected_delta > UINT64_MAX - arb->max_skew_ns) {
            next_anchor_sample = sample_ns;
            next_anchor_recv = eff_recv;
            mapped = eff_recv;
        } else if (sample_ns < arb->anchor_sample_ns) {
            if ((arb->anchor_sample_ns - sample_ns) > arb->max_skew_ns) {
                next_anchor_sample = sample_ns;
                next_anchor_recv = eff_recv;
                mapped = eff_recv;
            } else {
                return 0;
            }
        } else {
            const uint64_t sample_delta = sample_ns - arb->anchor_sample_ns;
            const uint64_t min_delta = expected_delta > arb->max_skew_ns
                                           ? (expected_delta - arb->max_skew_ns) : 0ull;
            const uint64_t max_delta = expected_delta + arb->max_skew_ns;
            if (sample_delta < min_delta || sample_delta > max_delta ||
                sample_delta > UINT64_MAX - arb->anchor_recv_ns) {
                next_anchor_sample = sample_ns;
                next_anchor_recv = eff_recv;
                mapped = eff_recv;
            } else {
                const uint64_t candidate = arb->anchor_recv_ns + sample_delta;
                if (candidate == 0) {
                    next_anchor_sample = sample_ns;
                    next_anchor_recv = eff_recv;
                    mapped = eff_recv;
                } else if (candidate > now_ns) {
                    const uint64_t lag = now_ns - eff_recv;
                    const uint64_t target = (lag >= k_burst_lag_preserve_ns &&
                                             eff_recv > arb->last_accepted_ns)
                                                ? eff_recv : now_ns;
                    next_anchor_sample = sample_ns;
                    next_anchor_recv = target;
                    mapped = target;
                } else {
                    mapped = candidate;
                }
            }
        }
    }

    uint64_t ts = 0;
    if (!clamp_monotonic(arb, mapped, now_ns, &ts)) return 0;
    arb->has_anchor = next_has_anchor;
    arb->anchor_sample_ns = next_anchor_sample;
    arb->anchor_recv_ns = next_anchor_recv;
    if (sample_ns > 0) {
        arb->has_last_sample_ns = 1;
        arb->last_external_sample_ns = sample_ns;
    }
    if (!arb->has_external || eff_recv >= arb->last_external_recv_ns) {
        arb->has_external = 1;
        arb->last_external_recv_ns = eff_recv;
    }
    arb->last_accepted_ns = ts;
    *out_ts_ns = ts;
    return 1;
}
