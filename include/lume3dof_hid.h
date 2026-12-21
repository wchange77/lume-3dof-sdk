/* SPDX-License-Identifier: MIT */
#ifndef LUME3DOF_HID_H
#define LUME3DOF_HID_H

#include "lume3dof.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    LUME3DOF_USB_CLASS_HID = 3,
    LUME3DOF_USB_XFER_INT = 3,
    LUME3DOF_USB_DIR_OUT = 0,
    LUME3DOF_USB_DIR_IN = 0x80,
    LUME3DOF_HID_IMU_MAX_PACKET = 64,
    LUME3DOF_HID_IMU_MIN_INTERVAL_MS = 1,
    LUME3DOF_HID_IMU_MAX_INTERVAL_MS = 4,
    LUME3DOF_HID_CMD_PACKET = 24,
    LUME3DOF_HID_QUATERNION_PACKET = 26,
    LUME3DOF_HID_QUATERNION_REPORT_ID = 0x03,
    LUME3DOF_HID_AGM_PACKET = 50,
    LUME3DOF_HID_AGM_REPORT_ID = 0x02,
    /* AGM UnCal: raw accelerometer/gyroscope/magnetometer, before bias removal. */
    LUME3DOF_HID_AGM_UNCAL_PACKET = 46,
    LUME3DOF_HID_AGM_UNCAL_REPORT_ID = 0x07,
    LUME3DOF_HID_REPORT_TYPE_AGM_CAL = 0x01,
    LUME3DOF_HID_REPORT_TYPE_AGM_UNCAL = 0x14
};

typedef enum {
    LUME3DOF_ENDIAN_UNKNOWN = 0,
    LUME3DOF_ENDIAN_LITTLE = 1,
    LUME3DOF_ENDIAN_BIG = 2
} lume3dof_endian;

typedef enum {
    LUME3DOF_CSUM_PROBING = 0,
    LUME3DOF_CSUM_ENFORCED = 1,
    LUME3DOF_CSUM_DISABLED = 2
} lume3dof_csum_policy;

typedef struct {
    int address;
    int direction;
    int type;
    int max_packet_size;
    int interval_ms;
} lume3dof_hid_endpoint;

typedef struct {
    int index;
    int interface_number; /* USB bInterfaceNumber */
    int interface_class;
    int interface_subclass;
    int interface_protocol;
    const lume3dof_hid_endpoint *endpoints;
    size_t endpoint_count;
} lume3dof_hid_interface;

typedef struct {
    int imu_interface_index;
    int imu_in_endpoint_index;
    int cmd_interface_index;
    int cmd_in_endpoint_index;
    int cmd_out_endpoint_index;
} lume3dof_hid_binding;

typedef struct {
    lume3dof_sample sample; /* ENU (+X right, +Y forward, +Z up), rad/s and m/s^2. */
    double mag[3];          /* Diagnostics and optional motion veto, never magnetic heading. */
    uint32_t raw_timestamp;
    uint16_t raw_counter;
} lume3dof_hid_sample;

typedef struct {
    lume3dof_endian byte_order;
    int has_pending_ambiguous_ts;
    uint32_t pending_le_ts;
    uint32_t pending_be_ts;
    lume3dof_csum_policy checksum_policy;
    int checksum_matches;
    int checksum_mismatches;
    double accel_scale;
    int has_prev_ts;
    uint32_t prev_raw_ts;
    uint16_t prev_counter;
    /* Former two padding bytes. Preserve layout on all supported 64-bit ABIs. */
    uint8_t active_report;
    int8_t scale_votes;
    int has_active_counter;
    double ns_per_tick;
    double nominal_sample_ns;
    int clock_calibrated;
    uint64_t cal_start_recv_ns;
    uint64_t cal_prev_recv_ns;
    uint64_t cal_accum_ticks;
    uint32_t cal_packets;
    uint64_t accumulated_ns;
    double accumulated_frac_ns;
} lume3dof_hid_decoder;

typedef struct {
    uint64_t external_timeout_ns;
    uint64_t max_skew_ns;
    uint64_t last_accepted_ns;
    int has_external;
    uint64_t last_external_recv_ns;
    int has_last_sample_ns;
    uint64_t last_external_sample_ns;
    int has_anchor;
    uint64_t anchor_sample_ns;
    uint64_t anchor_recv_ns;
} lume3dof_arbiter;

/* Matches a generic AR-glasses USB HID descriptor pair (64 B 1-4 ms INT-IN IMU +
 * distinct 24 B INT-IN/OUT command interface) without vendor IDs or strings. */
LUME3DOF_API int lume3dof_hid_match_interfaces(
    const lume3dof_hid_interface *interfaces,
    size_t count,
    lume3dof_hid_binding *out);

LUME3DOF_API uint8_t lume3dof_hid_checksum8(const uint8_t *bytes, size_t len);
LUME3DOF_API void lume3dof_hid_build_enable_agm(uint8_t sequence, uint8_t out_packet[24]);
LUME3DOF_API int lume3dof_hid_is_enable_agm_ack(const uint8_t *packet, size_t len);
/* Builds SET_REPORT_DATA_TYPE for firmware exposing the 24-byte vendor command channel.
 * 0x01 selects calibrated Report 2 (HID:AGM); 0x14 selects uncalibrated Report 7
 * (HID:AGM UnCal) so the caller can learn gyro bias without double compensation. */
LUME3DOF_API void lume3dof_hid_build_set_report_type(
    uint8_t sequence, uint8_t report_type, uint8_t out_packet[24]);
LUME3DOF_API void lume3dof_hid_build_enable_uncal(uint8_t sequence, uint8_t out_packet[24]);
LUME3DOF_API int lume3dof_hid_is_set_report_type_ack(
    const uint8_t *packet, size_t len, uint8_t report_type);
/* Match a specific request. The older is_*_ack functions only check format. */
LUME3DOF_API int lume3dof_hid_matches_report_type_ack(
    const uint8_t *packet, size_t len, uint8_t report_type, uint8_t sequence);
LUME3DOF_API int lume3dof_hid_is_enable_uncal_ack(const uint8_t *packet, size_t len);

/* Host layout check, 1=sample 2=pose 3=HID sample 4=decoder 5=wear config 6=wear state. */
LUME3DOF_API size_t lume3dof_layout_size(unsigned kind);
LUME3DOF_API void lume3dof_hid_decoder_init(lume3dof_hid_decoder *dec);
/* Packet contracts: 50 bytes for Report 2, 46 for Report 7. A larger
 * 50- or 64-byte host buffer is accepted only with zero-filled padding.
 * recv_ns is a monotonic host timestamp (0 when unavailable). Do not
 * alternate protocols in one decoder. Report 2 scale is provisional until
 * three consistent observations; check lume3dof_hid_units_ready for live use. */
LUME3DOF_API int lume3dof_hid_units_ready(const lume3dof_hid_decoder *dec);
/* Decodes one 50-byte AGM HID input packet (Report ID 0x02).
 * Returns 1 when a valid sample is written to out, 0 when skipped/dropped. */
LUME3DOF_API int lume3dof_hid_decode(
    lume3dof_hid_decoder *dec,
    const uint8_t *packet,
    size_t len,
    uint64_t recv_ns,
    lume3dof_hid_sample *out);
/* Decodes one 46-byte uncalibrated AGM input report (Report ID 0x07):
 * byte 1 = reliable 8-bit sequence counter; bytes 2..5 are a vendor timing
 * field with jitter/backsteps and are reported only as diagnostics; bytes 9..44
 * = accel(g), gyro(deg/s), mag(uT) as nine LE float32 values; byte 45 = 8-bit
 * sum checksum. Sample time is synthesized from the sequence counter and the
 * monotonic host receive time recv_ns (smoothed over a 1 s window), so periodic
 * jitter in bytes 2..5 cannot create false gaps. Feed the result to
 * lume3dof_update so lume3dof learns bias itself. Use a fresh decoder after
 * switching report types; this path shares fields with, and must not be mixed
 * into, a Report-2 decoder. */
LUME3DOF_API int lume3dof_hid_decode_agm_uncal(
    lume3dof_hid_decoder *dec,
    const uint8_t *packet,
    size_t len,
    uint64_t recv_ns,
    lume3dof_hid_sample *out);
LUME3DOF_API double lume3dof_hid_tick_rate_hz(const lume3dof_hid_decoder *dec);
/* Current nominal sample rate estimate; valid for both Report 2 and Report 7. */
LUME3DOF_API double lume3dof_hid_sample_rate_hz(const lume3dof_hid_decoder *dec);

/* For a single ReadFile result from a verified Windows IMU collection.
 * Some drivers return the descriptor's maximum length with nonzero bytes
 * after a shorter logical report. Check the expected ID, physical length and
 * checksum before trimming. Never use on captures from an unknown transport,
 * concatenated data, or with an unverified report type. Zero means rejected.
 * Always pass the resulting prefix to the corresponding normal decoder. */
LUME3DOF_API size_t lume3dof_hid_windows_payload_length(
    const uint8_t *packet, size_t bytes_read, size_t input_report_length, uint8_t expected_id);

/* Firmware pose (Report 3), big-endian Q30 wxyz, normalized after checking
 * squared norm and checksum. No raw-bias or absolute-heading guarantee.
 * This report has no confirmed sample counter. Supply monotonic host time,
 * monitor stuck payloads separately and never mix it into the gyro filter. */
LUME3DOF_API int lume3dof_hid_decode_quaternion(
    const uint8_t *packet, size_t len, uint64_t recv_ns, lume3dof_pose *out);

/* Monotonic timestamp arbiter between an external USB HID IMU and an internal fallback IMU.
 * Preserves queued burst lag (>= 1 ms) so burst drains do not collapse sample dt. */
LUME3DOF_API void lume3dof_arbiter_init(
    lume3dof_arbiter *arb,
    uint64_t external_timeout_ns,
    uint64_t max_skew_ns);
LUME3DOF_API void lume3dof_arbiter_reset(lume3dof_arbiter *arb, uint64_t initial_ns);
LUME3DOF_API int lume3dof_arbiter_is_external_active(const lume3dof_arbiter *arb, uint64_t now_ns);
LUME3DOF_API int lume3dof_arbiter_accept_external(
    lume3dof_arbiter *arb,
    const lume3dof_sample *sample,
    uint64_t recv_ns,
    uint64_t now_ns,
    uint64_t *out_ts_ns);
LUME3DOF_API int lume3dof_arbiter_accept_internal(
    lume3dof_arbiter *arb,
    const lume3dof_sample *sample,
    uint64_t now_ns,
    uint64_t *out_ts_ns);

#ifdef __cplusplus
}
#endif
#endif
