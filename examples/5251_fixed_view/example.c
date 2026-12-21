/* Offline example. No USB access, no changes to the SDK or to its defaults. */
#include "lume3dof_hid.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static double signed_le32(const uint8_t *p) {
    const uint32_t n = (uint32_t)p[0] | (uint32_t)p[1] << 8 |
                       (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    return n <= INT32_MAX ? (double)n : (double)n - 4294967296.0;
}

static void put_le32(uint8_t *p, uint32_t n) {
    for (int i = 0; i < 4; ++i) p[i] = (uint8_t)(n >> (8 * i));
}

static void put_float(uint8_t *p, float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    put_le32(p, bits);
}

/* Empirical 1.06.512 mounting transform. Inputs are raw counts. */
static double read_axes(const uint8_t *p, double v[3]) {
    const double x = signed_le32(p), y = signed_le32(p + 4), z = signed_le32(p + 8);
    const double c = 0.9659258262890683, s = 0.25881904510252074;
    v[0] = y;
    v[1] = c * x - s * z;
    v[2] = -s * x - c * z;
    return sqrt(x*x + y*y + z*z);
}

/* Profiles must be paired with a verified device identity by the caller.
 * Never guess a mode from zero padding or by trying both checksums. */
static size_t wire_length(const char *firmware) {
    if (!firmware) return 0;
    if (strcmp(firmware, "1.06.512") == 0) return 45;
    if (strcmp(firmware, "1.05.801") == 0 || strcmp(firmware, "1.05.731") == 0) return 46;
    return 0;
}

/* Call only with the exact, independently read firmware.
 * Use a new decoder per device/session. coarse_dps is a validated still-window
 * mean in the transformed frame. Residual bias is left for fusion. */
static int decode_5251(lume3dof_hid_decoder *decoder, const char *firmware,
                       const uint8_t *p, size_t n, uint64_t ns,
                       const double coarse_dps[3], lume3dof_hid_sample *sample) {
    const size_t wire = wire_length(firmware);
    if (!wire || n != wire || !p || !decoder || !sample || ns == 0) return 0;
    if (wire == 46) return lume3dof_hid_decode_agm_uncal(decoder, p, n, ns, sample);

    if (p[0] != 7 || p[11] != 7 || p[44] != lume3dof_hid_checksum8(p, 44) ||
        !coarse_dps) return 0;
    const double bias = hypot(hypot(coarse_dps[0], coarse_dps[1]), coarse_dps[2]);
    if (!isfinite(bias) || bias > 7.0) return 0;
    double a[3], g[3];
    const double an = read_axes(p + 14, a), gn = read_axes(p + 26, g);
    if (an < 100 || an > 600000 || gn >= 600000) return 0;

    /* Internal decoder input only. Keep the sequence, never invent magnetic
     * or device clock measurements. Use the monotonic host time. */
    uint8_t r7[46] = {7, p[1]};
    for (int i = 0; i < 3; ++i) {
        put_float(r7 + 9 + 4*i, (float)(a[i] / 32768.0));
        put_float(r7 + 21 + 4*i, (float)(g[i] / 261.5 - coarse_dps[i]));
    }
    r7[45] = lume3dof_hid_checksum8(r7, 45);
    return lume3dof_hid_decode_agm_uncal(decoder, r7, sizeof r7, ns, sample);
}

/* capacity is the verified HID InputReportByteLength, never the size
 * of an arbitrary caller allocation. For logs use decode_5251 directly. */
static int decode_windows_5251(lume3dof_hid_decoder *decoder, const char *firmware,
                               const uint8_t *p, size_t n, size_t capacity, uint64_t ns,
                               const double coarse_dps[3], lume3dof_hid_sample *sample) {
    const size_t wire = wire_length(firmware);
    if (!wire || (capacity != wire && capacity != 50 && capacity != 64) ||
        (n != wire && n != capacity)) return 0;
    return decode_5251(decoder, firmware, p, wire, ns, coarse_dps, sample);
}

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "Failed at line %d\n", __LINE__); return 1; } } while (0)

int main(void) {
    lume3dof_hid_decoder dec;
    lume3dof_hid_sample out;
    lume3dof_hid_decoder_init(&dec);
    const double bias[3] = {0.5, 0, 0};
    const double rad = 0.017453292519943295;
    const uint64_t t = 1000000000;
    uint8_t a[45] = {7, 255, [11] = 7};
    put_le32(a + 22, (uint32_t)-32768);
    put_le32(a + 30, 523);
    a[44] = lume3dof_hid_checksum8(a, 44);
    CHECK(!decode_5251(&dec, "unknown", a, 45, t, bias, &out));
    CHECK(!decode_5251(&dec, "1.05.801", a, 45, t, bias, &out));
    CHECK(!decode_5251(&dec, "1.06.512", a, 44, t, bias, &out));
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t, NULL, &out));
    const double invalid_bias[3] = {NAN, 0, 0};
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t, invalid_bias, &out));
    const double excessive_bias[3] = {5, 5, 0};
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t, excessive_bias, &out));
    a[44] ^= 1;
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t, bias, &out));
    a[0] = 2;
    a[44] = lume3dof_hid_checksum8(a, 44);
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t, bias, &out));
    a[0] = 7;
    a[11] = 6;
    a[44] = lume3dof_hid_checksum8(a, 44);
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t, bias, &out));
    a[11] = 7;
    a[44] = lume3dof_hid_checksum8(a, 44);
    CHECK(decode_5251(&dec, "1.06.512", a, 45, t, bias, &out));
    CHECK(out.raw_counter == 255 && fabs(out.sample.gyro[0] - 1.5 * rad) < 1e-7);
    CHECK(fabs(out.sample.accel[1] - 9.80665 * sin(15 * rad)) < 1e-6);
    CHECK(fabs(out.sample.accel[2] - 9.80665 * cos(15 * rad)) < 1e-6);
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t + 1000000, bias, &out));
    a[1] = 0;
    a[44] = lume3dof_hid_checksum8(a, 44);
    CHECK(decode_5251(&dec, "1.06.512", a, 45, t + 2000000, bias, &out));
    CHECK(out.raw_counter == 0);
    a[1] = 1;
    put_le32(a + 22, 0);
    a[44] = lume3dof_hid_checksum8(a, 44);
    CHECK(!decode_5251(&dec, "1.06.512", a, 45, t + 4000000, bias, &out));

    lume3dof_hid_decoder_init(&dec);
    uint8_t b[46] = {7, 12};
    put_float(b + 17, 1.0f);
    put_float(b + 29, -10.0f);
    b[45] = lume3dof_hid_checksum8(b, 45);
    CHECK(!decode_5251(&dec, "1.06.512", b, 46, t, bias, &out));
    CHECK(decode_5251(&dec, "1.05.801", b, 46, t, NULL, &out));
    CHECK(out.raw_counter == 12 && fabs(out.sample.gyro[2] + 10 * rad) < 1e-7);
    b[1]++;
    CHECK(!decode_5251(&dec, "1.05.801", b, 46, t + 2000000, NULL, &out));

    /* Keep both known floating profiles. Do not switch PGlass2P to raw. */
    lume3dof_hid_decoder_init(&dec);
    b[45] = lume3dof_hid_checksum8(b, 45);
    CHECK(decode_5251(&dec, "1.05.731", b, 46, t, NULL, &out));
    CHECK(!decode_5251(&dec, "1.06.514", a, 45, t, bias, &out));
    CHECK(!decode_5251(&dec, "1.06.514", b, 46, t, bias, &out));

    /* Only a trusted Windows HID read provides the buffer capacity.
     * The tail may contain padding unrelated to the transmitted sample. */
    for (size_t cap = 50; cap <= 64; cap += 14) {
        uint8_t padded[64];
        memset(padded, 0xAA, sizeof padded);
        put_le32(a + 22, (uint32_t)-32768);
        a[44] = lume3dof_hid_checksum8(a, 44);
        memcpy(padded, a, 45);
        lume3dof_hid_decoder_init(&dec);
        CHECK(!decode_windows_5251(&dec, "1.06.512", padded, cap-1, cap, t, bias, &out));
        CHECK(!decode_windows_5251(&dec, "1.06.512", padded, 46, cap, t, bias, &out));
        CHECK(!decode_windows_5251(&dec, "1.06.514", padded, cap, cap, t, bias, &out));
        CHECK(decode_windows_5251(&dec, "1.06.512", padded, cap, cap, t, bias, &out));
        CHECK(fabs(out.sample.gyro[0] - 1.5 * rad) < 1e-7);
        padded[44] ^= 1;
        lume3dof_hid_decoder_init(&dec);
        CHECK(!decode_windows_5251(&dec, "1.06.512", padded, cap, cap, t, bias, &out));
        memcpy(padded, b, 46);
        CHECK(decode_windows_5251(&dec, "1.05.731", padded, cap, cap, t, NULL, &out));
        CHECK(fabs(out.sample.gyro[2] + 10 * rad) < 1e-7);
        lume3dof_hid_decoder_init(&dec);
        CHECK(!decode_windows_5251(&dec, "1.05.801", padded, 45, cap, t, NULL, &out));
        CHECK(!decode_windows_5251(&dec, "1.05.801", padded, cap, 48, t, NULL, &out));
        CHECK(decode_windows_5251(&dec, "1.05.801", padded, cap, cap, t, NULL, &out));
    }
    puts("PASS: experimental Report 7 conversion and transport boundaries (synthetic)");
    return 0;
}
