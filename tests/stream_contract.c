/* SPDX-License-Identifier: MIT */
#include "lume3dof.h"
#include "lume3dof_hid.h"
#include "lume3dof_wear.h"
#include "lume3dof_tracker.h"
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
    CHECK(lume3dof_hid_windows_payload_length(p,50,50,7)==46);
    CHECK(!lume3dof_hid_windows_payload_length(p,50,64,7));
    CHECK(!lume3dof_hid_windows_payload_length(p,49,50,7));
    CHECK(!lume3dof_hid_windows_payload_length(p,50,50,3));
    p[45] ^= 1;
    CHECK(!lume3dof_hid_windows_payload_length(p,50,50,7));
    p[45] ^= 1;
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

static void turn(uint8_t b[64], unsigned i, float z) {
    uint32_t word;
    sample(b,7,i,0,1);
    memcpy(&word,&z,sizeof(word));
    le32(b+29,word);
    b[45] = lume3dof_hid_checksum8(b,45);
}

static int tracking_test(void) {
    CHECK(!lume3dof_tracker_create(-1));
    CHECK(lume3dof_tracking_size()==sizeof(lume3dof_tracking));
    lume3dof_tracker *t = lume3dof_tracker_create(7);
    CHECK(t);
    double bias[3] = {.0,.0,NAN};
    CHECK(lume3dof_tracker_seed(t,bias,NULL,1)==LUME3DOF_BAD_INPUT);
    bias[2] = .1;
    CHECK(!lume3dof_tracker_seed(t,bias,NULL,0));
    CHECK(lume3dof_tracker_seed(t,bias,NULL,1)==LUME3DOF_BAD_INPUT);
    lume3dof_tracking v;
    uint8_t b[64];
    uint64_t h=1;
    unsigned i=0, learned=0;
    lume3dof_tracker_set_hold(t,1);
    lume3dof_tracker_request_rest(t,1);
    for (; i<2000; ++i, h+=2000000) {
        turn(b,i,.23f);
        CHECK(!lume3dof_tracker_push(t,b,50,h,&v));
        if (v.flags & LUME3DOF_TRACK_LEARNED) learned++;
        if (i<1500) CHECK(fabs(v.bias_dps[2]-.1)<1e-6 && !(v.flags & LUME3DOF_TRACK_TRUSTED));
    }
    CHECK(learned==1 && fabs(v.bias_dps[2]-.23)<1e-6 && (v.flags & LUME3DOF_TRACK_HELD));
    const double fixed = v.yaw;
    for (;i<12000;++i,h+=2000000) {
        turn(b,i, .23f+.001f*(i-2000)/500.f);
        CHECK(!lume3dof_tracker_push(t,b,46,h,&v));
    }
    CHECK(fabs(v.yaw-fixed)<1e-6 && fabs(v.wxyz[3])>.001);
    for (;i<16000;++i,h+=2000000) {
        turn(b,i,.30f);
        CHECK(!lume3dof_tracker_push(t,b,46,h,&v));
    }
    /* A deliberate slow turn must release the hold without jumping by the
     * accumulated drift. Locked biases are never rewritten through this path. */
    CHECK(v.yaw-fixed>.48 && v.yaw-fixed<.57 && fabs(v.bias_dps[2]-.23)<1e-6);
    lume3dof_tracker_request_rest(t,1);
    turn(b,i++,3.f);
    CHECK(!lume3dof_tracker_push(t,b,46,h+=2000000,&v));
    turn(b,i++,7.f);
    CHECK(!lume3dof_tracker_push(t,b,46,h+=2000000,&v));
    CHECK((v.flags & LUME3DOF_TRACK_REJECTED) && fabs(v.bias_dps[2]-.23)<1e-6);
    lume3dof_tracker_request_rest(t,1);
    b[45]^=1;
    CHECK(lume3dof_tracker_push(t,b,46,h,&v)==LUME3DOF_BAD_INPUT);
    CHECK(v.flags & LUME3DOF_TRACK_REJECTED);
    b[45]^=1;
    CHECK(lume3dof_tracker_push(t,b,46,h,&v)==LUME3DOF_BAD_INPUT);
    CHECK(v.flags & LUME3DOF_TRACK_DUPLICATE);
    turn(b,i++,.23f);
    CHECK(!lume3dof_tracker_push(t,b,46,h+=50000000,&v));
    CHECK(!(v.flags & LUME3DOF_TRACK_RESTARTED));
    turn(b,i++,.23f);
    CHECK(!lume3dof_tracker_push(t,b,46,h+=50000001,&v));
    CHECK((v.flags & LUME3DOF_TRACK_RESTARTED) && (v.flags & LUME3DOF_TRACK_TRUSTED));
    CHECK(!v.time_ns && fabs(v.bias_dps[2]-.23)<1e-6);
    lume3dof_tracker_destroy(t);
    t=lume3dof_tracker_create(3);
    CHECK(t && lume3dof_tracker_seed(t,bias,NULL,1)==LUME3DOF_BAD_INPUT);
    memset(b,0,sizeof(b)); b[0]=3; b[4]=64; b[25]=67;
    for (int j=0;j<150;++j) {
        int r=lume3dof_tracker_push(t,b,50,h+=2000000,&v);
        if (j<=50) CHECK(!r);
        else CHECK(r==LUME3DOF_BAD_TIME && (v.flags & LUME3DOF_TRACK_STALE));
    }
    b[19]++; b[25]++;
    CHECK(!lume3dof_tracker_push(t,b,50,h+=2000000,&v) && (v.flags & LUME3DOF_TRACK_RESTARTED));
    lume3dof_tracker_destroy(t);
    t=lume3dof_tracker_create(2);
    CHECK(t && lume3dof_tracker_seed(t,bias,NULL,1)==LUME3DOF_BAD_INPUT);
    for (i=0;i<6;i++) {
        sample(b,2,i,2000*i,1);
        int r=lume3dof_tracker_push(t,b,50,h+=2000000,&v);
        CHECK(i<2 ? r==LUME3DOF_NOT_READY : r==0);
    }
    turn(b,2,.3f);
    CHECK(lume3dof_tracker_push(t,b,46,h,&v)==LUME3DOF_BAD_INPUT);
    lume3dof_tracker_destroy(t);
    puts("PASS explicit rest transaction, visible hold, slow release, gap and stale handling");
    return 0;
}

static int trim_test(void) {
    lume3dof_tracker *t = lume3dof_tracker_create(7);
    CHECK(t);
    lume3dof_tracker_set_hold(t,1);
    lume3dof_tracker_set_stationary_trim(t,1);
    lume3dof_tracker_request_rest(t,1);
    uint8_t b[64];
    lume3dof_tracking v;
    uint64_t h=1;
    unsigned i=0;
    for (;i<40000;++i,h+=2000000) {
        float z = i<2000 ? .20f : .20f + (float)(i-2000) * .000002f;
        turn(b,i,z);
        CHECK(!lume3dof_tracker_push(t,b,46,h,&v));
    }
    CHECK((v.flags & LUME3DOF_TRACK_ADJUSTING) && (v.flags & LUME3DOF_TRACK_HELD));
    CHECK(fabs(v.bias_dps[2]-.2)<1e-6 && v.trim_dps[2]>.07 && v.trim_dps[2]<.08);
    CHECK(fabs(v.wxyz[3]) < .001);
    for (;i<45000;++i,h+=2000000) {
        turn(b,i,.326f);
        CHECK(!lume3dof_tracker_push(t,b,46,h,&v));
    }
    CHECK(!(v.flags & LUME3DOF_TRACK_ADJUSTING) && !(v.flags & LUME3DOF_TRACK_HELD));
    CHECK(v.yaw>.46 && v.yaw<.53 && v.trim_dps[2]<.08);
    const double frozen=v.trim_dps[2];
    for (;i<60000;++i,h+=2000000) {
        turn(b,i,.28f);
        CHECK(!lume3dof_tracker_push(t,b,46,h,&v));
        CHECK(v.trim_dps[2] == frozen);
    }
    lume3dof_tracker_restart(t);
    turn(b,i,.2f);
    CHECK(!lume3dof_tracker_push(t,b,46,h,&v) && !v.trim_dps[2]);
    CHECK((v.flags & LUME3DOF_TRACK_TRUSTED) && !(v.flags & LUME3DOF_TRACK_ADJUSTING));
    lume3dof_tracker_destroy(t);
    puts("PASS opt-in session trim freezes on slow deliberate yaw and resets on interruption");
    return 0;
}

static int accel_basis_test(void) {
    for (int mode=0;mode<=1;mode++) {
        lume3dof_tracker *t = lume3dof_tracker_create(7);
        const double acc[3]={0,0,.08};
        CHECK(t && lume3dof_tracker_seed(t,NULL,acc,0)==LUME3DOF_OK);
        lume3dof_tracking v;
        uint8_t b[64];
        for (unsigned i=0;i<2400;i++) {
            sample(b,7,i,0,mode ? 1.08f : 1.f);
            if (i==150) lume3dof_tracker_request_rest(t,1);
            CHECK(!lume3dof_tracker_push(t,b,50,1+2000000ull*i,&v));
        }
        CHECK(fabs(v.accel_g[2]-1.)<1e-5 && (v.flags & LUME3DOF_TRACK_TRUSTED));
        lume3dof_tracker_destroy(t);
    }
    puts("PASS firmware gravity correction chosen only when measured rest error improves");
    return 0;
}

/* Reference Q30 values generated by multiplying separate axis rotations
 * qZ(yaw) * qX(pitch) * qY(roll); no estimator or extraction code used. */
static int combined_axes_test(void) {
    const struct { int32_t q[4]; double want[3]; } cases[] = {
        { {999771804, 315226839, 221644073, 69884108}, {0, 35, 25} },
        { {970028064, -123117237, -195102086, 398427386}, {42, -20, -15} },
        { {-10311792, -108909070, 186389396, 1051766599}, {179, 20, 12} },
        { {515274689, -177423304, 301204999, -874762836}, {-119, -38, 0} },
    };
    for (size_t k = 0; k < sizeof(cases)/sizeof(cases[0]); ++k) {
        lume3dof_tracker *t = lume3dof_tracker_create(3);
        uint8_t b[26] = {3};
        for (unsigned i=0; i<4; ++i)
            for (unsigned j=0; j<4; ++j)
                b[4+4*i+j] = (uint8_t)((uint32_t)cases[k].q[i] >> (24-8*j));
        b[25] = lume3dof_hid_checksum8(b,25);
        lume3dof_tracking v;
        CHECK(t && !lume3dof_tracker_push(t,b,sizeof(b),1,&v));
        lume3dof_tracker_destroy(t);
        CHECK(fabs(v.yaw-cases[k].want[0]) < 1e-5);
        CHECK(fabs(v.pitch-cases[k].want[1]) < 1e-5);
        CHECK(fabs(v.roll-cases[k].want[2]) < 1e-5);
    }
    puts("PASS combined Z-X-Y rotations, ENU forward heading");
    return 0;
}

/* Initial heading 57 degrees, 48 degree PCB pitch, then a wearer-relative
 * yaw +21, pitch +11, and roll -17. Last orientation includes the mount. */
static int mount_test(void) {
    const int32_t qs[2][4] = { {862042222, 383805925, 208389615, 468050738}, {686602388, 501108960, 212122892, 620799770} };
    uint8_t b[26]={3};
    lume3dof_tracker *t=lume3dof_tracker_create(3);
    CHECK(t);
    lume3dof_tracker_request_center(t);
    lume3dof_tracking v;
    for (unsigned k=0; k<2; ++k) {
        for (unsigned i=0; i<4; ++i)
            for (unsigned j=0; j<4; ++j)
                b[4+4*i+j]=(uint8_t)((uint32_t)qs[k][i] >> (24-8*j));
        b[25]=lume3dof_hid_checksum8(b,25);
        CHECK(!lume3dof_tracker_push(t,b,26,1+2000000*k,&v));
        CHECK(fabs(v.wxyz[0]-qs[k][0]/1073741824.) < 1e-8);
        if (!k) {
            CHECK((v.flags & LUME3DOF_TRACK_CENTERED) && fabs(v.yaw)+fabs(v.pitch)+fabs(v.roll)<1e-6);
        } else {
            CHECK(!(v.flags & LUME3DOF_TRACK_CENTERED) && fabs(v.yaw-21.)<1e-5);
            CHECK(fabs(v.pitch-11.)<1e-5 && fabs(v.roll+17.)<1e-5);
        }
    }
    lume3dof_tracker_request_center(t);
    b[25]^=1;
    CHECK(lume3dof_tracker_push(t,b,26,4000001,&v)!=0 && !(v.flags & LUME3DOF_TRACK_CENTERED));
    b[25]^=1;
    CHECK(!lume3dof_tracker_push(t,b,26,6000001,&v));
    CHECK((v.flags & LUME3DOF_TRACK_CENTERED) && fabs(v.yaw)+fabs(v.pitch)+fabs(v.roll)<1e-6);
    CHECK(!lume3dof_tracker_push(t,b,26,60000001,&v));
    CHECK((v.flags & LUME3DOF_TRACK_CENTERED) && (v.flags & LUME3DOF_TRACK_RESTARTED));
    lume3dof_tracker_destroy(t);
    puts("PASS arbitrary initial heading, 48 degree mount, recenter on accepted pose and gap");
    return 0;
}

static void axis_sample(uint8_t b[64],unsigned i,double gx,double gy,double gz,
                        double wx,double wy,double wz) {
    sample(b,7,i,0,1);
    const float values[6]={(float)gx,(float)gy,(float)gz,(float)wx,(float)wy,(float)wz};
    for (unsigned j=0;j<6;++j) {
        uint32_t bits;
        memcpy(&bits,&values[j],sizeof(bits));
        le32(b+9+4*j,bits);
    }
    b[45]=lume3dof_hid_checksum8(b,45);
}

static int reacquire_test(void) {
    const double to_rad=.017453292519943295;
    double zero[3]={0};
    lume3dof_tracking v;
    uint8_t b[64];
    for (int scenario=0;scenario<4;++scenario) {
        lume3dof_tracker *t=lume3dof_tracker_create(7);
        CHECK(t && !lume3dof_tracker_seed(t,zero,NULL,1));
        lume3dof_tracker_set_hold(t,1);
        for (unsigned i=0;i<6000;++i) {
            double time=.002*i;
            if (!scenario) {
                /* A level sensor with transverse offset, then a deliberate turn. */
                axis_sample(b,i,0,0,1,-.060,.050,i<500 ? 8. : (i<3750 ? -.007 : .053));
            } else if (scenario==1) {
                /* Each component is below the old limit, world yaw is not. */
                double g=sqrt(1./3.), z=.045*g;
                axis_sample(b,i,g,g,g,z,z,z);
            } else {
                /* A physical slow tilt changes the gravity vector. */
                double r=.05, a=time*r*to_rad;
                if (scenario==2) axis_sample(b,i,0,sin(a),cos(a),r,0,0);
                else axis_sample(b,i,-sin(a),0,cos(a),0,r,0);
            }
            CHECK(!lume3dof_tracker_push(t,b,46,1+UINT64_C(2000000)*i,&v));
            if (i>2000 && (!scenario && i<3750)) CHECK(v.flags & LUME3DOF_TRACK_HELD);
            if (i>2000 && (scenario || i>4100)) CHECK(!(v.flags & LUME3DOF_TRACK_HELD));
            CHECK(!(v.flags & LUME3DOF_TRACK_ADJUSTING));
            for (int j=0;j<3;++j) CHECK(v.bias_dps[j]==0. && v.trim_dps[j]==0.);
        }
        if (scenario==1) CHECK(fabs(v.yaw)>.4);
        lume3dof_tracker_destroy(t);
    }
    lume3dof_tracker *t=lume3dof_tracker_create(7);
    CHECK(t && !lume3dof_tracker_seed(t,zero,NULL,1));
    lume3dof_tracker_set_hold(t,1);
    for (unsigned i=0;i<3000;++i) {
        if (i==1300) continue;
        turn(b,i,0);
        if (i==600) b[45]^=1;
        int rc=lume3dof_tracker_push(t,b,46,1+UINT64_C(2000000)*i,&v);
        if (i==600) { CHECK(rc==LUME3DOF_BAD_INPUT); continue; }
        CHECK(!rc);
        if (i==550 || i==1200 || i==2100) CHECK(v.flags & LUME3DOF_TRACK_HELD);
        if (i==650 || i==1350) CHECK(!(v.flags & LUME3DOF_TRACK_HELD));
    }
    lume3dof_tracker_destroy(t);
    puts("PASS transverse offset recovery, oblique slow yaw, slow tilts and broken evidence");
    return 0;
}

/* All generated here. No device capture, identifiers or fitted model. */
static void yaw_sample(uint8_t b[64],unsigned i,double speed,double angle,int field) {
    const double a=angle*.017453292519943295;
    axis_sample(b,i,0,0,1,0,0,speed);
    if (field) {
        float m[3]={(float)(30*cos(a)),(float)(-30*sin(a)),40.f};
        if (field==1) {
            m[0]+=(i%2) ? .02f : -.02f;
            m[2]+=(float)(.55*sin(.72*.002*i)); /* varying vertical field */
        }
        for (int k=0;k<3;++k) {
            uint32_t bits;
            memcpy(&bits,m+k,sizeof(bits)); le32(b+33+4*k,bits);
        }
        b[45]=lume3dof_hid_checksum8(b,45);
    }
}

static int yaw_guard_test(void) {
    const double speeds[]={.07,-.2,.26,.07,.07,.07,.5,.07,.07,.07,.07};
    const double zero[3]={0};
    for (unsigned j=0;j<sizeof(speeds)/sizeof(speeds[0]);++j) {
        lume3dof_tracker *t=lume3dof_tracker_create(7), *plain=lume3dof_tracker_create(7);
        CHECK(t && plain);
        CHECK(!lume3dof_tracker_seed(t,zero,NULL,j!=8));
        CHECK(!lume3dof_tracker_seed(plain,zero,NULL,j!=8));
        lume3dof_tracker_set_hold(t,j!=9);
        lume3dof_tracker_set_hold(plain,j!=9);
        lume3dof_tracker_set_yaw_guard(t,1);
        lume3dof_tracking v, ref;
        uint8_t b[64];
        unsigned corrected=0;
        for (unsigned i=0;i<8000;++i) {
            const double time=.002*i;
            const double r=j==7 ? .16+.11*sin(2*time) : speeds[j];
            /* Physical turn in a changing horizontal field, unavailable field,
             * stale field, out-of-bounds rate, variable movement and disabled paths. */
            yaw_sample(b,i,r,j==3 ? time*r : 0.,j==4 ? 0 : j==5 ? 2 : 1);
            if (j==10) {
                const double a=.1*time*.017453292519943295;
                float y=(float)sin(a), z=(float)cos(a);
                uint32_t bits;
                memcpy(&bits,&y,4); le32(b+13,bits);
                memcpy(&bits,&z,4); le32(b+17,bits);
                b[45]=lume3dof_hid_checksum8(b,45);
            }
            const uint64_t host=1+UINT64_C(2000000)*i;
            CHECK(!lume3dof_tracker_push(t,b,46,host,&v));
            CHECK(!lume3dof_tracker_push(plain,b,46,host,&ref));
            CHECK(!memcmp(v.wxyz,ref.wxyz,sizeof(v.wxyz)));
            CHECK(v.pitch==ref.pitch && v.roll==ref.roll);
            CHECK(!memcmp(v.trim_dps,ref.trim_dps,sizeof(v.trim_dps)));
            CHECK(!memcmp(v.bias_dps,ref.bias_dps,sizeof(v.bias_dps)));
            CHECK(!(ref.flags&LUME3DOF_TRACK_YAW_CORRECTED));
            const double applied=lume3dof_tracker_yaw_correction_dps(t);
            if (v.flags & LUME3DOF_TRACK_YAW_CORRECTED) {
                ++corrected;
                CHECK(j<3 && time>=5.999 && fabs(applied-r)<.00001);
                CHECK(fabs(v.yaw_rate_dps)<.00001 && !(v.flags&LUME3DOF_TRACK_HELD));
            } else CHECK(applied==0.);
        }
        if (j<3) {
            CHECK(corrected>4900 && fabs(v.yaw-6.*speeds[j])<.01);
            const double last=v.yaw;
            yaw_sample(b,8000,20.,0.,1);
            CHECK(!lume3dof_tracker_push(t,b,46,UINT64_C(16000000001),&v));
            CHECK(!(v.flags&LUME3DOF_TRACK_YAW_CORRECTED) && fabs(v.yaw-last-.04)<.0001);
            CHECK(lume3dof_tracker_yaw_correction_dps(t)==0.);
        } else CHECK(!corrected && fabs(v.yaw-ref.yaw)<1e-9);
        lume3dof_tracker_destroy(t); lume3dof_tracker_destroy(plain);
    }
    puts("PASS uniform yaw, preserved physical pose, signed correction, field veto and immediate release");
    return 0;
}

static int yaw_interruption_test(void) {
    double zero[3]={0};
    for (int j=0;j<8;++j) {
        lume3dof_tracker *t=lume3dof_tracker_create(7);
        CHECK(t && !lume3dof_tracker_seed(t,zero,NULL,1));
        lume3dof_tracker_set_hold(t,1);
        lume3dof_tracker_set_yaw_guard(t,1);
        uint8_t b[64];
        lume3dof_tracking v;
        uint64_t host=1;
        lume3dof_tracker_request_center(t);
        for (unsigned i=0;i<7100;++i,host+=2000000) {
            yaw_sample(b,i,.12,0.,1);
            if (i==3500) {
                CHECK(v.flags & LUME3DOF_TRACK_YAW_CORRECTED);
                if (j==0) b[45]^=1;
                if (j==1) host+=60000000;
                if (j==2) continue;
                if (j==3) lume3dof_tracker_request_center(t);
                if (j==4) lume3dof_tracker_request_rest(t,1);
                if (j==5) lume3dof_tracker_set_yaw_guard(t,0);
                if (j==6) lume3dof_tracker_set_hold(t,0);
                if (j==7) lume3dof_tracker_restart(t);
            }
            if (i==3501) {
                if (j==4) lume3dof_tracker_request_rest(t,0);
                if (j==5) lume3dof_tracker_set_yaw_guard(t,1);
                if (j==6) lume3dof_tracker_set_hold(t,1);
            }
            int rc=lume3dof_tracker_push(t,b,46,host,&v);
            CHECK((rc!=0)==(j==0 && i==3500));
            if (i>=3500 && i<6450) {
                CHECK(!(v.flags&LUME3DOF_TRACK_YAW_CORRECTED));
                CHECK(lume3dof_tracker_yaw_correction_dps(t)==0.);
            }
        }
        CHECK(v.flags&LUME3DOF_TRACK_YAW_CORRECTED);
        lume3dof_tracker_destroy(t);
    }
    puts("PASS yaw evidence isolation across corrupt, missing, reset, center, calibration and disabled paths");
    return 0;
}

int main(void) {
    lume3dof *f = lume3dof_create();
    if (!f) return 1;
    const int failed = stream_test() || timing_test() || quaternion_test() || combined_axes_test() || mount_test() || gate_test(f) || reacquire_test() || tracking_test() || trim_test() || accel_basis_test() || yaw_guard_test() || yaw_interruption_test();
    lume3dof_destroy(f);
    return failed;
}
