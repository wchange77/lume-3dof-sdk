/* SPDX-License-Identifier: MIT */
#define LUME3DOF_BUILD
#include "lume3dof_tracker.h"
#include "lume3dof_wear.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "lume3dof_yaw_guard.h"

static const double rad = 0.017453292519943295;
static const double gravity = 9.80665;

typedef struct {
    uint64_t start, host_start;
    double mean[3], first[3], acc[3], m2[3], pose[3];
    unsigned count;
} rest_window;

typedef struct {
    int ready, held;
    double visible[3], previous[3], origin[3], gravity[3];
    double integral[3], reference[3], fast[3];
    double duration, quiet;
    double accel_integral[3], quiet_up[3];
    int have_up, extended_wait;
} presentation;

struct lume3dof_tracker {
    lume3dof *fusion, *candidate;
    lume3dof_hid_decoder decoder;
    lume3dof_wear wear;
    int mode, report, trusted, requested, hold, started, received, seeded, stale;
    int trim_enabled, adjusting;
    int use_center, center_pending;
    double left[4], right[4], forward[3];
    double bias[3], accel[3], trim[3];
    double raw_error, corrected_error;
    unsigned accel_votes;
    int evaluate_accel, apply_accel;
    uint64_t host_time, sensor_time, last_change;
    uint8_t last_q[16];
    rest_window rest;
    presentation display;
    int yaw_guard_enabled;
    yaw_guard guard;
};

static int learns(const lume3dof_tracker *t) {
    return t->mode == LUME3DOF_TRACK_RAW7 || t->mode == LUME3DOF_TRACK_UNCORRECTED2;
}

size_t lume3dof_tracking_size(void) { return sizeof(lume3dof_tracking); }

void lume3dof_tracker_request_rest(lume3dof_tracker *t, int enabled) {
    if (!t) return;
    yaw_guard_clear(&t->guard);
    t->requested = !!enabled;
    memset(&t->rest, 0, sizeof(t->rest));
    lume3dof_reset(t->candidate);
}

void lume3dof_tracker_restart(lume3dof_tracker *t) {
    if (!t) return;
    t->started = t->received = t->stale = t->adjusting = 0;
    t->center_pending = t->use_center;
    t->forward[0] = t->forward[2] = 0.; t->forward[1] = 1.;
    memset(t->trim,0,sizeof(t->trim));
    t->host_time = t->sensor_time = t->last_change = 0;
    lume3dof_restart(t->fusion);
    lume3dof_tracker_request_rest(t, 0);
    lume3dof_hid_decoder_init(&t->decoder);
    lume3dof_wear_init(&t->wear, NULL);
    lume3dof_wear_set_phase(&t->wear, LUME3DOF_WEAR_MOVING);
    memset(&t->display, 0, sizeof(t->display));
}

lume3dof_tracker *lume3dof_tracker_create(int mode) {
    if (mode != LUME3DOF_TRACK_RAW7 && mode != LUME3DOF_TRACK_CAL2 &&
        mode != LUME3DOF_TRACK_POSE3 && mode != LUME3DOF_TRACK_UNCORRECTED2) return NULL;
    lume3dof_tracker *t = calloc(1, sizeof(*t));
    if (!t) return NULL;
    t->mode = mode;
    t->report = mode == LUME3DOF_TRACK_UNCORRECTED2 ? 2 : mode;
    t->fusion = lume3dof_create();
    t->candidate = lume3dof_create();
    if (!t->fusion || !t->candidate) { lume3dof_tracker_destroy(t); return NULL; }
    lume3dof_set_learning(t->fusion, 0);
    lume3dof_tracker_restart(t);
    return t;
}

void lume3dof_tracker_destroy(lume3dof_tracker *t) {
    if (!t) return;
    lume3dof_destroy(t->candidate);
    lume3dof_destroy(t->fusion);
    free(t);
}

int lume3dof_tracker_seed(lume3dof_tracker *t, const double gyro[3],
                          const double accel[3], int trusted) {
    if (!t || !learns(t) || t->received || t->seeded || t->requested ||
        (trusted && !gyro) || (accel && t->report != 7)) return LUME3DOF_BAD_INPUT;
    double v[3];
    for (int i = 0; i < 3; ++i) {
        if (accel && (!isfinite(accel[i]) || fabs(accel[i]) >= 0.3)) return LUME3DOF_BAD_INPUT;
        v[i] = gyro ? gyro[i] * rad : 0.;
    }
    if (lume3dof_set_bias(t->fusion, v, trusted) != LUME3DOF_OK) return LUME3DOF_BAD_INPUT;
    memcpy(t->bias, v, sizeof(v));
    if (accel) {
        memcpy(t->accel, accel, sizeof(t->accel));
        t->evaluate_accel = 1;
    }
    t->trusted = !!trusted;
    t->seeded = 1;
    return LUME3DOF_OK;
}

void lume3dof_tracker_request_center(lume3dof_tracker *t) {
    if (t) t->use_center = t->center_pending = 1;
}

void lume3dof_tracker_set_hold(lume3dof_tracker *t, int enabled) {
    if (!t) return;
    t->hold = !!enabled;
    if (!enabled) t->adjusting = 0;
    if (!enabled) yaw_guard_clear(&t->guard);
}

void lume3dof_tracker_set_yaw_guard(lume3dof_tracker *t, int enabled) {
    if (!t || t->yaw_guard_enabled==!!enabled) return;
    yaw_guard_clear(&t->guard);
    t->yaw_guard_enabled=!!enabled;
}

double lume3dof_tracker_yaw_correction_dps(const lume3dof_tracker *t) {
    return t ? t->guard.correction : 0.;
}

void lume3dof_tracker_set_stationary_trim(lume3dof_tracker *t, int enabled) {
    if (!t) return;
    t->trim_enabled = !!enabled;
    if (!enabled) {
        t->adjusting = 0;
        memset(t->trim,0,sizeof(t->trim));
    }
}

static double wrap(double a) {
    while (a > 180.) a -= 360.;
    while (a < -180.) a += 360.;
    return a;
}

static void angles(const double q[4], double a[3]) {
    const double w=q[0], x=q[1], y=q[2], z=q[3];
    /* ENU forward is +Y. Projecting +X instead would couple pitch and
     * roll into heading (e.g. a spurious 14.97 degrees for 0/35/25). */
    a[0] = atan2(2.*(w*z - x*y), 1. - 2.*(x*x + z*z)) / rad;
    a[1] = asin(fmax(-1., fmin(1., 2.*(y*z + w*x)))) / rad;
    a[2] = atan2(2.*(w*y - x*z), 1. - 2.*(x*x + y*y)) / rad;
}

static void multiply(const double a[4], const double b[4], double dst[4]) {
    dst[0] = a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    dst[1] = a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    dst[2] = a[0]*b[2]+a[2]*b[0]+a[3]*b[1]-a[1]*b[3];
    dst[3] = a[0]*b[3]+a[3]*b[0]+a[1]*b[2]-a[2]*b[1];
}

/* Capture a level reference using the horizontal ear-to-ear axis. If B is
 * that heading, display = inverse(B) * Q * inverse(Q0) * B. World +Z thus
 * remains vertical even when the PCB is pitched. */
static void center(lume3dof_tracker *t, const double q[4]) {
    const double w=q[0], x=q[1], y=q[2], z=q[3];
    double hx=1.-2.*(y*y+z*z), hy=2.*(w*z+x*y);
    if (hx*hx+hy*hy<1e-8) { hx=1.-2.*(x*x+z*z); hy=2.*(w*z-x*y); }
    const double h=.5*atan2(hy,hx);
    const double b[4]={cos(h),0.,0.,sin(h)}, inv[4]={w,-x,-y,-z};
    t->left[0]=b[0]; t->left[3]=-b[3];
    multiply(inv,b,t->right);
    const double *r=t->right;
    t->forward[0]=2.*(r[1]*r[2]-r[0]*r[3]);
    t->forward[1]=1.-2.*(r[1]*r[1]+r[3]*r[3]);
    t->forward[2]=2.*(r[2]*r[3]+r[0]*r[1]);
    /* Rebase only presentation. An in-flight rest window and the continuous
     * stationary guard must survive a user pressing recenter. */
    memset(t->display.previous,0,sizeof(t->display.previous));
    memset(t->display.origin,0,sizeof(t->display.origin));
    memset(t->display.visible,0,sizeof(t->display.visible));
    t->center_pending=0;
}

static void break_rest_evidence(lume3dof_tracker *t) {
    yaw_guard_clear(&t->guard);
    t->adjusting = 0;
    t->display.held = 0;
    t->display.have_up = t->display.extended_wait = 0;
    t->display.quiet = t->display.duration = 0.;
}

static void reject(lume3dof_tracker *t, lume3dof_tracking *o) {
    break_rest_evidence(t);
    if (!t->requested) return;
    lume3dof_tracker_request_rest(t, 0);
    o->flags |= LUME3DOF_TRACK_REJECTED;
}

/* A request is transactional. A separate candidate and a full 3 s window
 * must agree. The live integrator never learns opportunistically. */
static void assess(lume3dof_tracker *t, const lume3dof_sample *s, uint64_t host,
                   const double a[3], lume3dof_tracking *o) {
    rest_window *r = &t->rest;
    if (!t->requested) return;
    if (!r->count) {
        r->start = s->time_ns; r->host_start = host;
        memcpy(r->pose, a, sizeof(r->pose));
        memcpy(r->acc, o->accel_g, sizeof(r->acc));
    }
    const double age = (double)(s->time_ns - r->start) * 1e-9;
    ++r->count;
    double g2 = 0.;
    for (int i=0; i<3; ++i) {
        const double x = o->gyro_dps[i];
        const double d = x - r->mean[i];
        r->mean[i] += d / r->count;
        r->m2[i] += d * (x - r->mean[i]);
        if (age < 1.) r->first[i] = r->mean[i];
        const double acc = o->accel_g[i];
        g2 += acc * acc;
        if (t->report == 3 && fabs(wrap(a[i]-r->pose[i])) > .09) {
            /* Firmware pose can converge slowly after power-up. No host gyro
             * is available to learn. Require an entire stable window, still
             * bounded by the host request deadline. */
            if (fabs(wrap(a[i]-r->pose[i])) > .5) reject(t,o);
            else { memset(r,0,sizeof(*r)); o->flags |= LUME3DOF_TRACK_SETTLING; }
            return;
        }
        if (
            (t->report != 3 && (fabs(acc-r->acc[i]) > .05 || fabs(x) > 4. ||
                (r->count > 15 && fabs(d) > .95)))) {
            reject(t, o); return;
        }
    }
    if (t->report != 3 && fabs(sqrt(g2) - 1.) > .05) { reject(t,o); return; }
    lume3dof_pose pose = {0};
    if (learns(t) && lume3dof_update(t->candidate,s,&pose) != LUME3DOF_OK) {
        reject(t,o); return;
    }
    if (age > 8. || host-r->host_start > UINT64_C(8000000000)) { reject(t,o); return; }
    if (age < 3. || host-r->host_start < UINT64_C(2900000000)) return;
    if (r->count < age*350.) { reject(t,o); return; }
    double locked[3], v[3];
    if (learns(t) && (!(pose.flags & LUME3DOF_REST) ||
        lume3dof_bias(t->candidate,locked) != LUME3DOF_OK)) return;
    for (int i=0; i<3; ++i) {
        const double mean = r->mean[i];
        if (r->m2[i] / r->count > .25*.25 || fabs(mean - r->first[i]) > .055 ||
            (learns(t) && (fabs(mean - locked[i]/rad) > .05 ||
              (t->trusted && fabs(mean - t->bias[i]/rad) > .65))) ||
            (!learns(t) && fabs(mean) > .15)) { reject(t,o); return; }
        v[i] = mean * rad;
    }
    if (learns(t)) {
        if (lume3dof_set_bias(t->fusion,v,1) != LUME3DOF_OK) { reject(t,o); return; }
        memcpy(t->bias,v,sizeof(v));
        if (!t->trusted) {
            /* Discard tilt and yaw accumulated with a provisional offset.
             * Establish the new gravity frame on the same stationary sample. */
            lume3dof_restart(t->fusion);
            memset(&t->display,0,sizeof(t->display));
        }
        t->trusted = 1;
        memset(t->trim,0,sizeof(t->trim));
        memset(o->trim_dps,0,sizeof(o->trim_dps));
        t->adjusting = t->hold && t->trim_enabled;
        o->flags |= LUME3DOF_TRACK_LEARNED;
    } else o->flags |= LUME3DOF_TRACK_VERIFIED;
    lume3dof_tracker_request_rest(t,0);
}

/* Compare the mean angular rate with gravity, independently of the sensor's
 * mounting rotation. A small constant cross-axis offset cannot be yaw, but
 * can still be a deliberate tilt. Require a longer, stable gravity direction
 * before allowing that exception. No change to the calibration or trim. */
static int steady_gravity(presentation *p, const double average[3]) {
    double g2=0., rate2=0., up[3], vertical=0., tilt2=0.;
    for (int i=0;i<3;++i) {
        up[i]=p->accel_integral[i]/p->duration;
        g2+=up[i]*up[i];
    }
    if (!(g2>.95*.95 && g2<1.05*1.05)) return 0;
    const double norm=sqrt(g2);
    for (int i=0;i<3;++i) {
        const double rate=average[i]-p->reference[i];
        up[i]/=norm;
        vertical+=rate*up[i];
        rate2+=rate*rate;
        const double delta=up[i]-p->quiet_up[i];
        tilt2+=delta*delta;
    }
    if (fabs(vertical)>.032 || rate2>.10*.10) return 0;
    if (!p->have_up) {
        memcpy(p->quiet_up,up,sizeof(up));
        p->have_up=1;
    } else if (tilt2>(.050*rad)*(.050*rad)) return 0;
    if (rate2>.032*.032) p->extended_wait=1;
    return 1;
}

/* Display-only rest lock. A bounded reference follows slow thermal change
 * while held. It never changes gyro bias, pose, or the estimator. Incremental
 * output avoids applying accumulated idle drift as a jump on release. */
static void present(lume3dof_tracker *t, const double a[3], double dt,
                    lume3dof_tracking *o) {
    presentation *p = &t->display;
    if (!p->ready) {
        memcpy(p->visible,a,sizeof(p->visible));
        memcpy(p->previous,a,sizeof(p->previous));
        memcpy(p->origin,a,sizeof(p->origin));
        memcpy(p->gravity,o->accel_g,sizeof(p->gravity));
        p->ready = 1;
    }
    const int pose = t->report == 3;
    const int enabled = t->hold && (!learns(t) || t->trusted);
    const int learned = !!(o->flags & LUME3DOF_TRACK_LEARNED);
    int motion = !enabled;
    if (learned) {
        memset(p->fast,0,sizeof(p->fast));
        memset(p->reference,0,sizeof(p->reference));
        memcpy(p->gravity,o->accel_g,sizeof(p->gravity));
        p->duration = 0.; p->quiet = 0.; p->held = enabled; p->have_up = p->extended_wait = 0;
    }
    p->duration += dt;
    double average[3] = {0};
    for (int i=0; i<3; ++i) {
        const double x = o->gyro_dps[i] - o->bias_dps[i];
        if (p->duration == dt) p->integral[i] = p->accel_integral[i] = 0.;
        p->accel_integral[i] += o->accel_g[i] * dt;
        p->integral[i] += x * dt;
        p->fast[i] += (x-p->fast[i]) * -expm1(-dt/.035);
        if (pose) {
            if (fabs(wrap(a[i]-p->origin[i])) > .031 ||
                fabs(wrap(a[i]-p->previous[i])) > .012) motion = 1;
        } else if (fabs(x-p->reference[i]) > 1.2 ||
                   fabs(p->fast[i]-p->reference[i]) > .20 ||
                   fabs(o->accel_g[i]-p->gravity[i]) > .060) motion = 1;
        if (p->duration >= .5) {
            average[i] = p->integral[i] / p->duration;
            if (pose && fabs(wrap(a[i]-p->origin[i])) > .018) motion = 1;
        }
    }
    if (!motion && !pose && p->duration >= .5 && !steady_gravity(p,average)) motion = 1;
    if (motion) {
        p->have_up = p->extended_wait = 0;
        t->adjusting = 0;
        p->held = 0; p->quiet = 0.;
    } else if (p->duration >= .5) {
        p->quiet += p->duration;
        if (p->quiet >= (p->extended_wait ? 2. : 1.)) p->held = 1;
        if (p->held && !pose) {
            for (int i=0; i<3; ++i) {
                const double step = fmin(.004*p->duration, .0015);
                const double d = average[i] - p->reference[i];
                p->reference[i] = fmax(-.35, fmin(.35,
                    p->reference[i] + fmax(-step,fmin(step,d))));
                if (t->adjusting) {
                    /* Only until the first release following explicit placement.
                     * Keep the committed calibration and the temporary correction
                     * separately observable. Apply this sample's decision from
                     * the next interval, never retrospectively. */
                    t->trim[i] = p->reference[i] * rad;
                }
            }
        }
    }
    if (motion || p->duration >= .5) {
        p->duration = 0.;
        memcpy(p->origin,a,sizeof(p->origin));
        memcpy(p->gravity,o->accel_g,sizeof(p->gravity));
    }
    for (int i=0; i<3; ++i) {
        if (!p->held) p->visible[i] = wrap(p->visible[i] + wrap(a[i]-p->previous[i]));
        p->previous[i] = a[i];
    }
    if (t->adjusting) o->flags |= LUME3DOF_TRACK_ADJUSTING;
    if (p->held) { o->flags |= LUME3DOF_TRACK_HELD; o->yaw_rate_dps = 0.; }
    o->yaw = p->visible[0]; o->pitch = p->visible[1]; o->roll = p->visible[2];
}

static int decode(lume3dof_tracker *t, const uint8_t *b, size_t n, uint64_t host,
                  lume3dof_hid_sample *input, lume3dof_pose *pose, lume3dof_tracking *o) {
    if (t->report == 3) {
        if (!lume3dof_hid_decode_quaternion(b,n,host,pose)) return LUME3DOF_BAD_INPUT;
        if (t->started && !memcmp(t->last_q,b+4,16)) {
            if (host - t->last_change > UINT64_C(100000000)) {
                t->stale = 1;
                o->flags |= LUME3DOF_TRACK_STALE;
                return LUME3DOF_BAD_TIME;
            }
        } else {
            t->last_change = host;
            memcpy(t->last_q,b+4,16);
        }
        input->sample.time_ns = host;
        return LUME3DOF_OK;
    }
    const int prev = t->decoder.prev_counter;
    const int ready = t->decoder.has_prev_ts;
    int ok = t->report == 7
        ? lume3dof_hid_decode_agm_uncal(&t->decoder,b,n,host,input)
        : lume3dof_hid_decode(&t->decoder,b,n,host,input);
    if (!ok) {
        if (t->report == 2 && !ready && t->decoder.has_pending_ambiguous_ts) {
            o->flags |= LUME3DOF_TRACK_PENDING;
            return LUME3DOF_NOT_READY;
        }
        if (ready && ((t->report==7 && n>=46 && b[1]==prev &&
                       b[45]==lume3dof_hid_checksum8(b,45)) ||
                      (t->report==2 && n>=50 && b[49]==lume3dof_hid_checksum8(b,49) &&
                       (t->decoder.byte_order == LUME3DOF_ENDIAN_BIG ?
                         b[3]*256+b[4] : b[4]*256+b[3])==prev))) {
            o->flags |= LUME3DOF_TRACK_DUPLICATE;
        }
        return LUME3DOF_BAD_INPUT;
    }
    if (ready) {
        int now = input->raw_counter;
        o->counter_delta = t->report == 7 ? (int)(uint8_t)(now-prev) :
            (prev>=9750 && prev<10000 && now<250) ? 10000+now-prev : (int)(uint16_t)(now-prev);
        if (t->report==2 && !t->decoder.has_active_counter) o->counter_delta = -1;
    }
    if (t->report==2 && !lume3dof_hid_units_ready(&t->decoder)) {
        o->flags |= LUME3DOF_TRACK_PENDING;
        return LUME3DOF_NOT_READY;
    }
    if (t->report == 7) o->onboard_count = b[6] | ((uint32_t)b[7]<<8);
    o->hz = lume3dof_hid_sample_rate_hz(&t->decoder);
    return LUME3DOF_OK;
}

/* A firmware offset can increase the gravity magnitude error on a different
 * unit. Select one basis for this connection, before the rest transaction.
 * Never relearn a mounting offset from a single stationary orientation. */
static void check_accel_basis(lume3dof_tracker *t, const lume3dof_sample *s) {
    if (!t->evaluate_accel) return;
    if (t->requested) { t->evaluate_accel = 0; return; }
    double a2=0., b2=0.;
    for (int i=0;i<3;++i) {
        const double a=s->accel[i]/gravity, b=a-t->accel[i];
        a2 += a*a; b2 += b*b;
        if (fabs(s->gyro[i]) > 4.*rad) { t->evaluate_accel = 0; return; }
    }
    double a=fabs(sqrt(a2)-1.), b=fabs(sqrt(b2)-1.);
    if (fmin(a,b) > .075) { t->evaluate_accel = 0; return; }
    t->raw_error += a;
    t->corrected_error += b;
    if (++t->accel_votes == 100) {
        t->apply_accel = t->corrected_error < 2. && t->corrected_error + .2 < t->raw_error;
        t->evaluate_accel = 0;
    }
}

int lume3dof_tracker_push(lume3dof_tracker *t, const uint8_t *b, size_t n,
                          uint64_t host, lume3dof_tracking *o) {
    if (!o) return LUME3DOF_BAD_INPUT;
    memset(o,0,sizeof(*o));
    o->counter_delta = -1;
    if (!t) return LUME3DOF_BAD_INPUT;
    if (!b || !n || b[0] != t->report) { reject(t,o); return LUME3DOF_BAD_INPUT; }
    if (t->received && host < t->host_time) { reject(t,o); return LUME3DOF_BAD_TIME; }
    if (t->stale && n >= 20 && !memcmp(t->last_q,b+4,16)) {
        o->flags |= LUME3DOF_TRACK_STALE;
        reject(t,o);
        return LUME3DOF_BAD_TIME;
    }
    if (t->stale || (t->received && host - t->host_time > LUME3DOF_MAX_INTERVAL_NS)) {
        reject(t,o);
        lume3dof_tracker_restart(t);
        o->flags |= LUME3DOF_TRACK_RESTARTED;
    }
    lume3dof_hid_sample decoded = {0};
    lume3dof_sample *s = &decoded.sample;
    lume3dof_pose pose = {0};
    int rc = decode(t,b,n,host,&decoded,&pose,o);
    if (rc != LUME3DOF_OK) {
        if (rc == LUME3DOF_NOT_READY) { t->received = 1; t->host_time = host; }
        else reject(t,o);
        return rc;
    }
    if (t->started && (s->time_ns < t->sensor_time ||
        s->time_ns-t->sensor_time > LUME3DOF_MAX_INTERVAL_NS)) {
        reject(t,o);
        lume3dof_tracker_restart(t);
        o->flags |= LUME3DOF_TRACK_RESTARTED;
        rc = decode(t,b,n,host,&decoded,&pose,o);
        if (rc != LUME3DOF_OK) return rc;
    }
    if (o->counter_delta > 1) {
        if (t->rest.count) reject(t,o);
        /* Missing intervals cannot qualify as rest. */
        break_rest_evidence(t);
    }
    double dt = t->started ? (double)(s->time_ns-t->sensor_time)*1e-9 : 0.;
    if (t->report != 3) {
        check_accel_basis(t,s);
        for (int i=0; i<3; ++i) {
            if (t->apply_accel) s->accel[i] -= t->accel[i] * gravity;
            o->gyro_dps[i] = s->gyro[i] / rad;
            o->accel_g[i] = s->accel[i] / gravity;
        }
        lume3dof_sample corrected = *s;
        for (int i=0; i<3; ++i) {
            corrected.gyro[i] -= t->trim[i];
            o->trim_dps[i] = t->trim[i]/rad;
        }
        rc = lume3dof_update(t->fusion,&corrected,&pose);
        if (rc != LUME3DOF_OK || !(pose.flags & LUME3DOF_VALID)) {
            reject(t,o);
            return rc != LUME3DOF_OK ? rc : LUME3DOF_NOT_READY;
        }
    }
    t->received = t->started = 1;
    t->host_time = host;
    t->sensor_time = o->time_ns = s->time_ns;
    memcpy(o->wxyz,pose.wxyz,sizeof(o->wxyz));
    double a[3];
    angles(pose.wxyz,a);
    assess(t,s,host,a,o);
    if (t->trusted) o->flags |= LUME3DOF_TRACK_TRUSTED;
    if (t->requested) o->flags |= LUME3DOF_TRACK_LEARNING;
    if (t->report != 3) {
        if ((o->flags & LUME3DOF_TRACK_LEARNED) && !t->display.ready) {
            if (lume3dof_update(t->fusion,s,&pose) != LUME3DOF_OK) return LUME3DOF_NOT_READY;
            memcpy(o->wxyz,pose.wxyz,sizeof(o->wxyz));
            angles(pose.wxyz,a);
        }
        for (int i=0; i<3; ++i) o->bias_dps[i] = t->bias[i] / rad;
        double applied[3];
        for (int i=0; i<3; ++i) applied[i] = t->bias[i] + o->trim_dps[i] * rad;
        o->wear_events = lume3dof_wear_update(&t->wear,s,applied);
    }
    if (t->use_center) {
        if (t->center_pending || (o->flags & (LUME3DOF_TRACK_LEARNED|LUME3DOF_TRACK_VERIFIED)) ||
            (o->wear_events & LUME3DOF_WEAR_EVENT_PICKUP_RECENTER)) {
            center(t,pose.wxyz);
            o->flags |= LUME3DOF_TRACK_CENTERED;
        }
        double temp[4], view[4];
        multiply(t->left,pose.wxyz,temp);
        multiply(temp,t->right,view);
        angles(view,a);
    }
    if (t->report != 3 && !(o->flags & LUME3DOF_TRACK_CENTERED)) {
        /* Horizontal azimuth derivative. A projection onto world up alone
         * would predict a false yaw during roll with elevated gaze. */
        const double *q=pose.wxyz;
        const double up[3] = {2.*(q[1]*q[3]-q[0]*q[2]),
            2.*(q[2]*q[3]+q[0]*q[1]),1.-2.*(q[1]*q[1]+q[2]*q[2])};
        double dot=0., vertical=0., along=0.;
        for (int i=0; i<3; ++i) {
            const double rate=o->gyro_dps[i]-o->bias_dps[i]-o->trim_dps[i];
            dot += up[i]*t->forward[i];
            vertical += up[i]*rate;
            along += t->forward[i]*rate;
        }
        if (1.-dot*dot > .0025) o->yaw_rate_dps = (vertical-dot*along)/(1.-dot*dot);
    }
    const double previous=t->display.visible[0];
    present(t,a,dt,o);
    if (t->yaw_guard_enabled && t->mode==LUME3DOF_TRACK_RAW7 && t->trusted &&
        t->hold && !t->requested && !t->adjusting &&
        !(o->flags & (LUME3DOF_TRACK_HELD | LUME3DOF_TRACK_CENTERED |
                      LUME3DOF_TRACK_REJECTED | LUME3DOF_TRACK_RESTARTED))) {
        const double rate=yaw_guard_step(&t->guard,o,decoded.mag,wrap(o->yaw-previous),dt,host);
        if (rate!=0.) {
            t->display.visible[0]=o->yaw=wrap(o->yaw-rate*dt);
            o->yaw_rate_dps-=rate;
            o->flags |= LUME3DOF_TRACK_YAW_CORRECTED;
        }
    } else yaw_guard_clear(&t->guard);
    return LUME3DOF_OK;
}
