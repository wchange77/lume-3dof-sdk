/* SPDX-License-Identifier: MIT */
#ifndef LUME3DOF_YAW_GUARD_INTERNAL_H
#define LUME3DOF_YAW_GUARD_INTERNAL_H
/* Private Report 7 presentation filter. No magnetic heading, sensor bias or
 * saved calibration is produced here. Only accepted deltas enter the window.
 * The optional field check can veto a correction, never determine its sign. */
enum { YAW_BLOCKS = 12 };
typedef struct {
    double dt, angle, gyro[3], up[3], field[3];
    uint64_t host;
    unsigned samples, changes;
} yaw_block;

typedef struct {
    yaw_block history[YAW_BLOCKS], block;
    unsigned count, index;
    double correction, fast, mag[3];
} yaw_guard;

static void yaw_guard_clear(yaw_guard *s) {
    if (s->count || s->block.samples || s->correction != 0.) memset(s,0,sizeof(*s));
}

/* Twelve 0.5 s windows. Reject non-uniform displacement, tilting, repeated
 * magnetic payloads and coherent field changes. A magnetometer near a metal
 * desk is not a compass. These are conservative motion vetoes only. */
static double yaw_guard_fit(const yaw_guard *s, uint64_t host) {
    const yaw_block *first=&s->history[s->index];
    if (host < first->host || host-first->host < UINT64_C(5700000000) ||
        host-first->host > UINT64_C(6300000000)) return 0.;
    double elapsed=0., total=0., field[3]={0}, dev2=0., trend[3]={0};
    for (unsigned j=0;j<YAW_BLOCKS;++j) {
        const yaw_block *b=&s->history[(s->index+j)%YAW_BLOCKS];
        elapsed+=b->dt;
        total+=b->angle;
        double tilt2=0., field2=0.;
        for (int k=0;k<3;++k) {
            const double du=b->up[k]-first->up[k], dm=b->field[k]-first->field[k];
            tilt2+=du*du; field2+=dm*dm;
            field[k]+=b->field[k]/YAW_BLOCKS;
        }
        if (tilt2>.002*.002 || field2>1.6*1.6) return 0.;
    }
    const double slope=total/elapsed;
    if (!(fabs(slope)>=.035 && fabs(slope)<=.32)) return 0.;
    double t=0., y=0., xx=0., sum2=0.;
    for (unsigned j=0;j<YAW_BLOCKS;++j) {
        const yaw_block *b=&s->history[(s->index+j)%YAW_BLOCKS];
        const double x=(double)j-.5*(YAW_BLOCKS-1);
        const double speed=b->angle/b->dt;
        t+=b->dt; y+=b->angle; xx+=x*x;
        /* A pure horizontal turn cannot change the component parallel to
         * gravity. Project before testing whether field motion is coherent. */
        double vertical=0., parallel=0.;
        for (int k=0;k<3;++k) parallel+=(b->field[k]-field[k])*first->up[k];
        for (int k=0;k<3;++k) {
            const double value=b->field[k]-field[k]-parallel*first->up[k];
            trend[k]+=x*value; dev2+=value*value;
            vertical+=b->gyro[k]*b->up[k];
        }
        if (speed*slope<=0. || fabs(speed-slope)>.025+.25*fabs(slope) ||
            fabs(vertical-speed)>.035 || fabs(y-slope*t)>.026+.08*fabs(slope)) return 0.;
        sum2+=(speed-slope)*(speed-slope);
    }
    const double noise=.012+.10*fabs(slope);
    if (sum2>YAW_BLOCKS*noise*noise) return 0.;
    double norm2=0.;
    for (int k=0;k<3;++k) norm2+=trend[k]*trend[k];
    const double span=sqrt(norm2)*(YAW_BLOCKS-1)/xx;
    if (span>.10 && norm2>.55*xx*dev2) return 0.;
    return slope;
}

/* Use the last supported rate only while evidence stays coherent. Never
 * apply accumulated past drift at acquisition, release or re-centering. */
static double yaw_guard_step(yaw_guard *s, const lume3dof_tracking *o,
                             const double mag[3], double delta, double dt, uint64_t host) {
    if (!(dt>0. && dt<=.004) || o->counter_delta!=1 ||
        fabs(o->pitch)>65. || fabs(o->yaw_rate_dps)>1.2) goto stop;
    double g2=0., m2=0.;
    int changed=0;
    for (int k=0;k<3;++k) {
        if (fabs(o->gyro_dps[k]-o->bias_dps[k]-o->trim_dps[k])>1.2) goto stop;
        g2+=o->accel_g[k]*o->accel_g[k]; m2+=mag[k]*mag[k];
        changed |= mag[k]!=s->mag[k];
    }
    if (!(g2>.93*.93 && g2<1.07*1.07 && m2>1. && m2<1000.*1000.)) goto stop;
    s->fast+=(o->yaw_rate_dps-s->fast)*-expm1(-dt/.04);
    if (fabs(s->fast)>.46 || (s->correction!=0. && fabs(s->fast-s->correction)>.12)) goto stop;
    yaw_block *b=&s->block;
    if (b->samples==0) b->host=host;
    b->dt+=dt; b->angle+=delta; ++b->samples;
    b->changes+=(unsigned)changed;
    for (int k=0;k<3;++k) {
        b->up[k]+=o->accel_g[k]*dt;
        b->gyro[k]+=(o->gyro_dps[k]-o->bias_dps[k]-o->trim_dps[k])*dt;
        b->field[k]+=mag[k]*dt;
        s->mag[k]=mag[k];
    }
    if (b->dt>=.5) {
        if (b->samples<175 || b->changes<5) goto stop;
        double n=0.;
        for (int k=0;k<3;++k) n+=b->up[k]*b->up[k];
        n=sqrt(n);
        if (!(n>.95*b->dt && n<1.05*b->dt)) goto stop;
        for (int k=0;k<3;++k) {
            b->up[k]/=n; b->gyro[k]/=b->dt; b->field[k]/=b->dt;
        }
        s->history[s->index]=*b;
        s->index=(s->index+1)%YAW_BLOCKS;
        memset(b,0,sizeof(*b));
        if (s->count<YAW_BLOCKS) ++s->count;
        if (s->count==YAW_BLOCKS) s->correction=yaw_guard_fit(s,host);
    }
    return s->correction;
stop:
    yaw_guard_clear(s);
    return 0.;
}
#endif
