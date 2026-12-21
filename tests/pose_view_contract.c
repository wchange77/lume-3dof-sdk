/* SPDX-License-Identifier: MIT */
#include "lumi_pose_view.h"
#include "lume3dof_tracker.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(e) do { if (!(e)) { \
    fprintf(stderr, "pose view contract failed at %d: %s\n", __LINE__, #e); return 1; \
} } while (0)

static lumi_pose_frame frame(unsigned i, double yaw) {
    lumi_pose_frame f = {0};
    f.time_ns = 1000000000ULL + 2000000ULL * i;
    f.generation = 1;
    f.report = 3;
    f.yaw = yaw;
    return f;
}

static void q30(uint8_t *dst, double x) {
    const uint32_t v = (uint32_t)(int32_t)round(x * 1073741824.0);
    int i;
    for (i = 0; i < 4; i++) dst[i] = (uint8_t)(v >> (24 - 8*i));
}

static int pipeline(int sign, unsigned hz) {
    lumi_pose_view s = {0};
    lumi_pose_pan pan = {0};
    lume3dof_tracker *t = lume3dof_tracker_create(LUME3DOF_TRACK_POSE3);
    double previous = 3920, peak = 0;
    unsigned i, timer = 0;
    CHECK(t);
    lume3dof_tracker_request_center(t);
    lume3dof_tracker_set_hold(t, 1);
    for (i = 0; i <= 4000; i++) {
        const double time = i * .002;
        const double yaw = -.46*time + sign*fmin(4, fmax(0, time-3));
        const double angle = yaw * 3.141592653589793 / 360;
        uint8_t b[26] = {3};
        int j;
        lume3dof_tracking track;
        lumi_pose_frame f = frame(i,0);
        q30(b+4,cos(angle));
        q30(b+16,sin(angle));
        for (j = 0; j < 25; ++j) b[25] = (uint8_t)(b[25]+b[j]);
        CHECK(lume3dof_tracker_push(t,b,sizeof(b),f.time_ns,&track)==0);
        if (i < 50) continue;
        f.yaw = track.yaw;
        f.pitch = track.pitch;
        f.roll = track.roll;
        f.held = (track.flags & LUME3DOF_TRACK_HELD) != 0;
        if (i==1200) CHECK(fabs(f.yaw)>.95 && !f.held);
        CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)>0);
        if (i==50) timer = hz/10;
        if (i*hz >= timer*500) {
            const uint64_t target = 1000000000ULL + 1000000000ULL*timer/hz - 3000000;
            lumi_pose_frame v;
            ++timer;
            CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,target,&v)==1);
            CHECK(lumi_pose_pan_v1(&pan,sizeof(pan),&v,f.time_ns,3920,7840,46)>0);
            if (time<=3) CHECK(fabs(pan.x-3920)<.01);
            peak = fmax(peak,fabs(pan.x-previous));
            previous = pan.x;
        }
    }
    lume3dof_tracker_destroy(t);
    CHECK((3920-pan.x)*sign/46 > 3.60 && (3920-pan.x)*sign/46 < 4.06);
    CHECK(peak < 46.0/hz*1.05);
    return 0;
}

static int rest_sweep(void) {
    static const double freq[] = {4,6,8,10,12,17,26};
    int dir, phase, moving;
    size_t k;
    for (dir = -1; dir <= 1; ++dir)
    for (k = 0; k < sizeof(freq)/sizeof(freq[0]); ++k)
    for (phase = 0; phase < 16; ++phase)
    for (moving = 0; moving <= 1; ++moving) {
        lumi_pose_view s = {0};
        unsigned i;
        double base = 0;
        for (i=0; i<=3500; ++i) {
            const double t = i*.002;
            const double a = phase*3.141592653589793/8;
            const double y = dir*.46*t+.12*sin(freq[k]*t+a)+25*moving*fmin(t,1);
            lumi_pose_frame f=frame(i,y),v;
            f.pitch=-y; f.roll=y;
            CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)>0);
            CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,f.time_ns,&v)==1);
            if (i <= (moving ? 1000u : 0u)) base = v.yaw;
            CHECK(fabs(v.yaw-base)<.03 && fabs(v.pitch+base)<.03 && fabs(v.roll-base)<.03);
        }
    }
    return 0;
}

static int return_from_edge(int sign) {
    lumi_pose_view s={0};
    lumi_pose_pan p={0};
    unsigned i;
    for (i=0; i<=2200; ++i) {
        const double t=i*.002;
        const double y=179+sign*(45*fmin(4,t)-fmax(t-4,0));
        lumi_pose_frame f=frame(i,fmod(y+540,360)-180),v;
        CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)>0);
        CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,f.time_ns,&v)==1);
        CHECK(lumi_pose_pan_v1(&p,sizeof(p),&v,f.time_ns,960,1920,46)>0);
        if (i==2000) CHECK(p.x==(sign>0 ? 0 : 1920));
    }
    {
        double back=sign>0 ? p.x : 1920-p.x;
        CHECK(back>12 && back<20);
    }
    return 0;
}

int main(void) {
    lumi_pose_view s = {0};
    lumi_pose_pan p = {0};
    lumi_pose_frame f = frame(0,179.94), out = frame(0,7);
    int sign;
    CHECK(lumi_pose_view_size_v1()==sizeof(s));
    CHECK(lumi_pose_pan_size_v1()==sizeof(p));
    CHECK(lumi_pose_frame_size_v1()==sizeof(f));
    CHECK(lumi_pose_push_v1(NULL,0,&f)==-1);
    CHECK(lumi_pose_push_v1(&s,sizeof(s)-1,&f)==-1);
    CHECK(lumi_pose_push_v1(&s,sizeof(s),NULL)==0);
    s.next = 16;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==0);
    s.next = 0;
    CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,0,&out)==0 && out.yaw==7);
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==2);
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==0);
    /* A single tiny drift over the seam remains stationary. A deliberate
     * input across the seam must interpolate on the shortest arc. */
    {
        lumi_pose_view tiny={0};
        lumi_pose_frame l=frame(0,179.99), r=frame(1,-179.99);
        CHECK(lumi_pose_push_v1(&tiny,sizeof(tiny),&l)==2);
        CHECK(lumi_pose_push_v1(&tiny,sizeof(tiny),&r)==1);
        CHECK(lumi_pose_read_v1(&tiny,sizeof(tiny),r.time_ns,r.time_ns-1000000,&out)==1);
        CHECK(fabs(out.yaw-179.99)<1e-7);
    }
    f=frame(1,-179.94);
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==1);
    CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,f.time_ns-1000000,&out)==1);
    CHECK(fabs(fabs(out.yaw)-180)<1e-7 && out.time_ns==f.time_ns);
    CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,0,&out)==1 && fabs(out.yaw+179.94)<1e-7);
    CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns+50000001,0,&out)==0);
    CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,f.time_ns+1,&out)==0);
    f=frame(2,32); f.held=1;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==1 && fabs(s.visible.yaw+179.94)<1e-7);
    f=frame(30,41);
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==2 && fabs(s.visible.yaw+179.94)<1e-7);
    CHECK(lumi_pose_pan_v1(&p,sizeof(p),&s.visible,f.time_ns,991.5,1920,46)==2);
    f=frame(31,12); f.generation=2;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==2);
    CHECK(lumi_pose_read_v1(&s,sizeof(s),f.time_ns,f.time_ns-1,&out)==1 && out.yaw==12);
    CHECK(lumi_pose_pan_v1(&p,sizeof(p),&out,f.time_ns,991.5,1920,46)==2 && p.x==991.5);
    CHECK(lumi_pose_pan_v1(&p,sizeof(p)-1,&out,f.time_ns,0,1,1)==-1);
    CHECK(lumi_pose_pan_v1(&p,sizeof(p),&out,f.time_ns,0,1,1)==0 && p.x==991.5);
    CHECK(lumi_pose_pan_v1(&p,sizeof(p),&out,f.time_ns+1,0,1,NAN)==0);
    f.time_ns+=2000000; f.yaw=35;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==1 && s.visible.yaw==12);
    f.time_ns+=2000000; f.yaw=12;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==1 && s.visible.yaw==12);
    f.time_ns+=2000000; f.report=2;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==0);
    f.report=7;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==0);
    f.report=3; f.roll=NAN;
    CHECK(lumi_pose_push_v1(&s,sizeof(s),&f)==0 && s.input.time_ns!=f.time_ns);
    for (sign=-1; sign<=1; sign+=2) {
        CHECK(pipeline(sign,60)==0);
        CHECK(pipeline(sign,120)==0);
        CHECK(return_from_edge(sign)==0);
    }
    CHECK(rest_sweep()==0);
    puts("pose view: protocol, timing, 672 rest cases, pan and reversal passed");
    return 0;
}
