/* SPDX-License-Identifier: MIT */
#include "lumi_center.h"
#include "lumi_pose_view.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(test) do { if (!(test)) { \
    fprintf(stderr, "center_contract.c:%d: %s\n", __LINE__, #test); exit(1); \
} } while (0)

typedef struct {
    lumi_center_state s;
    double t, home, travel;
    int hz;
} run;

static double tick(run *r, double x) {
    double y = -1;
    r->t += 1.0 / r->hz;
    CHECK(lumi_center_step_v1(&r->s, sizeof r->s, r->t, x, r->home,
                              r->travel, 1600, 40, 1, &y) == 1);
    CHECK(y >= 0 && y <= r->travel && fabs(y - x) <= 20.00001);
    return y;
}

static void align_then_leave(int hz, int side, int dual) {
    run r = {{0}, 1, dual ? (side > 0 ? 0 : 1600) : 1600, dual ? 1600 : 3200, hz};
    double home = r.home, stop = home + 16 * side;
    for (int i=0; i<hz; ++i) CHECK(tick(&r, stop) == stop); /* startup */
    CHECK(tick(&r, home + side * 1200) == home + side * 1200);
    double last = stop;
    for (int i=0; i<=hz; ++i) {
        double y = tick(&r, stop);
        if (i < 0.2 * hz) CHECK(y == stop);
        CHECK((last - y)*side >= -1e-9 && fabs(last-y) <= 121.0/hz);
        if (i > 0.5*hz) CHECK(y == home);
        last = y;
    }
    /* No release delay or stored correction when user starts again. */
    for (int i=1; i<=180; ++i) {
        double x = stop + i*side*0.5;
        double y = tick(&r,x);
        CHECK((y-last)*side >= 0.32 && (y-last)*side <= 0.68);
        last = y;
    }
    CHECK(last == stop + 90*side);
    for (int i=0; i<hz; ++i) CHECK(tick(&r,last) == last);
}

static void keep_moving(int hz, int side, double speed) {
    run r = {{0},1,1600,3200,hz};
    tick(&r,1600 + side*1200);
    int frames = (int)ceil(44.0*hz/(40.0*speed));
    for (int k=0; k<=frames; ++k) {
        double x = 1600 + side*(22.0-k*(40.0*speed/hz));
        CHECK(tick(&r,x) == x);
    }
    /* A pass into the opposite screen does not arm a local recenter. */
    for (int i=0; i<hz; ++i) CHECK(tick(&r,1596) == 1596);
}

static void projection(int hz,int side) {
    run r = {{0},1,1600,3200,hz};
    lumi_view_state v = {0};
    lumi_pose_pan pan = {0};
    lumi_pose_frame f = {0};
    f.report = 3;
    run projected=r;
    double edge = side>0 ? 0 : 3200;
    double first=0;
    for (int i=0; i<=22*hz; ++i) {
        double t = (double)i/hz;
        double yaw = side*(t<=20 ? t*3 : t<=21 ? 60 : 60-(t-21)*3);
        CHECK(lumi_view_step_v1(&v,sizeof v,t+1,yaw,1600,3200,40,1)>0);
        CHECK(tick(&r,v.x)==v.x);
        f.time_ns = (uint64_t)((t+1)*1e9);
        f.yaw=yaw;
        CHECK(lumi_pose_pan_v1(&pan,sizeof pan,&f,f.time_ns,1600,3200,40)>0);
        CHECK(tick(&projected,pan.x)==pan.x);
        if (i==21*hz) CHECK(v.x==edge && pan.x==edge);
        if (i==21*hz+1) CHECK(fabs(pan.x-edge)>=0.8);
        if (i>21*hz && !first && fabs(v.x-edge)>=1) first=3*(t-21);
    }
    CHECK(first>0 && first<0.4);
    /* Absolute heading passes the branch cut. Keep the bounded pan. */
    pan=(lumi_pose_pan){0};
    f.time_ns+=10000000;
    f.yaw=side*179.9;
    CHECK(lumi_pose_pan_v1(&pan,sizeof pan,&f,f.time_ns,1600,3200,40)==2);
    double before=tick(&projected,pan.x);
    f.time_ns+=10000000;
    f.yaw=-side*179.9;
    CHECK(lumi_pose_pan_v1(&pan,sizeof pan,&f,f.time_ns,1600,3200,40)==1);
    CHECK(fabs(fabs(tick(&projected,pan.x)-before)-8)<1e-7);
}

static void resets(void) {
    double y = -10;
    lumi_center_state z = {0};
    CHECK(lumi_center_size_v1()==sizeof z);
    CHECK(lumi_center_step_v1(&z,sizeof z-1,0,1,1,2,1,1,1,&y)==-1 && y==-10);
    CHECK(lumi_center_step_v1(&z,sizeof z,0,NAN,1,2,1,1,1,&y)==0 && y==-10);
    CHECK(lumi_center_step_v1(&z,sizeof z,0,0,0,0,1,1,1,&y)==1 && y==0);
    run r={{0},1,1600,3200,60};
    tick(&r,3000);
    for(int j=0;j<60;j++)tick(&r,1617);
    CHECK(tick(&r,1617)==1600);
    run copy=r;
    CHECK(lumi_center_step_v1(&copy.s,sizeof copy.s,copy.t+.01,1617,1600,3200,1600,40,0,&y)==1 && y==1617);
    for(int j=0;j<60;j++) CHECK(tick(&copy,1617)==1617);
    copy=r; copy.t+=1; CHECK(tick(&copy,1617)==1617);
    copy=r; copy.t-=1; CHECK(tick(&copy,1617)==1617);
    copy=r; copy.home=1610; CHECK(tick(&copy,1617)==1617);
    copy=r; copy.travel=4800; CHECK(tick(&copy,1617)==1617);
    copy=r; CHECK(lumi_center_step_v1(&copy.s,sizeof copy.s,copy.t+.01,1617,1600,3200,1600,41,1,&y)==1 && y==1617);
    copy=r; CHECK(lumi_center_step_v1(&copy.s,sizeof copy.s,copy.t+.01,1617,1600,3200,1800,40,1,&y)==1 && y==1617);
    /* Interruption while easing must not complete against the new motion. */
    r=(run){{0},1,1600,3200,60};
    tick(&r,100);
    double x=0;
    for(int j=0;j<20;j++) x=tick(&r,1582);
    CHECK(x>1582 && x<1600);
    double y1=tick(&r,1581);
    CHECK(y1<x && x-y1<1.4);
    CHECK(tick(&r,1581)==y1);
}

int main(void) {
    const int rates[]={30,60,90,120,144};
    for (unsigned i=0; i<sizeof rates/sizeof *rates; ++i)
        for(int side=-1;side<=1;side+=2) {
            int hz=rates[i];
            align_then_leave(hz,side,0);
            align_then_leave(hz,side,1);
            keep_moving(hz,side,0.20);
            keep_moving(hz,side,1.00);
            keep_moving(hz,side,25.0);
            projection(hz,side);
        }
    resets();
    puts("PASS center: bidirectional 30/60/90/120/144 Hz, no pull-through, edge reversal, wrap, reset");
    return 0;
}
