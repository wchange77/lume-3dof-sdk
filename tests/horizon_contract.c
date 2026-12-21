/* SPDX-License-Identifier: MIT */
#include "lumi_horizon.h"
#include <stdio.h>
#include <math.h>
#define CHECK(x) do { if (!(x)) {fprintf(stderr, "failed line %d\n",__LINE__);return 1;} } while (0)

/* Build a pose by rotating the frame around +Y, then applying local
 * mounting pitch around +X, and finally heading about world +Z. */
static int step(lumi_horizon_state *s, double t, double yaw, double pitch,
                double roll, int held, double *angle) {
    const double k = 0.00872664625997164788;
    double a=cos(yaw*k), b=sin(yaw*k), c=cos(pitch*k), d=sin(pitch*k);
    double e=cos(roll*k), f=sin(roll*k);
    double w=a*e*c+b*f*d, x=a*e*d-b*f*c, y=a*f*c+b*e*d, z=b*e*c-a*f*d;
    return lumi_horizon_step_v1(s,sizeof(*s),t,w,x,y,z,12.28,held,angle);
}
static int run(int hz, double sign) {
    lumi_horizon_state s={0};
    double r=99;
    const double dt=1.0/hz;
    for(int i=0;i<hz*2;i++) {
        CHECK(!step(&s,i*dt,0,-9,sign*17.71,1,&r) && r==0);
    }
    /* Both visual tilt axes may remain frozen while heading sweeps. */
    for(int i=0;i<hz*2;i++) {
        CHECK(!step(&s,2+i*dt,165+60*i*dt,-9,sign*1.5,0,&r) && r==0);
    }
    for(int i=0;i<2*hz;i++) {
        int ready=step(&s,4+i*dt, sign*(i%2 ? -179.97 : 179.97),-9,sign*1.5,0,&r);
        CHECK(r==0);
        if(i<hz) CHECK(!ready);
        if(i>hz+1) CHECK(ready);
    }
    /* Pan, change mounting pitch and hold a genuine 5 degree roll. */
    for(int i=0;i<hz*2;i++) {
        CHECK(step(&s,6+i*dt,180+35*i*dt,-9+8*i*dt,
                   sign*(1.5+5*fmin(1.0,2*i*dt)),i>=hz,&r));
        CHECK(fabs(r)<=4.00001);
    }
    CHECK(fabs(r-sign*4)<1e-5);
    for(int i=0;i<hz*2;i++)
        CHECK(step(&s,8+i*dt,125,15,sign*(1.5+5*fmax(0,1-2*i*dt)),0,&r));
    CHECK(r==0);
    /* A fresh reference cannot inherit a stale tilt. */
    CHECK(!step(&s,11,0,0,sign*25.8,1,&r) && r==0);
    for(int i=0;i<hz;i++)CHECK(!step(&s,11.01,0,0,0,1,&r));
    for(int i=0;i<hz;i++)step(&s,12+i*dt,0,41.08,sign*5.31,1,&r);
    CHECK(step(&s,13,0,41.08,sign*5.31,1,&r) && r==0);
    CHECK(!step(&s,1,0,0,0,0,&r) && r==0);
    return 0;
}
int main(void) {
    CHECK(lumi_horizon_size_v1()==sizeof(lumi_horizon_state));
    lumi_horizon_state s={0};
    double r=17;
    CHECK(lumi_horizon_step_v1(&s,sizeof(s)-1,0,1,0,0,0,0,0,&r)==-1 && r==17);
    CHECK(lumi_horizon_step_v1(&s,sizeof(s),0,1,0,0,0,0,0,NULL)==-1);
    CHECK(!lumi_horizon_step_v1(&s,sizeof(s),NAN,1,0,0,0,0,0,&r) && r==0);
    CHECK(!lumi_horizon_step_v1(&s,sizeof(s),0,0,0,0,0,0,0,&r));
    CHECK(!lumi_horizon_step_v1(&s,sizeof(s),1,0,1,0,0,0,1,&r));
    CHECK(!lumi_horizon_step_v1(&s,sizeof(s),1,1,0,NAN,0,0,1,&r));
    const int rates[]={30,60,75,90,120,144,495};
    for(size_t i=0;i<sizeof(rates)/sizeof(rates[0]);i++)
        for(int j=-1;j<=1;j+=2)CHECK(!run(rates[i],j));
    puts("PASS gravity, heading, startup, tilt, reversal, stale pose, clock and replug");
    return 0;
}
