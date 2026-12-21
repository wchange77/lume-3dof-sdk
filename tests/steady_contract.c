/* SPDX-License-Identifier: MIT */
#include "lumi_pose_view.h"
#include "lumi_horizon.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(e) do { if (!(e)) { fprintf(stderr, "steady check %d: %s\n",__LINE__,#e); return 1; } } while(0)

static double wrap(double a) { return fmod(a+540.,360.)-180.; }

static lumi_pose_frame make(unsigned i, unsigned hz, double y) {
    lumi_pose_frame f={0};
    f.report=3; f.generation=1;
    f.time_ns=1000000000ULL+1000000000ULL*i/hz;
    f.yaw=wrap(y);
    return f;
}
static int steady(unsigned hz, double drift, int wobble) {
    lumi_pose_view_v2 s={0};
    lumi_pose_frame out={0};
    double base=0, movement=0, start=0, peak=0;
    for (unsigned i=0;i<=hz*13;i++) {
        const double t=(double)i/hz;
        const double jitter=wobble*.075*sin(11*t);
        const double y=179.3+28*fmin(t,1)+drift*fmax(0,t-1)+jitter+
                       8*fmin(1,fmax(0,t-11));
        lumi_pose_frame f=make(i,hz,y);
        f.roll=.04*sin(8*t); f.pitch=.02*cos(6*t);
        CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)>0);
        CHECK(s.view.input.yaw==f.yaw);
        CHECK(lumi_pose_read_v2(&s,sizeof(s),f.time_ns,f.time_ns-3000000,&out)==1);
        if (i==4*hz) base=out.yaw;
        if (i>=4*hz && i<=11*hz) movement=fmax(movement,fabs(wrap(out.yaw-base)));
        if (i==11*hz) start=out.yaw;
        if (i>11*hz && i<=12*hz) peak=fmax(peak,wrap(out.yaw-start));
    }
    if (movement > .08) fprintf(stderr,"hz=%u drift=%.2f wobble=%d movement=%.3f\n",hz,drift,wobble,movement);
    CHECK(movement < .08 && peak > 6.1);
    return 0;
}
static int intentional(unsigned hz, double dir) {
    lumi_pose_view_v2 s={0};
    lumi_pose_pan pan={0};
    double start=0, end=0, peak=0, prior=0;
    for(unsigned i=0;i<=10*hz;i++) {
        const double t=(double)i/hz;
        const double y=-.46*t+dir*fmin(4,fmax(0,t-3));
        lumi_pose_frame f=make(i,hz,y), out;
        CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)>0);
        CHECK(lumi_pose_read_v2(&s,sizeof(s),f.time_ns,f.time_ns,&out)==1);
        if (i==3*hz) start=out.yaw;
        if (i>3*hz) peak=fmax(peak,fabs(wrap(out.yaw-prior)));
        prior=out.yaw;
        end=out.yaw;
    }
    CHECK(dir*(end-start)>3.58 && dir*(end-start)<4.08);
    CHECK(peak < 1.1/hz);
    memset(&s,0,sizeof(s));
    for(unsigned i=0;i<=hz*7;i++) {
        const double t=(double)i/hz;
        const double y=179+dir*(45*fmin(4,t)-fmax(t-4,0));
        lumi_pose_frame f=make(i,hz,y), out;
        CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)>0);
        CHECK(lumi_pose_read_v2(&s,sizeof(s),f.time_ns,f.time_ns,&out)==1);
        CHECK(lumi_pose_pan_v1(&pan,sizeof(pan),&out,f.time_ns,960,1920,46)>0);
        CHECK(lumi_pose_edge_v2(&s,sizeof(s),out.generation,out.time_ns,pan.x,1920)==1);
        if(i==4*hz) CHECK(pan.x==(dir>0 ? 0 : 1920));
        if(i==hz*44/10) { double moved=dir>0 ? pan.x : 1920-pan.x; CHECK(moved>12 && moved<20); }
    }
    double back=dir>0 ? pan.x : 1920-pan.x;
    if (back<125) fprintf(stderr,"slow return %.3f px after 3s\n",back);
    CHECK(back>125 && back<143);
    return 0;
}
static int settling(unsigned hz, double sign) {
    lumi_horizon_state s={0};
    double r=0;
    for(unsigned i=0;i<=hz*22;i++) {
        double t=(double)i/hz;
        double roll=sign*(-3+.3*fmin(14,fmax(0,t-2))+5*fmin(1,fmax(0,t-17))-5*fmin(1,fmax(0,t-20)));
        double a=roll*.008726646259971648;
        int ok=lumi_horizon_firmware_step_v1(&s,sizeof(s),t,cos(a),0,sin(a),0,0,0,&r);
        if (t>1.1) CHECK(ok==1);
        if (t<=17 || t>=21.5) CHECK(fabs(r)<.01);
        if (t>=18.5 && t<20) CHECK(sign*r>3.8 && sign*r<4.2);
    }
    return 0;
}
int main(void) {
    lumi_pose_view_v2 s={0};
    lumi_pose_frame f=make(0,500,0), out=make(0,500,9);
    CHECK(lumi_pose_view_size_v2()==sizeof(s));
    CHECK(lumi_pose_push_v2(NULL,0,&f)==-1 && lumi_pose_push_v2(&s,sizeof(s)-1,&f)==-1);
    CHECK(lumi_pose_read_v2(&s,sizeof(s)-1,0,0,&out)==-1 && out.yaw==9);
    CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==2);
    CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==0);
    f.report=7;
    CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==0 && s.used==0);
    f.report=3; f.yaw=NAN;
    CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==0);
    for(unsigned i=1;i<1000;i++){
        f=make(i,500,i*.002);
        CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==1);
    }
    CHECK(s.steady==1);
    CHECK(lumi_pose_edge_v2(&s,sizeof(s),1,f.time_ns-60000000,0,1920)==0);
    CHECK(lumi_pose_edge_v2(&s,sizeof(s),2,f.time_ns,0,1920)==0);
    CHECK(lumi_pose_edge_v2(&s,sizeof(s),1,f.time_ns,NAN,1920)==0);
    CHECK(lumi_pose_edge_v2(&s,sizeof(s),1,f.time_ns,1,0)==0);
    CHECK(lumi_pose_edge_v2(&s,sizeof(s),1,f.time_ns,0,0)==1 && s.edge==0);
    CHECK(lumi_pose_edge_v2(&s,sizeof(s),1,f.time_ns,0,1920)==1 && s.edge==-1);
    f.held=1; f.time_ns+=2000000;
    CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==1 && !s.steady);
    f.generation++; f.held=0; f.yaw=-70;
    CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==2 && s.view.visible.yaw==-70 && !s.used);
    f.time_ns+=60000000; f.yaw=17;
    CHECK(lumi_pose_push_v2(&s,sizeof(s),&f)==2 && s.view.visible.yaw==-70 && !s.used);
    const unsigned rates[]={250,495,500};
    for(unsigned h=0;h<3;h++) for(int sign=-1;sign<=1;sign+=2) {
        unsigned hz=rates[h];
        CHECK(!intentional(hz,sign));
        for (int w=0;w<=1;w++) for(int k=0;k<3;k++)
            CHECK(!steady(hz,sign*(.8+.2*k),w));
    }
    const unsigned displays[]={30,60,75,90,120,144};
    for(unsigned h=0;h<6;h++) for(int sign=-1;sign<=1;sign+=2)
        CHECK(!settling(displays[h],sign));
    puts("PASS steady yaw, new motion, reverse, wrap, gap, report isolation and settling roll");
    return 0;
}
