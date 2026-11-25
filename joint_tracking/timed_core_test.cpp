#include "timed_core.hpp"
#include <cassert>
#include <cstdlib>
#include <iostream>
#include <new>
using namespace timed_aj;
static bool forbid_heap=false;
void* operator new(std::size_t n){if(forbid_heap)std::abort();if(auto p=std::malloc(n))return p;throw std::bad_alloc();}
void operator delete(void* p)noexcept{std::free(p);}
void operator delete(void* p,std::size_t)noexcept{std::free(p);}
static Limits limits(){Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-3;l.pmax[j]=3;l.vmin[j]=-2;l.vmax[j]=2;l.amin[j]=-3.9;l.amax[j]=3.9;l.jerk[j]=87;}return l;}
static void require(bool condition,const char* msg){if(!condition){std::cerr<<msg<<'\n';std::abort();}}
int main(){
    const auto left=quintic(1,.2,.3,2,.4,.5,.1,0),right=quintic(1,.2,.3,2,.4,.5,.1,1);
    require(std::abs(left.p-1)<1e-12&&std::abs(left.v-.2)<1e-12&&std::abs(left.a-.3)<1e-12,"left Hermite boundary");
    require(std::abs(right.p-2)<1e-12&&std::abs(right.v-.4)<1e-10&&std::abs(right.a-.5)<1e-9,"right Hermite boundary");
    forbid_heap=true;
    Engine waiting;Vec initial{};initial.fill(.1);waiting.reset(initial,limits(),0);
    for(double now:{2.004,60.,3600.}){
        waiting.step(now);
        require(waiting.state==Awaiting&&waiting.reason==None&&waiting.model_s==-1,"first target must have no waiting deadline");
        require(waiting.p==initial&&waiting.v==Vec{}&&waiting.a==Vec{},"idle wait must hold the initial command");
    }
    Point late;late.received_ns=3600000000000LL;late.p=initial;late.final=true;
    require(waiting.push(late)&&waiting.anchor_s==3600.,"late first target must anchor a fresh model clock");
    waiting.step(3600.);require(waiting.state==Buffering&&std::abs(waiting.model_s+.04)<1e-9,"buffer starts at first receipt, not Plan start");
    waiting.step(3600.08);require(waiting.state==Holding&&waiting.reason==None,"late final target must hold normally");
    Engine cancel_wait;cancel_wait.reset(initial,limits(),0);cancel_wait.step(3600.);
    cancel_wait.brake(ManualStop);cancel_wait.step(3600.004);
    require(cancel_wait.state==Stopped&&cancel_wait.reason==ManualStop&&cancel_wait.p==initial,"explicit stop must work while awaiting the first target");
    for(unsigned lookahead:{1u,2u}) {
    Engine continuity;continuity.lookahead=lookahead;continuity.delay=lookahead==1?.040:.100;continuity.reset({},limits(),0);
    for(unsigned i=0;i<10;++i){Point point;point.index=i;point.p.fill(.01*std::sin(i*.3));point.final=i==9;require(continuity.push(point),"continuity input rejected");}
    for(unsigned i=1;i<9;++i){const double at=i/30.0+continuity.delay;
        continuity.step(at-1e-7);const double p=continuity.reference[0],v=continuity.reference_v[0],a=continuity.reference_a[0];
        continuity.step(at+1e-7);require(std::abs(p-continuity.reference[0])<1e-6&&std::abs(v-continuity.reference_v[0])<1e-5&&std::abs(a-continuity.reference_a[0])<1e-3,"reference must remain C2 across nodes");}
    Engine e;e.omega=35;e.velocity_ff=e.acceleration_ff=1;e.lookahead=lookahead;e.delay=lookahead==1?.040:.100;e.reset({},limits(),0);unsigned sent=0;double peak_error=0;Vec prev_a{};
    for(unsigned cycle=0;cycle<2200;++cycle){double now=cycle*.004;
        while(sent<200&&now+1e-9>=sent/30.0+(sent%4)*.001){Point p;p.index=sent;p.received_ns=std::llround((sent/30.0+(sent%4)*.001)*1e9);p.final=sent==199;p.p.fill(.07*std::sin(sent*std::acos(-1)/20));require(e.push(p),"long-stream input rejected");++sent;}
        e.step(now);require(e.state!=Fault&&e.state!=Braking,"unexpected long-stream stop");
        for(unsigned j=0;j<axes;++j){require(std::abs(e.a[j])<=3.9+1e-10,"acceleration bound");require(std::abs(e.a[j]-prev_a[j])<=87*.004+1e-9,"jerk bound");require(std::abs(e.v[j])<=2+1e-10,"velocity bound");prev_a[j]=e.a[j];}
        if(now>1&&now<6.5)peak_error=std::max(peak_error,std::abs(e.p[0]-e.reference[0]));
    }
    require(e.state==Holding&&e.consumed==200,"complete bounded stream");
    require(peak_error<.003,"steady tracking accuracy");
    require(std::abs(e.p[0]-.07*std::sin(199*std::acos(-1)/20))<1e-6,"endpoint settle");
    e.brake(ManualStop);for(unsigned k=0;k<1000&&e.state!=Stopped;++k)e.step(9+k*.004);
    require(e.state==Stopped,"manual stop completion");
    }
    Engine smooth;smooth.reset({},limits(),0);unsigned smooth_sent=0;double smooth_peak=0;Vec smooth_acc{};
    for(unsigned c=0;c<700;++c){const double now=c*.004;
        while(smooth_sent<20&&now+1e-9>=smooth_sent/30.){Point point;point.index=smooth_sent++;point.received_ns=std::llround(point.index/30.*1e9);point.p.fill(point.index*.002);point.final=point.index==19;require(smooth.push(point),"smooth monotone input");}
        smooth.step(now);require(smooth.state!=Fault&&smooth.state!=Braking,"smooth monotone stream stopped");
        for(unsigned j=0;j<axes;++j){require(std::abs(smooth.a[j]-smooth_acc[j])<=87*.004+1e-9,"smooth jerk bound");smooth_acc[j]=smooth.a[j];}
        smooth_peak=std::max(smooth_peak,smooth.p[0]);
    }
    require(smooth_peak<=.038+1e-6&&std::abs(smooth.p[0]-.038)<1e-6,"smooth monotone endpoint must settle without overshoot");
    Engine band;band.omega=22;band.velocity_ff=.8;band.velocity_bandwidth_hz=4;band.terminal_ff_time_s=.04;band.startup_ff_time_s=.1;band.reset({},limits(),0);
    unsigned band_sent=0;Vec band_acc{};
    for(unsigned c=0;c<2200;++c){const double now=c*.004;
        while(band_sent<200&&now+1e-9>=band_sent/30.+(band_sent%4)*.001){
            Point point;point.index=band_sent++;point.received_ns=std::llround((point.index/30.+(point.index%4)*.001)*1e9);point.p.fill(.07*std::sin(point.index*std::acos(-1)/20));point.final=point.index==199;
            const auto saved_velocity=band.estimated_velocity,saved_acceleration=band.estimated_acceleration;
            Engine before=band;before.step(now);require(band.push(point),"band-limited input rejected");
            require(band.estimated_velocity==saved_velocity&&band.estimated_acceleration==saved_acceleration,"packet must not reset estimator state");
            Engine after=band;after.step(now);
            if(before.state==Tracking&&after.state==Tracking)for(unsigned j=0;j<axes;++j)
                require(std::abs(before.reference[j]-after.reference[j])<1e-10&&std::abs(before.reference_v[j]-after.reference_v[j])<1e-9&&std::abs(before.reference_a[j]-after.reference_a[j])<1e-7,"new future point must not change current p/v/a reference");
        }
        band.step(now);require(band.state!=Fault&&band.state!=Braking,"band-limited stream stopped");
        for(unsigned j=0;j<axes;++j){require(std::isfinite(band.estimated_velocity[j])&&std::isfinite(band.estimated_acceleration[j]),"non-finite estimator state");require(std::abs(band.a[j]-band_acc[j])<=87*.004+1e-9,"band-limited jerk bound");require(std::abs(band.a[j])<=3.9+1e-9&&std::abs(band.v[j])<=2+1e-9,"band-limited motion bounds");band_acc[j]=band.a[j];}
    }
    require(band.consumed==200&&band.state==Holding,"band-limited stream completion");
    band.brake(ManualStop);for(unsigned c=0;c<1000&&band.state!=Stopped;++c)band.step(9+c*.004);
    require(band.state==Stopped,"band-limited stop");
    band.reset(band.p,limits(),14);require(band.estimated_velocity==Vec{}&&band.estimated_acceleration==Vec{}&&band.terminal_ff_started_s==-1,"restart must clear filter and final-point fade state");
    Engine moving;moving.reset({},limits(),0);unsigned moving_sent=0;
    for(unsigned c=0;c<75;++c){const double now=c*.004;while(moving_sent<20&&now+1e-9>=moving_sent/30.0){Point p;p.index=moving_sent++;p.received_ns=std::llround(p.index/30.0*1e9);p.p.fill(p.index*.005);moving.push(p);}moving.step(now);}
    require(std::abs(moving.v[0])>.01,"moving stop test must start in motion");
    moving.brake(ManualStop);Vec last_acc=moving.a;unsigned stop_cycles=0;
    while(moving.state!=Stopped&&stop_cycles<1000){moving.step(.3+stop_cycles++*.004);for(unsigned j=0;j<axes;++j){require(std::abs(moving.a[j]-last_acc[j])<=87*.004+1e-9,"moving stop jerk");last_acc[j]=moving.a[j];}}
    require(moving.state==Stopped&&stop_cycles<500,"moving stop must finish within two seconds");
    Engine gap;gap.reset({},limits(),0);Point p;p.received_ns=1;p.index=0;require(gap.push(p),"first point");p.index=2;require(!gap.push(p)&&gap.state==Braking,"gap must brake");
    Engine starve;starve.reset({},limits(),0);p.index=0;starve.push(p);starve.step(.2);require((starve.state==Stopped||starve.state==Braking)&&starve.reason==Underrun,"post-start underrun still brakes");
    auto slow_limits=limits();slow_limits.vmin.fill(-.2);slow_limits.vmax.fill(.2);
    for(double sign:{1.0,-1.0}){Engine ramp;ramp.reset({},slow_limits,0);unsigned ramp_sent=0;
    for(unsigned cycle=0;cycle<4000;++cycle){double now=cycle*.004;while(ramp_sent<100&&now+1e-9>=ramp_sent/30.0){Point point;point.index=ramp_sent++;point.received_ns=std::llround(point.index/30.0*1e9);point.p.fill(sign*std::min(1.9,point.index*.02));point.final=point.index==99;ramp.push(point);}ramp.step(now);for(unsigned j=0;j<axes;++j){require(std::abs(ramp.a[j])<=3.9+1e-10,"ramp acceleration");require(std::abs(ramp.v[j])<=.2+1e-8,"signed saturated ramp velocity");}}}
    forbid_heap=false;std::cout<<"timed core: boundaries, 200 single-send points, no RT allocations, limits, gap/underrun/stop passed\n";
}
