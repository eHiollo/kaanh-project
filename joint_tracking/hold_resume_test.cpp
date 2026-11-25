#include "fixed_a.hpp"
#include "model_sample.hpp"
#include <cstdlib>
#include <iostream>
#include <new>
using namespace timed_aj;
static bool no_heap=false;
void* operator new(std::size_t n){if(no_heap)std::abort();if(auto p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void operator delete(void* p)noexcept{std::free(p);}
void operator delete(void* p,std::size_t)noexcept{std::free(p);}
void require(bool ok,const char* why){if(!ok){std::cerr<<why<<'\n';std::abort();}}
Engine engine(bool zero=false){Engine e;Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-3.5;l.pmax[j]=3.5;}fixed_a::apply_motion_limits(l);e.omega=25;e.velocity_ff=.8;e.velocity_bandwidth_hz=3;e.terminal_ff_time_s=.04;e.hold_on_gap=true;if(zero)e.delay=0;e.reset(sample_initial,l,0);return e;}
void run(unsigned count,double gap,bool zero=false){
    auto e=engine(zero);Vec last_a{},last_p=e.p,last_v{};unsigned sent=0;bool saw_hold=false,saw_resume=false;double old_pause=0;
    no_heap=true;
    const double total=3+count/30.+((count-1)/20)*gap+2;
    for(unsigned c=0;c<static_cast<unsigned>(total/.004)+2;++c){const double now=c*.004;
        if(sent<count&&now+1e-9>=3+sent/30.+(sent/20)*gap){
            Point p;p.index=sent;p.received_ns=std::llround(now*1e9);p.final=sent+1==count;
            for(unsigned j=0;j<axes;++j)p.p[j]=sample_initial[j]+.07*std::sin(sent*std::acos(-1)/20);
            require(e.push(p),"target rejected");++sent;
        }
        const bool was_waiting=e.waiting_for_input;e.step(now);
        require(e.reason==None&&e.state!=Braking&&e.state!=Fault,"gap must hold, not abort");
        if(e.waiting_for_input){saw_hold=true;require(!e.final_reference_reached(),"temporary hold must not mean final completion");}
        if(was_waiting&&!e.waiting_for_input){saw_resume=true;require(e.paused_s>old_pause,"resume must record clock pause");old_pause=e.paused_s;}
        for(unsigned j=0;j<axes;++j){
            require(std::abs(e.v[j])<=e.limits.vmax[j]+1e-9,"velocity bound");
            require(std::abs(e.a[j])<=e.limits.amax[j]+1e-9,"acceleration bound");
            const double jerk=(e.a[j]-last_a[j])/.004;
            require(std::abs(jerk)<=e.limits.jerk[j]+1e-9,"continuous acceleration / jerk bound");
            require(std::abs(e.p[j]-(last_p[j]+last_v[j]*.004+last_a[j]*.004*.004/2+jerk*.004*.004*.004/6))<1e-12,"position must not jump at packet or resume");
            require(std::abs(e.v[j]-(last_v[j]+last_a[j]*.004+jerk*.004*.004/2))<1e-12,"velocity must not jump at packet or resume");
            last_a[j]=e.a[j];last_p[j]=e.p[j];last_v[j]=e.v[j];
            if(e.waiting_for_input&&now>3.0+(sent-1)/30.+((sent-1)/20)*gap+.6)
                require(std::abs(e.p[j]-e.reference[j])<.001,"hold must reach latest target");
        }
    }
    no_heap=false;
    require(sent==count&&e.consumed==count&&e.final_reference_reached(),"all points must reach final reference");
    require(gap==0?e.hold_count==0:(saw_hold&&saw_resume&&e.hold_count==(count-1)/20),"hold/resume count");
    e.brake(ManualStop);for(unsigned c=0;c<1000&&e.state!=Stopped;++c)e.step(total+c*.004);
    require(e.state==Stopped&&!e.waiting_for_input,"stop must work");
    e.reset(e.p,e.limits,total+5);require(e.state==Awaiting&&e.consumed==0&&e.hold_count==0&&!e.ended&&!e.waiting_for_input,"restart must clear all playback/hold state");
}
int main(){run(40,.6);run(1000,.12);run(1000,0);run(40,.6,true);run(1000,.12,true);run(1000,0,true);
    auto causal=engine(true);Point first;first.p=sample_initial;first.p[0]+=.02;
    require(causal.push(first),"zero buffer first point");causal.step(0);
    require(causal.p[0]>sample_initial[0]&&causal.state==Tracking,"zero buffer must move in first cycle without future point");
    causal.step(.1);require(causal.waiting_for_input&&!causal.hold_transition(.1),"zero buffer must hold without a reference bridge");
    auto e=engine();Point p;p.p=sample_initial;require(e.push(p),"single point");e.step(.2);
    require(e.waiting_for_input&&e.reason==None,"single-point starvation holds");
    e.brake(ManualStop);e.step(.204);require(e.state==Stopped&&!e.waiting_for_input,"stop during hold");
    auto gap=engine();require(gap.push(p),"gap first point");p.index=2;require(!gap.push(p)&&gap.reason==SequenceGap,"index corruption still rejected");
    std::cout<<"PASS hold/resume: no RT allocations; 40/1000 constructed points; continuous parity; bounded output; final/temporary distinction; stop/restart\n";
}
