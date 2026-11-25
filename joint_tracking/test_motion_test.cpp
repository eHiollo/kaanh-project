#include "test_motion.hpp"
#include <cstdlib>
#include <iostream>
#include <new>
using namespace timed_aj;
static bool no_heap=false;
void* operator new(std::size_t n){if(no_heap)std::abort();if(auto p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void operator delete(void* p)noexcept{std::free(p);}
void operator delete(void* p,std::size_t)noexcept{std::free(p);}
void require(bool value,const char* text){if(!value){no_heap=false;std::cerr<<text<<'\n';std::abort();}}
Limits limits(double speed=100,double acc=225,double jerk=5000){Limits l;const auto rad=std::acos(-1)/180;for(unsigned j=0;j<axes;++j){l.pmin[j]=-3.5;l.pmax[j]=3.5;l.vmin[j]=-speed*rad;l.vmax[j]=speed*rad;l.amin[j]=-acc*rad;l.amax[j]=acc*rad;l.jerk[j]=jerk*rad;}return l;}
void simulate(TestFeed& feed,Engine& engine,bool interrupt=false){
    feed.origin_s=0;Vec previous_a{};const unsigned maximum=std::ceil((feed.points.size()/30.+6)/.004);no_heap=true;
    for(unsigned c=0;c<maximum;++c){const double now=c*.004;
        if(interrupt&&c==50)engine.brake(ManualStop);
        if(feed.may_emit(engine,now)){auto point=feed.point(1);if(engine.capture_enabled)point.final=false;require(point.index==feed.next,"source index");require(engine.push(point),"source point rejected");++feed.next;}
        if(feed.settled(engine))engine.brake(None);engine.step(now);
        require(engine.state!=Fault,"position fault");
        require(engine.reason==(interrupt&&c>=50?ManualStop:None),"unexpected stream stop");
        for(unsigned j=0;j<axes;++j){require(engine.p[j]>=engine.limits.pmin[j]&&engine.p[j]<=engine.limits.pmax[j],"position bound");require(engine.v[j]>=engine.limits.vmin[j]-1e-9&&engine.v[j]<=engine.limits.vmax[j]+1e-9,"velocity bound");require(engine.a[j]>=engine.limits.amin[j]-1e-9&&engine.a[j]<=engine.limits.amax[j]+1e-9,"acceleration bound");require(std::abs(engine.a[j]-previous_a[j])<=engine.limits.jerk[j]*.004+1e-9,"jerk bound");previous_a[j]=engine.a[j];}
        if(engine.state==Stopped)break;
    }
    no_heap=false;require(engine.state==Stopped,"test must finish autonomously");
    require(interrupt?feed.next<feed.points.size():feed.next==feed.points.size(),"emit exactly once, no emit after stop");
    if(!interrupt)for(unsigned j=0;j<axes;++j)require(std::abs(engine.p[j]-feed.points.back()[j])<(engine.capture_enabled?engine.capture_tolerance+1e-10:.02*std::acos(-1)/180),"endpoint convergence");
}
int main(){
    for(unsigned preset=0;preset<5;++preset){TestFeed feed;feed.points={sample_positions.begin(),sample_positions.end()};Engine engine;const unsigned profile=preset==4?1:preset;
        engine.omega=profile==0?30:profile==1?25:profile==2?22:20;engine.velocity_ff=profile==0?0:profile==3?.9:.8;engine.velocity_bandwidth_hz=profile==0?0:profile==1?3:4;engine.terminal_ff_time_s=profile==0?0:profile==3?.02:.04;if(preset==4){engine.delay=0;engine.hold_on_gap=true;}engine.reset(sample_initial,limits(),0);
        simulate(feed,engine);require(feed.next==30,"must replay all 30 original points");
    }
    for(unsigned variant:{0,1,2}){const bool direct=variant>0;TestFeed feed;feed.points={sample_positions.begin(),sample_positions.end()};Engine e;
        e.delay=0;e.hold_on_gap=true;e.omega=25;e.velocity_ff=.8;e.velocity_bandwidth_hz=3;e.capture_enabled=true;e.capture_always=direct;e.capture_tolerance=(variant==1?.3:.5)*std::acos(-1)/180;e.reset(sample_initial,limits(135,450,12000),0);simulate(feed,e);
        require(feed.next==30,"capture preset must execute all original points");
    }
    Vec far=sample_initial;far[0]+=.3;far[6]-=.2;
    TestFeed init;init.points=init_points(far,limits(),5,25,500);Engine approach;approach.reset(far,limits(5,25,500),0);simulate(init,approach);
    require(init.points.front()==far&&init.points.back()==sample_initial,"exact package init endpoint");
    TestFeed cancelled;cancelled.points={sample_positions.begin(),sample_positions.end()};Engine e;e.reset(sample_initial,limits(),0);simulate(cancelled,e,true);
    TestFeed cancel_zero;cancel_zero.points={sample_positions.begin(),sample_positions.end()};Engine z;z.delay=0;z.omega=25;z.velocity_ff=.8;z.velocity_bandwidth_hz=3;z.hold_on_gap=true;z.reset(sample_initial,limits(),0);simulate(cancel_zero,z,true);
    bool rejected=false;try{init_points(far,limits(),0,25,500);}catch(const std::exception&){rejected=true;}require(rejected,"zero speed must be rejected");
    std::cout<<"PASS full30 presets, one-send RT source/no allocations, auto completion, bounded init and active stop\n";
}
