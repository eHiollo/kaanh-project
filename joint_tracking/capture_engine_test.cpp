#include "fixed_a.hpp"
#include <cstdlib>
#include <iostream>
#include <new>
using namespace timed_aj;
static bool forbid_heap=false;
void* operator new(std::size_t n){if(forbid_heap)std::abort();if(auto p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void operator delete(void* p)noexcept{std::free(p);}
void operator delete(void* p,std::size_t)noexcept{std::free(p);}
void require(bool ok,const char* why){if(!ok){std::cerr<<why<<'\n';std::abort();}}
unsigned validator_rejections=0;
bool require_exact_endpoint(void*,const Vec& reference,const Vec& endpoint)noexcept{
 for(unsigned j=0;j<axes;++j)if(std::abs(reference[j]-endpoint[j])>1e-12){++validator_rejections;return false;}return true;
}
void run(bool always,bool stop_early,double tolerance=.5,Engine::CaptureValidator validator=nullptr){
 Engine e;Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-4;l.pmax[j]=4;}fixed_a::apply_motion_limits(l);
 e.limits=l;fixed_a::apply_capture_fast(e);l=e.limits;
 e.capture_validator=validator;
 e.delay=0;e.omega=25;e.velocity_ff=.8;e.velocity_bandwidth_hz=3;e.hold_on_gap=true;e.capture_enabled=true;e.capture_always=always;e.capture_tolerance=tolerance*fixed_a::rad;e.reset({},l,0);
 unsigned sent=0;Vec goal{};forbid_heap=true;
 for(unsigned c=0;c<11000;++c){double now=c*.004;
  if(stop_early&&c==150)e.brake(ManualStop);
  if(sent<1000&&e.state!=Braking&&e.state!=Stopped&&now+1e-9>=sent/30.+(sent/20)*.12){Point p;p.index=sent;p.received_ns=std::llround(now*1e9);p.final=sent==999;for(unsigned j=0;j<axes;++j)p.p[j]=.07*std::sin(sent*std::acos(-1)/20);require(e.push(p),"point rejected");goal=p.p;++sent;}
  const auto old_p=e.p,old_v=e.v,old_a=e.a;e.step(now);
  require(e.state!=Fault&&(e.reason==None||(stop_early&&e.reason==ManualStop)),"capture failed");
  for(unsigned j=0;j<axes;++j){
   require(std::abs(e.v[j])<=l.vmax[j]+1e-9&&std::abs(e.a[j])<=l.amax[j]+1e-9,"V/A bounds");
   require(std::abs(e.a[j]-old_a[j])<=l.jerk[j]*.004+1e-8,"jerk bound on replan or stop");
   require(std::abs(e.v[j]-old_v[j])<=l.amax[j]*.004+1e-8,"velocity cannot jump");
   require(std::abs(e.p[j]-old_p[j]-old_v[j]*.004)<=l.amax[j]*.004*.004/2+1e-8,"position cannot jump");
  }
  if(stop_early&&e.state==Stopped)break;
 }
 forbid_heap=false;
 if(stop_early)require(e.state==Stopped&&sent<1000,"active stop");
 else {require(sent==1000&&e.final_reference_reached(),"all targets reach final reference");for(unsigned j=0;j<axes;++j)require(std::abs(e.p[j]-goal[j])<=e.capture_tolerance+1e-10&&e.v[j]==0&&e.a[j]==0,"finite hold inside permitted band");}
 e.reset(e.p,l,50);require(e.state==Awaiting&&!e.capture_active&&!e.capture_was_waiting&&e.capture_plans==0,"reset clears capture state");
}
int main(){run(true,false,.3,&require_exact_endpoint);require(validator_rejections>0,"validator fallback not exercised");run(true,false,0);run(true,true,0);for(bool mode:{false,true}){run(mode,false);run(mode,true);}std::cout<<"PASS capture Engine: gap/direct 1000 constructed targets, reversals, C2 bounds, no RT heap, active stop and restart\n";}
