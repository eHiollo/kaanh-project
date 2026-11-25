// Pure Engine replay of recorded EE->IK targets; no SDK initialization or IO in step().
#include "fixed_a.hpp"
#include <fstream>
#include <iomanip>
#include <vector>
using namespace timed_aj;
struct Input {Point point;double available;};
int main(int argc,char** argv){
 if(argc!=4)return 2;std::ifstream in(argv[1]);unsigned n,m;in>>n>>m;Vec initial;for(auto& x:initial)in>>x;
 std::vector<Input> points(n);for(unsigned i=0;i<n;++i){double received,final;in>>received>>points[i].available>>final;auto& p=points[i].point;p.index=i;p.received_ns=std::llround(received*1e9);p.final=final;for(auto& x:p.p)in>>x;}
 std::vector<double> times(m);for(auto& t:times)in>>t;if(!in)return 3;
 Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-4;l.pmax[j]=4;}fixed_a::apply_motion_limits(l);
 Engine e;fixed_a::apply_capture_fast(e);l.amin=e.limits.amin;l.amax=e.limits.amax;l.jerk=e.limits.jerk;
 e.delay=0;e.hold_on_gap=true;e.capture_tolerance=std::stod(argv[2])*fixed_a::rad;e.reset(initial,l,0);
 std::ofstream out(argv[3]);out<<std::setprecision(17)<<"t";for(auto key:{"p","v","a"})for(unsigned j=0;j<axes;++j)out<<','<<key<<j;out<<'\n';
 unsigned next=0;Vec previous_a{};
 for(double t:times){
  while(next<n&&points[next].available<=t+1e-9){if(!e.push(points[next++].point))return 4;}
  e.step(t);if(e.reason!=None)return 5;
  for(unsigned j=0;j<axes;++j)if(std::abs(e.v[j])>l.vmax[j]+1e-8||std::abs(e.a[j])>l.amax[j]+1e-8||std::abs(e.a[j]-previous_a[j])>l.jerk[j]*e.dt+1e-8)return 6;
  previous_a=e.a;out<<t;for(auto vec:{e.p,e.v,e.a})for(auto x:vec)out<<','<<x;out<<'\n';
 }
 return next==n?0:7;
}
