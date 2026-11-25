// Replay recorded UDP arrival times and control-cycle times without SDK or IO in RT.
#include "fixed_a.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>
using namespace timed_aj;
int main(int argc,char**argv){
 if(argc!=4)return 2;
 std::ifstream in(argv[1]);unsigned n,m;in>>n>>m;Vec initial;for(auto&x:initial)in>>x;
 std::vector<Point> pts(n);for(auto&x:pts){double t;in>>t;x.index=&x-pts.data();x.received_ns=std::llround(t*1e9);for(auto&q:x.p)in>>q;}
 std::vector<double> times(m);for(auto&t:times)in>>t;if(!in)return 3;
 Engine e;Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-4;l.pmax[j]=4;}fixed_a::apply_motion_limits(l);
 e.omega=25;e.velocity_ff=.8;e.velocity_bandwidth_hz=3;e.terminal_ff_time_s=.04;e.hold_on_gap=true;
 e.delay=std::stod(argv[2]);e.reset(initial,l,0);
 std::ofstream out(argv[3]);out<<std::setprecision(17)<<"t,hold,holds,model_s";
 for(auto name:{"p","v","a"})for(unsigned j=0;j<axes;++j)out<<','<<name<<j;out<<'\n';
 unsigned sent=0;Vec previous_a{};
 for(auto t:times){while(sent<n&&pts[sent].received_ns*1e-9<=t+1e-9){if(!e.push(pts[sent++]))return 4;}
 e.step(t);if(e.reason!=None||e.state==Fault)return 5;
 for(unsigned j=0;j<axes;++j){if(std::abs(e.v[j])>l.vmax[j]+1e-8||std::abs(e.a[j])>l.amax[j]+1e-8||std::abs(e.a[j]-previous_a[j])>l.jerk[j]*e.dt+1e-8)return 6;previous_a[j]=e.a[j];}
 out<<t<<','<<e.waiting_for_input<<','<<e.hold_count<<','<<e.model_s;for(auto vec:{e.p,e.v,e.a})for(auto q:vec)out<<','<<q;out<<'\n';}
 return sent==n?0:7;
}
