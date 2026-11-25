// Offline screening of the same bounded core; results are not SDK validation.
#include "timed_core.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>
using namespace timed_aj;
constexpr double degrees=180/3.14159265358979323846;
int main(int argc,char** argv) {
    if(argc!=3)return 2;
    std::ifstream source(argv[1]),configuration(argv[2]);
    unsigned n=0;source>>n;std::vector<Vec> points(n);for(auto& p:points)for(auto& x:p)source>>x;
    Limits limits;for(unsigned j=0;j<axes;++j)configuration>>limits.pmin[j]>>limits.pmax[j]>>limits.vmin[j]>>limits.vmax[j]>>limits.amin[j]>>limits.amax[j];
    if(!source||!configuration||n<3)return 3;
    std::cout<<std::setprecision(12)<<"omega,jerk,velocity_ff,acceleration_ff,settled_s,overshoot_deg,jerk_rms_deg_s3,acceleration_tv_deg_s2,rms_original_deg,valid\n";
    for(double omega:{15.,20.,25.,30.,35.,40.})for(double jerk:{1000.,2500.,5000.})for(double vf:{0.,.25,.5,1.})for(double af:{0.,.5,1.}) {
        Engine e;e.omega=omega;e.velocity_ff=vf;e.acceleration_ff=af;
        for(auto& x:limits.jerk)x=jerk/degrees;e.reset(points[0],limits,0);
        unsigned sent=0,quiet=0;double settled=-1,overshoot=0,jsq=0,atv=0,esq=0;unsigned samples=0,errors=0;bool valid=true;
        Vec prev_a{};
        for(unsigned c=0;c<static_cast<unsigned>((n/30.+1.5)/.004);++c) {
            const double now=c*.004;
            while(sent<n&&now+1e-9>=sent/30.){Point p;p.index=sent;p.received_ns=std::llround(sent/30.*1e9);p.final=sent==n-1;p.p=points[sent++];valid&=e.push(p);}
            e.step(now);valid&=e.state!=Fault&&e.state!=Braking;
            bool near=now>=(n-1)/30.;
            for(unsigned j=0;j<axes;++j){const double da=(e.a[j]-prev_a[j])*degrees;
                near&=std::abs(e.p[j]-points.back()[j])*degrees<=.1&&std::abs(e.v[j])*degrees<=.5;
                if(now< n/30.+.8){jsq+=da*da/(.004*.004);atv+=std::abs(da);++samples;}
                if(now<n/30.){const double delta=(e.p[j]-points[std::min(n-1,static_cast<unsigned>(now*30))][j])*degrees;esq+=delta*delta;++errors;}
                if(now>=(n-1)/30.+e.delay){const double direction=points.back()[j]-points[n-2][j];overshoot=std::max(overshoot,(e.p[j]-points.back()[j])*degrees*(direction>0?1:direction<0?-1:0));}
                valid&=e.a[j]>=limits.amin[j]-1e-9&&e.a[j]<=limits.amax[j]+1e-9&&e.v[j]>=limits.vmin[j]-1e-9&&e.v[j]<=limits.vmax[j]+1e-9&&std::abs(da)<=jerk*.004+1e-7;prev_a[j]=e.a[j];}
            quiet=near?quiet+1:0;if(quiet==10&&settled<0)settled=now-.036;
        }
        std::cout<<omega<<','<<jerk<<','<<vf<<','<<af<<','<<settled<<','<<overshoot<<','<<std::sqrt(jsq/samples)<<','<<atv/axes<<','<<std::sqrt(esq/errors)<<','<<valid<<'\n';
    }
}
