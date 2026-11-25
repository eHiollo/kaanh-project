#include "fixed_a.hpp"
#include "test_motion.hpp"
#include <iostream>
#include <stdexcept>
using namespace timed_aj;
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
Engine create(double inherited_speed,double inherited_acc){
    Engine e;Limits l;
    for(unsigned j=0;j<axes;++j){l.pmin[j]=-3.5;l.pmax[j]=3.5;l.vmin[j]=-inherited_speed;l.vmax[j]=inherited_speed;l.amin[j]=-inherited_acc;l.amax[j]=inherited_acc;l.jerk[j]=1e9;}
    fixed_a::apply_motion_limits(l);
    for(unsigned j=0;j<axes;++j){
        require(l.pmin[j]==-3.5&&l.pmax[j]==3.5,"position protections changed");
        require(l.vmax[j]==fixed_a::velocity_deg_s[j]*fixed_a::rad&&l.vmin[j]==-l.vmax[j],"fixed velocity");
        require(l.amax[j]==225*fixed_a::rad&&l.amin[j]==-l.amax[j]&&l.jerk[j]==5000*fixed_a::rad,"fixed A/J");
    }
    e.omega=fixed_a::omega;e.velocity_ff=fixed_a::velocity_ff;e.velocity_bandwidth_hz=fixed_a::bandwidth;e.terminal_ff_time_s=fixed_a::terminal;
    e.reset(sample_initial,l,0);return e;
}
int main(){try{
    require(fixed_a::compatible(1./30,0,1,25,5000,.8,0,3,.04,0),"zero-buffer A rejected");
    require(fixed_a::compatible(1./30,.04,1,25,5000,.8,0,3,.04,0),"tested A rejected");
    const std::array<double,10> original={1./30,.04,1,25,5000,.8,0,3,.04,0};
    for(unsigned k=0;k<original.size();++k){auto changed=original;changed[k]+=1;
        require(!fixed_a::compatible(changed[0],changed[1],changed[2],changed[3],changed[4],changed[5],changed[6],changed[7],changed[8],changed[9]),"tuning override accepted");}
    auto low=create(.001,.001),high=create(1e6,1e6),prior=create(1,1);
    // Previous A implementation: XML 150/180 deg/s and 250 deg/s2 times .9.
    for(unsigned j=0;j<axes;++j){
        prior.limits.vmax[j]=(j%6<3?150:180)*fixed_a::rad*.9;
        prior.limits.vmin[j]=-prior.limits.vmax[j];
        prior.limits.amax[j]=250*fixed_a::rad*.9;prior.limits.amin[j]=-prior.limits.amax[j];
        prior.limits.jerk[j]=5000*std::acos(-1)/180;
    }
    TestFeed feed;feed.points={sample_positions.begin(),sample_positions.end()};feed.origin_s=0;
    for(unsigned c=0;c<1500;++c){const auto now=c*.004;
        if(feed.may_emit(low,now)){const auto p=feed.point(1);require(low.push(p)&&high.push(p)&&prior.push(p),"target rejected");++feed.next;}
        if(feed.settled(low)){low.brake(None);high.brake(None);prior.brake(None);}
        low.step(now);high.step(now);prior.step(now);
        require(low.p==high.p&&low.v==high.v&&low.a==high.a&&low.state==high.state,"motor configuration changed fixed A output");
        for(unsigned j=0;j<axes;++j)require(std::abs(low.p[j]-prior.p[j])<1e-12&&std::abs(low.v[j]-prior.v[j])<1e-12&&std::abs(low.a[j]-prior.a[j])<1e-12,"full30 differs from hardware-tested A policy");
        require(low.state!=Fault&&low.reason==None,"unexpected stop");
        if(low.state==Stopped)break;
    }
    require(feed.next==30&&low.state==Stopped,"full30 did not finish");
    auto e=create(.1,.1);auto invalid=sample_initial;invalid[0]=4;
    Point p;p.p=invalid;require(!e.push(p)&&e.reason==InvalidInput,"position limits bypassed");
    std::cout<<"PASS fixed A: identical full30 under low/high inherited V/A, parity with previous tested A, overrides rejected, position protections kept\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
