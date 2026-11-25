// Deterministic replay of the real bounded core. No SDK process or bus access.
#include "timed_core.hpp"
#include <fstream>
#include <iostream>
#include <vector>
using namespace timed_aj;
struct Event {std::int64_t consume_ns=0,received_ns=0;std::uint64_t stream=0,index=0;int final=0,hold=0;Vec p{};};
struct Action {std::int64_t ns=0;int kind=0;std::uint64_t stream=0;};
int main(int argc,char** argv) {
    if(argc!=10){std::cerr<<"scenario omega velocity_ff acceleration_ff bandwidth_hz unlimited terminal_ff_s startup_ff_s output.bin\n";return 2;}
    std::ifstream input(argv[1]);unsigned nt=0,ne=0,na=0;input>>nt>>ne>>na;
    if(!nt||nt>1000000||ne>100000||na>10000)return 3;
    Vec initial{};for(auto& x:initial)input>>x;
    Limits limits;for(unsigned j=0;j<axes;++j)input>>limits.pmin[j]>>limits.pmax[j]>>limits.vmin[j]>>limits.vmax[j]>>limits.amin[j]>>limits.amax[j]>>limits.jerk[j];
    std::vector<std::int64_t> ticks(nt);for(auto& t:ticks)input>>t;
    std::vector<Event> events(ne);for(auto& e:events){input>>e.consume_ns>>e.received_ns>>e.stream>>e.index>>e.final>>e.hold;for(auto& x:e.p)input>>x;}
    std::vector<Action> actions(na);for(auto& a:actions)input>>a.ns>>a.kind>>a.stream;
    if(!input)return 4;
    Engine engine;engine.omega=std::stod(argv[2]);engine.velocity_ff=std::stod(argv[3]);engine.acceleration_ff=std::stod(argv[4]);engine.velocity_bandwidth_hz=std::stod(argv[5]);
    const bool unlimited=std::stoi(argv[6]);
    engine.terminal_ff_time_s=std::stod(argv[7]);
    engine.startup_ff_time_s=std::stod(argv[8]);
    // A counterfactual for delay attribution only. Never an eligible candidate.
    if(unlimited)for(unsigned j=0;j<axes;++j){limits.vmin[j]=-1e6;limits.vmax[j]=1e6;limits.amin[j]=-1e9;limits.amax[j]=1e9;limits.jerk[j]=1e12;}
    engine.reset(initial,limits,ticks[0]*1e-9);
    std::ofstream output(argv[9],std::ios::binary);
    unsigned event_index=0,action_index=0;std::uint64_t stream=1,expected=0,accepted=0,rejected=0,duplicates=0,restarts=0;
    bool accepting=true;Vec restart_position=initial;
    for(auto ns:ticks) {
        while(action_index<na&&actions[action_index].ns<=ns){const auto& a=actions[action_index++];
            if(a.kind==1){engine.brake(ManualStop);accepting=false;}
            else if(a.kind==2){if(engine.state!=Stopped||a.stream<=stream)return 5;
                restart_position=engine.p;engine.reset(restart_position,limits,ns*1e-9);stream=a.stream;expected=0;accepting=true;++restarts;}}
        while(event_index<ne&&events[event_index].consume_ns<=ns){const auto& e=events[event_index++];
            if(!accepting||e.stream!=stream){++rejected;continue;}
            if(e.index<expected){++duplicates;continue;}
            if(e.index>expected){engine.brake(SequenceGap);accepting=false;++rejected;continue;}
            Point p;p.stream=e.stream;p.index=e.index;p.received_ns=e.received_ns;p.final=e.final;p.p=e.hold==1?restart_position:e.p;
            if(e.hold==2)for(unsigned j=0;j<axes;++j)p.p[j]+=restart_position[j];
            ++accepted;++expected;engine.push(p);if(e.final)accepting=false;}
        engine.step(ns*1e-9);
        if(engine.state==Braking||engine.state==Stopped||engine.state==Fault)accepting=false;
        const double header[]={double(ns),double(stream),double(engine.state),double(engine.reason),engine.model_s,double(engine.consumed),double(accepted),double(rejected),double(duplicates),
            double(engine.reference_limited_cycles),double(engine.jerk_limited_cycles),double(engine.acceleration_limited_cycles),double(engine.velocity_limited_cycles),double(engine.constraint_cycles),double(restarts)};
        output.write(reinterpret_cast<const char*>(header),sizeof(header));
        for(const auto& values:{engine.p,engine.v,engine.a,engine.reference,engine.reference_v,engine.reference_a,engine.estimated_velocity,engine.estimated_acceleration})
            output.write(reinterpret_cast<const char*>(values.data()),sizeof(double)*axes);
    }
    return output?0:6;
}
