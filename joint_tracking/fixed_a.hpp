#pragma once
#include "timed_core.hpp"

namespace timed_aj::fixed_a {
// Captured from the hardware-tested A profile; never derive these from XML.
inline constexpr double rad=3.14159265358979323846/180;
inline constexpr double input_dt=1./30,delay=0,omega=25,jerk=5000;
inline constexpr double velocity_ff=.8,acceleration_ff=0,bandwidth=3,terminal=.040,startup=0;
inline constexpr unsigned lookahead=1;
inline constexpr Vec velocity_deg_s={135,135,135,162,162,162,135,135,135,162,162,162};
inline constexpr double acceleration_deg_s2=225;
inline constexpr char command_xml[]=R"(<Command name="timed_aj"><GroupParam name="options"><Param name="stream_id" default="0"/><Param name="input_dt" default="0.033333333333333333"/><Param name="delay" default="0"/><Param name="lookahead" default="1"/><Param name="omega" default="25"/><Param name="jerk" default="5000"/><Param name="velocity_ff" default="0.8"/><Param name="acceleration_ff" default="0"/><Param name="velocity_bandwidth" default="3"/><Param name="terminal_ff_time" default="0.040"/><Param name="startup_ff_time" default="0"/></GroupParam></Command>)";
inline constexpr char test_command_xml[]=R"(<Command name="timed_aj_test"><GroupParam name="options"><Param name="preset" default="A"/></GroupParam></Command>)";

// Production zero-buffer profile. Historical A limits above remain reproducible.
inline void apply_capture_fast(Engine& e) noexcept {
    e.capture_enabled=true;e.capture_always=true;e.capture_tolerance=.5*rad;
    for(unsigned j=0;j<axes;++j){e.limits.amin[j]=-450*rad;e.limits.amax[j]=450*rad;e.limits.jerk[j]=12000*rad;}
}

inline bool compatible(double sample_dt,double buffer,std::uint64_t ahead,double w,double j,
                       double vf,double af,double band,double end,double start) noexcept {
    const std::array<double,8> values={sample_dt,w,j,vf,af,band,end,start};
    const std::array<double,8> expected={input_dt,omega,jerk,velocity_ff,acceleration_ff,bandwidth,terminal,startup};
    if(ahead!=lookahead||!std::isfinite(buffer)||(buffer!=0&&std::abs(buffer-.040)>1e-12))return false;
    for(unsigned i=0;i<values.size();++i)
        if(!std::isfinite(values[i])||std::abs(values[i]-expected[i])>1e-12)return false;
    return true;
}

inline void apply_motion_limits(Limits& limits) noexcept {
    // Deliberately leave position limits untouched: they remain SDK protections.
    for(unsigned j=0;j<axes;++j){
        limits.vmin[j]=-velocity_deg_s[j]*rad;limits.vmax[j]=velocity_deg_s[j]*rad;
        limits.amin[j]=-acceleration_deg_s2*rad;limits.amax[j]=acceleration_deg_s2*rad;
        limits.jerk[j]=jerk*rad;
    }
}
}
