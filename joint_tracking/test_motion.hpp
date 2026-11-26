#pragma once
#include "timed_core.hpp"
#include "model_sample.hpp"
#include <vector>
#include <string>
#include <stdexcept>
namespace timed_aj {
// Init trajectory allocation and validation happen outside RT.
inline std::vector<Vec> init_points(const Vec& initial,const Limits& limits,double speed_deg,double acceleration_deg,double jerk_deg){
    if(!std::isfinite(speed_deg)||speed_deg<=0||speed_deg>30||!std::isfinite(acceleration_deg)||acceleration_deg<=0||acceleration_deg>225||!std::isfinite(jerk_deg)||jerk_deg<100||jerk_deg>5000)throw std::runtime_error("init speed: (0,30] deg/s; acceleration: (0,225] deg/s2; jerk: [100,5000] deg/s3");
    double duration=.5;const auto rad=std::acos(-1)/180;
    for(unsigned j=0;j<axes;++j){
        if(sample_initial[j]<limits.pmin[j]||sample_initial[j]>limits.pmax[j])throw std::runtime_error("sample init outside configured joint limits");
        const double distance=std::abs(sample_initial[j]-initial[j]);
        const double speed=std::min(speed_deg*rad,std::min(limits.vmax[j],-limits.vmin[j]));
        const double acceleration=std::min(acceleration_deg*rad,std::min(limits.amax[j],-limits.amin[j]));
        const double jerk=std::min(jerk_deg*rad,limits.jerk[j]);
        duration=std::max({duration,1.875*distance/speed,std::sqrt(5.774*distance/acceleration),std::cbrt(60*distance/jerk)});
    }
    if(!std::isfinite(duration)||duration>120)throw std::runtime_error("init move would take over 120 seconds");
    const unsigned intervals=std::ceil(duration*30);std::vector<Vec> result(intervals+1);
    for(unsigned i=0;i<=intervals;++i){const double u=double(i)/intervals,g=u*u*u*(10+u*(-15+6*u));
        for(unsigned j=0;j<axes;++j)result[i][j]=initial[j]+g*(sample_initial[j]-initial[j]);}
    result.front()=initial;result.back()=sample_initial;
    return result;
}
struct TestFeed {
    std::vector<Vec> points;
    unsigned next=0,quiet_cycles=0;
    double origin_s=-1;
    bool may_emit(const Engine& engine,double now)const noexcept {
        return next<points.size()&&engine.state!=Braking&&engine.state!=Stopped&&engine.state!=Fault&&now-origin_s+1e-9>=next/30.;
    }
    Point point(std::uint64_t stream)const noexcept {
        Point p;p.stream=stream;p.index=next;p.received_ns=std::llround((origin_s+next/30.)*1e9);p.final=next+1==points.size();p.p=points[next];return p;
    }
    bool settled(const Engine& e,unsigned required_cycles=10)noexcept {
        bool near=e.state==Holding;
        for(unsigned j=0;j<axes;++j)near&=std::abs(e.p[j]-e.reference[j])<(e.capture_enabled?e.capture_tolerance+1e-10:.01*std::acos(-1)/180)&&std::abs(e.v[j])<.05*std::acos(-1)/180&&std::abs(e.a[j])<std::acos(-1)/180;
        quiet_cycles=near?quiet_cycles+1:0;return quiet_cycles>=required_cycles;
    }
};
}
