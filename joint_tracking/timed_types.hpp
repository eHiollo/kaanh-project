#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace timed_aj {
constexpr unsigned axes=12, window=64;
using Vec=std::array<double,axes>;
struct Point { std::uint64_t stream=0,index=0; std::int64_t received_ns=0; Vec p{}; bool final=false; };
struct Limits { Vec pmin{},pmax{},vmin{},vmax{},amin{},amax{},jerk{}; };
enum State { Awaiting=0,Buffering=1,Tracking=2,Holding=3,Braking=4,Stopped=5,Fault=6 };
enum Reason { None=0,ManualStop=1,Underrun=2,SequenceGap=3,QueueFull=4,PositionLimit=5,InitialMismatch=6,InvalidInput=7,WaitTimeout=8,CaptureInfeasible=9,IkFailure=10,IkDiscontinuity=11 };
struct Sample { double p=0,v=0,a=0; };

// Quintic Hermite interpolation, using normalized time for numerical stability.
inline Sample quintic(double p0,double v0,double a0,double p1,double v1,double a1,double h,double u) noexcept {
    const double c0=p0,c1=v0*h,c2=a0*h*h/2;
    const double d=p1-c0-c1-c2, dv=v1*h-c1-2*c2, da=a1*h*h-2*c2;
    const double c3=10*d-4*dv+da/2,c4=-15*d+7*dv-da,c5=6*d-3*dv+da/2;
    return {c0+u*(c1+u*(c2+u*(c3+u*(c4+u*c5)))),
            (c1+u*(2*c2+u*(3*c3+u*(4*c4+u*5*c5))))/h,
            (2*c2+u*(6*c3+u*(12*c4+u*20*c5)))/(h*h)};
}

}
