#pragma once
#include "timed_types.hpp"

namespace timed_aj {
// Finite-time stop/capture prototype. Fixed storage; no allocation, locks or IO.
// Free stop is bang-jerk time-optimal to v=a=0 (no position constraint).
// If its endpoint misses the permitted position band, use a certified quintic.
struct EndpointCapture {
    Sample initial{};double goal=0,duration=0;
    std::array<double,3> phase{},jerks{};
    bool polynomial=false;
    static Sample integrate(Sample s,double j,double t)noexcept {
        return {s.p+s.v*t+s.a*t*t/2+j*t*t*t/6,s.v+s.a*t+j*t*t/2,s.a+j*t};
    }
    Sample at(double time)const noexcept {
        if(time>=duration)return {goal,0,0};
        time=std::max(0.0,time);
        if(polynomial)return quintic(initial.p,initial.v,initial.a,goal,0,0,duration,time/duration);
        auto s=initial;for(unsigned k=0;k<3;++k){const double h=std::min(time,phase[k]);s=integrate(s,jerks[k],h);time-=h;if(time<=0)break;}return s;
    }
    bool plan(Sample start,double target,double tolerance,const Limits& l,unsigned axis)noexcept {
        initial=start;polynomial=false;duration=0;phase={};jerks={};goal=start.p;
        const double J=l.jerk[axis];
        const double switching=start.v+start.a*std::abs(start.a)/(2*J);
        const double sign=switching>0?1:switching<0?-1:start.a>0?1:start.a<0?-1:1;
        const double V=sign*start.v,A0=sign*start.a,A=sign>0?-l.amin[axis]:l.amax[axis];
        const double peak=std::sqrt(std::max(0.0,J*V+A0*A0/2));
        phase[0]=std::max(0.0,(A0+std::min(peak,A))/J);
        phase[1]=peak>A?std::max(0.0,(V+(A0*A0-2*A*A)/(2*J))/A):0;
        phase[2]=std::min(peak,A)/J;jerks={-sign*J,0,sign*J};
        Sample stop=start;bool safe=true;
        for(unsigned k=0;k<3;++k){safe&=segment_safe(stop,jerks[k],phase[k],l,axis);stop=integrate(stop,jerks[k],phase[k]);duration+=phase[k];}
        goal=stop.p;
        const double low=std::max(l.pmin[axis],target-tolerance),high=std::min(l.pmax[axis],target+tolerance);
        if(low>high)return false;
        if(safe&&goal>=low&&goal<=high&&std::abs(stop.v)<1e-8&&std::abs(stop.a)<1e-8)return true;
        // Nearest permitted endpoint to the free-stop position minimizes return.
        goal=std::clamp(stop.p,low,high);polynomial=true;
        // Bernstein derivative hulls certify the whole curve, not just samples.
        for(unsigned n=1;n<=750;++n){duration=n*.004;if(quintic_safe(l,axis))return true;}
        return false;
    }
private:
    static bool sample_safe(Sample s,const Limits& l,unsigned k)noexcept {
        return std::isfinite(s.p)&&s.p>=l.pmin[k]-1e-10&&s.p<=l.pmax[k]+1e-10&&s.v>=l.vmin[k]-1e-10&&s.v<=l.vmax[k]+1e-10&&s.a>=l.amin[k]-1e-10&&s.a<=l.amax[k]+1e-10;
    }
    static bool segment_safe(Sample s,double j,double t,const Limits& l,unsigned k)noexcept {
        bool ok=sample_safe(s,l,k)&&sample_safe(integrate(s,j,t),l,k);
        if(j!=0){const double ta=-s.a/j;if(ta>0&&ta<t)ok&=sample_safe(integrate(s,j,ta),l,k);
            const double disc=s.a*s.a-2*j*s.v;if(disc>=0)for(double root:{(-s.a+std::sqrt(disc))/j,(-s.a-std::sqrt(disc))/j})if(root>0&&root<t)ok&=sample_safe(integrate(s,j,root),l,k);
        }else if(s.a!=0){const double tv=-s.v/s.a;if(tv>0&&tv<t)ok&=sample_safe(integrate(s,j,tv),l,k);}
        return ok;
    }
    static bool hull_safe(std::array<double,6> x,unsigned n,double low,double high,unsigned depth=4)noexcept {
        bool inside=true;for(unsigned i=0;i<n;++i)inside&=x[i]>=low-1e-10&&x[i]<=high+1e-10;
        if(inside)return true;
        if(depth==0||x[0]<low-1e-10||x[0]>high+1e-10||x[n-1]<low-1e-10||x[n-1]>high+1e-10)return false;
        std::array<double,6> left{},right{};left[0]=x[0];right[n-1]=x[n-1];
        for(unsigned level=1;level<n;++level){
            for(unsigned i=0;i<n-level;++i)x[i]=(x[i]+x[i+1])/2;
            left[level]=x[0];right[n-level-1]=x[n-level-1];
        }
        return hull_safe(left,n,low,high,depth-1)&&hull_safe(right,n,low,high,depth-1);
    }
    bool quintic_safe(const Limits& l,unsigned k)const noexcept {
        const double T=duration;
        std::array<double,6>b={initial.p,initial.p+initial.v*T/5,initial.p+2*initial.v*T/5+initial.a*T*T/20,goal,goal,goal};
        std::array<double,6>v{},a{},j{};
        for(unsigned i=0;i<5;++i)v[i]=5*(b[i+1]-b[i])/T;
        for(unsigned i=0;i<4;++i)a[i]=4*(v[i+1]-v[i])/T;
        for(unsigned i=0;i<3;++i)j[i]=3*(a[i+1]-a[i])/T;
        return hull_safe(v,5,l.vmin[k],l.vmax[k])&&hull_safe(a,4,l.amin[k],l.amax[k])&&hull_safe(j,3,-l.jerk[k],l.jerk[k])&&hull_safe(b,6,l.pmin[k],l.pmax[k]);
    }
};
}
