#include "endpoint_capture.hpp"
#include "fixed_a.hpp"
#include <cstdlib>
#include <iostream>
#include <new>
#include <random>
using namespace timed_aj;
static bool forbid_heap=false;
void* operator new(std::size_t n){if(forbid_heap)std::abort();if(auto p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void operator delete(void* p)noexcept{std::free(p);}
void operator delete(void* p,std::size_t)noexcept{std::free(p);}
void require(bool ok,const char* why){if(!ok){std::cerr<<why<<'\n';std::abort();}}
int main(){
    Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-4;l.pmax[j]=4;}fixed_a::apply_motion_limits(l);
    for(unsigned j=0;j<axes;++j){l.amax[j]=300*fixed_a::rad;l.amin[j]=-l.amax[j];l.jerk[j]=8000*fixed_a::rad;}
    std::mt19937 gen(9431);std::uniform_real_distribution<double> u(-1,1);
    forbid_heap=true;
    for(unsigned n=0;n<1500;++n){
        const Sample s{u(gen),u(gen)*1.2,u(gen)*l.amax[0]};const double goal=s.p+u(gen)*.5;
        EndpointCapture p;if(!p.plan(s,goal,.3*fixed_a::rad,l,0)){std::cerr<<"n="<<n<<" p="<<s.p<<" v="<<s.v<<" a="<<s.a<<" goal="<<goal<<"\n";require(false,"feasible capture not found");}
        const auto first=p.at(0);require(std::abs(first.p-s.p)<1e-12&&std::abs(first.v-s.v)<1e-12&&std::abs(first.a-s.a)<1e-10,"replan must preserve p/v/a");
        auto previous=first;
        for(double t=.0005;t<p.duration+.0005;t+=.0005){auto q=p.at(t);
            require(q.p>=l.pmin[0]-1e-9&&q.p<=l.pmax[0]+1e-9,"position limit");
            require(q.v>=l.vmin[0]-1e-9&&q.v<=l.vmax[0]+1e-9,"velocity limit");
            require(q.a>=l.amin[0]-1e-9&&q.a<=l.amax[0]+1e-9,"acceleration limit");
            require(std::abs(q.a-previous.a)<=l.jerk[0]*.0005+1e-8,"jerk limit");previous=q;
        }
        const auto end=p.at(p.duration+1);require(std::abs(end.p-goal)<=.3*fixed_a::rad+1e-12&&end.v==0&&end.a==0,"finite endpoint must be inside band and stopped");
    }
    EndpointCapture rest;require(rest.plan({0,0,0},0,.3*fixed_a::rad,l,0)&&rest.duration==0,"already-stopped hold");
    for(double direction:{-1.,1.}){EndpointCapture stop;require(stop.plan({0,direction*20*fixed_a::rad,0},0,3*fixed_a::rad,l,0)&&!stop.polynomial,"free stop");require(std::abs(stop.duration-(20./300+300./8000))<1e-12,"analytic free-stop duration");}
    EndpointCapture reversal;require(reversal.plan({0,.1*fixed_a::rad,-100*fixed_a::rad},0,.3*fixed_a::rad,l,0),"initial acceleration requires reversal");
    forbid_heap=false;std::cout<<"PASS 1500 random finite captures, continuous p/v/a, full trajectory limits, zero heap, free-stop analytics and reversal\n";
}
