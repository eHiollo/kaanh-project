#pragma once
#include "timed_types.hpp"
#include "endpoint_capture.hpp"

namespace timed_aj {
// All storage and work are bounded. No clocks, heap, locks, SDK calls or IO.
class Engine {
public:
    Vec p{},v{},a{},reference{},reference_v{},reference_a{};
    Limits limits{};
    State state=Awaiting;
    Reason reason=None;
    double input_dt=1.0/30,delay=.040,omega=30,dt=.004;
    double velocity_ff=0,acceleration_ff=0;
    // Zero retains the previous direct-reference feedforward behavior.
    double velocity_bandwidth_hz=0;
    // Optional C2 fade of dynamic feedforward, starting only when the selected
    // final point actually arrives. Reference/model time is never changed.
    double terminal_ff_time_s=0,terminal_ff_started_s=-1;
    double startup_ff_time_s=0;
    Vec estimated_velocity{},estimated_acceleration{};
    std::uint64_t jerk_limited_cycles=0,acceleration_limited_cycles=0,velocity_limited_cycles=0,reference_limited_cycles=0;
    unsigned lookahead=1;
    double started_s=0,anchor_s=0,model_s=-1;
    std::uint64_t next_index=0,final_index=0,consumed=0,constraint_cycles=0;
    bool capture_enabled=false,capture_always=false,capture_active=false,capture_was_waiting=false;
    double capture_tolerance=.3*std::acos(-1)/180,capture_elapsed=0;
    using CaptureValidator=bool(*)(void*,const Vec&,const Vec&)noexcept;
    CaptureValidator capture_validator=nullptr;void* capture_validator_context=nullptr;
    std::array<EndpointCapture,axes> captures{};
    unsigned capture_plans=0,capture_quintics=0;
    bool ended=false;
    bool hold_on_gap=false,waiting_for_input=false;
    double paused_s=0;
    std::uint64_t hold_count=0;
    double clock_pause_s(double now)const noexcept {
        return paused_s+(waiting_for_input?std::max(0.0,now-hold_started_s_):0.0);
    }
    bool hold_transition(double now)const noexcept {return delay>0&&waiting_for_input&&now<hold_started_s_+hold_transition_s_;}
    bool final_reference_reached()const noexcept {return ended&&!waiting_for_input&&state==Holding&&model_s>=final_index*input_dt;}

    void reset(const Vec& initial,const Limits& l,double now) noexcept {
        p=initial;v={};a={};reference=initial;reference_v={};reference_a={};limits=l;
        state=Awaiting;reason=None;started_s=now;anchor_s=0;model_s=-1;
        next_index=final_index=consumed=constraint_cycles=0;ended=false;
        estimated_velocity={};estimated_acceleration={};
        capture_active=false;capture_was_waiting=false;capture_elapsed=0;capture_plans=capture_quintics=0;
        terminal_ff_started_s=-1;
        waiting_for_input=false;paused_s=0;hold_count=0;resume_node_valid_=false;
        hold_index_=0;hold_started_s_=0;hold_start_v_={};hold_start_a_={};hold_position_={};
        jerk_limited_cycles=acceleration_limited_cycles=velocity_limited_cycles=reference_limited_cycles=0;
    }
    void brake(Reason why) noexcept {
        capture_active=false;
        if(state!=Stopped&&state!=Fault) {
            if(waiting_for_input){paused_s+=hold_elapsed_s_;waiting_for_input=false;}
            state=Braking;if(reason==None)reason=why;
        }
    }
    bool push(const Point& point) noexcept {
        if(state==Braking||state==Stopped||state==Fault||ended)return false;
        if(point.index!=next_index){brake(SequenceGap);return false;}
        for(unsigned j=0;j<axes;++j) {
            if(!std::isfinite(point.p[j])||point.p[j]<limits.pmin[j]||point.p[j]>limits.pmax[j]){brake(InvalidInput);return false;}
            if(next_index==0&&std::abs(point.p[j]-p[j])>.035){brake(InitialMismatch);return false;}
        }
        // A receiver burst must never overwrite points still needed by RT.
        const auto needed=model_s>0?static_cast<std::uint64_t>(model_s/input_dt):0;
        if(next_index>=needed+window-2){brake(QueueFull);return false;}
        points_[point.index%window]=point;
        if(next_index==0){anchor_s=point.received_ns*1e-9;state=Buffering;}
        if(point.final){ended=true;final_index=point.index;}
        capture_active=false;
        ++next_index;++consumed;return true;
    }
    void step(double now) noexcept {
        if(state==Stopped||state==Fault)return;
        // No first-target deadline. Hold the initial command until a point or
        // an explicit stop arrives; push() anchors model time to the first point.
        if(state==Awaiting)return;
        bool constrained=false;
        if(state!=Braking) {
          if(delay==0) {
            // Causal zero-buffer mode: no future point is required. The latest
            // received position is a ZOH reference; output p/v/a stays continuous
            // through the same bounded-jerk tracker. Backward node derivatives
            // feed only the persistent, band-limited velocity estimator.
            const auto k=next_index-1;
            const double age=now-points_[k%window].received_ns*1e-9;
            if(waiting_for_input&&k!=hold_index_) {
                paused_s+=std::max(0.0,now-hold_started_s_);
                waiting_for_input=false;
            }
            if(!ended&&age>=input_dt+dt&&!waiting_for_input) {
                hold_index_=k;hold_started_s_=points_[k%window].received_ns*1e-9+input_dt+dt;
                waiting_for_input=true;++hold_count;
            }
            hold_elapsed_s_=waiting_for_input?std::max(0.0,now-hold_started_s_):0;
            model_s=k*input_dt;
            state=(waiting_for_input||ended)?Holding:Tracking;
            for(unsigned j=0;j<axes;++j) {
                const auto last=node(k,j);
                reference[j]=last.p;
                reference_v[j]=(waiting_for_input||ended)?0:last.v;
                reference_a[j]=(waiting_for_input||ended)?0:last.a;
                constrained|=reference_v[j]<limits.vmin[j]||reference_v[j]>limits.vmax[j]||reference_a[j]<limits.amin[j]||reference_a[j]>limits.amax[j];
            }
          } else if(waiting_for_input) {
            hold_reference(now);
            if(!hold_transition(now)&&next_index>hold_index_+lookahead){
                const double shift=std::max(0.0,now-anchor_s-delay-hold_index_*input_dt);
                anchor_s+=shift;paused_s+=shift;waiting_for_input=false;
                resume_node_index_=hold_index_;resume_node_valid_=true;state=Tracking;
            }
          } else {
            model_s=now-anchor_s-delay;
            if(model_s<0) {
                reference=points_[0].p;reference_v={};reference_a={};
            } else if(ended&&model_s>=final_index*input_dt) {
                reference=points_[final_index%window].p;reference_v={};reference_a={};state=Holding;
            } else {
                const auto k=static_cast<std::uint64_t>(model_s/input_dt);
                const auto need=ended?std::min(k+lookahead,final_index):k+lookahead;
                if(next_index<=need){
                    if(hold_on_gap&&lookahead==1){
                        hold_index_=next_index-1;hold_position_=points_[hold_index_%window].p;
                        for(unsigned j=0;j<axes;++j){const auto end=node(hold_index_,j);hold_start_v_[j]=end.v;hold_start_a_[j]=end.a;}
                        hold_started_s_=anchor_s+delay+hold_index_*input_dt;
                        waiting_for_input=true;++hold_count;hold_reference(now);
                    }else brake(Underrun);
                }
                else {
                    state=Tracking;
                    const double u=std::clamp((model_s-k*input_dt)/input_dt,0.0,1.0);
                    for(unsigned j=0;j<axes;++j) {
                        const auto left=node(k,j),right=node(k+1,j);
                        const auto ref=quintic(left.p,left.v,left.a,right.p,right.v,right.a,input_dt,u);
                        reference[j]=ref.p;reference_v[j]=ref.v;reference_a[j]=ref.a;
                        constrained|=ref.v<limits.vmin[j]||ref.v>limits.vmax[j]||ref.a<limits.amin[j]||ref.a>limits.amax[j];
                    }
                }
            }
          }
          if(waiting_for_input)for(unsigned j=0;j<axes;++j)
              constrained|=reference_v[j]<limits.vmin[j]||reference_v[j]>limits.vmax[j]||reference_a[j]<limits.amin[j]||reference_a[j]>limits.amax[j];
        }
        if(constrained)++reference_limited_cycles;
        // Exact ZOH update of a critically damped two-pole velocity estimator.
        // State persists across every packet and block boundary. No noisy
        // packet-to-packet difference is applied directly to the tracker.
        // Parameter is the -3dB bandwidth of the complete two-pole filter.
        const double bandwidth=2*std::acos(-1)*velocity_bandwidth_hz/std::sqrt(std::sqrt(2.0)-1);
        const double decay=velocity_bandwidth_hz>0?std::exp(-bandwidth*dt):0;
        double ff_scale=1,ff_scale_derivative=0;
        if(startup_ff_time_s>0) {
            const double u=std::clamp(model_s/startup_ff_time_s,0.0,1.0);
            ff_scale=u*u*u*(10+u*(-15+6*u));
            ff_scale_derivative=30*u*u*(1-u)*(1-u)/startup_ff_time_s;
        }
        if(terminal_ff_time_s>0&&ended) {
            if(terminal_ff_started_s<0)terminal_ff_started_s=now;
            const double u=std::clamp((now-terminal_ff_started_s)/terminal_ff_time_s,0.0,1.0);
            const double end_scale=1-u*u*u*(10+u*(-15+6*u));
            ff_scale_derivative=ff_scale_derivative*end_scale-ff_scale*30*u*u*(1-u)*(1-u)/terminal_ff_time_s;
            ff_scale*=end_scale;
        }
        bool use_capture=capture_enabled&&state!=Braking&&(capture_always||waiting_for_input||ended);
        if(use_capture){
            if(!capture_active||(waiting_for_input&&!capture_was_waiting)){
                double tolerance=(waiting_for_input||ended)?capture_tolerance:0;
                bool accepted=false;
                for(unsigned attempt=0;attempt<5;++attempt){
                    bool planned=true;Vec endpoint{};
                    for(unsigned j=0;j<axes;++j){
                        if(!captures[j].plan({p[j],v[j],a[j]},reference[j],tolerance,limits,j)){planned=false;break;}
                        endpoint[j]=captures[j].goal;++capture_plans;capture_quintics+=captures[j].polynomial;
                    }
                    if(planned&&(!capture_validator||capture_validator(capture_validator_context,reference,endpoint))){accepted=true;break;}
                    if(!capture_validator||tolerance==0)break;
                    tolerance=attempt>=3?0:tolerance*.5;
                }
                if(!accepted){brake(CaptureInfeasible);use_capture=false;}
                if(use_capture){capture_elapsed=0;capture_active=true;}
            }
            if(use_capture)capture_elapsed+=dt;
        }
        capture_was_waiting=waiting_for_input;
        bool quiet=true,jlimited=false,alimited=false,vlimited=false;
        for(unsigned j=0;j<axes;++j) {
            const double jerk=limits.jerk[j];
            if(velocity_bandwidth_hz>0) {
                const double error=estimated_velocity[j]-reference_v[j];
                const double auxiliary=estimated_acceleration[j]+bandwidth*error;
                estimated_velocity[j]=reference_v[j]+(error+auxiliary*dt)*decay;
                estimated_acceleration[j]=(estimated_acceleration[j]-bandwidth*auxiliary*dt)*decay;
            } else {estimated_velocity[j]=reference_v[j];estimated_acceleration[j]=reference_a[j];}
            if(use_capture){
                const auto s=captures[j].at(capture_elapsed);p[j]=s.p;v[j]=s.v;a[j]=s.a;
                if(!std::isfinite(p[j])||p[j]<limits.pmin[j]||p[j]>limits.pmax[j]){state=Fault;reason=PositionLimit;}
                continue;
            }
            // Third-order critically damped tracking, with jerk as the control
            // input. Acceleration slewing after a second-order PD controller
            // adds unmodelled lag and can create a saturated limit cycle.
            const double desired_jerk=state==Braking?-400*v[j]-40*a[j]:
                omega*omega*omega*(reference[j]-p[j])+3*omega*omega*(velocity_ff*ff_scale*estimated_velocity[j]-v[j])+3*omega*(acceleration_ff*(ff_scale*estimated_acceleration[j]+ff_scale_derivative*estimated_velocity[j])-a[j]);
            double lo=std::max(-jerk,(limits.amin[j]-a[j])/dt);
            double hi=std::min(jerk,(limits.amax[j]-a[j])/dt);
            const double jerk_only=std::clamp(desired_jerk,-jerk,jerk);
            jlimited|=std::abs(desired_jerk-jerk_only)>1e-10;
            alimited|=jerk_only<lo-1e-10||jerk_only>hi+1e-10;
            // Preserve velocity viability: leave enough velocity margin to
            // unwind acceleration at the allowed jerk in subsequent cycles.
            // Also bound an interior velocity extremum when a crosses zero.
            auto upper=[&](double command) noexcept {
                const double na=a[j]+command*dt,nv=v[j]+a[j]*dt+command*dt*dt/2;
                double value=nv+std::max(na,0.0)*std::max(na,0.0)/(2*jerk);
                if(a[j]>0&&na<0)value=std::max(value,v[j]-a[j]*a[j]/(2*command));
                return value;
            };
            auto lower=[&](double command) noexcept {
                const double na=a[j]+command*dt,nv=v[j]+a[j]*dt+command*dt*dt/2;
                double value=nv-std::min(na,0.0)*std::min(na,0.0)/(2*jerk);
                if(a[j]<0&&na>0)value=std::min(value,v[j]-a[j]*a[j]/(2*command));
                return value;
            };
            if(upper(hi)>limits.vmax[j]) {
                vlimited=true;
                double left=lo,right=hi;
                for(unsigned n=0;n<24;++n){const double mid=(left+right)/2;if(upper(mid)<=limits.vmax[j])left=mid;else right=mid;}
                hi=left;
            }
            if(lower(lo)<limits.vmin[j]) {
                vlimited=true;
                double left=lo,right=hi;
                for(unsigned n=0;n<24;++n){const double mid=(left+right)/2;if(lower(mid)>=limits.vmin[j])right=mid;else left=mid;}
                lo=right;
            }
            const double jcmd=std::clamp(desired_jerk,lo,hi),da=jcmd*dt;
            constrained|=std::abs(jcmd-desired_jerk)>1e-10;
            p[j]+=v[j]*dt+a[j]*dt*dt/2+jcmd*dt*dt*dt/6;
            v[j]+=a[j]*dt+jcmd*dt*dt/2;a[j]+=da;
            if(!std::isfinite(p[j])||p[j]<limits.pmin[j]||p[j]>limits.pmax[j]){state=Fault;reason=PositionLimit;}
            quiet&=std::abs(v[j])<1e-5&&std::abs(a[j])<1e-4;
        }
        if(constrained)++constraint_cycles;
        if(jlimited)++jerk_limited_cycles;
        if(alimited)++acceleration_limited_cycles;
        if(vlimited)++velocity_limited_cycles;
        if(state==Braking&&quiet){v={};a={};state=Stopped;}
    }
private:
    std::array<Point,window> points_{};
    static constexpr double hold_transition_s_=.040;
    std::uint64_t hold_index_=0,resume_node_index_=0;
    bool resume_node_valid_=false;
    double hold_started_s_=0,hold_elapsed_s_=0;
    Vec hold_position_{},hold_start_v_{},hold_start_a_{};
    void hold_reference(double now)noexcept {
        state=Holding;model_s=hold_index_*input_dt;
        hold_elapsed_s_=std::max(0.0,now-hold_started_s_);
        const double u=std::clamp((now-hold_started_s_)/hold_transition_s_,0.0,1.0);
        for(unsigned j=0;j<axes;++j){
            if(u>=1){reference[j]=hold_position_[j];reference_v[j]=0;reference_a[j]=0;}
            else {const auto r=quintic(hold_position_[j],hold_start_v_[j],hold_start_a_[j],hold_position_[j],0,0,hold_transition_s_,u);
                reference[j]=r.p;reference_v[j]=r.v;reference_a[j]=r.a;}
        }
    }
    Sample node(std::uint64_t k,unsigned j) const noexcept {
        const double p0=points_[k%window].p[j];
        if(k==0||(ended&&k==final_index)||(resume_node_valid_&&k==resume_node_index_))return {p0,0,0};
        if(lookahead==1) {
            // Derivatives are fixed when this node arrives. Adjacent segments
            // share p/v/a without waiting for a second future point.
            const double prev=points_[(k-1)%window].p[j];
            if(k==1)return {p0,(p0-prev)/input_dt,0};
            const double older=points_[(k-2)%window].p[j];
            return {p0,(3*p0-4*prev+older)/(2*input_dt),(p0-2*prev+older)/(input_dt*input_dt)};
        }
        const double prev=points_[(k-1)%window].p[j],next=points_[(k+1)%window].p[j];
        return {p0,(next-prev)/(2*input_dt),(next-2*p0+prev)/(input_dt*input_dt)};
    }
};
}
