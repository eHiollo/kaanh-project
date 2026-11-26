// SDK Plan for real or virtual joints. Registration never enables or moves axes.
#include "aris.hpp"
#include "kaanh/middleware/shell.hpp"
#include "kaanh/robot/robot.hpp"
#include "kaanhbot/robot/system_sema.hpp"
#include "timed_core.hpp"
#include "fixed_a.hpp"
#include "test_motion.hpp"
#include "ee_kinematics.hpp"
#include "joint_status.hpp"
#include "recording_writer.hpp"
#include <atomic>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <dlfcn.h>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <thread>
#include <stdexcept>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <poll.h>
#include <unistd.h>
#include <time.h>

namespace timed_aj {
using CS=aris::server::ControlServer;
using Json=nlohmann::json;
static_assert(std::atomic<double>::is_always_lock_free);
inline std::int64_t clock_ns() noexcept {timespec t{};clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1000000000LL+t.tv_nsec;}
template<class T>T next_symbol(const char* name){auto p=reinterpret_cast<T>(dlsym(RTLD_NEXT,name));if(!p)throw std::runtime_error(name);return p;}
constexpr unsigned queue_capacity=1024,trace_capacity=150000,event_capacity=30000;
struct Cycle {
    std::int64_t ns=0,cost_ns=0;
    std::uint64_t count=0,consumed=0,depth=0,constraints=0;
    int state=0,reason=0;double model_s=0;
    Vec reference{},p{},v{},a{},feedback{};
    bool waiting=false,transition=false,ended=false,final_reference=false;
    double pause_s=0;std::uint64_t holds=0;
};
struct Receipt { std::int64_t ns=0,end_ns=0;std::uint64_t stream=0,index=0;int accepted=0;Vec p{}; };
struct EeReceipt {std::int64_t ns=0,end_ns=0,ik_ns=0;std::uint64_t index=0;int reason=0;EePoses poses{};};
struct TraceDump {
    std::string prefix;
    bool all_virtual=false,ee_mode=false;
    std::vector<Cycle> cycles;
    std::vector<Receipt> events;
    std::vector<EeReceipt> ee_events;
    Json meta;
    void write(){
        std::ofstream out(prefix+"_cycles.csv");out<<std::setprecision(17);
        out<<"monotonic_ns,cost_ns,count,state,reason,model_s,consumed,queue_depth,constraint_cycles";
        for(auto key:{"reference","target","velocity","acceleration",all_virtual?"virtual_feedback":"actual_feedback"})for(unsigned j=0;j<axes;++j)out<<','<<key<<j;
        out<<",waiting_for_input,hold_transition,end_received,final_reference_reached,pause_s,hold_count\n";
        for(unsigned i=0;i<cycles.size();++i){const auto& c=cycles[i];
            out<<c.ns<<','<<c.cost_ns<<','<<c.count<<','<<c.state<<','<<c.reason<<','<<c.model_s<<','<<c.consumed<<','<<c.depth<<','<<c.constraints;
            for(auto vec:{c.reference,c.p,c.v,c.a,c.feedback})for(double value:vec)out<<','<<value;
            out<<','<<c.waiting<<','<<c.transition<<','<<c.ended<<','<<c.final_reference<<','<<c.pause_s<<','<<c.holds<<'\n';}
        std::ofstream ev(prefix+"_events.csv");ev<<std::setprecision(17)<<"monotonic_ns,end_ns,stream_id,index,accepted";
        for(unsigned j=0;j<axes;++j)ev<<",pos"<<j;ev<<'\n';
        for(unsigned i=0;i<events.size();++i){const auto& e=events[i];ev<<e.ns<<','<<e.end_ns<<','<<e.stream<<','<<e.index<<','<<e.accepted;for(double p:e.p)ev<<','<<p;ev<<'\n';}
        if(ee_mode){
            std::ofstream ee(prefix+"_ee_events.csv");ee<<std::setprecision(17)<<"monotonic_ns,end_ns,ik_ns,index,reason";
            for(unsigned i=0;i<2;++i)for(unsigned j=0;j<7;++j)ee<<",ee"<<i<<"_"<<j;ee<<'\n';
            for(unsigned i=0;i<ee_events.size();++i){const auto& e=ee_events[i];ee<<e.ns<<','<<e.end_ns<<','<<e.ik_ns<<','<<e.index<<','<<e.reason;for(auto pose:e.poses)for(double x:pose)ee<<','<<x;ee<<'\n';}
        }
        std::ofstream info(prefix+"_status.json");info<<meta.dump(2)<<'\n';
        if(!out||!ev||!info)throw std::runtime_error("timed recording write failed");
    }
};
void finish_service();
struct Service {
    std::atomic<bool> active{false},ready{false},accept{false},running{false};
    std::atomic<std::uint64_t> stream{0},last_stream{0},head{0},tail{0},received{0},rejected{0},duplicates{0};
    std::atomic<unsigned> stop{0},state{Stopped},reason{None};
    std::atomic<std::uint64_t> consumed{0},constraint_cycles{0};
    std::atomic<double> model_s{-1};
    std::atomic<unsigned> input_mode{0},input_points{0};
    std::atomic<bool> cfg_ee{false},ee_capture_complete{false};
    std::shared_ptr<EeKinematics> ee_context; // NRT only, protected by inbound.
    std::array<EeReceipt,event_capacity> ee_events{};
    std::atomic<unsigned> ee_event_count{0};
    std::array<std::atomic<double>,axes> command_q{},command_v{};
    std::atomic<std::uint64_t> command_version{0};
    std::atomic<double> input_scale{1};
    std::atomic<double> cfg_omega{25},cfg_vf{.8},cfg_af{0},cfg_bandwidth{3},cfg_terminal{.04},cfg_startup{0},cfg_delay{fixed_a::delay},cfg_jerk{12000};
    std::atomic<bool> cfg_locked{true},cfg_fixed_limits{true};
    std::atomic<unsigned> cfg_capture_mode{2};std::atomic<double> cfg_endpoint_tolerance{.5};
    std::atomic<bool> waiting_for_input{false},hold_transition{false},end_received{false},final_reference{false};
    std::atomic<double> pause_s{0};std::atomic<std::uint64_t> hold_count{0};
    std::array<std::atomic<double>,axes> cfg_vmin{},cfg_vmax{},cfg_amin{},cfg_amax{},cfg_jmax{};
    std::array<std::atomic<bool>,axes> virtual_axes{};
    std::atomic<bool> all_virtual{true},any_virtual{true};
    std::atomic<unsigned> udp_port{10000};
    std::string udp_bind_address="0.0.0.0";
    std::array<Point,queue_capacity> queue{};
    std::array<Cycle,trace_capacity> cycles{};
    std::array<Receipt,event_capacity> events{};
    std::atomic<unsigned> cycle_count{0},event_count{0};
    int fd=-1;
    RecordingWriter recorder;
    std::mutex inbound; // NRT receiver/prepare/collect only; never used by RT.
    std::thread worker;
    Service(){Engine e;fixed_a::apply_motion_limits(e.limits);fixed_a::apply_capture_fast(e);record_limits(e.limits);}
    void record_limits(const Limits& l){
        for(unsigned j=0;j<axes;++j){cfg_vmin[j]=l.vmin[j];cfg_vmax[j]=l.vmax[j];cfg_amin[j]=l.amin[j];cfg_amax[j]=l.amax[j];cfg_jmax[j]=l.jerk[j];}
    }
    // NRT only, with inbound locked. Internal session tags reject delayed old
    // packets even if the receiver already fetched one before this cleanup.
    void clear_pending(){
        tail.store(head.load(),std::memory_order_release);
        if(fd>=0){char discarded[4096];for(unsigned i=0;i<queue_capacity;++i)
            if(recv(fd,discarded,sizeof(discarded),MSG_DONTWAIT)<0)break;}
    }
    void receive_loop() {
        char bytes[4096];std::uint64_t current=0,expected=0;
        while(running.load()) {
            pollfd item{fd,POLLIN,0};if(poll(&item,1,20)<=0)continue;
            const auto size=recv(fd,bytes,sizeof(bytes),0);if(size<=0)continue;
            const auto stamp=clock_ns();
            std::lock_guard<std::mutex> lock(inbound);
            try {
                auto doc=Json::parse(bytes,bytes+size);
                if(!doc.at("stream_id").is_number_unsigned()||!doc.at("index").is_number_unsigned())throw std::runtime_error("stream/index must be unsigned integers");
                const auto sid=doc.at("stream_id").get<std::uint64_t>();
                const auto idx=doc.at("index").get<std::uint64_t>();
                if(!accept.load(std::memory_order_acquire)||sid!=stream.load()){++rejected;continue;}
                if(current!=sid){current=sid;expected=0;}
                if(idx<expected){++duplicates;continue;}
                if(idx>expected){stop=SequenceGap;accept=false;++rejected;continue;}
                Point point;point.stream=sid;point.index=idx;point.received_ns=stamp;point.final=doc.value("final",false);
                if(cfg_ee.load()){
                    EePoses poses{};int failure=InvalidInput;std::int64_t ik_ns=0;
                    try{
                        if(doc.contains("position_rad")||doc.at("frame")!="wobj0"||doc.at("tool")!=ee_tool_name)throw std::runtime_error("EE frame/tool mismatch");
                        const auto& values=doc.at("pose_m_quat");
                        if(!values.is_array()||values.size()!=2)throw std::runtime_error("expected two EE poses");
                        for(unsigned i=0;i<2;++i){if(!values[i].is_array()||values[i].size()!=7)throw std::runtime_error("expected xyz plus xyzw");for(unsigned j=0;j<7;++j)poses[i][j]=values[i][j].get<double>();}
                        const auto begin=clock_ns();failure=ee_context?ee_context->solve(poses,point.p):IkFailure;ik_ns=clock_ns()-begin;
                    }catch(...){failure=InvalidInput;}
                    const auto k=ee_event_count.fetch_add(1);if(k<event_capacity)ee_events[k]={stamp,clock_ns(),ik_ns,idx,failure,poses};
                    if(failure){stop=failure;accept=false;++rejected;continue;}
                }else{
                    if(doc.contains("pose_m_quat"))throw std::runtime_error("EE packet requires timed_ee");
                    const auto& values=doc.at("position_rad");
                    if(!values.is_array()||values.size()!=axes)throw std::runtime_error("expected position_rad[12]");
                    for(unsigned j=0;j<axes;++j){point.p[j]=values[j].get<double>();if(!std::isfinite(point.p[j]))throw std::runtime_error("non-finite joint");}
                }
                const auto h=head.load(std::memory_order_relaxed),t=tail.load(std::memory_order_acquire);
                if(h-t>=queue_capacity){stop=QueueFull;accept=false;++rejected;continue;}
                queue[h%queue_capacity]=point;head.store(h+1,std::memory_order_release);
                ++expected;++received;
                auto i=event_count.fetch_add(1);if(i<event_capacity)events[i]={stamp,clock_ns(),sid,idx,1,point.p};
                if(point.final)accept=false;
            } catch(...) {++rejected;}
        }
    }
    void start() {
        if(running.load())return;
        // Port 0 is useful for the offline registration test. Field default is 10000.
        if(const char* port=std::getenv("TIMED_AJ_UDP_PORT")) {
            char* end=nullptr;const auto value=std::strtoul(port,&end,10);
            if(!*port||*end||value>65535)throw std::runtime_error("invalid TIMED_AJ_UDP_PORT");
            udp_port=static_cast<unsigned>(value);
        }
        if(const char* host=std::getenv("TIMED_AJ_BIND_ADDRESS"))udp_bind_address=host;
        sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(udp_port.load());
        if(inet_pton(AF_INET,udp_bind_address.c_str(),&address.sin_addr)!=1)throw std::runtime_error("invalid TIMED_AJ_BIND_ADDRESS: expected IPv4 address");
        fd=socket(AF_INET,SOCK_DGRAM,0);if(fd<0)throw std::runtime_error("timed UDP socket failed");
        if(bind(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))<0){
            const auto reason=std::string(std::strerror(errno));close(fd);fd=-1;
            throw std::runtime_error("timed UDP bind failed at "+udp_bind_address+":"+std::to_string(udp_port.load())+": "+reason+"; existing process untouched");
        }
        socklen_t length=sizeof(address);if(getsockname(fd,reinterpret_cast<sockaddr*>(&address),&length)==0)udp_port=ntohs(address.sin_port);
        for(auto& row:cycles)row.ns=0;
        running=true;worker=std::thread([this]{receive_loop();});std::atexit(finish_service);
    }
    bool pop(Point& p) noexcept {
        const auto t=tail.load(std::memory_order_relaxed),h=head.load(std::memory_order_acquire);
        if(t==h)return false;p=queue[t%queue_capacity];tail.store(t+1,std::memory_order_release);return true;
    }
    Json status() const {
        Json flags=Json::array();for(const auto& flag:virtual_axes)flags.push_back(flag.load());
        Json vmin=Json::array(),vmax=Json::array(),amin=Json::array(),amax=Json::array(),jmax=Json::array();
        for(unsigned j=0;j<axes;++j){vmin.push_back(cfg_vmin[j].load()/fixed_a::rad);vmax.push_back(cfg_vmax[j].load()/fixed_a::rad);amin.push_back(cfg_amin[j].load()/fixed_a::rad);amax.push_back(cfg_amax[j].load()/fixed_a::rad);jmax.push_back(cfg_jmax[j].load()/fixed_a::rad);}
        return Json{{"ret_code",0},{"recording_pending",recorder.pending.load()},{"recording_errors",recorder.errors.load()},{"implementation",cfg_ee.load()?"joint_tracking.TimedEe":"joint_tracking.TimedAj"},{"control_space",cfg_ee.load()?"ee":"joint"},{"udp_port",udp_port.load()},{"udp_bind_address",udp_bind_address},
            {"parameter_policy",(cfg_capture_mode.load()&&input_mode.load()!=0)?"test_endpoint_capture":cfg_locked.load()?"fixed_A":"test_or_init"},
            {"tracking_profile",cfg_capture_mode.load()==2?"capture_fast":cfg_capture_mode.load()==1?"capture_hold":"legacy_tracker"},
            {"gap_policy",cfg_locked.load()?"hold_and_resume":"brake"},
            {"reference_policy",cfg_capture_mode.load()==2?"finite_endpoint_capture":cfg_delay.load()==0?"causal_latest_target":"buffered_quintic"},
            {"waiting_for_input",waiting_for_input.load()},{"hold_transition",hold_transition.load()},
            {"end_received",end_received.load()},{"final_reference_reached",final_reference.load()},
            {"pause_s",pause_s.load()},{"hold_count",hold_count.load()},
            {"motion_limits",{{"source",(cfg_capture_mode.load()&&input_mode.load()!=0)?"test_endpoint_capture":cfg_fixed_limits.load()?"fixed_A":"motor_configuration"},{"velocity_min_deg_s",vmin},{"velocity_max_deg_s",vmax},{"acceleration_min_deg_s2",amin},{"acceleration_max_deg_s2",amax},{"jerk_max_deg_s3",jmax}}},
            {"input_source",input_mode.load()==0?"udp":input_mode.load()==1?"sample30":input_mode.load()==2?"constructed_long":input_mode.load()==4?"sample30_ee_fk_ik":"init"},
            {"stop_requested",stop.load()!=None},{"input_points",input_points.load()},{"input_scale",input_scale.load()},
            {"feedback_source",all_virtual.load()?"virtual":any_virtual.load()?"mixed":"real"},{"virtual_axes",flags},
            {"parameters",{{"omega",cfg_omega.load()},{"velocity_ff",cfg_vf.load()},{"acceleration_ff",cfg_af.load()},
                {"endpoint_capture_mode",cfg_capture_mode.load()},{"endpoint_tolerance_deg",cfg_endpoint_tolerance.load()},{"velocity_bandwidth_hz",cfg_bandwidth.load()},{"terminal_ff_time_s",cfg_terminal.load()},
                {"startup_ff_time_s",cfg_startup.load()},{"delay_s",cfg_delay.load()},{"jerk_deg_s3",cfg_jerk.load()}}},
            {"active",active.load()},{"ready",ready.load()},{"accepting",accept.load()},
            {"stream_id",stream.load()},{"state",state.load()},{"reason",reason.load()},
            {"received",received.load()},{"rejected",rejected.load()},{"duplicates",duplicates.load()},
            {"consumed",consumed.load()},{"queue_depth",head.load()-tail.load()},
            {"model_s",model_s.load()},{"constraint_cycles",constraint_cycles.load()}};
    }
    Json ee_status(){
        std::lock_guard<std::mutex> lock(inbound);auto result=status();
        result["pose_convention"]="xyz_m_quaternion_xyzw";result["frame"]="wobj0";result["tool"]=ee_tool_name;
        result["ee_order"]={"physical_right_ee0","physical_left_ee1"};
        result["path_policy"]="per_target_ik_then_capture_fast_joint_tracking";
        result["cartesian_line_guaranteed"]=false;result["max_joint_target_step_rad"]=.35;
        if(ee_context&&cfg_ee.load()){
            Vec q{},v{};bool valid=false;
            for(unsigned retry=0;retry<64;++retry){
                const auto seq=command_version.load(std::memory_order_acquire);if(seq&1)continue;
                for(unsigned j=0;j<axes;++j){q[j]=command_q[j].load();v[j]=command_v[j].load();}
                if(seq==command_version.load(std::memory_order_acquire)){valid=true;break;}
            }
            if(!valid)throw std::runtime_error("EE command snapshot busy");
            const auto actual=ee_context->forward(q);result["command_pose_m_quat"]=actual;
            result["goal_pose_m_quat"]=ee_context->pose_goal;
            result["ee_endpoint_policy"]="bounded_cartesian_capture";
            result["endpoint_capture_complete"]=ee_capture_complete.load();
            result["endpoint_position_tolerance_m"]=EeKinematics::position_tolerance_m;
            result["endpoint_orientation_tolerance_rad"]=EeKinematics::orientation_tolerance_rad;
            std::array<double,2> position_error{},orientation_error{};
            for(unsigned i=0;i<2;++i){
                double p2=0,dot=0;for(unsigned j=0;j<3;++j)p2+=std::pow(actual[i][j]-ee_context->pose_goal[i][j],2);
                for(unsigned j=3;j<7;++j)dot+=actual[i][j]*ee_context->pose_goal[i][j];
                position_error[i]=std::sqrt(p2);orientation_error[i]=2*std::acos(std::clamp(std::abs(dot),0.,1.));
            }
            result["endpoint_position_error_m"]=position_error;result["endpoint_orientation_error_rad"]=orientation_error;
            result["command_joint_rad"]=q;result["command_joint_velocity_rad_s"]=v;result["joint_goal_rad"]=ee_context->goal;
            result["ee_pose_source"]="command_fk";
        }
        return ee_startup_status(std::move(result));
    }
    void dump() {
        const char* root=std::getenv("TIMED_AJ_RECORD_DIR");if(!root)return;
        // Called after RT stopped, with the producer excluded. Copy only used rows;
        // subsequent streams can reuse the original preallocated buffers immediately.
        auto snapshot=std::make_shared<TraceDump>();
        snapshot->prefix=std::string(root)+"/stream_"+std::to_string(stream.load());
        snapshot->all_virtual=all_virtual.load();snapshot->ee_mode=cfg_ee.load();
        snapshot->cycles.assign(cycles.begin(),cycles.begin()+std::min(cycle_count.load(),trace_capacity));
        snapshot->events.assign(events.begin(),events.begin()+std::min(event_count.load(),event_capacity));
        if(snapshot->ee_mode)snapshot->ee_events.assign(ee_events.begin(),ee_events.begin()+std::min(ee_event_count.load(),event_capacity));
        auto& meta=snapshot->meta;meta=status();meta["active"]=false;meta["virtual_feedback"]=snapshot->all_virtual;meta["production_feedback_valid"]=false;
        meta["feedback_note"]="Raw actualPos samples; bus/PDO validity is owned by the independent production recorder.";
        meta["overflow"]=cycle_count.load()>trace_capacity||event_count.load()>event_capacity;
        recorder.submit([snapshot]{snapshot->write();});
    }
    void shutdown(){running=false;if(worker.joinable())worker.join();recorder.close();}

};
Service& service(){static Service* s=new Service;return *s;}
void finish_service(){service().shutdown();}
struct Runtime {std::shared_ptr<EeKinematics> ee_endpoint_model;Engine engine;bool initialized=false,internal=false;TestFeed feed;};

class TimedAj:public aris::core::CloneObject<TimedAj,aris::plan::Plan> {
protected:
    std::shared_ptr<Runtime> run_;
public:
    TimedAj() {
        setName("timed_aj");
        aris::core::fromXmlString(command(),fixed_a::command_xml);
    }
    void prepareNrt() override {
        const auto requested=uint64Param("stream_id"),lookahead=uint64Param("lookahead");
        const auto id=requested?requested:service().last_stream.load()+1;
        const auto input_dt=doubleParam("input_dt"),delay=doubleParam("delay"),omega=doubleParam("omega"),jerk=doubleParam("jerk"),vf=doubleParam("velocity_ff"),af=doubleParam("acceleration_ff"),bandwidth=doubleParam("velocity_bandwidth"),terminal=doubleParam("terminal_ff_time"),startup=doubleParam("startup_ff_time");
        if(!fixed_a::compatible(input_dt,delay,lookahead,omega,jerk,vf,af,bandwidth,terminal,startup))
            throw std::runtime_error("timed_aj is fixed to tested A; only stream_id and delay=0/0.04 may vary");
        configure(id,fixed_a::input_dt,delay,fixed_a::lookahead,fixed_a::omega,fixed_a::jerk,
                  fixed_a::velocity_ff,fixed_a::acceleration_ff,fixed_a::bandwidth,fixed_a::terminal,fixed_a::startup,true,true);
        if(delay==0){
            fixed_a::apply_capture_fast(run_->engine);
            auto& s=service();s.cfg_capture_mode=2;s.cfg_endpoint_tolerance=.5;s.cfg_jerk=12000;s.record_limits(run_->engine.limits);
        }
    }
protected:
    void requireReady(){
        auto& robot=kaanh::robot::Robot::instanceInCs();
        if(robot.robotOpMode()!=kaanh::robot::RobotOpMode::kManual||robot.robotActivate()!=kaanh::robot::RobotActivate::kEnabled||robot.robotStatus()!=kaanh::robot::RobotStatus::kNormal||robot.robotMotion()!=kaanh::robot::RobotMotion::kStopped)throw std::runtime_error("timed tracking requires Manual/manual_en/Normal/Stopped");
    }
    void configure(std::uint64_t id,double input_dt,double delay,std::uint64_t lookahead,double omega,double jerk,double vf,double af,double bandwidth,double terminal,double startup,bool fixed_limits=false,bool locked=false){
        auto& s=service();
        if(id==0||id<=s.last_stream.load())throw std::runtime_error("stream_id must increase after restart");
        if(!std::isfinite(input_dt)||input_dt<.004||input_dt>.1||!std::isfinite(delay)||(lookahead!=1&&lookahead!=2)||(delay!=0&&delay<lookahead*input_dt+.004)||delay>.5||!std::isfinite(omega)||omega<5||omega>60||!std::isfinite(jerk)||jerk<100||jerk>20000||!std::isfinite(vf)||vf<0||vf>1||!std::isfinite(af)||af<0||af>1||!std::isfinite(bandwidth)||bandwidth<0||bandwidth>20||!std::isfinite(terminal)||(terminal!=0&&(terminal<.02||terminal>.3))||!std::isfinite(startup)||(startup!=0&&(startup<.02||startup>.3)))throw std::runtime_error("invalid timed tracking parameters");
        requireReady();
        auto run=std::make_shared<Runtime>();
        run->engine.lookahead=static_cast<unsigned>(lookahead);run->engine.input_dt=input_dt;run->engine.delay=delay;run->engine.omega=omega;run->engine.velocity_ff=vf;run->engine.acceleration_ff=af;run->engine.velocity_bandwidth_hz=bandwidth;run->engine.terminal_ff_time_s=terminal;run->engine.startup_ff_time_s=startup;
        run->engine.hold_on_gap=locked;
        for(unsigned j=0;j<axes;++j){auto& m=controller()->motorPool()[j];auto& l=run->engine.limits;
            l.pmin[j]=m.minPos();l.pmax[j]=m.maxPos();
            if(!fixed_limits){l.vmin[j]=m.minVel()*.9;l.vmax[j]=m.maxVel()*.9;l.amin[j]=m.minAcc()*.9;l.amax[j]=m.maxAcc()*.9;l.jerk[j]=jerk*fixed_a::rad;}}
        if(fixed_limits)fixed_a::apply_motion_limits(run->engine.limits);
        motorOptions().resize(controller()->motorPool().size());for(auto& option:motorOptions())option|=USE_TARGET_POS;
        std::lock_guard<std::mutex> lock(s.inbound);
        bool idle=false;if(!s.active.compare_exchange_strong(idle,true))throw std::runtime_error("timed tracking already active");
        run_=std::move(run);s.input_mode=0;s.input_points=0;s.input_scale=1;s.accept=false;s.ready=false;s.stop=0;s.state=Awaiting;s.reason=None;s.received=0;s.rejected=0;s.duplicates=0;s.consumed=0;s.constraint_cycles=0;
        s.cfg_omega=omega;s.cfg_vf=vf;s.cfg_af=af;s.cfg_bandwidth=bandwidth;s.cfg_terminal=terminal;s.cfg_startup=startup;s.cfg_delay=delay;s.cfg_jerk=jerk;
        s.cfg_capture_mode=0;s.cfg_endpoint_tolerance=0;s.cfg_ee=false;s.ee_capture_complete=false;s.ee_context.reset();s.ee_event_count=0;
        s.cfg_locked=locked;s.cfg_fixed_limits=fixed_limits;s.record_limits(run_->engine.limits);
        s.waiting_for_input=false;s.hold_transition=false;s.end_received=false;s.final_reference=false;s.pause_s=0;s.hold_count=0;
        s.clear_pending(); // inactive RT + locked producer; discard old targets
        s.cycle_count=0;s.event_count=0;s.model_s=-1;s.stream=id;s.last_stream=id;
        option()|=NOT_PRINT_EXECUTE_COUNT;
    }
    void initializeRT(std::int64_t begin){
        auto& s=service();auto& engine=run_->engine;
        if(!run_->initialized){Vec initial;for(unsigned j=0;j<axes;++j)initial[j]=controller()->motorPool()[j].targetPos();const auto l=engine.limits;engine.reset(initial,l,begin*1e-9);run_->initialized=true;run_->feed.origin_s=begin*1e-9;s.accept=!run_->internal&&s.stop.load()==None;s.ready=true;}
        if(auto reason=s.stop.load(std::memory_order_acquire))engine.brake(static_cast<Reason>(reason));
    }
    int advanceRT(std::int64_t begin){
        auto& s=service();auto& engine=run_->engine;
        engine.step(begin*1e-9);
        if(engine.state==Braking||engine.state==Stopped||engine.state==Fault)s.accept=false;
        modelBase()->setInputPos(engine.p.data());modelBase()->setInputVel(engine.v.data());modelBase()->setInputAcc(engine.a.data());
        const int fk=modelBase()->forwardKinematics();
        if(s.cfg_ee.load()){
            bool complete=engine.capture_active;
            for(const auto& capture:engine.captures)complete&=engine.capture_elapsed>=capture.duration;
            s.ee_capture_complete=complete;
            s.command_version.fetch_add(1,std::memory_order_acq_rel);
            for(unsigned j=0;j<axes;++j){s.command_q[j]=engine.p[j];s.command_v[j]=engine.v[j];}
            s.command_version.fetch_add(1,std::memory_order_release);
        }
        s.state=engine.state;s.reason=engine.reason;s.model_s=engine.model_s;s.consumed=engine.consumed;s.constraint_cycles=engine.constraint_cycles;
        s.waiting_for_input=engine.waiting_for_input;s.hold_transition=engine.hold_transition(begin*1e-9);
        s.end_received=engine.ended;s.final_reference=engine.final_reference_reached();
        s.pause_s=engine.clock_pause_s(begin*1e-9);s.hold_count=engine.hold_count;
        // An unlimited first-point wait must not fill the bounded motion trace.
        if(engine.state!=Awaiting||fk){
            const auto i=s.cycle_count.fetch_add(1,std::memory_order_relaxed);
            if(i<trace_capacity){auto& c=s.cycles[i];c.ns=begin;c.count=count();c.state=engine.state;c.reason=engine.reason;c.model_s=engine.model_s;c.consumed=engine.consumed;c.depth=s.head.load()-s.tail.load();c.constraints=engine.constraint_cycles;c.reference=engine.reference;c.p=engine.p;c.v=engine.v;c.a=engine.a;for(unsigned j=0;j<axes;++j)c.feedback[j]=controller()->motorPool()[j].actualPos();c.waiting=engine.waiting_for_input;c.transition=engine.hold_transition(begin*1e-9);c.ended=engine.ended;c.final_reference=engine.final_reference_reached();c.pause_s=engine.clock_pause_s(begin*1e-9);c.holds=engine.hold_count;c.cost_ns=clock_ns()-begin;}
        }
        if(fk||engine.state==Fault){setErrMsgRT("timed tracking model/position limit failure");return -1002;}
        return engine.state==Stopped?0:1;
    }
public:
    int executeRT() override {
        const auto begin=clock_ns();initializeRT(begin);auto& s=service();
        Point point;for(unsigned i=0;i<16&&s.pop(point);++i)if(point.stream==s.stream.load())run_->engine.push(point);
        return advanceRT(begin);
    }
    void collectNrt() override {auto& s=service();std::lock_guard<std::mutex> lock(s.inbound);s.accept=false;s.ready=false;s.clear_pending();try{s.dump();}catch(...){++s.recorder.errors;}run_.reset();s.active=false;}
};
inline constexpr char ee_command_xml[]=R"(<Command name="timed_ee"><GroupParam name="options"><Param name="stream_id" default="0"/></GroupParam></Command>)";
class TimedEe:public aris::core::CloneObject<TimedEe,TimedAj>{
public:
    TimedEe(){setName("timed_ee");command()=aris::core::Command{};aris::core::fromXmlString(command(),ee_command_xml);}
    void prepareNrt()override{
        requireReady();Vec initial{};Limits limits{};
        for(unsigned j=0;j<axes;++j){auto& motor=controller()->motorPool()[j];initial[j]=motor.targetPos();limits.pmin[j]=motor.minPos();limits.pmax[j]=motor.maxPos();}
        auto context=std::make_shared<EeKinematics>(aris::core::toXmlString(*modelBase()),initial,limits);
        auto endpoint_model=std::make_shared<EeKinematics>(aris::core::toXmlString(*modelBase()),initial,limits);
        const auto requested=uint64Param("stream_id");
        configure(requested?requested:service().last_stream.load()+1,fixed_a::input_dt,0,1,25,5000,.8,0,3,.04,0,true,true);
        fixed_a::apply_capture_fast(run_->engine);run_->engine.capture_tolerance=.3*fixed_a::rad;
        run_->ee_endpoint_model=std::move(endpoint_model);
        run_->engine.capture_validator=&EeKinematics::validate_endpoint;
        run_->engine.capture_validator_context=run_->ee_endpoint_model.get();
        auto& s=service();std::lock_guard<std::mutex> lock(s.inbound);
        s.ee_context=std::move(context);s.cfg_ee=true;s.cfg_capture_mode=2;s.cfg_endpoint_tolerance=.3;s.cfg_jerk=12000;s.record_limits(run_->engine.limits);
        for(unsigned j=0;j<axes;++j){s.command_q[j]=initial[j];s.command_v[j]=0;}s.command_version=0;
    }
};
class TimedAjTest:public aris::core::CloneObject<TimedAjTest,TimedAj>{
public:
    TimedAjTest(){
        setName("timed_aj_test");
        command()=aris::core::Command{}; // Do not inherit production parameters.
        aris::core::fromXmlString(command(),fixed_a::test_command_xml);
    }
    void prepareNrt()override{
        requireReady();const auto preset=stringParam("preset");
        double omega=30,vf=0,band=0,terminal=0;
        const bool capture=preset=="capture_hold"||preset=="capture_direct"||preset=="capture_fast";
        if(preset=="A"||preset=="A40"||capture){omega=25;vf=.8;band=3;terminal=.04;}
        else if(preset=="B"){omega=22;vf=.8;band=4;terminal=.04;}
        else if(preset=="C"){omega=20;vf=.9;band=4;terminal=.02;}
        else if(preset!="baseline")throw std::runtime_error("preset must be baseline, A, A40, B, C, capture_hold, capture_direct or capture_fast");
        std::vector<Vec> points(sample_positions.begin(),sample_positions.end());
        for(unsigned j=0;j<axes;++j){auto& m=controller()->motorPool()[j];
            if(std::abs(m.targetPos()-sample_initial[j])>.2*std::acos(-1)/180)throw std::runtime_error("return to package init pose first: timed_aj_init");
            for(const auto& point:points)if(point[j]<m.minPos()||point[j]>m.maxPos())throw std::runtime_error("replay exceeds joint position limit");}
        configure(service().last_stream.load()+1,1./30,(preset=="A"||capture)?0:.04,1,omega,5000,vf,0,band,terminal,0,true,preset=="A"||preset=="A40"||capture);
        if(capture){
            auto& e=run_->engine;fixed_a::apply_capture_fast(e);e.capture_always=preset!="capture_hold";
            e.capture_tolerance=(preset=="capture_direct"?.3:.5)*fixed_a::rad;
            auto& s=service();s.cfg_capture_mode=e.capture_always?2:1;s.cfg_endpoint_tolerance=e.capture_tolerance/fixed_a::rad;s.cfg_jerk=12000;s.record_limits(e.limits);
        }
        run_->internal=true;run_->feed.points=std::move(points);
        service().input_mode=1;service().input_points=run_->feed.points.size();
    }
    int executeRT()override{
        const auto begin=clock_ns();initializeRT(begin);auto& s=service();auto& engine=run_->engine;auto& feed=run_->feed;
        if(feed.may_emit(engine,begin*1e-9)){
            auto point=feed.point(s.stream.load());
            if(engine.capture_enabled)point.final=false; // Exercise ordinary unmarked block tail, including gap detection.
            if(engine.push(point)){++feed.next;++s.received;const auto i=s.event_count.fetch_add(1);if(i<event_capacity)s.events[i]={point.received_ns,begin,point.stream,point.index,1,point.p};}
        }
        if(feed.settled(engine))engine.brake(None);
        if(begin*1e-9-feed.origin_s>(feed.points.size()-1)/30.+.04+5&&engine.state!=Stopped)engine.brake(WaitTimeout);
        return advanceRT(begin);
    }
};
class TimedAjInit:public aris::core::CloneObject<TimedAjInit,TimedAjTest>{
public:
    TimedAjInit(){
        setName("timed_aj_init");
        command()=aris::core::Command{}; // Test base already has its own options.
        aris::core::fromXmlString(command(),R"(<Command name="timed_aj_init"><GroupParam name="options"><Param name="speed" default="5"/><Param name="acceleration" default="25"/><Param name="jerk" default="500"/></GroupParam></Command>)");
    }
    void prepareNrt()override{
        requireReady();Vec initial{};Limits limits{};const auto rad=std::acos(-1)/180;
        const auto speed=doubleParam("speed"),acceleration=doubleParam("acceleration"),jerk=doubleParam("jerk");
        for(unsigned j=0;j<axes;++j){auto& m=controller()->motorPool()[j];initial[j]=m.targetPos();limits.pmin[j]=m.minPos();limits.pmax[j]=m.maxPos();limits.vmin[j]=m.minVel()*.9;limits.vmax[j]=m.maxVel()*.9;limits.amin[j]=m.minAcc()*.9;limits.amax[j]=m.maxAcc()*.9;limits.jerk[j]=5000*rad;}
        auto points=init_points(initial,limits,speed,acceleration,jerk);
        configure(service().last_stream.load()+1,1./30,.04,1,30,jerk,0,0,0,0,0);
        for(unsigned j=0;j<axes;++j){auto& l=run_->engine.limits;l.vmin[j]=std::max(l.vmin[j],-speed*rad);l.vmax[j]=std::min(l.vmax[j],speed*rad);l.amin[j]=std::max(l.amin[j],-acceleration*rad);l.amax[j]=std::min(l.amax[j],acceleration*rad);}
        service().record_limits(run_->engine.limits);
        run_->internal=true;run_->feed.points=std::move(points);service().input_mode=3;service().input_points=run_->feed.points.size();
    }
};
inline constexpr char ee_init_command_xml[]=R"(<Command name="timed_ee_init"><GroupParam name="options"><Param name="speed" default="5"/><Param name="acceleration" default="25"/><Param name="jerk" default="500"/></GroupParam></Command>)";
inline constexpr char ee_test_command_xml[]=R"(<Command name="timed_ee_test"><GroupParam name="options"><Param name="stream_id" default="0"/></GroupParam></Command>)";
// Return to the known package start pose in joint space, using the same slow init.
class TimedEeInit final:public aris::core::CloneObject<TimedEeInit,TimedAjInit>{
public:
    TimedEeInit(){setName("timed_ee_init");command()=aris::core::Command{};aris::core::fromXmlString(command(),ee_init_command_xml);}
};
class TimedEeTest final:public aris::core::CloneObject<TimedEeTest,TimedEe>{
    std::vector<EePoses> poses_;
    std::vector<std::int64_t> ik_costs_;
public:
    TimedEeTest(){setName("timed_ee_test");command()=aris::core::Command{};aris::core::fromXmlString(command(),ee_test_command_xml);}
    void prepareNrt()override{
        requireReady();Vec initial{};Limits limits{};
        for(unsigned j=0;j<axes;++j){auto& motor=controller()->motorPool()[j];initial[j]=motor.targetPos();limits.pmin[j]=motor.minPos();limits.pmax[j]=motor.maxPos();
            if(std::abs(initial[j]-sample_initial[j])>.2*fixed_a::rad)throw std::runtime_error("return to package init pose first: timed_ee_init");}
        // FK of real joint predictions, followed by the production EE inverse solver.
        // Precompute outside RT: this command tests EE tracking, not UDP/IK latency.
        auto kinematics=std::make_shared<EeKinematics>(aris::core::toXmlString(*modelBase()),initial,limits);
        std::vector<Vec> points;poses_.clear();ik_costs_.clear();
        for(const auto& source:sample_positions){
            for(unsigned j=0;j<axes;++j)if(source[j]<limits.pmin[j]||source[j]>limits.pmax[j])throw std::runtime_error("EE sample exceeds joint position limit");
            auto pose=kinematics->forward(source);Vec solved{};const auto begin=clock_ns();const int reason=kinematics->solve(pose,solved);
            if(reason)throw std::runtime_error("EE sample IK failed: "+std::to_string(reason));
            points.push_back(solved);poses_.push_back(pose);ik_costs_.push_back(clock_ns()-begin);
        }
        TimedEe::prepareNrt();run_->internal=true;run_->feed.points=std::move(points);
        auto& s=service();std::lock_guard<std::mutex> lock(s.inbound);
        s.ee_context=std::move(kinematics);s.input_mode=4;s.input_points=run_->feed.points.size();
    }
    int executeRT()override{
        const auto begin=clock_ns();initializeRT(begin);auto& s=service();auto& engine=run_->engine;auto& feed=run_->feed;
        if(feed.may_emit(engine,begin*1e-9)){
            auto point=feed.point(s.stream.load());point.final=false; // Exercise ordinary unmarked block tail.
            if(engine.push(point)){
                const auto index=feed.next++;++s.received;
                const auto i=s.event_count.fetch_add(1);if(i<event_capacity)s.events[i]={point.received_ns,begin,point.stream,point.index,1,point.p};
                const auto k=s.ee_event_count.fetch_add(1);if(k<event_capacity)s.ee_events[k]={begin,begin,ik_costs_[index],point.index,0,poses_[index]};
            }
        }
        bool complete=engine.capture_active&&feed.next==feed.points.size();
        for(const auto& capture:engine.captures)complete&=engine.capture_elapsed>=capture.duration;
        if(!complete)feed.quiet_cycles=0;
        if(complete&&feed.settled(engine,1))engine.brake(None); // No extra dwell after the completed, stationary trajectory.
        if(begin*1e-9-feed.origin_s>(feed.points.size()-1)/30.+5&&engine.state!=Stopped)engine.brake(WaitTimeout);
        return advanceRT(begin);
    }
};
ARIS_REGISTRATION {
    aris::core::class_<TimedEeInit>("joint_tracking::TimedEeInit").inherit<TimedAjInit>();
    aris::core::class_<TimedEeTest>("joint_tracking::TimedEeTest").inherit<TimedEe>();
    aris::core::class_<TimedEe>("joint_tracking::TimedEe").inherit<TimedAj>();
    aris::core::class_<TimedAj>("joint_tracking::TimedAj").inherit<aris::plan::Plan>();
    aris::core::class_<TimedAjTest>("joint_tracking::TimedAjTest").inherit<TimedAj>();
    aris::core::class_<TimedAjInit>("joint_tracking::TimedAjInit").inherit<TimedAjTest>();
}
}

void aris::server::ControlServer::init() {
    auto* ec=dynamic_cast<aris::control::EthercatMaster*>(&master());
    if(!std::getenv("TIMED_AJ_RECORD_DIR")||!ec||ec->samplePeriodNs()!=4000000||ec->slavePool().size()!=14||controller().motorPool().size()!=12||model().inputPosSize()!=12)throw std::runtime_error("timed tracking requires recording directory and 14-slave/12-axis/4ms runtime");
    auto& s=timed_aj::service();
    s.all_virtual=true;s.any_virtual=false;
    bool all_virtual=true,any_virtual=false;
    for(unsigned j=0;j<timed_aj::axes;++j){const bool flag=ec->slavePool()[j+2].isVirtual();s.virtual_axes[j]=flag;all_virtual&=flag;any_virtual|=flag;}
    s.all_virtual=all_virtual;s.any_virtual=any_virtual;
    bool installed=false;
    // XML registers the Plan; its command defaults cannot override fixed A.
    for(auto& plan:planRoot().planPool())if(plan.command().name()=="timed_aj"){
        plan.command()=aris::core::Command{};
        aris::core::fromXmlString(plan.command(),timed_aj::fixed_a::command_xml);installed=true;}
    if(!installed)planRoot().planPool().add<timed_aj::TimedAj>();
    bool ee_installed=false;for(auto& plan:planRoot().planPool())if(plan.command().name()=="timed_ee"){
        plan.command()=aris::core::Command{};aris::core::fromXmlString(plan.command(),timed_aj::ee_command_xml);ee_installed=true;}
    if(!ee_installed)planRoot().planPool().add<timed_aj::TimedEe>();
    bool test_installed=false;for(auto& plan:planRoot().planPool())if(plan.command().name()=="timed_aj_test"){
        plan.command()=aris::core::Command{};
        aris::core::fromXmlString(plan.command(),timed_aj::fixed_a::test_command_xml);test_installed=true;}
    if(!test_installed)planRoot().planPool().add<timed_aj::TimedAjTest>();
    bool init_installed=false;for(auto& plan:planRoot().planPool())if(plan.command().name()=="timed_aj_init")init_installed=true;
    if(!init_installed)planRoot().planPool().add<timed_aj::TimedAjInit>();
    bool ee_init_installed=false,ee_test_installed=false;
    for(auto& plan:planRoot().planPool()){
        if(plan.command().name()=="timed_ee_init"){
            plan.command()=aris::core::Command{};aris::core::fromXmlString(plan.command(),timed_aj::ee_init_command_xml);ee_init_installed=true;}
        if(plan.command().name()=="timed_ee_test"){
            plan.command()=aris::core::Command{};aris::core::fromXmlString(plan.command(),timed_aj::ee_test_command_xml);ee_test_installed=true;}
    }
    if(!ee_init_installed)planRoot().planPool().add<timed_aj::TimedEeInit>();
    if(!ee_test_installed)planRoot().planPool().add<timed_aj::TimedEeTest>();
    timed_aj::next_symbol<void(*)(aris::server::ControlServer*)>("_ZN4aris6server13ControlServer4initEv")(this);
    timed_aj::service().start();
}

int kaanh::middleware::Shell::executeCmd(std::string_view text,std::function<void(std::string)> reply,aris::server::Interface* caller) {
    while(!text.empty()&&text.back()=='\0')text.remove_suffix(1);
    if(text=="tee_status"||text=="tee_stop"){
        auto& s=timed_aj::service();
        if(text=="tee_stop"&&s.cfg_ee.load()){s.accept=false;s.stop=timed_aj::ManualStop;}
        if(reply)reply(s.ee_status().dump());return 0;
    }
    if(text=="taj_status"||text=="taj_stop") {
        auto& s=timed_aj::service();if(text=="taj_stop"){s.accept=false;s.stop=timed_aj::ManualStop;}
        if(reply){timed_aj::Json result;{std::lock_guard<std::mutex> lock(s.inbound);result=timed_aj::joint_startup_status(s.status());}reply(result.dump());}return 0;
    }
    using Fn=int(*)(kaanh::middleware::Shell*,std::string_view,std::function<void(std::string)>,aris::server::Interface*);
    static auto next=timed_aj::next_symbol<Fn>("_ZN5kaanh10middleware5Shell10executeCmdESt17basic_string_viewIcSt11char_traitsIcEESt8functionIFvNSt7__cxx1112basic_stringIcS4_SaIcEEEEEPN4aris6server9InterfaceE");
    return next(this,text,std::move(reply),caller);
}
