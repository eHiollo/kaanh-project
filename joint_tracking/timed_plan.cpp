// Virtual-only prototype. Register a real SDK Plan and an independent UDP inlet.
#include "aris.hpp"
#include "kaanh/middleware/shell.hpp"
#include "kaanh/robot/robot.hpp"
#include "kaanhbot/robot/system_sema.hpp"
#include "timed_core.hpp"
#include <atomic>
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
};
struct Receipt { std::int64_t ns=0,end_ns=0;std::uint64_t stream=0,index=0;int accepted=0;Vec p{}; };
struct Service {
    std::atomic<bool> active{false},ready{false},accept{false},running{false};
    std::atomic<std::uint64_t> stream{0},last_stream{0},head{0},tail{0},received{0},rejected{0},duplicates{0};
    std::atomic<unsigned> stop{0},state{Stopped},reason{None};
    std::atomic<std::uint64_t> consumed{0},constraint_cycles{0};
    std::atomic<double> model_s{-1};
    std::array<Point,queue_capacity> queue{};
    std::array<Cycle,trace_capacity> cycles{};
    std::array<Receipt,event_capacity> events{};
    std::atomic<unsigned> cycle_count{0},event_count{0};
    int fd=-1;
    std::mutex inbound; // NRT receiver/prepare/collect only; never used by RT.
    std::thread worker;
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
                const auto& values=doc.at("position_rad");
                if(!values.is_array()||values.size()!=axes)throw std::runtime_error("expected position_rad[12]");
                Point point;point.stream=sid;point.index=idx;point.received_ns=stamp;point.final=doc.value("final",false);
                for(unsigned j=0;j<axes;++j){point.p[j]=values[j].get<double>();if(!std::isfinite(point.p[j]))throw std::runtime_error("non-finite joint");}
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
        fd=socket(AF_INET,SOCK_DGRAM,0);if(fd<0)throw std::runtime_error("timed UDP socket failed");
        sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(10000);address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        if(bind(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))<0){close(fd);fd=-1;throw std::runtime_error("timed UDP port 10000 occupied; existing process untouched");}
        for(auto& row:cycles)row.ns=0;
        running=true;worker=std::thread([this]{receive_loop();});
    }
    bool pop(Point& p) noexcept {
        const auto t=tail.load(std::memory_order_relaxed),h=head.load(std::memory_order_acquire);
        if(t==h)return false;p=queue[t%queue_capacity];tail.store(t+1,std::memory_order_release);return true;
    }
    Json status() const {
        return Json{{"ret_code",0},{"active",active.load()},{"ready",ready.load()},{"accepting",accept.load()},
            {"stream_id",stream.load()},{"state",state.load()},{"reason",reason.load()},
            {"received",received.load()},{"rejected",rejected.load()},{"duplicates",duplicates.load()},
            {"consumed",consumed.load()},{"queue_depth",head.load()-tail.load()},
            {"model_s",model_s.load()},{"constraint_cycles",constraint_cycles.load()}};
    }
    void dump() {
        const char* root=std::getenv("TIMED_AJ_RECORD_DIR");if(!root)return;
        const std::string prefix=std::string(root)+"/stream_"+std::to_string(stream.load());
        std::ofstream out(prefix+"_cycles.csv");out<<std::setprecision(17);
        out<<"monotonic_ns,cost_ns,count,state,reason,model_s,consumed,queue_depth,constraint_cycles";
        for(auto key:{"reference","target","velocity","acceleration","virtual_feedback"})for(unsigned j=0;j<axes;++j)out<<','<<key<<j;
        out<<'\n';
        for(unsigned i=0;i<std::min(cycle_count.load(),trace_capacity);++i){const auto& c=cycles[i];
            out<<c.ns<<','<<c.cost_ns<<','<<c.count<<','<<c.state<<','<<c.reason<<','<<c.model_s<<','<<c.consumed<<','<<c.depth<<','<<c.constraints;
            for(auto vec:{c.reference,c.p,c.v,c.a,c.feedback})for(double value:vec)out<<','<<value;out<<'\n';}
        std::ofstream ev(prefix+"_events.csv");ev<<std::setprecision(17)<<"monotonic_ns,end_ns,stream_id,index,accepted";
        for(unsigned j=0;j<axes;++j)ev<<",pos"<<j;ev<<'\n';
        for(unsigned i=0;i<std::min(event_count.load(),event_capacity);++i){const auto& e=events[i];ev<<e.ns<<','<<e.end_ns<<','<<e.stream<<','<<e.index<<','<<e.accepted;for(double p:e.p)ev<<','<<p;ev<<'\n';}
        auto meta=status();meta["active"]=false;meta["virtual_feedback"]=true;meta["production_feedback_valid"]=false;
        meta["overflow"]=cycle_count.load()>trace_capacity||event_count.load()>event_capacity;
        std::ofstream(prefix+"_status.json")<<meta.dump(2)<<'\n';
    }
};
Service& service(){static Service* s=new Service;return *s;}
struct Runtime {Engine engine;bool initialized=false;};

class TimedAj final:public aris::core::CloneObject<TimedAj,aris::plan::Plan> {
    std::shared_ptr<Runtime> run_;
public:
    TimedAj() {
        setName("timed_aj");
        aris::core::fromXmlString(command(),R"(<Command name="timed_aj"><GroupParam name="options"><Param name="stream_id" default="1"/><Param name="input_dt" default="0.033333333333333333"/><Param name="delay" default="0.040"/><Param name="lookahead" default="1"/><Param name="omega" default="30"/><Param name="jerk" default="5000"/><Param name="velocity_ff" default="0"/><Param name="acceleration_ff" default="0"/><Param name="velocity_bandwidth" default="0"/><Param name="terminal_ff_time" default="0"/><Param name="startup_ff_time" default="0"/></GroupParam></Command>)");
    }
    void prepareNrt() override {
        auto& s=service();
        const auto id=uint64Param("stream_id"),lookahead=uint64Param("lookahead");
        const auto input_dt=doubleParam("input_dt"),delay=doubleParam("delay"),omega=doubleParam("omega"),jerk=doubleParam("jerk"),vf=doubleParam("velocity_ff"),af=doubleParam("acceleration_ff"),bandwidth=doubleParam("velocity_bandwidth"),terminal=doubleParam("terminal_ff_time"),startup=doubleParam("startup_ff_time");
        if(id==0||id<=s.last_stream.load())throw std::runtime_error("stream_id must increase after restart");
        if(!std::isfinite(input_dt)||input_dt<.004||input_dt>.1||!std::isfinite(delay)||(lookahead!=1&&lookahead!=2)||delay<lookahead*input_dt+.004||delay>.5||!std::isfinite(omega)||omega<5||omega>60||!std::isfinite(jerk)||jerk<100||jerk>20000||!std::isfinite(vf)||vf<0||vf>1||!std::isfinite(af)||af<0||af>1||!std::isfinite(bandwidth)||bandwidth<0||bandwidth>20||!std::isfinite(terminal)||(terminal!=0&&(terminal<.02||terminal>.3))||!std::isfinite(startup)||(startup!=0&&(startup<.02||startup>.3)))throw std::runtime_error("invalid timed tracking parameters");
        auto& robot=kaanh::robot::Robot::instanceInCs();
        if(robot.robotOpMode()!=kaanh::robot::RobotOpMode::kManual||robot.robotActivate()!=kaanh::robot::RobotActivate::kEnabled||robot.robotStatus()!=kaanh::robot::RobotStatus::kNormal)throw std::runtime_error("timed tracking requires manual_en in Manual mode");
        auto run=std::make_shared<Runtime>();
        run->engine.lookahead=static_cast<unsigned>(lookahead);run->engine.input_dt=input_dt;run->engine.delay=delay;run->engine.omega=omega;run->engine.velocity_ff=vf;run->engine.acceleration_ff=af;run->engine.velocity_bandwidth_hz=bandwidth;run->engine.terminal_ff_time_s=terminal;run->engine.startup_ff_time_s=startup;
        for(unsigned j=0;j<axes;++j){auto& m=controller()->motorPool()[j];auto& l=run->engine.limits;
            l.pmin[j]=m.minPos();l.pmax[j]=m.maxPos();l.vmin[j]=m.minVel()*.9;l.vmax[j]=m.maxVel()*.9;
            l.amin[j]=m.minAcc()*.9;l.amax[j]=m.maxAcc()*.9;l.jerk[j]=jerk*std::acos(-1)/180;}
        motorOptions().resize(controller()->motorPool().size());for(auto& option:motorOptions())option|=USE_TARGET_POS;
        std::lock_guard<std::mutex> lock(s.inbound);
        bool idle=false;if(!s.active.compare_exchange_strong(idle,true))throw std::runtime_error("timed tracking already active");
        run_=std::move(run);s.accept=false;s.ready=false;s.stop=0;s.state=Awaiting;s.reason=None;s.received=0;s.rejected=0;s.duplicates=0;s.consumed=0;s.constraint_cycles=0;
        s.tail.store(s.head.load(),std::memory_order_release); // inactive RT + locked producer
        s.cycle_count=0;s.event_count=0;s.model_s=-1;s.stream=id;s.last_stream=id;
        option()|=NOT_PRINT_EXECUTE_COUNT;
    }
    int executeRT() override {
        const auto begin=clock_ns();auto& s=service();auto& engine=run_->engine;
        if(!run_->initialized){Vec initial;for(unsigned j=0;j<axes;++j)initial[j]=controller()->motorPool()[j].targetPos();const auto l=engine.limits;engine.reset(initial,l,begin*1e-9);run_->initialized=true;s.accept=s.stop.load()==None;s.ready=true;}
        if(auto reason=s.stop.load(std::memory_order_acquire))engine.brake(static_cast<Reason>(reason));
        Point point;for(unsigned i=0;i<16&&s.pop(point);++i)if(point.stream==s.stream.load())engine.push(point);
        engine.step(begin*1e-9);
        if(engine.state==Braking||engine.state==Stopped||engine.state==Fault)s.accept=false;
        modelBase()->setInputPos(engine.p.data());modelBase()->setInputVel(engine.v.data());modelBase()->setInputAcc(engine.a.data());
        const int fk=modelBase()->forwardKinematics();
        s.state=engine.state;s.reason=engine.reason;s.model_s=engine.model_s;s.consumed=engine.consumed;s.constraint_cycles=engine.constraint_cycles;
        const auto i=s.cycle_count.fetch_add(1,std::memory_order_relaxed);
        if(i<trace_capacity){auto& c=s.cycles[i];c.ns=begin;c.count=count();c.state=engine.state;c.reason=engine.reason;c.model_s=engine.model_s;c.consumed=engine.consumed;c.depth=s.head.load()-s.tail.load();c.constraints=engine.constraint_cycles;c.reference=engine.reference;c.p=engine.p;c.v=engine.v;c.a=engine.a;for(unsigned j=0;j<axes;++j)c.feedback[j]=controller()->motorPool()[j].actualPos();c.cost_ns=clock_ns()-begin;}
        if(fk||engine.state==Fault){setErrMsgRT("timed tracking model/position limit failure");return -1002;}
        return engine.state==Stopped?0:1;
    }
    void collectNrt() override {auto& s=service();std::lock_guard<std::mutex> lock(s.inbound);s.accept=false;s.ready=false;s.dump();s.active=false;}
};
ARIS_REGISTRATION {
    aris::core::class_<TimedAj>("joint_tracking.TimedAj").inherit<aris::plan::Plan>();
}
}

void aris::server::ControlServer::init() {
    auto* ec=dynamic_cast<aris::control::EthercatMaster*>(&master());
    if(!std::getenv("TIMED_AJ_RECORD_DIR")||!ec||ec->samplePeriodNs()!=4000000||ec->slavePool().size()!=14||controller().motorPool().size()!=12||model().inputPosSize()!=12)throw std::runtime_error("timed prototype requires isolated virtual 12-axis/4ms runtime");
    for(auto& slave:ec->slavePool())if(!slave.isVirtual())throw std::runtime_error("timed prototype refuses real hardware");
    bool installed=false;
    for(auto& plan:planRoot().planPool())if(dynamic_cast<timed_aj::TimedAj*>(&plan))installed=true;
    if(!installed)planRoot().planPool().add<timed_aj::TimedAj>();
    timed_aj::next_symbol<void(*)(aris::server::ControlServer*)>("_ZN4aris6server13ControlServer4initEv")(this);
    timed_aj::service().start();
}

int kaanh::middleware::Shell::executeCmd(std::string_view text,std::function<void(std::string)> reply,aris::server::Interface* caller) {
    while(!text.empty()&&text.back()=='\0')text.remove_suffix(1);
    if(text=="taj_status"||text=="taj_stop") {
        auto& s=timed_aj::service();if(text=="taj_stop"){s.accept=false;s.stop=timed_aj::ManualStop;}
        if(reply)reply(s.status().dump());return 0;
    }
    using Fn=int(*)(kaanh::middleware::Shell*,std::string_view,std::function<void(std::string)>,aris::server::Interface*);
    static auto next=timed_aj::next_symbol<Fn>("_ZN5kaanh10middleware5Shell10executeCmdESt17basic_string_viewIcSt11char_traitsIcEESt8functionIFvNSt7__cxx1112basic_stringIcS4_SaIcEEEEEPN4aris6server9InterfaceE");
    return next(this,text,std::move(reply),caller);
}
