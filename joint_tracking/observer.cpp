// Test-only ELF observer for SDK 2.5.10.6; no trajectory modification.
#include "aris.hpp"
#include "kaanh/follower/udpFollower.hpp"
#include "kaanh/middleware/shell.hpp"
#include "kaanhbot/robot/system_sema.hpp"
#include <algorithm>
#include <atomic>
#include <unistd.h>
#include <cmath>
#include <cstdlib>
#include <dlfcn.h>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <time.h>

namespace jt {
using CS=aris::server::ControlServer;
using Param=kaanh::follower::FollowerAjParam;
constexpr unsigned capacity=150000; // ten minutes at 250 Hz; fail visibly on overflow
struct Sample {
    std::int64_t ns=0, cycle=0;
    int queue=-1, error=0, plan=0;
    double model[12]{}, target[12]{}, feedback[12]{};
    double planner_target[12]{}, vmax[12]{}, amax[12]{}, dmax[12]{}, planner_v[12]{}, planner_a[12]{};
    double planner_dt=0, tg_left=0;
};
struct Event {
    std::int64_t ns=0, end_ns=0, cycle=-1;
    int kind=0, queue=-1, count=0;
    double pos[12]{};
    std::atomic<bool> ready{false};
};
// Static storage is prefaulted in init. RT paths perform bounded writes only.
Sample samples[capacity]; Event events[capacity];
std::atomic<unsigned> sample_count{0},event_count{0},received_count{0};
std::atomic<std::int64_t> last_received_ns{0};
std::atomic<bool> active{false};
std::atomic<unsigned> sema_calls{0};
Param* param=nullptr;
using Move=int(*)(double,double,double,double,double,double,double,double,double,double,double,double&,double&,double&,aris::Size&);
Move move=nullptr;
thread_local Sample trace;
thread_local unsigned move_index=0;
std::atomic<CS::PostCallback> previous{nullptr};
using SetPost=void(*)(CS*,CS::PostCallback);
SetPost set_post=nullptr;
using Add=void(*)(Param*,const std::vector<double>&);
using Get=bool(*)(Param*,std::vector<double>&);
using AddTg=void(*)(Param*,const std::vector<double>&,const std::vector<double>&);
Add add=nullptr; Get get=nullptr; AddTg add_tg=nullptr;
using Enable=void(*)(kaanhbot::robot::SystemSema*);
Enable enable=nullptr;
std::int64_t now() noexcept {timespec t{};clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1000000000LL+t.tv_nsec;}
template<class T> T resolve(const char* name) {
    auto p=reinterpret_cast<T>(dlsym(RTLD_NEXT,name));
    if(!p)throw std::runtime_error(std::string("joint tracking symbol missing: ")+name);
    return p;
}
void event(int kind,Param* p,const std::vector<double>& pos,std::int64_t stamp=0) noexcept {
    if(!active.load(std::memory_order_acquire))return;
    unsigned i=event_count.fetch_add(1,std::memory_order_relaxed);if(i>=capacity)return;
    auto& e=events[i];e.ns=stamp?stamp:now();e.kind=kind;e.count=pos.size();
    // globalCount is read only in RT for consumption; NRT reception has no cycle.
    if(kind==2)e.cycle=CS::instance().globalCount();
    e.end_ns=now();e.queue=p?p->ajDataToQueue().size():-1;
    if(kind==1){received_count.fetch_add(1,std::memory_order_release);last_received_ns.store(e.end_ns,std::memory_order_release);}
    std::copy_n(pos.begin(),std::min<std::size_t>(12,pos.size()),e.pos);
    e.ready.store(true,std::memory_order_release);
}
void post(CS& cs) {
    if(auto fn=previous.load(std::memory_order_acquire))fn(cs);
    if(!active.load(std::memory_order_acquire))return;
    auto i=sample_count.fetch_add(1,std::memory_order_relaxed);if(i>=capacity)return;
    auto& s=samples[i];s.ns=now();s.cycle=cs.globalCount();s.error=cs.errorCode();
    s.queue=param?param->ajDataToQueue().size():-1;
    auto* plan=cs.currentExecutePlanRt();
    s.plan=dynamic_cast<kaanh::follower::FollowerAjAbsolute2*>(plan)?1:
           dynamic_cast<kaanh::follower::FollowerAjTg*>(plan)?2:
           dynamic_cast<kaanh::follower::FollowerAj*>(plan)?3:0;
    s.planner_dt=trace.planner_dt;
    s.tg_left=param&&s.plan==2?param->tg()->leftTotalS():0;
    for(unsigned j=0;j<12;++j) {
        s.planner_target[j]=move_index?trace.planner_target[j]:NAN;
        s.vmax[j]=move_index?trace.vmax[j]:NAN;s.amax[j]=move_index?trace.amax[j]:NAN;s.dmax[j]=move_index?trace.dmax[j]:NAN;
        s.planner_v[j]=move_index?trace.planner_v[j]:NAN;s.planner_a[j]=move_index?trace.planner_a[j]:NAN;
    }
    move_index=0;
    cs.model().getInputPos(s.model);
    for(unsigned j=0;j<12;++j) {
        auto& m=cs.controller().motorPool()[j];s.target[j]=m.targetPos();s.feedback[j]=m.actualPos();
    }
}
void dump() {
    if(!active.exchange(false))return;
    const char* path=std::getenv("JT_OBSERVER_DIR");if(!path)return;
    // Called after the real CS stop: no RT writers remain.
    std::ofstream out(std::string(path)+"/cycles.csv");out<<std::setprecision(17);
    out<<"monotonic_ns,cycle,queue,error,plan,planner_dt,tg_left";
    for(auto prefix:{"model","target","virtual_feedback","planner_target","vmax","amax","dmax","planner_v","planner_a"})for(int i=0;i<12;++i)out<<','<<prefix<<i;
    out<<'\n';
    for(unsigned i=0;i<std::min(capacity,sample_count.load());++i) {
        auto& s=samples[i];out<<s.ns<<','<<s.cycle<<','<<s.queue<<','<<s.error<<','<<s.plan<<','<<s.planner_dt<<','<<s.tg_left;
        for(auto a:{s.model,s.target,s.feedback,s.planner_target,s.vmax,s.amax,s.dmax,s.planner_v,s.planner_a})for(unsigned j=0;j<12;++j)out<<','<<a[j];out<<'\n';
    }
    std::ofstream ev(std::string(path)+"/events.csv");ev<<std::setprecision(17);
    ev<<"monotonic_ns,end_ns,cycle,kind,queue,count";for(int j=0;j<12;++j)ev<<",pos"<<j;ev<<'\n';
    for(unsigned i=0;i<std::min(capacity,event_count.load());++i) {
        auto& e=events[i];if(!e.ready.load(std::memory_order_acquire))continue;
        ev<<e.ns<<','<<e.end_ns<<','<<e.cycle<<','<<e.kind<<','<<e.queue<<','<<e.count;
        for(auto p:e.pos)ev<<','<<p;ev<<'\n';
    }
    std::ofstream meta(std::string(path)+"/observer.json");
    meta<<"{\"virtual_feedback\":true,\"production_feedback_valid\":false,\"sample_point\":\"post_strategy_before_bus_send\","
        "\"event_kinds\":{\"0\":\"socket_callback_entry\",\"1\":\"queue_receive_rad\",\"2\":\"queue_consume_rad\",\"3\":\"tg_receive_rad\"},"
        "\"event_time_note\":\"monotonic_ns=start, end_ns=return; TG end includes original insertion\","
        "\"samples\":"<<sample_count.load()<<",\"events\":"<<event_count.load()<<",\"overflow\":"
        <<((sample_count.load()>capacity||event_count.load()>capacity)?"true":"false")<<"}\n";
}
}
void aris::server::ControlServer::init() {
    using namespace jt;
    // Guard BEFORE original initialization touches EtherCAT resources.
    if(!std::getenv("JT_OBSERVER_DIR"))throw std::runtime_error("test observer requires JT_OBSERVER_DIR");
    auto* master=dynamic_cast<aris::control::EthercatMaster*>(&this->master());
    if(!master||master->slavePool().size()!=14||controller().motorPool().size()!=12||model().inputPosSize()!=12)
        throw std::runtime_error("unexpected test topology");
    for(auto& s:master->slavePool())if(!s.isVirtual())throw std::runtime_error("refuse nonvirtual slave");
    if(master->samplePeriodNs()!=4000000)throw std::runtime_error("unexpected sample period");
    set_post=resolve<SetPost>("_ZN4aris6server13ControlServer21setRtPlanPostCallbackEPFvRS1_E");
    move=resolve<Move>("_ZN4aris4plan13moveAbsolute2EdddddddddddRdS1_S1_Rm");
    add=resolve<Add>("_ZN5kaanh8follower15FollowerAjParam16addAjDataToQueueERKSt6vectorIdSaIdEE");
    get=resolve<Get>("_ZN5kaanh8follower15FollowerAjParam18getAjDataFromQueueERSt6vectorIdSaIdEE");
    add_tg=resolve<AddTg>("_ZN5kaanh8follower15FollowerAjParam13addAjDataToTgERKSt6vectorIdSaIdEES6_");
    jt::enable=resolve<jt::Enable>("_ZN8kaanhbot5robot10SystemSema2enEv");
    for(unsigned i=0;i<capacity;++i){samples[i].ns=0;events[i].ready=false;}
    resolve<void(*)(CS*)>("_ZN4aris6server13ControlServer4initEv")(this);
    auto& pool=kaanh::follower::UDPFollower::instanceInCs().followerParamPool();
    for(auto& p:pool)if(auto* a=dynamic_cast<Param*>(&p))param=a;
    if(!param||param->ctrlMotionId()!=std::vector<aris::Size>({0,1,2,3,4,5,6,7,8,9,10,11}))
        throw std::runtime_error("unexpected UDP axis order");
    active.store(true,std::memory_order_release);set_post(this,&post);
}
void aris::server::ControlServer::setRtPlanPostCallback(PostCallback cb) noexcept {
    jt::previous.store(cb,std::memory_order_release);
    if(!jt::set_post)jt::set_post=jt::resolve<jt::SetPost>("_ZN4aris6server13ControlServer21setRtPlanPostCallbackEPFvRS1_E");
    jt::set_post(this,jt::active.load()?&jt::post:cb);
}
void aris::server::ControlServer::stop() {
    jt::resolve<void(*)(jt::CS*)>("_ZN4aris6server13ControlServer4stopEv")(this);jt::dump();
}
void kaanh::follower::FollowerAjParam::addAjDataToQueue(const std::vector<double>& p) {auto stamp=jt::now();jt::add(this,p);jt::event(1,this,p,stamp);}
bool kaanh::follower::FollowerAjParam::getAjDataFromQueue(std::vector<double>& p) {bool ok=jt::get(this,p);if(ok)jt::event(2,this,p);return ok;}
void kaanh::follower::FollowerAjParam::addAjDataToTg(const std::vector<double>& p,const std::vector<double>& v) {auto stamp=jt::now();jt::add_tg(this,p,v);jt::event(3,this,p,stamp);}
// A test-only NRT finish command stops and flushes before ending our instance.
int kaanh::middleware::Shell::executeCmd(std::string_view text,std::function<void(std::string)> reply,aris::server::Interface* caller) {
    while(!text.empty()&&text.back()=='\0')text.remove_suffix(1);
    if(text=="jt_status") {
        auto& sema=kaanhbot::robot::SystemSema::instanceInCs();
        auto result=nlohmann::json{{"ret_code",0},{"sema_calls",jt::sema_calls.load()},
            {"instance_pid",static_cast<int>(getpid())},{"all_slaves_virtual",true},
            {"received_count",jt::received_count.load()},{"last_received_ns",jt::last_received_ns.load()},{"g_enable",sema.gEnable()},{"start_check",sema.startCheck()},
            {"motion_virtual",sema.motion_is_virtual_.load()},{"motion_virtual_on",sema.motion_virtual_on_.load()},
            {"manual_on",sema.manual_on_.load()},{"auto_on",sema.auto_on_.load()}};
        for(const auto* name:{"jt_virtual_bus_requests","jt_virtual_kernel_denials"}){
            auto read=reinterpret_cast<unsigned(*)()>(dlsym(RTLD_DEFAULT,name));
            if(read)result[name]=read();
        }
        Dl_info info{};dladdr(reinterpret_cast<void*>(jt::previous.load()),&info);
        result["previous_post"]=info.dli_sname?info.dli_sname:"none";
        if(reply)reply(result.dump());return 0;
    }
    if(text=="jt_finish"&&jt::active.load()) {
        aris::server::ControlServer::instance().stop();
        if(reply)reply("{\"ret_code\":0,\"ret_context\":\"test stopped and saved\",\"ret_msg\":\"\"}");
        std::_Exit(0);
    }
    using Fn=int(*)(kaanh::middleware::Shell*,std::string_view,std::function<void(std::string)>,aris::server::Interface*);
    static auto fn=jt::resolve<Fn>("_ZN5kaanh10middleware5Shell10executeCmdESt17basic_string_viewIcSt11char_traitsIcEESt8functionIFvNSt7__cxx1112basic_stringIcS4_SaIcEEEEEPN4aris6server9InterfaceE");
    return fn(this,text,std::move(reply),caller);
}

void kaanhbot::robot::SystemSema::en() {
    jt::sema_calls.fetch_add(1,std::memory_order_relaxed);
    jt::enable(this);
}

int aris::plan::moveAbsolute2(double pa,double va,double aa,double pt,double vt,double at,double vm,double am,double dm,double dt,double z,double& pc,double& vc,double& ac,aris::Size& count) {
    int result=jt::move(pa,va,aa,pt,vt,at,vm,am,dm,dt,z,pc,vc,ac,count);
    auto i=jt::move_index++%12;
    jt::trace.planner_target[i]=pt;jt::trace.vmax[i]=vm;jt::trace.amax[i]=am;jt::trace.dmax[i]=dm;
    jt::trace.planner_v[i]=vc;jt::trace.planner_a[i]=ac;jt::trace.planner_dt=dt;
    return result;
}

void aris::core::SocketServer::setOnReceivedMsg(std::function<int(SocketServer*,int,aris::core::Msg&)> callback) {
    using Fn=void(*)(SocketServer*,std::function<int(SocketServer*,int,aris::core::Msg&)>);
    static auto fn=jt::resolve<Fn>("_ZN4aris4core12SocketServer16setOnReceivedMsgESt8functionIFiPS1_iRNS0_3MsgEEE");
    if(port()=="9999") {
        fn(this,[callback=std::move(callback)](SocketServer* socket,int id,aris::core::Msg& msg) {
            static const std::vector<double> empty;
            jt::event(0,nullptr,empty);
            return callback?callback(socket,id,msg):0;
        });
    } else fn(this,std::move(callback));
}
