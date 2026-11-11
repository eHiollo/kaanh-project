#include "sdk_adapter.hpp"
#include "recorder.hpp"
#include "kaanh/middleware/shell.hpp"
#include "kaanh/robot/robot.hpp"
#include "kaanh/robot/motor_config.hpp"
#include "kaanh/module/pgm_controller.hpp"
#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <dlfcn.h>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>

#ifndef KAANH_RECORDER_SDK_VERSION
#define KAANH_RECORDER_SDK_VERSION "unknown"
#endif

namespace runtime_log {
namespace {
using json=nlohmann::json;
using CS=aris::server::ControlServer;
using Callback=CS::PostCallback;
std::atomic<Callback> previous_post{nullptr};
struct MotorView {
    aris::control::Motor* motor=nullptr;
    aris::control::EthercatSlave* slave=nullptr;
    std::uint32_t fields=0;
    std::size_t slave_index=0;
    bool virtual_axis=false;
};
struct Adapter {
    aris::server::WebInterface* interface=nullptr;
    aris::core::Socket* socket=nullptr;
    aris::control::EthercatMaster* master=nullptr;
    aris::control::Master* master_identity=nullptr;
    aris::control::Controller* controller_identity=nullptr;
    aris::server::CustomModule* custom_identity=nullptr;
    kaanh::robot::Robot* robot=nullptr;
    std::vector<MotorView> motors;
    std::vector<aris::control::EthercatMaster::SlaveLinkState> slave_states;
    std::unique_ptr<Recorder> recorder;
    std::string metadata, setup_error;
    std::mutex connection_mutex;
    std::atomic<bool> connected{false};
    std::uint64_t generation=0;
};
std::atomic<Adapter*> adapter{nullptr};
using SetPost=void(*)(CS*,Callback);
SetPost real_set_post() {
    static auto fn=reinterpret_cast<SetPost>(dlsym(RTLD_NEXT,"_ZN4aris6server13ControlServer21setRtPlanPostCallbackEPFvRS1_E"));
    if(!fn)throw std::runtime_error("cannot resolve SDK post callback setter");return fn;
}
void chained_post(CS& cs) {
    if(auto previous=previous_post.load(std::memory_order_acquire))previous(cs);
    sample_callback(cs);
}
std::uint64_t env_number(const char* key,std::uint64_t fallback) {
    const auto* value=std::getenv(key);if(!value)return fallback;
    std::string text(value);std::size_t count=0;auto n=std::stoull(text,&count);
    if(count!=text.size()||text.empty()||text[0]=='-')throw std::invalid_argument(std::string("invalid ")+key);return n;
}
void shutdown_at_exit() {if(auto* a=adapter.load())if(a->recorder)a->recorder->shutdown();}
void connection_changed(Adapter& a,bool connected) {
    std::lock_guard<std::mutex> lock(a.connection_mutex);
    a.connected=connected;if(connected)++a.generation;
    else if(a.recorder)a.recorder->request_stop(Stop::disconnected);
}
void prepare(Adapter& a,CS& cs) {
    a.master_identity=&cs.master();a.controller_identity=&cs.controller();a.custom_identity=&cs.customModule();
    const auto count=cs.controller().motorPool().size();
    if(count==0||count>max_axes)throw std::runtime_error("motor count must be between 1 and 32");
    a.master=dynamic_cast<aris::control::EthercatMaster*>(&cs.master());
    a.robot=dynamic_cast<kaanh::robot::Robot*>(&cs.customModule());
    if(a.master)a.slave_states.resize(a.master->aris::control::Master::slavePool().size());
    json axes=json::array();
    for(std::size_t i=0;i<count;++i) {
        auto& motor=cs.controller().motorPool()[i];MotorView view;view.motor=&motor;
        json axis={{"motor_id",i},{"pos_factor",motor.posFactor()},{"pos_offset",motor.posOffset()},{"vel_factor",motor.velFactor()},
                   {"position_unit","sdk_native"},{"velocity_unit","sdk_native_per_second"},{"torque_unit","sdk_native_unverified"},{"current_unit","sdk_native_unverified"}};
        if(auto* config=dynamic_cast<kaanh::robot::MotorConfig*>(&motor)) {
            auto type=config->getMotionType();axis["motion_type"]=type;
            axis["position_unit"]=type=="rotatory"?"rad":type=="linear"?"m":"sdk_native";
            axis["velocity_unit"]=type=="rotatory"?"rad/s":type=="linear"?"m/s":"sdk_native_per_second";
        }
        if(auto* ec=dynamic_cast<aris::control::EthercatMotor*>(&motor)) {
            view.slave=ec->slave();
            if(view.slave) {
                view.virtual_axis=view.slave->isVirtual();view.slave_index=view.slave->slaId();
                axis["slave_phy_id"]=view.slave->phyId();axis["slave_index"]=view.slave_index;axis["virtual"]=view.virtual_axis;
                auto mapped=[&](unsigned bit,std::uint16_t index,std::uint8_t sub) {if(view.slave->findPdoEntry(index,sub))view.fields|=1U<<bit;};
                mapped(0,ec->actualPosIndex(),ec->actualPosSubindex());mapped(1,ec->actualVelIndex(),ec->actualVelSubindex());
                mapped(2,ec->actualToqIndex(),ec->actualToqSubindex());mapped(3,ec->actualCurIndex(),ec->actualCurSubindex());
                mapped(4,ec->targetPosIndex(),ec->targetPosSubindex());mapped(5,ec->targetVelIndex(),ec->targetVelSubindex());mapped(6,ec->targetToqIndex(),ec->targetToqSubindex());
                mapped(7,ec->controlWordIndex(),ec->controlWordSubindex());mapped(8,ec->statusWordIndex(),ec->statusWordSubindex());
                mapped(9,ec->modeOfOperationIndex(),ec->modeOfOperationSubindex());mapped(10,ec->modeOfDisplayIndex(),ec->modeOfDisplaySubindex());
                if(motor.hasRtErrorCode())view.fields|=1U<<11;
            }
        }
        // No speculative reads of unmapped fields, and never an SDO in RT.
        axis["mapped_fields_mask"]=view.fields;axes.push_back(axis);a.motors.push_back(view);
    }
    json models=json::array();
    if(auto* multi=dynamic_cast<aris::dynamic::MultiModel*>(&cs.model())) {
        std::size_t first=0;
        for(auto& model:multi->subModels()) {models.push_back({{"name",model.name()},{"input_start",first},{"input_count",model.inputPosSize()}});first+=model.inputPosSize();}
    }
    a.metadata=json{{"sdk",KAANH_RECORDER_SDK_VERSION},{"source_port",5999},{"sample_period_ns",cs.master().samplePeriodNs()},
        {"sample_point","controller_post_strategy_before_bus_send"},{"axes",axes},{"models",models},
        {"model_mapping_note","model input order; do not infer physical axes if a custom transfer matrix is configured"},
        {"valid_bits",{{"robot",0},{"bus",1}}},{"robot_motion_note","SDK reserved state; use measured axis velocity to assess motion"}}.dump();
    Config c;if(const auto* p=std::getenv("KAANH_RECORD_DIR"))c.directory=p;
    c.sync_ms=env_number("KAANH_RECORD_SYNC_MS",100);c.heartbeat_ms=env_number("KAANH_RECORD_HEARTBEAT_MS",5000);
    c.segment_bytes=env_number("KAANH_RECORD_SEGMENT_BYTES",64ULL*1024*1024);c.total_bytes=env_number("KAANH_RECORD_TOTAL_BYTES",1024ULL*1024*1024);
    a.recorder=std::make_unique<Recorder>(c);
}
}
void install(CS& cs) {
    if(adapter.load())return;
    aris::server::WebInterface* target=nullptr;
    for(auto& interface:cs.interfacePool())if(auto* web=dynamic_cast<aris::server::WebInterface*>(&interface))if(web->socket().port()=="5999") {
        if(target)throw std::runtime_error("multiple 5999 interfaces configured");target=web;
    }
    if(!target)return; // Offline authentication tests do not configure networking.
    // Process lifetime storage: SDK may still call the RT hook during teardown.
    auto* a=new Adapter;a->interface=target;a->socket=&target->socket();a->connected=target->isConnected();
    try {prepare(*a,cs);}catch(const std::exception& e) {a->setup_error=e.what();std::cerr<<"[runtime_recorder] unavailable: "<<e.what()<<std::endl;}
    real_set_post()(&cs,&chained_post);
    adapter.store(a,std::memory_order_release);
    constexpr unsigned priority=0x524c4f47;
    target->resetOnConnected(priority,[](const aris::server::Interface* i) {connection_event(i,true);});
    target->resetOnDisconnected(priority,[](const aris::server::Interface* i) {connection_event(i,false);});
    std::atexit(shutdown_at_exit);
    std::cout<<"[runtime_recorder] 5999 ready; send record_start to record, heartbeat every 1 second; recording is off."<<std::endl;
}
void connection_event(const aris::server::Interface* interface,bool connected) {
    if(auto* a=adapter.load(std::memory_order_acquire))if(interface==a->interface)connection_changed(*a,connected);
}
void socket_disconnected(aris::core::Socket* socket) {
    if(auto* a=adapter.load(std::memory_order_acquire))if(socket==a->socket) {
        // Socket callbacks may hold SDK locks: never wait for command/SDK locks here.
        a->connected.store(false,std::memory_order_release);
        if(a->recorder)a->recorder->request_stop(Stop::disconnected);
    }
}
void sample_callback(CS& cs) noexcept {
    auto* a=adapter.load(std::memory_order_acquire);if(!a||!a->recorder)return;
    const auto token=a->recorder->token();if(!token)return;
    try {
        if(&cs.controller()!=a->controller_identity||&cs.master()!=a->master_identity||&cs.customModule()!=a->custom_identity||cs.controller().motorPool().size()!=a->motors.size()||
            (a->master&&a->master->aris::control::Master::slavePool().size()!=a->slave_states.size())) {
            a->recorder->sampling_failed();return;
        }
        Sample s;s.cycle=cs.globalCount();s.monotonic_ns=monotonic_ns();
        s.axis_count=a->motors.size();s.controller_error=cs.errorCode();
        if(s.controller_error)if(const auto* message=cs.errorMsg()) {
            std::size_t i=0;for(;i+1<s.error_message.size()&&message[i];++i)s.error_message[i]=message[i];
        }
        if(a->robot) {s.valid|=1;s.robot_status=static_cast<int>(a->robot->robotStatus());s.op_mode=static_cast<int>(a->robot->robotOpMode());s.activate=static_cast<int>(a->robot->robotActivate());s.motion=static_cast<int>(a->robot->robotMotion());}
        if(a->master) {aris::control::EthercatMaster::MasterLinkState state{};a->master->getLinkState(&state,a->slave_states.data());s.valid|=2;s.bus_link=state.link_up;s.slaves_responding=state.slaves_responding;}
        for(std::size_t i=0;i<a->motors.size();++i) {
            const auto& view=a->motors[i];auto& out=s.axes[i];
            if(&cs.controller().motorPool()[i]!=view.motor) {a->recorder->sampling_failed();return;}
            auto& motor=*view.motor;
            bool feedback=false;
            if(view.virtual_axis) {out.link=4;}
            else if(a->master&&view.slave&&view.slave_index<a->slave_states.size()) {const auto& state=a->slave_states[view.slave_index];out.link=(state.online?1:0)|(state.operational?2:0);feedback=s.bus_link&&state.online&&state.operational;}
            // Command PDO values remain useful after a drive disappears. Mark
            // feedback invalid rather than treating stale PDO data as current.
            out.valid=view.fields;if(!feedback)out.valid&=~((1U<<0)|(1U<<1)|(1U<<2)|(1U<<3)|(1U<<8)|(1U<<10)|(1U<<11));
            const auto nan=std::numeric_limits<double>::quiet_NaN();
            out.actual_pos=out.valid&1?motor.actualPos():nan;out.actual_vel=out.valid&2?motor.actualVel():nan;
            out.actual_torque=out.valid&4?motor.actualToq():nan;out.actual_current=out.valid&8?motor.actualCur():nan;
            out.target_pos=out.valid&16?motor.targetPos():nan;out.target_vel=out.valid&32?motor.targetVel():nan;out.target_torque=out.valid&64?motor.targetToq():nan;
            if(out.valid&128)out.control_word=motor.controlWord();if(out.valid&256)out.status_word=motor.statusWord();
            if(out.valid&512)out.command_mode=motor.modeOfOperation();if(out.valid&1024)out.display_mode=motor.modeOfDisplay();
            if(out.valid&2048)out.error_code=motor.errorCodeRt();
        }
        a->recorder->submit(s,token);
    } catch(...) {a->recorder->sampling_failed();}
}
void controller_stopped() noexcept {if(auto* a=adapter.load())if(a->recorder)a->recorder->request_stop(Stop::shutdown);}
bool handle_command(std::string_view text,const std::function<void(std::string)>& reply,aris::server::Interface* caller) {
    while(!text.empty()&&(text.back()=='\0'||text.back()==' '||text.back()=='\n'||text.back()=='\r'||text.back()=='\t'))text.remove_suffix(1);
    while(!text.empty()&&(text.front()==' '||text.front()=='\t'||text.front()=='\n'||text.front()=='\r'))text.remove_prefix(1);
    auto token=text.substr(0,text.find_first_of(" \t\r\n"));
    const bool recognized=token=="record_start"||token=="record_status"||token=="record_heartbeat";
    auto* a=adapter.load(std::memory_order_acquire);
    if(!recognized) {
        if(a&&caller==a->interface&&a->recorder) {std::lock_guard<std::mutex> lock(a->connection_mutex);if(a->connected)a->recorder->touch();}
        return false;
    }
    json result;
    try {
        if(!a)throw std::runtime_error("runtime recorder is unavailable");
        std::lock_guard<std::mutex> lock(a->connection_mutex);
        if(caller!=a->interface||!a->connected||!caller->isConnected())throw std::runtime_error("recorder commands require the connected 5999 interface");
        if(text!=token)throw std::runtime_error("recorder commands take no arguments");
        if(!a->recorder)throw std::runtime_error(a->setup_error);
        a->recorder->touch();
        if(token=="record_start") {auto metadata=json::parse(a->metadata);metadata["connection_generation"]=a->generation;a->recorder->start(metadata.dump());}
        result={{"ret_code",0},{"ret_msg",""},{"ret_context",json::parse(a->recorder->status())}};
        result["ret_context"]["connected"]=true;
    } catch(const std::exception& e) {result={{"ret_code",-1},{"ret_msg",e.what()},{"ret_context",json::object()}};}
    if(reply)reply(result.dump());return true;
}
}

// Preserve every SDK callback registration, including registrations after init.
void aris::server::ControlServer::setRtPlanPostCallback(PostCallback callback) noexcept {
    runtime_log::previous_post.store(callback,std::memory_order_release);
    try {runtime_log::real_set_post()(this,runtime_log::adapter.load()?&runtime_log::chained_post:callback);}
    catch(const std::exception& e) {std::cerr<<"[runtime_recorder] "<<e.what()<<std::endl;}
}
void aris::server::ControlServer::stop() {
    using Fn=void(*)(aris::server::ControlServer*);
    static auto fn=reinterpret_cast<Fn>(dlsym(RTLD_NEXT,"_ZN4aris6server13ControlServer4stopEv"));
    if(!fn)throw std::runtime_error("cannot resolve SDK stop");
    runtime_log::controller_stopped();fn(this);
}
int kaanh::middleware::Shell::executeCmd(std::string_view text,std::function<void(std::string)> reply,aris::server::Interface* caller) {
    if(runtime_log::handle_command(text,reply,caller))return 0;
    using Fn=int(*)(kaanh::middleware::Shell*,std::string_view,std::function<void(std::string)>,aris::server::Interface*);
    static auto fn=reinterpret_cast<Fn>(dlsym(RTLD_NEXT,"_ZN5kaanh10middleware5Shell10executeCmdESt17basic_string_viewIcSt11char_traitsIcEESt8functionIFvNSt7__cxx1112basic_stringIcS4_SaIcEEEEEPN4aris6server9InterfaceE"));
    if(!fn)throw std::runtime_error("cannot resolve SDK Shell::executeCmd");return fn(this,text,std::move(reply),caller);
}

// Preserve the SDK socket callback even if application code clears Interface's
// callback list after initialization. Only the selected 5999 socket is recorded.
void aris::core::Socket::setOnLoseConnection(std::function<int(Socket*)> callback) {
    using Fn=void(*)(aris::core::Socket*,std::function<int(aris::core::Socket*)>);
    static auto original=reinterpret_cast<Fn>(dlsym(RTLD_NEXT,
        "_ZN4aris4core6Socket19setOnLoseConnectionESt8functionIFiPS1_EE"));
    if(!original)throw std::runtime_error("cannot resolve SDK socket loss callback setter");
    original(this,[callback=std::move(callback)](aris::core::Socket* socket) {
        runtime_log::socket_disconnected(socket);
        return callback?callback(socket):0;
    });
}
