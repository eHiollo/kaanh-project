#include "sdk_adapter.hpp"
#include "recorder.hpp"
#include "kaanh/middleware/shell.hpp"
#include "kaanh/robot/robot.hpp"
#include <chrono>
#include <cstdlib>
#include <dlfcn.h>
#include <iostream>
#include <new>
#include <stdexcept>
#include <thread>
#include <unistd.h>
using json=nlohmann::json;
thread_local bool track_sample_allocations=false;
thread_local unsigned sample_allocations=0;
void* operator new(std::size_t n) {if(track_sample_allocations)++sample_allocations;if(auto* p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void operator delete(void* p) noexcept {std::free(p);}
void operator delete(void* p,std::size_t) noexcept {std::free(p);}
void require(bool b,const char* text) {if(!b)throw std::runtime_error(text);}
class OfflineInterface:public aris::server::WebInterface {
public:
    explicit OfflineInterface(const char* name,const char* port):WebInterface(name,port) {}
    bool connected=false;
    bool isConnected() const override {return connected;}
    void connection(bool value) {connected=value;runtime_log::connection_event(this,value);}
};
void wait_complete(const std::string& path,unsigned samples) {
    for(unsigned i=0;i<2000;++i) {auto r=runtime_log::inspect(path);if(r.session_complete) {require(r.samples==samples,"incorrect sample count");return;}std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    throw std::runtime_error("disconnect did not finish session");
}
int main() {
    try {
        auto directory=std::filesystem::temp_directory_path()/("recorder-offline-sdk-"+std::to_string(getpid()));
        setenv("KAANH_RECORD_DIR",directory.c_str(),1);setenv("KAANH_RECORD_HEARTBEAT_MS","300",1);
        auto& cs=aris::server::ControlServer::instance();cs.resetModel(new aris::dynamic::MultiModel);
        auto* shell=new kaanh::middleware::Shell;cs.resetMiddleWare(shell);cs.resetCustomModule(new kaanh::robot::Robot);
        cs.resetMaster(new aris::control::Master);cs.master().setSamplePeriodNs(4000000);cs.resetController(new aris::control::Controller);
        for(int i=0;i<12;++i)cs.controller().motorPool().push_back(new aris::control::EthercatMotor);
        cs.resetInterfacePool(new aris::core::PointerArray<aris::server::Interface>);
        auto* target=new OfflineInterface("get_interface","5999");auto* other=new OfflineInterface("other_interface","5867");
        cs.interfacePool().push_back(target);cs.interfacePool().push_back(other);runtime_log::install(cs);
        // Dispatch through the real SDK middleware virtual entry, not a mocked
        // command parser. Connection events use the production event bridge.
        auto command=[&](const char* text,aris::server::Interface* caller) {
            json result;static_cast<aris::server::MiddleWare*>(shell)->executeCmd(text,[&](std::string reply){result=json::parse(reply);},caller);return result;
        };
        require(command("record_start",target)["ret_code"]==-1,"disconnected start accepted");
        target->connection(true);other->connection(true);
        runtime_log::sample_callback(cs);require(!std::filesystem::exists(directory),"connection alone created logs");
        require(command("record_start",other)["ret_code"]==-1,"wrong interface accepted");
        require(command("record_start",nullptr)["ret_code"]==-1,"local command accepted");
        require(command("record_start invalid",target)["ret_code"]==-1,"invalid arguments accepted");
        auto result=command("record_start",target);require(result["ret_code"]==0&&result["ret_context"]["recording"]==true,"start failed");
        auto id=result["ret_context"]["session_id"];auto path=result["ret_context"]["file"].get<std::string>();
        for(int i=0;i<20;++i) {
            auto& robot=kaanh::robot::Robot::instanceInCs();robot.setRobotMotion(i%2?kaanh::robot::RobotMotion::kRunning:kaanh::robot::RobotMotion::kStopped);
            robot.setRobotStatus(i==10?kaanh::robot::RobotStatus::kError:kaanh::robot::RobotStatus::kNormal);
            if(i==10)cs.setErrorCode(-42,"offline fault for diagnostic capture");
            if(i==11)cs.setErrorCode(0);
            track_sample_allocations=true;runtime_log::sample_callback(cs);track_sample_allocations=false;
            require(sample_allocations==0,"RT sample hook allocated heap memory");
        }
        other->connection(false);require(command("record_status",target)["ret_context"]["recording"]==true,"foreign disconnect stopped recording");
        require(command("record_start",target)["ret_context"]["session_id"]==id,"repeated start created a second session");
        require(command("record_heartbeat",target)["ret_code"]==0,"heartbeat rejected");
        bool delegated=false;require(!runtime_log::handle_command("get",[&](std::string){delegated=true;},target)&&!delegated,"existing get intercepted");
        target->connection(false);wait_complete(path,20);
        target->connection(true);require(command("record_status",target)["ret_context"]["recording"]==false,"reconnect auto-started recording");
        runtime_log::sample_callback(cs);require(runtime_log::inspect(path).samples==20,"idle reconnect appended samples");
        result=command("record_start",target);require(result["ret_context"]["session_id"]!=id,"reconnect reused prior session");
        path=result["ret_context"]["file"].get<std::string>();runtime_log::sample_callback(cs);
        // No heartbeat: verify failure to observe a clean socket close still
        // ends and saves the session without affecting the robot control loop.
        wait_complete(path,1);result=command("record_status",target);
        require(result["ret_context"]["stop_reason"]=="heartbeat_timeout","silent loss did not time out");
        target->connection(false);runtime_log::controller_stopped();
        std::filesystem::remove_all(directory);
        std::cout<<"PASS real SDK middleware entry, port ownership, explicit start, motion/fault continuity, disconnect, reconnect, heartbeat timeout"<<std::endl;return 0;
    }catch(const std::exception& e) {std::cerr<<"offline SDK adapter: "<<e.what()<<std::endl;return 1;}
}
