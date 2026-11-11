#include "sdk_adapter.hpp"
#include "recorder.hpp"
#include "kaanh/middleware/shell.hpp"
#include "kaanh/robot/robot.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cerrno>
#include <deque>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

using json=nlohmann::json;
struct SocketUnavailable {};
void require(bool b,const char* m) {if(!b)throw std::runtime_error(m);}
unsigned free_port() {
    int fd=::socket(AF_INET,SOCK_STREAM,0);if(fd<0&&(errno==EPERM||errno==EACCES))throw SocketUnavailable{};require(fd>=0,"socket");sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    require(::bind(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0,"bind ephemeral");socklen_t n=sizeof(address);require(::getsockname(fd,reinterpret_cast<sockaddr*>(&address),&n)==0,"getsockname");auto port=ntohs(address.sin_port);::close(fd);return port;
}
struct Client {
    std::mutex mutex;std::condition_variable cv;std::deque<std::string> replies;
    aris::core::Socket socket;
    Client():socket("recorder_test_client","", "",aris::core::Socket::Type::WEB) {
        socket.setConnectTimeoutMs(2000);
        socket.setOnReceivedMsg([this](aris::core::Socket*,aris::core::Msg& m) {std::lock_guard<std::mutex> lock(mutex);replies.push_back(m.toString());cv.notify_one();return 0;});
    }
    void connect(unsigned port) {socket.connect("127.0.0.1",std::to_string(port));}
    json command(const std::string& command) {
        socket.sendMsg(aris::core::Msg(command));std::unique_lock<std::mutex> lock(mutex);
        require(cv.wait_for(lock,std::chrono::seconds(3),[this]{return !replies.empty();}),"command response timed out");
        auto text=replies.front();replies.pop_front();while(!text.empty()&&text.back()=='\0')text.pop_back();return json::parse(text);
    }
};
int main() {
    try {
        auto directory=std::filesystem::temp_directory_path()/("recorder-sdk-test-"+std::to_string(getpid()));
        ::setenv("KAANH_RECORD_DIR",directory.c_str(),1);::setenv("KAANH_RECORD_HEARTBEAT_MS","1000",1);
        auto& cs=aris::server::ControlServer::instance();cs.resetModel(new aris::dynamic::MultiModel);cs.resetMiddleWare(new kaanh::middleware::Shell);
        cs.resetCustomModule(new kaanh::robot::Robot);cs.resetMaster(new aris::control::Master);cs.master().setSamplePeriodNs(4000000);
        cs.resetController(new aris::control::Controller);
        for(int i=0;i<12;++i)cs.controller().motorPool().push_back(new aris::control::EthercatMotor);
        cs.resetInterfacePool(new aris::core::PointerArray<aris::server::Interface>);
        auto* target=new aris::server::WebInterface("get_interface","5999");auto* other=new aris::server::WebInterface("other_interface","5867");
        cs.interfacePool().push_back(target);cs.interfacePool().push_back(other);
        runtime_log::install(cs);
        // SDK/application callback re-registration must not lose recorder teardown.
        target->removeAllOnDisconnected();
        // Select the configured 5999 interface, then exercise transport on two
        // ephemeral test ports. Never bind the deployed controller's ports.
        auto port=free_port(),other_port=free_port();target->socket().setPort(std::to_string(port));other->socket().setPort(std::to_string(other_port));
        target->open();other->open();
        Client client;client.connect(port);Client foreign;foreign.connect(other_port);
        for(int i=0;i<5;++i)runtime_log::sample_callback(cs);
        require(!std::filesystem::exists(directory),"connection alone recorded data");
        require(foreign.command("record_start")["ret_code"]==-1,"other interface authorized record_start");
        require(client.command("record_start invalid")["ret_code"]==-1,"unexpected start arguments accepted");
        auto reply=client.command("record_start");std::cout<<reply.dump()<<std::endl;
        require(reply["ret_code"]==0&&reply["ret_context"]["recording"]==true,"start failed");
        auto session=reply["ret_context"]["session_id"].get<std::string>();
        for(int i=0;i<30;++i) {
            auto& robot=kaanh::robot::Robot::instanceInCs();robot.setRobotMotion(i%2?kaanh::robot::RobotMotion::kRunning:kaanh::robot::RobotMotion::kStopped);
            robot.setRobotStatus(i==20?kaanh::robot::RobotStatus::kError:kaanh::robot::RobotStatus::kNormal);
            runtime_log::sample_callback(cs);std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }
        require(client.command("record_heartbeat")["ret_code"]==0,"heartbeat failed");
        reply=client.command("record_start");require(reply["ret_context"]["session_id"]==session,"repeat start changed session");
        auto path=reply["ret_context"]["file"].get<std::string>();client.socket.stop();
        for(unsigned i=0;i<1000&&!runtime_log::inspect(path).session_complete;++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));
        auto saved=runtime_log::inspect(path);require(saved.session_complete&&saved.samples==30,"disconnect failed to save all samples");
        client.connect(port);reply=client.command("record_status");require(reply["ret_context"]["recording"]==false,"reconnect resumed recording");
        require(reply["ret_context"]["stop_reason"]=="disconnected","disconnect fell back to heartbeat timeout");
        runtime_log::sample_callback(cs);require(runtime_log::inspect(path).samples==30,"reconnect appended old session");
        reply=client.command("record_start");require(reply["ret_context"]["session_id"]!=session,"new connection reused session");
        runtime_log::sample_callback(cs);client.socket.stop();foreign.socket.stop();target->close();other->close();
        runtime_log::controller_stopped();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        std::filesystem::remove_all(directory);
        std::cout<<"PASS SDK WebSocket source restriction, start, heartbeat, multi-stop, fault, disconnect, reconnect"<<std::endl;return 0;
    }catch(const SocketUnavailable&) {std::cout<<"SKIP: environment prohibits network sockets; run this transport test on the controller host"<<std::endl;return 77;}
    catch(const std::exception& e) {std::cerr<<"SDK adapter test: "<<e.what()<<std::endl;return 1;}
}
