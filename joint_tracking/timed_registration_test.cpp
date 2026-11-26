// SDK objects and real middleware dispatch, with ControlServer::init replaced
// by an offline test double. Never start EtherCAT, controller RT or robot motion.
#include "aris.hpp"
#include "kaanh/middleware/shell.hpp"
#include "fixed_a.hpp"
#include "joint_status.hpp"
#include <dlfcn.h>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>
#include <thread>
#include <chrono>
using Json=nlohmann::json;
void require(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
int main(int argc,char** argv){try{
    require(argc==3,"usage: test XML real|virtual|period");
    const std::string scenario=argv[2];
    std::ifstream source(argv[1]);std::string xml((std::istreambuf_iterator<char>(source)),{});
    require(!xml.empty(),"missing test XML");
    if(scenario=="missing")for(const std::string name:{"TimedAj","TimedAjTest","TimedAjInit","TimedEe","TimedEeInit","TimedEeTest"}){
        const auto open="<joint_tracking."+name+" name=";
        const auto close="</joint_tracking."+name+">";
        const auto begin=xml.find(open);require(begin!=std::string::npos,"missing source plan");
        const auto end=xml.find(close,begin);require(end!=std::string::npos,"missing closing plan");
        xml.erase(begin,end+close.size()-begin);
    }
    if(scenario=="tampered"){
        auto begin=xml.find("<joint_tracking.TimedAj name=\"timed_aj\">");
        auto end=xml.find("</joint_tracking.TimedAj>",begin);
        require(begin!=std::string::npos&&end!=std::string::npos,"timed XML missing");
        xml.replace(begin,end-begin,"<joint_tracking.TimedAj name=\"timed_aj\"><Command __prop_name__=\"command\" name=\"timed_aj\"><GroupParam name=\"options\"><Param name=\"stream_id\" default=\"1\"/><Param name=\"omega\" default=\"60\"/><Param name=\"delay\" default=\"0.100\"/></GroupParam></Command>");
    }
    if(scenario=="virtual")for(std::size_t i=0;(i=xml.find("is_virtual=\"false\"",i))!=std::string::npos;){xml.replace(i,18,"is_virtual=\"true\"");i+=17;}
    auto& cs=aris::server::ControlServer::instance();aris::core::fromXmlString(cs,xml);
    auto count=reinterpret_cast<int(*)()>(dlsym(RTLD_DEFAULT,"offline_init_calls"));require(count,"offline init double missing; refusing to call init");
    if(scenario=="period"){
        cs.master().setSamplePeriodNs(2000000);bool refused=false;
        try{cs.init();}catch(const std::exception&){refused=true;}
        require(refused&&count()==0,"invalid control period must be rejected before SDK init");
        std::cout<<"PASS wrong period rejected before SDK initialization\n";return 0;
    }
    cs.init();cs.init();require(count()==2,"init delegation must remain intact and idempotent");
    unsigned installed=0;
    for(auto& plan:cs.planRoot().planPool())if(plan.command().name()=="timed_aj"){
        ++installed;const auto command=aris::core::toXmlString(plan.command());
        require(command.find("velocity_bandwidth")!=std::string::npos&&command.find("terminal_ff_time")!=std::string::npos,"new parameters not registered");
    }
    require(installed==1,"exactly one timed_aj command required");
    cs.planRoot().init(); // Real SDK normally initializes the parser inside init.
    unsigned test_count=0,init_count=0,ee_count=0,ee_init_count=0,ee_test_count=0;
    for(auto& plan:cs.planRoot().planPool()){
        if(plan.command().name()=="timed_aj"){
            plan.parse("timed_aj");
            require(plan.uint64Param("stream_id")==0,"task numbering must be automatic by default");
            require(plan.doubleParam("omega")==25&&plan.doubleParam("velocity_ff")==.8&&plan.doubleParam("velocity_bandwidth")==3&&plan.doubleParam("terminal_ff_time")==.04,"upstream default must match hardware-selected A");
            require(plan.doubleParam("delay")==0&&plan.doubleParam("jerk")==5000&&plan.doubleParam("acceleration_ff")==0,"tracking limits/buffer changed");
            plan.parse("timed_aj --delay=0.04");
            require(plan.doubleParam("delay")==.04,"40ms comparison command missing");
            plan.parse("timed_aj --omega=30");
            bool rejected=false;try{plan.prepareNrt();}catch(const std::exception& e){rejected=std::string(e.what()).find("fixed to tested A")!=std::string::npos;}
            require(rejected,"explicit tuning must be rejected before robot/motor access");
        }
        if(plan.command().name()=="timed_ee_init"){
            ++ee_init_count;plan.parse("timed_ee_init");
            require(plan.doubleParam("speed")==5&&plan.doubleParam("acceleration")==25&&plan.doubleParam("jerk")==500,"EE init slow defaults missing");
        }
        if(plan.command().name()=="timed_ee_test"){
            ++ee_test_count;plan.parse("timed_ee_test");require(plan.uint64Param("stream_id")==0,"EE test numbering must be automatic");
        }
        if(plan.command().name()=="timed_ee"){
            ++ee_count;plan.parse("timed_ee");require(plan.uint64Param("stream_id")==0,"EE task numbering must be automatic");
        }
        if(plan.command().name()=="timed_aj_test"){
            ++test_count;plan.parse("timed_aj_test");
            require(plan.stringParam("preset")=="A","onboard default must match hardware-selected A");
            plan.parse("timed_aj_test --preset=baseline");
            require(plan.stringParam("preset")=="baseline","baseline must remain selectable");
            plan.parse("timed_aj_test --preset=A40");
            require(plan.stringParam("preset")=="A40","old A40 comparison command missing");
            plan.parse("timed_aj_test --preset=capture_hold");
            require(plan.stringParam("preset")=="capture_hold","capture hold preset missing");
            plan.parse("timed_aj_test --preset=capture_direct");
            require(plan.stringParam("preset")=="capture_direct","capture direct preset missing");
            plan.parse("timed_aj_test --preset=capture_fast");
            require(plan.stringParam("preset")=="capture_fast","capture fast preset missing");
            plan.parse("timed_aj_test --preset=B");
            require(plan.stringParam("preset")=="B","test command parameters not parsed");
        }
        if(plan.command().name()=="timed_aj_init"){
            ++init_count;plan.parse("timed_aj_init --speed=5 --acceleration=25 --jerk=500");
            require(plan.cmdParams().at("speed")=="5","init parameters not parsed");
        }
    }
    require(ee_count==1&&test_count==1&&init_count==1&&ee_init_count==1&&ee_test_count==1,"test/init XML commands missing or duplicated");
    auto* shell=dynamic_cast<kaanh::middleware::Shell*>(&cs.middleWare());require(shell,"SDK shell missing");
    auto command=[&](const char* text){Json result;static_cast<aris::server::MiddleWare*>(shell)->executeCmd(text,[&](std::string reply){result=Json::parse(reply);},nullptr);return result;};
    auto ee_status=command("tee_status");require(ee_status["pose_convention"]=="xyz_m_quaternion_xyzw"&&ee_status["frame"]=="wobj0"&&ee_status["tool"]=="tool1","EE status command missing");
    require(ee_status["implementation"]=="joint_tracking.TimedEe"&&ee_status["control_space"]=="ee"&&ee_status["parameter_policy"]=="fixed_A"&&ee_status["motion_limits"]["source"]=="fixed_A","fresh EE startup must not require a previous EE run");
    require(!ee_status["active"].get<bool>()&&ee_status["stream_id"]==0,"EE status must not start motion or manufacture an owner");
    require(command("tee_stop")["stop_requested"]==false,"EE stop must not affect inactive joint mode");
    {
        auto idle=command("taj_status");idle["control_space"]="ee";idle["implementation"]="joint_tracking.TimedEe";
        idle["parameter_policy"]="test_endpoint_capture";idle["motion_limits"]["source"]="test_endpoint_capture";
        idle["parameters"]["endpoint_tolerance_deg"]=.3;idle["input_source"]="sample30_ee_fk_ik";
        idle["received"]=30;idle["consumed"]=30;idle["stream_id"]=4;
        const auto joint=timed_aj::joint_startup_status(idle);
        require(joint["implementation"]=="joint_tracking.TimedAj"&&joint["control_space"]=="joint"&&joint["input_source"]=="udp","idle EE result blocks joint startup");
        require(joint["parameter_policy"]=="fixed_A"&&joint["motion_limits"]["source"]=="fixed_A"&&joint["parameters"]["endpoint_tolerance_deg"]==.5,"idle joint startup must report production parameters");
        require(joint["stream_id"]==4&&!joint["active"].get<bool>()&&!joint["accepting"].get<bool>()&&joint["consumed"]==0,"idle projection corrupts ownership or execution state");
        require(joint["last_execution"]==idle,"completed EE diagnostic result was lost");
        idle["active"]=true;require(timed_aj::joint_startup_status(idle)==idle,"active EE ownership must never be hidden");
        idle["active"]=false;idle["control_space"]="joint";idle["input_source"]="init";
        require(timed_aj::joint_startup_status(idle)["parameter_policy"]=="fixed_A","old init parameters must not block startup");
        const auto ee=timed_aj::ee_startup_status(idle);
        require(ee["implementation"]=="joint_tracking.TimedEe"&&ee["control_space"]=="ee"&&ee["input_source"]=="udp"&&ee["parameter_policy"]=="fixed_A","joint/init history must not block EE startup");
        require(ee["stream_id"]==4&&ee["last_execution"]==idle&&ee["parameters"]["endpoint_tolerance_deg"]==.3,"EE startup loses history, ID or configured tolerance");
        idle["active"]=true;require(timed_aj::ee_startup_status(idle)==idle,"active joint owner must remain visible");
        const auto production=command("taj_status");require(timed_aj::joint_startup_status(production)==production,"production joint status must remain unchanged");
    }
    auto status=command("taj_status");require(status["implementation"]=="joint_tracking.TimedAj","middleware status not intercepted");
    require(status["udp_bind_address"]==(scenario=="network"?"0.0.0.0":"127.0.0.1"),"UDP listener address differs from configuration");
    if(scenario=="network"){
        // Probe only this mocked-init instance's ephemeral socket, never UDP10000.
        ifaddrs* addresses=nullptr;require(getifaddrs(&addresses)==0,"cannot enumerate local IPv4 addresses");
        sockaddr_in destination{};bool found=false;
        for(auto* a=addresses;a;a=a->ifa_next)if(a->ifa_addr&&a->ifa_addr->sa_family==AF_INET&&(a->ifa_flags&IFF_UP)&&!(a->ifa_flags&IFF_LOOPBACK)){
            destination=*reinterpret_cast<sockaddr_in*>(a->ifa_addr);found=true;break;}
        freeifaddrs(addresses);
        if(found){
            destination.sin_port=htons(status["udp_port"].get<unsigned>());
            require(destination.sin_port!=htons(10000),"network probe must use isolated ephemeral port");
            const auto before=status["rejected"].get<unsigned>();
            const int probe=socket(AF_INET,SOCK_DGRAM,0);require(probe>=0,"probe socket failed");
            const char body[]="{\"network_probe\":true}";
            const auto sent=sendto(probe,body,sizeof(body)-1,0,reinterpret_cast<sockaddr*>(&destination),sizeof(destination));close(probe);
            require(sent==sizeof(body)-1,"non-loopback UDP send failed");
            bool received=false;for(unsigned n=0;n<100;++n){
                if(command("taj_status")["rejected"].get<unsigned>()>before){received=true;break;}
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            require(received,"wildcard listener did not receive packet addressed to local network interface");
            char host[INET_ADDRSTRLEN]{};inet_ntop(AF_INET,&destination.sin_addr,host,sizeof(host));
            std::cout<<"PASS UDP received through network address "<<host<<" at isolated port; inactive probe rejected, no motion\n";
        }else std::cout<<"SKIP non-loopback probe: no active IPv4 network interface\n";
    }
    require(status["parameter_policy"]=="fixed_A"&&status["motion_limits"]["source"]=="fixed_A","fixed limits not visible");
    require(status["tracking_profile"]=="capture_fast"&&status["parameters"]["endpoint_capture_mode"]==2&&status["parameters"]["endpoint_tolerance_deg"]==.5,"production fast capture not visible");
    require(status["parameters"]["jerk_deg_s3"]==12000,"production jerk must report actual fixed limit");
    require(status["gap_policy"]=="hold_and_resume"&&!status["waiting_for_input"].get<bool>()&&!status["final_reference_reached"].get<bool>(),"hold/resume capability/state missing");
    for(unsigned j=0;j<12;++j){
        require(std::abs(status["motion_limits"]["velocity_max_deg_s"][j].get<double>()-timed_aj::fixed_a::velocity_deg_s[j])<1e-9,"wrong fixed velocity");
        require(std::abs(status["motion_limits"]["acceleration_max_deg_s2"][j].get<double>()-450)<1e-9,"wrong fixed acceleration");
    }
    require(status["feedback_source"]==(scenario=="virtual"?"virtual":"real"),"feedback source is mislabelled");
    for(auto& flag:status["virtual_axes"])require(flag== (scenario=="virtual"),"per-axis feedback source mismatch");
    require(!status["active"].get<bool>()&&!status["ready"].get<bool>()&&!status["accepting"].get<bool>(),"registration must not start motion");
    require(command("taj_stop")["stop_requested"]==true,"stop command not registered");
    std::cout<<"PASS "<<scenario<<": SDK Plan command, new parameters, middleware status/stop, repeated init, no active motion\n";
    return 0;
}catch(const std::exception& e){std::cerr<<"registration test: "<<e.what()<<'\n';return 1;}}
