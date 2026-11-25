// SDK objects and real middleware dispatch, with ControlServer::init replaced
// by an offline test double. Never start EtherCAT, controller RT or robot motion.
#include "aris.hpp"
#include "kaanh/middleware/shell.hpp"
#include "fixed_a.hpp"
#include <dlfcn.h>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
using Json=nlohmann::json;
void require(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
int main(int argc,char** argv){try{
    require(argc==3,"usage: test XML real|virtual|period");
    const std::string scenario=argv[2];
    std::ifstream source(argv[1]);std::string xml((std::istreambuf_iterator<char>(source)),{});
    require(!xml.empty(),"missing test XML");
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
    unsigned test_count=0,init_count=0;
    for(auto& plan:cs.planRoot().planPool()){
        if(plan.command().name()=="timed_aj"){
            plan.parse("timed_aj");
            require(plan.uint64Param("stream_id")==0,"task numbering must be automatic by default");
            require(plan.doubleParam("omega")==25&&plan.doubleParam("velocity_ff")==.8&&plan.doubleParam("velocity_bandwidth")==3&&plan.doubleParam("terminal_ff_time")==.04,"upstream default must match hardware-selected A");
            require(plan.doubleParam("delay")==.04&&plan.doubleParam("jerk")==5000&&plan.doubleParam("acceleration_ff")==0,"tracking limits/buffer changed");
            plan.parse("timed_aj --omega=30");
            bool rejected=false;try{plan.prepareNrt();}catch(const std::exception& e){rejected=std::string(e.what()).find("fixed to tested A")!=std::string::npos;}
            require(rejected,"explicit tuning must be rejected before robot/motor access");
        }
        if(plan.command().name()=="timed_aj_test"){
            ++test_count;plan.parse("timed_aj_test");
            require(plan.stringParam("preset")=="A","onboard default must match hardware-selected A");
            plan.parse("timed_aj_test --preset=baseline");
            require(plan.stringParam("preset")=="baseline","baseline must remain selectable");
            plan.parse("timed_aj_test --preset=B");
            require(plan.stringParam("preset")=="B","test command parameters not parsed");
        }
        if(plan.command().name()=="timed_aj_init"){
            ++init_count;plan.parse("timed_aj_init --speed=5 --acceleration=25 --jerk=500");
            require(plan.cmdParams().at("speed")=="5","init parameters not parsed");
        }
    }
    require(test_count==1&&init_count==1,"test/init XML commands missing or duplicated");
    auto* shell=dynamic_cast<kaanh::middleware::Shell*>(&cs.middleWare());require(shell,"SDK shell missing");
    auto command=[&](const char* text){Json result;static_cast<aris::server::MiddleWare*>(shell)->executeCmd(text,[&](std::string reply){result=Json::parse(reply);},nullptr);return result;};
    auto status=command("taj_status");require(status["implementation"]=="joint_tracking.TimedAj","middleware status not intercepted");
    require(status["parameter_policy"]=="fixed_A"&&status["motion_limits"]["source"]=="fixed_A","fixed limits not visible");
    require(status["gap_policy"]=="hold_and_resume"&&!status["waiting_for_input"].get<bool>()&&!status["final_reference_reached"].get<bool>(),"hold/resume capability/state missing");
    for(unsigned j=0;j<12;++j){
        require(std::abs(status["motion_limits"]["velocity_max_deg_s"][j].get<double>()-timed_aj::fixed_a::velocity_deg_s[j])<1e-9,"wrong fixed velocity");
        require(std::abs(status["motion_limits"]["acceleration_max_deg_s2"][j].get<double>()-225)<1e-9,"wrong fixed acceleration");
    }
    require(status["feedback_source"]==(scenario=="virtual"?"virtual":"real"),"feedback source is mislabelled");
    for(auto& flag:status["virtual_axes"])require(flag== (scenario=="virtual"),"per-axis feedback source mismatch");
    require(!status["active"].get<bool>()&&!status["ready"].get<bool>()&&!status["accepting"].get<bool>(),"registration must not start motion");
    require(command("taj_stop")["stop_requested"]==true,"stop command not registered");
    std::cout<<"PASS "<<scenario<<": SDK Plan command, new parameters, middleware status/stop, repeated init, no active motion\n";
    return 0;
}catch(const std::exception& e){std::cerr<<"registration test: "<<e.what()<<'\n';return 1;}}
