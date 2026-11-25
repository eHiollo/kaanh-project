// Test process only: lower RT priority and replace the EtherCAT kernel transport.
#include <pthread.h>
#include <dlfcn.h>
#include <cstdlib>
#include <cerrno>
extern "C" int pthread_setschedparam(pthread_t thread,int policy,const sched_param* requested) noexcept {
    using Fn=int(*)(pthread_t,int,const sched_param*);
    static auto next=reinterpret_cast<Fn>(dlsym(RTLD_NEXT,"pthread_setschedparam"));
    if(!next)return ENOSYS;
    if(!requested)return EINVAL;
    auto p=*requested;
    if(const auto* value=std::getenv("JT_VIRTUAL_RT_PRIORITY")){
        const int ceiling=std::atoi(value);
        if(ceiling<1||ceiling>20)return EINVAL;
        if((policy==SCHED_FIFO||policy==SCHED_RR)&&p.sched_priority>ceiling)p.sched_priority=ceiling;
    }
    return next(thread,policy,&p);
}

#include "aris/control/ethercat_kernel.hpp"
#include <atomic>
#include <string>
#include <stdexcept>
#include <unistd.h>
#include <cstring>
#include <ecrt.h>
namespace {
std::atomic<aris::control::EthercatMaster*> virtual_master{nullptr};
std::atomic<unsigned> virtual_requests{0},kernel_denials{0};
void require_virtual(aris::control::EthercatMaster* master){
    if(master!=virtual_master.load(std::memory_order_acquire))std::abort();
}
}
// Block any unforeseen direct SDK request as well; never reserve the device.
extern "C" ec_master_t* ecrt_request_master(unsigned int){++kernel_denials;errno=EPERM;return nullptr;}
extern "C" ec_master_t* ecrt_open_master(unsigned int){++kernel_denials;errno=EPERM;return nullptr;}
extern "C" unsigned jt_virtual_bus_requests(){return virtual_requests.load();}
extern "C" unsigned jt_virtual_kernel_denials(){return kernel_denials.load();}
namespace aris::control {
void aris_ecrt_master_request(EthercatMaster* master){
    const auto* mode=std::getenv("JT_PARALLEL_VIRTUAL");
    const auto* host_ns=std::getenv("JT_HOST_NETNS");
    char current[128]{};auto length=readlink("/proc/self/ns/net",current,sizeof(current)-1);
    if(!mode||std::strcmp(mode,"1")||!host_ns||length<=0||std::string(current,length)==host_ns)
        throw std::runtime_error("virtual bus adapter requires an isolated network namespace");
    if(master->slavePool().size()!=14||master->samplePeriodNs()!=4000000)
        throw std::runtime_error("virtual bus adapter topology mismatch");
    for(auto& slave:master->slavePool())if(!slave.isVirtual())
        throw std::runtime_error("virtual bus adapter refuses any real slave");
    virtual_master.store(master,std::memory_order_release);++virtual_requests;
}
void aris_ecrt_master_stop(EthercatMaster* m){require_virtual(m);}
void aris_ecrt_master_recv(EthercatMaster* m){require_virtual(m);}
void aris_ecrt_master_send(EthercatMaster* m){require_virtual(m);}
void aris_ecrt_master_queue(EthercatMaster* m){require_virtual(m);}
void aris_ecrt_master_sync(EthercatMaster* m){require_virtual(m);}
void aris_ecrt_master_link_state(EthercatMaster* m,EthercatMaster::MasterLinkState* s){
    require_virtual(m);*s={};s->slaves_responding=m->slavePool().size();s->al_states=8;s->link_up=1;
}
void aris_ecrt_master_link_state(EthercatMaster* m,EthercatMaster::MasterLinkState* s,EthercatMaster::SlaveLinkState* slaves){
    aris_ecrt_master_link_state(m,s);
    for(unsigned i=0;i<m->slavePool().size();++i){slaves[i]={};slaves[i].online=1;slaves[i].operational=1;slaves[i].al_state=8;}
}
int aris_ecrt_scan(EthercatMaster*){throw std::runtime_error("bus scan disabled in parallel virtual SDK");}
}
