#include "recording_writer.hpp"
#include <chrono>
#include <future>
#include <iostream>
#include <vector>
using namespace timed_aj;
void require(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
int main(){try{
    RecordingWriter writer;
    std::promise<void> entered,release;
    auto gate=release.get_future().share();
    std::vector<unsigned> completed;
    writer.submit([&]{entered.set_value();gate.wait();completed.push_back(1);});
    entered.get_future().wait();
    // A blocked disk job must not block submission/stop processing of a new stream.
    const auto begin=std::chrono::steady_clock::now();
    writer.submit([&]{completed.push_back(2);});
    const auto elapsed=std::chrono::steady_clock::now()-begin;
    const auto pending=writer.pending.load();
    writer.submit([]{throw std::runtime_error("injected disk failure");});
    writer.submit([&]{completed.push_back(3);});
    release.set_value();writer.close();
    require(elapsed<std::chrono::milliseconds(100),"slow disk blocks control-side submission");
    require(pending==2,"pending recording status incorrect");
    require(completed==std::vector<unsigned>({1,2,3}),"recordings lost/reordered, or disk failure stranded later jobs");
    require(writer.pending==0&&writer.errors==1,"shutdown must drain jobs and preserve disk errors");
    std::cout<<"PASS slow disk isolation, multi-stream ordering, failure recovery and shutdown drain\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
