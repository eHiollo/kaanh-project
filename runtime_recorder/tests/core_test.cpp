#include "recorder.hpp"
#include "kaanh/general/json.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unistd.h>
using namespace runtime_log;
using json=nlohmann::json;
void require(bool b,const char* message) {if(!b)throw std::runtime_error(message);}
json wait_closed(Recorder& r) {
    for(unsigned i=0;i<3000;++i) {auto status=json::parse(r.status());if(!status["closing"].get<bool>()&&!status["recording"].get<bool>())return status;std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    throw std::runtime_error("writer did not close");
}
Sample sample(std::uint64_t cycle) {Sample s;s.cycle=cycle;s.monotonic_ns=cycle*4000000;s.axis_count=12;s.valid=3;s.axes[0].actual_pos=1.234;s.axes[11].target_torque=99.5;return s;}
Config config(const std::string& directory) {Config c;c.directory=directory;c.heartbeat_ms=10000;c.sync_ms=10;return c;}
int main(int argc,char** argv) {
    try {
        std::string scenario=argc>1?argv[1]:"normal";
        auto directory=std::filesystem::temp_directory_path()/("recorder-test-"+std::to_string(getpid()));
        if(scenario=="crash_writer") {
            require(argc==3,"crash writer directory missing");auto c=config(argv[2]);Recorder r(c);r.start("{}");
            for(unsigned n=1;;++n) {r.submit(sample(n));r.touch();if(n%10==0&&json::parse(r.status())["synced"].get<int>()>0) {std::cout<<"SYNCED"<<std::endl;}std::this_thread::sleep_for(std::chrono::milliseconds(4));}
        }
        auto c=config(directory.string());
        if(scenario=="normal") {
            Recorder r(c);r.submit(sample(0));require(!std::filesystem::exists(directory),"idle recorder created files");
            auto session=r.start("{}");auto old_token=r.token();require(r.start("{}")==session,"repeat start split session");
            for(unsigned i=1;i<=120;++i) {auto s=sample(i);s.motion=i%2;s.robot_status=i>80?-1:0;r.submit(s);if(i%10==0)std::this_thread::sleep_for(std::chrono::milliseconds(2));}
            r.request_stop(Stop::disconnected);r.submit(sample(121));auto status=wait_closed(r);
            require(status["written"]==120&&status["dropped"]==0&&status["synced"]==120,"lost normal samples");
            auto result=inspect(status["file"].get<std::string>());require(result.samples==120&&result.session_complete,"invalid complete session");
            auto second=r.start("{}");require(second!=session,"reconnect reused session");r.submit(sample(122),old_token);r.submit(sample(123),r.token());r.request_stop(Stop::disconnected);
            status=wait_closed(r);require(status["written"]==1,"stale previous connection sample leaked");
        } else if(scenario=="timeout") {
            c.heartbeat_ms=30;Recorder r(c);r.start("{}");r.submit(sample(1));
            for(int i=0;i<6;++i) {r.touch();std::this_thread::sleep_for(std::chrono::milliseconds(10));require(r.active(),"heartbeat did not extend session");}
            auto status=wait_closed(r);require(status["stop_reason"]=="heartbeat_timeout"&&status["written"]==1,"timeout did not save");
        } else if(scenario=="overflow") {
            Recorder r(c);r.start("{}");for(unsigned i=0;i<100000;++i)r.submit(sample(i));
            r.request_stop(Stop::disconnected);auto status=wait_closed(r);
            require(status["dropped"].get<int>()>0,"overflow test did not fill buffer");
            require(status["attempted"].get<std::uint64_t>()==status["written"].get<std::uint64_t>()+status["dropped"].get<std::uint64_t>(),"drop accounting mismatch");
            require(inspect(status["file"].get<std::string>()).session_complete,"overflow file incomplete");
        } else if(scenario=="rotation") {
            c.segment_bytes=4096;c.total_bytes=1024*1024;Recorder r(c);auto id=r.start("{}");
            for(unsigned i=1;i<=100;++i)r.submit(sample(i));r.request_stop(Stop::disconnected);wait_closed(r);
            unsigned files=0,total=0,ends=0;for(const auto& e:std::filesystem::directory_iterator(directory))if(e.path().extension()==".rlog") {auto check=inspect(e.path());require(check.segment_complete&&check.trailing_bytes==0,"bad rotated segment");total+=check.samples;ends+=check.session_complete;++files;}
            require(files>1&&total==100&&ends==1,"rotation split logical session");
        } else if(scenario=="capacity") {
            c.segment_bytes=4096;c.total_bytes=8192;Recorder r(c);r.start("{}");for(unsigned i=1;i<=100;++i)r.submit(sample(i));
            auto status=wait_closed(r);require(status["stop_reason"]=="capacity_limit"&&!status["error"].get<std::string>().empty(),"capacity error hidden");
            std::uint64_t bytes=0;for(const auto& e:std::filesystem::directory_iterator(directory))bytes+=e.file_size();require(bytes<=c.total_bytes,"capacity exceeded");
        } else if(scenario=="write_error") {
            Recorder r(c);r.start("{}");auto path=json::parse(r.status())["file"].get<std::string>();
            // Close the active log descriptor behind the writer to inject EBADF.
            bool closed=false;for(int fd=3;fd<1024;++fd) {std::error_code ec;auto target=std::filesystem::read_symlink("/proc/self/fd/"+std::to_string(fd),ec);if(!ec&&target==path) {::close(fd);closed=true;break;}}
            require(closed,"cannot inject IO error");r.submit(sample(1));auto status=wait_closed(r);require(status["stop_reason"]=="io_error"&&!status["error"].get<std::string>().empty(),"IO failure hidden");
        } else if(scenario=="recovery") {
            std::filesystem::path path;{Recorder r(c);r.start("{}");for(int i=1;i<=10;++i)r.submit(sample(i));r.request_stop(Stop::disconnected);auto status=wait_closed(r);path=status["file"].get<std::string>();}
            // Remove the final session-end record and append an interrupted write.
            std::ifstream in(path,std::ios::binary);std::vector<char> bytes((std::istreambuf_iterator<char>(in)),{});
            std::size_t offset=0,last=0;while(offset+16<=bytes.size()) {last=offset;std::uint32_t length=0;for(int j=0;j<4;++j)length|=std::uint32_t(static_cast<unsigned char>(bytes[offset+4+j]))<<(8*j);offset+=16+length;}
            bytes.resize(last);bytes.insert(bytes.end(),{'R','L','G'});{std::ofstream out(path,std::ios::binary|std::ios::trunc);out.write(bytes.data(),bytes.size());}
            auto result=inspect(path);require(!result.session_complete&&result.samples==10&&result.trailing_bytes==3,"failed to recover valid prefix");
            auto original=std::filesystem::file_size(path);{Recorder restarted(c);require(std::filesystem::exists(path.string()+".recovery.json"),"missing restart recovery report");require(!restarted.active(),"recovery enabled sampling");}
            require(std::filesystem::file_size(path)==original,"recovery modified original");
        } else if(scenario=="shutdown") {
            std::string path;{Recorder r(c);r.start("{}");for(unsigned i=1;i<=20;++i)r.submit(sample(i));path=json::parse(r.status())["file"].get<std::string>();}
            auto check=inspect(path);require(check.samples==20&&check.session_complete,"shutdown lost buffered samples");
        } else if(scenario=="rotation_crash") {
            c.segment_bytes=4096;c.total_bytes=1024*1024;
            {Recorder r(c);r.start("{}");for(unsigned i=1;i<=100;++i)r.submit(sample(i));r.request_stop(Stop::disconnected);wait_closed(r);}
            std::filesystem::path final;unsigned last=0;
            for(const auto& e:std::filesystem::directory_iterator(directory))if(e.path().extension()==".rlog") {auto stem=e.path().stem().string();auto index=std::stoul(stem.substr(stem.rfind('-')+1));if(final.empty()||index>last) {final=e.path();last=index;}}
            require(last>0,"no rotation happened");std::filesystem::remove(final);
            // Simulate loss between a durable segment-end and creating the next
            // segment. A complete segment is still an incomplete session.
            {Recorder restarted(c);}
            bool found=false;for(const auto& e:std::filesystem::directory_iterator(directory))if(e.path().extension()==".json") {std::ifstream f(e.path());json report;f>>report;found|=report["issue"]=="session_end_missing_cause_unknown";}
            require(found,"lost final segment was not reported");
        } else throw std::runtime_error("unknown scenario");
        std::filesystem::remove_all(directory);std::cout<<"PASS "<<scenario<<std::endl;return 0;
    }catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;return 1;}
}
