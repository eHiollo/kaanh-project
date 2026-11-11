#include "recorder.hpp"
#include "kaanh/general/json.hpp"
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>

namespace runtime_log {
using json=nlohmann::json;
static_assert(std::atomic<std::uint64_t>::is_always_lock_free,"RT ring requires lock-free 64-bit atomics");
namespace {
constexpr std::uint32_t magic=0x31474c52;
void u32(std::vector<std::uint8_t>& b, std::uint32_t v) { for(int i=0;i<4;++i) b.push_back((v>>(8*i))&255); }
void u64(std::vector<std::uint8_t>& b, std::uint64_t v) { for(int i=0;i<8;++i) b.push_back((v>>(8*i))&255); }
void u16(std::vector<std::uint8_t>& b, std::uint16_t v) { b.push_back(v&255); b.push_back(v>>8); }
void number(std::vector<std::uint8_t>& b,double v) { std::uint64_t n; static_assert(sizeof(v)==sizeof(n)); std::memcpy(&n,&v,8); u64(b,n); }
std::uint32_t get32(const unsigned char* p) { return std::uint32_t(p[0])|(std::uint32_t(p[1])<<8)|(std::uint32_t(p[2])<<16)|(std::uint32_t(p[3])<<24); }
std::uint32_t crc(const std::vector<std::uint8_t>& bytes) {
    // Constructed before sampling is enabled; used only by NRT IO/recovery.
    static const auto table=[] { std::array<std::uint32_t,256> t{}; for(unsigned i=0;i<256;++i) { auto c=i; for(int j=0;j<8;++j)c=(c>>1)^((c&1)?0xedb88320U:0); t[i]=c; } return t; }();
    std::uint32_t c=0xffffffffU; for(auto v:bytes)c=table[(c^v)&255]^(c>>8); return c^0xffffffffU;
}
[[noreturn]] void os_error(const char* what) { throw std::system_error(errno,std::generic_category(),what); }
void write_all(int fd,const unsigned char* p,std::size_t n) {
    while(n) { auto count=::write(fd,p,n); if(count<0&&errno==EINTR)continue; if(count<=0)os_error("write runtime log"); p+=count; n-=count; }
}
void durable_directories(const std::filesystem::path& directory) {
    std::vector<std::filesystem::path> missing;
    for(auto p=std::filesystem::absolute(directory);!std::filesystem::exists(p);p=p.parent_path())missing.push_back(p);
    std::filesystem::create_directories(directory);
    // Persist the new directory entries in their parents as well as the
    // entries inside the final directory. A file fsync alone is insufficient.
    for(auto it=missing.rbegin();it!=missing.rend();++it) {
        const auto parent=it->parent_path();int fd=::open(parent.c_str(),O_RDONLY|O_DIRECTORY|O_CLOEXEC);if(fd<0)os_error("open parent log directory");
        int result=::fsync(fd);int saved=errno;::close(fd);if(result) {errno=saved;os_error("sync parent log directory");}
    }
}
std::vector<std::uint8_t> encode(const Sample& s) {
    std::vector<std::uint8_t> b; b.reserve(68+s.axis_count*72);
    u64(b,s.cycle);u64(b,s.monotonic_ns);u64(b,s.interval_ns);u64(b,s.dropped);
    for(auto v:{s.robot_status,s.op_mode,s.activate,s.motion,s.controller_error})u32(b,static_cast<std::uint32_t>(v));
    for(auto v:{s.valid,s.axis_count,s.bus_link,s.slaves_responding})u32(b,v);
    for(unsigned i=0;i<s.axis_count;++i) { const auto& a=s.axes[i];u32(b,a.valid);u32(b,a.link);
        for(auto v:{a.actual_pos,a.actual_vel,a.actual_torque,a.actual_current,a.target_pos,a.target_vel,a.target_torque})number(b,v);
        u16(b,a.control_word);u16(b,a.status_word);u16(b,a.error_code);b.push_back(a.command_mode);b.push_back(a.display_mode);
    } return b;
}
}
std::uint64_t monotonic_ns() noexcept { timespec ts{}; clock_gettime(CLOCK_MONOTONIC,&ts);return std::uint64_t(ts.tv_sec)*1000000000ULL+ts.tv_nsec; }
const char* stop_name(Stop r) noexcept { switch(r) { case Stop::none:return "none";case Stop::disconnected:return "disconnected";case Stop::heartbeat_timeout:return "heartbeat_timeout";case Stop::shutdown:return "shutdown";case Stop::io_error:return "io_error";case Stop::capacity:return "capacity_limit";case Stop::sampling_error:return "sampling_error"; } return "unknown"; }
Recovery inspect(const std::filesystem::path& path) {
    Recovery r; std::ifstream f(path,std::ios::binary);if(!f)throw std::runtime_error("cannot inspect "+path.string());
    const auto bytes=std::filesystem::file_size(path);
    while(r.valid_bytes<bytes) {
        unsigned char h[16]; f.read(reinterpret_cast<char*>(h),16);
        if(f.gcount()!=16) { r.issue="incomplete_header";break; }
        const auto size=get32(h+4),type=get32(h+8);
        if(get32(h)!=magic||size>1024*1024||type<1||type>6) {r.issue="invalid_header";break;}
        std::vector<std::uint8_t> body;u32(body,type);body.resize(4+size);
        f.read(reinterpret_cast<char*>(body.data()+4),size);
        if(static_cast<std::uint64_t>(f.gcount())!=size) { r.issue="incomplete_payload";break; }
        if(crc(body)!=get32(h+12)) {r.issue="checksum_mismatch";break;}
        r.valid_bytes+=16+size;++r.records;if(type==2)++r.samples;
        r.segment_complete=type==4||type==5;r.session_complete=type==5;
    }
    r.trailing_bytes=bytes-r.valid_bytes;
    if(!r.segment_complete&&r.issue.empty())r.issue="unclean_end_cause_unknown";
    return r;
}
Recorder::Recorder(Config c):config_(std::move(c)) {
    if(config_.sync_ms<1||config_.sync_ms>60000||config_.heartbeat_ms<10||config_.heartbeat_ms>3600000||config_.segment_bytes<4096||config_.total_bytes<config_.segment_bytes||config_.total_bytes>(1ULL<<50))
        throw std::invalid_argument("invalid runtime recorder limits");
    // Do not create files/directories until the first explicit start. Recovery
    // only scans an existing directory, without modifying the original logs.
    recover_existing();
    writer_=std::thread([this]{run();});
}
Recorder::~Recorder() { shutdown(); }
void Recorder::recover_existing() {
    if(!std::filesystem::exists(config_.directory))return;
    std::map<std::string,std::pair<unsigned long long,std::filesystem::path>> last_segments;
    for(const auto& e:std::filesystem::directory_iterator(config_.directory))if(e.is_regular_file()&&e.path().extension()==".rlog") {
        auto stem=e.path().stem().string();auto dash=stem.rfind('-');
        if(dash==std::string::npos)continue;
        try {std::size_t used=0;auto index=std::stoull(stem.substr(dash+1),&used);if(used!=stem.size()-dash-1)continue;
            auto key=stem.substr(0,dash);auto it=last_segments.find(key);if(it==last_segments.end()||it->second.first<index)last_segments[key]={index,e.path()};
        }catch(const std::exception&) {}
    }
    for(const auto& entry:std::filesystem::directory_iterator(config_.directory)) {
        if(entry.path().extension()!=".rlog"||!entry.is_regular_file())continue;
        used_bytes_+=entry.file_size();auto r=inspect(entry.path());
        auto stem=entry.path().stem().string();auto dash=stem.rfind('-');auto it=last_segments.find(stem.substr(0,dash));
        bool missing_session_end=r.segment_complete&&!r.session_complete&&it!=last_segments.end()&&it->second.second==entry.path();
        if(r.segment_complete&&r.trailing_bytes==0&&!missing_session_end)continue;
        if(missing_session_end&&r.issue.empty())r.issue="session_end_missing_cause_unknown";
        auto report=entry.path();report+=".recovery.json";
        const auto content=json{{"file",entry.path().filename().string()},{"valid_bytes",r.valid_bytes},{"trailing_bytes",r.trailing_bytes},{"samples",r.samples},{"issue",r.issue},{"cause","unknown"}}.dump(2);
        int fd=::open(report.c_str(),O_WRONLY|O_CREAT|O_TRUNC|O_CLOEXEC,0640);if(fd<0)os_error("open recovery report");
        try {write_all(fd,reinterpret_cast<const unsigned char*>(content.data()),content.size());if(::fsync(fd))os_error("sync recovery report");}catch(...) {::close(fd);throw;}::close(fd);
    }
}
std::string Recorder::start(const std::string& meta) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(quit_.load())throw std::runtime_error("recorder has shut down");
    if(active())return session_;
    if(fd_>=0)throw std::runtime_error("previous recording is closing; retry record_start");
    if(!error_.empty())throw std::runtime_error(error_);
    auto metadata=json::parse(meta);if(!metadata.is_object())throw std::invalid_argument("metadata must be an object");
    durable_directories(config_.directory);
    // Recount on each start so previous sessions and external files cannot
    // silently bypass the retention limit. No existing files are deleted.
    used_bytes_=0;for(const auto& e:std::filesystem::directory_iterator(config_.directory))if(e.is_regular_file()&&e.path().extension()==".rlog")used_bytes_+=e.file_size();
    if(used_bytes_+4096>config_.total_bytes)throw std::runtime_error("runtime log capacity limit reached");
    if(dir_fd_<0) {dir_fd_=::open(config_.directory.c_str(),O_RDONLY|O_DIRECTORY|O_CLOEXEC);if(dir_fd_<0)os_error("open runtime log directory");}
    auto now=std::chrono::system_clock::now();auto wall=std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
    const auto local_seconds=std::chrono::system_clock::to_time_t(now);
    std::tm local{};
    if(!localtime_r(&local_seconds,&local))throw std::runtime_error("cannot format runtime log local time");
    char stamp[64]{};
    if(!std::strftime(stamp,sizeof(stamp),"%Y-%m-%d_%H-%M-%S",&local))throw std::runtime_error("cannot format runtime log date");
    char zone[16]{};
    if(!std::strftime(zone,sizeof(zone),"%z",&local))throw std::runtime_error("cannot format runtime log timezone");
    const auto milliseconds=(wall/1000000%1000+1000)%1000;
    std::ostringstream name;name.imbue(std::locale::classic());
    name<<stamp<<'.'<<std::setfill('0')<<std::setw(3)<<milliseconds<<zone;
    const auto local_start=name.str();
    name<<"-p"<<::getpid()<<"-n"<<monotonic_ns();
    session_=name.str();
    metadata["format_version"]=1;metadata["session_id"]=session_;metadata["wall_time_unix_ns"]=wall;metadata["monotonic_start_ns"]=monotonic_ns();
    metadata["local_start_time"]=local_start;
    metadata["sync_ms"]=config_.sync_ms;metadata["heartbeat_timeout_ms"]=config_.heartbeat_ms;
    metadata_=metadata.dump();segment_=0;written_=synced_=last_cycle_=synced_cycle_=0;
    dropped_=0;attempted_=0;head_=0;tail_=0;reason_=Stop::none;previous_error_=previous_status_=0;previous_sample_ns_=0;
    previous_axis_status_.fill(0);previous_axis_error_.fill(0);previous_axis_link_.fill(0);previous_bus_link_=0;
    try {open_segment();sync();touch();generation_.fetch_add(1,std::memory_order_release);active_.store(true,std::memory_order_seq_cst);}
    catch(const std::exception& e) {fail(e.what(),Stop::io_error);throw;}
    return session_;
}
void Recorder::touch() noexcept { heartbeat_ns_.store(monotonic_ns(),std::memory_order_release); }
void Recorder::request_stop(Stop r) noexcept {
    Stop expected=Stop::none;reason_.compare_exchange_strong(expected,r);
    active_.store(false,std::memory_order_seq_cst);
}
void Recorder::sampling_failed() noexcept { request_stop(Stop::sampling_error); }
void Recorder::submit(const Sample& value,std::uint64_t token) noexcept {
    in_flight_.fetch_add(1,std::memory_order_seq_cst);
    if(active_.load(std::memory_order_seq_cst)&&(!token||token==generation_.load(std::memory_order_acquire))) {
        if(value.axis_count>max_axes) { sampling_failed(); }
        else {
            attempted_.fetch_add(1,std::memory_order_relaxed);
            auto h=head_.load(std::memory_order_relaxed);
            if(h-tail_.load(std::memory_order_acquire)>=ring_capacity) {dropped_.fetch_add(1,std::memory_order_relaxed);urgent_=true;}
            else {auto& out=ring_[h%ring_capacity];out=value;out.dropped=dropped_.load(std::memory_order_relaxed);out.interval_ns=previous_sample_ns_?value.monotonic_ns-previous_sample_ns_:0;head_.store(h+1,std::memory_order_release);}
            previous_sample_ns_=value.monotonic_ns;
        }
    }
    in_flight_.fetch_sub(1,std::memory_order_seq_cst);
}
void Recorder::write_record(std::uint32_t type,const std::vector<std::uint8_t>& payload) {
    if(used_bytes_+payload.size()+16>config_.total_bytes) {request_stop(Stop::capacity);throw std::runtime_error("runtime log capacity limit reached");}
    std::vector<std::uint8_t> body;u32(body,type);body.insert(body.end(),payload.begin(),payload.end());
    std::vector<std::uint8_t> header;u32(header,magic);u32(header,payload.size());u32(header,type);u32(header,crc(body));
    // An interrupted write is recoverable up to the last CRC-checked record.
    write_all(fd_,header.data(),header.size());write_all(fd_,payload.data(),payload.size());
    file_bytes_+=payload.size()+16;used_bytes_+=payload.size()+16;dirty_=true;
}
void Recorder::write_json(std::uint32_t type,const std::string& text) {write_record(type,{text.begin(),text.end()});}
void Recorder::open_segment() {
    std::ostringstream index;index.imbue(std::locale::classic());index<<std::setfill('0')<<std::setw(4)<<segment_++;
    last_path_=(config_.directory/(session_+"-"+index.str()+".rlog")).string();
    fd_=::open(last_path_.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_APPEND|O_CLOEXEC,0640);if(fd_<0)os_error("open runtime log segment");
    file_bytes_=0;write_json(1,metadata_);
    if(::fsync(dir_fd_))os_error("sync runtime log directory");
}
void Recorder::sync() {
    if(fd_<0||!dirty_)return;
    if(::fdatasync(fd_))os_error("fdatasync runtime log");
    synced_=written_;synced_cycle_=last_cycle_;last_sync_ns_=monotonic_ns();dirty_=false;
}
void Recorder::finish() {
    const auto summary=json{{"session_id",session_},{"reason",stop_name(reason_.load())},{"attempted",attempted_.load()},{"written",written_},{"dropped",dropped_.load()},{"last_cycle",last_cycle_}}.dump();
    write_json(5,summary);sync();auto fd=fd_;fd_=-1;if(::close(fd))os_error("close runtime log");
}
void Recorder::fail(const std::string& message,Stop reason) noexcept {
    request_stop(reason);reason_.store(reason);error_=message;
    if(fd_>=0) {::fdatasync(fd_);::close(fd_);fd_=-1;}
    std::cerr<<"[runtime_recorder] recording stopped: "<<message<<std::endl;
}
void Recorder::run() noexcept {
    // Do not inherit a real-time scheduling policy from the launching thread.
    sched_param scheduling{};
    if(const int result=pthread_setschedparam(pthread_self(),SCHED_OTHER,&scheduling)) {
        std::lock_guard<std::mutex> lock(mutex_);
        fail(std::string("cannot set log writer scheduling: ")+std::strerror(result),Stop::io_error);return;
    }
    pthread_setname_np(pthread_self(),"robot_log_io");
    while(true) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            try {
                if(active()&&monotonic_ns()-heartbeat_ns_.load(std::memory_order_acquire)>config_.heartbeat_ms*1000000ULL)request_stop(Stop::heartbeat_timeout);
                if(fd_>=0) {
                    auto t=tail_.load(std::memory_order_relaxed);
                    // Bound each drain so sync and timeout checks cannot starve.
                    for(unsigned batch=0;batch<256&&t<head_.load(std::memory_order_acquire);++batch) {
                        const auto& s=ring_[t%ring_capacity];
                        bool event=s.controller_error!=previous_error_||s.robot_status!=previous_status_||s.bus_link!=previous_bus_link_;
                        previous_error_=s.controller_error;previous_status_=s.robot_status;
                        previous_bus_link_=s.bus_link;
                        for(unsigned i=0;i<s.axis_count;++i) {event|=s.axes[i].status_word!=previous_axis_status_[i]||s.axes[i].error_code!=previous_axis_error_[i]||s.axes[i].link!=previous_axis_link_[i];previous_axis_status_[i]=s.axes[i].status_word;previous_axis_error_[i]=s.axes[i].error_code;previous_axis_link_[i]=s.axes[i].link;}
                        if(file_bytes_>=config_.segment_bytes) {write_json(4,json{{"session_id",session_},{"last_cycle",last_cycle_}}.dump());sync();auto fd=fd_;fd_=-1;if(::close(fd))os_error("close runtime segment");open_segment();}
                        write_record(2,encode(s));last_cycle_=s.cycle;++written_;
                        if(event) {
                            auto message=std::string(s.error_message.data(),strnlen(s.error_message.data(),s.error_message.size()));
                            write_json(6,json{{"cycle",s.cycle},{"monotonic_ns",s.monotonic_ns},{"controller_error",s.controller_error},{"robot_status",s.robot_status},{"message",message}}.dump(-1,' ',false,json::error_handler_t::replace));
                            urgent_=true;
                        }
                        // Release a slot only after ALL reads, including event
                        // encoding. The RT producer may immediately reuse it.
                        ++t;tail_.store(t,std::memory_order_release);
                    }
                    if(urgent_.exchange(false)||monotonic_ns()-last_sync_ns_>=config_.sync_ms*1000000ULL) {
                        if(dirty_) {write_json(3,json{{"written",written_},{"dropped",dropped_.load()},{"last_cycle",last_cycle_}}.dump());sync();}
                    }
                    if(!active()&&in_flight_.load(std::memory_order_seq_cst)==0&&tail_.load()==head_.load())finish();
                }
            } catch(const std::exception& e) {fail(e.what(),reason_.load()==Stop::capacity?Stop::capacity:Stop::io_error);}
            if(quit_.load()&&fd_<0)break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}
std::string Recorder::status() {
    std::lock_guard<std::mutex> lock(mutex_);
    return json{{"recording",active()},{"closing",fd_>=0&&!active()},{"session_id",session_},{"file",last_path_},{"written",written_},{"synced",synced_},{"last_synced_cycle",synced_cycle_},{"attempted",attempted_.load()},{"dropped",dropped_.load()},{"stop_reason",stop_name(reason_.load())},{"error",error_},{"sync_ms",config_.sync_ms},{"heartbeat_timeout_ms",config_.heartbeat_ms}}.dump();
}
void Recorder::shutdown() {
    request_stop(Stop::shutdown);quit_=true;if(writer_.joinable())writer_.join();
    if(dir_fd_>=0) {::close(dir_fd_);dir_fd_=-1;}
}
}
