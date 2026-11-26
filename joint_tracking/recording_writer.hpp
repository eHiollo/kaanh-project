#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
namespace timed_aj {
// NRT disk work must not hold the controller's status/target/ownership locks.
class RecordingWriter {
    std::mutex mutex_;
    std::condition_variable condition_;
    std::deque<std::function<void()>> jobs_;
    bool closing_=false;
    std::thread thread_;
    void work(){
        for(;;){
            std::function<void()> job;
            {std::unique_lock<std::mutex> lock(mutex_);
             condition_.wait(lock,[&]{return closing_||!jobs_.empty();});
             if(jobs_.empty())return;
             job=std::move(jobs_.front());jobs_.pop_front();}
            try{job();}catch(...){++errors;}
            --pending;
        }
    }
public:
    std::atomic<unsigned> pending{0},errors{0};
    RecordingWriter(){thread_=std::thread([this]{work();});}
    ~RecordingWriter(){close();}
    void submit(std::function<void()> job){
        {std::lock_guard<std::mutex> lock(mutex_);if(closing_)throw std::runtime_error("recording writer closed");jobs_.push_back(std::move(job));++pending;}
        condition_.notify_one();
    }
    void close(){
        {std::lock_guard<std::mutex> lock(mutex_);closing_=true;}
        condition_.notify_one();if(thread_.joinable())thread_.join();
    }
};
}
