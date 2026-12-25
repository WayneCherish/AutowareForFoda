#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace orin8g {

class ControlScheduler {
public:
    using Callback = std::function<void()>;

    ControlScheduler(double freq_hz, Callback cb)
        : period_(std::chrono::duration<double>(1.0 / freq_hz)), cb_(std::move(cb)) {}

    void start() {
        running_ = true;
        thread_ = std::thread([this]() { loop(); });
    }

    void stop() {
        running_ = false;
        cv_.notify_all();
        if (thread_.joinable()) thread_.join();
    }

private:
    void loop() {
        auto next = std::chrono::steady_clock::now();
        while (running_) {
            next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period_);
            cb_();
            std::unique_lock<std::mutex> lk(mu_);
            cv_.wait_until(lk, next);
        }
    }

    std::atomic<bool> running_{false};
    std::thread thread_;
    std::chrono::duration<double> period_;
    Callback cb_;
    std::mutex mu_;
    std::condition_variable cv_;
};

}  // namespace orin8g
