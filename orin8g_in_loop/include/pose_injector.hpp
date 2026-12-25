#pragma once
#include <atomic>
#include <chrono>
#include <mutex>

namespace orin8g {

struct InjectedPose {
    double x{0.0};
    double y{0.0};
    double theta{0.0};
    double v{0.0};
    int64_t ts_us{0};
    bool valid{false};
};

class PoseInjector {
public:
    void update(double x, double y, double theta, double v, int64_t ts_us) {
        std::lock_guard<std::mutex> lk(mu_);
        pose_ = {x, y, theta, v, ts_us, true};
    }

    bool get(InjectedPose& out, int64_t now_us, int64_t timeout_us) const {
        std::lock_guard<std::mutex> lk(mu_);
        if (!pose_.valid) return false;
        if (now_us - pose_.ts_us > timeout_us) return false;
        out = pose_;
        return true;
    }

    bool hasValid() const {
        std::lock_guard<std::mutex> lk(mu_);
        return pose_.valid;
    }

private:
    mutable std::mutex mu_;
    InjectedPose pose_{};
};

}  // namespace orin8g
