#include <memory>
#pragma once
#include <atomic>
#include <mutex>
#include <string>
#include <vector>
#include "hil_core/types.hpp"

namespace orin8g {

using hil_core::Waypoint;

struct RouteSnapshot {
    std::vector<Waypoint> waypoints;
    double total_length{0.0};
    uint64_t version{0};
    bool valid{false};
};

class RouteStore {
public:
    void setRoute(std::vector<Waypoint> wps, double total_length) {
        std::lock_guard<std::mutex> lk(mu_);
        RouteSnapshot snap;
        snap.waypoints = std::move(wps);
        snap.total_length = total_length;
        snap.version = ++version_counter_;
        snap.valid = !snap.waypoints.empty();
        current_ = std::make_shared<const RouteSnapshot>(std::move(snap));
    }

    std::shared_ptr<const RouteSnapshot> current() const {
        std::lock_guard<std::mutex> lk(mu_);
        return current_;
    }

    bool valid() const {
        auto c = current();
        return c && c->valid;
    }

private:
    mutable std::mutex mu_;
    std::shared_ptr<const RouteSnapshot> current_;
    uint64_t version_counter_{0};
};

}  // namespace orin8g
