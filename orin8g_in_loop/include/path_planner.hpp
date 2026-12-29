#include <vector>
#pragma once
#include <atomic>
#include <mutex>
#include <set>
#include <string>
#include "hil_core/types.hpp"

namespace orin8g {
using hil_core::Waypoint;

struct ControlTarget {
    double v_target{0.0};        // 目标车速 m/s
    double steer_angle{0.0};     // 方向盘转角 rad
    double target_curvature{0.0};// 目标曲率 1/m
    double target_radius{0.0};   // 目标转弯半径 m
    double lookahead_x{0.0};     // 预瞄点自车坐标 x
    double lookahead_y{0.0};     // 预瞄点自车坐标 y
    bool gate_hold{false};       // 是否在闸机前保持
};

struct PathPlannerConfig {
    double wheelbase{3.0};
    double max_steer{0.5};
    double a_lat_max{1.0};       // 横向加速度上限 m/s^2
    double gate_decel{1.0};      // 闸机减速度 m/s^2
    double max_velocity{10.0};   // 全局速度上限 m/s
    double preview_gain{1.5};    // 预瞄距离随速度的增益 m/(m/s)
    double preview_min_m{2.0};
    double preview_max_m{20.0};
};

class PathPlanner {
public:
    explicit PathPlanner(const PathPlannerConfig& config = PathPlannerConfig{})
        : config_(config) {}

    void setCruiseSpeed(double v, bool enabled) {
        std::lock_guard<std::mutex> lk(mu_);
        cruise_speed_ = v;
        cruise_enabled_ = enabled;
    }

    void setGatePoints(const std::vector<std::pair<double, std::string>>& gates) {
        std::lock_guard<std::mutex> lk(mu_);
        gate_points_.clear();
        for (const auto& g : gates) gate_points_.push_back(g);
    }

    void markGateOpened(const std::string& side) {
        std::lock_guard<std::mutex> lk(mu_);
        opened_gates_.insert(side);
    }

    ControlTarget plan(
        double current_v,
        double projected_s,
        const std::vector<struct Waypoint>& route,
        size_t proj_idx,
        double lookahead_x,
        double lookahead_y,
        double lookahead_distance
    ) const;

private:
    mutable std::mutex mu_;
    PathPlannerConfig config_;
    double cruise_speed_{0.0};
    bool cruise_enabled_{false};
    std::vector<std::pair<double, std::string>> gate_points_;
    std::set<std::string> opened_gates_;
};

}  // namespace orin8g
