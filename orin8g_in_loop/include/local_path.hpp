#pragma once
#include <vector>
#include "hil_core/types.hpp"
using hil_core::Waypoint;

namespace orin8g {

struct LocalPathPoint {
    double x_ego{0.0};     // 自车坐标 x
    double y_ego{0.0};     // 自车坐标 y
    double s_rel{0.0};     // 相对当前投影点的弧长（m）
    double curvature{0.0}; // 该点路线几何曲率（1/m）
};

struct LocalPath {
    std::vector<LocalPathPoint> points;
    double projected_s{0.0};       // 当前位姿投影到路线的弧长
    size_t projected_idx{0};       // 最近点索引
    double lookahead_x{0.0};       // 预瞄点自车坐标
    double lookahead_y{0.0};
    double lookahead_distance{0.0};// 预瞄距离（m）
    bool valid{false};
};

class LocalPathExtractor {
public:
    LocalPath extract(
        const std::vector<Waypoint>& route,
        double pose_x, double pose_y, double pose_theta,
        double lookahead_distance,
        double window_back_m,
        double window_fwd_m
    ) const;

private:
    size_t projectForward(
        const std::vector<Waypoint>& route,
        double x, double y, double theta,
        size_t* best_idx
    ) const;

    // Make public for testing
public:
    double computeCurvature(
        const std::vector<Waypoint>& route,
        size_t idx
    ) const;
};

}  // namespace orin8g
