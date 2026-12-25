#pragma once
#include <cstdint>
#include <vector>
#include "local_path.hpp"

namespace orin8g {

enum class LifecycleState : uint8_t {
    WAIT_MAP = 0,
    WAIT_POSE = 1,
    ACTIVE = 2,
    STALE = 3
};

struct DiagSnapshot {
    // 当前定位（转发注入值）
    double pose_x{0.0};
    double pose_y{0.0};
    double pose_theta{0.0};
    int64_t pose_ts_us{0};

    // 生命周期
    LifecycleState lifecycle{LifecycleState::WAIT_MAP};
    bool map_ready{false};
    bool pose_ready{false};

    // 局部轨迹（自车坐标，固定点数）
    std::vector<LocalPathPoint> local_points;
    uint32_t local_point_count{0};

    // 预瞄与控制几何
    double lookahead_distance{0.0};
    double lookahead_x{0.0};
    double lookahead_y{0.0};
    double target_speed{0.0};
    double target_curvature{0.0};
    double target_radius{0.0};
    double steer_angle{0.0};
    double wheelbase{3.0};

    int64_t ts_us{0};
};

}  // namespace orin8g
