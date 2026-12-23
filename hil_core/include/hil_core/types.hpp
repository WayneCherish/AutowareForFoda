#pragma once
#include <array>
#include <vector>
#include <cstdint>
#include <string>

namespace hil_core {

// 2D point in local frame
struct Point2D {
    double x{0.0};
    double y{0.0};
};

// Waypoint with metadata
struct Waypoint {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double yaw{0.0};      // heading direction (rad, ENU: 0=east, CCW positive)
    double speed{0.0};    // speed limit (m/s)
    double s{0.0};        // cumulative arc length
    std::string segment_id;
    bool reverse{false};
};

// Trajectory point (for planning/control output)
struct TrajPoint {
    double t{0.0};        // cumulative time (s)
    double x{0.0};
    double y{0.0};
    double theta{0.0};    // heading (rad)
    double v{0.0};        // velocity (m/s, negative for reverse)
    double delta{0.0};    // steering angle (rad)
    bool gear_reverse{false};
};

// Vehicle state (for HiL simulation)
struct VehicleState {
    double x{0.0};        // position (m)
    double y{0.0};
    double theta{0.0};    // heading (rad)
    double v{0.0};        // velocity (m/s)
    double delta{0.0};    // steering angle (rad)
    double gear{0.0};     // gear (0=neutral, 1=forward, -1=reverse)
    double beta{0.0};     // slip angle (rad)
    int64_t timestamp_us{0};
};

// Control command output
struct ControlCmd {
    double accel{0.0};    // acceleration (m/s^2)
    double steer{0.0};    // steering command (rad)
    double gear{0.0};     // gear command
    int64_t timestamp_us{0};
};

// Gate command
struct GateCmd {
    uint8_t side{0};      // 0=left, 1=right
    uint8_t action{0};    // 0=close, 1=open
    uint32_t seq{0};
    int64_t timestamp_us{0};
};

// Speed command
struct SpeedCmd {
    double target_speed{0.0};  // target speed (m/s)
    bool enable{false};
    int64_t timestamp_us{0};
};

// Global trajectory (stored, reset, distributed)
struct GlobalTrajectory {
    std::vector<Waypoint> waypoints;
    double interval_m{0.2};    // interpolation interval
    double total_length{0.0};
    std::string map_id;
    int64_t timestamp_us{0};
};

// Consistency metrics
struct ConsistencyMetrics {
    double lateral_rms{0.0};       // lateral deviation RMS (m)
    double lateral_max{0.0};       // lateral deviation max (m)
    double heading_rms{0.0};       // heading deviation RMS (rad)
    double heading_max{0.0};       // heading deviation max (rad)
    double speed_error_rms{0.0};   // speed tracking error RMS (m/s)
    uint32_t point_count{0};
    bool pass{false};
    double threshold{0.1};         // pass threshold (m)
};

}  // namespace hil_core
