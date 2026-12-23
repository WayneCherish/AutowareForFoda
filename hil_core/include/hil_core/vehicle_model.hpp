#pragma once
#include "types.hpp"

namespace hil_core {

// Vehicle configuration for kinematic model
struct VehicleConfig {
    double wheelbase{3.0};           // 轴距 (m)
    double max_steer{0.5};           // 最大转角 (rad, ~28°)
    double max_velocity{10.0};       // 最大速度 (m/s)
    double max_accel{2.0};           // 最大加速度 (m/s^2)
    double min_velocity{-2.0};       // 最小速度 (m/s, 倒车)
};

// Kinematic bicycle model for Ackermann steering
// States: x, y, theta, v, delta
// Input: accel, steer_cmd
// Output: updated state
VehicleState stepKinematics(
    const VehicleState& state,
    double accel,
    double steer_cmd,
    const VehicleConfig& config,
    double dt
);

// Compute steering angle from turning radius
// R = L / tan(delta)  =>  delta = atan(L / R)
double steeringFromRadius(double radius, double wheelbase);

// Compute turning radius from steering angle
// R = L / tan(delta)
double radiusFromSteering(double delta, double wheelbase);

// Compute lookahead distance based on speed and time
// d = v * T (preview time)
double lookaheadDistance(double velocity, double preview_time);

}  // namespace hil_core
