#include "hil_core/controller.hpp"
#include <cmath>
#include <algorithm>

namespace hil_core {

ControlCmd Controller::computeControl(
    const VehicleState& current_state,
    const TrajPoint& target_point,
    double dt
) const {
    ControlCmd cmd;
    cmd.timestamp_us = current_state.timestamp_us;
    
    // Steering control: track target delta
    double steer_error = target_point.delta - current_state.delta;
    cmd.steer = kp_steer_ * steer_error;
    cmd.steer = std::clamp(cmd.steer, -0.5, 0.5);  // clamp to max steering
    
    // Speed control: track target velocity
    double speed_error = target_point.v - current_state.v;
    cmd.accel = kp_speed_ * speed_error;
    cmd.accel = std::clamp(cmd.accel, -2.0, 2.0);  // clamp to max accel
    
    // Gear: reverse if target velocity is negative
    cmd.gear = (target_point.v < 0) ? -1.0 : 1.0;
    
    return cmd;
}

void Controller::reset() {
    integral_steer_ = 0.0;
}

}  // namespace hil_core
