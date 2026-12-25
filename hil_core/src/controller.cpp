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
    
    // Steering control: the planner already computed a pure-pursuit steering
    // command and baked it into the local trajectory point's delta. The previous
    // approach re-derived a command as kp*(target.delta - current.delta), which
    // double-integrates the steering and oscillates near saturation. Pass the
    // planner command through directly (it is already in [-max_steer, max_steer]).
    cmd.steer = target_point.delta;
    cmd.steer = std::clamp(cmd.steer, -0.5, 0.5);  // clamp to max steering
    
    // Speed control: track the COMMANDED target velocity, not the per-step
    // local-trajectory point velocity. The planner emits local points spaced
    // only `dt` apart, so target_point.v barely exceeds the current velocity;
    // kp_speed_*that micro-error is near zero and the car never accelerates.
    //
    // The commanded cruise speed is supplied by the caller via set_target_velocity
    // (driven from the received SPEED_CMD). When no command is set (<=0) we fall
    // back to the lookahead point's own speed so legacy behaviour is preserved.
    double target_v = target_velocity_;
    if (target_v <= 0.0) {
        target_v = target_point.v;
    }
    double speed_error = target_v - current_state.v;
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
