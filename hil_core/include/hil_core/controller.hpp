#pragma once
#include "types.hpp"

namespace hil_core {

// Controller: converts planned trajectory + current state to control commands
class Controller {
public:
    Controller() = default;
    ~Controller() = default;
    
    // Compute control command (accel, steer, gear) to track a trajectory point
    ControlCmd computeControl(
        const VehicleState& current_state,
        const TrajPoint& target_point,
        double dt
    ) const;
    
    // Set gains for control (can be tuned)
    void setGains(double kp_steer, double ki_steer, double kp_speed) {
        kp_steer_ = kp_steer;
        ki_steer_ = ki_steer;
        kp_speed_ = kp_speed;
    }
    
    // Reset integral terms
    void reset();

private:
    double kp_steer_{1.0};   // proportional gain for steering
    double ki_steer_{0.1};   // integral gain for steering
    double kp_speed_{0.5};   // proportional gain for speed
    
    double integral_steer_{0.0};
};

}  // namespace hil_core
