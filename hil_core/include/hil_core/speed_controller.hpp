#pragma once
#include "types.hpp"

namespace hil_core {

// Speed controller: limits velocity based on target speed and enable flag
class SpeedController {
public:
    SpeedController() = default;
    ~SpeedController() = default;
    
    // Set target speed command (from upper computer / keyboard)
    void setTargetSpeed(double speed, bool enable);
    
    // Get current target speed
    double targetSpeed() const { return target_speed_; }
    bool enabled() const { return enabled_; }
    
    // Limit a given velocity to target speed
    double limitVelocity(double velocity) const;
    
    // Compute acceleration command to reach target speed
    double computeAccel(double current_velocity, double dt) const;
    
    // Reset
    void reset();

private:
    double target_speed_{0.0};
    bool enabled_{false};
};

}  // namespace hil_core
