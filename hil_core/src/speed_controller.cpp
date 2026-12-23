#include "hil_core/speed_controller.hpp"
#include <algorithm>
#include <cmath>

namespace hil_core {

void SpeedController::setTargetSpeed(double speed, bool enable) {
    target_speed_ = speed;
    enabled_ = enable;
}

double SpeedController::limitVelocity(double velocity) const {
    if (!enabled_) {
        return velocity;  // no limit if disabled
    }
    
    // Limit to target speed (absolute value, preserve sign for reverse)
    double sign = (velocity >= 0) ? 1.0 : -1.0;
    double limited = std::min(std::abs(velocity), std::abs(target_speed_));
    return sign * limited;
}

double SpeedController::computeAccel(double current_velocity, double dt) const {
    if (!enabled_) {
        return 0.0;  // no acceleration command if disabled
    }
    
    // Simple P controller: accel = (target - current) / dt
    // Clamp to reasonable range
    double error = target_speed_ - current_velocity;
    double accel = error / std::max(dt, 0.01);
    
    // Clamp to max accel (assume 2 m/s^2)
    accel = std::clamp(accel, -2.0, 2.0);
    
    return accel;
}

void SpeedController::reset() {
    target_speed_ = 0.0;
    enabled_ = false;
}

}  // namespace hil_core
