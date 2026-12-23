#include "hil_core/consistency.hpp"
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace hil_core {

ConsistencyMetrics ConsistencyChecker::compare(
    const std::vector<TrajPoint>& upper_traj,
    const std::vector<TrajPoint>& lower_traj
) const {
    ConsistencyMetrics metrics;
    
    if (upper_traj.empty() || lower_traj.empty()) {
        return metrics;
    }
    
    // Use minimum length for comparison
    size_t min_len = std::min(upper_traj.size(), lower_traj.size());
    metrics.point_count = static_cast<uint32_t>(min_len);
    
    double lateral_sum_sq = 0.0;
    double lateral_max = 0.0;
    double heading_sum_sq = 0.0;
    double heading_max = 0.0;
    double speed_error_sum_sq = 0.0;
    
    for (size_t i = 0; i < min_len; ++i) {
        double lat_dev = lateralDeviation(upper_traj[i], lower_traj[i]);
        double head_dev = headingDeviation(upper_traj[i], lower_traj[i]);
        double speed_err = std::abs(upper_traj[i].v - lower_traj[i].v);
        
        lateral_sum_sq += lat_dev * lat_dev;
        lateral_max = std::max(lateral_max, std::abs(lat_dev));
        
        heading_sum_sq += head_dev * head_dev;
        heading_max = std::max(heading_max, std::abs(head_dev));
        
        speed_error_sum_sq += speed_err * speed_err;
    }
    
    metrics.lateral_rms = std::sqrt(lateral_sum_sq / min_len);
    metrics.lateral_max = lateral_max;
    metrics.heading_rms = std::sqrt(heading_sum_sq / min_len);
    metrics.heading_max = heading_max;
    metrics.speed_error_rms = std::sqrt(speed_error_sum_sq / min_len);
    
    metrics.pass = (metrics.lateral_rms < threshold_);
    metrics.threshold = threshold_;
    
    return metrics;
}

ConsistencyMetrics ConsistencyChecker::compareStates(
    const std::vector<VehicleState>& upper_states,
    const std::vector<VehicleState>& lower_states
) const {
    ConsistencyMetrics metrics;
    
    if (upper_states.empty() || lower_states.empty()) {
        return metrics;
    }
    
    size_t min_len = std::min(upper_states.size(), lower_states.size());
    metrics.point_count = static_cast<uint32_t>(min_len);
    
    double lateral_sum_sq = 0.0;
    double lateral_max = 0.0;
    double heading_sum_sq = 0.0;
    double heading_max = 0.0;
    double speed_error_sum_sq = 0.0;
    
    for (size_t i = 0; i < min_len; ++i) {
        double dx = upper_states[i].x - lower_states[i].x;
        double dy = upper_states[i].y - lower_states[i].y;
        double lat_dev = std::sqrt(dx * dx + dy * dy);
        
        double head_dev = std::abs(upper_states[i].theta - lower_states[i].theta);
        // Normalize to [-pi, pi]
        while (head_dev > M_PI) head_dev -= 2.0 * M_PI;
        while (head_dev < -M_PI) head_dev += 2.0 * M_PI;
        
        double speed_err = std::abs(upper_states[i].v - lower_states[i].v);
        
        lateral_sum_sq += lat_dev * lat_dev;
        lateral_max = std::max(lateral_max, lat_dev);
        
        heading_sum_sq += head_dev * head_dev;
        heading_max = std::max(heading_max, std::abs(head_dev));
        
        speed_error_sum_sq += speed_err * speed_err;
    }
    
    metrics.lateral_rms = std::sqrt(lateral_sum_sq / min_len);
    metrics.lateral_max = lateral_max;
    metrics.heading_rms = std::sqrt(heading_sum_sq / min_len);
    metrics.heading_max = heading_max;
    metrics.speed_error_rms = std::sqrt(speed_error_sum_sq / min_len);
    
    metrics.pass = (metrics.lateral_rms < threshold_);
    metrics.threshold = threshold_;
    
    return metrics;
}

std::string ConsistencyChecker::generateReport(const ConsistencyMetrics& metrics) const {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    oss << "=== Consistency Report ===\n";
    oss << "Point count: " << metrics.point_count << "\n";
    oss << "Lateral RMS: " << metrics.lateral_rms << " m\n";
    oss << "Lateral max: " << metrics.lateral_max << " m\n";
    oss << "Heading RMS: " << metrics.heading_rms << " rad\n";
    oss << "Heading max: " << metrics.heading_max << " rad\n";
    oss << "Speed error RMS: " << metrics.speed_error_rms << " m/s\n";
    oss << "Threshold: " << metrics.threshold << " m\n";
    oss << "Result: " << (metrics.pass ? "PASS" : "FAIL") << "\n";
    return oss.str();
}

double ConsistencyChecker::lateralDeviation(const TrajPoint& a, const TrajPoint& b) const {
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

double ConsistencyChecker::headingDeviation(const TrajPoint& a, const TrajPoint& b) const {
    double dev = a.theta - b.theta;
    // Normalize to [-pi, pi]
    while (dev > M_PI) dev -= 2.0 * M_PI;
    while (dev < -M_PI) dev += 2.0 * M_PI;
    return dev;
}

}  // namespace hil_core
