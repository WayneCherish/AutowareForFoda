#pragma once
#include "types.hpp"
#include <vector>
#include <string>

namespace hil_core {

// Consistency checker: compare trajectories from upper/lower computers
class ConsistencyChecker {
public:
    ConsistencyChecker() = default;
    ~ConsistencyChecker() = default;
    
    // Set threshold for pass/fail
    void setThreshold(double lateral_threshold_m) { threshold_ = lateral_threshold_m; }
    
    // Compare two trajectories (upper vs lower computer output)
    // Returns consistency metrics
    ConsistencyMetrics compare(
        const std::vector<TrajPoint>& upper_traj,
        const std::vector<TrajPoint>& lower_traj
    ) const;
    
    // Compare vehicle states (lateral/heading deviation)
    ConsistencyMetrics compareStates(
        const std::vector<VehicleState>& upper_states,
        const std::vector<VehicleState>& lower_states
    ) const;
    
    // Generate report (CSV/JSON format)
    std::string generateReport(const ConsistencyMetrics& metrics) const;

private:
    double threshold_{0.1};  // default 10cm lateral threshold
    
    // Internal: compute lateral deviation between two points
    double lateralDeviation(const TrajPoint& a, const TrajPoint& b) const;
    
    // Internal: compute heading deviation
    double headingDeviation(const TrajPoint& a, const TrajPoint& b) const;
};

}  // namespace hil_core
