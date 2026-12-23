#pragma once
#include "types.hpp"
#include <vector>
#include <string>

namespace hil_core {

// Global trajectory store: set, reset, distribute, interpolate
class TrajectoryStore {
public:
    TrajectoryStore() = default;
    ~TrajectoryStore() = default;
    
    // Set global trajectory (from upper computer)
    void setTrajectory(const GlobalTrajectory& traj);
    
    // Reset (clear)
    void reset();
    
    // Get current trajectory
    const GlobalTrajectory& getTrajectory() const { return trajectory_; }
    
    // Get waypoint by index
    const Waypoint* getWaypoint(size_t index) const;
    
    // Get nearest waypoint to a position
    size_t findNearest(double x, double y) const;
    
    // Interpolate trajectory at given arc length
    Waypoint interpolateAtS(double s) const;
    
    // Get total length
    double totalLength() const { return trajectory_.total_length; }
    
    // Check if trajectory is valid (non-empty)
    bool isValid() const { return !trajectory_.waypoints.empty(); }
    
    // Get waypoint count
    size_t waypointCount() const { return trajectory_.waypoints.size(); }
    
    // Interpolate waypoints at given interval (if not already interpolated)
    void interpolate(double interval_m);

private:
    GlobalTrajectory trajectory_;
    
    // Internal: compute cumulative arc lengths
    void computeArcLengths();
};

}  // namespace hil_core
