#pragma once
#include "types.hpp"
#include <vector>
#include <string>

namespace hil_core {

// Lateral-acceleration speed limiting (a_lat = v^2 * |kappa|).
// The map carries a single cruise speed per segment, so on tight curves the
// vehicle keeps the cruise speed and pure pursuit cuts the corner. The helper
// below derives a per-waypoint speed cap from the local curvature of the
// trajectory: v_max = sqrt(a_lat_max / |kappa|), with a forward/backward
// smoothing pass so the cap also applies BEFORE the curve (braking distance)
// and AFTER it (acceleration), matching what the speed controller can track.
struct CurveSpeedParams {
    double a_lat_max{1.0};        // lateral acceleration limit (m/s^2)
    double a_lon_brake{0.8};      // deceleration used while approaching a curve (m/s^2)
    double a_lon_accel{0.8};      // acceleration used while leaving a curve (m/s^2)
    double k_eps{1e-6};           // curvature floor (1/m) to bound v_max
};

// Compute a per-waypoint speed cap in [0, cruise] from the trajectory's
// heading/curvature profile. cruise is the SPEED_CMD ceiling (0 disables the
// cruise clamp but still applies the curvature cap). Waypoints with speed <= 0
// (no map speed recorded, e.g. gate/stop points handled elsewhere) keep their
// original speed. Returns the modified trajectory copy.
GlobalTrajectory apply_curve_speed_limit(const GlobalTrajectory& traj,
                                         double cruise,
                                         const CurveSpeedParams& params);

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
