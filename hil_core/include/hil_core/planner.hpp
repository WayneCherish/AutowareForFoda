#pragma once
#include "types.hpp"
#include "trajectory_store.hpp"
#include <vector>

namespace hil_core {

// Planning result
enum class PlanResult : uint8_t {
    OK = 0,
    INFEASIBLE,
    GOAL_REACHED,
    OBSTACLE_DETECTED
};

// Local planner: follows global trajectory, outputs local trajectory points
class Planner {
public:
    Planner() = default;
    ~Planner() = default;
    
    // Set global trajectory to follow
    void setGlobalTrajectory(const GlobalTrajectory& traj);
    
    // Plan local trajectory from current state
    // Returns plan result, fills output trajectory points
    PlanResult plan(
        const VehicleState& current_state,
        std::vector<TrajPoint>& output,
        double preview_distance = 10.0,  // meters ahead to plan
        double dt = 0.1                  // time step for trajectory generation
    );
    
    // Reset planner state
    void reset();
    
    // Get current target waypoint index
    size_t currentTargetIndex() const { return current_target_idx_; }
    
    // Set current target waypoint index
    void setCurrentTargetIndex(size_t idx) { current_target_idx_ = idx; }

private:
    GlobalTrajectory global_traj_;
    size_t current_target_idx_{0};
    
    // Internal: find lookahead point on trajectory
    Waypoint findLookaheadPoint(double x, double y, double lookahead_dist) const;
    
    // Internal: compute pure pursuit steering command
    double computePurePursuitSteering(
        const VehicleState& state,
        const Waypoint& lookahead_point
    ) const;
};

}  // namespace hil_core
