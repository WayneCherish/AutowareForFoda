#pragma once
#include "types.hpp"
#include "trajectory_store.hpp"
#include <set>
#include <string>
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

    // Configure the lateral-acceleration curve speed limit applied when a new
    // trajectory is set (see hil_core/trajectory_store.hpp). Must be called
    // before setGlobalTrajectory() to take effect for that trajectory.
    void setCurveSpeedParams(const CurveSpeedParams& params) { curve_params_ = params; }
    const CurveSpeedParams& curveSpeedParams() const { return curve_params_; }
    
    // Plan local trajectory from current state
    // Returns plan result, fills output trajectory points
    PlanResult plan(
        const VehicleState& current_state,
        std::vector<TrajPoint>& output,
        double preview_distance = 10.0,  // meters ahead to plan
        double dt = 0.1                  // time step for trajectory generation
    );

    // Default preview distance (m) when the caller does not override it.
    // The caller in hil_main passes an explicit value; keep this consistent.
    static constexpr double kDefaultPreviewDistance = 20.0;
    
    // Reset planner state
    void reset();
    
    // Get current target waypoint index
    size_t currentTargetIndex() const { return current_target_idx_; }
    
    // Set current target waypoint index
    void setCurrentTargetIndex(size_t idx) { current_target_idx_ = idx; }

    // Target velocity (m/s) that the planned local trajectory should aim for.
    // The hdmap per-point speed is often absent, so the lower computer drives
    // this from the received SPEED_CMD via SpeedController. Default 0 keeps the
    // old behaviour (follow waypoint speed only).
    void setTargetVelocity(double v) {
        target_velocity_ = v;
        // Re-clamp the stored trajectory speeds whenever the cruise ceiling
        // changes, so the curvature cap tracks the latest SPEED_CMD value.
        if (!global_traj_.waypoints.empty()) {
            global_traj_ = apply_curve_speed_limit(global_traj_, v, curve_params_);
        }
    }
    double targetVelocity() const { return target_velocity_; }

    // The velocity the planner actually aimed for on the last plan() call: the
    // cruise ceiling from SPEED_CMD capped by the lookahead point's speed limit.
    // The controller reads this so it drives accel toward the same capped speed
    // instead of the raw cruise ceiling.
    double effectiveVelocity() const { return effective_velocity_; }

    // Access the (curve-speed-capped) stored global trajectory, for diagnostics.
    const GlobalTrajectory& globalTrajectory() const { return global_traj_; }

    // Gate stop points. The editor publishes the map's gate POIs (with their
    // arc-length position along the trajectory). The planner stops the vehicle
    // before an un-opened gate. openGates() tracks which sides have been
    // released via GATE_CMD.
    void setGatePoints(const std::vector<GatePoint>& gates) { gate_points_ = gates; }
    const std::vector<GatePoint>& gatePoints() const { return gate_points_; }
    void markGateOpened(const std::string& side) { opened_gates_.insert(side); }
    void clearOpenedGates() { opened_gates_.clear(); }
    // Deceleration used while approaching a closed gate (m/s^2). Mirrors the
    // Docker-side kGateDeceleration.
    void setGateDeceleration(double a) { gate_decel_ = a; }
    // True when the vehicle is currently held before a closed gate.
    bool heldAtGate() const { return held_at_gate_; }

private:
    GlobalTrajectory global_traj_;
    size_t current_target_idx_{0};
    bool has_projection_{false};
    double target_velocity_{0.0};
    double effective_velocity_{0.0};
    CurveSpeedParams curve_params_;
    std::vector<GatePoint> gate_points_;
    std::set<std::string> opened_gates_;
    double gate_decel_{0.8};
    bool held_at_gate_{false};
    
    // Internal: project the vehicle onto a bounded forward window of the path.
    // Returning has_forward_projection=false lets plan() recover from an
    // out-of-window projection without allowing the full-table nearest search
    // to jump to a different branch of an overlapping loop.
    struct ForwardProjection {
        size_t index{0};
        double distance{0.0};
        bool has_forward_projection{false};
    };
    ForwardProjection projectForward(const VehicleState& state) const;

    // Internal: find lookahead point on trajectory
    Waypoint findLookaheadPoint(double x, double y, double lookahead_dist) const;

    // Internal: resolve a requested arc length onto the nearest waypoint's s.
    double nearestSnapS(double s) const;
    
    // Internal: compute pure pursuit steering command
    double computePurePursuitSteering(
        const VehicleState& state,
        const Waypoint& lookahead_point
    ) const;
};

}  // namespace hil_core
