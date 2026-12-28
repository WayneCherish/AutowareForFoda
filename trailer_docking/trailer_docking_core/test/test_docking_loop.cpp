// End-to-end docking-loop smoke test (pure C++, no ROS dependency).
//
// This test exercises the ROS-independent core path:
// mock perception -> planner -> controller -> kinematics -> FSM.
// It validates the single supported scenario: a tractor reverses to align
// with a stationary trailer hitch.

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "trailer_docking_core/controller.hpp"
#include "trailer_docking_core/fsm.hpp"
#include "trailer_docking_core/kinematics.hpp"
#include "trailer_docking_core/perception.hpp"
#include "trailer_docking_core/planner.hpp"
#include "trailer_docking_core/types.hpp"

namespace
{

using namespace trailer_docking;

HitchPose makeHitchPose(double x, double y, double d_center, double yaw)
{
  HitchPose pose;
  pose.valid = true;
  pose.confidence = 0.95;
  pose.x = x;
  pose.y = y;
  pose.z = 0.0;
  pose.roll = 0.0;
  pose.pitch = 0.0;
  pose.yaw = yaw;
  pose.d_center = d_center;
  pose.status = HitchPose::Status::FAR;
  return pose;
}

int runClosedLoop()
{
  Config cfg;
  cfg.max_plan_steps = 1000;
  cfg.confirm_frames = 3;

  // A simple straight-on offset: the hitch is 5 m behind the tractor
  // and 0.30 m to its left. The stationary trailer is represented by a
  // mock perception source that updates from the simulated state.
  State s;
  s.x = 0.0;
  s.y = 0.0;
  s.theta = 0.0;
  s.beta = 0.0;

  const double hitch_x = -5.0;
  const double hitch_y = 0.30;
  const double target_bearing = std::atan2(hitch_y - s.y, hitch_x - s.x);

  auto hitch = makeHitchPose(
    hitch_x, hitch_y, std::hypot(hitch_x, hitch_y), target_bearing);
  MockPerception perception(hitch);
  Planner planner(cfg);
  Controller controller(cfg);
  Fsm fsm(cfg);

  Frame frame;
  frame.width = 640;
  frame.height = 480;

  Calibration calib;
  size_t traj_idx = 0;
  bool last_valid_plan = false;
  bool reached_far = false;
  bool reached_near = false;
  bool stopped_at_alignment = false;
  bool beta_safe = true;

  for (int step = 0; step < 150; ++step) {
    const auto observed = perception.estimate(frame, calib);
    if (!observed.valid) {
      std::cerr << "Mock perception returned an invalid pose at step "
                << step << '\n';
      return EXIT_FAILURE;
    }

    const bool state_changed = fsm.observe(observed);
    (void)state_changed;
    reached_far = reached_far || fsm.state() == HitchPose::Status::FAR;
    reached_near = reached_near || fsm.state() == HitchPose::Status::NEAR;

    double dist = 0.0;
    double bearing = 0.0;
    hitchRelativePose(s, observed, dist, bearing);

    const bool aligned = dist < cfg.align_dist &&
      std::fabs(bearing) < cfg.align_yaw_tol;
    if (aligned) {
      stopped_at_alignment = true;
      break;
    }

    std::vector<TrajPoint> trajectory;
    const PlanResult result = planner.plan(s, observed, trajectory);
    if (result != PlanResult::OK) {
      std::cerr << "Planner rejected the aligned reverse pose at step "
                << step << ": result="
                << static_cast<int>(result)
                << ", trajectory_size=" << trajectory.size() << '\n';
      return EXIT_FAILURE;
    }

    if (trajectory.empty()) {
      std::cerr << "Planner returned an empty trajectory before alignment "
                << "at step " << step << ", dist=" << dist << '\n';
      return EXIT_FAILURE;
    }

    last_valid_plan = true;
    traj_idx = 0;
    const TrajPoint command = controller.track(s, trajectory, traj_idx);
    if (!std::isfinite(command.delta) || !std::isfinite(command.v) ||
        command.v > 0.0) {
      std::cerr << "Controller produced an invalid reverse command at step "
                << step << ": delta=" << command.delta
                << ", v=" << command.v << '\n';
      return EXIT_FAILURE;
    }

    s = stepKinematics(s, command.delta, command.v, cfg, cfg.dt);
    if (!isBetaSafe(s, cfg)) {
      beta_safe = false;
      std::cerr << "Jackknife constraint violated at step " << step
                << ", beta=" << s.beta << '\n';
      return EXIT_FAILURE;
    }

    // Reproduce the perception update for the next replanning cycle.
    const double updated_distance = std::hypot(hitch_x - s.x, hitch_y - s.y);
    const double updated_bearing = std::atan2(hitch_y - s.y, hitch_x - s.x) - s.theta;
    perception.setPose(makeHitchPose(
      hitch_x, hitch_y, updated_distance, updated_bearing));
  }

  const double final_distance = std::hypot(hitch_x - s.x, hitch_y - s.y);
  const double final_bearing = std::atan2(hitch_y - s.y, hitch_x - s.x) - s.theta;

  std::cout << "Closed-loop docking simulation\n"
            << "  final_dist=" << final_distance << " m\n"
            << "  final_bearing=" << final_bearing << " rad\n"
            << "  final_beta=" << s.beta << " rad\n"
            << "  fsm_state=" << fsm.stateToString() << '\n';

  if (!last_valid_plan || !stopped_at_alignment || !beta_safe ||
      !reached_far || !reached_near ||
      final_distance >= cfg.align_dist ||
      std::fabs(final_bearing) >= cfg.align_yaw_tol) {
    std::cerr << "Closed-loop acceptance criteria were not met\n";
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}

}  // namespace

int main()
{
  return runClosedLoop();
}
