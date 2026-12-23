/**
 * HiL Gateway Node (ROS2 Jazzy)
 *
 * Bridges ROS2 topics to UDP transport for communication with lower computer (Orin).
 *
 * Subscribes:
 *   - /planning/trajectory (autoware_planning_msgs/Trajectory) -> LOCAL_PLAN
 *   - /rtk_nav/full_route (nav_msgs/Path) -> GLOBAL_TRAJ
 *   - /gate/open (std_msgs/String) -> GATE_CMD
 *   - /planning/scenario_planning/max_velocity -> SPEED_CMD
 *   - /localization/kinematic_state (nav_msgs/Odometry) -> VEHICLE_STATE (echo back)
 *
 * Publishes:
 *   - /hil/received/vehicle_state (custom) <- VEHICLE_STATE from lower
 *   - /hil/received/control_cmd (custom) <- CONTROL_CMD from lower
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit.hpp>

#include "hil_transport/protocol.hpp"
#include "hil_transport/codec.hpp"
#include "hil_transport/transport.hpp"

#include <memory>
#include <string>
#include <vector>
#include <cstring>
#include <cmath>

using namespace hil_transport;

// Extract yaw (rad) from a quaternion (x, y, z, w)
static inline double quatToYaw(double x, double y, double z, double w) {
    // ZYX Euler yaw
    double sin_yaw = 2.0 * (w * z + x * y);
    double cos_yaw = 1.0 - 2.0 * (y * y + z * z);
    return std::atan2(sin_yaw, cos_yaw);
}

class HilGatewayNode : public rclcpp::Node
{
public:
  HilGatewayNode()
  : Node("hil_gateway")
  {
    // Parameters
    std::string target_ip = declare_parameter<std::string>("target_ip", "172.16.21.112");
    int target_port = declare_parameter<int>("target_port", 5500);
    int source_id = declare_parameter<int>("source_id", 1);

    // Initialize UDP transport using TransportConfig
    TransportConfig config;
    config.peer_ip = target_ip;
    config.peer_port = static_cast<uint16_t>(target_port);
    config.source_id = static_cast<uint16_t>(source_id);
    config.local_port = 5500;  // upper computer listens on 5500
    transport_ = std::make_unique<UdpTransport>(config);
    source_id_ = static_cast<uint16_t>(source_id);
    seq_counter_ = 0;

    RCLCPP_INFO(get_logger(), "HiL Gateway starting...");
    RCLCPP_INFO(get_logger(), "Target: %s:%d, Source ID: %d",
                target_ip.c_str(), target_port, source_id);

    // Subscribe to ROS2 topics
    sub_trajectory_ = create_subscription<autoware_planning_msgs::msg::Trajectory>(
      "/planning/trajectory", rclcpp::QoS(10),
      std::bind(&HilGatewayNode::trajectoryCallback, this, std::placeholders::_1));

    sub_full_route_ = create_subscription<nav_msgs::msg::Path>(
      "/rtk_nav/full_route", rclcpp::QoS(1).transient_local(),
      std::bind(&HilGatewayNode::fullRouteCallback, this, std::placeholders::_1));

    sub_gate_ = create_subscription<std_msgs::msg::String>(
      "/gate/open", rclcpp::QoS(10),
      std::bind(&HilGatewayNode::gateCallback, this, std::placeholders::_1));

    sub_velocity_limit_ = create_subscription<autoware_internal_planning_msgs::msg::VelocityLimit>(
      "/planning/scenario_planning/max_velocity", rclcpp::QoS(1),
      std::bind(&HilGatewayNode::velocityLimitCallback, this, std::placeholders::_1));

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", rclcpp::QoS(10),
      std::bind(&HilGatewayNode::odomCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Subscribed to ROS2 topics");
  }

private:
  // Build a HilTrajPoint from a ROS2 TrajectoryPoint
  static HilTrajPoint makeTrajPoint(const autoware_planning_msgs::msg::TrajectoryPoint& p) {
    HilTrajPoint pt{};
    // time_from_start is a builtin_interfaces/Duration (sec, nanosec) -> seconds (double)
    pt.t = static_cast<double>(p.time_from_start.sec) +
           static_cast<double>(p.time_from_start.nanosec) * 1e-9;
    pt.x = p.pose.position.x;
    pt.y = p.pose.position.y;
    pt.theta = quatToYaw(p.pose.orientation.x, p.pose.orientation.y,
                         p.pose.orientation.z, p.pose.orientation.w);
    pt.v = static_cast<double>(p.longitudinal_velocity_mps);
    pt.delta = static_cast<double>(p.front_wheel_angle_rad);
    pt.gear_reverse = (pt.v < 0.0) ? 1 : 0;
    return pt;
  }

  void trajectoryCallback(const autoware_planning_msgs::msg::Trajectory::SharedPtr msg)
  {
    // Convert ROS2 Trajectory to HilLocalPlan header + HilTrajPoint[] and send via UDP
    size_t n = msg->points.size();

    HilLocalPlanHeader hdr_struct{};
    hdr_struct.count = static_cast<uint32_t>(n);
    hdr_struct.planning_horizon = 5.0;  // default 5s horizon
    hdr_struct.current_speed = n > 0 ? static_cast<double>(msg->points.front().longitudinal_velocity_mps) : 0.0;
    hdr_struct.plan_ts_us = now().nanoseconds() / 1000;

    // Serialize header + points into a single contiguous payload buffer
    std::vector<uint8_t> payload;
    payload.resize(sizeof(HilLocalPlanHeader) + n * sizeof(HilTrajPoint));
    std::memcpy(payload.data(), &hdr_struct, sizeof(HilLocalPlanHeader));
    for (size_t i = 0; i < n; ++i) {
      HilTrajPoint pt = makeTrajPoint(msg->points[i]);
      std::memcpy(payload.data() + sizeof(HilLocalPlanHeader) + i * sizeof(HilTrajPoint),
                  &pt, sizeof(HilTrajPoint));
    }

    auto hdr = make_header(MsgType::LOCAL_PLAN, source_id_, seq_counter_++, hdr_struct.plan_ts_us);

    if (!transport_->send(hdr, payload.data(), payload.size())) {
      RCLCPP_ERROR(get_logger(), "Failed to send LOCAL_PLAN: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_DEBUG(get_logger(), "Sent LOCAL_PLAN with %u points", hdr_struct.count);
  }

  void fullRouteCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    // Convert ROS2 Path to HilGlobalTraj header + HilTrajPoint[] and send via UDP
    size_t n = msg->poses.size();

    HilGlobalTraj traj_hdr{};
    traj_hdr.count = static_cast<uint32_t>(n);
    traj_hdr.interval_m = 0.2;  // default interval

    // Serialize header + points into a single contiguous payload buffer
    std::vector<uint8_t> payload;
    payload.resize(sizeof(HilGlobalTraj) + n * sizeof(HilTrajPoint));
    std::memcpy(payload.data(), &traj_hdr, sizeof(HilGlobalTraj));
    for (size_t i = 0; i < n; ++i) {
      const auto& pose = msg->poses[i].pose;
      HilTrajPoint pt{};
      pt.t = static_cast<double>(i) * 0.1;  // approximate cumulative time
      pt.x = pose.position.x;
      pt.y = pose.position.y;
      pt.theta = quatToYaw(pose.orientation.x, pose.orientation.y,
                           pose.orientation.z, pose.orientation.w);
      pt.v = 0.0;
      pt.delta = 0.0;
      pt.gear_reverse = 0;
      std::memcpy(payload.data() + sizeof(HilGlobalTraj) + i * sizeof(HilTrajPoint),
                  &pt, sizeof(HilTrajPoint));
    }

    auto hdr = make_header(MsgType::GLOBAL_TRAJ, source_id_, seq_counter_++,
                           now().nanoseconds() / 1000);

    if (!transport_->send(hdr, payload.data(), payload.size())) {
      RCLCPP_ERROR(get_logger(), "Failed to send GLOBAL_TRAJ: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Sent GLOBAL_TRAJ with %u waypoints", traj_hdr.count);
  }

  void gateCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    // Convert gate command to HilGateCmd
    HilGateCmd cmd{};
    if (msg->data == "left") {
      cmd.side = 0;
    } else if (msg->data == "right") {
      cmd.side = 1;
    } else {
      RCLCPP_WARN(get_logger(), "Unknown gate id: %s", msg->data.c_str());
      return;
    }
    cmd.action = 1;  // open
    cmd.seq = seq_counter_++;
    cmd.ts_us = now().nanoseconds() / 1000;

    auto hdr = make_header(MsgType::GATE_CMD, source_id_, cmd.seq, cmd.ts_us);

    if (!transport_->send(hdr, &cmd, sizeof(cmd))) {
      RCLCPP_ERROR(get_logger(), "Failed to send GATE_CMD: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Sent GATE_CMD: side=%d action=%d", cmd.side, cmd.action);
  }

  void velocityLimitCallback(const autoware_internal_planning_msgs::msg::VelocityLimit::SharedPtr msg)
  {
    // Convert velocity limit to HilSpeedCmd
    HilSpeedCmd cmd{};
    cmd.target_speed = static_cast<double>(msg->max_velocity);
    cmd.enable = 1;
    cmd.ts_us = now().nanoseconds() / 1000;

    auto hdr = make_header(MsgType::SPEED_CMD, source_id_, seq_counter_++, cmd.ts_us);

    if (!transport_->send(hdr, &cmd, sizeof(cmd))) {
      RCLCPP_ERROR(get_logger(), "Failed to send SPEED_CMD: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Sent SPEED_CMD: target=%.2f m/s", cmd.target_speed);
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // Echo back vehicle state (for debugging/consistency check)
    HilVehicleState state{};
    state.x = msg->pose.pose.position.x;
    state.y = msg->pose.pose.position.y;
    state.theta = quatToYaw(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                            msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    state.v = msg->twist.twist.linear.x;
    state.delta = 0.0;  // not available in Odometry
    state.gear = (state.v < 0.0) ? -1.0 : 1.0;
    state.beta = 0.0;
    state.ts_us = (static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
                   msg->header.stamp.nanosec) / 1000;

    auto hdr = make_header(MsgType::VEHICLE_STATE, source_id_, seq_counter_++, state.ts_us);

    if (!transport_->send(hdr, &state, sizeof(state))) {
      RCLCPP_ERROR(get_logger(), "Failed to echo VEHICLE_STATE: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_DEBUG(get_logger(), "Echoed VEHICLE_STATE: x=%.2f y=%.2f v=%.2f",
                 state.x, state.y, state.v);
  }

  std::unique_ptr<UdpTransport> transport_;
  uint16_t source_id_;
  uint32_t seq_counter_;

  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_trajectory_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_full_route_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_gate_;
  rclcpp::Subscription<autoware_internal_planning_msgs::msg::VelocityLimit>::SharedPtr sub_velocity_limit_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HilGatewayNode>());
  rclcpp::shutdown();
  return 0;
}
