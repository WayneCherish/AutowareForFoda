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
#include <sstream>
#include <vector>
#include <cstring>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <chrono>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <cerrno>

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
    int target_port = declare_parameter<int>("target_port", 5600);
    // Pose injection must target the lower computer's UDP receive socket.
    // Keep it separate from map_request_port (default 5601), which is only a
    // request/reply control-plane socket and is not the Orin control loop input.
    std::string pose_target_ip = declare_parameter<std::string>("pose_target_ip", target_ip);
    int pose_target_port = declare_parameter<int>("pose_target_port", target_port);
    int source_id = declare_parameter<int>("source_id", 1);
    // Local bind port. Default 0 = ephemeral (kernel picks a free port). The
    // gateway is primarily a sender; it does not need a fixed local port, and
    // binding the same port as the target (e.g. 5600 on the same host) would
    // make it receive its own datagrams back.
    int local_port = declare_parameter<int>("local_port", 0);
    // Re-broadcast interval for GLOBAL_TRAJ. The route is published once by
    // rtk_waypoint_follower (transient_local), but UDP receivers (hil_orin,
    // hil_compare_hub) may start after that single publish. Re-sending every
    // N seconds lets late joiners reliably seed their trajectory store.
    double global_traj_resend_hz = declare_parameter<double>("global_traj_resend_hz", 0.2);
    // MAP_REQUEST server port. hil_orin sends MAP_REQUEST to peer_port+1
    // (default 5601). We listen here explicitly rather than deriving from
    // local_port (which is 0=ephemeral for the sender socket).
    int map_request_port = declare_parameter<int>("map_request_port", 5601);
    // Map Editor owns MAP_REQUEST in the integrated HiL topology. Keep the
    // server opt-in so an older launch file cannot accidentally make Docker
    // and the editor answer the same UDP request on port 5601.
    bool enable_map_request_server = declare_parameter<bool>("enable_map_request_server", false);
    // Optional passive comparison tap. When enabled, each outbound control or
    // cached-route datagram is also sent to this independent UDP endpoint. This
    // lets hil_compare_hub receive the Docker reference and Orin results without
    // competing for Orin's 5600 control socket.
    std::string mirror_ip = declare_parameter<std::string>("mirror_ip", "");
    int mirror_port = declare_parameter<int>("mirror_port", 5603);
    double state_mirror_hz = declare_parameter<double>("state_mirror_hz", 0.0);

    // Initialize UDP transport using TransportConfig
    TransportConfig config;
    config.peer_ip = target_ip;
    config.peer_port = static_cast<uint16_t>(target_port);
    config.source_id = static_cast<uint16_t>(source_id);
    config.local_port = static_cast<uint16_t>(local_port);
    transport_ = std::make_unique<UdpTransport>(config);
    source_id_ = static_cast<uint16_t>(source_id);
    seq_counter_ = 0;

    pose_sock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (pose_sock_fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "POSE_CMD socket() failed: %s", strerror(errno));
    } else {
      pose_target_addr_.sin_family = AF_INET;
      pose_target_addr_.sin_port = htons(static_cast<uint16_t>(pose_target_port));
      if (inet_pton(AF_INET, pose_target_ip.c_str(), &pose_target_addr_.sin_addr) != 1) {
        RCLCPP_ERROR(get_logger(), "Invalid pose_target_ip '%s'", pose_target_ip.c_str());
        close(pose_sock_fd_);
        pose_sock_fd_ = -1;
      }
    }

    RCLCPP_INFO(get_logger(), "HiL Gateway starting...");
    RCLCPP_INFO(get_logger(), "Target: %s:%d, Source ID: %d",
                target_ip.c_str(), target_port, source_id);
    if (pose_sock_fd_ >= 0) {
      RCLCPP_INFO(get_logger(), "POSE_CMD target: %s:%d",
                  pose_target_ip.c_str(), pose_target_port);
    }
    mirror_enabled_ = !mirror_ip.empty();
    state_mirror_period_us_ = state_mirror_hz > 0.0
        ? static_cast<int64_t>(1000000.0 / state_mirror_hz)
        : 0;
    if (mirror_enabled_) {
      mirror_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
      if (mirror_fd_ < 0) {
        mirror_enabled_ = false;
        RCLCPP_WARN(get_logger(),
                    "Comparison mirror socket() failed: %s", strerror(errno));
      }
      mirror_addr_.sin_family = AF_INET;
      mirror_addr_.sin_port = htons(static_cast<uint16_t>(mirror_port));
      if (inet_pton(AF_INET, mirror_ip.c_str(), &mirror_addr_.sin_addr) != 1) {
        if (mirror_fd_ >= 0) {
          close(mirror_fd_);
          mirror_fd_ = -1;
        }
        mirror_enabled_ = false;
        RCLCPP_WARN(get_logger(),
                    "Invalid mirror_ip '%s'; comparison mirror disabled", mirror_ip.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "Comparison mirror enabled: %s:%d",
                    mirror_ip.c_str(), mirror_port);
      }
    }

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

    // Subscribe to /rtk_nav/status to extract gate arc-length positions (Plan B1).
    // The rtk_waypoint_follower publishes a JSON status every second that includes
    // a "gate_points" object with each gate's index, s (arc-length), and side.
    // We parse this and forward GATE_POINTS to Orin so the lower computer can
    // hold at closed gates before they are opened via GATE_CMD.
    sub_status_ = create_subscription<std_msgs::msg::String>(
      "/rtk_nav/status", rclcpp::QoS(10),
      std::bind(&HilGatewayNode::statusCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Subscribed to ROS2 topics");
    if (state_mirror_period_us_ > 0) {
      RCLCPP_INFO(get_logger(), "Docker reference state mirror limited to %.1f Hz",
                  state_mirror_hz);
    }

    // Periodic re-broadcast of the cached global trajectory so late-joining
    // UDP receivers can seed their trajectory store. Only armed once the first
    // full_route arrives (cached_route_ non-empty).
    if (global_traj_resend_hz > 0.0) {
      const auto period = std::chrono::duration<double>(1.0 / global_traj_resend_hz);
      timer_resend_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(period)),
        [this]() { resendGlobalTraj(); });
    }

    // Optional MAP_REQUEST server: listen on the configured port (default 5601)
    // for datagrams from hil_orin and reply with the cached GLOBAL_TRAJ to the
    // requester's source address. Mirrors the gps_map_editor map-server role.
    if (enable_map_request_server) {
      initMapRequestServer(map_request_port);
    }
  }

  ~HilGatewayNode()
  {
    if (mirror_fd_ >= 0) {
      close(mirror_fd_);
      mirror_fd_ = -1;
    }
    if (pose_sock_fd_ >= 0) {
      close(pose_sock_fd_);
      pose_sock_fd_ = -1;
    }
    if (map_req_fd_ >= 0) {
      close(map_req_fd_);
      map_req_fd_ = -1;
    }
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

    // Cache the serialized payload so we can re-broadcast it on a timer and
    // serve MAP_REQUEST replies. Rebuild only when the route changes.
    cached_route_payload_.clear();
    cached_route_payload_.resize(sizeof(HilGlobalTraj) + n * sizeof(HilTrajPoint));
    cached_route_count_ = static_cast<uint32_t>(n);
    cached_route_interval_m_ = 0.2;
      reference_waypoints_.clear();

    HilGlobalTraj traj_hdr{};
    traj_hdr.count = static_cast<uint32_t>(n);
    traj_hdr.interval_m = 0.2;  // default interval

    // Serialize header + points into a single contiguous payload buffer
    std::memcpy(cached_route_payload_.data(), &traj_hdr, sizeof(HilGlobalTraj));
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
      std::memcpy(cached_route_payload_.data() + sizeof(HilGlobalTraj) + i * sizeof(HilTrajPoint),
                  &pt, sizeof(HilTrajPoint));
      // Do not use nominal `i * interval` here: the route comes from the
      // interpolated hdmap and carries exact cumulative arc length in the ROS
      // Path only through its ordered point positions. Compute exact distances
      // below so both sides use the same map metric.
    }
    reference_waypoints_.reserve(n);
    double exact_s = 0.0;
    for (size_t i = 0; i < n; ++i) {
      if (i > 0) {
        const auto& prev = msg->poses[i - 1].pose.position;
        const auto& curr = msg->poses[i].pose.position;
        exact_s += std::hypot(curr.x - prev.x, curr.y - prev.y);
      }
      ReferenceWaypoint rw;
      rw.x = msg->poses[i].pose.position.x;
      rw.y = msg->poses[i].pose.position.y;
      rw.s = exact_s;
      reference_waypoints_.push_back(rw);
    }
    // The full route is the synchronization baseline. Rebuild its projection
    // cache before a fresh GLOBAL_TRAJ is sent to Orin and the comparison hub.
    last_reference_index_ = 0;
    last_reference_state_ = HilVehicleState{};

    sendGlobalTraj();
    RCLCPP_INFO(get_logger(), "Cached + sent GLOBAL_TRAJ with %u waypoints",
                cached_route_count_);
  }

  // Send the cached global trajectory as a chunked GLOBAL_TRAJ datagram to the
  // configured peer. Safe to call repeatedly (timer / MAP_REQUEST replies).
  void sendGlobalTraj()
  {
    if (cached_route_payload_.empty()) {
      return;
    }
    auto hdr = make_header(MsgType::GLOBAL_TRAJ, source_id_, seq_counter_++,
                           now().nanoseconds() / 1000);
    if (!sendChunked(hdr, cached_route_payload_.data(), cached_route_payload_.size(),
                     [this](const HilHeader& h, const uint8_t* data, size_t len) {
                       if (!transport_->send(h, data, len)) {
                         return false;
                       }
                       return sendMirrored(h, data, len);
                     })) {
      RCLCPP_ERROR(get_logger(), "Failed to send GLOBAL_TRAJ: %s",
                   transport_->error_string().c_str());
      return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Re-sent GLOBAL_TRAJ (%u waypoints)", cached_route_count_);
  }

  void resendGlobalTraj()
  {
    if (!cached_route_payload_.empty()) {
      sendGlobalTraj();
    }
  }

  bool sendMirrored(const HilHeader& header, const void* payload, size_t payload_len)
  {
    if (!mirror_enabled_ || mirror_fd_ < 0) {
      return true;
    }
    auto buffer = encode(header, payload, payload_len);
    const ssize_t sent = sendto(mirror_fd_, buffer.data(), buffer.size(), 0,
                                (sockaddr*)&mirror_addr_, sizeof(mirror_addr_));
    if (sent != static_cast<ssize_t>(buffer.size())) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Comparison mirror sendto() failed: %s", strerror(errno));
      return false;
    }
    return true;
  }

  // ---------------------------------------------------------------------
  // MAP_REQUEST server (port local_port+1, default 5601).
  // hil_orin sends a MAP_REQUEST datagram on startup; we reply with the cached
  // GLOBAL_TRAJ (chunked) to the requester's source address. This mirrors the
  // gps_map_editor map-server contract so the lower computer can seed its
  // trajectory store on demand rather than relying on a single startup push.
  // ---------------------------------------------------------------------
  void initMapRequestServer(int port)
  {
    map_request_port_ = port;
    map_req_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (map_req_fd_ < 0) {
      RCLCPP_WARN(get_logger(), "MAP_REQUEST server: socket() failed: %s",
                  strerror(errno));
      return;
    }
    int reuse = 1;
    setsockopt(map_req_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (bind(map_req_fd_, (sockaddr*)&addr, sizeof(addr)) < 0) {
      RCLCPP_WARN(get_logger(), "MAP_REQUEST server: bind(%d) failed: %s",
                  port, strerror(errno));
      close(map_req_fd_);
      map_req_fd_ = -1;
      return;
    }
    // Non-blocking; polled by a timer.
    int fl = fcntl(map_req_fd_, F_GETFL, 0);
    fcntl(map_req_fd_, F_SETFL, fl | O_NONBLOCK);
    RCLCPP_INFO(get_logger(), "MAP_REQUEST server listening on 0.0.0.0:%d", port);

    timer_map_req_ = create_wall_timer(std::chrono::milliseconds(50),
                                       [this]() { pollMapRequests(); });
  }

  void pollMapRequests()
  {
    if (map_req_fd_ < 0) return;
    uint8_t buf[2048];
    sockaddr_in sender{};
    socklen_t slen = sizeof(sender);
    ssize_t n = recvfrom(map_req_fd_, buf, sizeof(buf), 0,
                         (sockaddr*)&sender, &slen);
    if (n <= 0) return;

    HilHeader hdr{};
    const void* payload = nullptr;
    size_t payload_len = 0;
    if (!decode(buf, static_cast<size_t>(n), hdr, &payload, payload_len)) {
      return;
    }
    if (hdr.msg_type != static_cast<uint16_t>(MsgType::MAP_REQUEST)) {
      return;
    }
    char ipbuf[INET_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET, &sender.sin_addr, ipbuf, sizeof(ipbuf));
    RCLCPP_INFO(get_logger(), "MAP_REQUEST from %s:%d (request_id=%u); replying with cached route (%u pts)",
                ipbuf, ntohs(sender.sin_port),
                payload_len >= sizeof(HilMapRequest)
                  ? static_cast<const HilMapRequest*>(payload)->request_id : 0u,
                cached_route_count_);

    if (cached_route_payload_.empty()) {
      RCLCPP_WARN(get_logger(), "MAP_REQUEST: no cached route yet; cannot reply");
      return;
    }
    // Reply directly to the requester's source address (not the default peer).
    // Use a dedicated socket bound to 0.0.0.0:map_req_fd_'s port so the reply
    // originates from the same port Orin expects (5601), and send via the
    // shared sendChunked() helper to guarantee the wire layout matches what
    // ChunkReassembler on Orin expects (HilHeader + HilChunkHeader + data).
    sockaddr_in reply{};
    reply.sin_family = AF_INET;
    reply.sin_port = sender.sin_port;
    reply.sin_addr = sender.sin_addr;

    int reply_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (reply_fd < 0) {
      RCLCPP_WARN(get_logger(), "MAP_REQUEST reply: socket() failed: %s",
                  strerror(errno));
      return;
    }
    // Bind to the same port we listen on (map_request_port_) so Orin sees a
    // consistent source. Ephemeral would also work but fixed port simplifies
    // firewall / NAT debugging.
    int reuse = 1;
    setsockopt(reply_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = INADDR_ANY;
    bind_addr.sin_port = htons(static_cast<uint16_t>(map_request_port_));
    if (bind(reply_fd, (sockaddr*)&bind_addr, sizeof(bind_addr)) < 0) {
      RCLCPP_WARN(get_logger(), "MAP_REQUEST reply: bind(%d) failed: %s",
                  map_request_port_, strerror(errno));
      close(reply_fd);
      return;
    }

    auto rhdr = make_header(MsgType::GLOBAL_TRAJ, source_id_, seq_counter_++,
                            now().nanoseconds() / 1000);
    const uint8_t* data = cached_route_payload_.data();
    size_t total = cached_route_payload_.size();
    bool ok = sendChunked(rhdr, data, total,
                          [&](const HilHeader& h, const uint8_t* payload, size_t plen) {
                            auto buffer = encode(h, payload, plen);
                            ssize_t sent = sendto(reply_fd, buffer.data(), buffer.size(),
                                                  0, (sockaddr*)&reply, sizeof(reply));
                            if (sent != static_cast<ssize_t>(buffer.size())) {
                              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                                   "MAP_REQUEST reply sendto() failed: %s",
                                                   strerror(errno));
                              return false;
                            }
                            return true;
                          });
    close(reply_fd);
    if (!ok) {
      RCLCPP_WARN(get_logger(), "MAP_REQUEST reply: chunked send failed");
      return;
    }
    const size_t chunk_count = (total + kMaxChunkPayload - 1) / kMaxChunkPayload;
    RCLCPP_INFO(get_logger(), "MAP_REQUEST reply sent: %zu chunks, %zu bytes",
                chunk_count, total);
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

    if (!transport_->send(hdr, &cmd, sizeof(cmd)) ||
        !sendMirrored(hdr, &cmd, sizeof(cmd))) {
      RCLCPP_ERROR(get_logger(), "Failed to send GATE_CMD: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Sent GATE_CMD: side=%d action=%d", cmd.side, cmd.action);
  }

  // Parse /rtk_nav/status JSON (Plan B1). We only need the "gate_points" object,
  // which the follower publishes alongside the RViz-facing "gates" state map.
  // Expected fragment:
  //   "gate_points":{"gate_left_in":{"index":446,"s":888.73,"side":"gate_left_in"}, ...}
  // The hand-rolled parser avoids adding a JSON dependency to this node.
  void statusCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    const std::string& json = msg->data;
    const std::string key = "\"gate_points\":{";
    const size_t key_pos = json.find(key);
    if (key_pos == std::string::npos) {
      return;  // No gate_points in this status message.
    }
    const size_t obj_start = key_pos + key.size();
    const size_t obj_end = json.find('}', obj_start);
    if (obj_end == std::string::npos) {
      return;
    }
    const std::string body = json.substr(obj_start, obj_end - obj_start);
    if (body.empty()) {
      return;  // No gates.
    }

    // Build HilGatePoints payload: header + N x HilGatePoint.
    std::vector<HilGatePoint> gates;
    // Each entry looks like: "gate_left_in":{"index":446,"s":888.73,"side":"gate_left_in"}
    // We split on "},{" boundaries and parse "s" and "side" per entry.
    size_t pos = 0;
    while (pos < body.size()) {
      const size_t entry_start = body.find('{', pos);
      if (entry_start == std::string::npos) break;
      const size_t entry_end = body.find('}', entry_start);
      if (entry_end == std::string::npos) break;
      const std::string entry = body.substr(entry_start + 1, entry_end - entry_start - 1);

      // Extract "s":<number>
      double s = 0.0;
      const size_t s_pos = entry.find("\"s\":");
      if (s_pos != std::string::npos) {
        s = std::strtod(entry.c_str() + s_pos + 4, nullptr);
      }

      // Extract "side":"<string>"
      std::string side;
      const size_t side_key = entry.find("\"side\":\"");
      if (side_key != std::string::npos) {
        const size_t side_val = side_key + 8;  // strlen("\"side\":\"")
        const size_t side_end = entry.find('"', side_val);
        if (side_end != std::string::npos) {
          side = entry.substr(side_val, side_end - side_val);
        }
      }

      HilGatePoint gp{};
      gp.s = s;
      std::strncpy(gp.side, side.c_str(), sizeof(gp.side) - 1);
      gp.side[sizeof(gp.side) - 1] = '\0';
      gates.push_back(gp);

      pos = entry_end + 1;
    }

    if (gates.empty()) {
      return;
    }

    // Serialize and send.
    const int64_t ts_us = now().nanoseconds() / 1000;
    std::vector<uint8_t> payload(sizeof(HilGatePoints) + gates.size() * sizeof(HilGatePoint));
    HilGatePoints gph{};
    gph.count = static_cast<uint32_t>(gates.size());
    gph.timestamp_us = ts_us;
    std::memcpy(payload.data(), &gph, sizeof(gph));
    for (size_t i = 0; i < gates.size(); ++i) {
      std::memcpy(payload.data() + sizeof(HilGatePoints) + i * sizeof(HilGatePoint),
                  &gates[i], sizeof(HilGatePoint));
    }

    auto hdr = make_header(MsgType::GATE_POINTS, source_id_, seq_counter_++, ts_us);
    if (!transport_->send(hdr, payload.data(), payload.size()) ||
        !sendMirrored(hdr, payload.data(), payload.size())) {
      RCLCPP_ERROR(get_logger(), "Failed to send GATE_POINTS: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Sent GATE_POINTS: %zu gate(s)", gates.size());
  }

  void velocityLimitCallback(const autoware_internal_planning_msgs::msg::VelocityLimit::SharedPtr msg)
  {
    // Convert velocity limit to HilSpeedCmd
    HilSpeedCmd cmd{};
    cmd.target_speed = static_cast<double>(msg->max_velocity);
    cmd.enable = 1;
    cmd.ts_us = now().nanoseconds() / 1000;

    auto hdr = make_header(MsgType::SPEED_CMD, source_id_, seq_counter_++, cmd.ts_us);

    if (!transport_->send(hdr, &cmd, sizeof(cmd)) ||
        !sendMirrored(hdr, &cmd, sizeof(cmd))) {
      RCLCPP_ERROR(get_logger(), "Failed to send SPEED_CMD: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Sent SPEED_CMD: target=%.2f m/s", cmd.target_speed);
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const int64_t now_us = now().nanoseconds() / 1000;
    if (state_mirror_period_us_ > 0 &&
        last_reference_mirror_us_ != 0 &&
        now_us - last_reference_mirror_us_ < state_mirror_period_us_) {
      return;
    }
    last_reference_mirror_us_ = now_us;

    // This is the Docker reference vehicle state. It is deliberately sent only
    // to the comparison mirror, never back into Orin's control socket: Orin is
    // the state producer and must not consume its own reference stream.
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
    // Project the actual Docker pose onto the same map used for UDP dispatch.
    // This gives the compare hub a common progress coordinate (`s`), allowing
    // a true Docker-vs-Orin comparison instead of comparing independent clocks.
    const HilVehicleState previous_state = last_reference_state_;
    state.s = projectReferenceProgress(state.x, state.y);
    state.waypoint_index = last_reference_index_;
    state.flags = state.s >= 0.0 ? 1u : 0u;
    last_reference_state_ = state;

    auto hdr = make_header(MsgType::VEHICLE_STATE, source_id_, seq_counter_++, state.ts_us);

    if (!sendMirrored(hdr, &state, sizeof(state))) {
      RCLCPP_ERROR(get_logger(), "Failed to mirror Docker VEHICLE_STATE: %s", transport_->error_string().c_str());
      return;
    }
    RCLCPP_DEBUG(get_logger(), "Mirrored Docker VEHICLE_STATE: s=%.2f x=%.2f y=%.2f v=%.2f",
                 state.s, state.x, state.y, state.v);

    // Inject the Docker reference pose into Orin's control loop as POSE_CMD.
    // Frequency follows the upstream publish_rate_hz (default 10 Hz); the
    // gateway simply forwards every odom callback. Orin's control thread reads
    // the latest pose at 50 Hz, so 10 Hz injection is sufficient and matches
    // the Docker-side scheduling rhythm.
    HilPoseCmd pose_cmd{};
    pose_cmd.x = state.x;
    pose_cmd.y = state.y;
    pose_cmd.theta = state.theta;
    pose_cmd.v = state.v;
    pose_cmd.ts_us = state.ts_us;
    pose_cmd.seq = seq_counter_++;
    auto pose_hdr = make_header(MsgType::POSE_CMD, source_id_, pose_cmd.seq, state.ts_us);
    bool pose_sent = false;
    if (pose_sock_fd_ >= 0) {
      auto pose_buf = encode(pose_hdr, &pose_cmd, sizeof(pose_cmd));
      const ssize_t sent = sendto(pose_sock_fd_, pose_buf.data(), pose_buf.size(), 0,
                                  (sockaddr*)&pose_target_addr_, sizeof(pose_target_addr_));
      pose_sent = sent == static_cast<ssize_t>(pose_buf.size());
      if (!pose_sent) {
        last_error_ = "sendto() failed: " + std::string(strerror(errno));
      }
    }
    if (!pose_sent) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Failed to send POSE_CMD: %s", last_error_.c_str());
    }
  }

  double projectReferenceProgress(double x, double y)
  {
    if (reference_waypoints_.empty()) {
      return -1.0;
    }
    // First call after route load: do a full global search so the initial pose
    // is seeded correctly regardless of where the vehicle starts on the map.
    const bool seed_frame = (last_reference_index_ == 0 && last_reference_state_.s < 0.0);
    size_t begin, end;
    if (seed_frame) {
      begin = 0;
      end = reference_waypoints_.size() - 1;
    } else {
      // Bounded forward search avoids projecting onto an overlapping return leg.
      begin = last_reference_index_ > 50 ? last_reference_index_ - 50 : 0;
      end = std::min(reference_waypoints_.size() - 1,
                     static_cast<size_t>(last_reference_index_) + 100);
    }
    size_t best = begin;
    double best_d2 = std::numeric_limits<double>::max();
    for (size_t i = begin; i <= end; ++i) {
      const double dx = reference_waypoints_[i].x - x;
      const double dy = reference_waypoints_[i].y - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best = i;
        best_d2 = d2;
      }
    }
    last_reference_index_ = static_cast<uint32_t>(best);
    return reference_waypoints_[best].s;
  }

  struct ReferenceWaypoint { double x{0.0}; double y{0.0}; double s{0.0}; };

  std::unique_ptr<UdpTransport> transport_;
  uint16_t source_id_;
  uint32_t seq_counter_;

  // Passive comparison tap. A separate socket avoids rebinding the primary
  // transport and lets the hub use its own fixed UDP port.
  bool mirror_enabled_ = false;
  int mirror_fd_ = -1;
  sockaddr_in mirror_addr_{};
  int64_t state_mirror_period_us_ = 0;
  int64_t last_reference_mirror_us_ = 0;
  int pose_sock_fd_ = -1;
  sockaddr_in pose_target_addr_{};
  std::string last_error_;

  // Cached global trajectory payload (serialized HilGlobalTraj + points) so we
  // can re-broadcast on a timer and answer MAP_REQUEST without re-parsing ROS.
  std::vector<uint8_t> cached_route_payload_;
  uint32_t cached_route_count_ = 0;
  double cached_route_interval_m_ = 0.2;
  std::vector<ReferenceWaypoint> reference_waypoints_;
  HilVehicleState last_reference_state_{};
  uint32_t last_reference_index_{0};
  rclcpp::TimerBase::SharedPtr timer_resend_;

  // MAP_REQUEST server: a small UDP socket on local_port+1 that replies to
  // hil_orin's map requests with the cached GLOBAL_TRAJ.
  int map_req_fd_ = -1;
  int map_request_port_ = 5601;
  rclcpp::TimerBase::SharedPtr timer_map_req_;

  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_trajectory_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_full_route_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_gate_;
  rclcpp::Subscription<autoware_internal_planning_msgs::msg::VelocityLimit>::SharedPtr sub_velocity_limit_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HilGatewayNode>());
  rclcpp::shutdown();
  return 0;
}
