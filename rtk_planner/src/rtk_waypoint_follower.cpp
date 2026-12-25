// RTK waypoint 轨迹发布节点（阶段 4）
//
// 功能：地图加载 → 闭环进度跟踪 → 轨迹发布（含倒车）→ 控制层
//
// 交互接口：
//   /rtk_nav/set_pause  (std_srvs/SetBool)   暂停 / 继续
//   /rtk_nav/set_start  (std_msgs/Int32)     设起点 waypoint index
//   /rtk_nav/set_end    (std_msgs/Int32)     设终点 waypoint index
//   /rtk_nav/start      (std_srvs/Trigger)   开始导航（闭环跟踪，出车位）
//   /rtk_nav/reset      (std_srvs/Trigger)   重置进度
//   /gate/open          (std_msgs/String)    放行闸机（left / right）
//   /rtk_nav/status     (std_msgs/String)    1 Hz JSON 状态
//   /rtk_nav/goal_reached (std_msgs/Bool)    到达终点

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <vector>

#include <autoware_internal_planning_msgs/msg/velocity_limit.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_planning_msgs/msg/trajectory_point.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "rtk_map/map_loader.hpp"
#include "rtk_map/map_types.hpp"
#include "hil_core/trajectory_store.hpp"

namespace
{
using autoware_planning_msgs::msg::Trajectory;
using autoware_planning_msgs::msg::TrajectoryPoint;
using autoware_vehicle_msgs::msg::GearCommand;
using std_srvs::srv::SetBool;
using std_srvs::srv::Trigger;

constexpr double kMinTimingSpeed = 0.3;      // time_from_start 参考速度下限
constexpr double kGoalReachedDist = 1.0;     // 到达终点判定距离（m）
constexpr double kGoalReachedSpeed = 0.15;   // 到达终点判定速度（m/s）
constexpr double kTerminalDeceleration = 0.5; // 终点前减速（m/s²）
constexpr double kGateDeceleration = 0.8;     // 闸机前减速（m/s²）
constexpr double kReverseSpeedScale = 1.0;   // 倒车速度缩放（负值表示倒车）
constexpr size_t kProgressSearchForward = 20; // 前向搜索 4 m，避免近邻路段跳进度
constexpr double kNoExternalLimit = 1.0e9;    // 未收到外部限速时的哨兵值
constexpr size_t kGateHoldWindow = 20;        // 越过闸机零点后仍保持停车
constexpr double kDefaultGateSnapDistanceM = 15.0; // POI 与轨迹点的最大允许偏差（可被参数覆盖）
constexpr double kDefaultCurveALatMax = 1.0;  // 弯道侧向加速度上限（m/s²）
constexpr double kCurveALonAccel = 0.8;       // 弯道前后加/减速（m/s²），与 hil_core 一致

struct GateWaypoint
{
  size_t index{0};
  std::string gate_id;
};
// 状态 JSON 手写拼接，字符串字段需要转义
std::string json_escape(const std::string & value)
{
  std::string out;
  out.reserve(value.size() + 8);
  for (const char c : value) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out += c; break;
    }
  }
  return out;
}

}  // namespace

class RtkWaypointFollower : public rclcpp::Node
{
public:
  RtkWaypointFollower() : rclcpp::Node("rtk_waypoint_follower")
  {
    map_path_ = declare_parameter<std::string>("map_path", "");
    waypoint_interval_m_ = declare_parameter<double>("waypoint_interval_m", 0.20);
    const double rate_hz = declare_parameter<double>("publish_rate_hz", 10.0);
    trajectory_lookahead_m_ = declare_parameter<double>("trajectory_lookahead_m", 100.0);
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    gate_snap_distance_m_ = declare_parameter<double>("gate_snap_distance_m", kDefaultGateSnapDistanceM);
    curve_a_lat_max_ = declare_parameter<double>("curve_a_lat_max", kDefaultCurveALatMax);
    if (!(curve_a_lat_max_ > 0.0)) {
      throw std::runtime_error("curve_a_lat_max 必须大于 0");
    }

    if (map_path_.empty()) {
      throw std::runtime_error("参数 map_path 未设置（waypoint 地图 YAML 路径）");
    }
    if (!(rate_hz > 0.0)) {
      throw std::runtime_error("publish_rate_hz 必须大于 0");
    }
    if (!(trajectory_lookahead_m_ > 0.0)) {
      throw std::runtime_error("trajectory_lookahead_m 必须大于 0");
    }

    map_ = rtk_map::load_map(map_path_, waypoint_interval_m_);
    if (map_.waypoints.size() < 2) {
      throw std::runtime_error("地图 waypoint 数量不足（<2）");
    }

    end_index_ = map_.waypoints.size() - 1;
    build_waypoint_tables();

    pub_traj_ = create_publisher<Trajectory>("/planning/trajectory", rclcpp::QoS(10));
    pub_status_ = create_publisher<std_msgs::msg::String>("/rtk_nav/status", rclcpp::QoS(10));
    pub_goal_ = create_publisher<std_msgs::msg::Bool>("/rtk_nav/goal_reached", rclcpp::QoS(10));
    pub_index_ = create_publisher<std_msgs::msg::Int32>("/rtk_nav/current_index", rclcpp::QoS(10));
    pub_gear_ = create_publisher<GearCommand>(
      "/control/command/gear_cmd", rclcpp::QoS(1).transient_local());
    // 全路线与关键节点：瞬态本地，RViz 晚启动也能收到
    pub_route_ = create_publisher<nav_msgs::msg::Path>(
      "/rtk_nav/full_route", rclcpp::QoS(1).transient_local());
    pub_key_points_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/rtk_nav/key_points", rclcpp::QoS(1).transient_local());
    pub_map_list_ = create_publisher<std_msgs::msg::String>(
      "/rtk_nav/map_list", rclcpp::QoS(1).transient_local());
    pub_initial_pose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", rclcpp::QoS(10));

    srv_pause_ = create_service<SetBool>(
      "/rtk_nav/set_pause",
      [this](const std::shared_ptr<SetBool::Request> req,
             std::shared_ptr<SetBool::Response> res) {
        paused_ = req->data;
        RCLCPP_INFO(get_logger(), "set_pause: %s", paused_ ? "true" : "false");
        res->success = true;
        res->message = paused_ ? "paused" : "resumed";
      });

    srv_start_ = create_service<Trigger>(
      "/rtk_nav/start",
      [this](const std::shared_ptr<Trigger::Request>,
             std::shared_ptr<Trigger::Response> res) {
        if (goal_reached_) {
          res->success = false;
          res->message = "已到达终点，请先 reset";
          return;
        }
        // 出车位触发：将起点停车 POI 的速度恢复为 segment 限速
        if (!started_ && !map_.waypoints.empty()) {
          const auto & wp0 = map_.waypoints[start_index_];
          if (wp0.speed <= 0.0) {
            start_override_speed_ = 1.0;  // 起步速度 1 m/s
            RCLCPP_INFO(get_logger(), "start: 出车位触发，起点速度恢复为 1.0 m/s");
          }
        }
        started_ = true;
        paused_ = false;
        res->success = true;
        res->message = "导航开始";
        RCLCPP_INFO(get_logger(), "start: index=%zu -> end=%zu", start_index_, end_index_);
      });

    srv_reset_ = create_service<Trigger>(
      "/rtk_nav/reset",
      [this](const std::shared_ptr<Trigger::Request>,
             std::shared_ptr<Trigger::Response> res) {
        if (started_ && !paused_ && !goal_reached_) {
          res->success = false;
          res->message = "运行中，请先暂停再重置";
          return;
        }
        reset_navigation_state(false);
        publish_start_pose();
        publish_status();
        res->success = true;
        res->message = "已重置";
        RCLCPP_INFO(get_logger(), "reset");
      });

    srv_next_round_ = create_service<Trigger>(
      "/rtk_nav/next_round",
      [this](const std::shared_ptr<Trigger::Request>,
             std::shared_ptr<Trigger::Response> res) {
        if (started_ && !paused_ && !goal_reached_) {
          res->success = false;
          res->message = "运行中，请先暂停再开始下一轮";
          return;
        }
        reset_navigation_state(true);
        publish_start_pose();
        publish_status();
        res->success = true;
        res->message = "已回到地图起点并保持暂停，Start 后开始下一轮";
        RCLCPP_INFO(get_logger(), "next round: return to map start");
      });

    sub_start_ = create_subscription<std_msgs::msg::Int32>(
      "/rtk_nav/set_start", rclcpp::QoS(10),
      [this](const std_msgs::msg::Int32 & msg) {
        if (started_ && !paused_ && !goal_reached_) {
          RCLCPP_WARN(get_logger(), "set_start rejected: pause navigation first");
          return;
        }
        const int last = static_cast<int>(map_.waypoints.size()) - 1;
        start_index_ = static_cast<size_t>(std::clamp(msg.data, 0, last));
        current_index_ = start_index_;
        if (end_index_ < start_index_) {
          end_index_ = last;
        }
        goal_reached_ = false;
        publish_start_pose();
        publish_status();
        RCLCPP_INFO(
          get_logger(), "set_start: index=%zu s=%.2f m", start_index_,
          map_.waypoints[start_index_].s);
      });

    sub_end_ = create_subscription<std_msgs::msg::Int32>(
      "/rtk_nav/set_end", rclcpp::QoS(10),
      [this](const std_msgs::msg::Int32 & msg) {
        if (started_ && !paused_ && !goal_reached_) {
          RCLCPP_WARN(get_logger(), "set_end rejected: pause navigation first");
          return;
        }
        const int first = static_cast<int>(start_index_);
        const int last = static_cast<int>(map_.waypoints.size()) - 1;
        end_index_ = static_cast<size_t>(std::clamp(msg.data, first, last));
        goal_reached_ = false;
        RCLCPP_INFO(
          get_logger(), "set_end: index=%zu s=%.2f m", end_index_,
          map_.waypoints[end_index_].s);
      });

    sub_gate_ = create_subscription<std_msgs::msg::String>(
      "/gate/open", rclcpp::QoS(10),
      [this](const std_msgs::msg::String & msg) {
        if (msg.data != "left" && msg.data != "right") {
          RCLCPP_WARN(get_logger(), "unknown gate id: %s", msg.data.c_str());
          return;
        }
        opened_gates_.insert(msg.data);
        RCLCPP_INFO(get_logger(), "gate open: %s", msg.data.c_str());
      });

    sub_load_map_ = create_subscription<std_msgs::msg::String>(
      "/rtk_nav/load_map", rclcpp::QoS(10),
      [this](const std_msgs::msg::String & msg) {
        if (started_ && !paused_ && !goal_reached_) {
          RCLCPP_WARN(get_logger(), "load_map rejected: pause navigation first");
          return;
        }
        try {
          auto new_map = rtk_map::load_map(msg.data, waypoint_interval_m_);
          if (new_map.waypoints.size() < 2) {
            throw std::runtime_error("地图 waypoint 数量不足（<2）");
          }
          map_path_ = msg.data;
          map_ = std::move(new_map);
          build_waypoint_tables();
          reset_navigation_state(true);
          publish_full_route();
          publish_key_points();
          publish_map_list();
          publish_start_pose();
          publish_status();
          RCLCPP_INFO(
            get_logger(), "map loaded: %s, %zu waypoints, %.2f m", map_.name.c_str(),
            map_.waypoints.size(), map_.total_length);
        } catch (const std::exception & e) {
          RCLCPP_ERROR(get_logger(), "load_map failed: %s", e.what());
        }
      });

    // 订阅车辆位姿，闭环更新当前进度
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry & msg) {
        current_pose_ = msg.pose.pose;
        current_speed_ = msg.twist.twist.linear.x;
        has_pose_ = true;
        if (started_ && !paused_ && !goal_reached_) {
          update_progress();
        }
      });

    // 外部限速：键盘控速节点在 limit 模式发布该话题，RTK 直接消费并夹紧轨迹速度。
    sub_velocity_limit_ = create_subscription<autoware_internal_planning_msgs::msg::VelocityLimit>(
      "/planning/scenario_planning/max_velocity", rclcpp::QoS(1),
      [this](const autoware_internal_planning_msgs::msg::VelocityLimit & msg) {
        external_speed_limit_ = std::max(0.0, static_cast<double>(msg.max_velocity));
      });

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_traj_ = create_wall_timer(period, [this]() { publish_trajectory(); });
    timer_status_ = create_wall_timer(std::chrono::seconds(1), [this]() { publish_status(); });

    // 全路线只发布一次，由瞬态本地 QoS 缓存给后启动的 RViz
    publish_full_route();

    // 延迟 1.5 s 发布初始位姿，等 DDS 发现完成后再将仿真车辆放到轨迹起点
    timer_init_pose_ = create_wall_timer(
      std::chrono::milliseconds(5000),
      [this]() {
        publish_start_pose();
        timer_init_pose_->cancel();
      });
    publish_key_points();
    publish_map_list();

    RCLCPP_INFO(
      get_logger(), "rtk waypoint follower ready: %s, %zu waypoints, %.2f m, %.1f Hz",
      map_.name.c_str(), map_.waypoints.size(), map_.total_length, rate_hz);
  }

private:
  // 发布整条 waypoint 路线，供 RViz 在 fit-all 视图中参照分析
  void publish_full_route()
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = frame_id_;
    path.header.stamp = now();
    path.poses.reserve(map_.waypoints.size());
    for (const auto & wp : map_.waypoints) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = wp.x;
      pose.pose.position.y = wp.y;
      pose.pose.position.z = wp.z;
      pose.pose.orientation.z = std::sin(wp.yaw * 0.5);
      pose.pose.orientation.w = std::cos(wp.yaw * 0.5);
      path.poses.push_back(pose);
    }
    pub_route_->publish(path);
  }

  // 关键节点：停车位与闸机，用球体 + 文字标注
  void publish_key_points()
  {
    visualization_msgs::msg::MarkerArray array;

    // 标注尺寸随地图跨度缩放：全图视角下约 6~10 px，不会盖住路线
    double x_min = map_.waypoints.front().x, x_max = x_min;
    double y_min = map_.waypoints.front().y, y_max = y_min;
    for (const auto & wp : map_.waypoints) {
      x_min = std::min(x_min, wp.x); x_max = std::max(x_max, wp.x);
      y_min = std::min(y_min, wp.y); y_max = std::max(y_max, wp.y);
    }
    const double label_size = std::clamp(std::hypot(x_max - x_min, y_max - y_min) / 60.0, 8.0, 40.0);

    int id = 0;
    std::vector<rtk_map::Point2> label_xy;  // 已占用的文字位置，避免同坐标重叠
    for (const auto & poi : map_.pois) {
      std::string label;
      float r = 1.0f, g = 1.0f, b = 1.0f;
      if (poi.type == "parking") {
        label = (poi.id.find("start") != std::string::npos) ? "START" : "GOAL";
        r = 0.1f; g = 0.9f; b = 0.3f;
      } else if (poi.type == "gate_wait") {
        label = (poi.gate_id == "left") ? "GATE LEFT" : "GATE RIGHT";
        r = 1.0f; g = 0.55f; b = 0.1f;
      } else {
        continue;
      }
      // 起终点同坐标时，把后一个标签沿 y 方向错开
      double label_x = poi.xy.x;
      double label_y = poi.xy.y;
      for (const auto & used : label_xy) {
        if (std::hypot(label_x - used.x, label_y - used.y) < 50.0) {
          label_y += 80.0;
        }
      }
      label_xy.push_back({label_x, label_y});

      visualization_msgs::msg::Marker point;
      point.header.frame_id = frame_id_;
      point.header.stamp = now();
      point.ns = "rtk_key_points";
      point.id = id++;
      point.type = visualization_msgs::msg::Marker::SPHERE;
      point.action = visualization_msgs::msg::Marker::ADD;
      point.pose.position.x = poi.xy.x;
      point.pose.position.y = poi.xy.y;
      point.pose.position.z = 0.2 * label_size;
      point.pose.orientation.w = 1.0;
      point.scale.x = point.scale.y = point.scale.z = 0.3 * label_size;
      point.color.r = r; point.color.g = g; point.color.b = b; point.color.a = 1.0f;
      array.markers.push_back(point);

      visualization_msgs::msg::Marker text;
      text.header = point.header;
      text.ns = "rtk_key_labels";
      text.id = id++;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position.x = label_x;
      text.pose.position.y = label_y;
      text.pose.position.z = 0.6 * label_size;
      text.pose.orientation.w = 1.0;
      text.scale.z = label_size;
      text.color.r = r; text.color.g = g; text.color.b = b; text.color.a = 1.0f;
      text.text = label;
      array.markers.push_back(text);
    }
    pub_key_points_->publish(array);
  }

  // 扫描当前地图所在目录的所有 YAML，逐个尝试加载做可用性检测。
  // 结果以 JSON 发布，RViz 面板据此生成地图下拉框。
  void publish_map_list()
  {
    namespace fs = std::filesystem;

    const std::string dir = fs::path(map_path_).parent_path().string();
    std::vector<std::string> files;
    std::error_code ec;
    for (const auto & entry : fs::directory_iterator(dir, ec)) {
      if (ec) {
        break;
      }
      if (!entry.is_regular_file() || entry.path().extension() != ".yaml") {
        continue;
      }
      files.push_back(entry.path().string());
    }
    std::sort(files.begin(), files.end());

    std::ostringstream json;
    json << "{\"dir\":\"" << json_escape(dir) << "\",\"maps\":[";
    bool first = true;
    for (const auto & file : files) {
      bool valid = true;
      std::string error;
      std::string name;
      size_t waypoint_count = 0;
      double length = 0.0;
      double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
      double start_x = 0.0, start_y = 0.0;
      try {
        const auto candidate = rtk_map::load_map(file, waypoint_interval_m_);
        name = candidate.name;
        waypoint_count = candidate.waypoints.size();
        length = candidate.total_length;
        if (!candidate.waypoints.empty()) {
          start_x = min_x = max_x = candidate.waypoints.front().x;
          start_y = min_y = max_y = candidate.waypoints.front().y;
          for (const auto & wp : candidate.waypoints) {
            min_x = std::min(min_x, wp.x);
            max_x = std::max(max_x, wp.x);
            min_y = std::min(min_y, wp.y);
            max_y = std::max(max_y, wp.y);
          }
        }
      } catch (const std::exception & e) {
        valid = false;
        error = e.what();
      }

      if (!first) {
        json << ",";
      }
      first = false;
      json << "{\"file\":\"" << json_escape(fs::path(file).filename().string()) << "\""
           << ",\"path\":\"" << json_escape(file) << "\""
           << ",\"valid\":" << (valid ? "true" : "false");
      if (valid) {
        json << ",\"name\":\"" << json_escape(name) << "\""
             << ",\"waypoints\":" << waypoint_count
             << ",\"length\":" << length
             << ",\"bounds\":[" << min_x << "," << min_y << ","
             << max_x << "," << max_y << "]"
             << ",\"start_point\":[" << start_x << "," << start_y << "]";
      } else {
        json << ",\"error\":\"" << json_escape(error) << "\"";
      }
      json << "}";
    }
    json << "]}";

    std_msgs::msg::String msg;
    msg.data = json.str();
    pub_map_list_->publish(msg);
    RCLCPP_INFO(get_logger(), "map list published: %zu yaml files in %s", files.size(), dir.c_str());
  }

  void reset_navigation_state(bool paused)
  {
    start_index_ = 0;
    end_index_ = map_.waypoints.size() - 1;
    started_ = false;
    paused_ = paused;
    goal_reached_ = false;
    opened_gates_.clear();
    start_override_speed_ = 0.0;
    current_index_ = 0;
    gear_initialized_ = false;
    std_msgs::msg::Bool goal_msg;
    goal_msg.data = false;
    pub_goal_->publish(goal_msg);
  }

  // 下一轮/切图共用：将仿真车辆放回地图起点，轨迹保持停止，等待 Start。
  void publish_start_pose()
  {
    // Start 索引 may be changed for debugging before navigation starts. The
    // simulator pose must follow that selected trajectory point, not always the
    // first point in the map.
    const auto & wp = map_.waypoints[start_index_];
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.frame_id = frame_id_;
    pose.header.stamp = now();
    pose.pose.pose.position.x = wp.x;
    pose.pose.pose.position.y = wp.y;
    pose.pose.pose.position.z = wp.z;
    pose.pose.pose.orientation.z = std::sin(wp.yaw * 0.5);
    pose.pose.pose.orientation.w = std::cos(wp.yaw * 0.5);
    pose.pose.covariance[0] = 0.01;
    pose.pose.covariance[7] = 0.01;
    pose.pose.covariance[35] = 0.01;
    // 发布器随节点长期存在，此时 DDS 已完成发现；重复发送提高仿真复位可靠性。
    for (int i = 0; i < 3; ++i) {
      pub_initial_pose_->publish(pose);
    }
  }

  void build_waypoint_tables()
  {
    gate_waypoints_.clear();
    gate_index_speed_.clear();
    std::unordered_map<std::string, double> segment_speed;
    for (const auto & seg : map_.segments) {
      segment_speed[seg.id] = seg.speed_limit_mps;
    }

    base_speed_.resize(map_.waypoints.size(), 0.0);
    for (size_t i = 0; i < map_.waypoints.size(); ++i) {
      base_speed_[i] = (map_.waypoints[i].speed > 0.0) ? map_.waypoints[i].speed : 0.0;
    }
    apply_curve_speed_cap();

    for (const auto & poi : map_.pois) {
      if (poi.type != "gate_wait") {
        continue;
      }
      const std::string gate_id = poi.gate_id.empty() ? poi.id : poi.gate_id;
      bool found = false;
      for (size_t i = 0; i < map_.waypoints.size(); ++i) {
        if (!contains_poi(map_.waypoints[i].poi_ref, poi.id)) {
          continue;
        }

        const double dx = map_.waypoints[i].x - poi.xy.x;
        const double dy = map_.waypoints[i].y - poi.xy.y;
        const double snap_distance = std::hypot(dx, dy);
        if (snap_distance > gate_snap_distance_m_) {
          RCLCPP_WARN(
            get_logger(),
            "忽略无法可靠吸附的闸机 POI '%s' (id=%s): POI=(%.3f, %.3f), "
            "nearest_waypoint=%zu, waypoint=(%.3f, %.3f), distance=%.3f m",
            poi.id.c_str(), gate_id.c_str(), poi.xy.x, poi.xy.y, i,
            map_.waypoints[i].x, map_.waypoints[i].y, snap_distance);
          found = true;
          break;
        }

        gate_waypoints_.push_back(GateWaypoint{i, gate_id});
        gate_index_speed_[i] = segment_speed.count(map_.waypoints[i].segment_id)
                                 ? segment_speed[map_.waypoints[i].segment_id]
                                 : 1.0;
        found = true;
        break;
      }
      if (!found) {
        RCLCPP_WARN(
          get_logger(), "闸机 POI '%s' (id=%s) 未关联到任何 waypoint，已忽略",
          poi.id.c_str(), gate_id.c_str());
      }
    }
  }

  // 依据航向曲率计算逐点限速，直接复用 hil_core::apply_curve_speed_limit()，
  // 消除与下位机 hil_orin 之间的两份实现漂移。构建 hil_core::GlobalTrajectory
  // （复用地图已算好的 s/yaw/speed），调用共享函数后把结果写回 base_speed_。
  // cruise=0 表示不额外施加上限，仅做曲率限速，保持与旧内联实现一致的行为。
  void apply_curve_speed_cap()
  {
    const size_t n = map_.waypoints.size();
    if (n < 3) {
      return;
    }
    hil_core::GlobalTrajectory traj;
    traj.waypoints.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      const auto & wp = map_.waypoints[i];
      hil_core::Waypoint w;
      w.x = wp.x;
      w.y = wp.y;
      w.yaw = wp.yaw;
      w.speed = base_speed_[i];
      w.s = wp.s;
      traj.waypoints.push_back(w);
    }
    traj.total_length = map_.waypoints.back().s;

    hil_core::CurveSpeedParams params;
    params.a_lat_max = curve_a_lat_max_;
    params.a_lon_brake = kCurveALonAccel;
    params.a_lon_accel = kCurveALonAccel;

    const hil_core::GlobalTrajectory limited =
      hil_core::apply_curve_speed_limit(traj, /*cruise=*/0.0, params);

    double min_cap = limited.waypoints.empty() ? 0.0 : limited.waypoints[0].speed;
    size_t min_idx = 0;
    for (size_t i = 0; i < limited.waypoints.size(); ++i) {
      base_speed_[i] = limited.waypoints[i].speed;
      if (limited.waypoints[i].speed < min_cap) {
        min_cap = limited.waypoints[i].speed;
        min_idx = i;
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "curve speed cap applied (hil_core): a_lat_max=%.2f m/s^2, min cap=%.2f m/s at s=%.1f",
      curve_a_lat_max_, min_cap, map_.waypoints[min_idx].s);
  }

  static bool contains_poi(const std::string & poi_ref, const std::string & id)
  {
    if (poi_ref == id) {
      return true;
    }
    const std::string with_prefix = id + ",";
    const std::string with_suffix = "," + id;
    return poi_ref.find(with_prefix) == 0 || poi_ref.find(with_suffix) != std::string::npos ||
           poi_ref.find("," + id + ",") != std::string::npos;
  }

  // 闭环进度：根据当前位姿找最近 waypoint，更新 current_index_
  void update_progress()
  {
    if (!has_pose_) {
      return;
    }

    const double cx = current_pose_.position.x;
    const double cy = current_pose_.position.y;

    // 从 current_index_ 附近搜索（避免全局搜索开销）
    size_t search_begin = (current_index_ > 20) ? current_index_ - 20 : 0;
    size_t search_end = std::min(
      current_index_ + kProgressSearchForward, map_.waypoints.size() - 1);

    size_t best = current_index_;
    double best_d2 = std::numeric_limits<double>::max();
    for (size_t i = search_begin; i <= search_end; ++i) {
      const auto & wp = map_.waypoints[i];
      const double dx = wp.x - cx;
      const double dy = wp.y - cy;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }

    // 进度只前进不后退，且不超过终点（车辆可能因惯性越过终点位置）。
    if (best > current_index_) {
      current_index_ = std::min(best, end_index_);
    }

    // 到终点后停在精确终点，并继续发布零速终点，避免冻结在旧进度。
    const size_t goal_window = std::min<size_t>(5, end_index_);
    if (current_index_ >= end_index_ - goal_window) {
      const auto & end_wp = map_.waypoints[end_index_];
      const double dx = end_wp.x - cx;
      const double dy = end_wp.y - cy;
      const double dist = std::sqrt(dx * dx + dy * dy);
      // 纵向剩余距离用于处理弯道终点：欧氏距离可能在弯道内侧提前满足。
      const double remaining =
        std::max(0.0, end_wp.s - map_.waypoints[current_index_].s);
      const bool within_goal = dist < kGoalReachedDist || remaining < 0.5;
      const bool stopped_after_goal =
        current_index_ >= end_index_ && dist < 2.0 * kGoalReachedDist;
      if (
        (within_goal || stopped_after_goal) && std::abs(current_speed_) < kGoalReachedSpeed) {
        current_index_ = end_index_;
        goal_reached_ = true;
        std_msgs::msg::Bool goal_msg;
        goal_msg.data = true;
        pub_goal_->publish(goal_msg);
        RCLCPP_INFO(
          get_logger(), "goal reached! index=%zu dist=%.2f speed=%.2f", current_index_, dist,
          current_speed_);
      }
    }

    std_msgs::msg::Int32 idx_msg;
    idx_msg.data = static_cast<int>(current_index_);
    pub_index_->publish(idx_msg);
  }

  double speed_at(size_t index) const
  {
    if (paused_ || goal_reached_) {
      return 0.0;
    }

    // 出车位：第一个点使用恢复速度
    if (index == start_index_ && start_override_speed_ > 0.0) {
      return start_override_speed_;
    }

    for (const auto & gate : gate_waypoints_) {
      if (gate.index != index) {
        continue;
      }
      if (opened_gates_.count(gate.gate_id) == 0) {
        return 0.0;
      }
      return gate_index_speed_.at(index);
    }

    double v = base_speed_[index];

    // 倒车段：速度取负
    if (map_.waypoints[index].reverse) {
      v = -v * kReverseSpeedScale;
    }

    return v;
  }

  void publish_trajectory()
  {
    if (!started_) {
      // 未开始导航时不发布轨迹（避免控制器误跟踪）
      return;
    }

    Trajectory traj;
    traj.header.stamp = now();
    traj.header.frame_id = frame_id_;

    // 闭环：只发布当前位置后的有限前视窗口，避免整条闭环进入控制器优化。
    size_t begin = std::min(current_index_, end_index_);
    const size_t route_end = std::min(end_index_ + 1, map_.waypoints.size());
    const double lookahead_s = map_.waypoints[begin].s + trajectory_lookahead_m_;
    size_t end = begin + 1;
    while (end < route_end && map_.waypoints[end].s <= lookahead_s) {
      ++end;
    }
    // 控制层拒绝单点轨迹（会忽略并沿用上一帧指令，导致终点前滑行）。
    // 到达终点时向前补一个 waypoint，始终发布有效的零速制动轨迹。
    if (end - begin < 2 && end_index_ >= 1) {
      begin = end_index_ - 1;
      end = std::min(end_index_ + 1, map_.waypoints.size());
    }

    // 未放行的闸机：闸机及其后轨迹全部零速；即使零点被越过也继续保持。
    const GateWaypoint * closed_gate = nullptr;
    for (const auto & gate : gate_waypoints_) {
      if (
        gate.index < start_index_ || gate.index > end_index_ ||
        opened_gates_.count(gate.gate_id) != 0) {
        continue;
      }
      if (current_index_ <= gate.index + kGateHoldWindow) {
        closed_gate = &gate;
        break;
      }
    }

    // RTK launch 将原 shift_decider 与仿真器档位输入隔离，由路线方向直接决策。
    // 前进/倒车切换时先保持原档并制动，停稳后再换档，避免带速切换。
    const bool desired_reverse = map_.waypoints[begin].reverse;
    if (!gear_initialized_) {
      gear_reverse_ = desired_reverse;
      gear_initialized_ = true;
    }
    bool direction_change_pending = desired_reverse != gear_reverse_;
    if (direction_change_pending && std::abs(current_speed_) < 0.08) {
      gear_reverse_ = desired_reverse;
      direction_change_pending = false;
      RCLCPP_INFO(get_logger(), "gear changed: %s", gear_reverse_ ? "REVERSE" : "DRIVE");
    }
    GearCommand gear_msg;
    gear_msg.stamp = now();
    gear_msg.command = gear_reverse_ ? GearCommand::REVERSE : GearCommand::DRIVE;
    pub_gear_->publish(gear_msg);

    traj.points.reserve(end - begin);

    double t = 0.0;
    double prev_s = map_.waypoints[begin].s;
    for (size_t i = begin; i < end; ++i) {
      const auto & wp = map_.waypoints[i];
      double v = speed_at(i);

      // 提前降低终点速度；goal 只有在车辆低速进入终点范围后才置位。
      if (!goal_reached_ && v != 0.0) {
        const double remaining = std::max(0.0, map_.waypoints[end_index_].s - wp.s);
        const double approach_speed = std::sqrt(2.0 * kTerminalDeceleration * remaining);
        if (std::abs(v) > approach_speed) {
          v = std::copysign(approach_speed, v);
        }
      }

      if (closed_gate) {
        const size_t gate_index = closed_gate->index;
        if (current_index_ >= gate_index || i >= gate_index) {
          v = 0.0;
        } else if (v != 0.0) {
          const double remaining = std::max(0.0, map_.waypoints[gate_index].s - wp.s);
          const double approach_speed = std::sqrt(2.0 * kGateDeceleration * remaining);
          if (std::abs(v) > approach_speed) {
            v = std::copysign(approach_speed, v);
          }
        }
      }
      if (direction_change_pending) {
        v = 0.0;
      }
      // 外部限速（键盘控速）夹紧，倒车同样按绝对值限制。
      if (v != 0.0 && external_speed_limit_ < kNoExternalLimit) {
        v = std::copysign(std::min(std::abs(v), external_speed_limit_), v);
      }

      TrajectoryPoint point;
      point.pose.position.x = wp.x;
      point.pose.position.y = wp.y;
      point.pose.position.z = wp.z;

      // 倒车段：yaw 取反（车辆朝向与轨迹方向相反）
      double yaw = wp.yaw;
      if (wp.reverse) {
        yaw += M_PI;  // 倒车时车头朝后
      }
      point.pose.orientation.x = 0.0;
      point.pose.orientation.y = 0.0;
      point.pose.orientation.z = std::sin(yaw * 0.5);
      point.pose.orientation.w = std::cos(yaw * 0.5);

      point.longitudinal_velocity_mps = static_cast<float>(v);
      point.lateral_velocity_mps = 0.0F;
      point.acceleration_mps2 = 0.0F;

      const double ds = std::max(0.0, wp.s - prev_s);
      t += ds / std::max(std::abs(v), kMinTimingSpeed);
      prev_s = wp.s;
      point.time_from_start = rclcpp::Duration::from_seconds(t);

      traj.points.push_back(point);
    }

    pub_traj_->publish(traj);
  }

  void publish_status()
  {
    const auto & wp = map_.waypoints[current_index_];
    const auto slash = map_path_.find_last_of('/');
    const std::string map_file = (slash == std::string::npos) ? map_path_ : map_path_.substr(slash + 1);
    std::ostringstream json;
    json << "{\"map\":\"" << map_.name << "\",\"map_file\":\"" << map_file
         << "\",\"index\":" << current_index_ << ",\"s\":" << wp.s
         << ",\"start\":" << start_index_ << ",\"end\":" << end_index_
         << ",\"started\":" << (started_ ? "true" : "false")
         << ",\"paused\":" << (paused_ ? "true" : "false")
         << ",\"goal_reached\":" << (goal_reached_ ? "true" : "false")
         << ",\"segment\":\"" << wp.segment_id << "\",\"reverse\":" << (wp.reverse ? "true" : "false")
         << ",\"opened_gates\":[";
    bool first = true;
    for (const auto & gate : opened_gates_) {
      if (!first) {
        json << ",";
      }
      json << "\"" << gate << "\"";
      first = false;
    }
    json << "],\"gates\":{";
    for (size_t i = 0; i < gate_waypoints_.size(); ++i) {
      const auto & gate = gate_waypoints_[i];
      std::string state = "idle";
      if (opened_gates_.count(gate.gate_id) != 0) {
        state = "open";
      } else if (started_) {
        const double distance = map_.waypoints[gate.index].s - wp.s;
        // 闸机前 30 m 开始提示确认；越过零点后仍保持待确认，直到放行。
        if (distance <= 30.0 && distance >= -4.0) {
          state = "waiting";
        }
      }
      if (i != 0) {
        json << ",";
      }
      json << "\"" << gate.gate_id << "\":\"" << state << "\"";
    }
    json << "},\"gate_points\":{";
    for (size_t i = 0; i < gate_waypoints_.size(); ++i) {
      const auto & gate = gate_waypoints_[i];
      if (i != 0) {
        json << ",";
      }
      json << "\"" << gate.gate_id << "\":{\"index\":" << gate.index
           << ",\"s\":" << map_.waypoints[gate.index].s
           << ",\"side\":\"" << gate.gate_id << "\"}";
    }
    json << "}}";

    std_msgs::msg::String msg;
    msg.data = json.str();
    pub_status_->publish(msg);
  }

  std::string map_path_;
  std::string frame_id_{"map"};
  double waypoint_interval_m_{0.20};
  double trajectory_lookahead_m_{100.0};
  double gate_snap_distance_m_{kDefaultGateSnapDistanceM};
  rtk_map::MapData map_;

  std::vector<double> base_speed_;
  std::vector<GateWaypoint> gate_waypoints_;
  std::unordered_map<size_t, double> gate_index_speed_;

  size_t start_index_{0};
  size_t end_index_{0};
  size_t current_index_{0};
  bool started_{false};
  bool paused_{false};
  bool goal_reached_{false};
  double start_override_speed_{0.0};
  std::set<std::string> opened_gates_;

  geometry_msgs::msg::Pose current_pose_;
  double current_speed_{0.0};
  bool has_pose_{false};
  bool gear_initialized_{false};
  bool gear_reverse_{false};

  rclcpp::Publisher<Trajectory>::SharedPtr pub_traj_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_goal_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_index_;
  rclcpp::Publisher<GearCommand>::SharedPtr pub_gear_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_route_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_key_points_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_map_list_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_initial_pose_;
  rclcpp::Service<SetBool>::SharedPtr srv_pause_;
  rclcpp::Service<Trigger>::SharedPtr srv_start_;
  rclcpp::Service<Trigger>::SharedPtr srv_reset_;
  rclcpp::Service<Trigger>::SharedPtr srv_next_round_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_start_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_end_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_gate_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_load_map_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<autoware_internal_planning_msgs::msg::VelocityLimit>::SharedPtr
    sub_velocity_limit_;
  double external_speed_limit_{kNoExternalLimit};
  double curve_a_lat_max_{kDefaultCurveALatMax};
  rclcpp::TimerBase::SharedPtr timer_traj_;
  rclcpp::TimerBase::SharedPtr timer_status_;
  rclcpp::TimerBase::SharedPtr timer_init_pose_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<RtkWaypointFollower>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("rtk_waypoint_follower"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
