// Copyright 2026 wayne
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// 键盘控速节点（C++ 版，Autoware Universe / Jazzy）。
//
// 两种工作模式（参数 mode）：
//   limit    发布 /planning/scenario_planning/max_velocity_candidates
//            （官方外部限速候选话题），由 external_velocity_limit_selector
//            聚合成最终的 /planning/scenario_planning/max_velocity。
//            零侵入，实车首推。
//   override 订阅 /control/trajectory_follower/control_cmd，仅改纵向速度，
//            横向原样透传，发布到 /keyboard/merged_control_cmd。
//            需要把 vehicle_cmd_gate 的输入重映射到 /keyboard/merged_control_cmd。
//
// 话题接口（仿真 / 实车完全一致，便于直接部署）：
//   订阅:
//     /keyboard_speed/target_speed  (std_msgs/Float32)  设置目标速度
//     /keyboard_speed/enable        (std_msgs/Bool)     切换键盘/自动
//     /localization/kinematic_state (nav_msgs/Odometry) override 模式取实际车速
//     /control/trajectory_follower/control_cmd          override 模式取跟随指令
//   发布:
//     /planning/scenario_planning/max_velocity_candidates  limit 模式
//     /keyboard/merged_control_cmd                      override 模式
//     /keyboard_speed/status        (std_msgs/String)   1Hz 状态遥测
//
// 按键（仅当 stdin 是 TTY，即 docker exec -it 启动时）：
//   w/↑ 加速  s/↓ 减速  空格 切换键盘/自动  0 立即停车  r 复位  q 退出
// 无 TTY（launch 后台跑）时键盘自动禁用，用上面的话题控速即可。

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "autoware_control_msgs/msg/control.hpp"
#include "autoware_internal_planning_msgs/msg/velocity_limit.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace
{
// 把速度夹到 [min, max] 区间
double clamp_speed(double v, double lo, double hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}
}  // namespace

class KeyboardSpeedController : public rclcpp::Node
{
public:
  KeyboardSpeedController()
  : Node("keyboard_speed_controller"), quit_(false)
  {
    // ---------- 参数 ----------
    mode_ = declare_parameter<std::string>("mode", "limit");
    speed_step_ = declare_parameter<double>("speed_step", 0.5);
    min_speed_ = declare_parameter<double>("min_speed", 0.0);
    max_speed_ = declare_parameter<double>("max_speed", 10.0);
    auto_speed_limit_ = declare_parameter<double>("auto_speed_limit", 20.0);
    initial_speed_ = declare_parameter<double>("initial_speed", 3.0);
    keyboard_mode_ = declare_parameter<bool>("start_in_keyboard_mode", true);
    enable_keyboard_stdin_ = declare_parameter<bool>("enable_keyboard_stdin", true);

    if (mode_ != "limit" && mode_ != "override") {
      throw std::invalid_argument("mode 只能是 limit 或 override，当前是: " + mode_);
    }

    target_speed_ = initial_speed_;

    // ---------- 通用话题：目标速度 / 使能 ----------
    sub_target_ = create_subscription<std_msgs::msg::Float32>(
      "/keyboard_speed/target_speed", 10,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {
        {
          std::lock_guard<std::mutex> lock(mtx_);
          target_speed_ = clamp_speed(static_cast<double>(msg->data), min_speed_, max_speed_);
        }
        RCLCPP_INFO(get_logger(), "话题设置目标速度: %.1f m/s", target_speed_);
      });

    sub_enable_ = create_subscription<std_msgs::msg::Bool>(
      "/keyboard_speed/enable", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        {
          std::lock_guard<std::mutex> lock(mtx_);
          keyboard_mode_ = msg->data;
        }
        RCLCPP_INFO(get_logger(), "话题切换键盘模式: %s", keyboard_mode_ ? "true" : "false");
      });

    // ---------- 模式相关 ----------
    if (mode_ == "limit") {
      // 官方外部限速接口：发布到 max_velocity_candidates，由
      // external_velocity_limit_selector 聚合后输出到 max_velocity。
      // selector 用 QoS{10}.transient_local() 订阅 candidates，
      // 我们必须也用 TRANSIENT_LOCAL 才能连通（VOLATILE 与之不兼容）。
      rclcpp::QoS limit_qos = rclcpp::QoS{10}.transient_local();
      pub_limit_ = create_publisher<autoware_internal_planning_msgs::msg::VelocityLimit>(
        "/planning/scenario_planning/max_velocity_candidates", limit_qos);
      timer_limit_ = create_wall_timer(100ms, std::bind(&KeyboardSpeedController::publishLimit, this));
    } else {
      // override：订阅轨迹跟随输出，只改纵向
      sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "/localization/kinematic_state", 10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mtx_);
          current_speed_ = msg->twist.twist.linear.x;
        });

      // control_cmd 是 reliable 发布的，订阅端也必须用 reliable 才能连上
      rclcpp::QoS ctrl_qos(1);
      ctrl_qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
      sub_control_ = create_subscription<autoware_control_msgs::msg::Control>(
        "/control/trajectory_follower/control_cmd", ctrl_qos,
        std::bind(&KeyboardSpeedController::onControl, this, std::placeholders::_1));
      pub_control_ = create_publisher<autoware_control_msgs::msg::Control>(
        "/keyboard/merged_control_cmd", ctrl_qos);
    }

    // ---------- 状态遥测（1 Hz），实车上可接录制/监控 ----------
    pub_status_ = create_publisher<std_msgs::msg::String>("/keyboard_speed/status", 10);
    timer_log_ = create_wall_timer(1s, std::bind(&KeyboardSpeedController::logStatus, this));

    // ---------- 键盘线程（有 TTY 才启用） ----------
    if (enable_keyboard_stdin_) {
      keyboard_thread_ = std::thread(&KeyboardSpeedController::keyboardLoop, this);
    }

    RCLCPP_INFO(
      get_logger(),
      "keyboard_speed_controller 启动: mode=%s, 初始目标=%.1f m/s, 键盘模式=%s",
      mode_.c_str(), target_speed_, keyboard_mode_ ? "true" : "false");
  }

  ~KeyboardSpeedController()
  {
    // 先通知线程退出，再 join，避免悬垂引用（detach 捕获 this 的反例见经验记录）
    quit_.store(true);
    if (keyboard_thread_.joinable()) {
      keyboard_thread_.join();
    }
  }

private:
  // ---------- limit 模式：10 Hz 发外部限速 ----------
  void publishLimit()
  {
    double target;
    bool kb_mode;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      target = target_speed_;
      kb_mode = keyboard_mode_;
    }
    autoware_internal_planning_msgs::msg::VelocityLimit msg;
    msg.stamp = now();
    // 自动模式给一个大值，等效于取消外部限速，回到规划自身速度
    msg.max_velocity = static_cast<float>(kb_mode ? target : auto_speed_limit_);
    msg.use_constraints = false;
    msg.sender = "keyboard_speed_controller";
    pub_limit_->publish(msg);
  }

  // ---------- override 模式：收到跟随指令就改纵向再转发 ----------
  void onControl(const autoware_control_msgs::msg::Control::SharedPtr msg)
  {
    double target, current;
    bool kb_mode;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      target = target_speed_;
      current = current_speed_;
      kb_mode = keyboard_mode_;
    }

    if (kb_mode) {
      // 只改纵向速度与加速度，横向（转向角）、时间戳全部保留 → 轨迹仍由 Autoware 跟随
      msg->longitudinal.velocity = static_cast<float>(target);
      const double accel = clamp_speed(2.0 * (target - current), -1.0, 1.0);
      msg->longitudinal.acceleration = static_cast<float>(accel);
      msg->longitudinal.is_defined_acceleration = true;
      msg->longitudinal.is_defined_jerk = false;
    }
    pub_control_->publish(*msg);
  }

  // ---------- 1 Hz 状态日志 + 遥测 ----------
  void logStatus()
  {
    double target, current;
    bool kb_mode;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      target = target_speed_;
      current = current_speed_;
      kb_mode = keyboard_mode_;
    }
    RCLCPP_INFO(
      get_logger(), "target=%.2f current=%.2f keyboard_mode=%s",
      target, current, kb_mode ? "true" : "false");

    std_msgs::msg::String status;
    status.data =
      "{\"mode\":\"" + mode_ + "\",\"target\":" + std::to_string(target) +
      ",\"current\":" + std::to_string(current) +
      ",\"keyboard_mode\":" + (kb_mode ? "true" : "false") + "}";
    pub_status_->publish(status);

    if (quit_.load()) {
      rclcpp::shutdown();
    }
  }

  // ---------- 键盘线程 ----------
  void keyboardLoop()
  {
    if (!isatty(STDIN_FILENO)) {
      RCLCPP_WARN(
        get_logger(),
        "stdin 不是 TTY，键盘输入已禁用；请用 /keyboard_speed/target_speed 话题控速");
      return;
    }

    const int fd = STDIN_FILENO;
    struct termios old_settings{};
    if (tcgetattr(fd, &old_settings) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr 失败，键盘禁用");
      return;
    }
    struct termios new_settings = old_settings;
    new_settings.c_lflag &= ~(ICANON | ECHO);  // cbreak：不缓冲、不回显
    new_settings.c_cc[VMIN] = 0;
    new_settings.c_cc[VTIME] = 0;
    tcsetattr(fd, TCSADRAIN, &new_settings);

    struct pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;

    while (rclcpp::ok() && !quit_.load()) {
      const int ret = poll(&pfd, 1, 200);  // 200 ms 超时，保证能及时响应退出
      if (ret <= 0) {
        continue;
      }
      char c = 0;
      if (read(fd, &c, 1) != 1) {
        continue;
      }
      if (c == 0x1b) {  // 方向键：ESC [ A / B
        char seq[2] = {0, 0};
        if (read(fd, seq, 2) == 2 && seq[0] == '[') {
          c = (seq[1] == 'A') ? 'w' : (seq[1] == 'B' ? 's' : 0);
        } else {
          c = 0;
        }
      }
      handleKey(c);
    }

    tcsetattr(fd, TCSADRAIN, &old_settings);  // 恢复终端
  }

  void handleKey(char c)
  {
    bool changed = true;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      switch (c) {
        case 'w':
        case 'W':
          target_speed_ = clamp_speed(target_speed_ + speed_step_, min_speed_, max_speed_);
          break;
        case 's':
        case 'S':
          target_speed_ = clamp_speed(target_speed_ - speed_step_, min_speed_, max_speed_);
          break;
        case ' ':
          keyboard_mode_ = !keyboard_mode_;
          break;
        case '0':
          target_speed_ = 0.0;
          break;
        case 'r':
          target_speed_ = initial_speed_;
          keyboard_mode_ = true;
          break;
        case 'q':
          quit_.store(true);
          break;
        default:
          changed = false;
          break;
      }
    }
    if (changed) {
      RCLCPP_INFO(
        get_logger(), "目标=%.1f m/s, 键盘模式=%s", target_speed_,
        keyboard_mode_ ? "true" : "false");
    }
  }

  // ----- 参数 -----
  std::string mode_;
  double speed_step_{0.5};
  double min_speed_{0.0};
  double max_speed_{10.0};
  double auto_speed_limit_{20.0};
  double initial_speed_{3.0};

  // ----- 共享状态（mtx_ 保护，quit_ 用 atomic 因为析构/线程都要读） -----
  std::mutex mtx_;
  double target_speed_{0.0};
  double current_speed_{0.0};
  bool keyboard_mode_{true};
  std::atomic<bool> quit_;

  // ----- 话题 -----
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_target_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr sub_control_;
  rclcpp::Publisher<autoware_internal_planning_msgs::msg::VelocityLimit>::SharedPtr pub_limit_;
  rclcpp::Publisher<autoware_control_msgs::msg::Control>::SharedPtr pub_control_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;

  rclcpp::TimerBase::SharedPtr timer_limit_;
  rclcpp::TimerBase::SharedPtr timer_log_;
  std::thread keyboard_thread_;
  bool enable_keyboard_stdin_{true};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<KeyboardSpeedController>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("keyboard_speed_controller"), "异常退出: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
