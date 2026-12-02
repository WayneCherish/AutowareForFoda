#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""键盘控速演示节点（Autoware 2.0 / universe）。

两种工作模式（参数 mode）：

  limit    发布 /planning/scenario_planning/max_velocity（官方外部限速接口）。
           转向、纵向仍由 Autoware 的轨迹跟随完成，改的只是规划速度上限。
           限制：只能在规划速度以内降速或恢复，不能超过规划速度。

  override 订阅轨迹跟随节点输出的 /control/trajectory_follower/control_cmd，
           把纵向速度换成键盘目标值、转向角原样透传，再发布到
           /keyboard/merged_control_cmd，由 vehicle_cmd_gate 接收。
           需要按教程把容器内 command_gate.launch.xml 的 input/control_cmd
           默认值改成 /keyboard/merged_control_cmd 后才生效，
           可以超过规划速度（例如规划 4 m/s，键盘给 6 m/s）。

按键（stdin 需要 TTY，直接 ros2 run 出来的终端即可）：
  w / ↑   加速一个步长（默认 0.5 m/s）
  s / ↓   减速一个步长
  空格     切换「键盘控速 / 自动」
  0        目标速度置 0（立刻停车）
  r        复位到 initial_speed 并回到键盘模式
  q        退出节点

没有 TTY 时（例如写在 launch 里后台跑），键盘线程会自动禁用，
可以用话题代替按键：
  ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 6.0}"
  ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
"""

import select
import sys
import threading

import rclpy
from rclpy.node import Node

from autoware_control_msgs.msg import Control
from autoware_internal_planning_msgs.msg import VelocityLimit
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32

try:  # termios/tty 只在 Linux 上存在
    import termios
    import tty
except ImportError:  # pragma: no cover
    termios = None
    tty = None


class KeyboardSpeedControl(Node):
    def __init__(self):
        super().__init__("keyboard_speed_control")

        self.mode = self.declare_parameter("mode", "limit").value
        self.speed_step = float(self.declare_parameter("speed_step", 0.5).value)
        self.min_speed = float(self.declare_parameter("min_speed", 0.0).value)
        self.max_speed = float(self.declare_parameter("max_speed", 10.0).value)
        self.auto_speed_limit = float(self.declare_parameter("auto_speed_limit", 20.0).value)
        self.initial_speed = float(self.declare_parameter("initial_speed", 3.0).value)
        self.keyboard_mode = bool(self.declare_parameter("start_in_keyboard_mode", True).value)
        self.enable_keyboard_stdin = bool(self.declare_parameter("enable_keyboard_stdin", True).value)

        if self.mode not in ("limit", "override"):
            raise ValueError("mode 只能是 limit 或 override，当前是: " + str(self.mode))

        self._lock = threading.Lock()
        self._target = self.initial_speed
        self._current_speed = 0.0
        self._quit = False

        # 除了键盘，也允许用话题控制，方便无界面测试和录制
        self.create_subscription(Float32, "/keyboard_speed/target_speed", self._on_target, 10)
        self.create_subscription(Bool, "/keyboard_speed/enable", self._on_enable, 10)

        if self.mode == "limit":
            self.pub_limit = self.create_publisher(
                VelocityLimit, "/planning/scenario_planning/max_velocity", 1
            )
            self.create_timer(0.1, self._publish_limit)  # 10 Hz 持续发布
        else:
            self.create_subscription(
                Odometry, "/localization/kinematic_state", self._on_odometry, 10
            )
            self.create_subscription(
                Control, "/control/trajectory_follower/control_cmd", self._on_control, 10
            )
            self.pub_control = self.create_publisher(
                Control, "/keyboard/merged_control_cmd", 1
            )

        self.create_timer(1.0, self._log_status)

        if self.enable_keyboard_stdin:
            threading.Thread(target=self._keyboard_loop, daemon=True).start()

        self.get_logger().info(
            "keyboard_speed_control 启动: mode=%s, 初始目标=%.1f m/s, 键盘模式=%s"
            % (self.mode, self._target, self.keyboard_mode)
        )

    # ---------- 话题回调 ----------
    def _on_target(self, msg: Float32):
        with self._lock:
            self._target = max(self.min_speed, min(self.max_speed, float(msg.data)))
            target = self._target
        self.get_logger().info("话题设置目标速度: %.1f m/s" % target)

    def _on_enable(self, msg: Bool):
        with self._lock:
            self.keyboard_mode = bool(msg.data)
            mode = self.keyboard_mode
        self.get_logger().info("话题切换键盘模式: %s" % mode)

    def _on_odometry(self, msg: Odometry):
        self._current_speed = float(msg.twist.twist.linear.x)

    # ---------- limit 模式 ----------
    def _publish_limit(self):
        with self._lock:
            target = self._target
            keyboard_mode = self.keyboard_mode

        msg = VelocityLimit()
        msg.stamp = self.get_clock().now().to_msg()
        # 自动模式下给一个大值，相当于取消外部限速，回到规划自己的速度
        msg.max_velocity = float(target if keyboard_mode else self.auto_speed_limit)
        msg.use_constraints = False
        msg.sender = "keyboard_demo"
        self.pub_limit.publish(msg)

    # ---------- override 模式 ----------
    def _on_control(self, msg: Control):
        with self._lock:
            target = self._target
            keyboard_mode = self.keyboard_mode

        if keyboard_mode:
            # 只改纵向速度，横向转向角、时间戳全部保留，所以轨迹跟随仍然是 Autoware 的
            msg.longitudinal.velocity = float(target)
            msg.longitudinal.acceleration = max(
                -1.0, min(1.0, 2.0 * (target - self._current_speed))
            )
            msg.longitudinal.is_defined_acceleration = True
            msg.longitudinal.is_defined_jerk = False
        self.pub_control.publish(msg)

    # ---------- 键盘 ----------
    def _keyboard_loop(self):
        if termios is None or not sys.stdin.isatty():
            self.get_logger().warning(
                "stdin 不是 TTY，键盘输入已禁用；请用 /keyboard_speed/target_speed 话题控速"
            )
            return

        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while rclpy.ok() and not self._quit:
                readable, _, _ = select.select([sys.stdin], [], [], 0.2)
                if not readable:
                    continue
                char = sys.stdin.read(1)
                if char == "\x1b":  # 方向键：ESC [ A/B
                    seq = sys.stdin.read(2)
                    char = "w" if seq == "[A" else ("s" if seq == "[B" else "")
                self._handle_key(char)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def _handle_key(self, char):
        with self._lock:
            if char in ("w", "W"):
                self._target = min(self.max_speed, self._target + self.speed_step)
            elif char in ("s", "S"):
                self._target = max(self.min_speed, self._target - self.speed_step)
            elif char == " ":
                self.keyboard_mode = not self.keyboard_mode
            elif char == "0":
                self._target = 0.0
            elif char == "r":
                self._target = self.initial_speed
                self.keyboard_mode = True
            elif char == "q":
                self._quit = True
                return
            else:
                return
            target = self._target
            keyboard_mode = self.keyboard_mode
        self.get_logger().info(
            "目标=%.1f m/s, 键盘模式=%s" % (target, keyboard_mode)
        )

    # ---------- 状态 ----------
    def _log_status(self):
        with self._lock:
            target = self._target
            keyboard_mode = self.keyboard_mode
        self.get_logger().debug(
            "target=%.2f current=%.2f keyboard_mode=%s"
            % (target, self._current_speed, keyboard_mode)
        )
        if self._quit:
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardSpeedControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
