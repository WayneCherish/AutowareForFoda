#ifndef RTK_RVIZ_PLUGIN__RTK_NAV_PANEL_HPP_
#define RTK_RVIZ_PLUGIN__RTK_NAV_PANEL_HPP_

#include <memory>
#include <string>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/srv/change_operation_mode.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <QJsonObject>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

class QComboBox;
class QLabel;
class QPlainTextEdit;
class QProcess;
class QPushButton;
class QSpinBox;

namespace rtk_rviz_plugin
{

class RtkNavPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RtkNavPanel(QWidget * parent = nullptr);

  void onInitialize() override;

private:
  void toggle_pause();
  void set_start();
  void set_end();
  void start_nav();
  void reset_nav();
  void next_round();
  void apply_map();
  void update_map_combo(const QString & json);
  void select_map_by_file(const QString & file);
  void reset_view();
  void open_gate(const std::string & gate_id);
  void recover();
  void request_operation_mode(bool autonomous);
  void adjust_speed(double delta);
  void set_auto_speed();
  bool ensure_keyboard_speed_node();
  void publish_speed_mode(bool enabled);
  void publish_speed_target();
  void update_speed_label();
  void update_vehicle_label();
  void update_controls();
  void update_gate_button(QPushButton * button, const std::string & state);
  static std::string resolve_gate_state(
    const QJsonObject & gates, const char * gate_id, const std::string & previous);

  QPlainTextEdit * status_view_{nullptr};
  QLabel * vehicle_label_{nullptr};
  QPushButton * pause_button_{nullptr};
  QPushButton * start_button_{nullptr};
  QPushButton * reset_button_{nullptr};
  QPushButton * next_round_button_{nullptr};
  QPushButton * set_start_button_{nullptr};
  QPushButton * set_end_button_{nullptr};
  QPushButton * gate_left_button_{nullptr};
  QPushButton * gate_right_button_{nullptr};
  QSpinBox * start_index_spin_{nullptr};
  QSpinBox * end_index_spin_{nullptr};
  QComboBox * map_combo_{nullptr};
  QPushButton * apply_map_button_{nullptr};
  QPushButton * speed_down_button_{nullptr};
  QPushButton * speed_up_button_{nullptr};
  QPushButton * speed_auto_button_{nullptr};
  QLabel * speed_target_label_{nullptr};
  QPushButton * recover_button_{nullptr};
  QProcess * speed_node_process_{nullptr};

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_set_start_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_set_end_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_gate_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_load_map_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_speed_target_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_speed_enable_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr cli_pause_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli_start_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli_reset_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli_next_round_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr cli_autonomous_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr cli_stop_;
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr sub_op_mode_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_map_list_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr sub_velocity_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr sub_steering_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::GearReport>::SharedPtr sub_gear_;

  bool started_{false};
  bool paused_{false};
  bool goal_reached_{false};
  std::string left_gate_state_{"idle"};
  std::string right_gate_state_{"idle"};
  std::string map_file_{"demo_waypoints_debug.yaml"};
  double speed_{0.0};
  double steer_deg_{0.0};
  std::string gear_{"-"};
  double keyboard_target_speed_{3.0};
  bool keyboard_speed_enabled_{false};
  bool map_user_selection_{false};
  int op_mode_{0};
  bool recover_pending_{false};
};

}  // namespace rtk_rviz_plugin

#endif  // RTK_RVIZ_PLUGIN__RTK_NAV_PANEL_HPP_
