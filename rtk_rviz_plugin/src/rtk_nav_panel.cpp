#include "rtk_rviz_plugin/rtk_nav_panel.hpp"

#include <algorithm>

#include <QComboBox>
#include <QFileInfo>
#include <QFont>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QVariant>
#include <QVBoxLayout>
#include <QWidget>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <rviz_common/display_context.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>

#include <pluginlib/class_list_macros.hpp>

namespace
{
std::string gear_name(uint8_t report)
{
  switch (report) {
    case 0: return "-";
    case 1: return "N";
    case 2: return "D";
    case 20: return "R";
    case 22: return "P";
    default: return std::to_string(report);
  }
}
}  // namespace

namespace rtk_rviz_plugin
{

RtkNavPanel::RtkNavPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  // 面板固定使用英文，避免容器重建后缺少中文字体导致方框。
  auto * layout = new QVBoxLayout;

  // 状态用多行只读文本框，窄面板下自动换行，不再被截断
  status_view_ = new QPlainTextEdit;
  status_view_->setReadOnly(true);
  status_view_->setFixedHeight(96);
  status_view_->setLineWrapMode(QPlainTextEdit::WidgetWidth);
  status_view_->setPlainText("RTK waypoint navigation: waiting for status...");
  QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  mono.setPointSize(8);
  status_view_->setFont(mono);
  layout->addWidget(status_view_);

  // 车辆运动状态：车速 / 前轮转角 / 档位
  vehicle_label_ = new QLabel("speed -- m/s   steer -- deg   gear -");
  vehicle_label_->setFont(mono);
  layout->addWidget(vehicle_label_);

  // 键盘控速：不依赖终端，直接走 keyboard_speed_control 的话题接口
  auto * speed_row = new QWidget;
  auto * speed_layout = new QHBoxLayout(speed_row);
  speed_layout->setContentsMargins(0, 0, 0, 0);
  speed_layout->addWidget(new QLabel("Speed limit:"));
  speed_down_button_ = new QPushButton("-");
  speed_down_button_->setFixedWidth(32);
  speed_layout->addWidget(speed_down_button_);
  speed_target_label_ = new QLabel("auto");
  speed_target_label_->setMinimumWidth(64);
  speed_target_label_->setAlignment(Qt::AlignCenter);
  speed_layout->addWidget(speed_target_label_);
  speed_up_button_ = new QPushButton("+");
  speed_up_button_->setFixedWidth(32);
  speed_layout->addWidget(speed_up_button_);
  speed_auto_button_ = new QPushButton("Auto");
  speed_layout->addWidget(speed_auto_button_);
  layout->addWidget(speed_row);
  connect(speed_down_button_, &QPushButton::clicked, this, [this]() { adjust_speed(-0.5); });
  connect(speed_up_button_, &QPushButton::clicked, this, [this]() { adjust_speed(0.5); });
  connect(speed_auto_button_, &QPushButton::clicked, this, &RtkNavPanel::set_auto_speed);

  // 开始/重置按钮
  auto * nav_row = new QWidget;
  auto * nav_layout = new QHBoxLayout(nav_row);
  nav_layout->setContentsMargins(0, 0, 0, 0);
  start_button_ = new QPushButton("Start navigation");
  reset_button_ = new QPushButton("Reset");
  nav_layout->addWidget(start_button_);
  nav_layout->addWidget(reset_button_);
  layout->addWidget(nav_row);
  connect(start_button_, &QPushButton::clicked, this, &RtkNavPanel::start_nav);
  connect(reset_button_, &QPushButton::clicked, this, &RtkNavPanel::reset_nav);

  // 暂停与下一轮；下一轮会把车辆放回地图起点，并保持暂停等待 Start。
  auto * pause_row = new QWidget;
  auto * pause_layout = new QHBoxLayout(pause_row);
  pause_layout->setContentsMargins(0, 0, 0, 0);
  pause_button_ = new QPushButton("Pause");
  next_round_button_ = new QPushButton("Next round");
  pause_layout->addWidget(pause_button_);
  pause_layout->addWidget(next_round_button_);
  layout->addWidget(pause_row);
  connect(pause_button_, &QPushButton::clicked, this, &RtkNavPanel::toggle_pause);
  connect(next_round_button_, &QPushButton::clicked, this, &RtkNavPanel::next_round);

  // 起点/终点设置
  auto * range_row = new QWidget;
  auto * range_layout = new QHBoxLayout(range_row);
  range_layout->setContentsMargins(0, 0, 0, 0);
  range_layout->addWidget(new QLabel("Start:"));
  start_index_spin_ = new QSpinBox;
  start_index_spin_->setRange(0, 1000000);
  range_layout->addWidget(start_index_spin_);
  set_start_button_ = new QPushButton("Set");
  range_layout->addWidget(set_start_button_);
  connect(set_start_button_, &QPushButton::clicked, this, &RtkNavPanel::set_start);

  range_layout->addWidget(new QLabel("End:"));
  end_index_spin_ = new QSpinBox;
  end_index_spin_->setRange(0, 1000000);
  end_index_spin_->setValue(1000000);  // 默认到地图末尾
  range_layout->addWidget(end_index_spin_);
  set_end_button_ = new QPushButton("Set");
  range_layout->addWidget(set_end_button_);
  connect(set_end_button_, &QPushButton::clicked, this, &RtkNavPanel::set_end);
  layout->addWidget(range_row);

  // 运行时地图切换：暂停/本轮结束后可用，应用后自动回到新地图起点。
  auto * map_row = new QWidget;
  auto * map_layout = new QHBoxLayout(map_row);
  map_layout->setContentsMargins(0, 0, 0, 0);
  map_layout->addWidget(new QLabel("Map:"));
  map_combo_ = new QComboBox;
  map_combo_->setMinimumContentsLength(20);
  // 实际列表由 /rtk_nav/map_list 填充：follower 扫描地图目录并对每个 YAML 做可用性检测。
  map_combo_->addItem("waiting for map list...", QString());
  // activated 只在用户操作时触发；此后不再被 1 Hz 状态刷新拉回当前地图。
  connect(
    map_combo_, QOverload<int>::of(&QComboBox::activated), this,
    [this](int) { map_user_selection_ = true; });
  map_layout->addWidget(map_combo_);
  apply_map_button_ = new QPushButton("Apply map");
  map_layout->addWidget(apply_map_button_);
  layout->addWidget(map_row);
  connect(apply_map_button_, &QPushButton::clicked, this, &RtkNavPanel::apply_map);

  // 恢复正向全路线视图；同时修复滚轮缩放导致 Scale 变负后的画面/文字倒置。
  auto * reset_view_button = new QPushButton("Fit route / reset view");
  layout->addWidget(reset_view_button);
  connect(reset_view_button, &QPushButton::clicked, this, &RtkNavPanel::reset_view);

  // 任意状态一键恢复：先切 STOP 并暂停，再把车辆放回当前地图起点。
  recover_button_ = new QPushButton("Recover to start");
  layout->addWidget(recover_button_);
  connect(recover_button_, &QPushButton::clicked, this, &RtkNavPanel::recover);

  // 闸机按钮
  auto * gate_row = new QWidget;
  auto * gate_layout = new QHBoxLayout(gate_row);
  gate_layout->setContentsMargins(0, 0, 0, 0);
  gate_left_button_ = new QPushButton("Open left gate");
  gate_right_button_ = new QPushButton("Open right gate");
  gate_layout->addWidget(gate_left_button_);
  gate_layout->addWidget(gate_right_button_);
  layout->addWidget(gate_row);
  connect(gate_left_button_, &QPushButton::clicked, this, [this]() { open_gate("left"); });
  connect(gate_right_button_, &QPushButton::clicked, this, [this]() { open_gate("right"); });
  update_gate_button(gate_left_button_, "idle");
  update_gate_button(gate_right_button_, "idle");

  setLayout(layout);
}

void RtkNavPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

  pub_set_start_ = node_->create_publisher<std_msgs::msg::Int32>("/rtk_nav/set_start", 10);
  pub_set_end_ = node_->create_publisher<std_msgs::msg::Int32>("/rtk_nav/set_end", 10);
  pub_gate_ = node_->create_publisher<std_msgs::msg::String>("/gate/open", 10);
  pub_load_map_ = node_->create_publisher<std_msgs::msg::String>("/rtk_nav/load_map", 10);
  pub_speed_target_ = node_->create_publisher<std_msgs::msg::Float32>(
    "/keyboard_speed/target_speed", 10);
  pub_speed_enable_ = node_->create_publisher<std_msgs::msg::Bool>(
    "/keyboard_speed/enable", 10);
  cli_pause_ = node_->create_client<std_srvs::srv::SetBool>("/rtk_nav/set_pause");
  cli_start_ = node_->create_client<std_srvs::srv::Trigger>("/rtk_nav/start");
  cli_reset_ = node_->create_client<std_srvs::srv::Trigger>("/rtk_nav/reset");
  cli_next_round_ = node_->create_client<std_srvs::srv::Trigger>("/rtk_nav/next_round");
  cli_autonomous_ =
    node_->create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
    "/api/operation_mode/change_to_autonomous");
  cli_stop_ = node_->create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
    "/api/operation_mode/change_to_stop");
  sub_op_mode_ = node_->create_subscription<autoware_adapi_v1_msgs::msg::OperationModeState>(
    "/api/operation_mode/state", 10,
    [this](const autoware_adapi_v1_msgs::msg::OperationModeState & msg) {
      const int mode = msg.mode;
      QMetaObject::invokeMethod(
        this, [this, mode]() { op_mode_ = mode; update_vehicle_label(); }, Qt::QueuedConnection);
    });
  // 地图列表：follower 扫描地图目录并逐个校验，Transient Local 保证晚启动也能收到
  sub_map_list_ = node_->create_subscription<std_msgs::msg::String>(
    "/rtk_nav/map_list", rclcpp::QoS(1).transient_local(),
    [this](const std_msgs::msg::String & msg) {
      const QString text = QString::fromStdString(msg.data);
      QMetaObject::invokeMethod(
        this, [this, text]() { update_map_combo(text); }, Qt::QueuedConnection);
    });
  sub_status_ = node_->create_subscription<std_msgs::msg::String>(
    "/rtk_nav/status", 10, [this](const std_msgs::msg::String & msg) {
      const QString text = QString::fromStdString(msg.data);
      QMetaObject::invokeMethod(
        this, [this, text]() {
          status_view_->setPlainText(text);
          const auto doc = QJsonDocument::fromJson(text.toUtf8());
          if (!doc.isObject()) {
            return;
          }
          const auto status = doc.object();
          started_ = status.value("started").toBool(false);
          paused_ = status.value("paused").toBool(false);
          goal_reached_ = status.value("goal_reached").toBool(false);
          const auto gates = status.value("gates").toObject();
          // follower 用 POI 的 gate_id 作为 key；同时兼容旧的 left/right 别名。
          left_gate_state_ = resolve_gate_state(gates, "left", left_gate_state_);
          right_gate_state_ = resolve_gate_state(gates, "right", right_gate_state_);
          const QString map_file = status.value("map_file").toString();
          if (!map_file.isEmpty()) {
            map_file_ = map_file.toStdString();
            // 用户正在挑选时不要抢回当前地图，否则来不及点 Apply 就被重置。
            if (!map_user_selection_) {
              select_map_by_file(map_file);
            }
          }
          update_controls();
          update_gate_button(gate_left_button_, left_gate_state_);
          update_gate_button(gate_right_button_, right_gate_state_);
        }, Qt::QueuedConnection);
    });

  // 车辆状态：车速 / 转角 / 档位（best effort 兼容不同发布端 QoS）
  const auto vehicle_qos = rclcpp::QoS(10).best_effort();
  sub_velocity_ = node_->create_subscription<autoware_vehicle_msgs::msg::VelocityReport>(
    "/vehicle/status/velocity_status", vehicle_qos,
    [this](const autoware_vehicle_msgs::msg::VelocityReport & msg) {
      const double v = msg.longitudinal_velocity;
      QMetaObject::invokeMethod(
        this, [this, v]() { speed_ = v; update_vehicle_label(); }, Qt::QueuedConnection);
    });
  sub_steering_ = node_->create_subscription<autoware_vehicle_msgs::msg::SteeringReport>(
    "/vehicle/status/steering_status", vehicle_qos,
    [this](const autoware_vehicle_msgs::msg::SteeringReport & msg) {
      const double deg = msg.steering_tire_angle * 180.0 / 3.141592653589793;
      QMetaObject::invokeMethod(
        this, [this, deg]() { steer_deg_ = deg; update_vehicle_label(); }, Qt::QueuedConnection);
    });
  sub_gear_ = node_->create_subscription<autoware_vehicle_msgs::msg::GearReport>(
    "/vehicle/status/gear_status", vehicle_qos,
    [this](const autoware_vehicle_msgs::msg::GearReport & msg) {
      const std::string gear = gear_name(msg.report);
      QMetaObject::invokeMethod(
        this, [this, gear]() { gear_ = gear; update_vehicle_label(); }, Qt::QueuedConnection);
    });

  RCLCPP_INFO(node_->get_logger(), "RTK nav panel initialized");
}

void RtkNavPanel::update_vehicle_label()
{
  const char * mode = "UNKNOWN";
  switch (op_mode_) {
    case 1: mode = "STOP"; break;
    case 2: mode = "AUTO"; break;
    case 3: mode = "LOCAL"; break;
    case 4: mode = "REMOTE"; break;
    default: break;
  }
  vehicle_label_->setText(
    QString("speed %1 m/s   steer %2 deg   gear %3   mode %4")
      .arg(speed_, 0, 'f', 2)
      .arg(steer_deg_, 0, 'f', 1)
      .arg(QString::fromStdString(gear_))
      .arg(mode));
}

void RtkNavPanel::update_controls()
{
  const bool running = started_ && !paused_ && !goal_reached_;
  start_button_->setEnabled(!running && !goal_reached_);
  reset_button_->setEnabled(!running);
  next_round_button_->setEnabled(!running);
  pause_button_->setEnabled(started_ && !goal_reached_);
  pause_button_->setText(paused_ ? "Resume" : "Pause");

  // Index selection is diagnostic input and remains usable when stopped or
  // paused. The follower independently rejects changes during active driving.
  // Reset/next-round/map switching remain restricted to non-running states.
  start_index_spin_->setEnabled(true);
  end_index_spin_->setEnabled(true);
  set_start_button_->setEnabled(true);
  set_end_button_->setEnabled(true);
  const bool has_map_selection = !map_combo_->currentData().toString().isEmpty();
  map_combo_->setEnabled(!running && has_map_selection);
  apply_map_button_->setEnabled(!running && has_map_selection);
}

void RtkNavPanel::update_gate_button(QPushButton * button, const std::string & state)
{
  if (state == "confirming") {
    button->setEnabled(false);
    button->setStyleSheet(
      "background-color: #f57c00; color: white; font-weight: bold;");
  } else if (state == "waiting") {
    button->setEnabled(true);
    button->setStyleSheet(
      "background-color: #d32f2f; color: white; font-weight: bold;");
  } else if (state == "open") {
    button->setEnabled(false);
    button->setStyleSheet(
      "background-color: #2e7d32; color: white; font-weight: bold;");
  } else {
    button->setEnabled(false);
    button->setStyleSheet("");
  }
}

// follower 以 POI 的 gate_id 为 key 发布状态；按钮 id 是 left/right。
// 优先用按钮 id 查询，找不到时回退到保留的上一个非 idle 状态，避免闪回 idle。
std::string RtkNavPanel::resolve_gate_state(
  const QJsonObject & gates, const char * gate_id, const std::string & previous)
{
  const QString state = gates.value(QString::fromLatin1(gate_id)).toString();
  if (!state.isEmpty()) {
    return state.toStdString();
  }
  // follower 可能用 POI id（如 gate_left_in）做 key；遍历 gates 找包含按钮 id 的项。
  for (auto it = gates.begin(); it != gates.end(); ++it) {
    const QString key = it.key();
    if (key.contains(QString::fromLatin1(gate_id))) {
      return it.value().toString().toStdString();
    }
  }
  // 都没找到：如果上一个状态不是 idle，保留它（避免状态刷新间隙闪回）。
  return previous == "idle" ? "idle" : previous;
}

void RtkNavPanel::toggle_pause()
{
  if (!cli_pause_ || !cli_pause_->service_is_ready()) {
    status_view_->setPlainText("set_pause service is not ready");
    return;
  }
  paused_ = !paused_;
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = paused_;
  cli_pause_->async_send_request(request);
  pause_button_->setText(paused_ ? "Resume" : "Pause");
}

void RtkNavPanel::set_start()
{
  if (!pub_set_start_) {
    return;
  }
  std_msgs::msg::Int32 msg;
  msg.data = start_index_spin_->value();
  pub_set_start_->publish(msg);
}

void RtkNavPanel::set_end()
{
  if (!pub_set_end_) {
    return;
  }
  std_msgs::msg::Int32 msg;
  msg.data = end_index_spin_->value();
  pub_set_end_->publish(msg);
}

void RtkNavPanel::start_nav()
{
  if (!cli_start_ || !cli_start_->service_is_ready()) {
    status_view_->setPlainText("start service is not ready");
    return;
  }
  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  cli_start_->async_send_request(request);
  pause_button_->setText("Pause");
  paused_ = false;
  recover_pending_ = false;
  // 若当前处于 STOP，仅 Start 不会让车辆运动；等轨迹发布后再请求 AUTONOMOUS。
  // 首次可能因轨迹/诊断尚未就绪失败，因此补一次重试。
  QTimer::singleShot(400, this, [this]() { request_operation_mode(true); });
  QTimer::singleShot(1500, this, [this]() {
    if (op_mode_ != 2 && started_) {
      request_operation_mode(true);
    }
  });
}

void RtkNavPanel::reset_nav()
{
  if (!cli_reset_ || !cli_reset_->service_is_ready()) {
    status_view_->setPlainText("reset service is not ready");
    return;
  }
  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  cli_reset_->async_send_request(request);
  pause_button_->setText("Pause");
  paused_ = false;
}

void RtkNavPanel::next_round()
{
  if (!cli_next_round_ || !cli_next_round_->service_is_ready()) {
    status_view_->setPlainText("next_round service is not ready");
    return;
  }
  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  cli_next_round_->async_send_request(request);
}

void RtkNavPanel::update_map_combo(const QString & json)
{
  const auto doc = QJsonDocument::fromJson(json.toUtf8());
  if (!doc.isObject()) {
    return;
  }
  const auto maps = doc.object().value("maps").toArray();
  if (maps.isEmpty()) {
    return;
  }

  const QString previous = map_combo_->currentData().toString();
  map_combo_->clear();
  for (const auto & value : maps) {
    const auto entry = value.toObject();
    // 只把通过加载校验的地图放进下拉框；失败项保留在 /rtk_nav/map_list 里供排查。
    if (!entry.value("valid").toBool(false)) {
      continue;
    }
    const QString path = entry.value("path").toString();
    if (path.isEmpty()) {
      continue;
    }
    const QString file = entry.value("file").toString();
    const QString name = entry.value("name").toString();
    const int waypoints = entry.value("waypoints").toInt();
    const double length = entry.value("length").toDouble();
    const auto bounds = entry.value("bounds").toArray();
    map_combo_->addItem(file, path);
    map_combo_->setItemData(
      map_combo_->count() - 1,
      QString("%1\n%2 waypoints, %3 m").arg(name).arg(waypoints).arg(length, 0, 'f', 2),
      Qt::ToolTipRole);
    const auto start = entry.value("start_point").toArray();
    if (bounds.size() == 4) {
      QVariantList box;
      for (const auto & value : bounds) {
        box << value.toDouble();
      }
      map_combo_->setItemData(map_combo_->count() - 1, box, Qt::UserRole + 1);
    }
    if (start.size() == 2) {
      QVariantList point;
      point << start.at(0).toDouble() << start.at(1).toDouble();
      map_combo_->setItemData(map_combo_->count() - 1, point, Qt::UserRole + 2);
    }
  }
  if (map_combo_->count() == 0) {
    map_combo_->addItem("no valid map found", QString());
  }
  if (map_user_selection_ && !previous.isEmpty()) {
    // 列表刷新（切图成功会重发）时保留用户当前选择。
    const int index = map_combo_->findData(previous);
    if (index >= 0) {
      map_combo_->setCurrentIndex(index);
    }
  } else {
    select_map_by_file(QString::fromStdString(map_file_));
  }
  update_controls();
}

void RtkNavPanel::select_map_by_file(const QString & file)
{
  for (int i = 0; i < map_combo_->count(); ++i) {
    const QString path = map_combo_->itemData(i).toString();
    if (!path.isEmpty() && QFileInfo(path).fileName() == file) {
      map_combo_->setCurrentIndex(i);
      return;
    }
  }
}

void RtkNavPanel::apply_map()
{
  if (!pub_load_map_ || !map_combo_) {
    return;
  }
  const QString path = map_combo_->currentData().toString();
  if (path.isEmpty()) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = path.toStdString();
  pub_load_map_->publish(msg);
  map_user_selection_ = true;
  // 3 s 后无论成功失败都回到实际地图：成功即选中项，失败则退回旧地图。
  QTimer::singleShot(3000, this, [this]() {
    map_user_selection_ = false;
    select_map_by_file(QString::fromStdString(map_file_));
    update_controls();
  });
  // 等状态刷新后再自动 fit，避免仍按旧地图参数恢复视图。
  QTimer::singleShot(1200, this, [this]() { reset_view(); });
}

void RtkNavPanel::reset_view()
{
  auto * view_manager = getDisplayContext()->getViewManager();
  auto * view = view_manager ? view_manager->getCurrent() : nullptr;
  if (!view) {
    return;
  }
  float scale = 0.22F;
  float center_x = 0.0F;
  float center_y = 0.0F;
  const QVariantList current_data = map_combo_->itemData(map_combo_->currentIndex()).toList();
  const QVariantList start_point =
    map_combo_->itemData(map_combo_->currentIndex(), Qt::UserRole + 2).toList();
  if (start_point.size() == 2) {
    center_x = static_cast<float>(start_point.at(0).toDouble());
    center_y = static_cast<float>(start_point.at(1).toDouble());
  } else if (!current_data.isEmpty()) {
    center_x = static_cast<float>(current_data.at(0).toDouble());
    center_y = static_cast<float>(current_data.at(1).toDouble());
  }

  // 中心使用轨迹起点，缩放仍按当前地图包围盒计算，保证任意新增地图都能一屏显示。
  const QVariantList box = map_combo_->itemData(map_combo_->currentIndex(), Qt::UserRole + 1).toList();
  if (box.size() == 4) {
    const double min_x = box.at(0).toDouble();
    const double min_y = box.at(1).toDouble();
    const double max_x = box.at(2).toDouble();
    const double max_y = box.at(3).toDouble();
    const double span = std::max(max_x - min_x, max_y - min_y);
    if (span > 1.0) {
      // 以实测地图标定：调试图跨度约 668 m 时 Scale 0.8，对应约 530 px。
      scale = static_cast<float>(std::clamp(534.0 / span, 0.05, 2.0));
    }
  }

  view->subProp("Scale")->setValue(scale);
  view->subProp("Angle")->setValue(0.0F);
  view->subProp("X")->setValue(center_x);
  view->subProp("Y")->setValue(center_y);
}

void RtkNavPanel::request_operation_mode(bool autonomous)
{
  auto & client = autonomous ? cli_autonomous_ : cli_stop_;
  if (!client || !client->service_is_ready()) {
    return;
  }
  auto request =
    std::make_shared<autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>();
  client->async_send_request(request);
}

void RtkNavPanel::recover()
{
  // 任意状态可用的兜底：先暂停并切 STOP，等待制动后再清状态、回到地图起点。
  if (cli_pause_ && cli_pause_->service_is_ready()) {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = true;
    cli_pause_->async_send_request(request);
  }
  paused_ = true;
  pause_button_->setText("Resume");
  recover_pending_ = true;
  request_operation_mode(false);

  QTimer::singleShot(500, this, [this]() {
    start_index_spin_->setValue(0);
    end_index_spin_->setValue(1000000);
    next_round();
  });
  // 若第一次因尚未停稳被拒绝，再补一次；用户一旦点 Start 就不再重复回起点。
  QTimer::singleShot(1800, this, [this]() {
    if (recover_pending_) {
      next_round();
    }
  });
}

void RtkNavPanel::adjust_speed(double delta)
{
  // 第一次点按钮时后台拉起键盘节点；节点已在运行（含外部启动）则直接复用。
  const bool spawning = ensure_keyboard_speed_node();
  keyboard_target_speed_ = std::clamp(keyboard_target_speed_ + delta, 0.0, 10.0);
  publish_speed_target();
  keyboard_speed_enabled_ = true;
  publish_speed_mode(true);
  update_speed_label();

  if (spawning) {
    // 节点启动和 DDS 发现需要约 1 s，补发一次目标速度，避免首次点击丢消息。
    QTimer::singleShot(1800, this, [this]() {
      if (!keyboard_speed_enabled_) {
        return;
      }
      publish_speed_target();
      publish_speed_mode(true);
    });
  }
}

void RtkNavPanel::set_auto_speed()
{
  keyboard_speed_enabled_ = false;
  publish_speed_mode(false);
  update_speed_label();
}

bool RtkNavPanel::ensure_keyboard_speed_node()
{
  if (speed_node_process_ && speed_node_process_->state() != QProcess::NotRunning) {
    return false;
  }
  if (!speed_node_process_) {
    speed_node_process_ = new QProcess(this);
    speed_node_process_->setStandardOutputFile(QProcess::nullDevice());
    speed_node_process_->setStandardErrorFile(QProcess::nullDevice());
  }
  // 先检查节点是否已存在，避免外部已启动时产生重名节点；-c 不用登录 shell，保留 RViz 继承的 ROS 环境。
  const QString command =
    "if ros2 node list 2>/dev/null | grep -qx '/keyboard_speed_control'; then exit 0; fi; "
    "exec ros2 run keyboard_speed_control keyboard_speed_node "
    "--ros-args -p enable_keyboard_stdin:=false";
  speed_node_process_->start("bash", QStringList() << "-c" << command);
  return true;
}

void RtkNavPanel::publish_speed_mode(bool enabled)
{
  if (!pub_speed_enable_) {
    return;
  }
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  pub_speed_enable_->publish(msg);
}

void RtkNavPanel::publish_speed_target()
{
  if (!pub_speed_target_) {
    return;
  }
  std_msgs::msg::Float32 msg;
  msg.data = static_cast<float>(keyboard_target_speed_);
  pub_speed_target_->publish(msg);
}

void RtkNavPanel::update_speed_label()
{
  if (!speed_target_label_) {
    return;
  }
  if (keyboard_speed_enabled_) {
    speed_target_label_->setText(QString("%1 m/s").arg(keyboard_target_speed_, 0, 'f', 1));
  } else {
    speed_target_label_->setText("auto");
  }
  if (speed_auto_button_) {
    speed_auto_button_->setEnabled(keyboard_speed_enabled_);
  }
}

void RtkNavPanel::open_gate(const std::string & gate_id)
{
  if (!pub_gate_) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = gate_id;
  pub_gate_->publish(msg);
  // 立即标记为 confirming，避免用户以为没点到；follower 回 open 后自动变绿。
  if (gate_id == "left") {
    left_gate_state_ = "confirming";
    update_gate_button(gate_left_button_, left_gate_state_);
  } else if (gate_id == "right") {
    right_gate_state_ = "confirming";
    update_gate_button(gate_right_button_, right_gate_state_);
  }
}

}  // namespace rtk_rviz_plugin

PLUGINLIB_EXPORT_CLASS(rtk_rviz_plugin::RtkNavPanel, rviz_common::Panel)
