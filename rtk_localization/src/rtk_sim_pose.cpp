// RTK 仿真定位源
//
// 输入：simple_planning_simulator 的 ground truth pose
//       （full_motion 模式下 remap 到 /simulation/debug/localization/pose_estimator/pose_with_covariance）
// 处理：叠加可配的高斯水平噪声，模拟 RTK-cm 级定位输出
// 输出：/localization/pose_estimator/pose_with_covariance（map 帧）
//
// 实车替换：把本节点换成 nmea_navsat_driver + autoware_gnss_poser 即可，输出话题保持一致。

#include <memory>
#include <random>
#include <string>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
using PoseWithCovarianceStamped = geometry_msgs::msg::PoseWithCovarianceStamped;

class RtkSimPose : public rclcpp::Node
{
public:
  RtkSimPose() : rclcpp::Node("rtk_sim_pose")
  {
    noise_stddev_m_ = declare_parameter<double>("noise_stddev_m", 0.015);
    const int noise_seed = declare_parameter<int>("noise_seed", -1);
    const auto input_topic = declare_parameter<std::string>(
      "input_pose_topic",
      "/simulation/debug/localization/pose_estimator/pose_with_covariance");
    const auto output_topic = declare_parameter<std::string>(
      "output_pose_topic", "/localization/pose_estimator/pose_with_covariance");

    if (noise_seed >= 0) {
      rng_.seed(static_cast<std::mt19937::result_type>(noise_seed));
    } else {
      rng_.seed(std::random_device{}());
    }

    pub_ = create_publisher<PoseWithCovarianceStamped>(output_topic, rclcpp::QoS(10));
    sub_ = create_subscription<PoseWithCovarianceStamped>(
      input_topic, rclcpp::QoS(10),
      [this](const PoseWithCovarianceStamped::SharedPtr msg) { on_pose(*msg); });

    RCLCPP_INFO(
      get_logger(), "rtk_sim_pose ready: %s -> %s (horizontal sigma=%.3f m)", input_topic.c_str(),
      output_topic.c_str(), noise_stddev_m_);
  }

private:
  void on_pose(const PoseWithCovarianceStamped & input)
  {
    if (!frame_checked_) {
      frame_checked_ = true;
      if (input.header.frame_id != "map") {
        RCLCPP_WARN(
          get_logger(), "input pose frame_id is '%s', expected 'map'", input.header.frame_id.c_str());
      }
    }

    PoseWithCovarianceStamped output = input;
    output.pose.pose.position.x += noise_(rng_) * noise_stddev_m_;
    output.pose.pose.position.y += noise_(rng_) * noise_stddev_m_;

    // 用噪声方差覆盖 ground truth 的 NDT 先验协方差（0.0225 m^2），使输出符合 RTK 量级
    const double variance = noise_stddev_m_ * noise_stddev_m_;
    output.pose.covariance[0] = variance;   // X
    output.pose.covariance[7] = variance;   // Y

    pub_->publish(output);
  }

  double noise_stddev_m_{0.015};
  bool frame_checked_{false};
  std::mt19937 rng_;
  std::normal_distribution<double> noise_{0.0, 1.0};
  rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr pub_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr sub_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RtkSimPose>());
  rclcpp::shutdown();
  return 0;
}
