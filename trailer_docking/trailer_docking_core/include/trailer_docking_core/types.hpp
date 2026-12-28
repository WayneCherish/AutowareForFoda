// 拖挂倒车挂接核心算法库 —— 纯数据类型（无 ROS 依赖）。
//
// 所有对外/对内数据结构都是纯 struct / enum，不 include 任何 rclcpp / ROS 头，
// 保证本库可独立编译进嵌入式控制器（裸 C++ 主程序直接调用）。
//
// 坐标系约定（右手系，车体后轴中心为原点）：
//   x: 车体前进方向为正
//   y: 车体左侧为正
//   z: 竖直向上
//   绕 z 的 yaw：从 x 轴向 y 轴为正（逆时针）
// 倒车时 v < 0。

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace trailer_docking
{

// ---------------- 标定（相机内外参） ----------------
struct Calibration
{
  // 相机内参 K（3x3，行主序）：fx, fy, cx, cy
  std::array<double, 9> K{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  // 相机光心在车体后轴系下的位姿：平移(米) + 欧拉角(弧度, roll/pitch/yaw)
  // 用于把相机系检测位姿链式变换到车体系：T_veh_hitch = T_veh_cam · T_cam_hitch
  double cam_x{0.0}, cam_y{0.0}, cam_z{0.0};
  double cam_roll{0.0}, cam_pitch{0.0}, cam_yaw{0.0};
  // 拖钩物理尺寸（米）：牵引销直径、销顶到销底高度（用于 PnP）
  double kingpin_diameter{0.05};
  double kingpin_height{0.12};
};

// ---------------- 单帧图像输入（纯数据，供 Perception 消费） ----------------
struct Frame
{
  uint32_t width{0};
  uint32_t height{0};
  // BGR8 行主序像素数据；大小须为 width*height*3
  std::vector<uint8_t> data_bgr;
};

// ---------------- 单目标检测结果（2D 框 + 关键点，像素坐标） ----------------
struct Detection
{
  int class_id{0};
  double confidence{0.0};
  // 归一化 [0,1] 的 cx, cy, w, h（相对图像宽高）
  double cx{0.0}, cy{0.0}, w{0.0}, h{0.0};
  // 关键点（归一化）：销中心、销顶（用于定朝向 / PnP）
  std::array<double, 2> keypoint_center{{0.0, 0.0}};
  std::array<double, 2> keypoint_top{{0.0, 0.0}};
};

// ---------------- 挂接口位姿估计结果（Perception 输出，喂给规划） ----------------
struct HitchPose
{
  bool valid{false};
  double confidence{0.0};
  // 车体后轴系下拖钩/挂接口位置（米）
  double x{0.0}, y{0.0}, z{0.0};
  // 朝向（弧度）
  double roll{0.0}, pitch{0.0}, yaw{0.0};
  // 到接口中心的水平距离（米），用于 FAR/NEAR/ALIGNED 判定
  double d_center{0.0};
  // 状态（由 FSM 更新，此处为单帧原始判定）
  enum class Status : uint8_t { UNKNOWN = 0, FAR, NEAR, ALIGNED, COUPLED } status{Status::UNKNOWN};
};

// ---------------- 铰接车构型状态 ----------------
struct State
{
  // 车体后轴中心位置（车体系，米）—— 通常取当前原点，留字段便于全局轨迹
  double x{0.0}, y{0.0};
  //  tractor 航向角（弧度）
  double theta{0.0};
  // 铰接角 beta（弧度）：tractor 与 trailer 的夹角，0 = 直线
  double beta{0.0};
};

// ---------------- 规划输出轨迹点 ----------------
struct TrajPoint
{
  double t{0.0};        // 累计时间（秒）
  double x{0.0}, y{0.0};
  double theta{0.0};    // tractor 航向
  double beta{0.0};     // 铰接角
  double delta{0.0};    // 前轮转角（弧度）
  double v{0.0};        // 车速（米/秒，倒车为负）
  bool gear_reverse{true};  // 当前档位是否倒车
};

// ---------------- 配置（规划/控制/FSM 共享） ----------------
struct Config
{
  // 几何参数（米）
  double L_t{3.0};     // tractor 轴距（后轴到前轴）
  double L_r{5.0};     // 铰接间距（tractor 后轴到挂车轴/铰接点）
  double beta_max{0.9};  // 最大允许铰接角（弧度，约 51°），超过即 jackknife 风险
  // 倒车约束
  double v_reverse_max{1.4};   // 倒车限速（米/秒，约 5 km/h）
  double v_creep{0.3};         // 对齐保持 creep 速度（米/秒）
  double min_dist{0.15};       // 最小安全距离（米），越过强制停
  // 对齐容差（FSM 判 ALIGNED / COUPLED）
  double align_lat_tol{0.05};  // 横向偏差容差（米）
  double align_yaw_tol{0.052}; // 航向偏差容差（弧度，约 3°）
  double align_dist{0.4};      // 对齐距离（米）
  double coupled_dist{0.1};    // 挂上距离（米）
  // 感知时序确认
  int confirm_frames{5};
  double min_confidence{0.5};
  // 规划
  double dt{0.1};               // 轨迹积分步长（秒）
  int max_plan_steps{2000};     // 单次规划最大步数
};

// ---------------- 枚举：规划/控制结果 ----------------
enum class PlanResult : uint8_t
{
  OK = 0,          // 生成可行轨迹
  INFEASIBLE,      // 无可行解（需人工介入或重新对位）
  JACKKNIFE_RISK,  // 铰接角越界
  COLLISION,       // 扫掠碰撞
};

inline constexpr double kDeg2Rad = M_PI / 180.0;
inline constexpr double kRad2Deg = 180.0 / M_PI;

}  // namespace trailer_docking
