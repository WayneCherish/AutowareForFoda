// rtk_map_tool：地图校验 / 统计
//
//   ros2 run rtk_map rtk_map_tool -- --map /path/to/map.yaml --stats

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "rtk_map/map_loader.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

double wrap_angle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

void print_usage()
{
  std::cout <<
    "用法: rtk_map_tool --map <map.yaml> [--stats] [--dump]\n"
    "  --map   地图 YAML 路径（必填）\n"
    "  --stats 打印统计信息（默认即打印）\n"
    "  --dump  额外打印 waypoint（每 10 个）\n";
}

struct SpacingStats
{
  double arc_min{0.0};
  double arc_max{0.0};
  double arc_mean{0.0};
  double euclid_min{0.0};
  double euclid_max{0.0};
};

SpacingStats compute_spacing(const std::vector<rtk_map::Waypoint> & waypoints)
{
  SpacingStats result;
  if (waypoints.size() < 2) {
    return result;
  }
  result.arc_min = std::numeric_limits<double>::max();
  result.euclid_min = std::numeric_limits<double>::max();
  double arc_sum = 0.0;
  for (size_t i = 1; i < waypoints.size(); ++i) {
    // 弧长间距：等距插值的验收指标
    const double arc = waypoints[i].s - waypoints[i - 1].s;
    result.arc_min = std::min(result.arc_min, arc);
    result.arc_max = std::max(result.arc_max, arc);
    arc_sum += arc;
    // 欧氏间距：折线拐角处会略小于 0.2 m，仅作参考
    const double d = std::hypot(
      waypoints[i].x - waypoints[i - 1].x, waypoints[i].y - waypoints[i - 1].y);
    result.euclid_min = std::min(result.euclid_min, d);
    result.euclid_max = std::max(result.euclid_max, d);
  }
  result.arc_mean = arc_sum / static_cast<double>(waypoints.size() - 1);
  return result;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string map_path;
  bool stats = false;
  bool dump = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--map" || arg == "-m") {
      if (i + 1 >= argc) {
        std::cerr << "[rtk_map] --map 缺少路径参数\n";
        return 2;
      }
      map_path = argv[++i];
    } else if (arg == "--stats") {
      stats = true;
    } else if (arg == "--dump") {
      dump = true;
    } else if (arg == "--help" || arg == "-h") {
      print_usage();
      return 0;
    } else {
      std::cerr << "[rtk_map] 未知参数: " << arg << "\n";
      print_usage();
      return 2;
    }
  }
  if (map_path.empty()) {
    print_usage();
    return 2;
  }

  try {
    const rtk_map::MapData map = rtk_map::load_map(map_path);
    const SpacingStats spacing = compute_spacing(map.waypoints);

    // yaw 连续性：段内最大跳变 / 段交界最大跳变
    // 前向差分 yaw 会在段末提前一个点指向下一段，故把段末 ±1 个间隔内都算作交界区
    const double near = 1.01 * (spacing.arc_mean > 0.0 ? spacing.arc_mean : 0.2);
    const auto near_boundary = [&map, near](double s) {
      for (double end_s : map.segment_end_s) {
        if (std::fabs(s - end_s) <= near) {
          return true;
        }
      }
      return false;
    };
    double yaw_intra = 0.0;
    double yaw_junction = 0.0;
    for (size_t i = 0; i + 1 < map.waypoints.size(); ++i) {
      const double delta =
        std::fabs(wrap_angle(map.waypoints[i + 1].yaw - map.waypoints[i].yaw));
      const bool junction = map.waypoints[i + 1].segment_id != map.waypoints[i].segment_id ||
                            near_boundary(map.waypoints[i].s) ||
                            near_boundary(map.waypoints[i + 1].s);
      if (junction) {
        yaw_junction = std::max(yaw_junction, delta);
      } else {
        yaw_intra = std::max(yaw_intra, delta);
      }
    }

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "[rtk_map] map: " << map.name << " (format " << map.format_version << ")\n";
    std::cout << "[rtk_map] projection: " << map.projection_type << " origin=("
              << map.origin.latitude << ", " << map.origin.longitude << ", "
              << map.origin.altitude << ")\n";
    std::cout << "[rtk_map] segments: " << map.segments.size() << "\n";
    std::cout << "[rtk_map] total_length_m: " << map.total_length << "\n";
    std::cout << "[rtk_map] waypoints: " << map.waypoints.size() << "\n";
    std::cout << "[rtk_map] spacing_arc_m: min=" << spacing.arc_min << " max="
              << spacing.arc_max << " mean=" << spacing.arc_mean << "\n";
    std::cout << "[rtk_map] spacing_euclid_m: min=" << spacing.euclid_min << " max="
              << spacing.euclid_max << "\n";
    const bool spacing_ok = spacing.arc_min >= 0.19 && spacing.arc_max <= 0.21;
    std::cout << "[rtk_map] spacing_ok(arc 0.19~0.21m): " << (spacing_ok ? "true" : "false") << "\n";
    std::cout << "[rtk_map] yaw_jump_rad: intra_segment_max=" << yaw_intra
              << " junction_max=" << yaw_junction << "\n";
    std::cout << "[rtk_map] pois: " << map.pois.size() << "\n";

    for (const auto & poi : map.pois) {
      double matched_speed = -1.0;
      for (const auto & wp : map.waypoints) {
        if (wp.poi_ref.find(poi.id) != std::string::npos) {
          matched_speed = wp.speed;
          break;
        }
      }
      std::cout << "[rtk_map]   - " << poi.id << " [" << poi.type << "] xy=(" << poi.xy.x
                << ", " << poi.xy.y << ") speed=" << matched_speed << "\n";
    }

    if (stats && !map.segments.empty()) {
      std::cout << "[rtk_map] segment_ends_s:";
      for (double s : map.segment_end_s) {
        std::cout << " " << s;
      }
      std::cout << "\n";
    }

    if (dump) {
      for (size_t i = 0; i < map.waypoints.size(); i += 10) {
        const auto & wp = map.waypoints[i];
        std::cout << "[rtk_map] wp[" << i << "] s=" << wp.s << " xy=(" << wp.x << ", " << wp.y
                  << ") yaw=" << wp.yaw << " v=" << wp.speed << " seg=" << wp.segment_id
                  << " poi=" << wp.poi_ref << (wp.reverse ? " reverse" : "") << "\n";
      }
    }

    return spacing_ok ? 0 : 3;
  } catch (const std::exception & e) {
    std::cerr << "[rtk_map] error: " << e.what() << "\n";
    return 1;
  }
}
