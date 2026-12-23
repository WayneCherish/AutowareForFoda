#include "rtk_map/map_loader.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rtk_map
{
namespace
{
constexpr double kEps = 1e-9;

double distance(const Point2 & a, const Point2 & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

bool is_stop_poi(const std::string & type)
{
  return type == "gate_wait" || type == "standby" || type == "parking" || type == "charging";
}
}  // namespace

void interpolate_waypoints(MapData & map, double interval_m)
{
  if (!(interval_m > 1e-6)) {
    throw std::runtime_error("waypoint 间隔必须大于 0");
  }

  std::vector<Point2> pts;
  std::vector<double> cum;
  map.segment_end_s.assign(map.segments.size(), 0.0);

  // 1) 各段点列首尾相接（重合点去重），并累计弧长
  for (size_t i = 0; i < map.segments.size(); ++i) {
    const auto & seg = map.segments[i];
    for (size_t j = 0; j < seg.points.size(); ++j) {
      const Point2 & p = seg.points[j];
      if (j == 0 && !pts.empty() && distance(pts.back(), p) < kEps) {
        continue;
      }
      const double s = cum.empty() ? 0.0 : cum.back() + distance(pts.back(), p);
      pts.push_back(p);
      cum.push_back(s);
    }
    map.segment_end_s[i] = cum.empty() ? 0.0 : cum.back();
  }
  if (pts.size() < 2) {
    throw std::runtime_error("segment 点数不足，无法插值");
  }

  // 2) 等距采样；非整数间隔时补齐精确终点，避免丢失停车 POI。
  map.total_length = cum.back();
  std::vector<double> samples;
  const size_t intervals = static_cast<size_t>(std::floor(map.total_length / interval_m));
  samples.reserve(intervals + 2);
  for (size_t k = 0; k <= intervals; ++k) {
    samples.push_back(k * interval_m);
  }
  if (map.total_length - samples.back() > kEps) {
    samples.push_back(map.total_length);
  }
  map.waypoints.clear();
  map.waypoints.reserve(samples.size());
  for (const double s : samples) {
    size_t i = static_cast<size_t>(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin());
    i = (i == 0) ? 0 : i - 1;
    if (i + 1 >= pts.size()) {
      i = pts.size() - 2;
    }
    const double seg_len = cum[i + 1] - cum[i];
    const double t = (seg_len > kEps) ? (s - cum[i]) / seg_len : 0.0;

    Waypoint wp;
    wp.s = s;
    wp.x = pts[i].x + t * (pts[i + 1].x - pts[i].x);
    wp.y = pts[i].y + t * (pts[i + 1].y - pts[i].y);
    map.waypoints.push_back(wp);
  }

  // 3) 段归属 / 速度 / 倒车标记
  for (auto & wp : map.waypoints) {
    size_t seg_idx = map.segments.size() - 1;
    for (size_t i = 0; i < map.segment_end_s.size(); ++i) {
      if (wp.s < map.segment_end_s[i] - kEps) {
        seg_idx = i;
        break;
      }
    }
    const auto & seg = map.segments[seg_idx];
    wp.segment_id = seg.id;
    wp.speed = seg.speed_limit_mps;
    wp.reverse = (seg.direction == "reverse");
  }

  // 4) yaw = 前向差分（最后一点沿用前一点）
  for (size_t k = 0; k + 1 < map.waypoints.size(); ++k) {
    auto & wp = map.waypoints[k];
    wp.yaw = std::atan2(map.waypoints[k + 1].y - wp.y, map.waypoints[k + 1].x - wp.x);
  }
  if (!map.waypoints.empty()) {
    auto & last = map.waypoints.back();
    last.yaw = (map.waypoints.size() > 1) ? map.waypoints[map.waypoints.size() - 2].yaw : 0.0;
  }

  // 5) POI 吸附到最近 waypoint；停车类 POI 置速度 0
  for (const auto & poi : map.pois) {
    size_t best = 0;
    double best_d2 = std::numeric_limits<double>::max();
    for (size_t k = 0; k < map.waypoints.size(); ++k) {
      if (!poi.segment_id.empty() && map.waypoints[k].segment_id != poi.segment_id) {
        continue;
      }
      const double dx = map.waypoints[k].x - poi.xy.x;
      const double dy = map.waypoints[k].y - poi.xy.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = k;
      }
    }
    // Fallback: segment_id 过滤后无候选时（hdmap POI 引用了不存在的段名），
    // 退化为全量距离搜索，避免所有 POI 都吸附到 waypoint[0]。
    if (best_d2 == std::numeric_limits<double>::max()) {
      for (size_t k = 0; k < map.waypoints.size(); ++k) {
        const double dx = map.waypoints[k].x - poi.xy.x;
        const double dy = map.waypoints[k].y - poi.xy.y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          best = k;
        }
      }
    }
    auto & ref = map.waypoints[best].poi_ref;
    ref = ref.empty() ? poi.id : ref + "," + poi.id;
    if (is_stop_poi(poi.type)) {
      map.waypoints[best].speed = 0.0;
    }
  }
}
}  // namespace rtk_map
