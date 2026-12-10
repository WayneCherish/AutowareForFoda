#pragma once

#include <string>
#include <vector>

namespace rtk_map
{
struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct ProjectionOrigin
{
  double latitude{0.0};
  double longitude{0.0};
  double altitude{0.0};
};

struct Poi
{
  std::string id;
  std::string type;
  std::string frame{"local"};  // geo | local
  Point2 xy;                    // 已统一投影到局部 map 坐标
  double yaw_deg{0.0};
  std::string gate_id;
  std::string segment_id;  // 可选：同坐标 POI 按所属段吸附
  std::string note;
};

struct Segment
{
  std::string id;
  std::string direction{"forward"};  // forward | reverse
  double speed_limit_mps{1.0};
  std::string frame{"local"};        // geo | local
  std::vector<Point2> points;        // 已统一投影到局部 map 坐标
};

struct Waypoint
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};   // 行驶方向，rad（ENU：0=东，逆时针为正）
  double speed{0.0};
  double s{0.0};     // 累计弧长
  std::string segment_id;
  std::string poi_ref;  // 最近 POI（可选）
  bool reverse{false};
};

struct MapData
{
  std::string format_version{"1.0"};
  std::string name;
  std::string projection_type{"enu"};
  ProjectionOrigin origin;
  std::vector<Poi> pois;
  std::vector<Segment> segments;

  // 由插值生成
  std::vector<Waypoint> waypoints;
  double total_length{0.0};
  std::vector<double> segment_end_s;  // 与 segments 平行，段末累计弧长
};
}  // namespace rtk_map
