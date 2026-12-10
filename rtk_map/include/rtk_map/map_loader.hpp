#pragma once

#include <string>

#include "rtk_map/map_types.hpp"

namespace rtk_map
{
/// WGS84 经纬度 → 局部 ENU 近似坐标（小范围 <10km 适用）。
Point2 project_geo(double latitude, double longitude, const ProjectionOrigin & origin);

/// 读取 map.yaml 并完成投影 + 均匀插值，失败抛 std::runtime_error。
MapData load_map(const std::string & path, double waypoint_interval_m = 0.20);

/// 在 map.waypoints 中填充等距 waypoint、总长度与每段结束弧长。
void interpolate_waypoints(MapData & map, double interval_m = 0.20);
}  // namespace rtk_map
