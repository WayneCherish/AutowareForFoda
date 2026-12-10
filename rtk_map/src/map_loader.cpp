#include "rtk_map/map_loader.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

namespace rtk_map
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

std::string require_string(const YAML::Node & node, const char * key, const std::string & ctx)
{
  if (!node[key]) {
    throw std::runtime_error(ctx + " 缺少字段 '" + key + "'");
  }
  return node[key].as<std::string>();
}

/// 解析单个点：优先 x/y（local），否则 latitude/longitude（geo）。
Point2 parse_point(const YAML::Node & node, const ProjectionOrigin & origin, const std::string & ctx)
{
  if (node["x"] && node["y"]) {
    return Point2{node["x"].as<double>(), node["y"].as<double>()};
  }
  if (node["latitude"] && node["longitude"]) {
    return project_geo(node["latitude"].as<double>(), node["longitude"].as<double>(), origin);
  }
  throw std::runtime_error(ctx + " 的点缺少 x/y 或 latitude/longitude");
}
}  // namespace

Point2 project_geo(double latitude, double longitude, const ProjectionOrigin & origin)
{
  // 小范围近似 ENU：x=东，y=北（单位 m）
  const double x =
    (longitude - origin.longitude) * std::cos(origin.latitude * kDegToRad) * 111320.0;
  const double y = (latitude - origin.latitude) * 110540.0;
  return Point2{x, y};
}

MapData load_map(const std::string & path, double waypoint_interval_m)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("读取地图 YAML 失败 '" + path + "': " + e.what());
  }
  if (!root.IsMap()) {
    throw std::runtime_error("地图 YAML 根节点不是 map: " + path);
  }

  MapData map;
  if (root["format_version"]) {
    map.format_version = root["format_version"].as<std::string>();
  }
  if (root["name"]) {
    map.name = root["name"].as<std::string>();
  }

  const auto projection = root["projection"];
  if (projection) {
    if (projection["type"]) {
      map.projection_type = projection["type"].as<std::string>();
    }
    const auto origin = projection["origin"];
    if (origin) {
      if (origin["latitude"]) {
        map.origin.latitude = origin["latitude"].as<double>();
      }
      if (origin["longitude"]) {
        map.origin.longitude = origin["longitude"].as<double>();
      }
      if (origin["altitude"]) {
        map.origin.altitude = origin["altitude"].as<double>();
      }
    }
  }
  if (map.projection_type != "enu") {
    throw std::runtime_error(
      "不支持的 projection.type='" + map.projection_type + "'，当前仅实现 enu");
  }

  for (const auto & node : root["pois"]) {
    const std::string ctx = "pois[" + std::to_string(map.pois.size()) + "]";
    Poi poi;
    poi.id = require_string(node, "id", ctx);
    poi.type = require_string(node, "type", ctx);
    if (node["frame"]) {
      poi.frame = node["frame"].as<std::string>();
    }
    if (node["yaw_deg"]) {
      poi.yaw_deg = node["yaw_deg"].as<double>();
    }
    if (node["gate_id"]) {
      poi.gate_id = node["gate_id"].as<std::string>();
    }
    if (node["segment_id"]) {
      poi.segment_id = node["segment_id"].as<std::string>();
    }
    if (node["note"]) {
      poi.note = node["note"].as<std::string>();
    }
    poi.xy = parse_point(node, map.origin, ctx);
    map.pois.push_back(poi);
  }

  for (const auto & node : root["segments"]) {
    const std::string ctx = "segments[" + std::to_string(map.segments.size()) + "]";
    Segment segment;
    segment.id = require_string(node, "id", ctx);
    if (node["direction"]) {
      segment.direction = node["direction"].as<std::string>();
    }
    if (node["speed_limit_mps"]) {
      segment.speed_limit_mps = node["speed_limit_mps"].as<double>();
    }
    if (node["frame"]) {
      segment.frame = node["frame"].as<std::string>();
    }
    const auto points = node["points"];
    if (!points || !points.IsSequence() || points.size() < 2) {
      throw std::runtime_error(ctx + " 至少需要 2 个 points");
    }
    for (const auto & point : points) {
      segment.points.push_back(parse_point(point, map.origin, ctx));
    }
    map.segments.push_back(segment);
  }

  if (map.segments.empty()) {
    throw std::runtime_error("地图中没有 segments: " + path);
  }

  interpolate_waypoints(map, waypoint_interval_m);
  return map;
}
}  // namespace rtk_map
