#pragma once
#include "vehicle_model.hpp"
#include "trajectory_store.hpp"
#include <string>
#include <unordered_map>

namespace hil_core {

// Load vehicle parameters from a key=value configuration file.
// The file format is simple:
//   - One key = value per line
//   - Lines starting with # are comments
//   - Blank lines are ignored
//   - Keys and values are trimmed of whitespace
//
// Returns true on success, false on file read error.
// Missing keys fall back to the provided defaults.
bool loadVehicleConfig(
    const std::string& path,
    VehicleConfig& veh_cfg,
    CurveSpeedParams& curve_params,
    double& preview_min,
    double& preview_max,
    double& preview_gain
);

// Populate VehicleConfig with the sample_vehicle defaults.
// These match the Autoware sample vehicle description:
//   wheel_base: 2.79, max_steer_angle: 0.70
void setDefaultVehicleConfig(VehicleConfig& cfg);

}  // namespace hil_core

