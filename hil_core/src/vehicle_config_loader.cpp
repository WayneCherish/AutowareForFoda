#include "hil_core/vehicle_config_loader.hpp"
#include <fstream>
#include <sstream>
#include <iostream>

namespace hil_core {

void setDefaultVehicleConfig(VehicleConfig& cfg) {
    cfg.wheelbase = 2.79;
    cfg.max_steer = 0.70;
    cfg.max_velocity = 10.0;
    cfg.max_accel = 2.0;
    cfg.min_velocity = -2.0;
}

bool loadVehicleConfig(
    const std::string& path,
    VehicleConfig& veh_cfg,
    CurveSpeedParams& curve_params,
    double& preview_min,
    double& preview_max,
    double& preview_gain
) {
    std::ifstream file(path);
    if (!file.is_open()) {
        std::cerr << "[vehicle_config] Failed to open: " << path << std::endl;
        return false;
    }

    std::unordered_map<std::string, std::string> kv_map;
    std::string line;
    while (std::getline(file, line)) {
        // Trim leading/trailing whitespace
        auto start = line.find_first_not_of(" \t\r\n");
        if (start == std::string::npos) continue;  // blank line
        auto end = line.find_last_not_of(" \t\r\n");
        line = line.substr(start, end - start + 1);

        // Skip comments
        if (line[0] == '#') continue;

        // Parse key = value
        auto eq_pos = line.find('=');
        if (eq_pos == std::string::npos) continue;

        std::string key = line.substr(0, eq_pos);
        std::string value = line.substr(eq_pos + 1);

        // Trim key and value
        auto key_start = key.find_first_not_of(" \t");
        auto key_end = key.find_last_not_of(" \t");
        if (key_start != std::string::npos) {
            key = key.substr(key_start, key_end - key_start + 1);
        }

        auto val_start = value.find_first_not_of(" \t");
        if (val_start != std::string::npos) {
            auto val_end = value.find_last_not_of(" \t");
            value = value.substr(val_start, val_end - val_start + 1);
        } else {
            value = "";
        }

        kv_map[key] = value;
    }
    file.close();

    // Apply parsed values (fall back to defaults if missing)
    auto get_double = [&](const std::string& key, double& out) {
        auto it = kv_map.find(key);
        if (it != kv_map.end()) {
            try {
                out = std::stod(it->second);
            } catch (...) {
                std::cerr << "[vehicle_config] Invalid value for " << key
                          << ": " << it->second << std::endl;
            }
        }
    };

    get_double("wheelbase", veh_cfg.wheelbase);
    get_double("max_steer", veh_cfg.max_steer);
    get_double("max_velocity", veh_cfg.max_velocity);
    get_double("max_accel", veh_cfg.max_accel);
    get_double("min_velocity", veh_cfg.min_velocity);

    get_double("a_lat_max", curve_params.a_lat_max);
    get_double("a_lon_brake", curve_params.a_lon_brake);
    get_double("a_lon_accel", curve_params.a_lon_accel);

    get_double("preview_min", preview_min);
    get_double("preview_max", preview_max);
    get_double("preview_gain", preview_gain);

    return true;
}

}  // namespace hil_core

