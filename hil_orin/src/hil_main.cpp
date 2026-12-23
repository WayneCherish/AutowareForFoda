/**
 * hil_orin: Pure C++17 bare-metal program for lower computer (Orin Nano 8G, aarch64)
 *
 * Open-loop recording mode:
 *   - Receive GLOBAL_TRAJ, SPEED_CMD, GATE_CMD from upper computer (172.16.21.250:5500)
 *   - Run hil_core algorithms: trajectory_store, planner, controller, speed_controller, vehicle_model
 *   - Simulate vehicle kinematics internally
 *   - Send VEHICLE_STATE and CONTROL_CMD back to upper computer
 *
 * No ROS dependency. Compile: g++ -std=c++17 -I../hil_core/include -I../hil_transport/include
 */

#include "hil_transport/transport.hpp"
#include "hil_transport/protocol.hpp"
#include <algorithm>
#include "hil_transport/codec.hpp"
#include "hil_core/types.hpp"
#include "hil_core/vehicle_model.hpp"
#include "hil_core/trajectory_store.hpp"
#include "hil_core/planner.hpp"
#include "hil_core/controller.hpp"
#include "hil_core/speed_controller.hpp"

#include <iostream>
#include <string>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstring>
#include <memory>

using namespace hil_transport;
using namespace hil_core;

std::atomic<bool> g_running{true};
void signalHandler(int) { g_running = false; }

int main(int argc, char** argv) {
    std::signal(SIGINT, signalHandler);

    // Parse arguments
    std::string peer_ip = "172.16.21.250";  // upper computer
    uint16_t peer_port = 5500;
    uint16_t local_port = 5500;
    double control_freq_hz = 50.0;  // control loop frequency

    if (argc > 1) peer_ip = argv[1];
    if (argc > 2) peer_port = static_cast<uint16_t>(std::stoi(argv[2]));
    if (argc > 3) local_port = static_cast<uint16_t>(std::stoi(argv[3]));

    std::cout << "=== hil_orin: bare-metal HiL program ===" << std::endl;
    std::cout << "Peer: " << peer_ip << ":" << peer_port << std::endl;
    std::cout << "Local port: " << local_port << std::endl;
    std::cout << "Control freq: " << control_freq_hz << " Hz" << std::endl;
    std::cout << "Map editor port (for MAP_REQUEST): " << (peer_port + 1) << std::endl;

    // Initialize transport
    TransportConfig config;
    config.local_ip = "0.0.0.0";
    config.local_port = local_port;
    config.peer_ip = peer_ip;
    config.peer_port = peer_port;
    config.source_id = 2;  // lower computer
    UdpTransport transport(config);
    if (!transport.is_open()) {
        std::cerr << "Failed to initialize UDP transport: " << transport.error_string() << std::endl;
        return 1;
    }

    // Send MAP_REQUEST to map editor on startup (port = peer_port + 1 = 5501).
    // The map editor responds with GLOBAL_TRAJ + MAP_META.
    {
        TransportConfig map_editor_cfg;
        map_editor_cfg.local_ip = "0.0.0.0";
        map_editor_cfg.local_port = local_port + 1;  // use separate local port for map request
        map_editor_cfg.peer_ip = peer_ip;
        map_editor_cfg.peer_port = peer_port + 1;    // map editor listens on 5501
        map_editor_cfg.source_id = 2;  // lower computer
        UdpTransport map_transport(map_editor_cfg);
        if (map_transport.is_open()) {
            HilMapRequest req{};
            req.request_id = 1;  // first request
            req.ts_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            HilHeader req_hdr = make_header(MsgType::MAP_REQUEST, 2, 0, req.ts_us);
            map_transport.send(req_hdr, &req, sizeof(req));
            std::cout << "[MAP_REQUEST] Sent to " << peer_ip << ":" << (peer_port + 1)
                      << " request_id=" << req.request_id << std::endl;
            map_transport.close();
        } else {
            std::cerr << "[MAP_REQUEST] WARNING: Failed to open transport to map editor: "
                      << map_transport.error_string() << std::endl;
        }
    }

    // Initialize hil_core modules
    TrajectoryStore traj_store;
    Planner planner;
    Controller controller;
    SpeedController speed_ctrl;
    VehicleConfig vehicle_cfg;
    vehicle_cfg.wheelbase = 3.0;
    vehicle_cfg.max_steer = 0.5;
    vehicle_cfg.max_velocity = 10.0;
    vehicle_cfg.max_accel = 2.0;
    vehicle_cfg.min_velocity = -2.0;

    VehicleState current_state{};
    current_state.x = 0.0;
    current_state.y = 0.0;
    current_state.theta = 0.0;
    current_state.v = 0.0;
    current_state.delta = 0.0;
    current_state.gear = 1.0;  // forward
    current_state.timestamp_us = 0;

    GateCmd latest_gate_cmd{};
    bool has_gate_cmd = false;

    // Map-sync verification state (from MAP_META, msg_type=9).
    std::string expected_scene_id;
    std::string expected_checksum;
    bool map_meta_seen = false;

    uint32_t seq_counter = 0;
    double dt = 1.0 / control_freq_hz;

    std::cout << "Starting main loop..." << std::endl;

    while (g_running) {
        // 1. Receive messages (non-blocking, with 100ms timeout in transport)
        HilHeader header{};
        std::vector<uint8_t> payload_buf(65536);
        size_t payload_len = 0;

        if (transport.recv(header, payload_buf.data(), payload_buf.size(), payload_len)) {
            MsgType msg_type = static_cast<MsgType>(header.msg_type);

            try {
                if (msg_type == MsgType::GLOBAL_TRAJ && payload_len >= sizeof(HilGlobalTraj)) {
                    // Parse global trajectory
                    HilGlobalTraj gh{};
                    std::memcpy(&gh, payload_buf.data(), sizeof(HilGlobalTraj));

                    GlobalTrajectory traj;
                    traj.interval_m = gh.interval_m;
                    if (gh.count > 0 && gh.count < 100000) {
                        traj.waypoints.reserve(gh.count);
                    }

                    for (uint32_t i = 0; i < gh.count; ++i) {
                        HilTrajPoint pt{};
                        std::memcpy(&pt, payload_buf.data() + sizeof(HilGlobalTraj) + i * sizeof(HilTrajPoint),
                                    sizeof(HilTrajPoint));

                        Waypoint wp;
                        wp.x = pt.x;
                        wp.y = pt.y;
                        wp.yaw = pt.theta;
                        wp.speed = pt.v;
                        traj.waypoints.push_back(wp);
                    }

                    traj_store.setTrajectory(traj);
                    planner.setGlobalTrajectory(traj);
                    std::cout << "[GLOBAL_TRAJ] Received " << gh.count << " waypoints, total_length="
                              << traj_store.totalLength() << " m" << std::endl;
                    if (!map_meta_seen) {
                        std::cout << "[MAP_SYNC] WARNING: GLOBAL_TRAJ received before MAP_META; "
                                  << "cannot verify all ends loaded the same map" << std::endl;
                    }

                } else if (msg_type == MsgType::SPEED_CMD && payload_len >= sizeof(HilSpeedCmd)) {
                    HilSpeedCmd cmd{};
                    std::memcpy(&cmd, payload_buf.data(), sizeof(HilSpeedCmd));
                    speed_ctrl.setTargetSpeed(cmd.target_speed, cmd.enable != 0);
                    std::cout << "[SPEED_CMD] target=" << cmd.target_speed
                              << " m/s enable=" << static_cast<int>(cmd.enable) << std::endl;

                } else if (msg_type == MsgType::GATE_CMD && payload_len >= sizeof(HilGateCmd)) {
                    HilGateCmd cmd{};
                    std::memcpy(&cmd, payload_buf.data(), sizeof(HilGateCmd));
                    latest_gate_cmd.side = cmd.side;
                    latest_gate_cmd.action = cmd.action;
                    latest_gate_cmd.seq = cmd.seq;
                    latest_gate_cmd.timestamp_us = cmd.ts_us;
                    has_gate_cmd = true;
                    std::cout << "[GATE_CMD] side=" << static_cast<int>(cmd.side)
                              << " action=" << static_cast<int>(cmd.action) << std::endl;

                } else if (msg_type == MsgType::LOCAL_PLAN) {
                    std::cout << "[LOCAL_PLAN] Received (ignored in open-loop mode)" << std::endl;

                } else if (msg_type == MsgType::MAP_META &&
                           payload_len >= sizeof(HilMapMeta)) {
                    // Parse MAP_META: HilMapMeta header + scene_id + checksum strings.
                    HilMapMeta mm{};
                    std::memcpy(&mm, payload_buf.data(), sizeof(mm));
                    const uint8_t* base = payload_buf.data() + sizeof(mm);
                    std::string scene_id(reinterpret_cast<const char*>(base), mm.scene_id_len);
                    std::string checksum(reinterpret_cast<const char*>(base + mm.scene_id_len),
                                         mm.checksum_len);
                    expected_scene_id = scene_id;
                    expected_checksum = checksum;
                    map_meta_seen = true;
                    std::cout << "[MAP_META] scene_id=" << scene_id
                              << " checksum=" << checksum << std::endl;

                } else {
                    std::cout << "[RECV] Unknown/ignored message type=" << header.msg_type
                              << " payload_len=" << payload_len << std::endl;
                }
            } catch (const std::exception& e) {
                std::cerr << "[EXCEPTION] msg_type=" << header.msg_type
                          << " payload_len=" << payload_len << " : " << e.what() << std::endl;
            }
        }

        // 2. Run hil_core algorithms: plan -> control -> step
        if (traj_store.isValid()) {
            // Plan local trajectory
            std::vector<TrajPoint> local_traj;
            PlanResult result = planner.plan(current_state, local_traj, 10.0, dt);
            
            if (result == PlanResult::GOAL_REACHED) {
                // Stop or slow down at goal
                std::cout << "[PLAN] Goal reached" << std::endl;
            } else if (result == PlanResult::OK && !local_traj.empty()) {
                // Compute control command from first trajectory point
                ControlCmd cmd = controller.computeControl(current_state, local_traj[0], dt);
                
                // Apply speed limit if enabled
                if (speed_ctrl.enabled()) {
                    double limited_v = speed_ctrl.limitVelocity(cmd.accel);
                    cmd.accel = (limited_v - current_state.v) / dt;
                    cmd.accel = std::clamp(cmd.accel, -vehicle_cfg.max_accel, vehicle_cfg.max_accel);
                }
                
                // Step vehicle kinematics
                current_state = stepKinematics(current_state, cmd.accel, cmd.steer, vehicle_cfg, dt);
                current_state.timestamp_us += static_cast<int64_t>(dt * 1e6);
                
                // 3. Send VEHICLE_STATE back
                HilVehicleState state_msg{};
                state_msg.x = current_state.x;
                state_msg.y = current_state.y;
                state_msg.theta = current_state.theta;
                state_msg.v = current_state.v;
                state_msg.delta = current_state.delta;
                state_msg.gear = current_state.gear;
                state_msg.beta = 0.0;
                state_msg.ts_us = current_state.timestamp_us;
                
                HilHeader state_hdr = make_header(MsgType::VEHICLE_STATE, 2, seq_counter++, current_state.timestamp_us);
                transport.send(state_hdr, &state_msg, sizeof(state_msg));
                
                // 4. Send CONTROL_CMD back
                HilControlCmd ctrl_msg{};
                ctrl_msg.accel = cmd.accel;
                ctrl_msg.steer = cmd.steer;
                ctrl_msg.gear = cmd.gear;
                ctrl_msg.ts_us = current_state.timestamp_us;
                
                HilHeader ctrl_hdr = make_header(MsgType::CONTROL_CMD, 2, seq_counter++, current_state.timestamp_us);
                transport.send(ctrl_hdr, &ctrl_msg, sizeof(ctrl_msg));
                
                // Log every 50 iterations (~1 second at 50Hz)
                if (seq_counter % 50 == 0) {
                    std::cout << "[STATE] x=" << current_state.x << " y=" << current_state.y
                              << " theta=" << current_state.theta << " v=" << current_state.v
                              << " steer=" << current_state.delta << std::endl;
                }
            }
        }

        // Control loop timing
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(dt * 1000)));
    }

    std::cout << "Shutting down..." << std::endl;
    transport.close();
    return 0;
}
