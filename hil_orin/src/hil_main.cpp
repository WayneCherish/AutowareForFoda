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
#include <cmath>
#include "hil_transport/codec.hpp"
#include "hil_core/types.hpp"
#include "hil_core/vehicle_model.hpp"
#include "hil_core/trajectory_store.hpp"
#include "hil_core/planner.hpp"
#include "hil_core/controller.hpp"
#include "hil_core/speed_controller.hpp"

#include <iostream>
#include <string>
#include <vector>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstring>
#include <memory>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cerrno>

using namespace hil_transport;
using namespace hil_core;

std::atomic<bool> g_running{true};
void signalHandler(int) { g_running = false; }

// ---------------------------------------------------------------------------
// Passive comparison mirror.
//
// hil_orin's primary socket (local_port) carries the real control loop with
// the Docker gateway. For Docker-vs-Orin comparison we additionally copy
// every outgoing VEHICLE_STATE / CONTROL_CMD datagram to an independent UDP
// endpoint (the NUC hub, hil_compare_hub) on its own socket. The mirror is
// best-effort: failures are throttled-logged and never block the control
// loop. Disabled when mirror_ip is empty.
// ---------------------------------------------------------------------------
class MirrorSink {
public:
    bool open(const std::string& ip, uint16_t port) {
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) {
            std::cerr << "[MIRROR] socket() failed: " << strerror(errno) << std::endl;
            return false;
        }
        addr_.sin_family = AF_INET;
        addr_.sin_port = htons(port);
        if (inet_pton(AF_INET, ip.c_str(), &addr_.sin_addr) != 1) {
            std::cerr << "[MIRROR] invalid ip '" << ip << "'" << std::endl;
            shutdown();
            return false;
        }
        std::cout << "[MIRROR] mirroring to " << ip << ":" << port << std::endl;
        return true;
    }

    void shutdown() {
        if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
    }

    bool enabled() const { return fd_ >= 0; }

    // Encode `header + payload` and sendto the mirror endpoint. Throttles
    // error logging to avoid flooding the console on persistent failures.
    void send(const HilHeader& header, const void* payload, size_t payload_len) {
        if (fd_ < 0) return;
        auto buf = encode(header, payload, payload_len);
        const ssize_t n = sendto(fd_, buf.data(), buf.size(), 0,
                                 (sockaddr*)&addr_, sizeof(addr_));
        if (n != static_cast<ssize_t>(buf.size())) {
            const auto now = std::chrono::steady_clock::now();
            if (now - last_warn_ > std::chrono::seconds(5)) {
                std::cerr << "[MIRROR] sendto failed: " << strerror(errno) << std::endl;
                last_warn_ = now;
            }
        }
    }

private:
    int fd_ = -1;
    sockaddr_in addr_{};
    std::chrono::steady_clock::time_point last_warn_{};
};

int main(int argc, char** argv) {
    std::signal(SIGINT, signalHandler);

    // Parse arguments
    std::string peer_ip = "172.16.21.250";  // upper computer
    uint16_t peer_port = 5500;
    uint16_t local_port = 5500;
    std::string mirror_ip = "";             // empty = mirror disabled
    uint16_t mirror_port = 5502;
    double control_freq_hz = 50.0;  // control loop frequency
    double curve_a_lat_max = 1.0;   // lateral acceleration cap (m/s^2) for curve speed limiting

    if (argc > 1) peer_ip = argv[1];
    if (argc > 2) peer_port = static_cast<uint16_t>(std::stoi(argv[2]));
    if (argc > 3) local_port = static_cast<uint16_t>(std::stoi(argv[3]));
    if (argc > 4) mirror_ip = argv[4];
    if (argc > 5) mirror_port = static_cast<uint16_t>(std::stoi(argv[5]));
    if (argc > 6) curve_a_lat_max = std::stod(argv[6]);

    std::cout << "=== hil_orin: bare-metal HiL program ===" << std::endl;
    std::cout << "Peer: " << peer_ip << ":" << peer_port << std::endl;
    std::cout << "Local port: " << local_port << std::endl;
    std::cout << "Control freq: " << control_freq_hz << " Hz" << std::endl;
    std::cout << "Curve a_lat_max: " << curve_a_lat_max << " m/s^2" << std::endl;
    std::cout << "Map editor port (for MAP_REQUEST): " << (peer_port + 1) << std::endl;
    if (!mirror_ip.empty()) {
        std::cout << "Mirror target: " << mirror_ip << ":" << mirror_port << std::endl;
    } else {
        std::cout << "Mirror: disabled" << std::endl;
    }

    MirrorSink mirror;
    if (!mirror_ip.empty() && !mirror.open(mirror_ip, mirror_port)) {
        std::cerr << "[MIRROR] failed to open mirror socket; continuing without mirror"
                  << std::endl;
    }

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

    // Send MAP_REQUEST to the map editor on startup (peer_port + 1 = 5501).
    // The map editor replies with GLOBAL_TRAJ + MAP_META to the *source address
    // of the request*, so we send it through the SAME socket the main loop
    // listens on (local_port). Otherwise the reply lands on a different port
    // that the main loop never reads, and the trajectory is silently dropped.
    // We temporarily repoint the transport's peer to the map editor port, send,
    // then restore the normal peer for VEHICLE_STATE/CONTROL_CMD replies.
    {
        HilMapRequest req{};
        req.request_id = 1;
        req.ts_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        HilHeader req_hdr = make_header(MsgType::MAP_REQUEST, 2, 0, req.ts_us);
        auto saved_ip = transport.config().peer_ip;
        auto saved_port = transport.config().peer_port;
        transport.setPeer(peer_ip, static_cast<uint16_t>(peer_port + 1));
        transport.send(req_hdr, &req, sizeof(req));
        transport.setPeer(saved_ip, saved_port);
        std::cout << "[MAP_REQUEST] Sent to " << peer_ip << ":" << (peer_port + 1)
                  << " request_id=" << req.request_id << std::endl;
    }

    // Initialize hil_core modules
    TrajectoryStore traj_store;
    Planner planner;
    CurveSpeedParams curve_params;
    curve_params.a_lat_max = curve_a_lat_max;
    planner.setCurveSpeedParams(curve_params);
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

    // Reassembler for chunked messages (e.g. GLOBAL_TRAJ with 12k+ points).
    ChunkReassembler reassembler;

    std::cout << "Starting main loop..." << std::endl;

    while (g_running) {
        // 1. Receive messages (non-blocking, with 100ms timeout in transport)
        HilHeader header{};
        std::vector<uint8_t> payload_buf(65536);
        size_t payload_len = 0;

        if (transport.recv(header, payload_buf.data(), payload_buf.size(), payload_len)) {
            // Feed through reassembler to handle chunked messages.
            auto result = reassembler.feed(header, payload_buf.data(), payload_len);
            if (result.is_chunked && !result.complete) {
                // Chunk buffered, wait for more.
                continue;
            }
            // Use reassembled payload (or plain payload if not chunked).
            const uint8_t* effective_payload = result.payload.data();
            size_t effective_len = result.payload.size();
            MsgType msg_type = static_cast<MsgType>(result.msg_type);

            try {
                if (msg_type == MsgType::GLOBAL_TRAJ && effective_len >= sizeof(HilGlobalTraj)) {
                    // Parse global trajectory
                    HilGlobalTraj gh{};
                    std::memcpy(&gh, effective_payload, sizeof(HilGlobalTraj));

                    // Bounds-check: ensure the payload actually contains `count` points.
                    const size_t needed = sizeof(HilGlobalTraj) +
                        static_cast<size_t>(gh.count) * sizeof(HilTrajPoint);
                    if (effective_len < needed) {
                        std::cerr << "[GLOBAL_TRAJ] payload truncated: need " << needed
                                  << " bytes, got " << effective_len
                                  << " (count=" << gh.count << "). Skipping.\n";
                    } else {
                    GlobalTrajectory traj;
                    traj.interval_m = gh.interval_m;
                    if (gh.count > 0 && gh.count < 100000) {
                        traj.waypoints.reserve(gh.count);
                    }

                    for (uint32_t i = 0; i < gh.count; ++i) {
                        HilTrajPoint pt{};
                        std::memcpy(&pt, effective_payload + sizeof(HilGlobalTraj) + i * sizeof(HilTrajPoint),
                                    sizeof(HilTrajPoint));

                        Waypoint wp;
                        wp.x = pt.x;
                        wp.y = pt.y;
                        wp.yaw = pt.theta;
                        wp.speed = pt.v;
                        traj.waypoints.push_back(wp);
                    }

                    traj_store.setTrajectory(traj);
                    planner.setGlobalTrajectory(traj);  // planner applies the curvature speed cap internally
                    std::cout << "[GLOBAL_TRAJ] Received " << gh.count << " waypoints, total_length="
                              << traj_store.totalLength() << " m" << std::endl;
                    // Diagnostic: dump the curvature-derived speed cap profile so we can
                    // see exactly where the cap bites (and why it may not bite on a given
                    // curve). Prints s, raw curvature, radius, and the capped velocity.
                    {
                        const auto& gtraj = planner.globalTrajectory();
                        const size_t nn = gtraj.waypoints.size();
                        auto wrap_pi = [](double a) {
                            while (a > M_PI) a -= 2.0 * M_PI;
                            while (a < -M_PI) a += 2.0 * M_PI;
                            return a;
                        };
                        double min_cap = 1e9; double min_cap_s = 0.0;
                        std::cout << "[CURVE_CAP] profile (cap < 5.9 m/s):" << std::endl;
                        for (size_t i = 0; i < nn; ++i) {
                            const auto& w = gtraj.waypoints[i];
                            double kappa = 0.0;
                            if (i >= 1 && i + 1 < nn) {
                                double ds = gtraj.waypoints[i + 1].s - gtraj.waypoints[i - 1].s;
                                if (ds > 1e-6)
                                    kappa = wrap_pi(gtraj.waypoints[i + 1].yaw - gtraj.waypoints[i - 1].yaw) / ds;
                            }
                            double cap = w.speed;  // already capped by planner
                            if (cap < min_cap) { min_cap = cap; min_cap_s = w.s; }
                            if (cap < 5.9) {
                                double R = std::fabs(kappa) > 1e-6 ? 1.0 / std::fabs(kappa) : 1e9;
                                std::cout << "  s=" << w.s << " kappa=" << kappa
                                          << " R=" << R << " cap=" << cap << std::endl;
                            }
                        }
                        std::cout << "[CURVE_CAP] min cap=" << min_cap << " m/s @ s=" << min_cap_s << std::endl;
                    }

                    // Initialize the vehicle pose onto the first trajectory waypoint so the
                    // consistency comparison starts on the path instead of at the world origin.
                    if (!traj.waypoints.empty() && current_state.v == 0.0) {
                        const auto& wp0 = traj.waypoints.front();
                        current_state.x = wp0.x;
                        current_state.y = wp0.y;
                        current_state.theta = wp0.yaw;
                        std::cout << "[INIT] Vehicle snapped to trajectory start: x=" << wp0.x
                                  << " y=" << wp0.y << " theta=" << wp0.yaw << std::endl;
                    }
                    if (!map_meta_seen) {
                        std::cout << "[MAP_SYNC] WARNING: GLOBAL_TRAJ received before MAP_META; "
                                  << "cannot verify all ends loaded the same map" << std::endl;
                    }
                    }

                } else if (msg_type == MsgType::SPEED_CMD && effective_len >= sizeof(HilSpeedCmd)) {
                    HilSpeedCmd cmd{};
                    std::memcpy(&cmd, effective_payload, sizeof(HilSpeedCmd));
                    speed_ctrl.setTargetSpeed(cmd.target_speed, cmd.enable != 0);
                    // Drive the planner's target velocity from the speed command.
                    // When disabled, target velocity is 0 (planner falls back to
                    // the waypoint's own speed limit).
                    planner.setTargetVelocity(cmd.enable != 0 ? cmd.target_speed : 0.0);
                    controller.set_target_velocity(cmd.enable != 0 ? cmd.target_speed : 0.0);
                    std::cout << "[SPEED_CMD] target=" << cmd.target_speed
                              << " m/s enable=" << static_cast<int>(cmd.enable) << std::endl;

                } else if (msg_type == MsgType::GATE_CMD && effective_len >= sizeof(HilGateCmd)) {
                    HilGateCmd cmd{};
                    std::memcpy(&cmd, effective_payload, sizeof(HilGateCmd));
                    latest_gate_cmd.side = cmd.side;
                    latest_gate_cmd.action = cmd.action;
                    latest_gate_cmd.seq = cmd.seq;
                    latest_gate_cmd.timestamp_us = cmd.ts_us;
                    has_gate_cmd = true;
                    std::cout << "[GATE_CMD] side=" << static_cast<int>(cmd.side)
                              << " action=" << static_cast<int>(cmd.action) << std::endl;
                    // Release the matching gate so the planner stops holding.
                    if (cmd.action == 1) {
                        std::string side = (cmd.side == 1) ? "right" : "left";
                        planner.markGateOpened(side);
                        std::cout << "[GATE] released: " << side << std::endl;
                    }

                } else if (msg_type == MsgType::LOCAL_PLAN) {
                    std::cout << "[LOCAL_PLAN] Received (ignored in open-loop mode)" << std::endl;

                } else if (msg_type == MsgType::MAP_META &&
                           effective_len >= sizeof(HilMapMeta)) {
                    // Parse MAP_META: HilMapMeta header + scene_id + checksum strings.
                    HilMapMeta mm{};
                    std::memcpy(&mm, effective_payload, sizeof(mm));
                    const uint8_t* base = effective_payload + sizeof(mm);
                    std::string scene_id(reinterpret_cast<const char*>(base), mm.scene_id_len);
                    std::string checksum(reinterpret_cast<const char*>(base + mm.scene_id_len),
                                         mm.checksum_len);
                    expected_scene_id = scene_id;
                    expected_checksum = checksum;
                    map_meta_seen = true;
                    std::cout << "[MAP_META] scene_id=" << scene_id
                              << " checksum=" << checksum << std::endl;

                } else if (msg_type == MsgType::GATE_POINTS &&
                           effective_len >= sizeof(HilGatePoints)) {
                    // Parse GATE_POINTS: gate stop positions along the trajectory.
                    HilGatePoints gph{};
                    std::memcpy(&gph, effective_payload, sizeof(gph));
                    const size_t needed = sizeof(HilGatePoints) +
                        static_cast<size_t>(gph.count) * sizeof(HilGatePoint);
                    if (effective_len < needed) {
                        std::cerr << "[GATE_POINTS] payload truncated: need " << needed
                                  << " bytes, got " << effective_len << std::endl;
                    } else {
                        std::vector<GatePoint> gates;
                        gates.reserve(gph.count);
                        for (uint32_t i = 0; i < gph.count; ++i) {
                            HilGatePoint hp{};
                            std::memcpy(&hp, effective_payload + sizeof(HilGatePoints) +
                                                i * sizeof(HilGatePoint),
                                        sizeof(HilGatePoint));
                            GatePoint gp;
                            gp.s = hp.s;
                            gp.side = std::string(hp.side);
                            gates.push_back(gp);
                            std::cout << "[GATE_POINTS] gate[" << i << "] s=" << gp.s
                                      << " side=" << gp.side << std::endl;
                        }
                        planner.setGatePoints(gates);
                        std::cout << "[GATE_POINTS] received " << gph.count
                                  << " gate point(s)" << std::endl;
                    }

                } else if (msg_type == MsgType::VEHICLE_STATE ||
                           msg_type == MsgType::CONTROL_CMD ||
                           msg_type == MsgType::CTRL_FRAME) {
                    // Orin is the source of these messages; ignore gateway echoes.
                } else {
                    std::cout << "[RECV] Unknown/ignored message type=" << header.msg_type
                              << " payload_len=" << effective_len << std::endl;
                }
            } catch (const std::exception& e) {
                std::cerr << "[EXCEPTION] msg_type=" << header.msg_type
                          << " payload_len=" << effective_len << " : " << e.what() << std::endl;
            }
        }

        // 2. Run hil_core algorithms: plan -> control -> step
        if (traj_store.isValid()) {
            // Plan local trajectory
            std::vector<TrajPoint> local_traj;
            // Preview distance is speed-adaptive: a fixed 10 m lookahead is far
            // too short once the vehicle exceeds ~3 m/s on this map (which has
            // tight ~4 m radius curves), so pure pursuit cuts corners and the
            // lateral error grows until it FAILs. Scale the preview with speed
            // (clamped to a sane band) so tracking stays stable at higher speed.
            double preview_distance = std::clamp(
                2.0 + 1.5 * std::fabs(current_state.v), 4.0, 20.0);
            PlanResult result = planner.plan(current_state, local_traj, preview_distance, dt);
            
            if (result == PlanResult::GOAL_REACHED) {
                // Stop or slow down at goal
                std::cout << "[PLAN] Goal reached" << std::endl;
            } else if (result == PlanResult::OK && !local_traj.empty()) {
                // Sync the controller's speed target to the planner's effective
                // (curvature-capped) velocity so it decelerates for tight curves
                // instead of chasing the raw cruise ceiling and cutting corners.
                controller.set_target_velocity(planner.effectiveVelocity());

                // Compute control command from first trajectory point
                ControlCmd cmd = controller.computeControl(current_state, local_traj[0], dt);
                
                // The planner already targets the commanded velocity (set via
                // planner.setTargetVelocity from SPEED_CMD), so the controller's
                // accel command naturally drives the car toward it. We only apply
                // a hard speed ceiling here as a safety cap when enabled, without
                // fighting the planner's own acceleration command.
                if (speed_ctrl.enabled()) {
                    double vmax = speed_ctrl.targetSpeed();
                    if (current_state.v > vmax && cmd.accel > 0.0) {
                        cmd.accel = 0.0;  // do not accelerate past the commanded cap
                    }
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
                // 上报在共享地图上的弧长进度 s，以便上位机按 s 对齐
                // Docker 与 Orin 轨迹做同步对比（消除到达时序差异）。
                {
                    const size_t wp_idx =
                      traj_store.findNearest(current_state.x, current_state.y);
                    const hil_core::Waypoint * wp = traj_store.getWaypoint(wp_idx);
                    if (wp != nullptr) {
                        state_msg.s = wp->s;
                        state_msg.waypoint_index = static_cast<uint32_t>(wp_idx);
                        state_msg.flags = 1u;  // bit 0: s valid
                        current_state.s = wp->s;
                        current_state.waypoint_index = static_cast<uint32_t>(wp_idx);
                        current_state.has_s = true;
                    }
                }
                
                HilHeader state_hdr = make_header(MsgType::VEHICLE_STATE, 2, seq_counter++, current_state.timestamp_us);
                transport.send(state_hdr, &state_msg, sizeof(state_msg));
                mirror.send(state_hdr, &state_msg, sizeof(state_msg));
                
                // 4. Send CONTROL_CMD back
                HilControlCmd ctrl_msg{};
                ctrl_msg.accel = cmd.accel;
                ctrl_msg.steer = cmd.steer;
                ctrl_msg.gear = cmd.gear;
                ctrl_msg.ts_us = current_state.timestamp_us;
                
                HilHeader ctrl_hdr = make_header(MsgType::CONTROL_CMD, 2, seq_counter++, current_state.timestamp_us);
                transport.send(ctrl_hdr, &ctrl_msg, sizeof(ctrl_msg));
                mirror.send(ctrl_hdr, &ctrl_msg, sizeof(ctrl_msg));
                
                // Log every 50 iterations (~1 second at 50Hz)
                if (seq_counter % 50 == 0) {
                    std::cout << "[STATE] x=" << current_state.x << " y=" << current_state.y
                              << " theta=" << current_state.theta << " v=" << current_state.v
                              << " steer=" << current_state.delta << std::endl;
                    if (planner.heldAtGate()) {
                        std::cout << "[GATE] holding at closed gate (v=" << current_state.v
                                  << " m/s); send ':hil gate open <left|right>' to release"
                                  << std::endl;
                    }
                }
            }
        }

        // Control loop timing
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(dt * 1000)));
    }

    std::cout << "Shutting down..." << std::endl;
    mirror.shutdown();
    transport.close();
    return 0;
}
