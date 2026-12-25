/**
 * orin8g_in_loop: Pure C++17 HiL lower-computer program for Orin Nano 8G.
 *
 * Architecture:
 *   - RX thread: receives UDP messages, updates atomic latest-value caches
 *   - Control thread: fixed-period (50 Hz) loop, reads caches, plans, outputs
 *   - No ROS, no vehicle-model integration, no internal pose propagation
 *
 * Input:  GLOBAL_TRAJ, MAP_META, POSE_CMD, SPEED_CMD, GATE_CMD, GATE_POINTS
 * Output: CONTROL_CMD (50 Hz), DIAG_SNAPSHOT (10 Hz) to comparison mirror
 *
 * Build (x86 local):
 *   g++ -std=c++17 -O2 -I include -I ../hil_transport/include -I ../hil_core/include \
 *       src/*.cpp ../hil_transport/src/udp_transport.cpp ../hil_core/src/vehicle_model.cpp \
 *       -o orin8g_in_loop -lpthread
 */

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cerrno>
#include "hil_transport/transport.hpp"
#include "hil_transport/protocol.hpp"
#include "hil_transport/codec.hpp"
#include "hil_core/types.hpp"
#include "hil_core/vehicle_model.hpp"

#include "pose_injector.hpp"
#include "route_store.hpp"
#include "local_path.hpp"
#include "path_planner.hpp"
#include "control_scheduler.hpp"
#include "diag_snapshot.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace hil_transport;
using namespace hil_core;
using namespace orin8g;

std::atomic<bool> g_running{true};
void signalHandler(int) { g_running = false; }

static int64_t nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------------------
// Mirror sink (same pattern as hil_orin)
// ---------------------------------------------------------------------------
class MirrorSink {
public:
    bool open(const std::string& ip, uint16_t port) {
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) return false;
        addr_.sin_family = AF_INET;
        addr_.sin_port = htons(port);
        if (inet_pton(AF_INET, ip.c_str(), &addr_.sin_addr) != 1) {
            shutdown(); return false;
        }
        return true;
    }
    void shutdown() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
    bool enabled() const { return fd_ >= 0; }
    void send(const HilHeader& hdr, const void* payload, size_t len) {
        if (fd_ < 0) return;
        auto buf = encode(hdr, payload, len);
        sendto(fd_, buf.data(), buf.size(), 0, (sockaddr*)&addr_, sizeof(addr_));
    }
private:
    int fd_ = -1;
    sockaddr_in addr_{};
};

int main(int argc, char** argv) {
    std::signal(SIGINT, signalHandler);

    // Parse arguments
    std::string peer_ip = "172.16.21.250";
    uint16_t peer_port = 5500;
    uint16_t local_port = 5500;
    std::string mirror_ip = "";
    uint16_t mirror_port = 5502;
    double control_freq_hz = 50.0;
    int64_t pose_timeout_ms = 500;
    int64_t route_timeout_ms = 2000;
    double wheelbase = 3.0;
    double max_steer = 0.5;
    double preview_time_s = 1.5;
    double window_back_m = 10.0;
    double window_fwd_m = 60.0;

    if (argc > 1) peer_ip = argv[1];
    if (argc > 2) peer_port = static_cast<uint16_t>(std::stoi(argv[2]));
    if (argc > 3) local_port = static_cast<uint16_t>(std::stoi(argv[3]));
    if (argc > 4) mirror_ip = argv[4];
    if (argc > 5) mirror_port = static_cast<uint16_t>(std::stoi(argv[5]));
    if (argc > 6) control_freq_hz = std::stod(argv[6]);

    std::cout << "=== orin8g_in_loop: HiL lower-computer (no vehicle model) ===" << std::endl;
    std::cout << "Peer: " << peer_ip << ":" << peer_port << std::endl;
    std::cout << "Local port: " << local_port << std::endl;
    std::cout << "Control freq: " << control_freq_hz << " Hz" << std::endl;
    if (!mirror_ip.empty()) {
        std::cout << "Mirror: " << mirror_ip << ":" << mirror_port << std::endl;
    }

    MirrorSink mirror;
    if (!mirror_ip.empty() && !mirror.open(mirror_ip, mirror_port)) {
        std::cerr << "[MIRROR] failed to open; continuing without mirror" << std::endl;
    }

    // Transport
    TransportConfig config;
    config.local_ip = "0.0.0.0";
    config.local_port = local_port;
    config.peer_ip = peer_ip;
    config.peer_port = peer_port;
    config.source_id = 2;
    UdpTransport transport(config);
    if (!transport.is_open()) {
        std::cerr << "Failed to initialize UDP transport: " << transport.error_string() << std::endl;
        return 1;
    }

    // Modules
    PoseInjector pose_injector;
    RouteStore route_store;
    LocalPathExtractor local_path_extractor;
    PathPlanner path_planner;
    PathPlannerConfig planner_cfg;
    planner_cfg.wheelbase = wheelbase;
    planner_cfg.max_steer = max_steer;
    planner_cfg.preview_time_s = preview_time_s;

    // Shared state for control thread
    auto lifecycle = std::make_shared<std::atomic<LifecycleState>>(LifecycleState::WAIT_MAP);
    auto map_ready = std::make_shared<std::atomic<bool>>(false);
    auto pose_ready = std::make_shared<std::atomic<bool>>(false);
    auto last_diag_send = std::make_shared<std::atomic<int64_t>>(0);
    auto seq_counter = std::make_shared<std::atomic<uint32_t>>(0);

    // -----------------------------------------------------------------------
    // RX thread: receives messages, updates latest-value caches
    // -----------------------------------------------------------------------
    std::thread rx_thread([&]() {
        std::vector<uint8_t> buf(65536);
        ChunkReassembler reassembler;

        while (g_running) {
            HilHeader header{};
            size_t payload_len = 0;
            if (!transport.recv(header, buf.data(), buf.size(), payload_len)) {
                continue;
            }

            auto result = reassembler.feed(header, buf.data(), payload_len);
            if (result.is_chunked && !result.complete) continue;

            const uint8_t* payload = result.payload.data();
            size_t plen = result.payload.size();
            MsgType msg_type = static_cast<MsgType>(result.msg_type);

            try {
                if (msg_type == MsgType::GLOBAL_TRAJ && plen >= sizeof(HilGlobalTraj)) {
                    HilGlobalTraj gh{};
                    std::memcpy(&gh, payload, sizeof(HilGlobalTraj));
                    size_t needed = sizeof(HilGlobalTraj) + gh.count * sizeof(HilTrajPoint);
                    if (plen < needed) continue;

                    std::vector<Waypoint> wps;
                    wps.reserve(gh.count);
                    for (uint32_t i = 0; i < gh.count; ++i) {
                        HilTrajPoint pt{};
                        std::memcpy(&pt, payload + sizeof(HilGlobalTraj) + i * sizeof(HilTrajPoint),
                                    sizeof(HilTrajPoint));
                        Waypoint wp;
                        wp.x = pt.x;
                        wp.y = pt.y;
                        wp.yaw = pt.theta;
                        wp.speed = pt.v;
                        wps.push_back(wp);
                    }
                    // Compute arc lengths
                    double route_total = 0.0;
                    if (!wps.empty()) {
                        wps[0].s = 0.0;
                        double total = 0.0;
                        for (size_t i = 1; i < wps.size(); ++i) {
                            double dx = wps[i].x - wps[i-1].x;
                            double dy = wps[i].y - wps[i-1].y;
                            total += std::sqrt(dx*dx + dy*dy);
                            wps[i].s = total;
                        }
                        route_total = total;
                    }
                    route_store.setRoute(std::move(wps), route_total);
                    map_ready->store(true);
                    std::cout << "[RX] GLOBAL_TRAJ: " << gh.count << " waypoints, "
                              << route_total << " m" << std::endl;

                } else if (msg_type == MsgType::POSE_CMD && plen >= sizeof(HilPoseCmd)) {
                    HilPoseCmd pc{};
                    std::memcpy(&pc, payload, sizeof(HilPoseCmd));
                    pose_injector.update(pc.x, pc.y, pc.theta, pc.v, pc.ts_us);
                    pose_ready->store(true);

                } else if (msg_type == MsgType::SPEED_CMD && plen >= sizeof(HilSpeedCmd)) {
                    HilSpeedCmd cmd{};
                    std::memcpy(&cmd, payload, sizeof(HilSpeedCmd));
                    path_planner.setCruiseSpeed(cmd.target_speed, cmd.enable != 0);

                } else if (msg_type == MsgType::GATE_CMD && plen >= sizeof(HilGateCmd)) {
                    HilGateCmd cmd{};
                    std::memcpy(&cmd, payload, sizeof(HilGateCmd));
                    if (cmd.action == 1) {
                        std::string side = (cmd.side == 1) ? "right" : "left";
                        path_planner.markGateOpened(side);
                    }

                } else if (msg_type == MsgType::GATE_POINTS && plen >= sizeof(HilGatePoints)) {
                    HilGatePoints gph{};
                    std::memcpy(&gph, payload, sizeof(HilGatePoints));
                    size_t needed = sizeof(HilGatePoints) + gph.count * sizeof(HilGatePoint);
                    if (plen < needed) continue;
                    std::vector<std::pair<double, std::string>> gates;
                    for (uint32_t i = 0; i < gph.count; ++i) {
                        HilGatePoint gp{};
                        std::memcpy(&gp, payload + sizeof(HilGatePoints) + i * sizeof(HilGatePoint),
                                    sizeof(HilGatePoint));
                        gates.emplace_back(gp.s, std::string(gp.side));
                    }
                    path_planner.setGatePoints(gates);
                    std::cout << "[RX] GATE_POINTS: " << gph.count << " gates" << std::endl;

                } else if (msg_type == MsgType::MAP_META && plen >= sizeof(HilMapMeta)) {
                    HilMapMeta mm{};
                    std::memcpy(&mm, payload, sizeof(HilMapMeta));
                    std::cout << "[RX] MAP_META received" << std::endl;
                }
            } catch (const std::exception& e) {
                std::cerr << "[RX] exception: " << e.what() << std::endl;
            }
        }
    });

    // -----------------------------------------------------------------------
    // Control thread: fixed-period, reads caches, plans, outputs
    // -----------------------------------------------------------------------
    ControlScheduler scheduler(control_freq_hz, [&]() {
        int64_t now = nowUs();

        // Lifecycle check
        bool pose_ok = false;
        InjectedPose pose;
        if (pose_injector.get(pose, now, pose_timeout_ms * 1000)) {
            pose_ok = true;
        }

        auto route = route_store.current();
        bool route_ok = route && route->valid;

        if (!route_ok) {
            lifecycle->store(LifecycleState::WAIT_MAP);
            return;
        }
        if (!pose_ok) {
            lifecycle->store(LifecycleState::WAIT_POSE);
            return;
        }
        lifecycle->store(LifecycleState::ACTIVE);

        // Extract local path
        double lookahead_distance = std::clamp(
            pose.v * preview_time_s, 4.0, 20.0);

        LocalPath lp = local_path_extractor.extract(
            route->waypoints,
            pose.x, pose.y, pose.theta,
            lookahead_distance,
            window_back_m, window_fwd_m
        );

        if (!lp.valid) {
            lifecycle->store(LifecycleState::STALE);
            return;
        }

        // Plan control target
        ControlTarget ct = path_planner.plan(
            pose.v,
            lp.projected_s,
            route->waypoints,
            lp.projected_idx,
            lp.lookahead_x, lp.lookahead_y,
            lp.lookahead_distance
        );

        // Build CONTROL_CMD
        HilControlCmd cmd{};
        cmd.accel = (ct.v_target - pose.v) * 0.5;  // simple P
        cmd.steer = ct.steer_angle;
        cmd.gear = (ct.v_target < 0.0) ? -1.0 : 1.0;
        cmd.ts_us = now;

        HilHeader cmd_hdr = make_header(MsgType::CONTROL_CMD, 2, (*seq_counter)++, cmd.ts_us);
        transport.send(cmd_hdr, &cmd, sizeof(cmd));
        mirror.send(cmd_hdr, &cmd, sizeof(cmd));

        // Send DIAG_SNAPSHOT at lower rate (10 Hz)
        int64_t diag_interval_us = 100000;  // 10 Hz
        if (now - last_diag_send->load() >= diag_interval_us) {
            last_diag_send->store(now);

            DiagSnapshot snap;
            snap.pose_x = pose.x;
            snap.pose_y = pose.y;
            snap.pose_theta = pose.theta;
            snap.pose_ts_us = pose.ts_us;
            snap.lifecycle = LifecycleState::ACTIVE;
            snap.map_ready = true;
            snap.pose_ready = true;
            snap.local_points = lp.points;
            snap.local_point_count = static_cast<uint32_t>(lp.points.size());
            snap.lookahead_distance = lp.lookahead_distance;
            snap.lookahead_x = lp.lookahead_x;
            snap.lookahead_y = lp.lookahead_y;
            snap.target_speed = ct.v_target;
            snap.target_curvature = ct.target_curvature;
            snap.target_radius = ct.target_radius;
            snap.steer_angle = ct.steer_angle;
            snap.wheelbase = wheelbase;
            snap.ts_us = now;

            HilHeader diag_hdr = make_header(MsgType::DIAG_SNAPSHOT, 2, (*seq_counter)++, snap.ts_us);
            // Serialize DiagSnapshot to binary (simplified: skip for now, just send header)
            // TODO: implement full serialization when protocol.hpp is extended
        }

        // Log every 50 iterations (~1 s at 50 Hz)
        if ((*seq_counter) % 50 == 0) {
            std::cout << "[CTRL] pose=(" << pose.x << "," << pose.y << ") v=" << pose.v
                      << " steer=" << ct.steer_angle << " v_target=" << ct.v_target
                      << " gate_hold=" << ct.gate_hold << std::endl;
        }
    });

    scheduler.start();

    // Send initial MAP_REQUEST to map editor (peer_port + 1)
    {
        HilMapRequest req{};
        req.request_id = 1;
        req.ts_us = nowUs();
        HilHeader req_hdr = make_header(MsgType::MAP_REQUEST, 2, 0, req.ts_us);
        auto saved_ip = transport.config().peer_ip;
        auto saved_port = transport.config().peer_port;
        transport.setPeer(peer_ip, static_cast<uint16_t>(peer_port + 1));
        transport.send(req_hdr, &req, sizeof(req));
        transport.setPeer(saved_ip, saved_port);
        std::cout << "[MAP_REQUEST] sent to " << peer_ip << ":" << (peer_port + 1) << std::endl;
    }

    // Wait for RX thread
    while (g_running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "Shutting down..." << std::endl;
    scheduler.stop();
    rx_thread.join();
    mirror.shutdown();
    transport.close();
    return 0;
}
