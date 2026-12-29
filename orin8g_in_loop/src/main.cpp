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
 *   g++ -std=c++17 -O2 -I include -I ../hil_transport/include -I ../hil_core/include
 *       src/main.cpp src/local_path.cpp src/path_planner.cpp
 *       ../hil_transport/src/udp_transport.cpp ../hil_core/src/vehicle_model.cpp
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
#include "hil_core/vehicle_config_loader.hpp"
#include "build_info_generated.hpp"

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

static void printBuildInfo() {
    const char* external_build_info = std::getenv("ORIN_BUILD_INFO");
    std::cout << "[BUILD_INFO] build_id=" << kBuildId
              << " build_time_utc=" << kBuildTimeUtc
              << " git=" << kGitCommit
              << " branch=" << kGitBranch
              << " worktree=" << kGitDirty
              << " target=" << kCompilerTarget
              << " source_sha256=" << kSourceDigest
              << " external_build_info="
              << (external_build_info && *external_build_info ? external_build_info : "not-set")
              << std::endl;
    std::cout << "[BUILD_INFO] Note: the exact final binary SHA256 is recorded in the "
                 "external build-info file and verified before startup."
              << std::endl;
}

std::atomic<bool> g_running{true};
void signalHandler(int) { g_running = false; }

static int64_t nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

static double projectOntoRoute(const std::vector<Waypoint>& wps,
                               double x, double y,
                               double& out_s, uint32_t& out_index) {
    out_s = -1.0;
    out_index = 0;
    if (wps.size() < 2) return 0.0;

    double best_dist2 = 1e18;
    double cum_s = 0.0;
    double prev_s = 0.0;
    for (size_t i = 0; i + 1 < wps.size(); ++i) {
        const double ax = wps[i].x;
        const double ay = wps[i].y;
        const double bx = wps[i + 1].x;
        const double by = wps[i + 1].y;
        const double dx = bx - ax;
        const double dy = by - ay;
        const double seg_len2 = dx * dx + dy * dy;
        double t = 0.0;
        if (seg_len2 > 1e-12) {
            t = ((x - ax) * dx + (y - ay) * dy) / seg_len2;
            if (t < 0.0) t = 0.0;
            if (t > 1.0) t = 1.0;
        }
        const double cx = ax + t * dx;
        const double cy = ay + t * dy;
        const double ex = x - cx;
        const double ey = y - cy;
        const double dist2 = ex * ex + ey * ey;
        if (dist2 < best_dist2) {
            best_dist2 = dist2;
            const double seg_len = std::sqrt(seg_len2);
            out_s = cum_s + t * seg_len;
            out_index = static_cast<uint32_t>(i);
        }
        prev_s = cum_s;
        cum_s += std::sqrt(seg_len2);
    }
    if (wps.size() > 1 && out_s >= 0.0) {
        (void)prev_s;
    }
    return std::sqrt(best_dist2);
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

// ---------------------------------------------------------------------------
// DIAG_SNAPSHOT serialization + send (with full local path point array).
//
// Full version: transmit the fixed HilDiagSnapshot header (pose, lifecycle
// flags, lookahead/control geometry) followed by local_point_count x
// HilDiagPathPoint (ego-frame points). The map editor uses these to draw
// the fixed-scale bottom-left ego-frame comparison view.
//
// `transport` and `mirror` are passed in explicitly so this helper stays a
// free function and does not capture the main-loop state.
// ---------------------------------------------------------------------------
static void sendDiagSnapshot(
    const DiagSnapshot& snap,
    const std::vector<LocalPathPoint>& local_points,
    UdpTransport& transport,
    MirrorSink& mirror,
    std::atomic<uint32_t>& seq_counter)
{
    // Build payload: header + point array.
    const size_t header_size = sizeof(HilDiagSnapshot);
    const size_t point_count = local_points.size();
    const size_t payload_size = header_size + point_count * sizeof(HilDiagPathPoint);
    std::vector<uint8_t> payload(payload_size);

    HilDiagSnapshot wire{};
    wire.pose_x = snap.pose_x;
    wire.pose_y = snap.pose_y;
    wire.pose_theta = snap.pose_theta;
    wire.pose_ts_us = snap.pose_ts_us;
    wire.lifecycle_state = static_cast<uint8_t>(snap.lifecycle);
    wire.map_ready = snap.map_ready ? 1 : 0;
    wire.pose_ready = snap.pose_ready ? 1 : 0;
    wire.pad0 = 0;
    wire.local_point_count = static_cast<uint32_t>(point_count);
    wire.lookahead_distance = snap.lookahead_distance;
    wire.lookahead_x = snap.lookahead_x;
    wire.lookahead_y = snap.lookahead_y;
    wire.target_speed = snap.target_speed;
    wire.target_curvature = snap.target_curvature;
    wire.target_radius = snap.target_radius;
    wire.steer_angle = snap.steer_angle;
    wire.wheelbase = snap.wheelbase;
    wire.ts_us = snap.ts_us;

    std::memcpy(payload.data(), &wire, header_size);
    for (size_t i = 0; i < point_count; ++i) {
        HilDiagPathPoint pt{};
        pt.x_ego = local_points[i].x_ego;
        pt.y_ego = local_points[i].y_ego;
        pt.s_rel = local_points[i].s_rel;
        pt.curvature = local_points[i].curvature;
        std::memcpy(payload.data() + header_size + i * sizeof(HilDiagPathPoint), &pt, sizeof(pt));
    }

    HilHeader hdr = make_header(MsgType::DIAG_SNAPSHOT, 2, seq_counter++, wire.ts_us);
    transport.send(hdr, payload.data(), payload_size);
    mirror.send(hdr, payload.data(), payload_size);
}

int main(int argc, char** argv) {
    std::signal(SIGINT, signalHandler);
    printBuildInfo();

    // Parse arguments
    std::string peer_ip = "172.16.21.250";
    uint16_t peer_port = 5500;
    uint16_t local_port = 5500;
    std::string mirror_ip = "";
    uint16_t mirror_port = 5502;
    double control_freq_hz = 50.0;
    int64_t pose_timeout_ms = 500;
    // Runtime values are loaded from the shared vehicle configuration below.
    // These defaults are only a safety net when the config file is unavailable.
    hil_core::VehicleConfig vehicle_cfg;
    hil_core::CurveSpeedParams curve_cfg;
    hil_core::setDefaultVehicleConfig(vehicle_cfg);
    curve_cfg.a_lat_max = 1.0;
    double wheelbase = vehicle_cfg.wheelbase;
    double max_steer = vehicle_cfg.max_steer;
    double window_back_m = 10.0;
    double window_fwd_m = 60.0;
    double state_mirror_hz = 0.0;
    double planner_preview_min = 4.0;
    double planner_preview_max = 20.0;
    double planner_preview_gain = 1.5;

    if (argc > 1) peer_ip = argv[1];
    if (argc > 2) peer_port = static_cast<uint16_t>(std::stoi(argv[2]));
    if (argc > 3) local_port = static_cast<uint16_t>(std::stoi(argv[3]));
    if (argc > 4) mirror_ip = argv[4];
    if (argc > 5) mirror_port = static_cast<uint16_t>(std::stoi(argv[5]));
    if (argc > 6) control_freq_hz = std::stod(argv[6]);
    // argv 7/8 are optional CLI overrides (0 = use config file value).
    if (argc > 7) { double v = std::stod(argv[7]); if (v > 0.0) wheelbase = v; }
    if (argc > 8) { double v = std::stod(argv[8]); if (v > 0.0) max_steer = v; }
    // Arguments 9-10 are accepted for startup-script compatibility but are not
    // used by the local-path extractor; its window is fixed by the caller.
    if (argc > 11) window_back_m = std::stod(argv[11]);
    if (argc > 12) window_fwd_m = std::stod(argv[12]);
    if (argc > 13) state_mirror_hz = std::stod(argv[13]);

    const char* config_path_env = std::getenv("ORIN_VEHICLE_CONFIG");
    const std::string config_path = config_path_env && *config_path_env
        ? config_path_env : "/home/jetson/vehicle_params.conf";
    if (hil_core::loadVehicleConfig(config_path, vehicle_cfg, curve_cfg,
                                    planner_preview_min, planner_preview_max,
                                    planner_preview_gain)) {
        // Config file provides defaults; CLI overrides (if > 0) win.
        if (!(argc > 7 && std::stod(argv[7]) > 0.0)) wheelbase = vehicle_cfg.wheelbase;
        if (!(argc > 8 && std::stod(argv[8]) > 0.0)) max_steer = vehicle_cfg.max_steer;
    } else {
        std::cerr << "[WARN] failed to load vehicle config: " << config_path
                  << "; using defaults" << std::endl;
    }

    if (wheelbase <= 0.0 || max_steer <= 0.0 || max_steer > M_PI / 2.0 ||
        window_back_m < 0.0 || window_fwd_m <= 0.0) {
        std::cerr << "Invalid vehicle/window configuration" << std::endl;
        return 1;
    }

    std::cout << "=== orin8g_in_loop: HiL lower-computer (no vehicle model) ===" << std::endl;
    std::cout << "Peer: " << peer_ip << ":" << peer_port << std::endl;
    std::cout << "Local port: " << local_port << std::endl;
    std::cout << "Control freq: " << control_freq_hz << " Hz" << std::endl;
    std::cout << "Vehicle: wheelbase=" << wheelbase << " m max_steer=" << max_steer
              << " rad (" << max_steer * 180.0 / M_PI << " deg)" << std::endl;
    std::cout << "Config: " << config_path
              << " a_lat_max=" << curve_cfg.a_lat_max
              << " preview=[gain=" << planner_preview_gain
              << " min=" << planner_preview_min
              << " max=" << planner_preview_max << "]" << std::endl;
    std::cout << "Local window: back=" << window_back_m << " m fwd=" << window_fwd_m << " m"
              << std::endl;
    std::cout << "State mirror: "
              << (state_mirror_hz > 0.0 ? std::to_string(state_mirror_hz) + " Hz" : "control rate")
              << std::endl;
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
    PathPlannerConfig planner_cfg;
    planner_cfg.wheelbase = wheelbase;
    planner_cfg.max_steer = max_steer;
    planner_cfg.a_lat_max = curve_cfg.a_lat_max;
    planner_cfg.preview_gain = planner_preview_gain;
    planner_cfg.preview_min_m = planner_preview_min;
    planner_cfg.preview_max_m = planner_preview_max;
    PathPlanner path_planner(planner_cfg);

    // Shared state for control thread
    auto lifecycle = std::make_shared<std::atomic<LifecycleState>>(LifecycleState::WAIT_MAP);
    auto map_ready = std::make_shared<std::atomic<bool>>(false);
    auto pose_ready = std::make_shared<std::atomic<bool>>(false);
    auto last_diag_send = std::make_shared<std::atomic<int64_t>>(0);
    auto last_state_mirror_us = std::make_shared<std::atomic<int64_t>>(0);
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

        // ---- Lifecycle state machine ----
        // WAIT_MAP  : no valid global route yet
        // WAIT_POSE : route ready, but no fresh POSE_CMD within timeout
        // ACTIVE    : route + fresh pose, running the control loop
        // STALE     : anything broke mid-run (invalid local path, lost input)
        //
        // In every non-ACTIVE state we emit a zero CONTROL_CMD (accel=0,
        // steer=0, gear=0) so the upper computer always sees a deterministic
        // "do nothing" command instead of a stale last value.
        bool pose_ok = false;
        InjectedPose pose;
        if (pose_injector.get(pose, now, pose_timeout_ms * 1000)) {
            pose_ok = true;
        }

        auto route = route_store.current();
        bool route_ok = route && route->valid;

        LifecycleState state;
        if (!route_ok) {
            state = LifecycleState::WAIT_MAP;
        } else if (!pose_ok) {
            state = LifecycleState::WAIT_POSE;
        } else {
            state = LifecycleState::ACTIVE;
        }
        lifecycle->store(state);

        // Helper: emit a safe zero command and (optionally) a diag snapshot.
        auto emit_safe = [&](LifecycleState st, const DiagSnapshot* base) {
            HilControlCmd safe{};
            safe.accel = 0.0;
            safe.steer = 0.0;
            safe.gear = 0.0;
            safe.ts_us = now;
            HilHeader safe_hdr = make_header(MsgType::CONTROL_CMD, 2, (*seq_counter)++, safe.ts_us);
            transport.send(safe_hdr, &safe, sizeof(safe));
            mirror.send(safe_hdr, &safe, sizeof(safe));

            int64_t diag_interval_us = 100000;  // 10 Hz
            if (now - last_diag_send->load() >= diag_interval_us) {
                last_diag_send->store(now);
                DiagSnapshot snap;
                if (base) {
                    snap = *base;
                }
                snap.lifecycle = st;
                snap.map_ready = route_ok;
                snap.pose_ready = pose_ok;
                snap.ts_us = now;
                sendDiagSnapshot(snap, {}, transport, mirror, *seq_counter);
            }
        };

        if (state != LifecycleState::ACTIVE) {
            emit_safe(state, nullptr);
            return;
        }

        // Extract local path. The shared config uses a speed-adaptive preview:
        // preview = clamp(gain * v + min, max), matching the Docker-side
        // lookahead convention without maintaining a second fixed-time model.
        double lookahead_distance = std::clamp(
            planner_cfg.preview_gain * std::fabs(pose.v) + planner_cfg.preview_min_m,
            planner_cfg.preview_min_m,
            planner_cfg.preview_max_m);

        LocalPath lp = local_path_extractor.extract(
            route->waypoints,
            pose.x, pose.y, pose.theta,
            lookahead_distance,
            window_back_m, window_fwd_m
        );

        if (!lp.valid) {
            lifecycle->store(LifecycleState::STALE);
            DiagSnapshot stale;
            stale.pose_x = pose.x;
            stale.pose_y = pose.y;
            stale.pose_theta = pose.theta;
            stale.pose_ts_us = pose.ts_us;
            emit_safe(LifecycleState::STALE, &stale);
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

        // Build and send DIAG_SNAPSHOT at lower rate (10 Hz).
        // Full version: header + lookahead/control geometry + local path
        // point array (ego frame) for the editor's bottom-left comparison view.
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

            sendDiagSnapshot(snap, lp.points, transport, mirror, *seq_counter);
        }

        // Log every 50 iterations (~1 s at 50 Hz)
        if ((*seq_counter) % 50 == 0) {
            std::cout << "[CTRL] pose=(" << pose.x << "," << pose.y << ") v=" << pose.v
                      << " steer=" << ct.steer_angle << " v_target=" << ct.v_target
                      << " gate_hold=" << ct.gate_hold << std::endl;
        }

        // Mirror the lower computer's current state for map-editor comparison.
        // This is deliberately not fed back into the control loop; it only lets
        // the NUC compare Docker reference state and Orin decision state.
        const int64_t state_period_us = state_mirror_hz > 0.0
            ? static_cast<int64_t>(1000000.0 / state_mirror_hz)
            : 0;
        if (state_period_us == 0 ||
            now - last_state_mirror_us->load() >= state_period_us) {
            last_state_mirror_us->store(now);
            HilVehicleState vs{};
            vs.x = pose.x;
            vs.y = pose.y;
            vs.theta = pose.theta;
            vs.v = pose.v;
            vs.delta = ct.steer_angle;
            vs.gear = cmd.gear;
            vs.beta = 0.0;
            vs.ts_us = now;
            vs.s = lp.projected_s;
            vs.waypoint_index = lp.projected_idx;
            vs.flags = (lp.valid && lp.projected_s >= 0.0) ? 1u : 0u;

            HilHeader vs_hdr = make_header(MsgType::VEHICLE_STATE, 2, (*seq_counter)++, vs.ts_us);
            transport.send(vs_hdr, &vs, sizeof(vs));
            mirror.send(vs_hdr, &vs, sizeof(vs));
        }
    });

    scheduler.start();

    // Periodically send MAP_REQUEST to map editor until route is received.
    // This removes startup ordering dependency: the test harness can start
    // listening after Orin boots, and Orin will retry every 1 s.
    std::thread map_req_thread([&]() {
        HilMapRequest req{};
        req.request_id = 1;
        uint32_t retry = 0;
        while (g_running && !route_store.valid()) {
            req.ts_us = nowUs();
            HilHeader req_hdr = make_header(MsgType::MAP_REQUEST, 2, retry, req.ts_us);
            transport.setPeer(peer_ip, static_cast<uint16_t>(peer_port + 1));
            transport.send(req_hdr, &req, sizeof(req));
            transport.setPeer(peer_ip, peer_port);
            if (retry < 3 || retry % 5 == 0) {
                std::cout << "[MAP_REQUEST] sent (retry=" << retry
                          << ") to " << peer_ip << ":" << (peer_port + 1) << std::endl;
            }
            ++retry;
            for (int i = 0; i < 10 && g_running && !route_store.valid(); ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        if (route_store.valid()) {
            std::cout << "[MAP_REQUEST] route received after " << retry << " retries" << std::endl;
        }
    });

    // Wait for RX thread
    while (g_running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "Shutting down..." << std::endl;
    scheduler.stop();
    if (map_req_thread.joinable()) map_req_thread.join();
    rx_thread.join();
    mirror.shutdown();
    transport.close();
    return 0;
}
