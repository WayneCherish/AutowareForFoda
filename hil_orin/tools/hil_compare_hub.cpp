/**
 * hil_compare_hub: synchronized Docker<->Orin trajectory comparison harness.
 *
 * Listens on a single UDP port (default 5502, the comparison mirror) that both
 * sides copy their VEHICLE_STATE into:
 *   - Docker hil_gateway mirrors its simulated VEHICLE_STATE (source_id=1)
 *   - Orin hil_orin mirrors its real VEHICLE_STATE (source_id=2)
 * It also records the reference GLOBAL_TRAJ (source_id=1) both sides run.
 *
 * Both sides report the same field `s` (arc-length on the shared map), so we
 * pair each Orin sample with the nearest Docker sample at the same `s` and
 * measure lateral / heading / speed differences. This removes the old
 * arrival-order comparison that produced bogus "several meter FAIL" numbers.
 *
 * Build (on NUC, x86_64):
 *   g++ -std=c++17 -O2 -I hil_core/include -I hil_transport/include \
 *     hil_orin/tools/hil_compare_hub.cpp hil_core/src/consistency.cpp \
 *     hil_transport/src/udp_transport.cpp -o hil_compare_hub -lpthread
 *
 * Usage:
 *   ./hil_compare_hub [local_port] [duration_s] [threshold_m]
 */
#include "hil_transport/transport.hpp"
#include "hil_transport/protocol.hpp"
#include "hil_transport/codec.hpp"
#include "hil_core/types.hpp"
#include "hil_core/consistency.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace hil_transport;
using namespace hil_core;

std::atomic<bool> g_running{true};
void onSignal(int) { g_running = false; }

static double wrapPi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

// Project a point onto the reference polyline: signed lateral (m), arc-length
// (m), and reference heading (rad). Positive lateral = left of reference.
static bool projectOntoPolyline(
    const std::vector<TrajPoint>& ref, double px, double py,
    double& out_lateral, double& out_s, double& out_heading)
{
    if (ref.size() < 2) return false;
    double best_dist2 = 1e18;
    double best_lateral = 0.0, best_s = 0.0, best_heading = 0.0;
    double cum_s = 0.0;
    for (size_t i = 0; i + 1 < ref.size(); ++i) {
        const double ax = ref[i].x, ay = ref[i].y;
        const double bx = ref[i + 1].x, by = ref[i + 1].y;
        const double dx = bx - ax, dy = by - ay;
        const double seg_len2 = dx * dx + dy * dy;
        double t = 0.0;
        if (seg_len2 > 1e-12) {
            t = ((px - ax) * dx + (py - ay) * dy) / seg_len2;
            if (t < 0.0) t = 0.0;
            if (t > 1.0) t = 1.0;
        }
        const double cx = ax + t * dx, cy = ay + t * dy;
        const double ex = px - cx, ey = py - cy;
        const double dist2 = ex * ex + ey * ey;
        if (dist2 < best_dist2) {
            best_dist2 = dist2;
            const double seg_len = std::sqrt(seg_len2);
            best_lateral = (seg_len > 1e-9) ? ((dx / seg_len) * ey - (dy / seg_len) * ex) : 0.0;
            best_s = cum_s + t * seg_len;
            best_heading = std::atan2(dy, dx);
        }
        cum_s += std::sqrt(seg_len2);
    }
    out_lateral = best_lateral;
    out_s = best_s;
    out_heading = best_heading;
    return true;
}

struct Sample {
    uint16_t source_id{0};
    double x{0.0}, y{0.0}, theta{0.0}, v{0.0}, delta{0.0};
    double s{-1.0};
    double lateral{0.0};
    int64_t ts_us{0};
};

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    uint16_t local_port = 5502;
    double duration_s = 0.0;
    double threshold_m = 0.10;
    if (argc > 1) local_port = static_cast<uint16_t>(std::stoi(argv[1]));
    if (argc > 2) duration_s = std::stod(argv[2]);
    if (argc > 3) threshold_m = std::stod(argv[3]);

    TransportConfig config;
    config.local_ip = "0.0.0.0";
    config.local_port = local_port;
    config.peer_ip = "127.0.0.1";
    config.peer_port = local_port;
    config.source_id = 9;
    UdpTransport transport(config);
    if (!transport.is_open()) {
        std::cerr << "[hub] bind failed on port " << local_port << ": "
                  << transport.error_string() << std::endl;
        return 1;
    }

    std::cout << "=== hil_compare_hub (synchronized by arc-length s) ===" << std::endl;
    std::cout << "Listening on 0.0.0.0:" << local_port << std::endl;
    std::cout << "Threshold: " << threshold_m << " m lateral" << std::endl;
    if (duration_s > 0.0) std::cout << "Duration: " << duration_s << " s" << std::endl;
    std::cout.flush();

    std::vector<TrajPoint> reference;
    std::vector<Sample> docker_states;
    std::vector<Sample> orin_states;
    uint32_t n_global = 0, n_docker = 0, n_orin = 0, n_other = 0;

    const auto t_start = std::chrono::steady_clock::now();
    std::vector<uint8_t> buf(1 << 20);
    ChunkReassembler reassembler;

    while (g_running) {
        if (duration_s > 0.0) {
            double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t_start).count();
            if (elapsed >= duration_s) break;
        }
        HilHeader header{};
        size_t payload_len = 0;
        if (!transport.recv(header, buf.data(), buf.size(), payload_len)) {
            continue;
        }
        auto result = reassembler.feed(header, buf.data(), payload_len);
        if (result.is_chunked && !result.complete) continue;
        const uint8_t* eff = result.payload.data();
        size_t eff_len = result.payload.size();
        MsgType mt = static_cast<MsgType>(result.msg_type);

        if (mt == MsgType::GLOBAL_TRAJ && eff_len >= sizeof(HilGlobalTraj)) {
            HilGlobalTraj gh{};
            std::memcpy(&gh, eff, sizeof(gh));
            const size_t needed = sizeof(HilGlobalTraj) +
                static_cast<size_t>(gh.count) * sizeof(HilTrajPoint);
            if (eff_len >= needed && gh.count > 0 && gh.count < 200000) {
                reference.clear();
                reference.reserve(gh.count);
                for (uint32_t i = 0; i < gh.count; ++i) {
                    HilTrajPoint pt{};
                    std::memcpy(&pt, eff + sizeof(HilGlobalTraj) +
                                 i * sizeof(HilTrajPoint), sizeof(pt));
                    TrajPoint wp;
                    wp.t = pt.t; wp.x = pt.x; wp.y = pt.y;
                    wp.theta = pt.theta; wp.v = pt.v; wp.delta = pt.delta;
                    wp.gear_reverse = (pt.gear_reverse != 0);
                    reference.push_back(wp);
                }
                ++n_global;
                std::cout << "[GLOBAL_TRAJ] #" << n_global << " " << reference.size()
                          << " pts (interval " << gh.interval_m << " m)" << std::endl;
                std::cout.flush();
            }
        } else if (mt == MsgType::VEHICLE_STATE && eff_len >= sizeof(HilVehicleState)) {
            HilVehicleState st{};
            std::memcpy(&st, eff, sizeof(st));
            Sample smp;
            smp.source_id = header.source_id;
            smp.x = st.x; smp.y = st.y; smp.theta = st.theta;
            smp.v = st.v; smp.delta = st.delta; smp.ts_us = st.ts_us;
            if ((st.flags & 1u) && st.s >= 0.0) smp.s = st.s;
            if (!reference.empty()) {
                double lat = 0.0, sp = 0.0, head = 0.0;
                if (projectOntoPolyline(reference, smp.x, smp.y, lat, sp, head)) {
                    smp.lateral = lat;
                    if (smp.s < 0.0) smp.s = sp;
                }
            }
            if (header.source_id == 1) { docker_states.push_back(smp); ++n_docker; }
            else if (header.source_id == 2) { orin_states.push_back(smp); ++n_orin; }
            else { ++n_other; }
            const uint32_t total = n_docker + n_orin;
            if (total % 50 == 1) {
                std::printf("[STATE] docker=%u orin=%u | last(%s) s=%.1f x=%.2f y=%.2f v=%.2f lat=%+.3f\n",
                    n_docker, n_orin, header.source_id == 1 ? "docker" : "orin",
                    smp.s, smp.x, smp.y, smp.v, smp.lateral);
                std::cout.flush();
            }
        } else {
            ++n_other;
        }
    }

    // Pairing strategy: the shared map is a CLOSED LOOP (start == end point), so
    // a global geometric nearest-point projection (Orin's findNearest) is ambiguous
    // near the start/end junction: the same physical location can be reported as
    // s~0 by one side and s~2468 by the other. Docker's progress, by contrast, is
    // monotonic (bounded forward search), so its s is unambiguous. Pairing purely by
    // |ds| therefore fails on the loop even when both cars are physically co-located.
    //
    // Fix: pair by 2D WORLD POSITION proximity (unambiguous on a loop), then compare
    // lateral / heading / speed at the matched point. Arc-length s is still projected
    // onto the shared reference and reported for diagnostics. The position tolerance
    // bounds how far apart the two cars may be and still count as "the same point".
    const double pos_pair_tol_m = 1.0;   // max world-distance between matched samples
    struct PairRow {
        double s;
        double orin_lat, docker_lat, orin_theta, docker_theta, orin_v, docker_v;
        double lateral_delta, heading_delta, speed_delta;
        double pos_dist;
        double orin_x, orin_y, docker_x, docker_y;
    };
    std::vector<PairRow> rows;
    for (const auto& o : orin_states) {
        const Sample* best = nullptr;
        double best_d2 = 1e18;
        for (const auto& d : docker_states) {
            const double dx = d.x - o.x;
            const double dy = d.y - o.y;
            const double d2 = dx * dx + dy * dy;
            if (d2 < best_d2) { best_d2 = d2; best = &d; }
        }
        if (!best) continue;
        const double pos_dist = std::sqrt(best_d2);
        if (pos_dist > pos_pair_tol_m) continue;
        PairRow r;
        // Report arc-length at the matched physical point (use Orin's projected s when
        // valid, else Docker's; both are projections onto the same reference polyline).
        r.s = (o.s >= 0.0) ? o.s : best->s;
        r.orin_lat = o.lateral; r.docker_lat = best->lateral;
        r.orin_theta = o.theta; r.docker_theta = best->theta;
        r.orin_v = o.v; r.docker_v = best->v;
        r.lateral_delta = o.lateral - best->lateral;
        r.heading_delta = wrapPi(o.theta - best->theta);
        r.speed_delta = o.v - best->v;
        r.pos_dist = pos_dist;
        r.orin_x = o.x; r.orin_y = o.y;
        r.docker_x = best->x; r.docker_y = best->y;
        rows.push_back(r);
    }

    std::cout << "\n========== HIL COMPARE REPORT (Docker vs Orin, paired by world position) ==========" << std::endl;
    std::cout << "GLOBAL_TRAJ received : " << n_global << std::endl;
    std::cout << "Docker states (src=1): " << n_docker << std::endl;
    std::cout << "Orin   states (src=2): " << n_orin << std::endl;
    std::cout << "Other msgs           : " << n_other << std::endl;
    std::cout << "Reference points     : " << reference.size() << std::endl;
    std::cout << "Paired samples (pos<=" << pos_pair_tol_m << " m): " << rows.size() << std::endl;

    if (rows.empty()) {
        std::cout << "\n[WARN] No synchronized Docker/Orin pairs." << std::endl;
        std::cout << "  - Docker states=0? gateway mirror not enabled or odom silent." << std::endl;
        std::cout << "  - Orin states=0?   hil_orin mirror_ip not set or not running." << std::endl;
        std::cout << "  - Both non-zero but no overlap within " << pos_pair_tol_m
                  << " m? different speed / start point / path." << std::endl;
        std::cout.flush();
        transport.close();
        return 2;
    }

    double lat_sum2 = 0, lat_max = 0, head_sum2 = 0, head_max = 0, spd_sum2 = 0, spd_max = 0;
    for (const auto& r : rows) {
        lat_sum2 += r.lateral_delta * r.lateral_delta;
        lat_max = std::max(lat_max, std::fabs(r.lateral_delta));
        head_sum2 += r.heading_delta * r.heading_delta;
        head_max = std::max(head_max, std::fabs(r.heading_delta));
        spd_sum2 += r.speed_delta * r.speed_delta;
        spd_max = std::max(spd_max, std::fabs(r.speed_delta));
    }
    const size_t cnt = rows.size();
    double lat_rms = std::sqrt(lat_sum2 / cnt);
    double head_rms = std::sqrt(head_sum2 / cnt);
    double spd_rms = std::sqrt(spd_sum2 / cnt);

    std::cout << "\n-- Docker vs Orin deviation at matched arc-length --" << std::endl;
    std::printf("  samples        : %zu\n", cnt);
    std::printf("  lateral RMS    : %.4f m\n", lat_rms);
    std::printf("  lateral max    : %.4f m\n", lat_max);
    std::printf("  heading RMS    : %.4f rad (%.2f deg)\n", head_rms, head_rms * 180.0 / M_PI);
    std::printf("  heading max    : %.4f rad (%.2f deg)\n", head_max, head_max * 180.0 / M_PI);
    std::printf("  speed RMS      : %.4f m/s\n", spd_rms);
    std::printf("  speed max      : %.4f m/s\n", spd_max);
    std::printf("  threshold      : %.3f m lateral\n", threshold_m);
    std::printf("  RESULT         : %s\n", lat_rms < threshold_m ? "PASS" : "FAIL");

    {
        std::ofstream csv("/tmp/hil_compare.csv");
        if (csv) {
            csv << "s,orin_x,orin_y,orin_theta,orin_v,orin_lat,"
                << "docker_x,docker_y,docker_theta,docker_v,docker_lat,"
                << "lateral_delta,heading_delta,speed_delta,pos_dist\n";
            for (const auto& r : rows) {
                csv << r.s
                    << "," << r.orin_x << "," << r.orin_y << ","
                    << r.orin_theta << "," << r.orin_v << "," << r.orin_lat
                    << "," << r.docker_x << "," << r.docker_y << ","
                    << r.docker_theta << "," << r.docker_v << "," << r.docker_lat
                    << "," << r.lateral_delta << "," << r.heading_delta << "," << r.speed_delta
                    << "," << r.pos_dist
                    << "\n";
            }
            std::cout << "\nCSV written: /tmp/hil_compare.csv (" << rows.size() << " rows)" << std::endl;
        }
    }
    std::cout.flush();
    transport.close();
    return 0;
}
