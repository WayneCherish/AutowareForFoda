#include "hil_transport/transport.hpp"
#include "hil_transport/protocol.hpp"
#include "hil_transport/codec.hpp"
#include <iostream>
#include <string>
#include <cstdlib>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>

using namespace hil_transport;

std::atomic<bool> g_running{true};
void onSignal(int) { g_running = false; }

// Minimal SPEED_CMD injector for headless HiL verification.
// Usage: hil_speed_sender <orin_ip> <orin_port> <target_speed_mps> [period_ms]
int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    std::string orin_ip = "127.0.0.1";
    uint16_t orin_port = 5500;
    double target_speed = 6.0;
    int period_ms = 200;
    if (argc > 1) orin_ip = argv[1];
    if (argc > 2) orin_port = static_cast<uint16_t>(std::atoi(argv[2]));
    if (argc > 3) target_speed = std::atof(argv[3]);
    if (argc > 4) period_ms = std::atoi(argv[4]);

    TransportConfig config;
    config.local_ip = "0.0.0.0";
    config.local_port = 0;  // ephemeral
    config.peer_ip = orin_ip;
    config.peer_port = orin_port;
    config.source_id = 1;  // gateway
    UdpTransport transport(config);
    if (!transport.is_open()) {
        std::cerr << "[speed_sender] open failed: " << transport.error_string() << std::endl;
        return 1;
    }

    std::cout << "[speed_sender] Sending SPEED_CMD target=" << target_speed
              << " m/s to " << orin_ip << ":" << orin_port
              << " every " << period_ms << " ms" << std::endl;

    uint32_t seq = 0;
    while (g_running) {
        HilSpeedCmd cmd{};
        cmd.target_speed = target_speed;
        cmd.enable = 1;
        cmd.ts_us = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now().time_since_epoch()).count();
        HilHeader hdr = make_header(MsgType::SPEED_CMD, 1, seq++, cmd.ts_us);
        transport.send(hdr, &cmd, sizeof(cmd));
        std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
    }
    transport.close();
    return 0;
}
