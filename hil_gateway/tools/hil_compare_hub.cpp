#include "hil_transport/codec.hpp"
#include "hil_transport/protocol.hpp"

#include <arpa/inet.h>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>
#include <cstdint>

namespace {

volatile std::sig_atomic_t g_running = 1;

void handleSignal(int) { g_running = 0; }

// Emit one framed packet to stdout: [uint32 LE total_len][HilHeader][payload]
// The Python mcap_recorder.py reads these frames and writes a proper MCAP file.
void emitFrame(const uint8_t* raw, size_t raw_len) {
  const uint32_t len = static_cast<uint32_t>(raw_len);
  uint8_t prefix[4] = {
    static_cast<uint8_t>(len & 0xff),
    static_cast<uint8_t>((len >> 8) & 0xff),
    static_cast<uint8_t>((len >> 16) & 0xff),
    static_cast<uint8_t>((len >> 24) & 0xff),
  };
  fwrite(prefix, 1, 4, stdout);
  fwrite(raw, 1, raw_len, stdout);
  fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "Usage: " << argv[0]
              << " <listen_port> [--stats-seconds N]\n"
              << "Packets are written to stdout as framed HiL datagrams.\n"
              << "Pipe into mcap_recorder.py to produce an MCAP file.\n"
              << "Example: " << argv[0]
              << " 5503 | python3 mcap_recorder.py /tmp/hil_compare.mcap\n";
    return 2;
  }
  const int port = std::atoi(argv[1]);
  int stats_seconds = 5;
  for (int i = 2; i < argc - 1; ++i) {
    if (std::string(argv[i]) == "--stats-seconds") stats_seconds = std::atoi(argv[i + 1]);
  }
  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) { perror("socket"); return 1; }
  int reuse = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    perror("bind"); close(fd); return 1;
  }

  std::cerr << "[hil_compare_hub] listening on 0.0.0.0:" << port
            << " (framed packets -> stdout)\n";
  std::vector<uint8_t> buf(65536);
  uint64_t packet_count = 0;
  uint64_t state_count = 0;
  uint64_t control_count = 0;
  uint64_t diag_count = 0;
  uint64_t invalid_count = 0;
  auto stats_start = std::chrono::steady_clock::now();

  while (g_running) {
    sockaddr_in sender{};
    socklen_t sender_len = sizeof(sender);
    const ssize_t n = recvfrom(fd, buf.data(), buf.size(), 0,
                               reinterpret_cast<sockaddr*>(&sender), &sender_len);
    if (n <= 0) continue;
    hil_transport::HilHeader hdr{};
    const void* payload = nullptr;
    size_t payload_len = 0;
    if (!hil_transport::decode(buf.data(), static_cast<size_t>(n), hdr, &payload, payload_len)) {
      ++invalid_count;
      continue;
    }
    emitFrame(buf.data(), static_cast<size_t>(n));
    ++packet_count;
    if (hdr.msg_type == static_cast<uint16_t>(hil_transport::MsgType::VEHICLE_STATE)) ++state_count;
    if (hdr.msg_type == static_cast<uint16_t>(hil_transport::MsgType::CONTROL_CMD)) ++control_count;
    if (hdr.msg_type == static_cast<uint16_t>(hil_transport::MsgType::DIAG_SNAPSHOT)) ++diag_count;

    const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
      std::chrono::steady_clock::now() - stats_start).count();
    if (elapsed >= stats_seconds) {
      std::cout << "[hil_compare_hub] packets=" << packet_count
                << " vehicle_state=" << state_count
                << " control_cmd=" << control_count
                << " diag=" << diag_count
                << " invalid=" << invalid_count << std::endl;
      stats_start = std::chrono::steady_clock::now();
    }
  }

  close(fd);
  std::cerr << "[hil_compare_hub] stopped packets=" << packet_count
            << " vehicle_state=" << state_count
            << " control_cmd=" << control_count
            << " diag=" << diag_count
            << " invalid=" << invalid_count << std::endl;
  return 0;
}
