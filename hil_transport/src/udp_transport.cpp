#include "hil_transport/transport.hpp"
#include "hil_transport/codec.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <vector>
#include <iostream>

namespace hil_transport {

UdpTransport::UdpTransport(const TransportConfig& config)
    : socket_fd_(-1), config_(config) {
    if (!init_socket()) {
        std::cerr << "Failed to initialize UDP socket: " << last_error_ << std::endl;
    }
}

UdpTransport::~UdpTransport() {
    close();
}

bool UdpTransport::init_socket() {
    socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_fd_ < 0) {
        last_error_ = "socket() failed: " + std::string(strerror(errno));
        return false;
    }

    // Enlarge the UDP receive buffer so a burst of chunked GLOBAL_TRAJ datagrams
    // (e.g. 22 x 28 KiB ~ 616 KiB for a 12k-point route) is not dropped while
    // the application drains the socket. The kernel caps SO_RCVBUF at
    // net.core.rmem_max (typically 4 MiB) and doubles the requested value; we
    // request the max and also try to raise the sysctl when permitted.
    {
        // Best-effort: raise the system max so our request is not clamped.
        // Ignored when not permitted (non-root).
        FILE* f = fopen("/proc/sys/net/core/rmem_max", "w");
        if (f) { fprintf(f, "16777216\n"); fclose(f); }
        int rcvbuf = 8 * 1024 * 1024;  // 8 MiB request (kernel may clamp)
        setsockopt(socket_fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
        int sndbuf = 1024 * 1024;      // 1 MiB send buffer
        setsockopt(socket_fd_, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    }
    
    sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_port = htons(config_.local_port);
    local_addr.sin_addr.s_addr = inet_addr(config_.local_ip.c_str());
    
    // Allow address reuse so that compare_hub can bind to the same port that
    // hil_gateway uses as a source socket (common when mirror_ip=127.0.0.1).
    int reuse = 1;
    setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    
    if (bind(socket_fd_, (sockaddr*)&local_addr, sizeof(local_addr)) < 0) {
        last_error_ = "bind() failed: " + std::string(strerror(errno));
        close();
        return false;
    }
    
    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 100000;
    setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    
    return true;
}

bool UdpTransport::send(const HilHeader& header, const void* payload, size_t payload_len) {
    if (socket_fd_ < 0) {
        last_error_ = "socket not initialized";
        return false;
    }
    
    // Encode into single buffer (header + payload) for atomic datagram send
    auto buffer = encode(header, payload, payload_len);
    
    sockaddr_in peer_addr{};
    peer_addr.sin_family = AF_INET;
    peer_addr.sin_port = htons(config_.peer_port);
    peer_addr.sin_addr.s_addr = inet_addr(config_.peer_ip.c_str());
    
    // Single sendto() for complete message (header + payload together)
    ssize_t sent = sendto(socket_fd_, buffer.data(), buffer.size(), 0,
                          (sockaddr*)&peer_addr, sizeof(peer_addr));
    if (sent != static_cast<ssize_t>(buffer.size())) {
        last_error_ = "sendto() failed: " + std::string(strerror(errno));
        return false;
    }
    
    return true;
}

bool UdpTransport::recv(HilHeader& header, void* payload, size_t max_len, size_t& recv_len) {
    if (socket_fd_ < 0) {
        last_error_ = "socket not initialized";
        return false;
    }
    
    recv_len = 0;
    
    // Read complete datagram into buffer (header + payload together)
    std::vector<uint8_t> buffer(config_.max_payload_size + sizeof(HilHeader));
    sockaddr_in sender_addr{};
    socklen_t addr_len = sizeof(sender_addr);
    
    ssize_t received = recvfrom(socket_fd_, buffer.data(), buffer.size(), 0,
                                (sockaddr*)&sender_addr, &addr_len);
    if (received <= 0) {
        last_error_ = "recvfrom() failed: " + std::string(strerror(errno));
        return false;
    }

    // Record the sender so callers (e.g. MapRequestServer) can reply to the
    // actual requester instead of a hard-coded address.
    char ip_buf[INET_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET, &sender_addr.sin_addr, ip_buf, sizeof(ip_buf));
    last_sender_ip_ = ip_buf;
    last_sender_port_ = ntohs(sender_addr.sin_port);
    
    // Decode header + payload from single buffer
    const void* payload_ptr = nullptr;
    size_t payload_size = 0;
    if (!decode(buffer.data(), static_cast<size_t>(received), header, &payload_ptr, payload_size)) {
        last_error_ = "decode() failed: invalid magic or truncated message";
        return false;
    }
    
    // Copy payload to caller buffer if needed
    if (payload_size > 0) {
        if (!payload) {
            last_error_ = "payload present but buffer not provided";
            return false;
        }
        if (payload_size > max_len) {
            last_error_ = "payload buffer too small";
            return false;
        }
        std::memcpy(payload, payload_ptr, payload_size);
        recv_len = payload_size;
    }
    
    return true;
}

void UdpTransport::close() {
    if (socket_fd_ >= 0) {
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
}

}  // namespace hil_transport
