#pragma once
#include <string>
#include <memory>
#include <functional>
#include "protocol.hpp"

namespace hil_transport {

// Transport configuration
struct TransportConfig {
    std::string local_ip = "0.0.0.0";
    uint16_t local_port = 5500;
    std::string peer_ip = "127.0.0.1";
    uint16_t peer_port = 5500;
    uint16_t source_id = 1;
    uint32_t max_payload_size = 65536;
};

// Abstract transport interface (for future TCP/shared memory/DDS extensions)
class ITransport {
public:
    virtual ~ITransport() = default;
    
    virtual bool send(const HilHeader& header, const void* payload, size_t payload_len) = 0;
    virtual bool recv(HilHeader& header, void* payload, size_t max_len, size_t& recv_len) = 0;
    virtual void close() = 0;
    
    virtual bool is_open() const = 0;
    virtual std::string error_string() const = 0;

    // Address of the most recent sender (populated by recv). Empty when no
    // packet has been received yet or on non-UDP transports.
    virtual std::string last_sender_ip() const = 0;
    virtual uint16_t last_sender_port() const = 0;
};

// UDP transport implementation
class UdpTransport : public ITransport {
public:
    explicit UdpTransport(const TransportConfig& config);
    ~UdpTransport() override;
    
    bool send(const HilHeader& header, const void* payload, size_t payload_len) override;
    bool recv(HilHeader& header, void* payload, size_t max_len, size_t& recv_len) override;
    void close() override;
    
    bool is_open() const override { return socket_fd_ >= 0; }
    std::string error_string() const override { return last_error_; }

    std::string last_sender_ip() const override { return last_sender_ip_; }
    uint16_t last_sender_port() const override { return last_sender_port_; }
    
    // Access / mutate the peer address so a single socket can address multiple
    // endpoints (e.g. send MAP_REQUEST to the map editor on peer_port+1, then
    // restore peer_port for VEHICLE_STATE replies) without rebinding.
    const TransportConfig& config() const { return config_; }
    void setPeer(const std::string& ip, uint16_t port) {
        config_.peer_ip = ip;
        config_.peer_port = port;
    }

    // Sequence number management
    uint32_t next_seq() { return ++seq_counter_; }
    void reset_seq() { seq_counter_ = 0; }

private:
    int socket_fd_;
    TransportConfig config_;
    std::string last_error_;
    uint32_t seq_counter_ = 0;
    std::string last_sender_ip_;
    uint16_t last_sender_port_ = 0;
    
    bool init_socket();
};

}  // namespace hil_transport
