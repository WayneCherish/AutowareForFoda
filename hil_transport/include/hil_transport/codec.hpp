#pragma once
#include <vector>
#include <cstring>
#include "protocol.hpp"

namespace hil_transport {

// Packet statistics for loss/reorder detection
struct PacketStats {
    uint32_t sent = 0;
    uint32_t received = 0;
    uint32_t lost = 0;
    uint32_t duplicated = 0;
    uint32_t out_of_order = 0;
    uint32_t invalid = 0;
    uint32_t last_seq = 0;
    bool has_last_seq = false;
    
    void record_sent() { ++sent; }
    void record_received(uint32_t seq) {
        ++received;
        if (has_last_seq) {
            if (seq == last_seq) {
                ++duplicated;
            } else if (seq > last_seq) {
                uint32_t gap = seq - last_seq - 1;
                lost += gap;
                ++out_of_order;
            } else {
                ++out_of_order;
            }
        }
        last_seq = seq;
        has_last_seq = true;
    }
    void record_invalid() { ++invalid; }
    
    double loss_rate() const {
        return sent > 0 ? static_cast<double>(lost) / sent : 0.0;
    }
    
    void reset() { *this = PacketStats{}; }
};

// Encode a message into a buffer (header + payload)
inline std::vector<uint8_t> encode(const HilHeader& header, const void* payload, size_t payload_len) {
    HilHeader hdr = header;
    hdr.payload_len = static_cast<uint16_t>(payload_len);
    std::vector<uint8_t> buffer(sizeof(HilHeader) + payload_len);
    std::memcpy(buffer.data(), &hdr, sizeof(HilHeader));
    if (payload_len > 0 && payload) {
        std::memcpy(buffer.data() + sizeof(HilHeader), payload, payload_len);
    }
    return buffer;
}

// Decode a message from a buffer
inline bool decode(const uint8_t* buffer, size_t buffer_len, HilHeader& header, const void** payload, size_t& payload_len) {
    if (buffer_len < sizeof(HilHeader)) {
        return false;
    }
    
    std::memcpy(&header, buffer, sizeof(HilHeader));
    
    if (header.magic != MAGIC) {
        return false;
    }
    
    if (sizeof(HilHeader) + header.payload_len > buffer_len) {
        return false;
    }
    
    *payload = buffer + sizeof(HilHeader);
    payload_len = header.payload_len;
    return true;
}

// Convenience: create a header with auto-filled fields
inline HilHeader make_header(MsgType type, uint16_t source_id, uint32_t seq, int64_t timestamp_us) {
    HilHeader hdr{};
    hdr.magic = MAGIC;
    hdr.version = PROTO_VERSION;
    hdr.msg_type = static_cast<uint16_t>(type);
    hdr.seq = seq;
    hdr.timestamp_us = timestamp_us;
    hdr.source_id = source_id;
    hdr.payload_len = 0;  // will be set by sender
    return hdr;
}

}  // namespace hil_transport
