#pragma once
#include <vector>
#include <cstring>
#include <map>
#include <tuple>
#include <iostream>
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

// ---------------------------------------------------------------------------
// Chunked-message send/receive helpers.
//
// sendChunked: splits `payload` into <= kMaxChunkPayload datagrams, each
//   prefixed with a HilChunkHeader. Returns the number of datagrams sent, or
//   0 on failure. If the payload fits in one datagram, sends it WITHOUT a
//   chunk header (plain encode), so single-datagram messages stay compatible
//   with receivers that do not expect chunking.
//
// ChunkReassembler: feed it every received (header, payload, payload_len).
//   It buffers chunks keyed by (source_id, seq, msg_type). When all chunks of
//   a message arrive, `takeCompleted` returns the reassembled payload and
//   removes it from the buffer.
// ---------------------------------------------------------------------------

#include <map>
#include <vector>
#include <cstring>

// Sender-side: chunk a payload and send each piece. `send_one` should invoke
// transport.send(hdr, data, len). Returns true if every chunk was sent.
template <typename SendFn>
inline bool sendChunked(const HilHeader& base_hdr, const uint8_t* payload,
                        size_t payload_len, SendFn&& send_one) {
    if (!payloadNeedsChunking(payload_len)) {
        return send_one(base_hdr, payload, payload_len);
    }
    const size_t chunk_payload = kMaxChunkPayload;
    const uint32_t chunk_count =
        static_cast<uint32_t>((payload_len + chunk_payload - 1) / chunk_payload);
    for (uint32_t i = 0; i < chunk_count; ++i) {
        const size_t offset = static_cast<size_t>(i) * chunk_payload;
        const size_t this_len =
            (payload_len - offset < chunk_payload) ? (payload_len - offset) : chunk_payload;
        HilChunkHeader ch{};
        ch.chunk_index = i;
        ch.chunk_count = chunk_count;
        ch.payload_total = static_cast<uint32_t>(payload_len);
        ch.chunk_len = static_cast<uint32_t>(this_len);
        ch.msg_type = base_hdr.msg_type;
        ch.flags = 0;
        ch._reserved = 0;
        // Build datagram: HilHeader + HilChunkHeader + chunk bytes.
        std::vector<uint8_t> datagram(sizeof(HilHeader) + sizeof(HilChunkHeader) + this_len);
        HilHeader hdr = base_hdr;
        // Keep the same seq for all chunks so the receiver can group them.
        hdr.payload_len = static_cast<uint16_t>(sizeof(HilChunkHeader) + this_len);
        std::memcpy(datagram.data(), &hdr, sizeof(hdr));
        std::memcpy(datagram.data() + sizeof(hdr), &ch, sizeof(ch));
        std::memcpy(datagram.data() + sizeof(hdr) + sizeof(ch), payload + offset, this_len);
        if (!send_one(hdr, datagram.data() + sizeof(hdr), sizeof(ch) + this_len)) {
            return false;
        }
    }
    return true;
}

// Receiver-side: reassemble chunked messages. Feed every received datagram.
class ChunkReassembler {
public:
    struct Result {
        bool is_chunked = false;   // true if this datagram was a chunk
        bool complete = false;     // true if a full message was reassembled
        std::vector<uint8_t> payload;
        uint16_t msg_type = 0;
        uint16_t source_id = 0;
        uint32_t seq = 0;
    };

    // Examine a received datagram. If it carries a HilChunkHeader, buffer the
    // chunk and report is_chunked=true (complete only when all chunks arrived).
    // If it is a plain (non-chunked) datagram, pass it through unchanged.
    Result feed(const HilHeader& header, const uint8_t* payload, size_t payload_len) {
        Result r;
        r.msg_type = header.msg_type;
        r.source_id = header.source_id;
        r.seq = header.seq;

        // A chunked datagram always carries at least a HilChunkHeader.
        if (payload_len < sizeof(HilChunkHeader)) {
            // Plain message: pass through.
            r.is_chunked = false;
            r.complete = true;
            r.payload.assign(payload, payload + payload_len);
            return r;
        }
        HilChunkHeader ch{};
        std::memcpy(&ch, payload, sizeof(ch));
        // Sanity: msg_type in chunk header should match the HilHeader.
        if (ch.msg_type != header.msg_type || ch.chunk_count == 0 ||
            ch.chunk_index >= ch.chunk_count) {
            // Treat as malformed/plain; pass through to avoid data loss.
            r.is_chunked = false;
            r.complete = true;
            r.payload.assign(payload, payload + payload_len);
            return r;
        }
        r.is_chunked = true;

        const size_t chunk_off = sizeof(HilChunkHeader);
        const size_t chunk_data_len = payload_len - chunk_off;
        if (chunk_data_len != ch.chunk_len) {
            // Truncated chunk; ignore.
            return r;
        }

        auto key_tuple = key(header.source_id, header.seq, header.msg_type);
        auto it = buffer_.find(key_tuple);
        // Initialize the entry only on the FIRST chunk of this message. On
        // subsequent chunks we must NOT reset got_count/got, otherwise the
        // reassembly never accumulates and never completes.
        if (it == buffer_.end()) {
            Entry& entry = buffer_[key_tuple];
            entry.total = ch.payload_total;
            entry.count = ch.chunk_count;
            entry.got.assign(ch.chunk_count, false);
            entry.got_count = 0;
            entry.payload.assign(ch.payload_total, 0);
            it = buffer_.find(key_tuple);
        }
        Entry& entry = it->second;
        // Guard against a re-send with a different chunk_count for the same key
        // (should not happen since seq is monotonic, but be defensive).
        if (entry.count != ch.chunk_count || entry.total != ch.payload_total) {
            entry.count = ch.chunk_count;
            entry.total = ch.payload_total;
            entry.got.assign(ch.chunk_count, false);
            entry.got_count = 0;
            entry.payload.assign(ch.payload_total, 0);
        }

        const size_t dst = static_cast<size_t>(ch.chunk_index) * kMaxChunkPayload;
        if (dst + chunk_data_len <= entry.payload.size()) {
            std::memcpy(entry.payload.data() + dst, payload + chunk_off, chunk_data_len);
        }
        if (ch.chunk_index < entry.got.size() && !entry.got[ch.chunk_index]) {
            entry.got[ch.chunk_index] = true;
            ++entry.got_count;
        }

        if (entry.got_count == entry.count) {
            r.complete = true;
            r.payload = std::move(entry.payload);
            buffer_.erase(key_tuple);
        }
        return r;
    }

private:
    struct Entry {
        uint32_t total = 0;
        uint32_t count = 0;
        uint32_t got_count = 0;
        std::vector<bool> got;
        std::vector<uint8_t> payload;
    };
    static std::tuple<uint16_t, uint32_t, uint16_t> key(uint16_t src, uint32_t seq, uint16_t type) {
        return {src, seq, type};
    }
    std::map<std::tuple<uint16_t, uint32_t, uint16_t>, Entry> buffer_;
};

}  // namespace hil_transport
