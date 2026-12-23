#include "hil_transport/protocol.hpp"
#include "hil_transport/codec.hpp"
#include <iostream>
#include <cassert>
#include <cstring>

using namespace hil_transport;

void test_header_size() {
    std::cout << "Test: HilHeader size = " << sizeof(HilHeader) << " bytes" << std::endl;
    assert(sizeof(HilHeader) == 24);
    
    HilHeader hdr{};
    hdr.magic = MAGIC;
    hdr.version = PROTO_VERSION;
    hdr.msg_type = static_cast<uint16_t>(MsgType::VEHICLE_STATE);
    hdr.seq = 42;
    hdr.timestamp_us = 123456789;
    hdr.source_id = 1;
    hdr.payload_len = sizeof(HilVehicleState);
    
    std::cout << "  magic=0x" << std::hex << hdr.magic << std::dec << std::endl;
    std::cout << "  version=" << hdr.version << std::endl;
    std::cout << "  msg_type=" << hdr.msg_type << std::endl;
    std::cout << "  seq=" << hdr.seq << std::endl;
    std::cout << "  timestamp_us=" << hdr.timestamp_us << std::endl;
    std::cout << "  source_id=" << hdr.source_id << std::endl;
    std::cout << "  payload_len=" << hdr.payload_len << std::endl;
}

void test_vehicle_state() {
    std::cout << "Test: HilVehicleState size = " << sizeof(HilVehicleState) << " bytes" << std::endl;
    assert(sizeof(HilVehicleState) == 64);
    
    HilVehicleState state{};
    state.x = 1.0;
    state.y = 2.0;
    state.theta = 0.5;
    state.v = 3.0;
    state.delta = 0.1;
    state.gear = 1.0;
    state.beta = 0.0;
    state.ts_us = 987654321;
    
    std::cout << "  x=" << state.x << " y=" << state.y << " theta=" << state.theta << std::endl;
    std::cout << "  v=" << state.v << " delta=" << state.delta << " gear=" << state.gear << std::endl;
    std::cout << "  beta=" << state.beta << " ts_us=" << state.ts_us << std::endl;
}

void test_encode_decode() {
    std::cout << "Test: encode/decode round-trip" << std::endl;
    
    HilVehicleState original{};
    original.x = 10.5;
    original.y = 20.3;
    original.theta = 1.57;
    original.v = 5.0;
    original.delta = 0.2;
    original.gear = 1.0;
    original.beta = 0.1;
    original.ts_us = 111222333;
    
    HilHeader hdr = make_header(MsgType::VEHICLE_STATE, 1, 100, original.ts_us);
    
    auto buffer = encode(hdr, &original, sizeof(original));
    std::cout << "  encoded buffer size = " << buffer.size() << " bytes" << std::endl;
    assert(buffer.size() == sizeof(HilHeader) + sizeof(HilVehicleState));
    
    HilHeader decoded_hdr{};
    const void* decoded_payload = nullptr;
    size_t decoded_len = 0;
    
    bool ok = decode(buffer.data(), buffer.size(), decoded_hdr, &decoded_payload, decoded_len);
    assert(ok);
    assert(decoded_hdr.magic == MAGIC);
    assert(decoded_hdr.msg_type == static_cast<uint16_t>(MsgType::VEHICLE_STATE));
    assert(decoded_hdr.seq == 100);
    assert(decoded_payload != nullptr);
    assert(decoded_len == sizeof(HilVehicleState));
    
    HilVehicleState decoded{};
    std::memcpy(&decoded, decoded_payload, sizeof(decoded));
    
    assert(decoded.x == original.x);
    assert(decoded.y == original.y);
    assert(decoded.theta == original.theta);
    assert(decoded.v == original.v);
    assert(decoded.delta == original.delta);
    assert(decoded.gear == original.gear);
    assert(decoded.beta == original.beta);
    assert(decoded.ts_us == original.ts_us);
    
    std::cout << "  round-trip successful" << std::endl;
}

void test_packet_stats() {
    std::cout << "Test: PacketStats loss detection" << std::endl;
    
    PacketStats stats;
    stats.record_sent();  // seq=1
    stats.record_sent();  // seq=2
    stats.record_sent();  // seq=3
    stats.record_sent();  // seq=4
    
    stats.record_received(1);
    stats.record_received(2);
    stats.record_received(4);  // seq=3 lost
    
    std::cout << "  sent=" << stats.sent << " received=" << stats.received 
              << " lost=" << stats.lost << " loss_rate=" << stats.loss_rate() << std::endl;
    
    assert(stats.sent == 4);
    assert(stats.received == 3);
    assert(stats.lost == 1);
    assert(stats.loss_rate() == 0.25);
}

void test_map_meta() {
    std::cout << "Test: HilMapMeta size = " << sizeof(HilMapMeta) << " bytes" << std::endl;
    assert(sizeof(HilMapMeta) == 16);

    // Build a MAP_META payload: header struct + scene_id + checksum, no padding.
    const std::string scene_id = "rtk_demo_3km";
    const std::string checksum = "sha256:af9500979dc7df42509947f307fac4d87d71cbda0204bfcceb28c80b31f801ff";

    HilMapMeta meta{};
    meta.scene_id_len = static_cast<uint32_t>(scene_id.size());
    meta.checksum_len = static_cast<uint32_t>(checksum.size());
    meta.timestamp_us = 123456789012345LL;

    std::vector<uint8_t> payload(sizeof(HilMapMeta) + scene_id.size() + checksum.size());
    std::memcpy(payload.data(), &meta, sizeof(meta));
    std::memcpy(payload.data() + sizeof(meta), scene_id.data(), scene_id.size());
    std::memcpy(payload.data() + sizeof(meta) + scene_id.size(), checksum.data(), checksum.size());

    HilHeader hdr = make_header(MsgType::MAP_META, 3, 7, meta.timestamp_us);
    auto buffer = encode(hdr, payload.data(), payload.size());
    assert(buffer.size() == sizeof(HilHeader) + payload.size());

    // Decode and verify the trailing strings survive.
    HilHeader dh{};
    const void* dp = nullptr;
    size_t dl = 0;
    assert(decode(buffer.data(), buffer.size(), dh, &dp, dl));
    assert(dh.msg_type == static_cast<uint16_t>(MsgType::MAP_META));
    assert(dl == payload.size());

    HilMapMeta dm{};
    std::memcpy(&dm, dp, sizeof(dm));
    assert(dm.scene_id_len == scene_id.size());
    assert(dm.checksum_len == checksum.size());
    assert(dm.timestamp_us == meta.timestamp_us);

    const char* dec_scene = reinterpret_cast<const char*>(dp) + sizeof(dm);
    const char* dec_checksum = dec_scene + dm.scene_id_len;
    assert(std::string(dec_scene, dm.scene_id_len) == scene_id);
    assert(std::string(dec_checksum, dm.checksum_len) == checksum);

    std::cout << "  MAP_META round-trip: scene_id=" << scene_id
              << " checksum_len=" << checksum.size() << std::endl;
}

int main() {
    std::cout << "=== hil_transport protocol test ===" << std::endl;
    
    test_header_size();
    test_vehicle_state();
    test_encode_decode();
    test_packet_stats();
    test_map_meta();
    
    std::cout << "\n=== All tests passed ===" << std::endl;
    return 0;
}
