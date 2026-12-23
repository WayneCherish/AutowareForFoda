#pragma once
#include <cstdint>
#include <cstddef>

namespace hil_transport {

#pragma pack(push, 1)
struct HilHeader {
    uint32_t magic;         // 0x48494C31 "HIL1"
    uint16_t version;       // protocol version
    uint16_t msg_type;      // message type enum
    uint32_t seq;           // monotonic sequence
    int64_t timestamp_us;   // send timestamp (microseconds)
    uint16_t source_id;     // 1=upper gateway, 2=lower orin, 3=map editor
    uint16_t payload_len;   // payload bytes
};
#pragma pack(pop)

static_assert(sizeof(HilHeader) == 24, "HilHeader must be 24 bytes");
static_assert(offsetof(HilHeader, magic) == 0, "magic at offset 0");
static_assert(offsetof(HilHeader, version) == 4, "version at offset 4");
static_assert(offsetof(HilHeader, msg_type) == 6, "msg_type at offset 6");
static_assert(offsetof(HilHeader, seq) == 8, "seq at offset 8");
static_assert(offsetof(HilHeader, timestamp_us) == 12, "timestamp_us at offset 12");
static_assert(offsetof(HilHeader, source_id) == 20, "source_id at offset 20");
static_assert(offsetof(HilHeader, payload_len) == 22, "payload_len at offset 22");

// Message types
enum class MsgType : uint16_t {
    GLOBAL_TRAJ = 1,    // upper -> lower: global trajectory
    LOCAL_PLAN = 2,     // upper -> lower: local planning trajectory
    GATE_CMD = 3,       // upper -> lower: gate command
    SPEED_CMD = 4,      // upper -> lower: speed command
    VEHICLE_STATE = 5,  // lower -> upper: vehicle state
    CONTROL_CMD = 6,    // lower -> upper: control command
    CTRL_FRAME = 7,     // lower -> upper: control frame
    SYNC = 8,           // bidirectional: sync/heartbeat
    MAP_META = 9,       // map editor -> all: map identification metadata (scene_id + checksum)
    MAP_REQUEST = 10    // Orin -> map editor: request global trajectory + map metadata
};

// Payload structures
#pragma pack(push, 1)
struct HilVehicleState {
    double x, y, theta;
    double v, delta, gear, beta;
    int64_t ts_us;
};

struct HilControlCmd {
    double accel, steer, gear;
    int64_t ts_us;
};

struct HilGateCmd {
    uint8_t side;    // 0=left, 1=right
    uint8_t action;  // 0=close, 1=open
    uint32_t seq;
    int64_t ts_us;
};

struct HilSpeedCmd {
    double target_speed;
    uint8_t enable;  // 0=false, 1=true (use uint8_t for portability)
    int64_t ts_us;
};

struct HilTrajPoint {
    double t, x, y, theta, v, delta;
    uint8_t gear_reverse;  // 0=false, 1=true (use uint8_t for portability)
};

struct HilGlobalTraj {
    uint32_t count;
    double interval_m;
    // followed by count * HilTrajPoint
};

struct HilSync {
    uint16_t proto_ver;
    uint32_t caps;
    int64_t sender_ts_us;
};

// MAP_REQUEST: sent by Orin on startup to request the global trajectory and map metadata
// from the map editor. The map editor responds with GLOBAL_TRAJ + MAP_META.
struct HilMapRequest {
    uint32_t request_id;     // request ID for matching response (Orin-generated, increments per request)
    int64_t ts_us;           // request timestamp (microseconds)
};
#pragma pack(pop)

// LOCAL_PLAN: local planning trajectory (from upper computer rtk_waypoint_follower)
// Contains a short trajectory segment with timestamps, positions, velocities, and steering angles
#pragma pack(push, 1)
struct HilLocalPlanHeader {
    uint32_t count;           // number of trajectory points
    double planning_horizon;  // planning horizon (seconds)
    double current_speed;     // current vehicle speed (m/s)
    int64_t plan_ts_us;       // planning timestamp (microseconds)
};

struct HilLocalPlan {
    HilLocalPlanHeader header;
    // followed by count * HilTrajPoint
};

// MAP_META: Map identification metadata for three-way sync verification.
// Carries scene_id (human-readable string, truncated to 64 chars) and checksum
// (SHA256 hex, 64 chars). Sent by the map editor when a trajectory is published,
// received by Orin and gateway to verify they loaded the same map.
struct HilMapMeta {
    uint32_t scene_id_len;      // length of scene_id string (max 64)
    uint32_t checksum_len;      // length of checksum string (always 71 for "sha256:<hex>")
    int64_t timestamp_us;       // when this metadata was sent
    // followed by scene_id_len bytes of scene_id (UTF-8, no null terminator)
    // followed by checksum_len bytes of checksum (UTF-8, no null terminator)
};

static_assert(sizeof(HilMapMeta) == 16, "HilMapMeta must be 16 bytes");

static_assert(sizeof(HilMapRequest) == 12, "HilMapRequest must be 12 bytes");

static_assert(sizeof(HilVehicleState) == 64, "HilVehicleState must be 64 bytes");
static_assert(sizeof(HilControlCmd) == 32, "HilControlCmd must be 32 bytes");
static_assert(sizeof(HilGateCmd) == 14, "HilGateCmd must be 14 bytes");
static_assert(sizeof(HilSpeedCmd) == 17, "HilSpeedCmd must be 17 bytes");
static_assert(sizeof(HilTrajPoint) == 49, "HilTrajPoint must be 49 bytes");
static_assert(sizeof(HilGlobalTraj) == 12, "HilGlobalTraj must be 12 bytes");
static_assert(sizeof(HilSync) == 14, "HilSync must be 14 bytes");
static_assert(sizeof(HilLocalPlanHeader) == 28, "HilLocalPlanHeader must be 28 bytes");

constexpr uint32_t MAGIC = 0x48494C31;  // "HIL1"
constexpr uint16_t PROTO_VERSION = 1;

}  // namespace hil_transport
