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
    MAP_REQUEST = 10,   // Orin -> map editor: request global trajectory + map metadata
    GATE_POINTS = 11,   // map editor -> all: gate stop points (arc-length + side) so the
                        // lower computer can wait at closed gates,
    POSE_CMD = 12,      // upper -> lower: inject reference vehicle pose (HiL mode)
    DIAG_SNAPSHOT = 13  // lower -> mirror: diagnostic snapshot for map editor comparison
};

// Payload structures
#pragma pack(push, 1)
struct HilVehicleState {
    double x, y, theta;
    double v, delta, gear, beta;
    int64_t ts_us;
    double s;                 // arc-length progress on the shared global map (m)
    uint32_t waypoint_index;  // snapped waypoint/index used to obtain `s`
    uint32_t flags;           // bit 0: `s` is valid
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

// ---------------------------------------------------------------------------
// Chunking for large messages (e.g. GLOBAL_TRAJ with thousands of waypoints).
// A single UDP datagram is limited to ~64 KiB; a full-map trajectory easily
// exceeds that. When a payload would not fit in one datagram, the sender splits
// it into chunks, each prefixed with a HilChunkHeader. The receiver buffers
// chunks by (source_id, seq) and reassembles once all chunks arrive.
//
// Chunk layout on the wire (per datagram):
//   HilHeader (msg_type stays the logical type, e.g. GLOBAL_TRAJ)
//   HilChunkHeader
//   chunk bytes of the original payload
//
// The HilHeader.seq of every chunk of one message is identical, which lets the
// receiver group chunks. chunk_index is 0-based; chunk_count is total chunks.
// ---------------------------------------------------------------------------
#pragma pack(push, 1)
struct HilChunkHeader {
    uint32_t chunk_index;     // 0-based index of this chunk
    uint32_t chunk_count;     // total number of chunks for this message
    uint32_t payload_total;   // total payload length across all chunks (bytes)
    uint32_t chunk_len;       // payload bytes carried by THIS chunk
    uint32_t msg_type;        // logical MsgType (mirrors HilHeader.msg_type)
    uint16_t flags;           // reserved, 0
    uint16_t _reserved;       // reserved, 0
};
#pragma pack(pop)

static_assert(sizeof(HilChunkHeader) == 24, "HilChunkHeader must be 24 bytes");

// Maximum payload bytes we put into a single datagram, leaving room for the
// HilHeader (24) + HilChunkHeader (24). UDP safe limit is 65507; we stay well
// under to avoid fragmentation on typical MTU-1500 links.
constexpr uint32_t kMaxChunkPayload = 1200;  // 1200 bytes avoids IP fragmentation on WiFi/Ethernet

// Helper: does a payload of `len` bytes require chunking?
inline bool payloadNeedsChunking(size_t len) {
    return len > kMaxChunkPayload;
}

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

// GATE_POINTS: gate stop points on the global trajectory. The editor publishes
// the map's gate POIs so the lower computer can hold before a closed gate.
// Each entry carries an arc-length position (s) along the trajectory and a
// fixed-size side tag ("left" / "right", 8 bytes, zero-padded).
#pragma pack(push, 1)
struct HilGatePoint {
    double s;             // requested arc-length position (m); snapped by receiver
    char side[8];         // "left\0.." or "right\0.." (NUL-terminated, zero-padded)
};

struct HilGatePoints {
    uint32_t count;       // number of gate points
    int64_t timestamp_us; // when sent
    // followed by count * HilGatePoint
};
#pragma pack(pop)

// POSE_CMD payload: Docker injects reference vehicle pose for HiL mode.
#pragma pack(push, 1)
struct HilPoseCmd {
    double x, y, theta;   // world-frame pose
    double v;             // current speed (m/s), optional for lookahead
    int64_t ts_us;        // pose timestamp (microseconds)
    uint32_t seq;
};

// DIAG_SNAPSHOT payload: Orin sends diagnostic geometry for map editor comparison.
struct HilDiagSnapshot {
    // Injected pose (forwarded)
    double pose_x, pose_y, pose_theta;
    int64_t pose_ts_us;
    // Lifecycle
    uint8_t lifecycle_state;  // 0=WAIT_MAP,1=WAIT_POSE,2=ACTIVE,3=STALE
    uint8_t map_ready;
    uint8_t pose_ready;
    uint8_t pad0;
    // Local path point count (ego frame)
    uint32_t local_point_count;
    // Lookahead and control geometry
    double lookahead_distance;
    double lookahead_x, lookahead_y;
    double target_speed;
    double target_curvature;
    double target_radius;
    double steer_angle;
    double wheelbase;
    int64_t ts_us;
};

// One local-path point in the ego frame (vehicle origin, heading = +x).
// Appended after the fixed HilDiagSnapshot header when
// `local_point_count > 0`. The editor draws these in a fixed-scale
// bottom-left ego-frame view.
#pragma pack(push, 1)
struct HilDiagPathPoint {
    double x_ego;      // ego-frame x (m), forward positive
    double y_ego;      // ego-frame y (m), left positive
    double s_rel;      // arc-length relative to the projected point (m)
    double curvature;  // route geometric curvature at this point (1/m)
};
#pragma pack(pop)
#pragma pack(pop)

static_assert(sizeof(HilGatePoint) == 16, "HilGatePoint must be 16 bytes");
static_assert(sizeof(HilGatePoints) == 12, "HilGatePoints must be 12 bytes");
#pragma pack(pop)

static_assert(sizeof(HilMapMeta) == 16, "HilMapMeta must be 16 bytes");

static_assert(sizeof(HilMapRequest) == 12, "HilMapRequest must be 12 bytes");

static_assert(sizeof(HilDiagSnapshot) == 112, "HilDiagSnapshot must be 112 bytes");
static_assert(sizeof(HilDiagPathPoint) == 32, "HilDiagPathPoint must be 32 bytes");

static_assert(sizeof(HilVehicleState) == 80, "HilVehicleState must be 80 bytes");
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
