// =============================================================================
// charon/dronecan_node.cpp — libcanard + SocketCAN publisher
//
// Implements:
//   • uavcan.protocol.NodeStatus   (1 Hz, required for GUI visibility)
//   • uavcan.protocol.GetNodeInfo  (responds to requests)
//   • uavcan.equipment.gnss.Fix    (configurable rate, default 10 Hz)
//   • uavcan.equipment.gnss.Auxiliary (configurable rate, default 1 Hz)
//
// Tiger Style:
//   • No global state — everything lives in the caller-owned DroneCaNNode.
//   • canard instance is alias-cast inside the raw storage array.
//   • All error paths return false and emit spdlog::error.
// =============================================================================

#include "dronecan_node.hpp"

// libcanard C headers — compiled as C, included from C++
extern "C" {
#include <canard.h>
#include <socketcan.h>
#include <dronecan_msgs.h>
}

#include <spdlog/spdlog.h>
#include <cstring>
#include <cstdio>
#include <cerrno>
#include <cassert>
#include <cstdlib>

// ---------------------------------------------------------------------------
// Internal: cast the raw storage in DroneCaNNode to the libcanard types.
// This avoids exposing C headers in our public header.
// ---------------------------------------------------------------------------
static inline CanardInstance* canard_of(charon::DroneCaNNode* n) {
    // Safety: canard_raw is aligned to max_align_t via the struct layout,
    // and we size-assert at init time.
    return reinterpret_cast<CanardInstance*>(n->canard_raw);
}
static inline SocketCANInstance* socketcan_of(charon::DroneCaNNode* n) {
    // Re-use the socket_fd field; SocketCANInstance is just {int fd}.
    // We keep SocketCANInstance embedded inside the fd field by value.
    return reinterpret_cast<SocketCANInstance*>(&n->socket_fd);
}

namespace charon {

// ---------------------------------------------------------------------------
// Transfer-ID counters — one per data type, kept inside the node struct via
// a small static helper so we stay re-entrant if two nodes ever coexist.
// We use a simple parallel array indexed by a small enum.
// ---------------------------------------------------------------------------
enum TidIndex : uint8_t {
    TID_NODE_STATUS = 0,
    TID_FIX         = 1,
    TID_AUX         = 2,
    TID_COUNT
};

// Per-node transfer ID state, embedded immediately after DroneCaNNode in a
// trivial wrapper.  We stash it in the unused bytes of canard_raw beyond
// sizeof(CanardInstance).  We static_assert the sizes at init.
struct NodeExtras {
    uint8_t tid[TID_COUNT];
    uint64_t last_node_status_us;
};

static inline NodeExtras* extras_of(DroneCaNNode* n) {
    // Place NodeExtras after the CanardInstance inside canard_raw.
    static_assert(sizeof(CanardInstance) + sizeof(NodeExtras) <=
                  sizeof(DroneCaNNode::canard_raw),
                  "canard_raw too small — increase its size in dronecan_node.hpp");
    return reinterpret_cast<NodeExtras*>(
        n->canard_raw + sizeof(CanardInstance));
}

// ---------------------------------------------------------------------------
// libcanard callbacks (C-linkage required by the library).
// We pass the DroneCaNNode* as the user reference so these have no globals.
// ---------------------------------------------------------------------------
static bool g_should_accept(
    const CanardInstance* /*ins*/,
    uint64_t*             out_sig,
    uint16_t              data_type_id,
    CanardTransferType    transfer_type,
    uint8_t               /*source_node_id*/)
{
    if (transfer_type == CanardTransferTypeRequest) {
        if (data_type_id == UAVCAN_PROTOCOL_GETNODEINFO_ID) {
            *out_sig = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE;
            return true;
        }
    }
    return false;
}

static void g_on_transfer(CanardInstance* ins, CanardRxTransfer* transfer) {
    if (transfer->transfer_type != CanardTransferTypeRequest) return;
    if (transfer->data_type_id  != UAVCAN_PROTOCOL_GETNODEINFO_ID) return;

    spdlog::debug("[dronecan] GetNodeInfo request from node {}",
                  transfer->source_node_id);

    // Retrieve node pointer stored as user_reference during canardInit.
    DroneCaNNode* node = static_cast<DroneCaNNode*>(ins->user_reference);

    uint8_t buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE]{};
    struct uavcan_protocol_GetNodeInfoResponse pkt{};

    pkt.status.uptime_sec = static_cast<uint32_t>(node->uptime_us / 1000000ULL);
    pkt.status.health     = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    pkt.status.mode       = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;

    pkt.software_version.major = 0;
    pkt.software_version.minor = 1;

    // Use a simple static unique ID (16 bytes).
    {
        FILE* f = std::fopen("/etc/machine-id", "r");
        if (f) {
            (void)std::fread(pkt.hardware_version.unique_id, 1, 16, f);
            std::fclose(f);
        }
    }

    const char* name = "org.charon.mock_gps";
    std::strncpy(reinterpret_cast<char*>(pkt.name.data), name,
                 sizeof(pkt.name.data) - 1);
    pkt.name.len = static_cast<uint8_t>(
        std::strlen(reinterpret_cast<char*>(pkt.name.data)));

    const uint32_t total_size =
        uavcan_protocol_GetNodeInfoResponse_encode(&pkt, buffer);

    NodeExtras* ex = extras_of(node);
    uint8_t tid = ex->tid[TID_NODE_STATUS];   // reuse same counter by convention

    canardRequestOrRespond(
        ins,
        transfer->source_node_id,
        UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE,
        UAVCAN_PROTOCOL_GETNODEINFO_ID,
        &tid,
        transfer->priority,
        CanardResponse,
        buffer,
        static_cast<uint16_t>(total_size));
}

// ---------------------------------------------------------------------------
static void send_node_status(DroneCaNNode* node) {
    uint8_t buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE]{};
    struct uavcan_protocol_NodeStatus pkt{};
    pkt.uptime_sec = static_cast<uint32_t>(node->uptime_us / 1000000ULL);
    pkt.health     = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    pkt.mode       = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;

    const uint32_t len32 = uavcan_protocol_NodeStatus_encode(&pkt, buffer);
    const uint16_t len   = static_cast<uint16_t>(len32);

    NodeExtras* ex = extras_of(node);
    canardBroadcast(
        canard_of(node),
        UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
        UAVCAN_PROTOCOL_NODESTATUS_ID,
        &ex->tid[TID_NODE_STATUS],
        CANARD_TRANSFER_PRIORITY_LOW,
        buffer,
        len);
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

bool dronecan_node_init(DroneCaNNode* node, const char* iface, uint8_t node_id) {
    assert(node  != nullptr);
    assert(iface != nullptr);

    // Safety size check for our cast trick.
    static_assert(sizeof(CanardInstance) <= sizeof(DroneCaNNode::canard_raw) / 2,
                  "canard_raw too small for CanardInstance");

    std::memset(node, 0, sizeof(*node));
    node->node_id = node_id;

    // Initialise SocketCAN.
    SocketCANInstance* sc = socketcan_of(node);
    const int16_t rc = socketcanInit(sc, iface);
    if (rc < 0) {
        spdlog::error("[dronecan] socketcanInit('{}') failed: {} ({})",
                      iface, rc, std::strerror(errno));
        node->socket_fd = -1;
        return false;
    }
    spdlog::info("[dronecan] opened SocketCAN '{}' fd={}", iface, sc->fd);

    // Initialise libcanard.
    canardInit(
        canard_of(node),
        node->memory_pool,
        sizeof(node->memory_pool),
        g_on_transfer,
        g_should_accept,
        node);   // user_reference = DroneCaNNode*

    canardSetLocalNodeID(canard_of(node), node_id);

    // Zero extras.
    std::memset(extras_of(node), 0, sizeof(NodeExtras));

    spdlog::info("[dronecan] node {} ready on '{}'", node_id, iface);
    return true;
}

// ---------------------------------------------------------------------------
void dronecan_node_spin(DroneCaNNode* node, uint64_t elapsed_us) {
    assert(node != nullptr);
    if (node->socket_fd < 0) return;

    node->uptime_us = elapsed_us;

    SocketCANInstance* sc = socketcan_of(node);

    // Flush TX queue.
    for (const CanardCANFrame* txf = nullptr;
         (txf = canardPeekTxQueue(canard_of(node))) != nullptr;) {
        const int16_t res = socketcanTransmit(sc, txf, 0);
        if (res < 0) {
            spdlog::warn("[dronecan] TX error {}", res);
        }
        canardPopTxQueue(canard_of(node));
        if (res == 0) break;   // timeout — try again next spin
    }

    // Receive one frame.
    CanardCANFrame rx_frame{};
    const int16_t rx_res = socketcanReceive(sc, &rx_frame, 0);
    if (rx_res > 0) {
        canardHandleRxFrame(canard_of(node), &rx_frame, elapsed_us);
    } else if (rx_res < 0) {
        spdlog::debug("[dronecan] RX error {}", rx_res);
    }

    // 1 Hz NodeStatus.
    NodeExtras* ex = extras_of(node);
    if (elapsed_us - ex->last_node_status_us >= 1000000ULL) {
        ex->last_node_status_us = elapsed_us;
        send_node_status(node);
        canardCleanupStaleTransfers(canard_of(node), elapsed_us);
    }
}

// ---------------------------------------------------------------------------
bool dronecan_node_broadcast_fix(DroneCaNNode* node, const GnssFix* fix) {
    assert(node != nullptr);
    assert(fix  != nullptr);
    if (node->socket_fd < 0) return false;

    uint8_t buffer[UAVCAN_EQUIPMENT_GNSS_FIX_MAX_SIZE]{};
    struct uavcan_equipment_gnss_Fix pkt{};

    pkt.timestamp.usec       = fix->timestamp_us;
    pkt.gnss_timestamp.usec  = fix->timestamp_us;
    pkt.gnss_time_standard   = UAVCAN_EQUIPMENT_GNSS_FIX_GNSS_TIME_STANDARD_UTC;
    pkt.num_leap_seconds     = 18;
    pkt.latitude_deg_1e8     = static_cast<int64_t>(fix->position.lat_deg * 1e8);
    pkt.longitude_deg_1e8    = static_cast<int64_t>(fix->position.lon_deg * 1e8);
    pkt.height_msl_mm        = static_cast<int32_t>(fix->position.alt_msl_m * 1000.0);
    pkt.height_ellipsoid_mm  = pkt.height_msl_mm;
    pkt.ned_velocity[0]      = static_cast<float>(fix->vn_mps);
    pkt.ned_velocity[1]      = static_cast<float>(fix->ve_mps);
    pkt.ned_velocity[2]      = static_cast<float>(fix->vd_mps);
    pkt.sats_used            = fix->sats_used;
    pkt.status               = UAVCAN_EQUIPMENT_GNSS_FIX_STATUS_3D_FIX;
    pkt.pdop                 = fix->pdop;

    // 3×3 position covariance (row-major).
    pkt.position_covariance.len = 9;
    for (int i = 0; i < 9; ++i)
        pkt.position_covariance.data[i] = fix->pos_cov_m2[i];

    // 3×3 velocity covariance (row-major).
    pkt.velocity_covariance.len = 9;
    for (int i = 0; i < 9; ++i)
        pkt.velocity_covariance.data[i] = fix->vel_cov_mps2[i];

    const uint32_t len32 = uavcan_equipment_gnss_Fix_encode(&pkt, buffer);
    const uint16_t len   = static_cast<uint16_t>(len32);
    NodeExtras* ex = extras_of(node);

    const int16_t rc = canardBroadcast(
        canard_of(node),
        UAVCAN_EQUIPMENT_GNSS_FIX_SIGNATURE,
        UAVCAN_EQUIPMENT_GNSS_FIX_ID,
        &ex->tid[TID_FIX],
        CANARD_TRANSFER_PRIORITY_LOW,
        buffer,
        len);

    if (rc < 0) {
        spdlog::warn("[dronecan] Fix broadcast failed: {}", rc);
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
bool dronecan_node_broadcast_aux(
    DroneCaNNode* node,
    float         hdop,
    float         vdop,
    uint8_t       sats_visible,
    uint8_t       sats_used)
{
    assert(node != nullptr);
    if (node->socket_fd < 0) return false;

    uint8_t buffer[UAVCAN_EQUIPMENT_GNSS_AUXILIARY_MAX_SIZE]{};
    struct uavcan_equipment_gnss_Auxiliary pkt{};
    pkt.hdop          = hdop;
    pkt.vdop          = vdop;
    pkt.sats_visible  = sats_visible;
    pkt.sats_used     = sats_used;

    const uint32_t len32 = uavcan_equipment_gnss_Auxiliary_encode(&pkt, buffer);
    const uint16_t len   = static_cast<uint16_t>(len32);
    NodeExtras* ex = extras_of(node);

    const int16_t rc = canardBroadcast(
        canard_of(node),
        UAVCAN_EQUIPMENT_GNSS_AUXILIARY_SIGNATURE,
        UAVCAN_EQUIPMENT_GNSS_AUXILIARY_ID,
        &ex->tid[TID_AUX],
        CANARD_TRANSFER_PRIORITY_LOW,
        buffer,
        len);

    if (rc < 0) {
        spdlog::warn("[dronecan] Auxiliary broadcast failed: {}", rc);
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
void dronecan_node_close(DroneCaNNode* node) {
    assert(node != nullptr);
    if (node->socket_fd >= 0) {
        socketcanClose(socketcan_of(node));
        spdlog::info("[dronecan] socket closed");
        node->socket_fd = -1;
    }
}

} // namespace charon
