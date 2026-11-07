// =============================================================================
// charon/dronecan_node.hpp — libcanard SocketCAN publisher
//
// Tiger Style: opaque state struct + plain init/spin/broadcast functions.
// All memory is static (fixed pool). No exceptions.
// =============================================================================
#pragma once

#include "types.hpp"
#include <cstdint>

// Forward-declare libcanard types so callers don't need to pull the full header.
struct CanardInstance;

namespace charon {

// Memory pool size for libcanard — 4 KB is enough for a broadcaster-only node.
static constexpr uint32_t CANARD_POOL_SIZE_BYTES = 4096U;

// Opaque DroneCAN node state.
struct DroneCaNNode {
    // libcanard instance — embedded directly to avoid heap.
    // Sized to hold a CanardInstance (opaque; actual struct is in canard.h).
    uint8_t  canard_raw[512];   // >= sizeof(CanardInstance) on all targets
    uint8_t  memory_pool[CANARD_POOL_SIZE_BYTES];

    int      socket_fd;         // SocketCAN file descriptor
    uint8_t  node_id;
    uint64_t uptime_us;         // monotonic uptime, updated by dronecan_node_spin
};

// Open the SocketCAN interface and initialise libcanard.
// Returns true on success. Logs and returns false on any failure.
bool dronecan_node_init(
    DroneCaNNode* node,
    const char*   iface,
    uint8_t       node_id);

// Process any pending TX frames and handle incoming management frames
// (NodeStatus, GetNodeInfo).  Call at ≥ 200 Hz for good behaviour.
// elapsed_us: monotonic microseconds elapsed since program start.
void dronecan_node_spin(DroneCaNNode* node, uint64_t elapsed_us);

// Broadcast uavcan.equipment.gnss.Fix (data type ID 1060).
// Returns true on success.
bool dronecan_node_broadcast_fix(DroneCaNNode* node, const GnssFix* fix);

// Broadcast uavcan.equipment.gnss.Auxiliary (data type ID 1061).
// Returns true on success.
bool dronecan_node_broadcast_aux(
    DroneCaNNode* node,
    float         hdop,
    float         vdop,
    uint8_t       sats_visible,
    uint8_t       sats_used);

// Close the SocketCAN socket. Safe to call even if init failed.
void dronecan_node_close(DroneCaNNode* node);

} // namespace charon
