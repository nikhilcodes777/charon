// =============================================================================
// charon/trajectory.hpp — procedural mock trajectory generator
//
// Tiger Style: opaque state struct + plain C-style init/update functions.
// No heap allocation. No exceptions.
// =============================================================================
#pragma once

#include "types.hpp"

namespace charon {

// Opaque trajectory state. Caller owns storage (stack or static).
struct TrajectoryState {
    char   mode[16];   // "static" | "circle" | "eight" | "line"
    double speed_mps;
    double radius_m;
    double heading_rad;
};

// Initialise trajectory state from config values.
// 'mode' must be one of: "static", "circle", "eight", "line".
// Returns true on success, false if mode is unknown.
bool trajectory_init(
    TrajectoryState* state,
    const char*      mode,
    double           speed_mps,
    double           radius_m,
    double           heading_deg);

// Compute pose at time t_s seconds from trajectory start.
// Output is a local NED pose relative to the datum origin.
Pose trajectory_at(const TrajectoryState* state, double t_s);

} // namespace charon
