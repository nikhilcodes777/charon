// =============================================================================
// charon/geodesy.hpp — fast local-NED ↔ WGS-84 LLA conversion
//
// Tiger Style: pure functions, no state, all inputs/outputs explicit.
// =============================================================================
#pragma once

#include "types.hpp"

namespace charon {

// Convert a local NED offset from a WGS-84 datum to absolute LLA.
//
// Inputs:
//   datum     — WGS-84 origin (lat/lon in degrees, alt in metres MSL)
//   north_m   — displacement north of origin, metres
//   east_m    — displacement east  of origin, metres
//   down_m    — displacement down  of origin, metres (positive = below)
//
// Output:
//   *out      — absolute WGS-84 position
void geodesy_ned_to_lla(
    const Lla* datum,
    double     north_m,
    double     east_m,
    double     down_m,
    Lla*       out);

} // namespace charon
