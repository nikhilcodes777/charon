// =============================================================================
// charon/types.hpp — plain-old-data types shared across modules
//
// Tiger Style rules applied:
//   • All structs are POD — no constructors, no methods, no inheritance.
//   • Variable names carry physical units as a suffix (_m, _deg, _hz, _us …).
//   • No dynamic allocation. Fixed-size arrays only.
//   • No exceptions. No RTTI.
// =============================================================================
#pragma once

#include <cstdint>

namespace charon {

// ---------------------------------------------------------------------------
// Local NED pose from the trajectory generator.
// ---------------------------------------------------------------------------
struct Pose {
    double north_m;  // displacement north  of origin, metres
    double east_m;   // displacement east   of origin, metres
    double down_m;   // displacement down   of origin, metres (positive = below)
    double vn_mps;   // velocity  north, m/s
    double ve_mps;   // velocity  east,  m/s
    double vd_mps;   // velocity  down,  m/s
};

// ---------------------------------------------------------------------------
// Geodetic position in WGS-84.
// ---------------------------------------------------------------------------
struct Lla {
    double lat_deg;    // latitude,  degrees  (−90 … +90)
    double lon_deg;    // longitude, degrees  (−180 … +180)
    double alt_msl_m;  // altitude above MSL, metres
};

// ---------------------------------------------------------------------------
// Everything the DroneCAN publisher needs for one Fix broadcast.
// ---------------------------------------------------------------------------
struct GnssFix {
    uint64_t timestamp_us;          // monotonic time, microseconds
    Lla      position;
    double   vn_mps;
    double   ve_mps;
    double   vd_mps;
    uint8_t  sats_used;
    uint8_t  sats_visible;
    float    pdop;
    float    hdop;
    float    vdop;
    // 3×3 row-major covariance matrices (position in m², velocity in (m/s)²)
    float    pos_cov_m2[9];
    float    vel_cov_mps2[9];
};

// ---------------------------------------------------------------------------
// Configuration loaded from TOML, kept flat and plain.
// ---------------------------------------------------------------------------
struct Config {
    // [general]
    char   log_level[16];   // "trace" | "debug" | "info" | "warn" | "error"

    // [datum]
    double datum_lat_deg;
    double datum_lon_deg;
    double datum_alt_msl_m;

    // [gnss_quality]
    uint8_t sats_used;
    uint8_t sats_visible;
    float   pdop;
    float   hdop;
    float   vdop;
    float   pos_cov_h_m2;   // horizontal position variance, m²
    float   pos_cov_v_m2;   // vertical   position variance, m²
    float   vel_cov_mps2;   // velocity   variance,          (m/s)²

    // [input.mock]
    char   mock_mode[16];   // "static" | "circle" | "eight" | "line"
    double mock_speed_mps;
    double mock_radius_m;
    double mock_heading_deg;

    // [outputs.dronecan]
    char     dronecan_iface[32];
    uint8_t  dronecan_node_id;
    uint32_t dronecan_bitrate;
    double   dronecan_fix_rate_hz;
    double   dronecan_aux_rate_hz;
};

} // namespace charon
