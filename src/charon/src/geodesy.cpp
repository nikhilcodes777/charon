// =============================================================================
// charon/geodesy.cpp — WGS-84 local-NED → LLA conversion
//
// Uses the standard flat-Earth approximation valid up to ~10 km from the datum.
// For Charon's use-case (UAV flights within a campus) this is more than sufficient.
//
// Reference: "Small Area Coordinate Systems", WGS-84 Technical Report.
// =============================================================================

#include "geodesy.hpp"
#include <cmath>
#include <cassert>

namespace charon {

// WGS-84 semi-major axis, metres.
static constexpr double R_EARTH_M = 6378137.0;

void geodesy_ned_to_lla(
    const Lla* datum,
    double     north_m,
    double     east_m,
    double     down_m,
    Lla*       out)
{
    assert(datum != nullptr);
    assert(out   != nullptr);

    // Convert datum latitude to radians once.
    const double lat0_rad = datum->lat_deg * (M_PI / 180.0);

    // Δlat (radians) = north_m / R
    // Δlon (radians) = east_m  / (R · cos(lat0))
    const double d_lat_rad = north_m / R_EARTH_M;
    const double d_lon_rad = east_m  / (R_EARTH_M * std::cos(lat0_rad));

    out->lat_deg    = datum->lat_deg + d_lat_rad * (180.0 / M_PI);
    out->lon_deg    = datum->lon_deg + d_lon_rad * (180.0 / M_PI);
    out->alt_msl_m  = datum->alt_msl_m - down_m;   // down is positive downward
}

} // namespace charon
