// =============================================================================
// charon/trajectory.cpp — mock trajectory generator
//
// All four modes from main.py faithfully reproduced in pure C-style C++.
// No heap allocation. No exceptions. Time is an explicit parameter so the
// function is pure and trivially testable.
// =============================================================================

#include "trajectory.hpp"
#include <spdlog/spdlog.h>
#include <cmath>
#include <cstring>
#include <cassert>

namespace charon {

bool trajectory_init(
    TrajectoryState* state,
    const char*      mode,
    double           speed_mps,
    double           radius_m,
    double           heading_deg)
{
    assert(state != nullptr);
    assert(mode  != nullptr);

    const char* valid[] = {"static", "circle", "eight", "line"};
    bool found = false;
    for (const char* v : valid) {
        if (std::strcmp(mode, v) == 0) { found = true; break; }
    }
    if (!found) {
        spdlog::error("[trajectory] unknown mode '{}' — "
                      "must be static|circle|eight|line", mode);
        return false;
    }

    std::strncpy(state->mode, mode, sizeof(state->mode) - 1);
    state->mode[sizeof(state->mode) - 1] = '\0';
    state->speed_mps   = speed_mps;
    state->radius_m    = radius_m;
    state->heading_rad = heading_deg * (M_PI / 180.0);

    spdlog::debug("[trajectory] init mode={} speed={:.2f}m/s radius={:.1f}m "
                  "heading={:.1f}deg",
                  mode, speed_mps, radius_m, heading_deg);
    return true;
}

Pose trajectory_at(const TrajectoryState* state, double t_s) {
    assert(state != nullptr);

    const double v = state->speed_mps;
    const double r = state->radius_m;
    Pose p{};   // zero-init

    if (std::strcmp(state->mode, "static") == 0 || v == 0.0) {
        // All fields remain zero.
        return p;
    }

    if (std::strcmp(state->mode, "circle") == 0) {
        // Uniform circular motion, radius r, angular velocity ω = v/r.
        const double th = (v / r) * t_s;
        p.north_m = r * std::sin(th);
        p.east_m  = r * (1.0 - std::cos(th));
        p.down_m  = 0.0;
        p.vn_mps  = v * std::cos(th);
        p.ve_mps  = v * std::sin(th);
        p.vd_mps  = 0.0;
        return p;
    }

    if (std::strcmp(state->mode, "eight") == 0) {
        // Lissajous figure-8: x = r·sin(ωt), y = r·sin(ωt)·cos(ωt).
        const double w  = v / r;
        const double th = w * t_s;
        p.north_m = r * std::sin(th);
        p.east_m  = r * std::sin(th) * std::cos(th);
        p.down_m  = 0.0;
        p.vn_mps  = r * w * std::cos(th);
        p.ve_mps  = r * w * std::cos(2.0 * th);
        p.vd_mps  = 0.0;
        return p;
    }

    if (std::strcmp(state->mode, "line") == 0) {
        // Ping-pong along a heading. Leg length = 10 × radius.
        const double leg  = 10.0 * r;
        const double s    = std::fmod(v * t_s, 2.0 * leg);
        const bool   fwd  = (s < leg);
        const double dist = fwd ? s : (2.0 * leg - s);
        const double sp   = fwd ? v : -v;
        const double c    = std::cos(state->heading_rad);
        const double sn   = std::sin(state->heading_rad);
        p.north_m = dist * c;
        p.east_m  = dist * sn;
        p.down_m  = 0.0;
        p.vn_mps  = sp * c;
        p.ve_mps  = sp * sn;
        p.vd_mps  = 0.0;
        return p;
    }

    // Should never reach here — mode is validated in trajectory_init.
    assert(false && "trajectory_at: unhandled mode");
    return p;
}

} // namespace charon
