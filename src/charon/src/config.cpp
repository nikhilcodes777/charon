// =============================================================================
// charon/config.cpp — TOML configuration loader (toml++ backend)
// =============================================================================

#define TOML_EXCEPTIONS 0   // error_info only, no C++ exceptions
#include <toml++/toml.hpp>
#include <spdlog/spdlog.h>
#include <cstring>
#include "config.hpp"

namespace charon {

// ---------------------------------------------------------------------------
// Helper: pull a value out of the parsed table, log and return false on miss.
// ---------------------------------------------------------------------------
template<typename T>
static bool require(const toml::table& tbl, std::string_view key, T& out) {
    auto node = tbl.at_path(key);
    if (!node) {
        spdlog::error("[config] missing required key: {}", key);
        return false;
    }
    auto val = node.value<T>();
    if (!val) {
        spdlog::error("[config] key '{}' has wrong type", key);
        return false;
    }
    out = *val;
    return true;
}

// ---------------------------------------------------------------------------
// Helper: optional value — use default if key is absent.
// ---------------------------------------------------------------------------
template<typename T>
static void optional(const toml::table& tbl, std::string_view key,
                     T& out, T def) {
    auto node = tbl.at_path(key);
    if (!node) { out = def; return; }
    auto val = node.value<T>();
    out = val ? *val : def;
}

// ---------------------------------------------------------------------------
bool config_load(const char* path, Config* out) {
    assert(path != nullptr);
    assert(out  != nullptr);

    spdlog::info("[config] loading '{}'", path);

    auto result = toml::parse_file(path);
    if (!result) {
        const auto& err = result.error();
        spdlog::error("[config] parse error in '{}': {}",
                      path, err.description());
        return false;
    }
    const toml::table& tbl = result.table();

    bool ok = true;

    // [general] --------------------------------------------------------------
    {
        std::string level{"info"};
        optional(tbl, "general.log_level", level, std::string{"info"});

        const char* valid_levels[] = {"trace", "debug", "info", "warn", "error"};
        bool found = false;
        for (const char* v : valid_levels) {
            if (level == v) { found = true; break; }
        }
        if (!found) {
            spdlog::error("[config] general.log_level '{}' is invalid "
                          "(must be trace|debug|info|warn|error)", level);
            level = "info";
        }

        std::strncpy(out->log_level, level.c_str(), sizeof(out->log_level) - 1);
        out->log_level[sizeof(out->log_level) - 1] = '\0';
    }

    // [datum] ----------------------------------------------------------------
    {
        double lat{}, lon{}, alt{};
        ok &= require(tbl, "datum.origin_latitude_deg",   lat);
        ok &= require(tbl, "datum.origin_longitude_deg",  lon);
        ok &= require(tbl, "datum.origin_altitude_msl_m", alt);
        out->datum_lat_deg   = lat;
        out->datum_lon_deg   = lon;
        out->datum_alt_msl_m = alt;
    }

    // [gnss_quality] ---------------------------------------------------------
    {
        int64_t sused{14}, svis{18};
        double pdop{1.2}, hdop{0.8}, vdop{1.0};
        double ph{0.04}, pv{0.16}, vel{0.01};
        optional(tbl, "gnss_quality.satellites_used",    sused,  (int64_t)14);
        optional(tbl, "gnss_quality.satellites_visible", svis,   (int64_t)18);
        optional(tbl, "gnss_quality.pdop",               pdop,   1.2);
        optional(tbl, "gnss_quality.hdop",               hdop,   0.8);
        optional(tbl, "gnss_quality.vdop",               vdop,   1.0);
        optional(tbl, "gnss_quality.position_covariance_h_m", ph,  0.04);
        optional(tbl, "gnss_quality.position_covariance_v_m", pv,  0.16);
        optional(tbl, "gnss_quality.velocity_covariance_mps", vel, 0.01);
        out->sats_used      = static_cast<uint8_t>(sused);
        out->sats_visible   = static_cast<uint8_t>(svis);
        out->pdop           = static_cast<float>(pdop);
        out->hdop           = static_cast<float>(hdop);
        out->vdop           = static_cast<float>(vdop);
        out->pos_cov_h_m2   = static_cast<float>(ph);
        out->pos_cov_v_m2   = static_cast<float>(pv);
        out->vel_cov_mps2   = static_cast<float>(vel);
    }

    // [input.mock] -----------------------------------------------------------
    {
        std::string mode{"static"};
        double speed{2.0}, radius{20.0}, heading{0.0};
        optional(tbl, "input.mock.mode",        mode,    std::string{"static"});
        optional(tbl, "input.mock.speed_mps",   speed,   2.0);
        optional(tbl, "input.mock.radius_m",    radius,  20.0);
        optional(tbl, "input.mock.heading_deg", heading, 0.0);

        // Validate mode string.
        const char* valid[] = {"static", "circle", "eight", "line"};
        bool found = false;
        for (const char* v : valid) {
            if (mode == v) { found = true; break; }
        }
        if (!found) {
            spdlog::error("[config] input.mock.mode '{}' is invalid "
                          "(must be static|circle|eight|line)", mode);
            ok = false;
        }

        std::strncpy(out->mock_mode, mode.c_str(), sizeof(out->mock_mode) - 1);
        out->mock_mode[sizeof(out->mock_mode) - 1] = '\0';
        out->mock_speed_mps   = speed;
        out->mock_radius_m    = radius;
        out->mock_heading_deg = heading;
    }

    // [outputs.dronecan] -----------------------------------------------------
    {
        std::string iface{"vcan0"};
        int64_t nid{100}, bitrate{1000000};
        double fix_hz{10.0}, aux_hz{1.0};
        ok &= require(tbl, "outputs.dronecan.interface", iface);
        optional(tbl, "outputs.dronecan.node_id",        nid,     (int64_t)100);
        optional(tbl, "outputs.dronecan.bitrate",        bitrate, (int64_t)1000000);
        optional(tbl, "outputs.dronecan.fix_rate_hz",    fix_hz,  10.0);
        optional(tbl, "outputs.dronecan.aux_rate_hz",    aux_hz,  1.0);

        std::strncpy(out->dronecan_iface, iface.c_str(),
                     sizeof(out->dronecan_iface) - 1);
        out->dronecan_iface[sizeof(out->dronecan_iface) - 1] = '\0';
        out->dronecan_node_id  = static_cast<uint8_t>(nid);
        out->dronecan_bitrate  = static_cast<uint32_t>(bitrate);
        out->dronecan_fix_rate_hz = fix_hz;
        out->dronecan_aux_rate_hz = aux_hz;
    }

    if (ok) {
        spdlog::info("[config] loaded OK — iface={} node_id={} datum=({:.4f},{:.4f},{:.1f}m) mode={}",
                     out->dronecan_iface, out->dronecan_node_id,
                     out->datum_lat_deg,  out->datum_lon_deg, out->datum_alt_msl_m,
                     out->mock_mode);
    }
    return ok;
}

} // namespace charon
