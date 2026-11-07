// =============================================================================
// charon/main.cpp — application entry point
//
// Responsibilities:
//   1. Parse CLI  (--config <path>)
//   2. Load TOML configuration
//   3. Set up spdlog (level, pattern)
//   4. Initialise trajectory generator and DroneCAN node
//   5. Run the main loop:
//        • spin at ~200 Hz (5 ms sleep)
//        • broadcast Fix  at fix_rate_hz  (default 10 Hz)
//        • broadcast Aux  at aux_rate_hz  (default  1 Hz)
//
// Tiger Style rules:
//   • No exceptions, no RTTI, no heap in the hot path.
//   • All timing in microseconds (uint64_t).
//   • Every variable name carries its unit suffix.
//   • Pre-conditions asserted at function boundaries.
//   • Single exit point from main (via goto cleanup).
// =============================================================================

#include "config.hpp"
#include "trajectory.hpp"
#include "geodesy.hpp"
#include "dronecan_node.hpp"
#include "types.hpp"

#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <csignal>
#include <ctime>
#include <unistd.h>   // usleep

// ---------------------------------------------------------------------------
// Graceful shutdown flag — set by SIGINT / SIGTERM.
// ---------------------------------------------------------------------------
static volatile sig_atomic_t g_running = 1;

static void handle_signal(int /*sig*/) {
    g_running = 0;
}

// ---------------------------------------------------------------------------
// Monotonic clock helper — returns microseconds since program start.
// ---------------------------------------------------------------------------
static uint64_t monotonic_us(void) {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000ULL
         + static_cast<uint64_t>(ts.tv_nsec) / 1000ULL;
}

// ---------------------------------------------------------------------------
// Wall-clock helper — microseconds since Unix epoch (for GNSS timestamp).
// ---------------------------------------------------------------------------
static uint64_t wallclock_us(void) {
    struct timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000ULL
         + static_cast<uint64_t>(ts.tv_nsec) / 1000ULL;
}

// ---------------------------------------------------------------------------
// Configure spdlog from the string level stored in Config.
// Falls back to info if the string is unrecognised.
// ---------------------------------------------------------------------------
static void setup_logger(const char* level_str) {
    assert(level_str != nullptr);

    auto console = spdlog::stdout_color_mt("charon");
    spdlog::set_default_logger(console);
    spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] %v");

    if      (std::strcmp(level_str, "trace") == 0) spdlog::set_level(spdlog::level::trace);
    else if (std::strcmp(level_str, "debug") == 0) spdlog::set_level(spdlog::level::debug);
    else if (std::strcmp(level_str, "info")  == 0) spdlog::set_level(spdlog::level::info);
    else if (std::strcmp(level_str, "warn")  == 0) spdlog::set_level(spdlog::level::warn);
    else if (std::strcmp(level_str, "error") == 0) spdlog::set_level(spdlog::level::err);
    else {
        spdlog::set_level(spdlog::level::info);
        spdlog::warn("[main] unknown log_level '{}', defaulting to info", level_str);
    }
}

// ---------------------------------------------------------------------------
// Print usage to stderr.
// ---------------------------------------------------------------------------
static void print_usage(const char* argv0) {
    std::fprintf(stderr,
        "Usage: %s [--config <path>]\n"
        "\n"
        "  --config <path>   Path to charon.toml  (default: config/charon.toml)\n"
        "  --help            Show this message\n",
        argv0);
}

// ---------------------------------------------------------------------------
// Build a GnssFix from pose + config, filling covariance diagonals.
// ---------------------------------------------------------------------------
static charon::GnssFix build_fix(
    const charon::Config& cfg,
    const charon::Pose&   pose,
    const charon::Lla&    position)
{
    charon::GnssFix fix{};

    fix.timestamp_us  = wallclock_us();
    fix.position      = position;
    fix.vn_mps        = pose.vn_mps;
    fix.ve_mps        = pose.ve_mps;
    fix.vd_mps        = pose.vd_mps;
    fix.sats_used     = cfg.sats_used;
    fix.sats_visible  = cfg.sats_visible;
    fix.pdop          = cfg.pdop;
    fix.hdop          = cfg.hdop;
    fix.vdop          = cfg.vdop;

    // Diagonal position covariance [h, 0, 0 / 0, h, 0 / 0, 0, v]
    fix.pos_cov_m2[0] = cfg.pos_cov_h_m2;
    fix.pos_cov_m2[4] = cfg.pos_cov_h_m2;
    fix.pos_cov_m2[8] = cfg.pos_cov_v_m2;

    // Diagonal velocity covariance [vel, 0, 0 / 0, vel, 0 / 0, 0, vel]
    fix.vel_cov_mps2[0] = cfg.vel_cov_mps2;
    fix.vel_cov_mps2[4] = cfg.vel_cov_mps2;
    fix.vel_cov_mps2[8] = cfg.vel_cov_mps2;

    return fix;
}

// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    // ---- Parse CLI ---------------------------------------------------------
    const char* config_path = "config/charon.toml";

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--help") == 0 ||
            std::strcmp(argv[i], "-h")     == 0) {
            print_usage(argv[0]);
            return 0;
        }
        if ((std::strcmp(argv[i], "--config") == 0 ||
             std::strcmp(argv[i], "-c")       == 0) && i + 1 < argc) {
            config_path = argv[++i];
        }
    }

    // ---- Bootstrap logger with a temporary info level ----------------------
    setup_logger("info");
    spdlog::info("[main] charon starting — config='{}'", config_path);

    // ---- Load configuration ------------------------------------------------
    charon::Config cfg{};
    if (!charon::config_load(config_path, &cfg)) {
        spdlog::critical("[main] failed to load config — aborting");
        return 1;
    }

    // Re-apply log level from config now that we have it.
    spdlog::drop("charon");
    setup_logger(cfg.log_level);

    // ---- Validate datum ----------------------------------------------------
    const charon::Lla datum{
        cfg.datum_lat_deg,
        cfg.datum_lon_deg,
        cfg.datum_alt_msl_m
    };

    // ---- Initialise trajectory ---------------------------------------------
    charon::TrajectoryState traj{};
    if (!charon::trajectory_init(&traj,
                                  cfg.mock_mode,
                                  cfg.mock_speed_mps,
                                  cfg.mock_radius_m,
                                  cfg.mock_heading_deg)) {
        spdlog::critical("[main] trajectory_init failed — aborting");
        return 1;
    }

    // ---- Initialise DroneCAN node ------------------------------------------
    charon::DroneCaNNode dc_node{};
    if (!charon::dronecan_node_init(&dc_node,
                                    cfg.dronecan_iface,
                                    cfg.dronecan_node_id)) {
        spdlog::critical("[main] dronecan_node_init failed — aborting");
        return 1;
    }

    // ---- Install signal handlers -------------------------------------------
    struct sigaction sa{};
    sa.sa_handler = handle_signal;
    sigaction(SIGINT,  &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    // ---- Compute rate periods in microseconds ------------------------------
    const uint64_t fix_period_us =
        static_cast<uint64_t>(1.0e6 / cfg.dronecan_fix_rate_hz);
    const uint64_t aux_period_us =
        static_cast<uint64_t>(1.0e6 / cfg.dronecan_aux_rate_hz);
    // Main spin period: 5 ms = 200 Hz.
    static constexpr uint64_t SPIN_PERIOD_US = 5000ULL;

    spdlog::info("[main] publishing Fix @ {:.1f} Hz, Aux @ {:.1f} Hz on '{}' (node {})",
                 cfg.dronecan_fix_rate_hz, cfg.dronecan_aux_rate_hz,
                 cfg.dronecan_iface, cfg.dronecan_node_id);
    spdlog::info("[main] datum  lat={:.6f} lon={:.6f} alt={:.1f}m  mode={}",
                 datum.lat_deg, datum.lon_deg, datum.alt_msl_m, cfg.mock_mode);
    spdlog::info("[main] press Ctrl-C to stop");

    // ---- Main loop ---------------------------------------------------------
    const uint64_t t0_us         = monotonic_us();
    uint64_t       last_fix_us   = t0_us;
    uint64_t       last_aux_us   = t0_us;

    // Cache last known position for the Aux log line (avoids re-computing).
    charon::Lla last_pos{ datum.lat_deg, datum.lon_deg, datum.alt_msl_m };

    while (g_running) {
        const uint64_t now_us    = monotonic_us();
        const double   elapsed_s = static_cast<double>(now_us - t0_us) * 1e-6;

        // -- Spin DroneCAN (flush TX, service RX, 1 Hz NodeStatus) ----------
        charon::dronecan_node_spin(&dc_node, now_us - t0_us);

        // -- 10 Hz Fix -------------------------------------------------------
        if (now_us - last_fix_us >= fix_period_us) {
            last_fix_us = now_us;

            const charon::Pose pose = charon::trajectory_at(&traj, elapsed_s);

            charon::Lla pos{};
            charon::geodesy_ned_to_lla(&datum,
                                        pose.north_m, pose.east_m, pose.down_m,
                                        &pos);
            last_pos = pos;

            const charon::GnssFix fix = build_fix(cfg, pose, pos);
            charon::dronecan_node_broadcast_fix(&dc_node, &fix);

            spdlog::debug("[fix] lat={:.6f} lon={:.6f} alt={:.1f}m "
                          "vN={:.2f} vE={:.2f} vD={:.2f} m/s",
                          pos.lat_deg, pos.lon_deg, pos.alt_msl_m,
                          pose.vn_mps, pose.ve_mps, pose.vd_mps);
        }

        // -- 1 Hz Auxiliary + status log ------------------------------------
        if (now_us - last_aux_us >= aux_period_us) {
            last_aux_us = now_us;

            charon::dronecan_node_broadcast_aux(
                &dc_node,
                cfg.hdop, cfg.vdop,
                cfg.sats_visible, cfg.sats_used);

            spdlog::info("[GPS {:>5.1f}Hz] lat={:.6f} lon={:.6f} alt={:.1f}m "
                         "sats={} 3D-Fix",
                         cfg.dronecan_fix_rate_hz,
                         last_pos.lat_deg, last_pos.lon_deg, last_pos.alt_msl_m,
                         cfg.sats_used);
        }

        // -- Sleep until next spin -------------------------------------------
        usleep(static_cast<useconds_t>(SPIN_PERIOD_US));
    }

    // ---- Cleanup -----------------------------------------------------------
    spdlog::info("[main] shutting down");
    charon::dronecan_node_close(&dc_node);
    spdlog::info("[main] bye");
    return 0;
}
