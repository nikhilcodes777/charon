// =============================================================================
// charon/config.hpp — TOML configuration loader
//
// Tiger Style: one public function, returns bool (success/failure), writes
// into an out-param, emits structured spdlog messages on every error.
// =============================================================================
#pragma once

#include "types.hpp"

namespace charon {

// Load the TOML file at `path_` into `*out`.
// Returns true on success; logs every problem and returns false on failure.
bool config_load(const char* path, Config* out);

} // namespace charon
