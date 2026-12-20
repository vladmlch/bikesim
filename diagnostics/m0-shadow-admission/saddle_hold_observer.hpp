#pragma once
#include "rider/spindle_controller.hpp"
#include "writers/rider_contacts.hpp"
#include <cstdint>

namespace saddle_hold {
// All arguments are borrowed read-only; callbacks keep only owned copies.
enum class NativePath { cached_acc, skip_vel, full };
void plan(std::int64_t, const rider::NamedEntries<double>& held_before,
          const rider::NamedEntries<double>& fresh, const rider::SpindleController&) noexcept;
void begin_force_forward(std::int64_t) noexcept;
void force_entry(std::int64_t, const mjModel*, const mjData*, bool skips_posvel) noexcept;
void integrate_entry(std::int64_t, const mjModel*, const mjData*,
                     const std::optional<writers::RiderPreparedAttachments>&, NativePath) noexcept;
void integrate_exit(std::int64_t, const mjModel*, const mjData*) noexcept;
}
