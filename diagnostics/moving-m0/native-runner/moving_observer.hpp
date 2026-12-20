#pragma once
#include "rider/spindle_controller.hpp"
#include <cstdint>

namespace moving_m0 {
void capture(std::int64_t interval, const mjModel*, const mjData*,
    const rider::SpindleController&, const rider::RiderCommand&,
    bool advance, double dt, bool steady,
    const std::array<bool,4>& support, bool recovery,
    std::optional<double> sensed) noexcept;
}
