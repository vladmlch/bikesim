#pragma once
#include "rider/spindle_controller.hpp"
#include <array>
#include <cstdint>
#include <optional>

namespace workpair {
using Plan = rider::NamedEntries<double>;
bool replaced_period(std::int64_t);
void before_compute(std::int64_t, const mjModel*, const mjData*,
                    const rider::SpindleController&, const rider::RiderCommand&,
                    double, const std::array<bool,4>&, bool, double);
void select(std::int64_t, const rider::SpindleController&, const Plan&, Plan&);
void before_write(std::int64_t, const rider::SpindleController&, const Plan&);
enum class Path { cached_acc, skip_vel, full };
void before_integrate(std::int64_t, const mjModel*, const mjData*, Path);
void after_integrate(std::int64_t, const mjModel*, const mjData*);
void after_forward(std::int64_t, const mjModel*, const mjData*);
void after_publish_raw(std::int64_t, const mjModel*, const mjData*);
rider::NamedEntries<rider::JointTerms> held_terms(std::int64_t, const Plan&);
}
