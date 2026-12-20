// Diagnostic algebra for BikeSim M0, based on 391bde0.
// No model, solver, actuator, or recording is owned by this file.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>

namespace m0_projection {
inline constexpr std::size_t nv_cap = 1024;
struct Leg {
    int hip, knee;
    double gamma_hip, gamma_knee;
};
struct Row {
    double acceleration_n;           // gamma * (M * (a1-a0))_leg
    double through_leg_dofs_n;       // only this leg's two input coordinates
    double through_other_dofs_n;     // remaining input coordinates
    double actuator_n;               // -gamma * (tau1-tau0)_leg, at fixed a
};

inline double finite(double x) {
    if (!std::isfinite(x)) throw std::invalid_argument("nonfinite projection");
    return x;
}

// mul(out, in) must fill both nv-wide buffers at the SAME matrix M.
// Called in sequence with 1+2*2 inputs. M must not change between calls.
template<class Mul>
std::array<Row, 2> project(std::span<const double> a0, std::span<const double> a1,
                           std::span<const double> tau0, std::span<const double> tau1,
                           const std::array<Leg, 2>& legs, Mul&& mul) {
    const auto n = a0.size();
    if (n < 4 || n > nv_cap || a1.size() != n || tau0.size() != n || tau1.size() != n)
        throw std::invalid_argument("bad projection extent");
    const auto idx = [n](int q) {
        if (q < 0 || static_cast<std::size_t>(q) >= n)
            throw std::invalid_argument("bad DOF address");
        return static_cast<std::size_t>(q);
    };
    for (const auto& leg : legs) {
        (void)idx(leg.hip);
        (void)idx(leg.knee);
        (void)finite(leg.gamma_hip);
        (void)finite(leg.gamma_knee);
    }
    const std::array<int, 4> ids{legs[0].hip, legs[0].knee, legs[1].hip, legs[1].knee};
    for (std::size_t i = 0; i < ids.size(); ++i)
        for (std::size_t j = 0; j < i; ++j)
            if (ids[i] == ids[j]) throw std::invalid_argument("duplicate leg DOF");
    std::vector<double> da(n), dt(n), masked(n), result(n);
    for (std::size_t i = 0; i < n; ++i) {
        da[i] = finite(finite(a1[i]) - finite(a0[i]));
        dt[i] = finite(finite(tau1[i]) - finite(tau0[i]));
    }
    const auto make_result = [&](std::span<const double> input) {
        std::ranges::fill(result, std::numeric_limits<double>::quiet_NaN());
        mul(std::span<double>{result}, input);
        for (const auto y : result) (void)finite(y);
    };
    const auto dot = [&](const Leg& l, std::span<const double> v) {
        return finite(l.gamma_hip * v[idx(l.hip)] + l.gamma_knee * v[idx(l.knee)]);
    };
    std::array<Row, 2> rows{};
    make_result(da);
    for (std::size_t i = 0; i < legs.size(); ++i)
        rows[i].acceleration_n = dot(legs[i], result);
    for (std::size_t i = 0; i < legs.size(); ++i) {
        const auto& l = legs[i];
        const auto hip = idx(l.hip), knee = idx(l.knee);
        std::ranges::fill(masked, 0.);
        masked[hip] = da[hip];
        masked[knee] = da[knee];
        make_result(masked);
        rows[i].through_leg_dofs_n = dot(l, result);
        std::ranges::copy(da, masked.begin());
        masked[hip] = masked[knee] = 0.;
        make_result(masked);
        rows[i].through_other_dofs_n = dot(l, result);
        rows[i].actuator_n = -dot(l, dt);
    }
    return rows;
}
} // namespace m0_projection
