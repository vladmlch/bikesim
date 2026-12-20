// Standalone synthetic regression; never reads an actual recording.
#include "m0_projection.hpp"
#include <iomanip>
#include <iostream>
#include <iterator>
#include <string_view>

using namespace m0_projection;

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const std::string_view mode{argv[1]};
    constexpr std::size_t n = 6;
    // Symmetric, strictly diagonally dominant positive matrix; intentionally
    // couples leg and non-leg coordinates. Addresses are not slot indices.
    constexpr double mass[n][n]{
        {8, 1, 0, 0, 1, 0}, {1, 9, 0, 0, 1, 2},
        {0, 0, 7, 2, 0, 1}, {0, 0, 2, 8, 0, 1},
        {1, 1, 0, 0, 9, 2}, {0, 2, 1, 1, 2, 10}};
    std::array<Leg, 2> legs{{{4, 1, 0.5, -2.0}, {0, 3, -1.0, 1.5}}};
    std::array<double, n> a0{1, -2, 3, 0, 3, 2};
    std::array<double, n> a1{3, -1, 5, -1, -1, 6};
    std::array<double, n> t0{1, 4, 0, 2, 5, -1};
    std::array<double, n> t1{3, 1, 0, 2, 5, -1};
    const auto mul = [&](std::span<double> out, std::span<const double> in) {
        for (std::size_t k = 0; k < n; ++k) {
            if (mode == "incomplete" && k + 1 == n) break;
            double sum = 0.;
            for (std::size_t j = 0; j < n; ++j)
                sum += mass[k][j] * in[j];
            out[k] = mode == "nonfinite-result"
                ? std::numeric_limits<double>::infinity() : sum;
        }
    };
    std::span<const double> input = a1;
    if (mode == "other-only") { a1[1] = a0[1]; a1[4] = a0[4]; }
    else if (mode == "zero") { a1 = a0; t1 = t0; }
    else if (mode == "swap") { std::swap(a0, a1); std::swap(t0, t1); }
    else if (mode == "bad-width") input = input.first(n - 1);
    else if (mode == "bad-address") legs[0].hip = static_cast<int>(n);
    else if (mode == "negative-address") legs[0].knee = -1;
    else if (mode == "duplicate-address") legs[1].hip = legs[0].knee;
    else if (mode == "bad-gamma") legs[0].gamma_knee = std::numeric_limits<double>::quiet_NaN();
    else if (mode == "bad-a") a1[2] = std::numeric_limits<double>::infinity();
    else if (mode == "bad-tau") t0[5] = std::numeric_limits<double>::quiet_NaN();
    else if (mode == "overflow") {
        a0[2] = -std::numeric_limits<double>::max();
        a1[2] = std::numeric_limits<double>::max();
    } else if (mode != "baseline" && mode != "incomplete" && mode != "nonfinite-result") return 2;
    try {
        const auto s = project(a0, input, t0, t1, legs, mul);
        std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
        for (const auto& r : s)
            std::cout << r.acceleration_n << " " << r.through_leg_dofs_n << " "
                      << r.through_other_dofs_n << " " << r.actuator_n << "\n";
    } catch (const std::invalid_argument&) {
        std::cerr << "invalid-projection\n";
        return 3;
    }
}
