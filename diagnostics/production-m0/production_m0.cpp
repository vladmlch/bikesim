// Diagnostic wiring only: real stock model, bootstrap and M0 controller.
#include "cblas_abi.hpp"
#include "engine_call.hpp"
#include "io/value.hpp"
#include "model_access.hpp"
#include "rider/equality_reactions.hpp"
#include "rider/spindle_controller.hpp"
#include "rider/state_codec.hpp"
#include "runtime/runtime.hpp"
#include "writer_config.hpp"
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {
constexpr std::string_view model_sha =
    "9357dd440f78cc6b0d1aa30123296a79289758017c52b63c3f5410f69faeef22";
constexpr double test_crank_nm = 12.;
void need(bool q, const char* message) {
    if (!q) throw std::runtime_error(message);
}
using Bits = std::vector<std::uint64_t>;
Bits bits(const mjtNum* base, mjtSize n) {
    const auto view = model_access::readonly_buffer(base, n);
    Bits out;
    out.reserve(view.size());
    for (double x : view) {
        need(std::isfinite(x), "nonfinite engine scalar");
        out.push_back(std::bit_cast<std::uint64_t>(x));
    }
    return out;
}
struct Pose {
    std::uint64_t time;
    Bits q, v;
    bool operator==(const Pose&) const = default;
};
Pose pose(const mjModel& m, const mjData& d) {
    need(std::isfinite(d.time), "nonfinite clock");
    return {std::bit_cast<std::uint64_t>(d.time), bits(d.qpos, m.nq),
            bits(d.qvel, m.nv)};
}
struct Result {
    Pose pv;
    // Before compute: exact mjSTATE_INTEGRATION, including incoming controls,
    // generalized/Cartesian forces, equality-enable state and warmstart.
    Bits incoming;
    Bits qacc, nonrider_ctrl;
    std::array<double, 2> press{};
    double rear_local{};
    std::size_t active_rider_ctrl = 0;
};
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

void prepare(const runtime::RuntimeBootstrap& b, mjModel& m, mjData& d) {
    // Match the native runtime's model-coefficient/setConst/engine-state
    // order, but deliberately do not instantiate drive/tire/contact writers.
    auto friction = model_access::mutable_buffer(m.dof_frictionloss, m.nv);
    auto sites = model_access::mutable_buffer(m.site_pos, 3 * m.nsite);
    for (const auto& x : b.state.model_mutable.dof_frictionloss) {
        model_access::require_id(x.dof_adr, m.nv, "friction DOF");
        friction[static_cast<std::size_t>(x.dof_adr)] = x.value;
    }
    for (const auto& x : b.state.model_mutable.site_pos) {
        model_access::require_id(x.site_id, m.nsite, "site ID");
        const auto off = static_cast<std::size_t>(x.site_id) * 3;
        std::ranges::copy(x.value, sites.subspan(off, 3).begin());
    }
    engine::set_const(&m, &d);
    engine::set_state(&m, &d, b.state.integration_state.data(),
                      static_cast<int>(mjSTATE_INTEGRATION));
    engine::forward(&m, &d);
}
void no_bad_dynamics(const mjData& d) {
    need(d.warning[mjWARN_BADQPOS].number == 0 &&
         d.warning[mjWARN_BADQVEL].number == 0 &&
         d.warning[mjWARN_BADQACC].number == 0, "engine bad state warning");
}

std::array<double, 3> force(const mjModel& m, const mjData& d,
                            rider::EqualityReactions& r, const char* name) {
    const int eq = model_access::resolve_id(&m, mjOBJ_EQUALITY, name);
    const auto kind = model_access::readonly_buffer(m.eq_type, m.neq, "eq_type");
    need(kind[static_cast<std::size_t>(eq)] == mjEQ_CONNECT,
         "unexpected pedal equality type");
    const auto rows = r.rows_of(&d, eq);
    need(rows.size() == 3, "missing or incomplete pedal reaction");
    const auto f = r.force_on_rider(&d, eq);
    need(f.size() == 3, "unexpected rider reaction width");
    const auto type = model_access::readonly_buffer(d.efc_type, d.nefc);
    const auto id = model_access::readonly_buffer(d.efc_id, d.nefc);
    const auto efc = model_access::readonly_buffer(d.efc_force, d.nefc);
    for (std::size_t i = 0; i < rows.size(); ++i) {
        need(rows[i] >= 0 && rows[i] < d.nefc, "bad solved row");
        const auto j = static_cast<std::size_t>(rows[i]);
        need(type[j] == mjCNSTR_EQUALITY && id[j] == eq && std::isfinite(f[i]) &&
             std::bit_cast<std::uint64_t>(f[i]) == std::bit_cast<std::uint64_t>(efc[j]),
             "public reaction and solved native row differ");
    }
    return {f[0], f[1], f[2]};
}

std::array<double, 3> up_axis(const mjModel& m, const mjData& d,
                              const char* body_name) {
    const int body = model_access::resolve_id(&m, mjOBJ_BODY, body_name);
    const auto matrices = model_access::readonly_buffer(d.xmat, 9 * m.nbody);
    const auto rot = matrices.subspan(static_cast<std::size_t>(body) * 9, 9);
    return {rot[2], rot[5], rot[8]};
}

double project(const std::array<double, 3>& f, const std::array<double, 3>& up) {
    const double projected = blas::ddot(3, f.data(), 1, up.data(), 1);
    need(std::isfinite(projected), "nonfinite solved force projection");
    return projected;
}

Bits engine_state(const mjModel& m, const mjData& d, int mask) {
    const auto n = engine::state_size(&m, mask);
    need(n > 0 && n <= 1024, "unexpected model state width");
    std::vector<double> state(static_cast<std::size_t>(n));
    engine::get_state(&m, &d, state.data(), mask);
    return bits(state.data(), n);
}

Result trial(const runtime::RuntimeBootstrap& b,
             const rider::SpindleConfig& config, const rider::SpindlePose& p,
             const rider::SpindleController::State& controller_state,
             const rider::RiderCommand& command) {
    Model m{engine::load_model_image(b.model.mjb), mj_deleteModel};
    need(m != nullptr, "stock MJB could not load");
    need(m->nq == 26 && m->nv == 26 && m->neq == 7 &&
            m->opt.timestep == b.config.timestep_s, "stock model dimensions/timestep");
    Data d{engine::make_data(m.get()), mj_deleteData};
    need(d != nullptr, "could not allocate engine data");
    prepare(b, *m, *d);
    no_bad_dynamics(*d);
    Result result;
    result.pv = pose(*m, *d);
    const auto mask = static_cast<int>(mjSTATE_INTEGRATION);
    const auto width = engine::state_size(m.get(), mask);
    need(width == 292, "unexpected integration state width");
    result.incoming = engine_state(*m, *d, mask);
    const int except_ctrl = mask & ~static_cast<int>(mjSTATE_CTRL);
    const auto unchanged = engine_state(*m, *d, except_ctrl);
    auto ctrl = std::make_unique<rider::SpindleController>(
        m.get(), p, config, b.config.geometry.crank_length_m);
    need(ctrl->spindle() && ctrl->solver_mode() == rider::SpindleSolverMode::m0,
         "not the stock spindle M0 branch");
    ctrl->restore(controller_state);
    // One explicit, detached controller decision per arm. There is no
    // PhysicalStep, held tick, dynamic interval, or scheduler invocation.
    const auto torque = ctrl->compute(d.get(), command, true,
        b.config.control_period_s, false, std::nullopt, false, std::nullopt);
    need(ctrl->command_enabled() == command.enabled, "unexpected enabled gate");
    need(!torque.empty() && torque.size() == ctrl->joints().size(),
         "M0 command not emitted");
    need(engine_state(*m, *d, mask) == result.incoming,
         "M0 compute changed the live integration input");
    ctrl->write(d.get(), torque);
    const auto values = model_access::readonly_buffer(d->ctrl, m->nu, "ctrl");
    std::vector<bool> owned(values.size(), false);
    for (const auto& j : ctrl->joints()) {
        model_access::require_id(j.actuator_id, m->nu, "rider actuator");
        const auto aid = static_cast<std::size_t>(j.actuator_id);
        need(!owned[aid], "duplicate rider actuator");
        owned[aid] = true;
        need(std::isfinite(values[aid]), "nonfinite applied rider ctrl");
        if (values[aid] != 0.) ++result.active_rider_ctrl;
    }
    for (std::size_t i = 0; i < values.size(); ++i)
        if (!owned[i]) result.nonrider_ctrl.push_back(std::bit_cast<std::uint64_t>(values[i]));
    // Prepared POS/VEL remain valid: the owned writer changed only actuator
    // controls. This call solves accelerations/constraints, not integration.
    need(engine_state(*m, *d, except_ctrl) == unchanged,
         "controller write changed an integration input other than ctrl");
    engine::forward_skip(m.get(), d.get());
    no_bad_dynamics(*d);
    need(pose(*m, *d) == result.pv, "stock solve advanced q/v/time");
    result.qacc = bits(d->qacc, m->nv);

    const auto frame_up = up_axis(*m, *d, "frame");
    rider::EqualityReactions reactions{m.get()};
    const auto front = force(*m, *d, reactions, "connect_foot_front");
    const auto rear = force(*m, *d, reactions, "connect_foot_rear");
    result.press = {project(front, frame_up), project(rear, frame_up)};
    result.rear_local = project(rear, up_axis(*m, *d, "rider_foot_rear"));
    return result;
}

void run(const char* fixture) {
    need(mj_version() == 3012000 && mjVERSION_HEADER == 3012000, "engine version");
    const auto b = std::make_unique<runtime::RuntimeBootstrap>(
        runtime::read_bootstrap(fixture));
    need(b->model.sha256 == model_sha && b->state.model_digest == model_sha &&
            b->state.step == 0, "not the pinned public stock bootstrap");
    auto config = std::make_unique<rider::SpindleConfig>(
        rider::decode_spindle_config(b->config.rider_controller));
    // The production runtime fills these two mandatory fields after the
    // spindle codec. Keep the same typed sources, not stand-in gains.
    const auto writers = std::make_unique<nativecfg::WriterConfig>(
        nativecfg::decode(b->config.writer_config));
    need(writers->drive.has_value(), "fixture drive configuration missing");
    config->reposition_damping_nms_rad =
        writers->drive->policies.pedaling.reposition_damping_nms_rad;
    config->reposition_torque_limit_nm =
        rider::decode_intent_config(b->config.rider_intent, "config.rider_intent")
            .max_crank_torque_nm;
    const auto p = rider::decode_spindle_pose(b->config.geometry.pose,
                                                   "config.geometry.pose");
    const auto state = std::make_unique<rider::SpindleController::State>(
        rider::decode_spindle_state(b->state.rider_controller, "state.rider_controller"));
    need(state->enabled, "fixture rider unavailable");
    rider::RiderCommand enabled;
    enabled.mean_crank_torque_nm = test_crank_nm;
    auto disabled = enabled;
    disabled.enabled = false;
    const auto a = trial(*b, *config, p, *state, enabled);
    const auto z = trial(*b, *config, p, *state, disabled);
    need(a.pv == z.pv && a.incoming == z.incoming &&
                a.nonrider_ctrl == z.nonrider_ctrl, "arm inputs are not identical");
    need(a.active_rider_ctrl > 0 && z.active_rider_ctrl == 0,
         "enabled/disabled actuation control is not discriminating");
    need(a.qacc != z.qacc &&
             std::abs(a.press[1] - z.press[1]) > 1e-8,
         "rear constraint reaction did not respond");
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10)
              << "engine=" << mj_versionString() << " provider=" << blas::provider_name
              << " stock_model=" << model_sha << " fixture_step=0\n"
              << "mean_crank_nm=" << test_crank_nm << " compute_decisions=2"
              << " enabled_nonzero_rider_ctrl=" << a.active_rider_ctrl
              << " disabled_nonzero_rider_ctrl=" << z.active_rider_ctrl << '\n'
              << "front_frame_press_n=" << a.press[0] << "->" << z.press[0]
              << " rear_frame_press_n=" << a.press[1] << "->" << z.press[1]
              << " rear_local_press_n=" << a.rear_local << "->" << z.rear_local << '\n'
              << "incoming_same=true no_q_v_time_advance=true changed_qacc=true"
              << " native_reaction_matches_reader=true\n"
              << "PASS detached stock BikeSim production M0 controller (no runtime interval)\n";
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        run(argv[1]);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
