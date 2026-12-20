// Standalone synthetic native test for MuJoCo 3.12.0. No BikeSim inputs.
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
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {
static_assert(mjVERSION_HEADER == 3012000);
static_assert(sizeof(mjtNum) == sizeof(std::uint64_t));
constexpr char mjcf[] = R"XML(
<mujoco model="detached-connect">
  <option gravity="0 0 0" jacobian="dense" solver="Newton" timestep="0.002"/>
  <worldbody>
    <body name="driven">
      <inertial pos="0 0 0" mass="2" diaginertia="1 1 1"/>
      <joint name="driven_x" type="slide" axis="1 0 0"/>
      <joint name="driven_y" type="slide" axis="0 1 0"/>
      <joint name="driven_z" type="slide" axis="0 0 1"/>
    </body>
    <body name="follower">
      <inertial pos="0 0 0" mass="3" diaginertia="1 1 1"/>
      <joint name="follower_x" type="slide" axis="1 0 0"/>
      <joint name="follower_y" type="slide" axis="0 1 0"/>
      <joint name="follower_z" type="slide" axis="0 0 1"/>
    </body>
  </worldbody>
  <equality>
    <connect name="pair" body1="driven" body2="follower" anchor="0 0 0"/>
  </equality>
  <actuator>
    <motor name="drive" joint="driven_x" gear="1"/>
  </actuator>
</mujoco>
)XML";

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

template<class T>
std::span<const T> view(const T* ptr, mjtSize n) {
    require(n >= 0 && n <= 1024 && (ptr != nullptr || n == 0), "buffer extent");
    return {ptr, static_cast<std::size_t>(n)};
}
using Bits = std::vector<std::uint64_t>;
std::uint64_t bits(mjtNum x) {
    require(std::isfinite(x), "nonfinite model value");
    return std::bit_cast<std::uint64_t>(x);
}
Bits num(const mjtNum* ptr, mjtSize n) {
    Bits out;
    for (const auto x : view(ptr, n)) out.push_back(bits(x));
    return out;
}
std::vector<int> ints(const int* ptr, mjtSize n) {
    const auto s = view(ptr, n);
    return {s.begin(), s.end()};
}

struct Pose {
    std::uint64_t time;
    Bits q, v;
    bool operator==(const Pose&) const = default;
};
Pose pose(const mjModel& m, const mjData& d) {
    return {bits(d.time), num(d.qpos, m.nq), num(d.qvel, m.nv)};
}
struct Prepared {
    Pose pv;
    Bits act, ctrl, q_applied, x_applied, warm, mass, bias, jac, residual;
    std::vector<int> type, id;
    bool equality_active;
    bool operator==(const Prepared&) const = default;
};
Prepared prepared(const mjModel& m, const mjData& d) {
    require(d.ncon == 0 && d.nefc == 3 && d.nJ == 18 && !mj_isSparse(&m),
            "expected one native point equality and no contacts");
    return {pose(m, d), num(d.act, m.na), num(d.ctrl, m.nu),
            num(d.qfrc_applied, m.nv), num(d.xfrc_applied, 6 * m.nbody),
            num(d.qacc_warmstart, m.nv), num(d.M, m.nC), num(d.qfrc_bias, m.nv),
            num(d.efc_J, d.nJ), num(d.efc_pos, d.nefc),
            ints(d.efc_type, d.nefc), ints(d.efc_id, d.nefc),
            static_cast<bool>(view(d.eq_active, m.neq)[0])};
}

struct Solved {
    Bits acc, efc, generalized_constraint, actuator;
    std::vector<int> type, id;
    bool operator==(const Solved&) const = default;
};
Solved solved(const mjModel& m, const mjData& d) {
    require(d.nefc == 3 && d.ncon == 0, "solved row count");
    return {num(d.qacc, m.nv), num(d.efc_force, d.nefc),
            num(d.qfrc_constraint, m.nv), num(d.actuator_force, m.nout),
            ints(d.efc_type, d.nefc), ints(d.efc_id, d.nefc)};
}

void no_warnings(const mjData& d) {
    for (const auto& w : d.warning)
        require(w.number == 0, "MuJoCo warning");
}

using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
Data own_data(const mjModel& m) {
    Data d{mj_makeData(&m), mj_deleteData};
    require(d != nullptr, "mj_makeData");
    return d;
}
Data clone(const mjModel& m, const mjData& source) {
    auto dst = own_data(m);
    require(mj_copyData(dst.get(), &m, &source) == dst.get(), "mj_copyData");
    require(dst.get() != &source && dst->qpos != source.qpos &&
                dst->ctrl != source.ctrl && dst->efc_force != source.efc_force,
            "copy aliases its source");
    return dst;
}
std::size_t address(const mjModel& m, const char* name, bool velocity) {
    const int id = mj_name2id(&m, mjOBJ_JOINT, name);
    require(id >= 0 && id < m.njnt, "unknown joint");
    const int index = velocity ? m.jnt_dofadr[id] : m.jnt_qposadr[id];
    require(index >= 0 && index < (velocity ? m.nv : m.nq), "joint address");
    return static_cast<std::size_t>(index);
}

void exercise() {
    require(mj_version() == mjVERSION_HEADER &&
                std::string_view(mj_versionString()) == "3.12.0",
            "header/runtime version mismatch");
    mjVFS vfs{};
    mj_defaultVFS(&vfs);
    struct VfsDeletion {
        mjVFS& v;
        ~VfsDeletion() { mj_deleteVFS(&v); }
    } cleanup{vfs};
    constexpr char filename[] = "detached.xml";
    require(mj_addBufferVFS(&vfs, filename, mjcf, static_cast<int>(sizeof(mjcf) - 1)) == 0,
            "MJCF in-memory VFS");
    std::array<char, 1024> error{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{
        mj_loadXML(filename, &vfs, error.data(), static_cast<int>(error.size())),
        mj_deleteModel};
    if (!model) throw std::runtime_error(error.data());
    const mjModel& m = *model;
    require(m.nq == 6 && m.nv == 6 && m.na == 0 && m.nu == 1 && m.nout == 1 &&
                m.neq == 1 && m.nplugin == 0 &&
                m.eq_type[0] == mjEQ_CONNECT &&
                !mjcb_control && !mjcb_passive && !mjcb_contactfilter,
            "unexpected synthetic model layout or callback");
    const int eq = mj_name2id(&m, mjOBJ_EQUALITY, "pair");
    require(eq == 0 && mj_name2id(&m, mjOBJ_ACTUATOR, "drive") == 0, "model ID");
    auto source = own_data(m);
    const auto drive = address(m, "driven_x", true);
    const auto follow = address(m, "follower_x", true);
    require(drive != follow, "x DOF uniqueness");
    source->qpos[address(m, "driven_x", false)] = 0.125;
    source->qpos[address(m, "follower_x", false)] = 0.125;
    source->qvel[drive] = source->qvel[follow] = 0.25;
    source->time = 0.375;
    source->ctrl[0] = 4;
    const auto incoming = pose(m, *source);
    // Full prepare establishes caches exactly where the following skip assumes.
    mj_forward(&m, source.get());
    no_warnings(*source);
    require(pose(m, *source) == incoming, "prepare advanced pose/time");
    const auto original = prepared(m, *source);
    const auto original_solution = solved(m, *source);
    require(original.equality_active && original.type == std::vector<int>(3, mjCNSTR_EQUALITY) &&
                original.id == std::vector<int>(3, eq), "active equality row identity");
    const auto jac = view(source->efc_J, source->nJ);
    for (std::size_t column = 0; column < static_cast<std::size_t>(m.nv); ++column)
        require(jac[column] == (column == drive ? 1. : column == follow ? -1. : 0.),
                "first row is not the world-x point equality");

    auto a = clone(m, *source);
    auto b = clone(m, *source);
    auto c = clone(m, *source);
    require(a->qpos != b->qpos && a->qpos != c->qpos && b->qpos != c->qpos &&
                a->efc_force != b->efc_force && a->efc_force != c->efc_force &&
                b->efc_force != c->efc_force, "scratch buffers alias");
    for (const auto* d : {a.get(), b.get(), c.get()})
        require(prepared(m, *d) == original && solved(m, *d) == original_solution,
                "copy does not include prepared POS/VEL and existing solve");

    c->ctrl[0] = 16;
    auto exact_contrast = original;
    exact_contrast.ctrl[0] = bits(16.);
    require(prepared(m, *c) == exact_contrast &&
                prepared(m, *a) == original && prepared(m, *b) == original,
            "contrast modified more than one actuator command");

    for (auto* d : {a.get(), b.get(), c.get()}) {
        mj_forwardSkip(&m, d, mjSTAGE_VEL, 1);
        no_warnings(*d);
        require(pose(m, *d) == incoming, "detached solve advanced pose/time");
    }
    const auto first = solved(m, *a), second = solved(m, *b), changed = solved(m, *c);
    require(first == second, "identical copies solve differently");
    require(first.type == original.type && first.id == original.id &&
                changed.type == first.type && changed.id == first.id,
            "live constraint rows changed identity");
    require(changed.actuator != first.actuator &&
                std::abs(c->qacc[drive] - a->qacc[drive]) > 1e-6 &&
                std::abs(c->qacc[follow] - a->qacc[follow]) > 1e-6 &&
                std::abs(c->efc_force[0] - a->efc_force[0]) > 1e-6 &&
                changed.generalized_constraint != first.generalized_constraint,
            "actuator contrast did not change solved acceleration and constraint");
    require(prepared(m, *source) == original && solved(m, *source) == original_solution,
            "original assembly changed");
    no_warnings(*source);
    std::cout << std::setprecision(std::numeric_limits<mjtNum>::max_digits10)
              << "engine=" << mj_versionString()
              << " rows=3 equality_id=" << eq << " contacts=0"
              << " copies_bit_equal=true no_time_q_v_advance=true source_unchanged=true\n"
              << "ctrl=" << a->ctrl[0] << "->" << c->ctrl[0]
              << " driven_qacc=" << a->qacc[drive] << "->" << c->qacc[drive]
              << " follower_qacc=" << a->qacc[follow] << "->" << c->qacc[follow]
              << " equality_force_x=" << a->efc_force[0] << "->" << c->efc_force[0] << '\n'
              << "PASS synthetic detached-connect native solve; no integration\n";
}
} // namespace

int main() {
    try {
        exercise();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
