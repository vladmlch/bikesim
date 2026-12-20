// Multi-tick shadow M0: live inputs borrowed read-only, decisions owned.
#include "shadow_transaction_v2.hpp"
#include "io/json.hpp"
#include <charconv>
#include "numeric_sum.hpp"
#include <cfenv>
#include "cblas_abi.hpp"
#include "saddle_hold_observer.hpp"
#include "rider/equality_reactions.hpp"
#include "rider/state_codec.hpp"
#include <bit>
#include "moving_observer.hpp"
#include "engine_call.hpp"
#include "io/hash.hpp"
#include "model_access.hpp"
#include "runtime/runtime.hpp"
#include "runtime/value_readers.hpp"
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
constexpr std::int64_t horizon = 28, control_steps = 4;
constexpr std::array<std::int64_t,4> observed_ticks{12,16,20,24};
std::optional<std::size_t> slot_index(std::int64_t x) {
    const auto at=std::ranges::find(observed_ticks,x);
    if(at==observed_ticks.end()) return {};
    return static_cast<std::size_t>(at-observed_ticks.begin());
}
void shadow_before(std::int64_t,double,const rider::SpindleController&) noexcept;
constexpr std::string_view model_sha =
    "9357dd440f78cc6b0d1aa30123296a79289758017c52b63c3f5410f69faeef22";
constexpr double rig_dt = 0.00125;
struct Ids {std::size_t root, crankq, crankv;};
Ids ids(const mjModel& m) {
    const auto get = [&m](const char* n, bool q) {
        const auto id = model_access::resolve_id(&m, mjOBJ_JOINT, n);
        const auto a = model_access::readonly_buffer(q ? m.jnt_qposadr : m.jnt_dofadr, m.njnt);
        const auto adr = a[static_cast<std::size_t>(id)];
        model_access::require_id(adr, q ? m.nq : m.nv, "qpos or qvel address");
        return static_cast<std::size_t>(adr);
    };
    return {get("root_x",false), get("crank_spin",true), get("crank_spin",false)};
}
struct Due {
    std::int64_t i;
    double t, dt, mean_torque, target_rate;
    bool enabled, reposition;
    std::optional<double> target_phase, old_sensed;
    std::array<bool,4> support;
    std::array<std::string,9> joints;
    std::string state_sha;
};
std::array<std::optional<Due>,2> ticks;
std::exception_ptr capture_error;
bool arm_capture=false;
} // namespace

void moving_m0::capture(std::int64_t i,const mjModel* m,const mjData* d,
    const rider::SpindleController& ctrl,const rider::RiderCommand& cmd,
    bool advance,double dt,bool steady,const std::array<bool,4>& support,
    bool recovery,std::optional<double> sensed) noexcept {
    (void)recovery;
    if (arm_capture && advance && !steady && slot_index(i)) shadow_before(i,d->time,ctrl);
    if (!arm_capture || capture_error || !advance || (i!=12 && i!=16)) return;
    try {
        auto& dst=ticks.at(i==12 ? 0U : 1U);
        require(!dst && !steady && ctrl.spindle() &&
                ctrl.solver_mode()==rider::SpindleSolverMode::m0 &&
                ctrl.joints().size()==9 && dt==4.*rig_dt,
                "unexpected moving M0 entry");
        const auto n=engine::state_size(m,static_cast<int>(mjSTATE_INTEGRATION));
        require(n==292,"integration state width");
        std::vector<double> state(static_cast<std::size_t>(n));
        engine::get_state(m,d,state.data(),static_cast<int>(mjSTATE_INTEGRATION));
        require(std::ranges::all_of(state,[](double x){return std::isfinite(x);}),
                "integration state nonfinite");
        Due due{.i=i,.t=d->time,.dt=dt,.mean_torque=cmd.mean_crank_torque_nm,
                .target_rate=cmd.crank_target_rate_rad_s,.enabled=cmd.enabled,
                .reposition=cmd.crank_reposition,.target_phase=cmd.crank_target_phase_rad,
                .old_sensed=sensed,.support=support,.joints={},
                .state_sha=bike::io::sha256(std::as_bytes(std::span{state}))};
        for(std::size_t k=0;k<due.joints.size();++k) due.joints[k]=ctrl.joints().at(k).name;
        dst=std::move(due);
    } catch(...) { capture_error=std::current_exception(); }
}

namespace {
namespace sw = runtime::sample_wire;
using runtime::WireObject;

const WireObject* field(const WireObject& x, const char* key) {
    const auto* p=sw::find(x,key);
    return p && !sw::is_none(*p) ? &sw::object(*p) : nullptr;
}
std::optional<double> value(const WireObject* x,const char* key) {
    if (!x) return {};
    const auto* p=sw::find(*x,key);
    if (!p || sw::is_none(*p)) return {};
    const double n=sw::number(*p);
    require(std::isfinite(n),"nonfinite recorded field");
    return n;
}
double mandatory(const WireObject* x,const char* key) {
    const auto one=value(x,key);
    if (!one) throw std::runtime_error(std::string("missing recorded field: ")+key);
    return *one;
}
const WireObject* sub(const WireObject* x, const char* key) {
    return x ? field(*x,key) : nullptr;
}
void cell(std::ostream& out,const std::optional<double>& v) {
    out << '\t'; if(v) out << *v;
}

struct Row {
    std::int64_t id;
    double start,end,root,phase,rate,front,rear;
    bool moving() const { return root >= .10 && std::abs(rate) >= 1.; }
    double diff() const { return front-rear; }
};
Row record(std::ostream& out,const runtime::PhysicalSampleData& s, const Ids& i) {
    const auto* weld=field(s.channels,"rider_welds");
    const auto* as=field(s.channels,"attachment_samples");
    const auto* f=sub(as,"foot_front"); const auto* r=sub(as,"foot_rear");
    const auto* saddle=sub(as,"saddle");
    const auto* gl=sub(as,"grip_left"); const auto* gr=sub(as,"grip_right");
    const auto* tires=field(s.channels,"tires");
    const auto* drive=field(s.channels,"drive");
    Row row{s.interval_id,s.time_s,s.end_time_s,s.qvel.at(i.root),s.qpos.at(i.crankq),
            s.qvel.at(i.crankv),mandatory(weld,"front_pedal_press_n"),
            mandatory(weld,"rear_pedal_press_n")};
    require(f && r &&
        sw::string(sw::required(*f,"kind"))=="foot" &&
        sw::string(sw::required(*r,"kind"))=="foot", "pedal sample kind");
    out<<row.id<<'\t'<<row.start<<'\t'<<row.end<<'\t'<<row.root<<'\t'<<row.phase
       <<'\t'<<row.rate<<'\t'<<row.front<<'\t'<<row.rear
       <<'\t'<<mandatory(f,"normal_n")<<'\t'<<mandatory(r,"normal_n");
    cell(out,value(f,"gap_m")); cell(out,value(r,"gap_m"));
    cell(out,value(weld,"saddle_support_n")); cell(out,value(saddle,"normal_n"));
    cell(out,value(saddle,"gap_m")); cell(out,value(gl,"pull_n")); cell(out,value(gr,"pull_n"));
    cell(out,value(sub(tires,"front"),"normal_load_n")); cell(out,value(sub(tires,"rear"),"normal_load_n"));
    cell(out,value(drive,"motor_torque_nm"));
    out << '\t';
    if (drive) if(const auto* x=sw::find(*drive,"shift_active"); x && !sw::is_none(*x))
        out << (sw::boolean(*x) ? 1 : 0);
    out << '\n'; out.flush();
    require(static_cast<bool>(out),"accepted output write");
    return row;
}
void pose_row(std::ostream& out,const runtime::PhysicalSampleData& s) {
    require(s.qpos.size()==26 && s.qvel.size()==26,"pose sample width");
    out<<s.interval_id<<'\t'<<s.time_s<<'\t'<<s.end_time_s;
    for(const auto* values:{&s.qpos,&s.qvel})
        for(const auto x:*values) { require(std::isfinite(x),"pose nonfinite"); out<<'\t'<<x; }
    const auto* status=field(s.channels,"model_status");
    require(status!=nullptr,"model status absent");
    out<<'\t'<<(sw::boolean(sw::required(*status,"model_valid")) ? 1 : 0);
    const auto* violation=sub(status,"first_model_violation");
    out<<'\t';
    if(violation) out<<sw::integer(sw::required(*violation,"interval_id"));
    out<<'\t';
    if(violation) {
        const auto& reasons=sw::array(sw::required(*violation,"reasons"));
        for(std::size_t k=0;k<reasons.size();++k) {
            if(k) out<<';';
            const auto& reason=sw::string(reasons[k]);
            require(reason.find_first_of("\t\r\n;")==std::string::npos,"violation token");
            out<<reason;
        }
    }
    out<<'\n'; out.flush();
    require(static_cast<bool>(out),"pose output write");
}
std::ofstream stream(const char* path) {
    std::ofstream out(path,std::ios::out|std::ios::trunc);
    require(static_cast<bool>(out),"output open");
    out<<std::setprecision(std::numeric_limits<double>::max_digits10);
    return out;
}
bool flag(const WireObject& object,const char* key) {
    return sw::boolean(sw::required(object,key));
}
const WireObject& object(const WireObject& parent,const char* key) {
    return sw::object(sw::required(parent,key));
}
std::string safe_token(const std::string& value) {
    require(!value.empty() && value.find_first_of("\t\r\n;")==std::string::npos,"bad token");
    return value;
}
struct Gate { double t,n,cap,m; };
Gate saddle_row(std::ostream& out,const runtime::PhysicalSampleData& sample,
                const runtime::AttachmentBudget& budget) {
    const auto& aw=object(object(sample.channels,"attachment_samples"),"saddle");
    const auto& w=object(sample.channels,"rider_welds");
    const auto& settled=object(w,"saddle");
    const auto& xyz=sw::array(sw::required(settled,"force_on_rider_n"));
    const auto& launch=object(sample.channels,"rider_launch");
    const auto& allocation=object(sample.channels,"rider_allocation");
    require(xyz.size()==3 && sw::string(sw::required(aw,"kind"))=="saddle",
            "expected saddle pin sample");
    rider::AttachmentSample a;
    a.kind="saddle";
    a.normal_n=mandatory(&aw,"normal_n");
    a.tangent_n=mandatory(&aw,"tangent_n");
    a.moment_nm=mandatory(&aw,"moment_nm");
    a.gap_m=mandatory(&aw,"gap_m");
    a.pull_n=mandatory(&aw,"pull_n");
    a.half_patch_m=mandatory(&aw,"half_patch_m");
    const double cap=budget.saddle_shear_n+budget.saddle_mu*std::max(0.,a.normal_n);
    const double margin=std::abs(a.tangent_n)-cap;
    const auto projected=runtime::attachment_violations(a,budget);
    const bool friction=std::ranges::find(projected,"friction")!=projected.end();
    const auto& reasons=sw::array(sw::required(sample.channels,"attachment_violations"));
    const bool emitted=std::ranges::any_of(reasons,[](const runtime::Wire& reason) {
        return sw::string(reason)=="saddle.friction";
    });
    require(friction==(margin>0.) && emitted==friction,"native first friction gate disagreement");
    const auto& status=object(sample.channels,"model_status");
    const bool valid=flag(status,"model_valid");
    const auto* first=sub(&status,"first_model_violation");
    require(valid==(sample.interval_id<16) && ((first==nullptr)==valid),"first violation order changed");
    if(first)
        require(sw::integer(sw::required(*first,"interval_id"))==16,"wrong first violation interval");
    out<<sample.interval_id<<'\t'<<sample.time_s<<'\t'<<sample.end_time_s<<'\t'
       <<a.normal_n<<'\t'<<a.tangent_n<<'\t'<<cap<<'\t'<<margin<<'\t'
       <<a.gap_m<<'\t'<<a.moment_nm;
    for(const auto& v:xyz) {
        const double x=sw::number(v);
        require(std::isfinite(x),"native force nonfinite");
        out<<'\t'<<x;
    }
    out<<'\t'<<mandatory(&w,"saddle_support_n")<<'\t'<<mandatory(&w,"saddle_shear_n")
       <<'\t'<<mandatory(&settled,"normal_n")<<'\t'<<mandatory(&settled,"tangent_n")
       <<'\t'<<(flag(settled,"would_slip") ? 1 : 0)<<'\t'<<(flag(settled,"would_separate") ? 1 : 0)
       <<'\t'<<(valid ? 1 : 0)<<'\t'<<(emitted ? 1 : 0)
       <<'\t'<<safe_token(sw::string(sw::required(launch,"phase")))
       <<'\t'<<mandatory(&launch,"effort_nm");
    cell(out,value(&allocation,"crank_task_nm"));
    cell(out,value(&allocation,"crank_torque_target_nm"));
    out<<'\t';
    for(std::size_t i=0;i<reasons.size();++i) {
        if(i) out<<';';
        out<<safe_token(sw::string(reasons[i]));
    }
    out<<'\n';
    return {a.tangent_n,a.normal_n,cap,margin};
}
void efforts(std::ostream& out,const runtime::PhysicalSampleData& s,
             std::span<const std::string> joint_names) {
    require(sw::string(sw::required(s.channels,"rider_effort_observation"))==
            "solved_actuator_force_at_incoming_interval","unknown delivered effort phase");
    const auto& delivered=object(s.channels,"rider_active_delivered_nm");
    const auto& commanded=object(s.channels,"rider_joint_torques");
    require(delivered.size()==joint_names.size() && commanded.size()==joint_names.size(),
            "rider effort coverage");
    for(const auto& name:joint_names) {
        out<<s.interval_id<<'\t'<<safe_token(name)<<'\t'
           <<mandatory(&delivered,name.c_str())<<'\t'<<mandatory(&commanded,name.c_str())<<'\n';
    }
}
void due_row(std::ostream& out,const Due& d,const runtime::PhysicalSampleData& s) {
    require(d.i==s.interval_id && d.t==s.time_s,"due to accepted clock mismatch");
    out<<d.i<<'\t'<<d.t<<'\t'<<d.dt<<'\t'<<(d.enabled ? 1 : 0)<<'\t'<<(d.reposition ? 1 : 0)
       <<'\t'<<d.mean_torque<<'\t'<<d.target_rate;
    cell(out,d.target_phase);
    cell(out,d.old_sensed);
    for(const auto b:d.support) out<<'\t'<<(b ? 1 : 0);
    out<<'\t'<<d.state_sha<<'\n';
}

} // namespace

namespace {
using Data = std::unique_ptr<mjData,decltype(&mj_deleteData)>;
using Plan = rider::NamedEntries<double>;
constexpr int integration = static_cast<int>(mjSTATE_INTEGRATION);
constexpr int except_ctrl = integration & ~static_cast<int>(mjSTATE_CTRL);
constexpr int mutable_warm = static_cast<int>(mjSTATE_WARMSTART);
constexpr int clock_and_pose = mjSTATE_TIME|mjSTATE_QPOS|mjSTATE_QVEL;
constexpr double force_tolerance = 1e-8, gap_tolerance = 1e-10, sign_tolerance = 1e-6;
bool equal_bits(double x,double y) {
    return std::bit_cast<std::uint64_t>(x)==std::bit_cast<std::uint64_t>(y);
}
bool equal_bits(std::span<const double> x,std::span<const double> y) {
    return std::ranges::equal(x,y,[](double a,double b){return equal_bits(a,b);});
}
bool equal_plan(const Plan& a,const Plan& b) {
    return std::ranges::equal(a,b,[](const auto& x,const auto& y) {
        return x.first==y.first && equal_bits(x.second,y.second);
    });
}
double planned(const Plan& p,const std::string& k) {
    const auto it=std::ranges::find(p,k,&Plan::value_type::first);
    require(it!=p.end() && std::isfinite(it->second),"unavailable plan actuator");
    return it->second;
}
std::vector<double> state(const mjModel& m,const mjData& d,int mask) {
    const auto n=engine::state_size(&m,mask);
    require(n>0 && n<=1024,"state extent");
    std::vector<double> v(static_cast<std::size_t>(n));
    engine::get_state(&m,&d,v.data(),mask);
    require(std::ranges::all_of(v,[](double x){return std::isfinite(x);}),"nonfinite state");
    return v;
}
std::vector<std::byte> image(const mjModel& m) {
    const auto n=mj_sizeModel(&m);
    require(n>0 && n<=32*1024*1024,"model image extent");
    std::vector<std::byte> bytes(static_cast<std::size_t>(n));
    mj_saveModel(&m,nullptr,bytes.data(),static_cast<int>(n));
    return bytes;
}
std::string hash(std::span<const double> v) {
    return bike::io::sha256(std::as_bytes(v));
}
struct CookedPlan {
    Plan prior, fresh;
    rider::SpindleConfig config;
    rider::SpindleController::State controller;
    std::vector<rider::SpindleController::JointEntry> joints;
};
struct PreparedFrame {
    std::vector<std::byte> model_bytes;
    std::vector<double> full, ex_ctrl, posvel_time;
    Model m{nullptr,mj_deleteModel};
    Data d{nullptr,mj_deleteData};
};
struct NativeRows {
    rider::RowList ids;
    std::vector<double> force;
    std::vector<double> position;
};
struct LiveSolved {
    NativeRows rows;
    std::vector<double> actuators;
};
struct HookState {
    bool expect_force=false;
    std::optional<rider::SpindleController::State> incoming;
    std::int64_t donor=-1;
    std::optional<double> incoming_time;
    std::unique_ptr<CookedPlan> plans;
    std::unique_ptr<PreparedFrame> captured;
    std::optional<rider::AttachmentGeometry> geometry;
    std::optional<writers::RiderPreparedAttachments> support_geometry;
    std::optional<LiveSolved> actual;
    std::exception_ptr error;
};
std::array<HookState,observed_ticks.size()> witnessed;
std::optional<Plan> last_stock;
std::int64_t last_stock_tick=-1;
std::optional<rider::SpindlePose> shadow_pose;
double shadow_crank_m=0.;
bool shadow_armed=false;
void shadow_before(std::int64_t i,double time,const rider::SpindleController& c) noexcept {
    const auto ix=slot_index(i);
    if(!shadow_armed || !ix) return;
    auto& w=witnessed[*ix];
    if(w.error) return;
    try {
        require(c.spindle() && c.solver_mode()==rider::SpindleSolverMode::m0 &&
                !w.incoming && !w.plans,"incoming precompute phase mismatch");
        w.incoming=c.state();
        w.incoming_time=time;
    } catch(...) {w.error=std::current_exception();}
}
NativeRows saddle_rows(const mjModel& m,const mjData& d,int eq) {
    require(model_access::resolve_id(&m,mjOBJ_EQUALITY,"connect_saddle")==eq,"wrong saddle equality");
    const auto eq_types=model_access::readonly_buffer(m.eq_type,m.neq);
    const auto active=model_access::readonly_buffer(d.eq_active,m.neq);
    const auto e=static_cast<std::size_t>(eq);
    require(eq_types[e]==mjEQ_CONNECT && active[e],"saddle is not an active connect equality");
    const rider::EqualityReactions rx(&m);
    auto ids=rx.rows_of(&d,eq);
    require(ids.size()==3,"saddle must occupy three equality rows");
    auto force=rx.force_on_rider(&d,eq);
    const auto pos=model_access::readonly_buffer(d.efc_pos,d.nefc);
    std::vector<double> positions;
    for(const auto idx:ids) positions.push_back(pos[static_cast<std::size_t>(idx)]);
    for(const auto& lane:{std::span<const double>{force},std::span<const double>{positions}})
        require(std::ranges::all_of(lane,[](double x){return std::isfinite(x);}),"saddle row nonfinite");
    return {std::move(ids),std::move(force),std::move(positions)};
}
bool close(double x,double y,double tol) {return std::abs(x-y)<=tol;}
std::vector<double> gathered(const mjModel& m,const mjData& d) {
    const auto f=model_access::readonly_buffer(d.actuator_force,m.nu);
    require(std::ranges::all_of(f,[](double x){return std::isfinite(x);}),"nonfinite actuator force");
    return {f.begin(),f.end()};
}
} // namespace

void saddle_hold::plan(std::int64_t i,const Plan& before,const Plan& fresh,
                       const rider::SpindleController& c) noexcept {
    if(!shadow_armed) return;
    if(i==8) {
        try {
            require(!last_stock && fresh.size()==9 && c.spindle() &&
                    c.solver_mode()==rider::SpindleSolverMode::m0,"first donor missing");
            last_stock=fresh;
            last_stock_tick=i;
        } catch(...) {witnessed.front().error=std::current_exception();}
        return;
    }
    const auto ix=slot_index(i);
    if(!ix) return;
    auto& w=witnessed[*ix];
    try {
        require(!w.error && c.spindle() && c.solver_mode()==rider::SpindleSolverMode::m0 &&
                c.command_enabled() && c.joints().size()==9 && fresh.size()==9 &&
                before.size()==9 && w.incoming && !w.plans && last_stock &&
                last_stock_tick==i-4 && equal_plan(*last_stock,before),
                "genuine prior fresh/held plan chain mismatch");
        w.plans=std::make_unique<CookedPlan>(
            CookedPlan{.prior=before,.fresh=fresh,.config=c.config(),
                       .controller=c.state(),.joints=c.joints()});
        w.donor=last_stock_tick;
    } catch(...) {w.error=std::current_exception();}
    // The true stock vector at this cut remains the donor for the next
    // cut even when diagnostic evidence for this cut is rejected.
    try {
        last_stock=fresh;
        last_stock_tick=i;
    } catch(...) {w.error=std::current_exception();}
}
void saddle_hold::begin_force_forward(std::int64_t i) noexcept {
    const auto ix=slot_index(i);
    if(!shadow_armed || !ix) return;
    auto& witness=witnessed[*ix];
    if(witness.error) return;
    try {
        require(witness.plans && !witness.expect_force && !witness.captured,
                "unexpected post-write force entry marker");
        witness.expect_force=true;
    } catch(...) { witness.error=std::current_exception(); }
}
void saddle_hold::force_entry(std::int64_t i,const mjModel* m,const mjData* d,bool skips) noexcept {
    const auto ix=slot_index(i);
    if(!shadow_armed || !ix) return;
    auto& witness=witnessed[*ix];
    if(witness.error || !witness.expect_force) return;
    witness.expect_force=false;
    try {
        require(skips && !witness.captured && witness.incoming_time &&
                equal_bits(*witness.incoming_time,d->time) &&
                std::abs(d->time-static_cast<double>(i)*rig_dt)<1e-14 &&
                m->opt.integrator!=mjINT_RK4 && mjcb_control==nullptr &&
                mjcb_passive==nullptr && mjcb_contactfilter==nullptr && mjcb_sensor==nullptr &&
                mjcb_act_dyn==nullptr && mjcb_act_gain==nullptr && mjcb_act_bias==nullptr,
                "live force solve is not an unhooked velocity-stage skip");
        auto p=std::make_unique<PreparedFrame>();
        p->model_bytes=image(*m);
        p->full=state(*m,*d,integration);
        p->ex_ctrl=state(*m,*d,except_ctrl);
        p->posvel_time=state(*m,*d,clock_and_pose);
        p->m.reset(mj_copyModel(nullptr,m));
        require(p->m && p->m.get()!=m && image(*p->m)==p->model_bytes,"copy effective model");
        p->d.reset(engine::make_data(p->m.get()));
        require(p->d && mj_copyData(p->d.get(),p->m.get(),d)==p->d.get() &&
                p->d->qpos!=d->qpos && p->d->ctrl!=d->ctrl &&
                equal_bits(p->full,state(*p->m,*p->d,integration)) &&
                equal_bits(p->full,state(*m,*d,integration)),"copy pre-solve authority");
        witness.captured=std::move(p);
    } catch(...) { witness.error=std::current_exception(); }
}
void saddle_hold::integrate_entry(std::int64_t i,const mjModel* m,const mjData* d,
    const std::optional<writers::RiderPreparedAttachments>& prep,NativePath path) noexcept {
    const auto ix=slot_index(i);
    if(!shadow_armed || !ix) return;
    auto& witness=witnessed[*ix];
    if(witness.error) return;
    try {
        require(path==NativePath::cached_acc && witness.captured && !witness.expect_force &&
                !witness.geometry && prep && prep->errors.empty(),"live integration phase mismatch");
        const auto& c=*witness.captured;
        // A refresh may have derived outputs. Compare only physical solver inputs
        // through the entry to the cached-acc integration path, not qacc/efc output.
        require(equal_bits(c.full,state(*m,*d,integration)) && image(*m)==c.model_bytes,
                "writes or solver inputs changed before cached integration");
        const auto j=std::ranges::find(prep->geometry,"saddle",&decltype(prep->geometry)::value_type::first);
        require(j!=prep->geometry.end() && j->second.observable && !j->second.rotational &&
                j->second.kind=="saddle","missing prepared pin geometry");
        witness.geometry=j->second;
        witness.support_geometry=*prep;
    } catch(...) { witness.error=std::current_exception(); }
}
void saddle_hold::integrate_exit(std::int64_t i,const mjModel* m,const mjData* d) noexcept {
    const auto ix=slot_index(i);
    if(!shadow_armed || !ix) return;
    auto& witness=witnessed[*ix];
    if(witness.error) return;
    try {
        require(witness.geometry && witness.captured && !witness.actual &&
                close(d->time,witness.captured->posvel_time.front()+rig_dt,1e-14),
                "live native solved phase");
        witness.actual=LiveSolved{.rows=saddle_rows(*m,*d,witness.geometry->eq_id),
                                  .actuators=gathered(*m,*d)};
    } catch(...) { witness.error=std::current_exception(); }
}

namespace {
struct SupportReadback {
    std::array<double,2> pedal_frame{},pedal_local{},grip_pull{};
    std::array<rider::AttachmentSample,4> attachment;
    double crank_nm=0.;
};
SupportReadback support_readback(const mjModel& m,const mjData& d,
        const writers::RiderPreparedAttachments& prep) {
    constexpr std::array<const char*,4> names{"foot_front","foot_rear","grip_left","grip_right"};
    const rider::EqualityReactions reaction(&m);
    const auto row_map=reaction.equality_rows(&d);
    rider::LeastSquaresWorkspace workspace(static_cast<rider::lapack_int>(m.nv),6,1);
    std::vector<double> scratch(static_cast<std::size_t>(m.nv));
    runtime::RawStep raw;
    std::array<int,2> foot_eq{};
    for(std::size_t k=0;k<names.size();++k) {
        const auto i=std::ranges::find(prep.geometry,names[k],&decltype(prep.geometry)::value_type::first);
        require(i!=prep.geometry.end() && i->second.observable,"prepared pedal/grip wrench absent");
        if(k<2) {
            const char* eq=k==0 ? "connect_foot_front" : "connect_foot_rear";
            require(i->second.eq_id==model_access::resolve_id(&m,mjOBJ_EQUALITY,eq),
                    "wrong foot equality identifier");
            foot_eq[k]=i->second.eq_id;
        } else {
            require(i->second.pull_direction.has_value(),"grip has no production pull direction");
        }
        raw.attachment_raw.emplace_back(names[k],
            rider::attachment_raw_from_geometry(&d,reaction,workspace,scratch,i->second,false,&row_map));
    }
    const auto samples=runtime::evaluate_attachments(raw,workspace);
    require(samples.size()==4,"solved pedal/grip support unavailable");
    SupportReadback out;
    const auto frame=model_access::resolve_id(&m,mjOBJ_BODY,"frame");
    const auto xmat=model_access::readonly_buffer(d.xmat,9*m.nbody);
    const auto at=static_cast<std::size_t>(frame)*9;
    const std::array<double,3> frame_up{xmat[at+2],xmat[at+5],xmat[at+8]};
    for(std::size_t k=0;k<names.size();++k) {
        const auto got=std::ranges::find(samples,names[k],&runtime::AttachmentSamples::value_type::first);
        require(got!=samples.end() && got->second.kind==(k<2 ? "foot" : "grip"),
                "wrong pedal/grip kind");
        out.attachment[k]=got->second;
        if(k<2) {
            const auto v=reaction.force_on_rider(&d,foot_eq[k]);
            require(v.size()==3 && reaction.rows_of(&d,foot_eq[k]).size()==3,"foot equality width");
            out.pedal_frame[k]=blas::ddot(3,v.data(),1,frame_up.data(),1);
            out.pedal_local[k]=got->second.normal_n;
        } else {
            out.grip_pull[k-2]=got->second.pull_n;
        }
    }
    const auto crank_joint=model_access::resolve_id(&m,mjOBJ_JOINT,"crank_spin");
    const auto dofs=model_access::readonly_buffer(m.jnt_dofadr,m.njnt);
    const auto crank=dofs[static_cast<std::size_t>(crank_joint)];
    model_access::require_id(crank,m.nv,"crank DOF");
    out.crank_nm=reaction.equalities_qfrc_at(&d,foot_eq,crank);
    for(const auto& lane:{out.pedal_frame,out.pedal_local,out.grip_pull})
        require(std::ranges::all_of(lane,[](double v){return std::isfinite(v);}),"nonfinite support view");
    require(std::isfinite(out.crank_nm),"nonfinite crank equality torque");
    return out;
}
struct Arm {
    NativeRows rows;
    rider::AttachmentSample sample;
    std::vector<double> ctrl, actual, acceleration, state_enter;
    bool warmstart_stable=false;
    SupportReadback support;
};

void require_input_identity(const PreparedFrame& p,const mjModel& m,const mjData& d) {
    require(image(m)==p.model_bytes && equal_bits(p.full,state(m,d,integration)) &&
            equal_bits(model_access::readonly_buffer(p.d->qfrc_bias,p.m->nv),
                       model_access::readonly_buffer(d.qfrc_bias,m.nv)) &&
            equal_bits(model_access::readonly_buffer(p.d->qfrc_passive,p.m->nv),
                       model_access::readonly_buffer(d.qfrc_passive,m.nv)),
            "solver-entry clone differs");
}
Arm solve(const PreparedFrame& p,const CookedPlan& plans,const Plan& u,
          const rider::AttachmentGeometry& geo,const writers::RiderPreparedAttachments& full,
          bool is_active,std::size_t& native_count) {
    Model m{mj_copyModel(nullptr,p.m.get()),mj_deleteModel};
    require(m && m.get()!=p.m.get(),"fork model allocation");
    Data d{engine::make_data(m.get()),mj_deleteData};
    require(d && mj_copyData(d.get(),m.get(),p.d.get())==d.get() &&
            d->qpos!=p.d->qpos && d->ctrl!=p.d->ctrl,"fork data allocation");
    require_input_identity(p,*m,*d);
    auto c=std::make_unique<rider::SpindleController>(
        m.get(),*shadow_pose,plans.config,shadow_crank_m);
    c->restore(plans.controller);
    require(c->command_enabled() && c->joints().size()==plans.joints.size(),
            "restore writer gate");
    require_input_identity(p,*m,*d);
    const auto original_ctrl=model_access::readonly_buffer(p.d->ctrl,p.m->nu);
    const auto ctrl=model_access::readonly_buffer(d->ctrl,m->nu);
    std::vector<bool> owned(ctrl.size(),false);
    for(std::size_t k=0;k<plans.joints.size();++k) {
        const auto& owner=plans.joints[k];
        const auto& copy=c->joints()[k];
        model_access::require_id(copy.actuator_id,m->nu,"rider actuator");
        const auto id=static_cast<std::size_t>(copy.actuator_id);
        require(owner.name==copy.name && owner.dof_adr==copy.dof_adr &&
                owner.qpos_adr==copy.qpos_adr && owner.actuator_id==copy.actuator_id && !owned[id],
                "rider actuator owner differs");
        owned[id]=true;
        (void)planned(u,owner.name);
    }
    c->write(d.get(),u);
    require(equal_bits(p.ex_ctrl,state(*m,*d,except_ctrl)),"production write changed non-control input");
    for(std::size_t k=0;k<ctrl.size();++k)
        if(is_active || !owned[k])
            require(equal_bits(ctrl[k],original_ctrl[k]),"forbidden change in actuator inputs");
    Arm result;
    result.ctrl.assign(ctrl.begin(),ctrl.end());
    result.state_enter=state(*m,*d,integration);
    const auto before=state(*m,*d,integration & ~mutable_warm);
    const auto start_warm=state(*m,*d,mutable_warm);
    const std::array<int,3> warnings{d->warning[mjWARN_BADQPOS].number,
        d->warning[mjWARN_BADQVEL].number,d->warning[mjWARN_BADQACC].number};
    require(native_count<7,"detached solve ceiling");
    ++native_count;
    engine::forward_skip(m.get(),d.get());
    require(equal_bits(before,state(*m,*d,integration & ~mutable_warm)) &&
            equal_bits(p.posvel_time,state(*m,*d,clock_and_pose)) &&
            d->warning[mjWARN_BADQPOS].number==warnings[0] &&
            d->warning[mjWARN_BADQVEL].number==warnings[1] &&
            d->warning[mjWARN_BADQACC].number==warnings[2],"fork integrated or faulted");
    result.warmstart_stable=equal_bits(start_warm,state(*m,*d,mutable_warm));
    result.rows=saddle_rows(*m,*d,geo.eq_id);
    result.actual=gathered(*m,*d);
    const auto qacc=model_access::readonly_buffer(d->qacc,m->nv);
    require(std::ranges::all_of(qacc,[](double x){return std::isfinite(x);}),"nonfinite solved qacc");
    result.acceleration.assign(qacc.begin(),qacc.end());
    const rider::EqualityReactions reaction(m.get());
    const auto row_map=reaction.equality_rows(d.get());
    const auto n=static_cast<rider::lapack_int>(m->nv);
    rider::LeastSquaresWorkspace workspace(n,6,1);
    std::vector<double> scratch(static_cast<std::size_t>(m->nv));
    runtime::RawStep raw;
    raw.attachment_raw.emplace_back("saddle",
        rider::attachment_raw_from_geometry(d.get(),reaction,workspace,scratch,geo,false,&row_map));
    const auto measurement=runtime::evaluate_attachments(raw,workspace);
    require(measurement.size()==1 && measurement.front().first=="saddle","fork pin unobservable");
    result.sample=measurement.front().second;
    result.support=support_readback(*m,*d,full);
    require(image(*m)==p.model_bytes && equal_bits(p.full,state(*p.m,*p.d,integration)),
            "borrowed authority was changed by fork");
    return result;
}

void emit_arm(std::ostream& out,const Arm& a,const runtime::AttachmentBudget& budget,const char* name) {
    const auto& s=a.sample;
    const auto margin=std::abs(s.tangent_n)-
        (budget.saddle_shear_n+budget.saddle_mu*std::max(0.,s.normal_n));
    const auto verdict=runtime::attachment_violations(s,budget);
    const bool friction=std::ranges::find(verdict,"friction")!=verdict.end();
    require(friction==(margin>0.) && std::isfinite(margin),"fork native gate mismatch");
    out<<name<<'\t'<<s.normal_n<<'\t'<<s.tangent_n<<'\t'<<margin<<'\t'<<s.gap_m
       <<'\t'<<(friction ? 1 : 0)<<'\t'<<(a.warmstart_stable ? 1 : 0)<<'\t'
       <<hash(a.state_enter)<<'\t'<<hash(a.acceleration);
    for(std::size_t k=0;k<a.rows.ids.size();++k)
        out<<'\t'<<a.rows.ids[k]<<'\t'<<a.rows.force[k];
    out<<'\n';
}
bool leg_joint(std::string_view name) {
    constexpr std::array<std::string_view,4> lower{
        "rider_hip_front","rider_knee_front","rider_hip_rear","rider_knee_rear"};
    constexpr std::array<std::string_view,5> upper{
        "rider_torso_hinge","rider_shoulder_left","rider_elbow_left",
        "rider_shoulder_right","rider_elbow_right"};
    if(std::ranges::find(lower,name)!=lower.end()) return true;
    require(std::ranges::find(upper,name)!=upper.end(),"unknown group ownership");
    return false;
}
Plan lower_with_fresh_upper(const CookedPlan& u,double alpha) {
    static_assert(std::numeric_limits<double>::is_iec559 && std::numeric_limits<double>::digits==53);
    require(std::fegetround()==FE_TONEAREST && alpha>=0. && alpha<1.,
            "not a caller binary64 fraction");
    Plan out=u.fresh;
    std::size_t nlegs=0;
    for(auto& [key,v]:out) {
        if(!leg_joint(key)) continue;
        ++nlegs;
        const double h=planned(u.prior,key);
        const double delta=v-h;
        const double scaled=alpha*delta;
        v=h+scaled;
    }
    require(out.size()==9 && nlegs==4,"predeclared group count");
    return out;
}
double cap(const rider::AttachmentSample& s,const runtime::AttachmentBudget& budget) {
    return budget.saddle_shear_n+budget.saddle_mu*std::max(0.,s.normal_n);
}
double margin(const Arm& x,const runtime::AttachmentBudget& budget) {
    return std::abs(x.sample.tangent_n)-cap(x.sample,budget);
}
void assert_intervention(const Arm& fresh,const Arm& x,const CookedPlan& u,const Plan& plan) {
    require(x.rows.ids==fresh.rows.ids && equal_bits(x.rows.position,fresh.rows.position) &&
            x.warmstart_stable && equal_bits(x.sample.gap_m,fresh.sample.gap_m),
            "candidate equality phase differs");
    require(fresh.actual.size()==x.actual.size() && fresh.ctrl.size()==fresh.actual.size() &&
            x.ctrl.size()==x.actual.size(),"actuator coverage");
    std::vector<bool> changed_allowed(x.actual.size(),false);
    for(const auto& j:u.joints) {
        const auto k=static_cast<std::size_t>(j.actuator_id);
        if(leg_joint(j.name)) changed_allowed.at(k)=true;
        else require(equal_bits(planned(plan,j.name),planned(u.fresh,j.name)),
                     "upper plan not fresh bits");
    }
    std::size_t solved_differences=0;
    for(std::size_t k=0;k<changed_allowed.size();++k) {
        if(changed_allowed[k]) {
            if(!equal_bits(x.actual[k],fresh.actual[k])) ++solved_differences;
        } else {
            require(equal_bits(x.ctrl[k],fresh.ctrl[k]) &&
                    equal_bits(x.actual[k],fresh.actual[k]),"non-leg actuator changed");
        }
    }
    require(solved_differences>0,"candidate has no delivered effect");
}
void write_flags(std::ostream& out,const std::vector<std::string>& v) {
    for(std::size_t i=0;i<v.size();++i) {
        if(i) out<<';';
        out<<safe_token(v[i]);
    }
}
void emit_tradeoff(std::ostream& out,const Arm& a,const runtime::AttachmentBudget& budget,const char* name) {
    out<<name<<'\t'<<cap(a.sample,budget)<<'\t'<<a.support.pedal_frame[0]<<'\t'
       <<a.support.pedal_frame[1]<<'\t'<<a.support.pedal_local[0]<<'\t'<<a.support.pedal_local[1]
       <<'\t'<<a.support.crank_nm<<'\t'<<a.support.grip_pull[0]<<'\t'<<a.support.grip_pull[1]<<'\t';
    write_flags(out,runtime::attachment_violations(a.sample,budget));
    out<<'\n';
}
bool emit_contact(std::ostream& out,const Arm& a,const runtime::AttachmentBudget& budget,const char* branch) {
    constexpr std::array<const char*,4> names{"foot_front","foot_rear","grip_left","grip_right"};
    bool all_clear=true;
    const auto row=[&](const rider::AttachmentSample& x,const char* name) {
        const auto codes=runtime::attachment_violations(x,budget);
        all_clear=all_clear && codes.empty();
        out<<branch<<'\t'<<name<<'\t'<<safe_token(x.kind)<<'\t'<<x.normal_n<<'\t'<<x.tangent_n
           <<'\t'<<x.gap_m<<'\t'<<x.moment_nm<<'\t'<<x.half_patch_m<<'\t'<<x.pull_n<<'\t';
        if(x.kind=="foot") out<<budget.foot_shear_n+budget.foot_mu*std::max(0.,x.normal_n);
        else if(x.kind=="saddle") out<<cap(x,budget);
        out<<'\t';
        if(x.kind=="grip") out<<budget.grip_pull_n;
        out<<'\t'<<budget.max_gap_m<<'\t';
        if(x.kind=="foot") out<<budget.foot_min_normal_n;
        else if(x.kind=="saddle") out<<budget.saddle_min_normal_n;
        cell(out,x.kind=="foot" ? budget.foot_max_normal_n :
                 x.kind=="saddle" ? budget.saddle_max_normal_n : std::nullopt);
        out<<'\t';
        if(x.kind!="grip") out<<x.half_patch_m*std::max(0.,x.normal_n);
        out<<'\t';
        write_flags(out,codes);
        out<<'\n';
    };
    row(a.sample,"saddle");
    for(std::size_t k=0;k<names.size();++k) row(a.support.attachment[k],names[k]);
    return all_clear;
}
struct PowerReadback {
    runtime::EffortObservation delivered;
    std::vector<double> planned_lanes;
    double planned_w=0.;
    std::size_t clipped=0;
    bool plan_joint_clear=true,plan_shared_clear=true;
};
PowerReadback measure_power(const Arm& a,const Plan& p,const CookedPlan& u,
                            const runtime::PhysicalSampleData& accepted,bool active) {
    const runtime::EffortContext ctx(u.config,u.joints,accepted.qpos.size(),accepted.qvel.size());
    runtime::RawStep raw;
    raw.qpos=accepted.qpos;
    raw.qvel=accepted.qvel;
    raw.actuator_force=a.actual;
    // The production observer requires terms for name membership; it
    // replaces observed moments and powers below. Allocation was not
    // called for mixed plans and no alternate allocator status is asserted.
    raw.rider_control_terms=u.controller.last_terms;
    raw.effort_state=u.controller.effort_diagnostics;
    raw.invalid_controller=active && u.controller.allocation_diagnostics.invalid_controller;
    PowerReadback m;
    m.delivered=runtime::observe_effort(raw,ctx,rig_dt);
    for(const auto& j:u.joints) {
        const double value=planned(p,j.name);
        const auto id=static_cast<std::size_t>(j.actuator_id);
        const auto dof=static_cast<std::size_t>(j.dof_adr);
        const double w=std::max(0.,value*accepted.qvel.at(dof));
        require(std::isfinite(w),"nonfinite planned power");
        m.planned_lanes.push_back(w);
        m.plan_joint_clear=m.plan_joint_clear && w<=u.config.joint_power_limit_w+1e-9;
        if(!equal_bits(value,a.ctrl.at(id))) ++m.clipped;
    }
    m.planned_w=numeric::numpy_sum(m.planned_lanes);
    require(std::isfinite(m.planned_w) && std::isfinite(m.delivered.diagnostics.positive_power_w),
            "nonfinite shared power");
    m.plan_shared_clear=!u.config.active_positive_power_limit_w ||
            m.planned_w<=*u.config.active_positive_power_limit_w+1e-9;
    return m;
}
void emit_powers(std::ostream& out,std::ostream& joints,const PowerReadback& m,
                 const Arm& a,const Plan& p,const CookedPlan& u,
                 const runtime::PhysicalSampleData& accepted,const char* name) {
    out<<name<<'\t'<<m.planned_w<<'\t'<<m.delivered.diagnostics.positive_power_w
       <<'\t'<<u.config.joint_power_limit_w;
    cell(out,u.config.active_positive_power_limit_w);
    out<<'\t'<<u.config.delivered_joint_budget_w();
    cell(out,u.config.delivered_positive_budget_w());
    out<<'\t'<<u.config.joint_speed_limit_rad_s<<'\t'<<m.clipped<<'\t'<<m.plan_joint_clear
       <<'\t'<<m.plan_shared_clear<<'\t';
    write_flags(out,m.delivered.violations);
    out<<'\n';
    const auto& obs=m.delivered.diagnostics;
    require(obs.joint_positive_power_w.has_value(),"missing native per-joint power");
    for(std::size_t k=0;k<u.joints.size();++k) {
        const auto& j=u.joints[k];
        const auto id=static_cast<std::size_t>(j.actuator_id);
        const auto dof=static_cast<std::size_t>(j.dof_adr);
        require(equal_bits(planned(obs.active_delivered_nm,j.name),a.actual.at(id)),"native delivered join");
        joints<<name<<'\t'<<safe_token(j.name)<<'\t'<<(leg_joint(j.name) ? "legs" : "upper")
              <<'\t'<<id<<'\t'<<planned(p,j.name)<<'\t'<<a.ctrl.at(id)<<'\t'<<a.actual.at(id)
              <<'\t'<<accepted.qvel.at(dof)<<'\t'<<m.planned_lanes[k]
              <<'\t'<<planned(*obs.joint_positive_power_w,j.name)<<'\n';
    }
}
std::string hash_text(const std::string& value) {
    return shadow_m0::hash(value);
}
std::string state_hash(const rider::SpindleController::State& v) {
    return hash_text(bike::io::canonical_json(rider::encode_spindle_state(v)));
}
std::string plan_hash(const Plan& p) {
    std::string key="ordered-plan/v1:";
    for(const auto& [n,v]:p) {shadow_m0::add(key,n); shadow_m0::add(key,v);}
    return hash_text(key);
}
struct OwnedAuthority {
    shadow_m0::Authority source;
    std::string model_sha,full_sha,ex_ctrl_sha;
    std::string incoming_sha,outgoing_sha,held_sha,fresh_sha;
};
OwnedAuthority authority_at(const HookState& w,const PreparedFrame& p,
                            const CookedPlan& u,std::int64_t tick) {
    const auto model=bike::io::sha256(p.model_bytes);
    const auto whole=hash(p.full);
    const auto except=hash(p.ex_ctrl);
    const auto pre=state_hash(*w.incoming);
    const auto post=state_hash(u.controller);
    const auto held=plan_hash(u.prior), fresh=plan_hash(u.fresh);
    std::string material="BikeSim::shadow-input/v1:";
    for(const auto& item:{std::to_string(tick),std::to_string(w.donor),model,whole,except,pre,post,held,fresh})
        shadow_m0::add(material,item);
    return {.source={.tick=tick,.digest=hash_text(material),.stock=u.fresh,
                    .measured_selected_seal={},.coast_in=w.incoming->coast_hold_nm,
                    .coast_fresh=u.controller.coast_hold_nm},
            .model_sha=model,.full_sha=whole,.ex_ctrl_sha=except,.incoming_sha=pre,
            .outgoing_sha=post,.held_sha=held,.fresh_sha=fresh};
}
using Roster=std::array<std::optional<double>,observed_ticks.size()>;
Roster roster(const char* path) {
    std::ifstream input(path);
    require(static_cast<bool>(input),"caller roster open");
    std::string line;
    require(static_cast<bool>(std::getline(input,line)) && line=="tick\ttrial_alpha","roster header");
    Roster choice;
    std::size_t trials=0;
    for(std::size_t k=0;k<choice.size();++k) {
        const auto tick=std::to_string(observed_ticks[k])+"\t";
        require(static_cast<bool>(std::getline(input,line)) && line.starts_with(tick),"roster tick");
        const auto token=line.substr(tick.size());
        if(token=="anchor") continue;
        double value=0.;
        const auto converted=std::from_chars(token.data(),token.data()+token.size(),value);
        require(converted.ec==std::errc{} && converted.ptr==token.data()+token.size() &&
                std::isfinite(value) && value>=0. && value<1.,"roster alpha");
        choice[k]=value;
        ++trials;
    }
    require(!std::getline(input,line) && trials<=3,"caller roster extent");
    return choice;
}
struct AdmitGate {
    bool saddle=false, crank=false, contacts=false, power=false;
    [[nodiscard]] bool okay() const noexcept {return saddle && crank && contacts && power;}
};
struct Outputs {
    std::ostream &reaction,&joints,&contact,&support,&power,&selection,&accepted_terms,&negatives,&plans;
};
AdmitGate observe_trial(Outputs& o,const Arm& arm,const PowerReadback& effort,const Plan& plan,
                   const CookedPlan& u,const runtime::PhysicalSampleData& accepted,
                   const runtime::AttachmentBudget& budget,const std::string& branch,double ff_crank) {
    emit_arm(o.reaction,arm,budget,branch.c_str());
    emit_tradeoff(o.support,arm,budget,branch.c_str());
    emit_powers(o.power,o.joints,effort,arm,plan,u,accepted,branch.c_str());
    const bool feet_grips_saddle=emit_contact(o.contact,arm,budget,branch.c_str());
    const auto crank=arm.support.crank_nm;
    return {.saddle=margin(arm,budget)<=-15.0,
            .crank=ff_crank>0. && crank>0. && crank>=0.9*ff_crank,
            .contacts=feet_grips_saddle,
            .power=effort.plan_joint_clear && effort.plan_shared_clear && effort.delivered.violations.empty()};
}
std::unique_ptr<shadow_m0::Packet> prepare_packet(const OwnedAuthority& auth,std::uint64_t epoch,
        const Arm& selected,const PowerReadback& power,const Plan& plan,
        const CookedPlan& u,const runtime::PhysicalSampleData& s,
        const runtime::AttachmentBudget& budget,double alpha,const AdmitGate& gate) {
    if(!gate.okay()) return {};
    auto p=std::make_unique<shadow_m0::Packet>();
    p->tick=auth.source.tick;
    p->prior_epoch=epoch;
    p->epoch=epoch+1U;
    p->authority=auth.source.digest;
    p->mode=alpha==1. ? shadow_m0::Mode::nominal : shadow_m0::Mode::restricted;
    p->alpha=alpha;
    p->chosen=plan;
    p->coast=p->mode==shadow_m0::Mode::nominal ? auth.source.coast_fresh : auth.source.coast_in;
    p->margin_n=margin(selected,budget);
    p->crank_nm=selected.support.crank_nm;
    p->measured_ok=gate.okay();
    const auto& measured=power.delivered.diagnostics;
    require(measured.joint_positive_power_w.has_value(),"missing selected native power");
    for(std::size_t col=0;col<plan.size();++col) {
        const auto& [name,v]=plan[col];
        const auto j=std::ranges::find(u.joints,name,&rider::SpindleController::JointEntry::name);
        require(j!=u.joints.end(),"no selected term owner");
        const auto id=static_cast<std::size_t>(j->actuator_id), dof=static_cast<std::size_t>(j->dof_adr);
        const double ctrl=selected.ctrl.at(id);
        const double actual=selected.actual.at(id);
        require(equal_bits(actual,planned(measured.active_delivered_nm,name)),"selected native delivery join");
        p->terms.push_back({.name=name,.stock_nm=planned(u.fresh,name),.chosen_nm=v,.ctrl=ctrl,
            .delivered_nm=actual,.speed_rad_s=s.qvel.at(dof),
            .positive_w=planned(*measured.joint_positive_power_w,name),.write_clipped=!equal_bits(v,ctrl)});
    }
    p->seal=shadow_m0::seal_of(*p);
    return p;
}
void negatives(std::ostream& out,shadow_m0::Ledger& ledger,const shadow_m0::Packet& staged,
               const shadow_m0::Authority& trusted,std::uint64_t epoch) {
    const auto* previous=ledger.last();
    const auto previous_seal=previous ? previous->seal : std::string{};
    const auto check=[&](const char* name,std::unique_ptr<shadow_m0::Packet> p,
                         const shadow_m0::Authority* authority,std::uint64_t check_epoch) {
        const auto result=ledger.commit(std::move(p),authority,check_epoch);
        const bool same=ledger.last()==previous && ledger.epoch()==epoch &&
            (!previous || (previous->seal==previous_seal && shadow_m0::seal_of(*previous)==previous_seal));
        require(result==shadow_m0::Status::authority_mismatch && same,"precommit negative leaked");
        out<<staged.tick<<'\t'<<name<<'\t'<<shadow_m0::text(result)<<'\t'<<epoch<<'\t'<<ledger.epoch()
           <<'\t'<<previous_seal<<'\n';
    };
    auto changed=std::make_unique<shadow_m0::Packet>(staged);
    changed->terms.front().chosen_nm=std::nextafter(changed->terms.front().chosen_nm,1000.);
    changed->seal=shadow_m0::seal_of(*changed);
    check("resealed_wrong_term",std::move(changed),&trusted,epoch);
    auto wrong_authority=std::make_unique<shadow_m0::Packet>(staged);
    wrong_authority->authority[0]=wrong_authority->authority[0]=='0' ? '1' : '0';
    wrong_authority->seal=shadow_m0::seal_of(*wrong_authority);
    check("resealed_wrong_authority",std::move(wrong_authority),&trusted,epoch);
    auto wrong_ctrl=std::make_unique<shadow_m0::Packet>(staged);
    wrong_ctrl->terms.front().ctrl=std::nextafter(wrong_ctrl->terms.front().ctrl,1000.);
    wrong_ctrl->terms.front().write_clipped=!equal_bits(wrong_ctrl->terms.front().chosen_nm,
                                                        wrong_ctrl->terms.front().ctrl);
    wrong_ctrl->seal=shadow_m0::seal_of(*wrong_ctrl);
    check("resealed_wrong_measured_ctrl",std::move(wrong_ctrl),&trusted,epoch);
    auto wrong_coast=std::make_unique<shadow_m0::Packet>(staged);
    wrong_coast->coast=wrong_coast->coast ? std::optional<double>{} : std::optional<double>{0.};
    wrong_coast->seal=shadow_m0::seal_of(*wrong_coast);
    check("resealed_wrong_coast",std::move(wrong_coast),&trusted,epoch);
    check("missing_authority",std::make_unique<shadow_m0::Packet>(staged),nullptr,epoch);
    check("wrong_epoch",std::make_unique<shadow_m0::Packet>(staged),&trusted,epoch+1U);
}
struct Adjudication {
    std::size_t solves=0, measured_ticks=0, accepted_count=0, negative_cases=0;
};
void decide_tick(Outputs& o,shadow_m0::Ledger& ledger,const HookState& w,
                 const runtime::PhysicalSampleData& accepted,const runtime::AttachmentBudget& budget,
                 std::optional<double> trial,Adjudication& counts,bool& tested_with_previous) {
    const auto i=accepted.interval_id;
    const auto epoch=ledger.epoch();
    require(shadow_pose && slot_index(i).has_value(),"unknown observed cut");
    if(w.error) std::rethrow_exception(w.error);
    require(w.captured && w.plans && w.geometry && w.actual && w.incoming && w.incoming_time &&
            w.support_geometry && w.donor==i-4 && equal_bits(*w.incoming_time,accepted.time_s),
            "missing staged cut and authentic donor");
    const auto& p=*w.captured;
    const auto& u=*w.plans;
    const auto& geo=*w.geometry;
    const auto& actual=*w.actual;
    auto auth=authority_at(w,p,u,i);
    for(const auto& [name,v]:u.fresh)
        o.plans<<i<<'\t'<<w.donor<<'\t'<<safe_token(name)<<'\t'<<planned(u.prior,name)<<'\t'<<v<<'\n';
    auto pv=std::vector<double>{accepted.time_s};
    pv.insert(pv.end(),accepted.qpos.begin(),accepted.qpos.end());
    pv.insert(pv.end(),accepted.qvel.begin(),accepted.qvel.end());
    require(accepted.qpos.size()==26 && accepted.qvel.size()==26 && equal_bits(pv,p.posvel_time),
            "accepted due incoming q/v/time differs");
    const auto a=solve(p,u,u.fresh,geo,*w.support_geometry,true,counts.solves);
    const auto& attachments=object(accepted.channels,"attachment_samples");
    const auto& reference=object(attachments,"saddle");
    const auto& forces=object(accepted.channels,"rider_active_delivered_nm");
    const double n=mandatory(&reference,"normal_n"), t=mandatory(&reference,"tangent_n");
    require(close(a.sample.normal_n,n,force_tolerance) && close(a.sample.tangent_n,t,force_tolerance) &&
            close(a.sample.gap_m,mandatory(&reference,"gap_m"),gap_tolerance),
            "active observation differs from accepted local N/T/gap");
    require(a.rows.ids==actual.rows.ids && equal_bits(a.rows.position,actual.rows.position) &&
            std::ranges::equal(a.rows.force,actual.rows.force,
                 [](double x,double y){ return close(x,y,force_tolerance); }) &&
            equal_bits(a.actual,actual.actuators),"active native rows/actuators differ");
    for(const auto& j:u.joints)
        require(equal_bits(a.actual.at(static_cast<std::size_t>(j.actuator_id)),
                           mandatory(&forces,j.name.c_str())),"active rider delivery not exact");
    constexpr std::array<const char*,4> names{"foot_front","foot_rear","grip_left","grip_right"};
    for(std::size_t k=0;k<names.size();++k) {
        const auto& got=a.support.attachment[k];
        const auto& ref=object(attachments,names[k]);
        require(got.kind==sw::string(sw::required(ref,"kind")) &&
                close(got.normal_n,mandatory(&ref,"normal_n"),force_tolerance) &&
                close(got.tangent_n,mandatory(&ref,"tangent_n"),force_tolerance) &&
                close(got.gap_m,mandatory(&ref,"gap_m"),gap_tolerance) &&
                close(got.moment_nm,mandatory(&ref,"moment_nm"),force_tolerance) &&
                close(got.pull_n,mandatory(&ref,"pull_n"),force_tolerance) &&
                equal_bits(got.half_patch_m,mandatory(&ref,"half_patch_m")),
                "active foot/grip recovered sample differs");
    }
    const auto& welds=object(accepted.channels,"rider_welds");
    require(close(a.support.pedal_frame[0],mandatory(&welds,"front_pedal_press_n"),force_tolerance) &&
            close(a.support.pedal_frame[1],mandatory(&welds,"rear_pedal_press_n"),force_tolerance) &&
            close(a.support.crank_nm,mandatory(&welds,"crank_torque_nm"),force_tolerance) &&
            a.warmstart_stable,"active support/crank/warmstart join differs");
    const auto power_a=measure_power(a,u.fresh,u,accepted,true);
    require(equal_bits(power_a.delivered.diagnostics.positive_power_w,
                         mandatory(&accepted.channels,"rider_positive_power_w")),
            "active measured power differs");
    const auto prefix="tick"+std::to_string(i)+'_';
    const auto ff=observe_trial(o,a,power_a,u.fresh,u,accepted,budget,prefix+"fresh",a.support.crank_nm);
    std::optional<Arm> b;
    std::optional<Plan> candidate;
    std::optional<PowerReadback> power_b;
    std::optional<AdmitGate> probe;
    if(trial) {
        candidate=lower_with_fresh_upper(u,*trial);
        if(!equal_plan(u.fresh,*candidate)) {
            b=solve(p,u,*candidate,geo,*w.support_geometry,false,counts.solves);
            assert_intervention(a,*b,u,*candidate);
            power_b=measure_power(*b,*candidate,u,accepted,false);
            probe=observe_trial(o,*b,*power_b,*candidate,u,accepted,budget,prefix+"trial",a.support.crank_nm);
        }
    }
    ++counts.measured_ticks;
    // At most the two measured options are considered; no prior tick's
    // shadow plan or unmeasured alpha is a legal replacement.
    std::unique_ptr<shadow_m0::Packet> packet;
    if(ff.okay()) packet=prepare_packet(auth,epoch,a,power_a,u.fresh,u,accepted,budget,1.,ff);
    else if(probe && probe->okay())
        packet=prepare_packet(auth,epoch,*b,*power_b,*candidate,u,accepted,budget,*trial,*probe);
    if(packet) {
        auth.source.measured_selected_seal=packet->seal;
        if(!counts.negative_cases || (epoch>0 && !tested_with_previous)) {
            negatives(o.negatives,ledger,*packet,auth.source,epoch);
            counts.negative_cases+=6;
            if(epoch>0) tested_with_previous=true;
        }
    }
    const auto* previous=ledger.last();
    const auto previous_seal=previous ? previous->seal : std::string{};
    const auto status=ledger.commit(std::move(packet),&auth.source,epoch);
    if(status==shadow_m0::Status::nominal || status==shadow_m0::Status::restricted) {
        require(ledger.last() && ledger.epoch()==epoch+1U && ledger.last()->tick==i &&
                ledger.last()->authority==auth.source.digest,"shadow publication mismatch");
        ++counts.accepted_count;
        const auto& accepted_packet=*ledger.last();
        for(const auto& terms:accepted_packet.terms) {
            o.accepted_terms<<i<<'\t'<<accepted_packet.epoch<<'\t'<<shadow_m0::text(status)<<'\t'
                <<accepted_packet.seal<<'\t'<<terms.name<<'\t'<<terms.stock_nm<<'\t'<<terms.chosen_nm
                <<'\t'<<terms.ctrl<<'\t'<<terms.delivered_nm<<'\t'<<terms.speed_rad_s<<'\t'
                <<terms.positive_w<<'\t'<<terms.write_clipped<<'\n';
        }
    } else {
        require(ledger.last()==previous && ledger.epoch()==epoch &&
                (!previous || previous->seal==previous_seal) && status==shadow_m0::Status::no_feasible,
                "unexpected rejection or changed ledger");
    }
    o.selection<<i<<'\t'<<accepted.time_s<<'\t'<<w.donor<<'\t'<<shadow_m0::text(status)<<'\t'<<epoch
        <<'\t'<<ledger.epoch();
    cell(o.selection,trial);
    cell(o.selection,ledger.last() && ledger.last()->tick==i ? std::optional<double>{ledger.last()->alpha}
                                                           : std::nullopt);
    o.selection<<'\t'<<margin(a,budget)<<'\t'<<a.support.crank_nm<<'\t'<<ff.okay();
    cell(o.selection,b ? std::optional<double>{margin(*b,budget)} : std::nullopt);
    cell(o.selection,b ? std::optional<double>{b->support.crank_nm} : std::nullopt);
    o.selection<<'\t';
    if(probe) o.selection<<probe->saddle<<probe->crank<<probe->contacts<<probe->power;
    else if(trial) o.selection<<"identical_plan";
    cell(o.selection,auth.source.coast_in);
    cell(o.selection,auth.source.coast_fresh);
    cell(o.selection,ledger.last() && ledger.last()->tick==i ? ledger.last()->coast : std::nullopt);
    o.selection<<'\t'<<auth.source.digest<<'\t'<<auth.model_sha<<'\t'<<auth.full_sha<<'\t'<<auth.ex_ctrl_sha
       <<'\t'<<auth.incoming_sha<<'\t'<<auth.outgoing_sha<<'\t'<<auth.held_sha<<'\t'<<auth.fresh_sha
       <<'\t'<<(ledger.last() && ledger.last()->tick==i ? ledger.last()->seal : "")
       <<'\t'<<(status==shadow_m0::Status::restricted ? "not_native_allocation" :
                  status==shadow_m0::Status::nominal ? "stock" : "")<<'\n';
}
void shadow_experiment(Outputs& output,const runtime::NativeRideRuntime& runtime,
                       const runtime::AttachmentBudget& budget,const Roster& list) {
    auto& o=output;
    o.reaction<<"branch\tnormal_n\ttangent_n\tmargin_n\tgap_m\tfriction\twarmstart_same"
       "\tentry_sha256\tqacc_sha256\trow0\tf0_n\trow1\tf1_n\trow2\tf2_n\n";
    o.support<<"branch\tsaddle_cap_n\tfront_frame_press_n\trear_frame_press_n\tfront_local_normal_n"
           "\trear_local_normal_n\tpedal_equality_crank_torque_nm\tleft_grip_pull_n"
           "\tright_grip_pull_n\tsaddle_violations\n";
    o.joints<<"branch\tjoint\tgroup\tactuator_id\tpre_write_plan_nm\tctrl\tdelivered_nm"
           "\tincoming_rad_s\tplanned_positive_w\tdelivered_positive_w\n";
    o.power<<"branch\tplanned_positive_w\tdelivered_positive_w\tplan_joint_cap_w\tplan_shared_cap_w"
             "\tdelivered_joint_cap_w\tdelivered_shared_cap_w\tjoint_speed_cap_rad_s\twrite_clipped_joints"
             "\tplan_joint_clear\tplan_shared_clear\tdelivered_flags\n";
    o.contact<<"branch\tattachment\tkind\tnormal_n\ttangent_n\tgap_m\tmoment_nm\thalf_patch_m\tpull_n"
           "\tfriction_cap_n\tgrip_pull_cap_n\tmax_gap_m\tmin_normal_n\tmax_normal_n\tcop_cap_nm"
           "\tviolations\n";
    o.selection<<"tick\tstart_s\tactual_donor_tick\tstatus\tprior_epoch\tepoch\ttrial_alpha\tselected_alpha"
             "\tff_margin_n\tff_crank_nm\tff_gates\ttrial_margin_n\ttrial_crank_nm\ttrial_gate_bits"
             "\tcoast_in_nm\tcoast_fresh_nm\tcoast_selected_nm\tauthority_sha256\tmodel_sha256"
             "\tintegration_sha256\tnonctrl_sha256\tprecompute_state_sha256\tfresh_state_sha256"
             "\theld_plan_sha256\tfresh_plan_sha256\tselected_seal\tallocation_disposition\n";
    o.accepted_terms<<"tick\tepoch\tstatus\tseal\tjoint\tstock_plan_nm\tchosen_plan_nm\tctrl"
                   "\tsolved_delivery_nm\tincoming_rad_s\tpositive_w\twrite_clipped\n";
    o.negatives<<"tick\tcase\tstatus\tprior_epoch\tepoch\tprior_seal\n";
    o.plans<<"tick\tdonor_tick\tjoint\theld_plan_nm\tfresh_plan_nm\n";
    const auto samples=runtime.recorded_intervals();
    shadow_m0::Ledger ledger;
    Adjudication counts;
    bool tested_with_previous=false;
    for(std::size_t k=0;k<observed_ticks.size();++k) {
        const auto i=observed_ticks[k];
        const auto epoch=ledger.epoch();
        const auto* previous=ledger.last();
        try {
            decide_tick(o,ledger,witnessed[k],*samples[static_cast<std::size_t>(i)],budget,list[k],
                        counts,tested_with_previous);
        } catch(const std::exception& e) {
            require(ledger.last()==previous && ledger.epoch()==epoch,"authority failure changed ledger");
            // A missing/unmatched phase is not a measured no-feasible tick.
            o.selection<<i<<'\t'<<samples[static_cast<std::size_t>(i)]->time_s<<'\t'<<witnessed[k].donor
                <<"\tAUTHORITY_MISMATCH\t"<<epoch<<'\t'<<ledger.epoch();
            for(std::size_t kblank=6;kblank<27;++kblank) o.selection<<'\t';
            o.selection<<'\n';
            std::cerr<<"AUTHORITY_MISMATCH tick="<<i<<" reason="<<e.what()<<'\n';
        }
    }
    for(auto* obj:{&o.reaction,&o.joints,&o.contact,&o.support,&o.power,&o.selection,&o.accepted_terms,&o.negatives,&o.plans}) {
        obj->flush();
        require(static_cast<bool>(*obj),"shadow output write");
    }
    require(counts.solves<=7 && counts.measured_ticks>=2 && counts.negative_cases>=6,
            "insufficient native decisions or precommit negatives");
    std::cout<<"PASS shadow live_prefix=28 solve_count="<<counts.solves
        <<" detached_steps=0 measured_ticks="<<counts.measured_ticks
        <<" committed_packets="<<counts.accepted_count<<" negative_cases="<<counts.negative_cases
        <<" previous_packet_negative="<<tested_with_previous<<" final_epoch="<<ledger.epoch()<<'\n';
}
} // namespace

namespace {
void run(char** args) {
    const auto study_roster=roster(args[16]);
    auto b=std::make_unique<runtime::RuntimeBootstrap>(runtime::read_bootstrap(args[1]));
    require(b->model.sha256==model_sha && b->state.step==0 && b->config.timestep_s==rig_dt &&
        b->config.control_period_steps==control_steps && b->config.measurement_decimation==1 &&
        !b->config.async_telemetry && !b->config.strict,"fixture/clock/retention mismatch");
    const auto tree=vread::wire_from_value(b->config.rider_controller,"config.rider_controller");
    const auto& config=sw::object(tree);
    require(sw::string(sw::required(config,"saddle_attachment"))=="pin" &&
            sw::string(sw::required(config,"pedal_attachment"))=="spindle","use same pin and spindles");
    runtime::AttachmentBudget budget;
    budget.saddle_mu=mandatory(&config,"saddle_mu");
    budget.saddle_shear_n=mandatory(&config,"weld_saddle_shear_n");
    budget.max_gap_m=mandatory(&config,"link_max_gap_m");
    budget.saddle_min_normal_n=value(&config,"weld_saddle_min_normal_n").value_or(0.);
    budget.saddle_max_normal_n=value(&config,"weld_saddle_max_normal_n");
    budget.foot_min_normal_n=value(&config,"weld_foot_min_normal_n").value_or(
        mandatory(&config,"pedal_min_normal_n"));
    budget.foot_max_normal_n=value(&config,"weld_foot_max_normal_n");
    budget.foot_mu=mandatory(&config,"foot_mu");
    budget.foot_shear_n=mandatory(&config,"weld_foot_shear_n");
    budget.grip_pull_n=mandatory(&config,"grip_pull_per_hand_n");
    require(std::min({budget.max_gap_m,budget.foot_mu,budget.foot_shear_n,budget.grip_pull_n})>=0.,
            "negative base attachment budget");
    require(budget.saddle_mu==0.6 && budget.saddle_shear_n==0.,"fixture friction budget");
    Model lookup{engine::load_model_image(b->model.mjb),mj_deleteModel};
    require(lookup!=nullptr,"lookup model");
    const auto lookup_ids=ids(*lookup);
    shadow_crank_m=b->config.geometry.crank_length_m;
    shadow_pose=rider::decode_spindle_pose(b->config.geometry.pose,"config.geometry.pose");
    auto runtime=std::make_unique<runtime::NativeRideRuntime>(std::move(*b));
    auto accepted=stream(args[2]); 
    auto poses=stream(args[3]); 
    auto saddles=stream(args[4]);
    auto effort=stream(args[5]);
    auto due=stream(args[6]);
    accepted<<"interval_id\tstart_s\tend_s\troot_vx\tcrank_phase_rad\tcrank_rate_rad_s\t"
       "front_frame_n\trear_frame_n\tfront_local_n\trear_local_n\tfront_gap_m\trear_gap_m\t"
       "saddle_frame_n\tsaddle_local_n\tsaddle_gap_m\tgrip_left_pull_n\tgrip_right_pull_n\t"
       "front_tire_load_n\trear_tire_load_n\tmotor_torque_nm\tshift_active\n";
    poses<<"interval_id\tstart_s\tend_s";
    for(unsigned n=0;n<26;++n) poses<<"\tqpos_"<<n;
    for(unsigned n=0;n<26;++n) poses<<"\tqvel_"<<n;
    poses<<"\tmodel_valid\tfirst_violation_interval\tfirst_violation_reasons\n";
    saddles<<"interval_id\tstart_s\tend_s\tnormal_n\ttangent_n\tcap_n\tmargin_n\tgap_m\tmoment_nm"
      "\tsettled_world_fx_n\tsettled_world_fy_n\tsettled_world_fz_n\tframe_normal_n\tframe_shear_n"
      "\tsettled_pad_normal_n\tsettled_pad_tangent_n\tsettled_would_slip\tsettled_would_separate"
      "\tmodel_valid\tsaddle_friction\tlaunch_phase\tlaunch_effort_nm\tcrank_task_nm"
      "\tlegacy_crank_torque_target_nm\tviolations\n";
    effort<<"interval_id\tjoint\tdelivered_nm\tcontroller_command_nm\n";
    due<<"interval_id\tstart_s\tcontrol_dt_s\tenabled\treposition\tmean_torque_nm\ttarget_rate_rad_s"
         "\ttarget_phase_rad\tprevious_weld_sensed_nm\tsupport_0\tsupport_1\tsupport_2\tsupport_3\tintegration_sha256\n";
    runtime::RideControl control;
    control.human_torque_nm=30.;
    arm_capture=true;
    shadow_armed=true;
    for(std::int64_t i=control_steps;i<=horizon;i+=control_steps) {
        const auto advanced=runtime->advance(i,control,0.,0.,5.);
        require(advanced.step==i && advanced.reason=="target","native prefix did not advance");
    }
    arm_capture=false;
    shadow_armed=false;
    if(capture_error) std::rethrow_exception(capture_error);
    require(ticks[0] && ticks[1] && ticks[0]->joints==ticks[1]->joints,"missing native control entries");
    const auto samples=runtime->recorded_intervals();
    require(samples.size()==static_cast<std::size_t>(horizon),"native prefix extent changed");
    std::array<Gate,2> boundary{};
    for(std::size_t i=0;i<samples.size();++i) {
        require(samples[i] && samples[i]->interval_id==static_cast<std::int64_t>(i),"native row order");
        const auto& s=*samples[i];
        (void)record(accepted,s,lookup_ids);
        pose_row(poses,s);
        const auto gate=saddle_row(saddles,s,budget);
        efforts(effort,s,ticks[0]->joints);
        if(i==15 || i==16) boundary[i-15]=gate;
    }
    for(const auto& t:ticks) due_row(due,*t,*samples[static_cast<std::size_t>(t->i)]);
    for(auto* o:{&accepted,&poses,&saddles,&effort,&due}) {
        o->flush();
        require(static_cast<bool>(*o),"output write");
    }
    auto pair=stream(args[7]);
    auto joint_probe=stream(args[8]);
    auto contacts=stream(args[9]);
    auto tradeoff=stream(args[10]);
    auto power=stream(args[11]);
    auto decisions=stream(args[12]);
    auto selected_terms=stream(args[13]);
    auto rejection_fixture=stream(args[14]);
    auto authority_plans=stream(args[15]);
    Outputs output{pair,joint_probe,contacts,tradeoff,power,decisions,selected_terms,rejection_fixture,
                   authority_plans};
    shadow_experiment(output,*runtime,budget,study_roster);
    const auto [previous,current]=boundary;
    require(previous.m<=0. && current.m>0.,"expected first crossing absent");
    std::cout<<std::setprecision(std::numeric_limits<double>::max_digits10)
      <<"PASS accounted=28 first=16 condition=saddle.friction scope=passive"
      <<" mu="<<budget.saddle_mu<<" shear_n="<<budget.saddle_shear_n
      <<" margin15="<<previous.m<<" margin16="<<current.m
      <<" old_t_new_cap="<<std::abs(previous.t)-current.cap
      <<" new_t_old_cap="<<std::abs(current.t)-previous.cap<<'\n';
}
} // namespace

int main(int argc,char** argv) {
    if(argc!=17) return 2;
    try { run(argv); return 0; }
    catch(const std::exception& e) { std::cerr<<"FAIL "<<e.what()<<'\n'; return 1; }
}
