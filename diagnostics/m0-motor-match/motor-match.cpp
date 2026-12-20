#include "workpair_observer.hpp"
#include "engine_call.hpp"
#include "io/hash.hpp"
#include "io/json.hpp"
#include "model_access.hpp"
#include "rider/equality_reactions.hpp"
#include "rider/state_codec.hpp"
#include "runtime/runtime.hpp"
#include "runtime/status.hpp"
#include "runtime/value_readers.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cfenv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
constexpr double dt = .00125;
constexpr std::int64_t cut = 16, period = 4, limit = cut+period;
constexpr int integration = static_cast<int>(mjSTATE_INTEGRATION);
constexpr std::string_view model_sha =
    "9357dd440f78cc6b0d1aa30123296a79289758017c52b63c3f5410f69faeef22";
namespace sw = runtime::sample_wire;
using runtime::WireObject;
using workpair::Plan;
using Runtime = runtime::NativeRideRuntime;
using Sample = runtime::PhysicalSampleData;
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
bool bits(double a, double b) {
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}
bool same_optional(const std::optional<double>& a,const std::optional<double>& b) {
    return a.has_value()==b.has_value() && (!a || bits(*a,*b));
}
bool bits_eq(std::span<const double> a, std::span<const double> b) {
    return std::ranges::equal(a,b,bits);
}
double checked_number(double x) {
    require(std::isfinite(x),"nonfinite evidence");
    return x;
}
bool equal_plan(const Plan& a, const Plan& b) {
    return std::ranges::equal(a,b,[](const auto& x,const auto& y) {
        return x.first==y.first && bits(x.second,y.second);
    });
}
double planned(const Plan& p,const std::string& n) {
    const auto at=std::ranges::find(p,n,&Plan::value_type::first);
    require(at!=p.end(),"command joint absent");
    return checked_number(at->second);
}
std::string hash(std::span<const double> data) {
    return bike::io::sha256(std::as_bytes(data));
}
std::string text_hash(std::string_view data) {
    return bike::io::sha256(std::as_bytes(std::span(data.data(),data.size())));
}
std::string plan_hash(const Plan& p) {
    std::ostringstream s;
    for (const auto& [n,v] : p)
        s<<n<<':'<<std::hex<<std::bit_cast<std::uint64_t>(v)<<'\n';
    return text_hash(s.str());
}
std::string spindle_hash(const rider::SpindleController& c) {
    return text_hash(bike::io::canonical_json(rider::encode_spindle_state(c.state())));
}
std::string model_hash(const mjModel& m) {
    const auto n=mj_sizeModel(&m);
    require(n>0 && n<=32*1024*1024,"MJB extent");
    std::vector<std::byte> bytes(static_cast<std::size_t>(n));
    mj_saveModel(&m,nullptr,bytes.data(),static_cast<int>(n));
    return bike::io::sha256(bytes);
}
std::string integration_hash(const mjModel& m,const mjData& d,int spec=integration) {
    const auto n=engine::state_size(&m,spec);
    require(n==(spec==integration ? 292 : 280),"integration extent");
    std::vector<double> raw(static_cast<std::size_t>(n));
    engine::get_state(&m,&d,raw.data(),spec);
    for(const double v:raw) (void)checked_number(v);
    return hash(raw);
}
bool leg(std::string_view n) {
    return n=="rider_hip_front" || n=="rider_knee_front" ||
           n=="rider_hip_rear" || n=="rider_knee_rear";
}
struct Ids {std::size_t root, crankq, crankv;};
Ids ids(const mjModel& m) {
    const auto get = [&m](const char* n, bool is_q) {
        const auto id=model_access::resolve_id(&m,mjOBJ_JOINT,n);
        const auto a=model_access::readonly_buffer(is_q ? m.jnt_qposadr : m.jnt_dofadr,m.njnt);
        const auto adr=a[static_cast<std::size_t>(id)];
        model_access::require_id(adr,is_q ? m.nq : m.nv,"joint state address");
        return static_cast<std::size_t>(adr);
    };
    const auto j=model_access::resolve_id(&m,mjOBJ_JOINT,"crank_spin");
    require(model_access::readonly_buffer(m.jnt_type,m.njnt)[static_cast<std::size_t>(j)]==mjJNT_HINGE,
            "crank is not a continuous hinge");
    const auto axis=model_access::readonly_buffer(m.jnt_axis,3*m.njnt);
    const auto ja=3U*static_cast<std::size_t>(j);
    require(axis[ja]==0. && axis[ja+1]==1. && axis[ja+2]==0.,"crank axis differs");
    return {get("root_x",false),get("crank_spin",true),get("crank_spin",false)};
}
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
std::ofstream stream(const std::filesystem::path& path) {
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

struct PedalPoint {double x,z,vx,vz;};
struct Endpoint {
    double time,theta,omega;
    std::array<PedalPoint,2> points;
};
struct RowEvidence {
    std::optional<Endpoint> start,end;
    std::optional<std::array<double,3>> torque;
    std::optional<double> motor, motor_ctrl;
    Plan requested, written, delivered;
    std::vector<double> q_start, v_start, q_end, v_end;
    std::optional<workpair::Path> path;
    std::string except_ctrl_sha, prepared_model_sha;
    std::vector<double> all_ctrl;
};
struct Due {
    std::string pre_state, model, incoming, cmd, outgoing;
    Plan held, fresh, chosen;
    std::optional<double> coast_in, coast_out;
    double time=0.;
};
struct MotorDonor {
    std::int64_t id;
    double start,end,torque;
};
using MotorSchedule=std::array<MotorDonor,static_cast<std::size_t>(period)>;
struct MotorMismatch final : std::exception {
    MotorDonor donor;
    const char* phase;
    double observed;
    bool integrated;
    MotorMismatch(const MotorDonor& d,const char* where,double got,bool did_integrate) noexcept
        : donor(d),phase(where),observed(got),integrated(did_integrate) {}
    const char* what() const noexcept override {return "B motor does not match the live A donor";}
};
struct Arm {
    const char* label;
    double alpha;
    const Arm* oracle;
    std::array<RowEvidence,static_cast<std::size_t>(limit-cut)> rows{};
    std::array<Due,3> ticks{};
    std::optional<MotorSchedule> motor_schedule;
    std::array<std::size_t,9> actuators{};
    std::vector<std::string> joint_names;
    std::string next16_state, next16_model;
    bool selected=false;
    std::optional<std::int64_t> first_invalid;
};
Arm* active=nullptr;
struct UseArm {
    explicit UseArm(Arm& a) { require(active==nullptr,"nested runtime owner"); active=&a; }
    ~UseArm() { active=nullptr; }
    UseArm(const UseArm&)=delete;
    UseArm& operator=(const UseArm&)=delete;
};
RowEvidence& evidence(std::int64_t i) {
    require(active!=nullptr && i>=cut && i<limit,"diagnostic row outside arm");
    return active->rows.at(static_cast<std::size_t>(i-cut));
}
bool watch(std::int64_t i) {return active!=nullptr && i>=cut && i<limit;}
std::optional<std::size_t> tick(std::int64_t i) {
    if (i==8 || i==12 || i==16) return static_cast<std::size_t>((i-8)/4);
    return {};
}
const MotorDonor& selected_motor(const Arm& arm,std::int64_t i) {
    require(arm.oracle!=nullptr && arm.motor_schedule.has_value() && i>=cut && i<limit,
            "B motor cap without a closed live A donor");
    const auto& d=arm.motor_schedule->at(static_cast<std::size_t>(i-cut));
    require(d.id==i && std::isfinite(d.start) && bits(d.end,d.start+dt) &&
            std::isfinite(d.torque) && d.torque>0.,"live A positive motor donor or interval differs");
    return d;
}
std::string donor_hash(const MotorDonor& d) {
    const std::array<std::uint64_t,4> words{
        std::bit_cast<std::uint64_t>(d.id),std::bit_cast<std::uint64_t>(d.start),
        std::bit_cast<std::uint64_t>(d.end),std::bit_cast<std::uint64_t>(d.torque)};
    return bike::io::sha256(std::as_bytes(std::span(words)));
}
std::size_t shaft_actuator(const mjModel& m,std::optional<double> donor) {
    const int mot=model_access::resolve_id(&m,mjOBJ_ACTUATOR,"mid_drive");
    const int crank=model_access::resolve_id(&m,mjOBJ_JOINT,"crank_spin");
    const auto i=static_cast<std::size_t>(mot);
    const auto ji=static_cast<std::size_t>(crank);
    require(model_access::readonly_buffer(m.actuator_trntype,m.nu)[i]==mjTRN_JOINT &&
            model_access::readonly_buffer(m.actuator_trnid,2*m.nu)[2*i]==crank &&
            model_access::readonly_buffer(m.jnt_type,m.njnt)[ji]==mjJNT_HINGE &&
            model_access::readonly_buffer(m.actuator_dyntype,m.nu)[i]==mjDYN_NONE &&
            model_access::readonly_buffer(m.actuator_actadr,m.nu)[i]==-1 &&
            model_access::readonly_buffer(m.actuator_gaintype,m.nu)[i]==mjGAIN_FIXED &&
            bits(model_access::readonly_buffer(m.actuator_gainprm,mjNGAIN*m.nu)[mjNGAIN*i],1.) &&
            model_access::readonly_buffer(m.actuator_biastype,m.nu)[i]==mjBIAS_NONE,
            "mid_drive is not the stateless unit-gain crank motor");
    const auto gear=model_access::readonly_buffer(m.actuator_gear,6*m.nu).subspan(6*i,6);
    require(bits(gear.front(),1.) && std::ranges::all_of(gear.subspan(1),[](double x){return x==0.;}),
            "mid_drive transmission gear is not +1 at the crank");
    const auto range=model_access::readonly_buffer(m.actuator_ctrlrange,2*m.nu).subspan(2*i,2);
    require(model_access::readonly_buffer(m.actuator_ctrllimited,m.nu)[i]!=0 &&
            (m.opt.disableflags & mjDSBL_CLAMPCTRL)==0 && range[0]==0. &&
            std::isfinite(range[1]) && range[1]>0. &&
            (!donor || (*donor>=range[0] && *donor<=range[1])),
            "A motor donor does not fit the active native actuator control range");
    if (donor && model_access::readonly_buffer(m.actuator_forcelimited,m.nu)[i]!=0) {
        const auto force=model_access::readonly_buffer(m.actuator_forcerange,2*m.nu).subspan(2*i,2);
        require(*donor>=force[0] && *donor<=force[1],"A motor donor outside native actuator force range");
    }
    return i;
}
void require_motor(const Arm& arm,std::int64_t i,const char* phase,double observed,bool integrated) {
    if(arm.oracle==nullptr) return;
    const auto& donor=selected_motor(arm,i);
    if(!std::isfinite(observed) || !bits(observed,donor.torque))
        throw MotorMismatch(donor,phase,observed,integrated);
}
std::vector<double> read_state(const double* p,mjtSize count) {
    const auto v=model_access::readonly_buffer(p,count);
    std::vector<double> out(v.begin(),v.end());
    for(const double x:out) (void)checked_number(x);
    return out;
}
Endpoint endpoint(const mjModel& m,const mjData& d,const Ids& adr) {
    require(m.nq==26 && m.nv==26,"endpoint dimensions");
    Endpoint out{.time=checked_number(d.time),
                 .theta=checked_number(model_access::readonly_buffer(d.qpos,m.nq)[adr.crankq]),
                 .omega=checked_number(model_access::readonly_buffer(d.qvel,m.nv)[adr.crankv]),
                 .points={}};
    const auto pos=model_access::readonly_buffer(d.xpos,3*m.nbody);
    const auto v=model_access::readonly_buffer(d.qvel,m.nv);
    std::array<double,78> jac{};
    std::size_t side=0;
    for(const char* name:{"pedal_front","pedal_rear"}) {
        const int id=model_access::resolve_id(&m,mjOBJ_BODY,name);
        mj_jacBody(&m,&d,jac.data(),nullptr,id);
        double vx=0.,vz=0.;
        for(std::size_t k=0;k<26;++k) {vx+=jac[k]*v[k];vz+=jac[52+k]*v[k];}
        const auto j=3U*static_cast<std::size_t>(id);
        out.points.at(side++)={checked_number(pos[j]),checked_number(pos[j+2]),checked_number(vx),checked_number(vz)};
    }
    return out;
}
std::array<double,3> measured_torque(const mjModel& m,const mjData& d,const Ids& adr) {
    const std::array<int,2> eq{
        model_access::resolve_id(&m,mjOBJ_EQUALITY,"connect_foot_front"),
        model_access::resolve_id(&m,mjOBJ_EQUALITY,"connect_foot_rear")};
    const auto types=model_access::readonly_buffer(m.eq_type,m.neq);
    const auto enabled=model_access::readonly_buffer(d.eq_active,m.neq);
    require(eq[0]!=eq[1],"equalities aliased");
    const rider::EqualityReactions rx(&m);
    for(const int j:eq) {
        const auto ei=static_cast<std::size_t>(j);
        require(types[ei]==mjEQ_CONNECT && enabled[ei]!=0 && rx.rows_of(&d,j).size()==3,
                "pedal equality not actively measured");
    }
    const auto crank=static_cast<int>(adr.crankv);
    return {checked_number(rx.equalities_qfrc_at(&d,std::span(eq).first(1),crank)),
            checked_number(rx.equalities_qfrc_at(&d,std::span(eq).last(1),crank)),
            checked_number(rx.equalities_qfrc_at(&d,eq,crank))};
}
std::string cmd_hash(const rider::RiderCommand& cmd,double period_s,
                     const std::array<bool,4>& support,bool recovery,double sensed) {
    std::ostringstream s;
    s<<std::setprecision(std::numeric_limits<double>::max_digits10)
     <<cmd.enabled<<' '<<cmd.crank_reposition<<' '<<checked_number(cmd.mean_crank_torque_nm)
     <<' '<<checked_number(cmd.crank_target_rate_rad_s)<<' '<<period_s<<' '<<recovery<<' '<<checked_number(sensed);
    s<<' '<<cmd.crank_target_phase_rad.has_value();
    if(cmd.crank_target_phase_rad) s<<' '<<checked_number(*cmd.crank_target_phase_rad);
    s<<' '<<checked_number(cmd.posture.torso_lean_rad)<<' '<<checked_number(cmd.posture.pelvis_pitch_rad)
     <<' '<<cmd.posture.use_saddle<<' '<<cmd.posture.pelvis_offset_m.has_value();
    if(cmd.posture.pelvis_offset_m)
        for(const auto offset:*cmd.posture.pelvis_offset_m) s<<' '<<checked_number(offset);
    for(const bool x:support) s<<' '<<x;
    return text_hash(s.str());
}
void require_same(const Due& a,const Due& b,bool post) {
    require(a.pre_state==b.pre_state && a.model==b.model && a.incoming==b.incoming &&
            a.cmd==b.cmd && bits(a.time,b.time) && same_optional(a.coast_in,b.coast_in),
            "pair differs before M0 proposal");
    if (post)
        require(a.outgoing==b.outgoing && equal_plan(a.fresh,b.fresh) &&
                equal_plan(a.held,b.held) && same_optional(a.coast_out,b.coast_out),
                "pair differs in native proposal or coast");
}
} // namespace

bool workpair::replaced_period(std::int64_t i) {
    return active!=nullptr && active->selected && i>=cut && i<cut+period;
}
void workpair::before_compute(std::int64_t i, const mjModel* m, const mjData* d,
                              const rider::SpindleController& c,const rider::RiderCommand& cmd,
                              double period_s,const std::array<bool,4>& support,
                              bool recovery,double sensed) {
    const auto t=tick(i);
    if(active==nullptr || !t) return;
    auto& w=active->ticks.at(*t);
    require(w.pre_state.empty() && c.spindle() && c.solver_mode()==rider::SpindleSolverMode::m0 &&
            c.joints().size()==9 && cmd.enabled && bits(period_s,dt*static_cast<double>(period)),
            "M0 entry/clock differs");
    require(mjcb_control==nullptr,"control callback present");
    if(i==cut && active->oracle!=nullptr) {
        const auto& dnr=selected_motor(*active,i);
        require(bits(dnr.start,d->time),"A motor donor not at the B compute entry clock");
        const auto motor=shaft_actuator(*m,dnr.torque);
        require_motor(*active,i,"pre_m0_ctrl",model_access::readonly_buffer(d->ctrl,m->nu)[motor],false);
    }
    w.time=checked_number(d->time);
    w.pre_state=integration_hash(*m,*d);
    w.model=model_hash(*m);
    w.incoming=spindle_hash(c);
    w.coast_in=c.state().coast_hold_nm;
    if(w.coast_in) (void)checked_number(*w.coast_in);
    w.cmd=cmd_hash(cmd,period_s,support,recovery,sensed);
    if(i==cut && active->oracle!=nullptr) require_same(w,active->oracle->ticks.at(*t),false);
}
void workpair::select(std::int64_t i,const rider::SpindleController& c,const Plan& held,Plan& fresh) {
    const auto t=tick(i);
    if(active==nullptr || !t) return;
    auto& w=active->ticks.at(*t);
    require(!w.pre_state.empty() && w.fresh.empty() && c.command_enabled() &&
            fresh.size()==9 && held.size()==9,"native due plan shape");
    const auto s=c.state();
    if(i==cut) require(!s.allocation_diagnostics.invalid_controller,"common native M0 proposal invalid");
    w.held=held;
    w.fresh=fresh;
    w.outgoing=spindle_hash(c);
    w.coast_out=s.coast_hold_nm;
    if(w.coast_out) (void)checked_number(*w.coast_out);
    if(*t>0)
        require(equal_plan(held,active->ticks.at(*t-1).chosen),"prior live due donor differs");
    if(i==cut) {
        require(!active->selected,"intervention more than once");
        if(active->oracle!=nullptr) require_same(w,active->oracle->ticks.at(*t),true);
        std::size_t legs=0;
        for(auto& [name, torque]:fresh) {
            (void)checked_number(torque);
            if(!leg(name)) continue;
            const double donor=planned(held,name);
            // Exact alpha=0 is the captured donor, including a signed zero.
            torque=active->alpha==0. ? donor : donor+active->alpha*(torque-donor);
            (void)checked_number(torque);
            ++legs;
        }
        require(legs==4,"leg roster differs");
        active->selected=true;
    }
    w.chosen=fresh;
}
rider::NamedEntries<rider::JointTerms> workpair::held_terms(std::int64_t i,const Plan& p) {
    require(i==cut && replaced_period(i) && equal_plan(p,active->ticks.at(2).chosen),
            "held override does not match scoped selection");
    rider::NamedEntries<rider::JointTerms> out;
    for(const auto& [name,x] : p) {
        rider::JointTerms term;
        term.command_nm=x;
        term.requested_present=false;
        out.emplace_back(name,std::move(term));
    }
    return out;
}
void workpair::before_write(std::int64_t i,const rider::SpindleController& c,const Plan& p) {
    if(!watch(i)) return;
    auto& row=evidence(i);
    const auto t=2U;
    require(row.requested.empty() && c.joints().size()==9 && equal_plan(p,active->ticks.at(t).chosen),
            "actual ControlClock schedule differs");
    row.requested=p;
    if(i<cut+period)
        require(same_optional(c.state().coast_hold_nm,active->ticks.at(2).coast_out),
                "native outgoing coast not retained with chosen live hold");
    if(i==cut) {
        for(const auto& j:c.joints()) {
            require(j.actuator_id>=0 && j.actuator_id<12,"actuator index");
            active->actuators.at(active->joint_names.size())=static_cast<std::size_t>(j.actuator_id);
            active->joint_names.push_back(j.name);
        }
        auto unique=active->actuators;
        std::ranges::sort(unique);
        require(std::ranges::adjacent_find(unique)==unique.end(),"rider actuator alias");
    }
    require(active->joint_names.size()==9,"unbound rider actuator roster");
}
void workpair::before_integrate(std::int64_t i,const mjModel* m,const mjData* d,Path path) {
    if(!watch(i)) return;
    auto& row=evidence(i);
    require(!row.start && !row.requested.empty() && path!=Path::full && m->nu==12 && mjcb_control==nullptr,
            "can't bind incoming pedal geometry to positive geometry/velocity freshness");
    row.path=path;
    row.start=endpoint(*m,*d,ids(*m));
    row.q_start=read_state(d->qpos,m->nq);
    row.v_start=read_state(d->qvel,m->nv);
    const auto ctrl=model_access::readonly_buffer(d->ctrl,m->nu);
    const MotorDonor* donor=active->oracle!=nullptr ? &selected_motor(*active,i) : nullptr;
    if(donor!=nullptr) require(bits(donor->start,d->time),"A motor donor not at the B integration entry clock");
    const auto motor=shaft_actuator(*m,donor ? std::optional(donor->torque) : std::nullopt);
    require(std::ranges::find(active->actuators,motor)==active->actuators.end(),
            "mid_drive aliases a rider actuator");
    require_motor(*active,i,"pre_integrate_ctrl",ctrl[motor],false);
    row.motor_ctrl=checked_number(ctrl[motor]);
    for(std::size_t k=0;k<active->actuators.size();++k)
        row.written.emplace_back(active->joint_names.at(k),checked_number(ctrl[active->actuators.at(k)]));
    if(i==cut) {
        require(path==Path::cached_acc,"intervention not at native cached-acc integration");
        row.except_ctrl_sha=integration_hash(*m,*d,integration & ~static_cast<int>(mjSTATE_CTRL));
        row.prepared_model_sha=model_hash(*m);
        row.all_ctrl=read_state(d->ctrl,m->nu);
        if(active->oracle!=nullptr) {
            const auto& prior=active->oracle->rows.front();
            require(row.except_ctrl_sha==prior.except_ctrl_sha &&
                    row.prepared_model_sha==prior.prepared_model_sha &&
                    active->actuators==active->oracle->actuators &&
                    active->joint_names==active->oracle->joint_names,
                    "different prepared model or live acceleration inputs outside ctrl");
            std::size_t changed=0;
            for(std::size_t k=0;k<row.all_ctrl.size();++k) {
                if(bits(row.all_ctrl.at(k),prior.all_ctrl.at(k))) continue;
                const auto at=std::ranges::find(active->actuators,k);
                require(at!=active->actuators.end() &&
                        leg(active->joint_names.at(static_cast<std::size_t>(at-active->actuators.begin()))),
                        "published ctrl changed outside leg intervention");
                ++changed;
            }
            require(changed>0,"leg intervention produced identical live ctrl");
        }
    }
}
void workpair::after_integrate(std::int64_t i,const mjModel* m,const mjData* d) {
    if(!watch(i)) return;
    auto& row=evidence(i);
    require(row.start && !row.torque && row.path && m->nu==12 &&
            bits(d->time,row.start->time+dt),"solve range/time phase");
    row.torque=measured_torque(*m,*d,ids(*m));
    row.q_end=read_state(d->qpos,m->nq);
    row.v_end=read_state(d->qvel,m->nv);
    const auto solved=model_access::readonly_buffer(d->actuator_force,m->nu);
    const MotorDonor* donor=active->oracle!=nullptr ? &selected_motor(*active,i) : nullptr;
    if(donor!=nullptr) require(bits(donor->end,d->time),"A motor donor not at the B integration exit clock");
    const auto motor=shaft_actuator(*m,donor ? std::optional(donor->torque) : std::nullopt);
    require_motor(*active,i,"solved_actuator",solved[motor],true);
    row.motor=checked_number(solved[motor]);
    for(std::size_t k=0;k<active->actuators.size();++k)
        row.delivered.emplace_back(active->joint_names.at(k),checked_number(solved[active->actuators.at(k)]));
}
void workpair::after_publish_raw(std::int64_t i,const mjModel* m,const mjData* d) {
    if(active==nullptr || i!=cut-1) return;
    require(active->next16_state.empty(),"duplicate live fork boundary");
    active->next16_state=integration_hash(*m,*d);
    active->next16_model=model_hash(*m);
}
void workpair::after_forward(std::int64_t i,const mjModel* m,const mjData* d) {
    if(!watch(i)) return;
    auto& row=evidence(i);
    require(row.start && row.torque && !row.end &&
            bits_eq(row.q_end,model_access::readonly_buffer(d->qpos,m->nq)) &&
            bits_eq(row.v_end,model_access::readonly_buffer(d->qvel,m->nv)),
            "endpoint forward changed integrated q/v");
    row.end=endpoint(*m,*d,ids(*m));
}

namespace {
bool model_ok(const Sample& s) {return flag(object(s.channels,"model_status"),"model_valid");}
bool numeric_ok(const Sample& s) {
    return flag(object(s.channels,"model_status"),"numerically_valid");
}
void recheck_prefix(const Runtime& sim, const Ids& adr, const std::filesystem::path& out,
                    const Arm& arm, std::ostringstream& accepted, std::ostringstream& poses) {
    const auto samples=sim.recorded_intervals();
    require(samples.size()==static_cast<std::size_t>(cut),"native prefix extent");
    accepted<<std::setprecision(std::numeric_limits<double>::max_digits10)
       <<"interval_id\tstart_s\tend_s\troot_vx\tcrank_phase_rad\tcrank_rate_rad_s\t"
       "front_frame_n\trear_frame_n\tfront_local_n\trear_local_n\tfront_gap_m\trear_gap_m\t"
       "saddle_frame_n\tsaddle_local_n\tsaddle_gap_m\tgrip_left_pull_n\tgrip_right_pull_n\t"
       "front_tire_load_n\trear_tire_load_n\tmotor_torque_nm\tshift_active\n";
    poses<<std::setprecision(std::numeric_limits<double>::max_digits10)
         <<"interval_id\tstart_s\tend_s";
    for(unsigned n=0;n<26;++n) poses<<"\tqpos_"<<n;
    for(unsigned n=0;n<26;++n) poses<<"\tqvel_"<<n;
    poses<<"\tmodel_valid\tfirst_violation_interval\tfirst_violation_reasons\n";
    bool all_valid=true;
    for(std::size_t k=0;k<samples.size();++k) {
        const auto& s=*samples[k];
        require(s.interval_id==static_cast<std::int64_t>(k),"native prefix ID");
        (void)record(accepted,s,adr);
        pose_row(poses,s);
        all_valid=all_valid && model_ok(s) && numeric_ok(s);
    }
    auto a=stream(out/("prefix-"+std::string(arm.label)+".accepted.tsv"));
    auto p=stream(out/("prefix-"+std::string(arm.label)+".pose.tsv"));
    a<<accepted.str();p<<poses.str();
    require(static_cast<bool>(a) && static_cast<bool>(p),"prefix output");
    require(all_valid,"native pre-intervention prefix not model/numerically valid");
}
std::string reasons(const Sample& s,double max_comp,double max_gap) {
    auto list=runtime::channel_violations(s.channels,max_comp,max_gap);
    if(!numeric_ok(s)) list.emplace_back("energy.numerical_invalid");
    std::string out;
    for(const auto& token:list) {
        require(!token.empty() && token.find_first_of("\t\r\n|")==std::string::npos,"unexpected reason token");
        if(!out.empty()) out+='|';
        out+=token;
    }
    return out;
}
void points(std::ostream& out,const PedalPoint& p) {
    out<<'\t'<<p.x<<'\t'<<p.z<<'\t'<<p.vx<<'\t'<<p.vz;
}
void read_rows(std::ostream& work,std::ostream& commands,std::ostream& pose,
               std::ostream& contacts,std::ostream& efforts,const Runtime& sim,Arm& arm,
               std::int64_t first,std::int64_t end,const Ids& adr,double max_comp,double max_gap) {
    const auto samples=sim.recorded_intervals();
    require(samples.size()==static_cast<std::size_t>(end),"native accepted interval extent");
    for(std::int64_t id=first;id<end;++id) {
        const auto& s=*samples[static_cast<std::size_t>(id)];
        const auto& raw=arm.rows.at(static_cast<std::size_t>(id-cut));
        require(s.interval_id==id && raw.start && raw.end && raw.torque && raw.path &&
                bits(s.time_s,raw.start->time) && bits(s.end_time_s,raw.end->time) &&
                bits_eq(s.qpos,raw.q_start) && bits_eq(s.qvel,raw.v_start) &&
                bits(s.qpos.at(adr.crankq),raw.start->theta) &&
                bits(s.qvel.at(adr.crankv),raw.start->omega),"accepted/raw kinematics join");
        if(id>cut) {
            const auto& prev=arm.rows.at(static_cast<std::size_t>(id-cut-1));
            require(prev.end && bits(prev.end->time,raw.start->time) &&
                    bits_eq(prev.q_end,raw.q_start) && bits_eq(prev.v_end,raw.v_start),
                    "noncontiguous native integrated endpoint");
        }
        require(std::abs(raw.end->theta-raw.start->theta)<.1,"crank hinge phase jump");
        const auto& w=object(s.channels,"rider_welds");
        const double wire_torque=mandatory(&w,"crank_torque_nm");
        const auto& t=*raw.torque;
        require(bits(t[2],wire_torque) && std::abs((t[0]+t[1])-t[2])<=1e-8,
                "pedal equality sums differ from accepted solved reaction");
        const double motor=mandatory(&object(s.channels,"drive"),"motor_torque_nm");
        require_motor(arm,id,"accounted_wire",motor,true);
        require(raw.motor && bits(*raw.motor,motor),"native drive torque differs from solved mid_drive actuator");
        const auto& actual=object(s.channels,"rider_active_delivered_nm");
        require(actual.size()==9 && raw.written.size()==9 && raw.delivered.size()==9,"solved rider roster");
        const auto* overridden=field(s.channels,"workpair_control");
        const bool intervention=id<cut+period;
        require((overridden!=nullptr)==intervention,"accounted ownership window mismatch");
        if(overridden) {
            require(sw::is_none(sw::required(s.channels,"rider_control")) &&
                    sw::is_none(sw::required(s.channels,"rider_allocation")) &&
                    sw::find(s.channels,"rider_joint_torques")==nullptr,
                    "stock allocation leaked into actual substituted command");
        }
        for(const auto& [name, plan]:raw.requested) {
            const double deliver=planned(raw.delivered,name);
            require(bits(deliver,mandatory(&actual,name.c_str())),"native solved/rider wire disagreement");
            if(overridden) {
                const auto& truth=object(object(*overridden,"joint"),name.c_str());
                require(bits(plan,mandatory(&truth,"selected_prewrite_nm")) &&
                        bits(deliver,mandatory(&truth,"solved_active_nm")),"actual held accounting disagrees");
            }
            commands<<arm.label<<'\t'<<id<<'\t'<<name<<'\t'<<plan<<'\t'
                    <<planned(raw.written,name)<<'\t'<<deliver<<'\n';
        }
        const bool m=model_ok(s), n=numeric_ok(s);
        const auto why=reasons(s,max_comp,max_gap);
        pose<<arm.label<<'\t'<<id<<'\t'<<s.time_s<<'\t'<<s.end_time_s;
        for(const auto* values:{&raw.q_start,&raw.v_start,&raw.q_end,&raw.v_end}) {
            require(values->size()==26,"retained qpos/qvel extent");
            for(const double x:*values) pose<<'\t'<<x;
        }
        pose<<'\n';
        const auto& measured_contacts=object(s.channels,"attachment_samples");
        for(const char* role:{"saddle","foot_front","foot_rear","grip_left","grip_right"}) {
            const auto* sample=field(measured_contacts,role);
            contacts<<arm.label<<'\t'<<id<<'\t'<<role<<'\t';
            if(sample!=nullptr) contacts<<sw::string(sw::required(*sample,"kind"));
            for(const char* channel:{"normal_n","tangent_n","gap_m","moment_nm","pull_n","half_patch_m"})
                cell(contacts,value(sample,channel));
            contacts<<'\n';
        }
        efforts<<arm.label<<'\t'<<id<<'\t'<<mandatory(&s.channels,"rider_positive_power_w")
               <<'\t'<<(flag(s.channels,"rider_effort_budget_exceeded")?1:0)<<'\t'<<why<<'\n';
        if(!arm.first_invalid && (!m || !n)) {
            require(!why.empty(),"unexplained first invalid row");
            arm.first_invalid=id;
        }
        require((!(m && n)) == arm.first_invalid.has_value(),
                "unexpected native validity unlatch");
        work<<arm.label<<'\t'<<id<<'\t'<<s.time_s<<'\t'<<s.end_time_s<<'\t'
            <<raw.start->theta<<'\t'<<raw.end->theta<<'\t'<<raw.start->omega<<'\t'<<raw.end->omega
            <<'\t'<<t[0]<<'\t'<<t[1]<<'\t'<<t[2]<<'\t'<<wire_torque<<'\t'<<motor;
        for(std::size_t side=0;side<2;++side) {
            points(work,raw.start->points[side]);
            points(work,raw.end->points[side]);
        }
        work<<'\t'<<(m?1:0)<<'\t'<<(n?1:0)<<'\t'<<why<<'\n';
    }
    const auto post=sim.snapshot();
    const auto& tail=arm.rows.at(static_cast<std::size_t>(end-cut-1));
    require(post.step==end && tail.end && bits(post.time_s,tail.end->time),
            "owner endpoint clock not committed");
    require(static_cast<bool>(work) && static_cast<bool>(commands) &&
            static_cast<bool>(pose) && static_cast<bool>(contacts) && static_cast<bool>(efforts),"row output");
}
void advance(Runtime& sim,Arm& arm,const runtime::RideControl& control,std::int64_t target) {
    const UseArm capture(arm);
    const auto accepted=sim.advance(target,control,0.,0.,5.);
    require(accepted.step==target && accepted.reason=="target" && !accepted.outcome,
            "native advance stopped before the closed-period target");
}
const char* path_label(workpair::Path p) {
    switch(p) {
        case workpair::Path::cached_acc:return "cached_acc";
        case workpair::Path::skip_vel:return "skip_vel";
        case workpair::Path::full:return "full";
    }
    throw std::runtime_error("unknown native path");
}
void phase(std::ostream& o,const Arm& arm) {
    require(!arm.next16_state.empty() && !arm.next16_model.empty() &&
            arm.rows.front().path && !arm.rows.front().except_ctrl_sha.empty(),
            "absent fork/integrate phase");
    for(const std::int64_t i:{8,12,16}) {
        const auto& w=arm.ticks.at(*tick(i));
        if(w.pre_state.empty()) continue;
        require(!w.fresh.empty() && !w.held.empty() && !w.chosen.empty(),"due phase not complete");
        o<<arm.label<<'\t'<<i<<'\t'<<w.time<<'\t'<<arm.next16_state<<'\t'<<arm.next16_model<<'\t'
         <<w.pre_state<<'\t'<<w.model<<'\t'<<w.cmd<<'\t'<<w.incoming<<'\t'<<w.outgoing<<'\t'
         <<plan_hash(w.held)<<'\t'<<plan_hash(w.fresh)<<'\t'<<plan_hash(w.chosen);
        cell(o,w.coast_in);cell(o,w.coast_out);
        if(i>=cut) {
            const auto& q=arm.rows.at(static_cast<std::size_t>(i-cut));
            require(q.path.has_value(),"due integration path absent");
            o<<'\t'<<path_label(*q.path)<<'\t'<<q.except_ctrl_sha<<'\t'<<q.prepared_model_sha;
        } else o<<"\t\t\t";
        o<<'\n';
    }
    require(static_cast<bool>(o),"phase output");
}
MotorSchedule live_motor_schedule(const Runtime& sim,const Arm& arm) {
    const auto samples=sim.recorded_intervals();
    require(arm.oracle==nullptr && !arm.first_invalid &&
            samples.size()==static_cast<std::size_t>(limit),"no complete live A donor period");
    MotorSchedule donors{};
    for(std::int64_t i=cut;i<limit;++i) {
        const auto k=static_cast<std::size_t>(i-cut);
        const auto& s=*samples[static_cast<std::size_t>(i)];
        const auto& raw=arm.rows.at(k);
        const auto& drive=object(s.channels,"drive");
        const auto& control=object(s.channels,"control");
        const double actual=mandatory(&drive,"motor_torque_nm");
        require(s.interval_id==i && raw.start && raw.end && raw.motor && raw.motor_ctrl &&
                bits(s.time_s,raw.start->time) && bits(s.end_time_s,raw.end->time) &&
                bits(s.end_time_s,s.time_s+dt) && bits(*raw.motor,actual) && actual>0. &&
                sw::is_none(sw::required(control,"motor_torque_nm")) &&
                sw::is_none(sw::required(control,"motor_limit_nm")) &&
                sw::is_none(sw::required(drive,"motor_setpoint_nm")) &&
                sw::is_none(sw::required(drive,"motor_limit_nm")) &&
                !flag(drive,"motor_braking") && model_ok(s) && numeric_ok(s),
                "A donor interval/raw/wire/control differs");
        donors.at(k)={.id=i,.start=s.time_s,.end=s.end_time_s,.torque=actual};
    }
    return donors;
}
void emit_motor_match(const std::filesystem::path& out,const Runtime& a,const Arm& A,
                      const Runtime& b,const Arm& B) {
    const auto ra=a.recorded_intervals(), rb=b.recorded_intervals();
    require(ra.size()==static_cast<std::size_t>(limit) && rb.size()==ra.size(),
            "no complete accounted motor match");
    auto motor=stream(out/"motor-match.tsv");
    motor<<"interval_id\tstart_s\tend_s\tdonor_sha256\tdonor_origin\ttarget_nm"
           "\ta_ctrl_nm\ta_solved_nm\ta_wire_nm\ta_motor_request_nm"
           "\tb_ctrl_nm\tb_solved_nm\tb_wire_nm\tb_motor_request_nm"
           "\tb_motor_limited_request_nm\tb_cap_nm\tb_motor_braking\tmatch\n";
    for(std::int64_t i=cut;i<limit;++i) {
        const auto k=static_cast<std::size_t>(i-cut), ix=static_cast<std::size_t>(i);
        const auto& da=object(ra[ix]->channels,"drive");
        const auto& db=object(rb[ix]->channels,"drive");
        const auto& cb=object(rb[ix]->channels,"control");
        const auto& target=selected_motor(B,i);
        const auto& ae=A.rows.at(k);
        const auto& be=B.rows.at(k);
        const double bw=mandatory(&db,"motor_torque_nm");
        const double aw=mandatory(&da,"motor_torque_nm");
        const double cap=mandatory(&db,"motor_limit_nm");
        const double req=mandatory(&db,"motor_request_nm");
        const double limited=mandatory(&db,"motor_limited_request_nm");
        const bool braking=flag(db,"motor_braking");
        require(ae.motor_ctrl && ae.motor && be.motor_ctrl && be.motor &&
                ra[ix]->interval_id==target.id && rb[ix]->interval_id==target.id &&
                bits(ra[ix]->time_s,target.start) && bits(rb[ix]->time_s,target.start) &&
                bits(ra[ix]->end_time_s,target.end) && bits(rb[ix]->end_time_s,target.end) &&
                bits(*ae.motor,target.torque) && bits(aw,target.torque) &&
                bits(*be.motor_ctrl,target.torque) && bits(*be.motor,target.torque) &&
                bits(cap,target.torque) && bits(mandatory(&cb,"motor_limit_nm"),target.torque) &&
                bits(limited,target.torque) && req>=target.torque && !braking &&
                sw::is_none(sw::required(cb,"motor_torque_nm")) &&
                sw::is_none(sw::required(db,"motor_setpoint_nm")),
                "native motor matching clock/controller latch not established");
        require_motor(B,i,"accounted_wire",bw,true);
        motor<<i<<'\t'<<target.start<<'\t'<<target.end<<'\t'<<donor_hash(target)
             <<"\tlive_A_closed_period\t"<<target.torque<<'\t'<<*ae.motor_ctrl<<'\t'
             <<*ae.motor<<'\t'<<aw<<'\t'<<mandatory(&da,"motor_request_nm")<<'\t'
             <<*be.motor_ctrl<<'\t'<<*be.motor<<'\t'<<bw<<'\t'<<req<<'\t'
             <<limited<<'\t'<<cap<<'\t'<<(braking?1:0)<<"\tbit_exact\n";
    }
    motor.close();
    require(static_cast<bool>(motor),"cannot close motor match receipt");
}
void run(const std::filesystem::path& fixture,const std::filesystem::path& out) {
    require(std::filesystem::is_directory(out) && std::filesystem::is_empty(out),
            "use an empty exclusive result directory");
    require(std::fegetround()==FE_TONEAREST && mj_version()==3012000,"FP or MuJoCo version differs");
    auto b1=std::make_unique<runtime::RuntimeBootstrap>(runtime::read_bootstrap(fixture));
    auto b2=std::make_unique<runtime::RuntimeBootstrap>(runtime::read_bootstrap(fixture));
    for(const auto* b:{b1.get(),b2.get()}) {
        require(b->model.sha256==model_sha && b->state.step==0 && bits(b->config.timestep_s,dt) &&
                b->config.control_period_steps==period && b->config.measurement_decimation==1 &&
                !b->config.async_telemetry && !b->config.strict,"fixture/clock/retention mismatch");
        const auto parse=vread::wire_from_value(b->config.rider_controller,"config.rider_controller");
        const auto& c=sw::object(parse);
        require(sw::string(sw::required(c,"saddle_attachment"))=="pin" &&
                sw::string(sw::required(c,"pedal_attachment"))=="spindle","fixture interfaces differ");
    }
    const auto cfg=vread::wire_from_value(b1->state.runtime,"state.runtime");
    const auto& status=object(sw::object(cfg),"model_status");
    const double max_comp=mandatory(&status,"maximum_compression_fraction");
    const double max_gap=mandatory(&status,"maximum_linkage_error_m");
    Model lookup{engine::load_model_image(b1->model.mjb),mj_deleteModel};
    require(lookup!=nullptr,"fixture MJB load");
    const Ids adr=ids(*lookup);
    (void)shaft_actuator(*lookup,std::nullopt);
    auto a=std::make_unique<Runtime>(std::move(*b1));
    auto b=std::make_unique<Runtime>(std::move(*b2));
    auto arm_a=std::make_unique<Arm>();
    arm_a->label="A";arm_a->alpha=0.;arm_a->oracle=nullptr;
    auto arm_b=std::make_unique<Arm>();
    arm_b->label="B";arm_b->alpha=.625;arm_b->oracle=arm_a.get();
    Arm& A=*arm_a;
    Arm& B=*arm_b;
    runtime::RideControl control;
    control.human_torque_nm=30.;
    for(std::int64_t i=period;i<=cut;i+=period) {
        advance(*a,A,control,i);advance(*b,B,control,i);
    }
    std::ostringstream ap,bp,pa,pb;
    recheck_prefix(*a,adr,out,A,ap,pa);recheck_prefix(*b,adr,out,B,bp,pb);
    const auto as=a->snapshot(), bs=b->snapshot();
    require(as.step==cut && bs.step==cut && as.generation==bs.generation &&
            bits(as.time_s,bs.time_s) && bits_eq(as.integration_state,bs.integration_state) &&
            hash(as.integration_state)==A.next16_state && hash(bs.integration_state)==B.next16_state &&
            A.next16_model==B.next16_model && ap.str()==bp.str() && pa.str()==pb.str(),
            "runtime owners do not share the exact next16 cut");
    for(std::size_t k=0;k<2;++k) require_same(A.ticks.at(k),B.ticks.at(k),true);

    auto w=stream(out/"work.tsv"), cmd=stream(out/"commands.tsv");
    auto poses=stream(out/"pose.tsv"), contacts=stream(out/"contacts.tsv"), efforts=stream(out/"effort.tsv");
    poses<<"arm\tinterval_id\tstart_s\tend_s";
    for(const char* head:{"qpos_start_","qvel_start_","qpos_end_","qvel_end_"})
        for(std::size_t k=0;k<26;++k) poses<<'\t'<<head<<k;
    poses<<'\n';
    contacts<<"arm\tinterval_id\trole\tkind\tnormal_n\ttangent_n\tgap_m\tmoment_nm\tpull_n\thalf_patch_m\n";
    efforts<<"arm\tinterval_id\tpositive_power_w\tshared_budget_exceeded\treasons\n";
    w<<"arm\tinterval_id\tstart_s\tend_s\ttheta_start_rad\ttheta_end_rad\tomega_start_rad_s\tomega_end_rad_s"
       "\tfront_tau_nm\trear_tau_nm\tpedal_tau_nm\tweld_tau_nm\tmotor_tau_nm";
    for(const char* side:{"front","rear"})
        for(const char* mark:{"start","end"})
            w<<'\t'<<side<<"_x_"<<mark<<"_m\t"<<side<<"_z_"<<mark<<"_m\t"
             <<side<<"_vx_"<<mark<<"_mps\t"<<side<<"_vz_"<<mark<<"_mps";
    w<<"\tmodel_valid\tnumerically_valid\treasons\n";
    cmd<<"arm\tinterval_id\tjoint\tselected_prewrite_nm\twritten_ctrl\tsolved_active_nm\n";

    constexpr auto dispatched=limit;
    require(!control.motor_torque_nm && !control.motor_limit_nm,"reference A motor policy changed");
    advance(*a,A,control,dispatched);
    read_rows(w,cmd,poses,contacts,efforts,*a,A,cut,dispatched,adr,max_comp,max_gap);
    require(A.selected && !A.first_invalid,"no closed valid A period for the motor cap");
    B.motor_schedule=live_motor_schedule(*a,A);
    for(std::int64_t i=cut;i<dispatched;++i) {
        const auto& donor=selected_motor(B,i);
        auto b_control=control;
        b_control.motor_limit_nm=donor.torque;
        advance(*b,B,b_control,i+1);
    }
    require(B.selected,"unconsumed B leg intervention");
    const auto& dA=A.rows.front().delivered;
    const auto& dB=B.rows.front().delivered;
    std::size_t delivery_changes=0;
    for(const auto& [name,u]:dA) if(!bits(u,planned(dB,name))) {
        require(leg(name),"solved rider moment changed outside legs at shared cut");
        ++delivery_changes;
    }
    require(dA.size()==9 && dB.size()==9 && delivery_changes>0,"no actual leg moment intervention");
    read_rows(w,cmd,poses,contacts,efforts,*b,B,cut,dispatched,adr,max_comp,max_gap);
    emit_motor_match(out,*a,A,*b,B);
    w.close();cmd.close();poses.close();contacts.close();efforts.close();
    require(static_cast<bool>(w) && static_cast<bool>(cmd) && static_cast<bool>(poses) &&
            static_cast<bool>(contacts) && static_cast<bool>(efforts),"cannot close work outputs");
    auto phases=stream(out/"phase.evidence");
    phases<<"arm\tinterval_id\tstart_s\tnext16_state_sha256\tnext16_model_sha256\tpre_compute_state_sha256"
          "\teffective_model_sha256\tcommand_sha256\tincoming_m0_sha256\toutgoing_m0_sha256"
          "\theld_sha256\tfresh_sha256\tchosen_sha256\tcoast_in_nm\tcoast_out_nm"
          "\tnative_path\texcept_ctrl_sha256\tintegration_model_sha256\n";
    phase(phases,A);phase(phases,B);phases.close();
    require(static_cast<bool>(phases),"cannot close phases");
    auto plans=stream(out/"due-plans.tsv");
    plans<<"arm\tinterval_id\tjoint\theld_nm\tfresh_nm\tchosen_nm\n";
    for(const Arm* arm:{&A,&B})
        for(const std::int64_t i:{8,12,16}) {
            const auto& d=arm->ticks.at(*tick(i));
            for(const auto& [n,x]:d.fresh)
                plans<<arm->label<<'\t'<<i<<'\t'<<n<<'\t'<<planned(d.held,n)<<'\t'
                     <<x<<'\t'<<planned(d.chosen,n)<<'\n';
        }
    plans.close();
    require(static_cast<bool>(plans),"cannot close due plans");
    const auto last=std::min(A.first_invalid.value_or(dispatched),B.first_invalid.value_or(dispatched));
    auto terminal=stream(out/"terminal.tsv");
    terminal<<"dispatched_next\tcommon_valid_end_exclusive\tfirst_invalid_A\tfirst_invalid_B\tstop\tchanged_leg_delivery_count\n"
            <<dispatched<<'\t'<<last<<'\t';
    if(A.first_invalid) terminal<<*A.first_invalid;
    terminal<<'\t';
    if(B.first_invalid) terminal<<*B.first_invalid;
    terminal<<'\t'<<(A.first_invalid || B.first_invalid ? "native_invalid" : "horizon")
            <<'\t'<<delivery_changes<<'\n';
    terminal.close();
    require(static_cast<bool>(terminal),"cannot close terminal");
    std::cout<<"MOTOR_MATCH_OBSERVED cutoff="<<last<<" dispatched_next="<<dispatched
             <<" native_advances="<<(2*dispatched)<<" motor_matches="<<period
             <<" physics_valid="<<(!A.first_invalid && !B.first_invalid ? 1 : 0)<<'\n';
}
} // namespace

int main(int argc,char** argv) {
    if(argc!=3) return 64;
    try {
        run(argv[1],argv[2]);
    } catch(const MotorMismatch& e) {
        try {
            auto out=stream(std::filesystem::path(argv[2])/"motor-stop.tsv");
            out<<"interval_id\tstart_s\tend_s\tphase\ttarget_nm\tobserved_nm\tintegrated\n"
               <<e.donor.id<<'\t'<<e.donor.start<<'\t'<<e.donor.end<<'\t'<<e.phase<<'\t'<<e.donor.torque<<'\t';
            if(std::isfinite(e.observed)) out<<e.observed; else out<<"nonfinite";
            out<<'\t'<<(e.integrated ? 1 : 0)<<'\n';
            out.close();
            require(static_cast<bool>(out),"cannot close exact motor mismatch receipt");
        } catch(const std::exception& write_error) {
            std::cerr<<"MOTOR_MATCH_RECEIPT_ERROR "<<write_error.what()<<'\n';
            return 1;
        }
        std::cerr<<"MOTOR_MATCH_REJECTED interval="<<e.donor.id<<" phase="<<e.phase<<'\n';
        return 2;
    } catch(const std::exception& e) {
        std::cerr<<"MOTOR_MATCH_REJECTED "<<e.what()<<'\n';
        return 1;
    }
    return 0;
}
