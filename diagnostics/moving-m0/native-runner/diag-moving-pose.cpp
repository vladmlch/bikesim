// Real stock BikeSim motion and a detached M0 comparison at a due tick.
#include "moving_observer.hpp"
#include "cblas_abi.hpp"
#include "engine_call.hpp"
#include "io/hash.hpp"
#include "model_access.hpp"
#include "rider/equality_reactions.hpp"
#include "rider/state_codec.hpp"
#include "runtime/runtime.hpp"
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <deque>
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

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
constexpr std::int64_t horizon = 296, control_steps = 4;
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
constexpr int integration = static_cast<int>(mjSTATE_INTEGRATION);
std::vector<double> state(const mjModel& m, const mjData& d, int mask) {
    const auto n = engine::state_size(&m, mask);
    require(n > 0 && n <= 1024, "unexpected state width");
    std::vector<double> x(static_cast<std::size_t>(n));
    engine::get_state(&m, &d, x.data(), mask);
    require(std::ranges::all_of(x, [](double y){return std::isfinite(y);}), "nonfinite state");
    return x;
}
bool same(std::span<const double> x, std::span<const double> y) {
    return std::ranges::equal(x,y,[](double a,double b){
        return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
    });
}
struct Tick {
    std::int64_t interval;
    Model m{nullptr,mj_deleteModel};
    Data d{nullptr,mj_deleteData};
    rider::SpindlePose pose;
    rider::SpindleConfig config;
    rider::SpindleController::State controller;
    rider::RiderCommand command;
    bool advance, steady, recovery;
    double dt;
    double crank_length;
    std::array<bool,4> support;
    std::optional<double> sensed;
};
std::deque<std::shared_ptr<Tick>> recent;
std::exception_ptr capture_error;
bool arm_capture = false;
std::optional<rider::SpindlePose> pose;
double crank_length=0.;
std::shared_ptr<const Tick> at_tick(std::int64_t step) {
    for (auto i = recent.rbegin(); i != recent.rend(); ++i)
        if ((*i)->interval <= step && step-(*i)->interval < control_steps) return *i;
    return {};
}
} // namespace

void moving_m0::capture(std::int64_t interval, const mjModel* m, const mjData* d,
    const rider::SpindleController& ctrl, const rider::RiderCommand& command,
    bool advance, double dt, bool steady, const std::array<bool,4>& support,
    bool recovery, std::optional<double> sensed) noexcept {
    if (!arm_capture || capture_error || !advance) return;
    try {
        require(pose.has_value() && interval % control_steps == 0 && !steady &&
                ctrl.spindle() && ctrl.solver_mode()==rider::SpindleSolverMode::m0,
                "unexpected captured controller phase");
        auto t=std::make_shared<Tick>();
        t->m.reset(mj_copyModel(nullptr,m));
        require(t->m && t->m.get()!=m,"copy model");
        t->d.reset(engine::make_data(t->m.get()));
        require(t->d && mj_copyData(t->d.get(),t->m.get(),d)==t->d.get() &&
                t->d->qpos!=d->qpos && t->d->ctrl!=d->ctrl, "copy data");
        require(same(state(*m,*d,integration),state(*t->m,*t->d,integration)),
                "capture changed integration snapshot");
        t->interval=interval; t->pose=*pose; t->config=ctrl.config(); t->controller=ctrl.state();
        t->command=command; t->advance=advance; t->steady=steady; t->recovery=recovery;
        t->dt=dt; t->crank_length=crank_length; t->support=support; t->sensed=sensed;
        recent.push_back(std::move(t));
        while(recent.size()>2) recent.pop_front();
    } catch (...) {
        capture_error=std::current_exception();
    }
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
struct Event {
    std::int64_t left_last, crossing, right_first, right_last;
    int sign;
    std::shared_ptr<const Tick> tick;
};
class Detector {
    int stable_=0, sign_=0;
    int streak_=0;
    std::int64_t left_=-1, crossing_=-1;
    std::shared_ptr<const Tick> due_;
public:
    std::optional<Event> feed(const Row& r) {
        if(!r.moving()) {
            stable_=0;sign_=0;streak_=0;left_=-1;crossing_=-1;due_.reset();
            return {};
        }
        const int raw=r.diff()>0. ? 1 : r.diff()<0. ? -1 : 0;
        const int sign=std::abs(r.diff())>=5. ? raw : 0;
        if(!sign) {sign_=0;streak_=0;}
        else if(sign!=sign_) {sign_=sign;streak_=1;}
        else ++streak_;
        if(stable_ && raw==-stable_ && crossing_<0) {
            crossing_=r.id; due_=at_tick(r.id);
        }
        if(streak_<3) return {};
        if(stable_ && sign_!=stable_ && crossing_>=0 && r.id-2-left_-1<=96) {
            return Event{left_,crossing_,r.id-2,r.id,sign_,due_};
        }
        stable_=sign_; left_=r.id;crossing_=-1;due_.reset();
        return {};
    }
};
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
void joint_meta(std::ostream& out,const mjModel& m) {
    out<<"name\tqpos_adr\tqvel_adr\n";
    const auto q=model_access::readonly_buffer(m.jnt_qposadr,m.njnt);
    const auto v=model_access::readonly_buffer(m.jnt_dofadr,m.njnt);
    const auto species=model_access::readonly_buffer(m.jnt_type,m.njnt);
    for(std::size_t k=0;k<q.size();++k) {
        const char* name=mj_id2name(&m,mjOBJ_JOINT,static_cast<int>(k));
        require(name && (species[k]==mjJNT_HINGE || species[k]==mjJNT_SLIDE),
                "expected named one-coordinate joints");
        model_access::require_id(q[k],m.nq,"qpos metadata");
        model_access::require_id(v[k],m.nv,"qvel metadata");
        out<<name<<'\t'<<q[k]<<'\t'<<v[k]<<'\n';
    }
    out.flush();
    require(static_cast<bool>(out),"joint metadata write");
}
void run(const char* fixture,const char* accepted,const char* rider_pose,const char* joint_names) {
    const auto b=std::make_unique<runtime::RuntimeBootstrap>(runtime::read_bootstrap(fixture));
    require(b->model.sha256==model_sha && b->state.step==0 && b->config.timestep_s==rig_dt &&
            b->config.control_period_steps==control_steps &&
            b->config.measurement_decimation==1 && !b->config.async_telemetry,
            "fixture/clock/retention mismatch");
    Model lookup{engine::load_model_image(b->model.mjb),mj_deleteModel};
    require(lookup!=nullptr,"lookup model");
    const auto i=ids(*lookup);
    std::ofstream joints(joint_names,std::ios::out|std::ios::trunc);
    require(static_cast<bool>(joints),"joint metadata open");
    joint_meta(joints,*lookup);
    crank_length=b->config.geometry.crank_length_m;
    pose=rider::decode_spindle_pose(b->config.geometry.pose,"config.geometry.pose");
    auto runtime=std::make_unique<runtime::NativeRideRuntime>(std::move(*b));
    std::ofstream out(accepted,std::ios::out|std::ios::trunc);
    require(static_cast<bool>(out),"accepted file open");
    out<<std::setprecision(std::numeric_limits<double>::max_digits10);
    out<<"interval_id\tstart_s\tend_s\troot_vx\tcrank_phase_rad\tcrank_rate_rad_s\t"
         "front_frame_n\trear_frame_n\tfront_local_n\trear_local_n\tfront_gap_m\trear_gap_m\t"
         "saddle_frame_n\tsaddle_local_n\tsaddle_gap_m\tgrip_left_pull_n\tgrip_right_pull_n\t"
         "front_tire_load_n\trear_tire_load_n\tmotor_torque_nm\tshift_active\n";
    runtime::RideControl input; input.human_torque_nm=30.;
    Detector detector;
    std::optional<Event> event;
    std::size_t count=0;
    arm_capture=true;
    std::ofstream poses(rider_pose,std::ios::out|std::ios::trunc);
    require(static_cast<bool>(poses),"pose trace open");
    poses<<std::setprecision(std::numeric_limits<double>::max_digits10);
    poses<<"interval_id\tstart_s\tend_s";
    for(unsigned n=0;n<26;++n) poses<<"\tqpos_"<<n;
    for(unsigned n=0;n<26;++n) poses<<"\tqvel_"<<n;
    poses<<"\tmodel_valid\tfirst_violation_interval\tfirst_violation_reasons\n";
    std::string reason="target";
    std::int64_t known=0;
    auto consume=[&] {
        const auto rows=runtime->recorded_intervals();
        while(count<rows.size()) {
            require(rows[count]!=nullptr && rows[count]->interval_id==static_cast<std::int64_t>(count),
                    "accepted prefix missing or duplicated");
            auto row=record(out,*rows[count],i);
            pose_row(poses,*rows[count]);
            ++count;
            if(!event) event=detector.feed(row);
        }
    };
    for(std::int64_t k=control_steps;k<=horizon;k+=control_steps) {
        const auto got=runtime->advance(k,input,0.,0.,5.);
        known=got.step;
        if(got.reason!="target") {
            reason=got.outcome.value_or(got.reason);
            runtime->flush();
        }
        consume();
        if(event) {
            arm_capture=false;
            if(known>=event->right_last+1+control_steps) break;
        }
        if(got.reason!="target") break;
    }
    arm_capture=false;
    require(static_cast<std::int64_t>(count)==known,"retained/accounted step mismatch");
    std::cout<<"runtime=NativeRideRuntime retained="<<count<<" end_reason="<<reason
             <<" physics_step="<<known<<'\n';
    if(!event) {
        std::cout<<"NO_EVENT under preregistered horizon/flanks/speed\n";
        return;
    }
    std::cout<<"EVENT left_last="<<event->left_last<<" cross="<<event->crossing
             <<" right_first="<<event->right_first<<" right_last="<<event->right_last
             <<" new_lead="<<(event->sign>0 ? "front" : "rear")<<'\n';
    if(!event->tick && capture_error) std::rethrow_exception(capture_error);
    require(event->tick!=nullptr,"due call missing");
    const auto& t=*event->tick;
    const auto st=state(*t.m,*t.d,integration);
    const auto digest=bike::io::sha256(std::as_bytes(std::span{st}));
    std::cout<<"DUE interval="<<t.interval<<" state_sha256="<<digest<<'\n'
             <<"PASS moving accepted support reversal and companion pose trace; no detached solve\n";
}
} // namespace

int main(int argc,char** argv) {
    if(argc!=5) return 2;
    try {
        run(argv[1],argv[2],argv[3],argv[4]);
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"FAIL "<<e.what()<<'\n';
        return 1;
    }
}
