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
constexpr std::int64_t horizon = 1280, control_steps = 4;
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
std::array<double,3> axis(const mjModel& m,const mjData& d,const char* name) {
    const int body=model_access::resolve_id(&m,mjOBJ_BODY,name);
    const auto mat=model_access::readonly_buffer(d.xmat,9*m.nbody);
    const auto r=mat.subspan(static_cast<std::size_t>(body)*9,9);
    return {r[2],r[5],r[8]};
}
std::array<double,3> force(const mjModel& m,const mjData& d,const char* key) {
    rider::EqualityReactions reaction{&m};
    const int eq=model_access::resolve_id(&m,mjOBJ_EQUALITY,key);
    const auto rows=reaction.rows_of(&d,eq);
    const auto f=reaction.force_on_rider(&d,eq);
    require(rows.size()==3 && f.size()==3,"probe equality missing");
    return {f[0],f[1],f[2]};
}
double projection(const std::array<double,3>& v,const std::array<double,3>& a) {
    const auto n=blas::ddot(3,v.data(),1,a.data(),1);
    require(std::isfinite(n),"probe force nonfinite");
    return n;
}
struct Response {
    std::array<double,4> n{};
    std::size_t nonzero=0;
    std::vector<double> nonrider, acceleration;
};
Response evaluate(const Tick& t,bool enabled) {
    Model m{mj_copyModel(nullptr,t.m.get()),mj_deleteModel};
    require(m!=nullptr,"fork model");
    Data d{engine::make_data(m.get()),mj_deleteData};
    require(d && mj_copyData(d.get(),m.get(),t.d.get())==d.get(),"fork data");
    const auto whole=state(*t.m,*t.d,integration);
    require(same(whole,state(*m,*d,integration)),"fork start state differs");
    constexpr int except=integration & ~static_cast<int>(mjSTATE_CTRL);
    constexpr int pv=mjSTATE_TIME|mjSTATE_QPOS|mjSTATE_QVEL;
    const auto others=state(*t.m,*t.d,except), before=state(*t.m,*t.d,pv);
    auto c=std::make_unique<rider::SpindleController>(m.get(),t.pose,t.config,t.crank_length);
    c->restore(t.controller);
    auto cmd=t.command; cmd.enabled=enabled;
    auto u=c->compute(d.get(),cmd,t.advance,t.dt,t.steady,t.support,t.recovery,t.sensed);
    require(c->command_enabled()==enabled && same(whole,state(*m,*d,integration)),
            "M0 changed prepared input or command gate");
    c->write(d.get(),u);
    require(same(others,state(*m,*d,except)),"non-control field changed");
    Response out;
    const auto cv=model_access::readonly_buffer(d->ctrl,m->nu);
    std::vector<bool> rider(cv.size(),false);
    for(const auto& j:c->joints()) {
        model_access::require_id(j.actuator_id,m->nu,"rider actuator");
        const auto ix=static_cast<std::size_t>(j.actuator_id);
        require(!rider[ix] && std::isfinite(cv[ix]),"rider ctrl identity");
        rider[ix]=true;
        if(cv[ix]!=0.) ++out.nonzero;
    }
    for(std::size_t i=0;i<cv.size();++i) if(!rider[i]) out.nonrider.push_back(cv[i]);
    engine::forward_skip(m.get(),d.get());
    require(same(before,state(*m,*d,pv)),"probe advanced q/v/time");
    require(d->warning[mjWARN_BADQPOS].number==0 && d->warning[mjWARN_BADQVEL].number==0 &&
            d->warning[mjWARN_BADQACC].number==0,"probe engine state warning");
    const auto qacc=model_access::readonly_buffer(d->qacc,m->nv);
    out.acceleration.assign(qacc.begin(),qacc.end());
    require(std::ranges::all_of(out.acceleration,[](double x){return std::isfinite(x);}),
            "probe acceleration nonfinite");
    const auto f=force(*m,*d,"connect_foot_front"), r=force(*m,*d,"connect_foot_rear");
    const auto a=axis(*m,*d,"frame");
    out.n={projection(f,a),projection(r,a),projection(f,axis(*m,*d,"rider_foot_front")),
           projection(r,axis(*m,*d,"rider_foot_rear"))};
    require(same(whole,state(*t.m,*t.d,integration)),"source mutated by probe");
    return out;
}
void probe(std::ostream& out,const Event& e) {
    require(e.tick && e.tick->command.enabled,"missing actual due call");
    const auto& t=*e.tick;
    const auto i=ids(*t.m);
    auto v=model_access::readonly_buffer(t.d->qvel,t.m->nv);
    require(v[i.root]>=.10 && std::abs(v[i.crankv])>=1.,"event due call not moving");
    const auto a=evaluate(t,true), b=evaluate(t,false);
    require(same(a.nonrider,b.nonrider) && a.nonzero>0 && b.nonzero==0,"probe actuation contrast");
    require(!same(a.acceleration,b.acceleration),"probe acceleration unchanged");
    const auto st=state(*t.m,*t.d,integration);
    const auto digest=bike::io::sha256(std::as_bytes(std::span{st}));
    out<<"phase\tbranch\tdue_interval\tcross_interval\ttime_s\troot_vx\tcrank_rate_rad_s\tstate_sha256\t"
          "drive_request_nm\tnonzero_rider_ctrl\tfront_frame_n\trear_frame_n\tfront_local_n\trear_local_n\n";
    for(const auto* r:{&a,&b}) {
        out<<"control_tick_pre_compute_zero_time" <<'\t'<<(r==&a?"enabled":"disabled")
           <<'\t'<<t.interval<<'\t'<<e.crossing<<'\t'<<t.d->time<<'\t'<<v[i.root]<<'\t'<<v[i.crankv]
           <<'\t'<<digest<<'\t'<<t.command.mean_crank_torque_nm<<'\t'<<r->nonzero;
        for(double n:r->n) out<<'\t'<<n;
        out<<'\n';
    }
    out.flush();
    require(static_cast<bool>(out),"probe output write");
}

void run(const char* fixture,const char* accepted,const char* contrast) {
    const auto b=std::make_unique<runtime::RuntimeBootstrap>(runtime::read_bootstrap(fixture));
    require(b->model.sha256==model_sha && b->state.step==0 && b->config.timestep_s==rig_dt &&
            b->config.control_period_steps==control_steps &&
            b->config.measurement_decimation==1 && !b->config.async_telemetry,
            "fixture/clock/retention mismatch");
    Model lookup{engine::load_model_image(b->model.mjb),mj_deleteModel};
    require(lookup!=nullptr,"lookup model");
    const auto i=ids(*lookup);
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
    std::string reason="target";
    std::int64_t known=0;
    auto consume=[&] {
        const auto rows=runtime->recorded_intervals();
        while(count<rows.size()) {
            require(rows[count]!=nullptr && rows[count]->interval_id==static_cast<std::int64_t>(count),
                    "accepted prefix missing or duplicated");
            auto row=record(out,*rows[count++],i);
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
    std::ofstream p(contrast,std::ios::out|std::ios::trunc);
    require(static_cast<bool>(p),"probe file open");
    p<<std::setprecision(std::numeric_limits<double>::max_digits10);
    probe(p,*event);
    std::cout<<"PASS moving accepted support reversal and same-call M0 zero-time pair\n";
}
} // namespace

int main(int argc,char** argv) {
    if(argc!=4) return 2;
    try {
        run(argv[1],argv[2],argv[3]);
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"FAIL "<<e.what()<<'\n';
        return 1;
    }
}
