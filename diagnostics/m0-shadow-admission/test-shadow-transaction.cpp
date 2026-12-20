#include "shadow_transaction_v2.hpp"
#include <array>
#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {
using namespace shadow_m0;
void check(bool pass, std::string_view what) {
    if (!pass) { std::cerr << "FAIL " << what << '\n'; std::exit(1); }
    std::cout << "OK " << what << '\n';
}
Authority authority(std::int64_t tick) {
    constexpr std::array names{"torso", "shoulder_l", "elbow_l", "shoulder_r", "elbow_r",
        "hip_f", "knee_f", "hip_r", "knee_r"};
    Plan stock;
    for (std::size_t k=0; k<names.size(); ++k)
        stock.emplace_back(names[k],k==0 ? -0.0 : static_cast<double>(k));
    return {.tick=tick,.digest=hash("state-"+std::to_string(tick)),.stock=std::move(stock),
        .measured_selected_seal={},.coast_in=-0.0,.coast_fresh=1.0};
}
std::unique_ptr<Packet> proposal(Authority& a, std::uint64_t prior, Mode mode) {
    auto p=std::make_unique<Packet>();
    p->tick=a.tick; p->authority=a.digest; p->prior_epoch=prior; p->epoch=prior+1;
    p->mode=mode; p->alpha=mode==Mode::nominal ? 1.0 : 0.5;
    p->chosen=a.stock; p->coast=mode==Mode::nominal ? a.coast_fresh : a.coast_in;
    p->margin_n=-21.; p->crank_nm=4.; p->measured_ok=true;
    for (std::size_t k=0; k<p->chosen.size(); ++k) {
        auto& [n,u]=p->chosen[k];
        if(mode==Mode::restricted && k>=5) u *= 0.5;
        constexpr double speed=.125;
        p->terms.push_back({.name=n,.stock_nm=a.stock[k].second,.chosen_nm=u,.ctrl=u,
            .delivered_nm=u,.speed_rad_s=speed,.positive_w=std::max(u*speed,0.),.write_clipped=false});
    }
    p->seal=seal_of(*p);
    a.measured_selected_seal=p->seal;
    return p;
}
struct Snapshot { const Packet* pointer; std::uint64_t epoch; std::string seal; };
Snapshot snapshot(const Ledger& l) { return {l.last(),l.epoch(),l.last() ? seal_of(*l.last()) : ""}; }
bool unchanged(const Ledger& l,const Snapshot& x) {
    const auto now=snapshot(l);
    return now.pointer==x.pointer && now.epoch==x.epoch && now.seal==x.seal;
}
}
int main() {
    Ledger l;
    auto nominal=authority(12);
    check(l.commit(proposal(nominal,0,Mode::nominal),&nominal,0)==Status::nominal && l.epoch()==1,
          "nominal packet committed atomically");
    auto restricted=authority(16);
    const auto approved=proposal(restricted,1,Mode::restricted);
    const auto first=snapshot(l);
    const auto malformed= [&](auto mutate,std::string_view note) {
        auto p=std::make_unique<Packet>(*approved);
        mutate(*p); p->seal=seal_of(*p);
        check(l.commit(std::move(p),&restricted,1)==Status::authority_mismatch && unchanged(l,first),note);
    };
    malformed([](auto& p){p.terms.at(5).chosen_nm+=1.;},"resealed selected plan/term mismatch rejected");
    malformed([](auto& p){auto& t=p.terms.at(5); t.delivered_nm+=1.;
        t.positive_w=std::max(t.delivered_nm*t.speed_rad_s,0.);},
        "resealed observations cannot replace measured packet");
    malformed([](auto& p){p.coast=+0.0;},"restricted coast preserves incoming signed zero");
    check(l.commit(std::make_unique<Packet>(*approved),nullptr,1)==Status::authority_mismatch && unchanged(l,first),
          "missing authority does not publish");
    check(l.commit(std::make_unique<Packet>(*approved),&restricted,0)==Status::authority_mismatch && unchanged(l,first),
          "stale expected epoch does not publish");
    check(l.commit(std::make_unique<Packet>(*approved),&restricted,1)==Status::restricted && l.epoch()==2 &&
          l.last()->seal==approved->seal && l.last()->coast && eq(*l.last()->coast,-0.0),
          "restricted vector, terms and frozen coast are one packet");
    const auto second=snapshot(l);
    check(l.commit(std::make_unique<Packet>(*approved),&restricted,2)==Status::authority_mismatch && unchanged(l,second),
          "same-tick replay does not publish");
    const auto no=authority(20);
    check(l.commit(nullptr,&no,2)==Status::no_feasible && unchanged(l,second),
          "no feasible observation leaves whole previous packet unchanged");
}
