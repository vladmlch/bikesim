#pragma once
#include "io/hash.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace shadow_m0 {
using Plan=std::vector<std::pair<std::string,double>>;
enum class Mode { nominal, restricted };
enum class Status { nominal, restricted, no_feasible, authority_mismatch };
inline const char* text(Status s) {
    switch(s) {
    case Status::nominal: return "ACCEPTED/NOMINAL";
    case Status::restricted: return "ACCEPTED/RESTRICTED";
    case Status::no_feasible: return "NO_FEASIBLE";
    case Status::authority_mismatch: return "AUTHORITY_MISMATCH";
    }
    return "AUTHORITY_MISMATCH";
}
inline bool eq(double a,double b) {
    return std::bit_cast<std::uint64_t>(a)==std::bit_cast<std::uint64_t>(b);
}
inline bool eq(std::optional<double> a,std::optional<double> b) {
    return a.has_value()==b.has_value() && (!a || eq(*a,*b));
}
inline void add(std::string& s,const std::string& x) {
    s+=std::to_string(x.size())+':'+x;
}
inline void add(std::string& s,double x) {
    add(s,std::to_string(std::bit_cast<std::uint64_t>(x)));
}
inline void add(std::string& s,std::optional<double> x) {
    add(s,std::string(x ? "some" : "none"));
    if(x) add(s,*x);
}
inline std::string hash(const std::string& s) {
    return bike::io::sha256(std::as_bytes(std::span<const char>{s.data(),s.size()}));
}
struct Authority {
    std::int64_t tick=-1;
    std::string digest;
    Plan stock;
    std::optional<std::string> measured_selected_seal;
    std::optional<double> coast_in,coast_fresh;
};
struct Term {
    std::string name;
    double stock_nm=0.,chosen_nm=0.,ctrl=0.,delivered_nm=0.,speed_rad_s=0.,positive_w=0.;
    bool write_clipped=false;
};
struct Packet {
    std::int64_t tick=-1;
    std::uint64_t prior_epoch=0,epoch=0;
    std::string authority;
    Mode mode=Mode::nominal;
    double alpha=0.;
    Plan chosen;
    std::vector<Term> terms;
    std::optional<double> coast;
    double margin_n=0.,crank_nm=0.;
    bool measured_ok=false;
    std::string seal;
};

inline std::string seal_of(const Packet& p) {
    std::string s="BikeSim::shadow-m0/v1:";
    add(s,std::to_string(p.tick));
    add(s,std::to_string(p.prior_epoch));
    add(s,std::to_string(p.epoch));
    add(s,p.authority);
    add(s,std::string(p.mode==Mode::nominal ? "nominal" : "restricted"));
    add(s,p.alpha);
    add(s,p.coast);
    add(s,p.margin_n);
    add(s,p.crank_nm);
    add(s,std::string(p.measured_ok ? "measured" : "missing"));
    add(s,std::to_string(p.chosen.size()));
    for(const auto& [n,v]:p.chosen) { add(s,n); add(s,v); }
    add(s,std::to_string(p.terms.size()));
    for(const auto& t:p.terms) {
        add(s,t.name);
        add(s,t.stock_nm); add(s,t.chosen_nm); add(s,t.ctrl); add(s,t.delivered_nm);
        add(s,t.speed_rad_s); add(s,t.positive_w);
        add(s,std::string(t.write_clipped ? "clipped" : "unchanged"));
    }
    return hash(s);
}
inline bool digest_shape(const std::string& s) {
    return s.size()==64 && std::ranges::all_of(s,[](char x){
        return (x>='0' && x<='9') || (x>='a' && x<='f');
    });
}
class Ledger {
public:
    const Packet* last() const noexcept { return value_.get(); }
    std::uint64_t epoch() const noexcept { return value_ ? value_->epoch : 0U; }
    Status commit(std::unique_ptr<Packet> p,const Authority* current,std::uint64_t expected) {
        if(!current || current->tick<0 || !digest_shape(current->digest) || expected!=epoch() ||
           (value_ && current->tick<=value_->tick))
            return Status::authority_mismatch;
        if(!p) return current->measured_selected_seal ? Status::authority_mismatch : Status::no_feasible;
        if(!p->measured_ok || p->tick!=current->tick || p->authority!=current->digest ||
           (value_ && p->tick<=value_->tick) || expected==std::numeric_limits<std::uint64_t>::max() ||
           expected!=p->prior_epoch || p->epoch!=expected+1U ||
           p->chosen.size()!=9 || p->terms.size()!=9 || current->stock.size()!=9 ||
           !std::isfinite(p->crank_nm) || !(p->crank_nm>0.) ||
           !std::isfinite(p->margin_n) || p->margin_n>-15.0 ||
           p->seal!=seal_of(*p))
            return Status::authority_mismatch;
        const bool nominal=p->mode==Mode::nominal;
        if(nominal ? !eq(p->alpha,1.) : !(p->alpha>=0. && p->alpha<1.))
            return Status::authority_mismatch;
        if(!eq(p->coast,nominal ? current->coast_fresh : current->coast_in) ||
           (p->coast && !std::isfinite(*p->coast)))
            return Status::authority_mismatch;
        for(std::size_t k=0;k<p->chosen.size();++k) {
            const auto& t=p->terms[k];
            const auto& pick=p->chosen[k];
            const auto& stock=current->stock[k];
            if(pick.first!=t.name || stock.first!=t.name || !eq(pick.second,t.chosen_nm) ||
               !eq(stock.second,t.stock_nm) || (nominal && !eq(pick.second,stock.second)) ||
               !std::isfinite(t.stock_nm) || !std::isfinite(t.chosen_nm) ||
               !std::isfinite(t.ctrl) || !std::isfinite(t.delivered_nm) ||
               !std::isfinite(t.speed_rad_s) || !std::isfinite(t.positive_w) ||
               !eq(t.positive_w,std::max(t.delivered_nm*t.speed_rad_s,0.)) ||
               t.write_clipped==eq(t.chosen_nm,t.ctrl))
                return Status::authority_mismatch;
        }
        if(!current->measured_selected_seal || p->seal!=*current->measured_selected_seal)
            return Status::authority_mismatch;
        value_.swap(p);
        return nominal ? Status::nominal : Status::restricted;
    }
private:
    std::unique_ptr<Packet> value_;
};
} // namespace shadow_m0
