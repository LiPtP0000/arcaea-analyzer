#include "arcaea/execution/eda/support_witness.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <cmath>

namespace arcaea::schedule::eda {
namespace {
judgment::Point at(const json &c,double t){
  const auto &p=c.at("path");
  auto b=std::upper_bound(p.begin(),p.end(),t,[](double u,const json &k){return u<k.at("timeMs").get<double>();});
  if(b==p.begin())return b->at("point").get<judgment::Point>();
  if(b==p.end())return p.back().at("point").get<judgment::Point>();
  auto a=std::prev(b);double f=(t-a->at("timeMs").get<double>())/(b->at("timeMs").get<double>()-a->at("timeMs").get<double>());
  auto x=a->at("point").get<judgment::Point>(),y=b->at("point").get<judgment::Point>();
  return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};
}
struct Slice {
  double time;
  std::vector<std::pair<const json*,int>> contacts;
  std::vector<bool> holds;
  std::set<int> released;
};
}
struct SupportTrace::Impl:TimelineObserver {
  const judgment::Source &source;
  std::vector<const json*> contacts;
  std::vector<Slice> slices;
  json report,invocations;
  explicit Impl(const judgment::Source &s,const json &plan):source(s){
    for(const auto &c:plan.at("contacts"))if(!c.at("path").empty()&&c.at("endMs").get<double>()>c.at("startMs").get<double>())contacts.push_back(&c);
    std::sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
    report=replay_timeline_observed(s,contacts,*this);
    invocations=witnessed_technique_invocations(s,plan,{{"judgmentHits",report.at("judgmentHits")},{"timelineAudit",report}});
  }
  void on_frame(const TimelineFrameView &frame) override {
    std::vector<std::pair<const json*,int>> actual;
    for(const auto &c:frame.contacts)actual.emplace_back(&c.record,c.color);
    if(slices.empty()||actual!=slices.back().contacts||frame.hold_started!=slices.back().holds||frame.released_colors!=slices.back().released)
      slices.push_back({frame.time,std::move(actual),frame.hold_started,frame.released_colors});
  }
  bool eligible(std::size_t index,const json &c,double time,bool window) const {
    if(slices.empty())return false;
    const auto &tick=source.ticks.at(index);const auto &o=source.objects[tick.object];
    if(window){bool found=false;for(auto w:source.windows(tick))if(time>=w[0]-1e-7&&time<=w[1]+1e-7)found=true;if(!found)return false;}
    if(time<c.at("startMs").get<double>()||time>=c.at("endMs").get<double>()||!source.accepts(o,at(c,time),time))return false;
    auto state=std::upper_bound(slices.begin(),slices.end(),time,[](double t,const Slice &s){return t<s.time;});
    if(state==slices.begin())return false;--state;
    auto active=std::find_if(state->contacts.begin(),state->contacts.end(),[&](auto v){return v.first==&c;});
    if(active==state->contacts.end())return false;
    if(o.kind=="hold")return state->holds.at(tick.object);
    if(o.kind!="arc")return false;
    const int color=int(o.arc.color);
    if(!state->released.count(color)&&active->second!=color)return false;
    const auto required=required_arc_hand(color);const std::string finger=c.at("finger");
    return state->released.count(color)||required.empty()||finger.substr(0,1)==required||invoked_arc_hand(invocations,o.id,finger,time);
  }
};
SupportTrace::SupportTrace(const judgment::Source &s,const json &plan):impl_(std::make_shared<Impl>(s,plan)){}
const json &SupportTrace::native_report() const{return impl_->report;}
bool SupportTrace::hold_activated(std::size_t object) const{return !impl_->slices.empty()&&impl_->slices.back().holds.at(object);}
bool SupportTrace::eligible(std::size_t tick,const json &c,double time,bool window) const{return impl_->eligible(tick,c,time,window);}
SupportWitness SupportTrace::best(std::size_t index,double radius,double sufficient,const std::string &fixed_contact,bool phase_check) const {
  const auto &s=impl_->source;const auto &tick=s.ticks.at(index);const auto &o=s.objects[tick.object];
  SupportWitness best,hint;
  double hint_area=-1;
  if(o.kind=="tap"||o.kind=="sky"){
    for(const auto &h:impl_->report.at("judgmentHits"))if(h.at("judgment")==tick.id)
      for(auto c:impl_->contacts)if(c->at("id")==h.at("contact")&&(fixed_contact.empty()||c->at("id")==fixed_contact)){
        double t=h.at("timeMs");return {touch_area_stability(s,o,at(*c,t),t,radius),t,c->at("id"),c->at("finger"),true};
      }
    return best;
  }
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const bool moving=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1);
  for(auto c:impl_->contacts){
    if(!fixed_contact.empty()&&c->at("id")!=fixed_contact)continue;
    const double down=c->at("startMs"),up=c->at("endMs");
    const bool sustained=moving&&std::min(o.end,up)-std::max(o.time,down)>=phase;
    auto evaluate=[&](double t){
      if(!eligible(index,*c,t))return;
      double value=touch_area_stability(s,o,at(*c,t),t,radius);
      bool phase_eligible=true;
      if(sustained&&phase_check)for(double side:{t-phase,t+phase})if(s.present(o,side)&&side>=down&&side<up){
        phase_eligible=eligible(index,*c,side,false)&&phase_eligible;
        value=std::min(value,touch_area_stability(s,o,at(*c,side),side,radius));
      }
      // Keep an explicitly uncertified geometric hint for a future ECO. A
      // failed proof must still identify the useful physical repair clock.
      if(value>hint_area){hint_area=value;hint={0,t,c->at("id"),c->at("finger"),false};}
      if(!phase_eligible)return;
      if(!best.eligible||value>best.stability){best={value,t,c->at("id"),c->at("finger"),true};}
    };
    for(auto w:s.windows(tick)){
      double lo=std::max(w[0],down),hi=std::min(w[1],std::nextafter(up,down));if(lo>hi)continue;
      evaluate(lo);if(best.stability>=sufficient)return best;
      evaluate(hi);if(best.stability>=sufficient)return best;
      for(const auto &k:c->at("path")){double t=k.at("timeMs");if(t>=lo&&t<=hi)evaluate(t);if(best.stability>=sufficient)return best;}
      for(const auto &state:impl_->slices)if(state.time>=lo&&state.time<=hi){evaluate(state.time);if(best.stability>=sufficient)return best;}
      for(double t=lo+4;t<hi;t+=4){evaluate(t);if(best.stability>=sufficient)return best;}
    }
  }
  return best.eligible?best:hint;
}
}
