#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_windows.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/arc_clock_phases.hpp"
#include "arcaea/execution/invocations.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda::eco_detail {
using namespace pnr_detail;
// Exact same-hand non-regression ruler, with the same pair/clock/integration
// order as execution_ergonomics. Probe admission needs these three scalars,
// not its unrelated whole-chart crossing and motion ledgers.
json gate_same_hand_geometry(const json &plan){
  if(plan.contains("report"))for(const auto &e:plan.at("report").at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E005")return nullptr;
  std::vector<const json*> contacts;for(const auto &c:plan.at("contacts"))contacts.push_back(&c);
  std::stable_sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  std::vector<const json*> active;double coordination=0,exposure=0,peak=0;
  for(auto c:contacts){double start=c->at("startMs");active.erase(std::remove_if(active.begin(),active.end(),[&](auto a){return a->at("endMs").template get<double>()<=start;}),active.end());
    for(auto a:active){if(a->at("finger").template get<std::string>()[0]!=c->at("finger").template get<std::string>()[0])continue;
      double end=std::min(a->at("endMs").template get<double>(),c->at("endMs").template get<double>());if(end<=start)continue;
      coordination+=(end-start)/1000.;std::vector<double> knots{start,end};
      for(auto contact:{a,c})for(const auto &k:contact->at("path")){double t=k.at("timeMs");if(t>start&&t<end)knots.push_back(t);}
      std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
      Point previous{};double previous_time=start;
      for(std::size_t i=0;i<knots.size();++i){double t=knots[i];auto x=at(*a,t),y=at(*c,t);Point d{x[0]-y[0],x[1]-y[1]};double square=d[0]*d[0]+d[1]*d[1];peak=std::max(peak,std::sqrt(square));
        if(i)exposure+=(t-previous_time)/3000.*(previous[0]*previous[0]+previous[1]*previous[1]+previous[0]*d[0]+previous[1]*d[1]+square);
        previous=d;previous_time=t;
      }
    }active.push_back(c);
  }
  return {{"sameHandPairSeconds",coordination},{"squaredSpanCoordinateSeconds",exposure},{"peakSpanCoordinates",peak}};
}

Reference reference(const Source &s,const json &p,json report,const Necessity &necessity){
  Reference out;out.contacts=p.at("contacts");out.report=std::move(report);auto checked=p;checked["report"]=out.report;
  // Every candidate/probe compares with the same immutable reference ledger.
  // Build its identities once instead of re-sorting and serializing it at
  // every nominal/probe admission, including strict ECO input identities.
  out.hit_ids=hits(out.report);out.risk_ids=risks(out.report);
  out.rule_events=stable_rule_events(out.report);out.ambiguities=stable_event_rows(out.report.at("timelineAudit").at("ambiguities"));
  auto inputs=out.report.at("timelineAudit").at("physicalInputConsumptions");out.input_duties=stable_event_rows(inputs);
  for(auto &row:inputs){row.erase("contact");row.erase("finger");}out.eco_input_duties=stable_event_rows(inputs);
  out.policy=finger_policy(s,checked,necessity);
  for(const auto &c:p.at("contacts"))if(!base(c)){out.extra_ids.insert(c.at("id"));out.extras[c.at("id").get<std::string>()]=c;}
  if(!out.extra_ids.empty()){
    out.geometry=gate_same_hand_geometry(checked);
    // Reuse the established frozen-extra identity when a base-only probe
    // changes derived occupancy counts. The fresh policy still checks quota.
    auto &b=out.extra_boundary;b.hasExtras=true;b.supported=out.policy.at("fingerScopeSupported");
    b.necessity=necessity;b.ids=out.extra_ids;b.contacts=out.extras;b.policy=out.policy;b.geometry=out.geometry;
    b.consumption=selected_rows(out.report.at("judgmentHits"),b.ids);
    b.physicalConsumption=selected_rows(out.report.at("timelineAudit").at("physicalInputConsumptions"),b.ids);
    b.dye=selected_rows(out.report.at("timelineAudit").at("dye"),b.ids);
  }
  return out;
}
bool admission(const Source &s,const json &p,const json &r,const Reference &old,const Necessity &necessity,json *reason,bool strict_eco){
  auto fail=[&](const char *why){if(reason)*reason=why;return false;};
  json checked,policy;
  auto checked_plan=[&]()->const json&{if(checked.is_null()){checked=p;checked["report"]=r;}return checked;};
  auto checked_policy=[&]()->const json&{if(policy.is_null())policy=finger_policy(s,checked_plan(),necessity);return policy;};
  if(strict_eco&&(r.at("status")!="valid"||!r.at("timelineAudit").at("ambiguities").empty()))return fail("eco-not-red-clean");
  if(strict_eco&&!checked_policy().value("accepted",false))return fail("eco-finger-policy");
  if(!includes(hits(r),old.hit_ids))return fail("lost-existing-judgment");
  if(!includes(old.risk_ids,risks(r)))return fail("new-precision-risk");
  if(r.at("sourceIssues")!=old.report.at("sourceIssues"))return fail("changed-source-issues");
  if(!includes(old.rule_events,stable_rule_events(r)))return fail("new-rule-issue");
  if(!includes(old.ambiguities,stable_event_rows(r.at("timelineAudit").at("ambiguities"))))return fail("new-dye-ambiguity");
  auto input_duties=[&](const json &report){auto rows=report.at("timelineAudit").at("physicalInputConsumptions");if(strict_eco)for(auto &row:rows){row.erase("contact");row.erase("finger");}return stable_event_rows(rows);};
  if(input_duties(r)!=(strict_eco?old.eco_input_duties:old.input_duties))return fail("changed-physical-inputs");
  if(r.at("physicalContactPeak").get<int>()>old.report.at("physicalContactPeak").get<int>())return fail("increased-contact-peak");
  // Fixed topology/fingers make ordinary two-index scope invariant. Rebuild
  // Source certificates only when actual auxiliary contacts require them.
  if(old.extra_ids.empty()){
    if(old.policy.at("accepted").get<bool>()&&r.at("status")!="valid")return fail("finger-policy-regression");
  }else{
    checked_policy();
    if((old.policy.at("accepted").get<bool>()&&!policy.at("accepted").get<bool>())||
       (old.policy.at("fingerScopeSupported").get<bool>()&&!policy.at("fingerScopeSupported").get<bool>()))return fail("finger-policy-regression");
  }
  bool local_roles=false;
  if(strict_eco){
    local_roles=old.contacts!=p.at("contacts")&&local_roles_scoped(s,old.contacts,p.at("contacts"),necessity)&&
      checked_policy().value("fingerScopeSupported",false)&&same_hand_geometry_compliant(p)&&same_hand_techniques_compliant(s,p);
  }
  if(!old.extra_ids.empty()&&!local_roles){
    json extras=json::object();for(const auto &c:p.at("contacts"))if(!base(c))extras[c.at("id").get<std::string>()]=c;
    if(extras!=old.extras)return fail("changed-extra-contact-or-policy");
    if(rows(policy.at("extraEpisodes"))!=rows(old.policy.at("extraEpisodes"))&&
       !preserves_extra_boundary(s,old.extra_boundary,checked_plan(),r,false))return fail("changed-extra-contact-or-policy");
    for(const char *key:{"judgmentHits","dye","physicalInputConsumptions"}){
      const auto &a=std::string(key)=="judgmentHits"?r.at(key):r.at("timelineAudit").at(key);
      const auto &b=std::string(key)=="judgmentHits"?old.report.at(key):old.report.at("timelineAudit").at(key);
      if(rows(selected_rows(a,old.extra_ids))!=rows(selected_rows(b,old.extra_ids)))return fail("changed-extra-contribution");
    }
    auto g=gate_same_hand_geometry(checked_plan());if(g.is_null()!=old.geometry.is_null())return fail("changed-extra-geometry-scope");
    if(!g.is_null())for(auto it=g.begin();it!=g.end();++it)if(it.value().get<double>()>old.geometry.at(it.key()).get<double>()+eps)return fail("increased-extra-span-or-coordination");
  }
  // A certified duty exchange may introduce a same-hand pair where one
  // index previously made the entire excursion. Its real span limits remain
  // enforced above; frozen geometry and pair-time outside Source support are
  // preserved by local_roles_scoped and the full exterior route audit.

  return true;
}

}
