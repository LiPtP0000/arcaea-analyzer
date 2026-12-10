#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/corner_suite.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_windows.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/local_roles.hpp"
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
  for(auto &row:inputs)for(const char *key:{"contact","finger","timeMs","targetJudgmentHit"})row.erase(key);
  out.eco_input_duties=stable_event_rows(inputs);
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
bool zipper_dye_progress(const json &before,const json &after,double begin,double end){
  if(!(begin<end))return false;
  struct Ledger {
    EventRows frozen,other;
    std::size_t local=0, total=0;
    double first_after=std::numeric_limits<double>::infinity();
  };
  auto ledger=[&](const json &report){
    Ledger out;
    auto add=[&](json event,double start,double stop,bool dye){
      if(start<begin)out.frozen.insert(event.dump());
      if(start<=end&&stop>=begin)++out.local;
      ++out.total;
      if(start>end)out.first_after=std::min(out.first_after,start);
      if(!dye){out.other.insert(stable_event_key(event));return;}
    };
    for(const auto &issue:report.at("issues"))
      add(issue,issue.at("startMs"),issue.at("endMs"),issue.at("rule")=="E006"||issue.at("rule")=="E007");
    for(const auto &event:report.at("timelineAudit").at("ambiguities")){
      const double clock=event.at("timeMs");
      add(event,clock,clock,true);
    }
    return out;
  };
  const auto old=ledger(before),now=ledger(after);
  return old.local>0&&now.local==0&&includes(old.frozen,now.frozen)&&includes(old.other,now.other)&&
    (now.total<old.total||now.first_after>old.first_after);
}

bool admission(const Source &s,const json &p,const json &r,const Reference &old,const Necessity &necessity,json *reason,
               bool strict_eco,bool allow_recover_inputs,const std::set<std::string> &mutable_extras,
               const std::set<std::string> &resolved_unauthorized,std::optional<judgment::Interval> zipper_window,
               const std::set<std::string> &path_only,std::optional<double> causal_release,
               const std::string &recovered_down_source){
  auto fail=[&](const char *why){if(reason)*reason=why;return false;};
  json checked,policy;
  auto checked_plan=[&]()->const json&{if(checked.is_null()){checked=p;checked["report"]=r;}return checked;};
  auto checked_policy=[&]()->const json&{if(policy.is_null())policy=finger_policy(s,checked_plan(),necessity);return policy;};
  if(strict_eco&&(r.at("status")!="valid"||!r.at("timelineAudit").at("ambiguities").empty()))return fail("eco-not-red-clean");
  if(strict_eco&&!checked_policy().value("accepted",false))return fail("eco-finger-policy");
  if(!includes(hits(r),old.hit_ids))return fail("lost-existing-judgment");
  if(!includes(old.risk_ids,risks(r)))return fail("new-precision-risk");
  if(r.at("sourceIssues")!=old.report.at("sourceIssues"))return fail("changed-source-issues");
  const bool same_rules=includes(old.rule_events,stable_rule_events(r));
  const bool same_ambiguities=includes(old.ambiguities,stable_event_rows(r.at("timelineAudit").at("ambiguities")));
  if((!same_rules||!same_ambiguities)&&
     (!zipper_window||!zipper_dye_progress(old.report,r,(*zipper_window)[0],(*zipper_window)[1])))
    return fail(!same_rules?"new-rule-issue":"new-dye-ambiguity");
  auto input_duties=[&](const json &report){
    auto rows=report.at("timelineAudit").at("physicalInputConsumptions");
    for(auto &row:rows)for(const char *key:{"contact","finger","timeMs","targetJudgmentHit"})row.erase(key);
    return stable_event_rows(rows);
  };
  const auto inputs=input_duties(r);
  if(allow_recover_inputs?!includes(inputs,old.eco_input_duties):inputs!=old.eco_input_duties)return fail("changed-physical-inputs");
  const auto &before_audit=old.report.at("timelineAudit"),&after_audit=r.at("timelineAudit");
  const auto after_holds=after_audit.value("holdStartedSources",std::set<std::string>{});
  if(!includes(after_holds,before_audit.value("holdStartedSources",std::set<std::string>{})))return fail("lost-hold-activation");
  if(allow_recover_inputs){
    const auto &new_policy=checked_policy();
    if((old.policy.value("fingerScopeSupported",false)&&!new_policy.value("fingerScopeSupported",false))||
       (old.policy.value("sameHandGeometryCompliant",false)&&!new_policy.value("sameHandGeometryCompliant",false)))return fail("finger-policy-regression");
  }
  if(r.at("physicalContactPeak").get<int>()>old.report.at("physicalContactPeak").get<int>()&&!checked_policy().value("fingerScopeSupported",false))return fail("increased-contact-peak-without-native-scope");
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
  std::map<std::string,std::string> incidental_transfers;
  json same_hand_reference;
  if(!path_only.empty()){
    const auto &scope=checked_policy();
    if(!old.policy.value("fingerScopeSupported",false)||!scope.value("fingerScopeSupported",false)||
       !scope.value("sameHandGeometryCompliant",false)||!same_hand_techniques_compliant(s,checked_plan()))
      return fail("path-only-finger-policy");
    for(const auto &id:path_only){
      const auto episode=[&](const json &value){
        const auto &episodes=value.at("extraEpisodes");
        auto found=std::find_if(episodes.begin(),episodes.end(),[&](const auto &row){return row.at("contact")==id;});
        return found==episodes.end()?json(nullptr):*found;
      };
      auto prior=episode(old.policy),next=episode(scope);
      if(prior.is_null()||next.is_null())return fail("path-only-finger-policy");
      // Other fingers can shorten or recover a duty. The certified episode
      // keeps its own concrete sources, quota witnesses and techniques.
      for(const char *key:{"status","certificates","admissionSources","quotaCertificates","holdActivationSources"})
        if(prior.at(key)!=next.at(key))return fail("path-only-finger-policy");
      if(!causal_release)continue;
      const auto &ledger=before_audit.at("dye");
      auto release=std::find_if(ledger.begin(),ledger.end(),[&](const auto &e){
        return e.at("kind")=="cooldown-start"&&e.at("timeMs")==*causal_release&&e.at("contact")==id;
      });
      if(release==ledger.end())continue;
      const auto acquire=std::find_if(std::make_reverse_iterator(release),std::make_reverse_iterator(ledger.begin()),[&](const auto &e){
        return e.contains("contact")&&e.at("contact")==id&&e.at("color")==release->at("color");
      });
      if(acquire==std::make_reverse_iterator(ledger.begin())||acquire->at("kind")!="acquire"||!acquire->contains("source"))continue;
      const std::string source=acquire->at("source");
      const auto &incidental=prior.at("incidentalContinuousSources");
      if(std::find(incidental.begin(),incidental.end(),source)==incidental.end())continue;
      const auto old_dye=selected_rows(before_audit.at("dye"),{id});
      const auto new_dye=selected_rows(after_audit.at("dye"),{id});
      json retained=json::array();
      for(const auto &e:old_dye)if(e!=*acquire&&e!=*release)retained.push_back(e);
      if(rows(retained)!=rows(new_dye))continue;
      // Any score formerly consumed by the incidental capture must now
      // have a real, correct-hand base carrier in fresh replay.
      const auto proper=required_arc_hand(acquire->at("color").get<int>())+".index";
      for(const auto &hit:old.report.at("judgmentHits")){
       if(hit.at("contact")!=id||hit.at("source")!=source)continue;
       const auto &after=r.at("judgmentHits");
       const bool moved=std::any_of(after.begin(),after.end(),[&](const auto &h){
        if(h.at("judgment")!=hit.at("judgment")||h.at("source")!=source)return false;
        return std::any_of(p.at("contacts").begin(),p.at("contacts").end(),[&](const auto &c){
         return c.at("id")==h.at("contact")&&c.at("finger")==proper;
        });
       });
       if(!moved)return fail("changed-path-only-contribution");
      }
      incidental_transfers.emplace(id,source);
    }
    same_hand_reference=gate_same_hand_geometry(checked_plan());
    if(!recovered_down_source.empty()&&std::none_of(before_audit.at("physicalInputConsumptions").begin(),
       before_audit.at("physicalInputConsumptions").end(),[&](const auto &row){return row.at("source")==recovered_down_source;})){
      const auto &inputs=after_audit.at("physicalInputConsumptions");
      const auto input=std::find_if(inputs.begin(),inputs.end(),[&](const auto &row){return row.at("source")==recovered_down_source;});
      if(input!=inputs.end()){
       const auto &id=input->at("contact");
       const auto &contacts=p.at("contacts");
       const auto contact=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
       const double maximum=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
       if(contact!=contacts.end()&&base(*contact)&&contact->at("pressSource")==recovered_down_source&&
          contact->at("sources")==json::array({recovered_down_source})&&
          contact->at("endMs").get<double>()-contact->at("startMs").get<double>()<=maximum&&
          std::none_of(old.contacts.begin(),old.contacts.end(),[&](const auto &c){return c.at("id")==id;})&&
          std::none_of(inputs.begin(),inputs.end(),[&](const auto &row){return row.at("contact")==id&&row.at("source")!=recovered_down_source;})&&
          std::none_of(r.at("judgmentHits").begin(),r.at("judgmentHits").end(),[&](const auto &row){return row.at("contact")==id&&row.at("source")!=recovered_down_source;})&&
          std::none_of(after_audit.at("dye").begin(),after_audit.at("dye").end(),[&](const auto &row){
           return row.value("contact",json(nullptr))==id&&row.at("kind")=="acquire";
          })){
        // A recovered short base down introduces its own necessary pair
        // time. Its complete geometry/technique limits were checked above.
        // Compare the pre-existing contacts separately so any additional
        // coordination burden still has to come from that one real down.
        auto existing=checked_plan();
        existing["contacts"].erase(existing["contacts"].begin()+(contact-contacts.begin()));
        same_hand_reference=gate_same_hand_geometry(existing);
       }
      }
    }
    if(same_hand_reference.is_null()||old.geometry.is_null())return fail("changed-extra-geometry-scope");
    for(auto it=same_hand_reference.begin();it!=same_hand_reference.end();++it)
      if(it.value().get<double>()>old.geometry.at(it.key()).get<double>()+eps)
        return fail("increased-extra-span-or-coordination");
  }
  if(!mutable_extras.empty()){
    const auto &scope=checked_policy();
    if(!scope.value("sameHandGeometryCompliant",false)){
      // A local authorization repair can leave a disjoint posture defect
      // for its own transaction. Preserve both participants and compare
      // their witnesses with the same full-chart native geometry audit.
      if(resolved_unauthorized.empty()||!scope.value("sameHandTechniqueGeometryCompliant",false))
        return fail("eco-finger-policy");
      using grant_detail::GeometryDefects;
      const auto prior=old.policy.value("sameHandGeometryDefects",GeometryDefects{});
      const auto remaining=scope.at("sameHandGeometryDefects").get<GeometryDefects>();
      if(remaining.empty()||!std::includes(prior.begin(),prior.end(),remaining.begin(),remaining.end()))
        return fail("eco-finger-policy");
      const auto unchanged=[&](const std::string &id){
        const auto matches=[&](const auto &contact){return contact.at("id")==id;};
        const auto before=std::find_if(old.contacts.begin(),old.contacts.end(),matches);
        const auto &contacts=p.at("contacts");
        const auto after=std::find_if(contacts.begin(),contacts.end(),matches);
        return before!=old.contacts.end()&&after!=contacts.end()&&*before==*after;
      };
      if(std::any_of(remaining.begin(),remaining.end(),[&](const auto &pair){
        return !unchanged(pair.first)||!unchanged(pair.second);
      }))return fail("eco-finger-policy");
    }
    if(!scope.value("fingerScopeSupported",false)){
      if(resolved_unauthorized.empty())return fail("eco-finger-policy");
      // An atomic cleanup may leave disjoint pre-existing failures. Require
      // every remaining unlicensed episode to retain its prior witnesses;
      // only the independently identified target episodes may disappear.
      std::map<std::string,const json *> unresolved;
      for(const auto &episode:old.policy.at("extraEpisodes"))if(episode.at("status")=="two-index-search-unresolved")
        unresolved.emplace(episode.at("contact"),&episode);
      for(const auto &episode:scope.at("extraEpisodes"))if(episode.at("status")=="two-index-search-unresolved"){
        const auto prior=unresolved.find(episode.at("contact"));
        if(prior==unresolved.end()||mutable_extras.count(prior->first)||episode!=*prior->second)
          return fail("new-or-changed-unauthorized-episode");
      }
    }
    auto frozen=old.extra_ids;
    for(const auto &id:mutable_extras)frozen.erase(id);
    if(!frozen.empty()){
      for(const char *key:{"judgmentHits","dye","physicalInputConsumptions"}){
        const auto &before=std::string(key)=="judgmentHits"?old.report:before_audit;
        const auto &after=std::string(key)=="judgmentHits"?r:after_audit;
        if(rows(selected_rows(before.value(key,json::array()),frozen))!=
           rows(selected_rows(after.value(key,json::array()),frozen)))return fail("changed-frozen-extra-contribution");
      }
      auto activation_rows=[&](const json &finger_policy){
        std::map<std::string,std::set<std::string>> out;
        for(const auto &episode:finger_policy.at("extraEpisodes"))if(frozen.count(episode.at("contact")))
          out.emplace(episode.at("contact"),episode.at("holdActivationSources").get<std::set<std::string>>());
        return out;
      };
      if(activation_rows(old.policy)!=activation_rows(scope))return fail("changed-frozen-extra-activation");
    }
    local_roles=true;
  }
  if(strict_eco&&!local_roles){
    local_roles=old.contacts!=p.at("contacts")&&local_roles_scoped(s,old.contacts,p.at("contacts"),necessity)&&
      checked_policy().value("fingerScopeSupported",false)&&same_hand_geometry_compliant(p,&s)&&same_hand_techniques_compliant(s,p);
  }
  // Shortening already existing auxiliary episodes adds no occupancy or
  // geometry. Their unchanged physical prefixes remain subject to the same
  // independently rebuilt source grants, actual inputs and native rules.
  if(!old.extra_ids.empty()&&!local_roles){
    json extras=json::object();for(const auto &c:p.at("contacts"))if(!base(c))extras[c.at("id").get<std::string>()]=c;
    bool release_only=extras.size()==old.extras.size(),changed=false;
    for(auto it=old.extras.begin();it!=old.extras.end();++it){
      if(!extras.contains(it.key())){release_only=false;break;}
      if(extras.at(it.key())!=it.value()){changed=true;release_only&=unchanged_prefix_release(it.value(),extras.at(it.key()));}
    }
    local_roles=release_only&&changed&&checked_policy().value("accepted",false)&&checked_policy().value("fingerScopeSupported",false)&&same_hand_geometry_compliant(p,&s)&&same_hand_techniques_compliant(s,p);
  }
  if(!old.extra_ids.empty()&&!local_roles){
    json extras=json::object();for(const auto &c:p.at("contacts"))if(!base(c))extras[c.at("id").get<std::string>()]=c;
    if(path_only.empty()){
      if(extras!=old.extras)return fail("changed-extra-contact-or-policy");
      auto extra_policy_preserved=[&]{
        if(rows(policy.at("extraEpisodes"))==rows(old.policy.at("extraEpisodes")))return true;
        if(preserves_extra_boundary(s,old.extra_boundary,checked_plan(),r,false))return true;
        std::set<std::string> old_unauth;
        for(const auto &e:old.policy.at("extraEpisodes"))
          if(!e.value("authorized",false))old_unauth.insert(e.at("contact").get<std::string>());
        for(const auto &e:policy.at("extraEpisodes"))
          if(!e.value("authorized",false)&&!old_unauth.count(e.at("contact").get<std::string>()))return false;
        return same_hand_geometry_compliant(p,&s)&&same_hand_techniques_compliant(s,p);
      };
      if(!extra_policy_preserved())return fail("changed-extra-contact-or-policy");
    }else{
      auto boundary=old.extra_boundary;
      for(const auto &id:path_only){
        if(!extras.contains(id)||!old.extras.contains(id)||!same_contact_except_path(old.extras.at(id),extras.at(id)))
          return fail("changed-extra-contact-or-policy");
        boundary.contacts.at(id)=extras.at(id);
      }
      if(incidental_transfers.empty()){
        if(!preserves_extra_boundary(s,boundary,checked_plan(),r,false))return fail("changed-extra-contact-or-policy");
      }else{
        auto before=old.policy.at("extraEpisodes"),after=policy.at("extraEpisodes");
        const auto normalize=[&](json &episodes){
          for(auto &episode:episodes){
            const auto id=episode.at("contact").get<std::string>();
            episode.erase("activeContactsBeyondTwoAtEntry");
            episode.erase("peakContactsBeyondTwo");
            if(!incidental_transfers.count(id))continue;
            for(auto field:{"sources","incidentalContinuousSources"}){
              auto &values=episode.at(field);
              values.erase(std::remove(values.begin(),values.end(),json(incidental_transfers.at(id))),values.end());
            }
          }
        };
        normalize(before);normalize(after);
        if(extras!=boundary.contacts||rows(before)!=rows(after))return fail("changed-extra-contact-or-policy");
      }
    }
    for(const char *key:{"judgmentHits","dye","physicalInputConsumptions"}){
      const auto &a=std::string(key)=="judgmentHits"?r.at(key):r.at("timelineAudit").at(key);
      const auto &b=std::string(key)=="judgmentHits"?old.report.at(key):old.report.at("timelineAudit").at(key);
      auto prior=selected_rows(b,old.extra_ids),after=selected_rows(a,old.extra_ids);
      const std::string family=key;
      if(family=="judgmentHits"){
       prior.erase(std::remove_if(prior.begin(),prior.end(),[&](const auto &row){
        const auto transfer=incidental_transfers.find(row.at("contact"));
        return transfer!=incidental_transfers.end()&&row.at("source")==transfer->second;
       }),prior.end());
      }else if(family=="dye"&&!incidental_transfers.empty()){
       // The exact acquisition/release pair was verified above.
       const auto transferred=[&](const auto &row){return incidental_transfers.count(row.at("contact"));};
       prior.erase(std::remove_if(prior.begin(),prior.end(),transferred),prior.end());
       after.erase(std::remove_if(after.begin(),after.end(),transferred),after.end());
      }
      if(rows(after)!=rows(prior))return fail("changed-extra-contribution");
    }
    auto g=path_only.empty()?gate_same_hand_geometry(checked_plan()):same_hand_reference;
    if(g.is_null()!=old.geometry.is_null())return fail("changed-extra-geometry-scope");
    if(!g.is_null())for(auto it=g.begin();it!=g.end();++it)if(it.value().get<double>()>old.geometry.at(it.key()).get<double>()+eps)return fail("increased-extra-span-or-coordination");
  }
  // A certified duty exchange may introduce a same-hand pair where one
  // index previously made the entire excursion. Its real span limits remain
  // enforced above; frozen geometry and pair-time outside Source support are
  // preserved by local_roles_scoped and the full exterior route audit.

  return true;
}

}

#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
namespace arcaea::schedule::eda {
namespace {
bool frozen_exterior(const json &old,const json &next,const std::vector<EcoWindow> &windows){
 if(std::any_of(windows.begin(),windows.end(),[&](const auto &w){return w.permission==EditPermission::ReleaseOnly&&w.finger==old.at("finger")&&w.begin<=next.at("endMs").get<double>()&&w.end>=old.at("endMs").get<double>();})&&unchanged_prefix_release(old,next))return true;
 const bool has_path_only=std::any_of(windows.begin(),windows.end(),[](const auto &w){return w.permission==EditPermission::PathOnly;});
 const bool path_only=has_path_only&&same_contact_except_path(old,next);
 if(has_path_only&&!path_only&&std::none_of(windows.begin(),windows.end(),[](const auto &w){return w.permission==EditPermission::PhysicalEdit;}))
  return false;
 auto writable=[&](double t){return std::any_of(windows.begin(),windows.end(),[&](const auto &w){
  return (w.permission==EditPermission::PhysicalEdit||(w.permission==EditPermission::PathOnly&&path_only))&&t>=w.begin&&t<=w.end;
 });};
 std::vector<double> clocks;for(auto p:{&old,&next}){clocks.push_back(p->at("startMs"));clocks.push_back(p->at("endMs"));for(const auto &k:p->at("path"))clocks.push_back(k.at("timeMs"));}
 for(const auto &w:windows){clocks.push_back(w.begin);clocks.push_back(w.end);}
 std::sort(clocks.begin(),clocks.end());const auto ends=clocks;for(std::size_t i=1;i<ends.size();++i)clocks.push_back((ends[i-1]+ends[i])/2);
 for(double t:clocks){if(writable(t))continue;bool a=t>=old.at("startMs").get<double>()&&t<=old.at("endMs").get<double>(),b=t>=next.at("startMs").get<double>()&&t<=next.at("endMs").get<double>();
  if(a!=b||(a&&(old.at("finger")!=next.at("finger")||layout_detail::distance(layout_detail::path_at(old,t),layout_detail::path_at(next,t))>1e-10)))return false;
 }
 return true;
}
}
json EcoCommitCache::assess(const DesignSpec &design,const json &plan){
 if(design_!=&design)throw std::invalid_argument("ECO ledger cache belongs to another immutable design");
 // Invocation evidence affects full DRC and declarations are part of its
 // input audit. Contact order is retained for equal-clock replay.
 constexpr std::array<const char *,2> declarations{"techniqueInvocations","supplement"};
 constexpr std::array<const char *,7> physical_fields{"id","finger","startMs","endMs","pressSource","sources","path"};
 const auto same_field=[](const json &a,const json &b,const char *field){
  const auto left=a.find(field),right=b.find(field);
  if(left==a.end()||right==b.end())return left==a.end()&&right==b.end();
  return *left==*right;
 };
 const auto &contacts=plan.at("contacts");
 const auto hit=std::find_if(reports_.begin(),reports_.end(),[&](const auto &entry){
  if(entry.key.at("format")!=plan.at("format")||entry.key.at("nominalReplay")!=outer_nominal_replay||
     !std::all_of(declarations.begin(),declarations.end(),[&](const char *f){return same_field(plan,entry.key,f);}))return false;
  const auto &saved=entry.key.at("contacts");
  return std::equal(contacts.begin(),contacts.end(),saved.begin(),saved.end(),[&](const auto &a,const auto &b){
   return std::all_of(physical_fields.begin(),physical_fields.end(),[&](const char *f){return same_field(a,b,f);});
  });
 });
 if(hit!=reports_.end()){
  reports_.splice(reports_.begin(),reports_,hit);
  return reports_.front().report;
 }
 auto report=oracle_.assess(plan);
 json key={{"format",plan.at("format")},{"nominalReplay",outer_nominal_replay},{"contacts",json::array()}};
 for(const char *field:declarations)if(plan.contains(field))key[field]=plan.at(field);
 for(const auto &contact:contacts){
  json physical=json::object();
  for(const char *field:physical_fields)if(contact.contains(field))physical[field]=contact.at(field);
  key["contacts"].push_back(std::move(physical));
 }
 reports_.push_front({std::move(key),report});
 if(reports_.size()>8)reports_.pop_back();
 return report;
}

EcoCommitResult commit_eco_components(const DesignSpec &design,const json &baseline,const json &proposal,const EcoCone &cone,EcoCommitCache *cache,const EcoLegalityTarget *target){
 EcoCommitResult out;out.layout=baseline;DrcOracle oracle(design.source());
 if(cache&&cache->design_!=&design)throw std::invalid_argument("ECO ledger cache belongs to another immutable design");
 if(cone.status!=ConeStatus::Closed){out.components.push_back({{"accepted",false},{"reason","cone-not-closed"}});return out;}
 auto assess=[&](const json &layout){return cache?cache->assess(design,layout):oracle.assess(layout);};
 auto current_report=assess(baseline);
 std::map<std::string,const json*> old,candidate;for(const auto &c:baseline.at("contacts"))old[c.at("id")]=&c;for(const auto &c:proposal.at("contacts"))candidate[c.at("id")]=&c;
 for(const auto &component:cone.components){
  std::map<std::string,std::vector<EcoWindow>> authorized;for(const auto &w:component.write)authorized[w.contact].push_back(w);
  bool proposed_change=false;
  for(const auto &[id,windows]:authorized){(void)windows;auto a=old.find(id),b=candidate.find(id);
   if(a==old.end()||b==candidate.end())proposed_change|=(a!=old.end()||b!=candidate.end());
   else proposed_change|=*a->second!=*b->second;
  }
  if(!proposed_change){out.components.push_back({{"component",component.id},{"accepted",false},{"reason","unchanged"}});continue;}
  auto next=out.layout;bool allowed=true,changed=false;std::set<std::string> handled;
  for(auto it=next["contacts"].begin();it!=next["contacts"].end();){auto id=it->at("id").get<std::string>();if(!authorized.count(id)){++it;continue;}handled.insert(id);
   if(!candidate.count(id)){bool all=std::any_of(authorized[id].begin(),authorized[id].end(),[&](const auto &w){return (w.permission==EditPermission::PhysicalEdit||w.permission==EditPermission::RemoveOnly)&&w.begin<=it->at("startMs").template get<double>()&&w.end>=it->at("endMs").template get<double>();});if(!all){allowed=false;break;}it=next["contacts"].erase(it);changed=true;continue;}
   const auto &c=*candidate.at(id);if(c!=*it){if(!frozen_exterior(*it,c,authorized[id])){allowed=false;break;}*it=c;changed=true;}++it;
  }
  for(const auto &[id,windows]:authorized)if(!handled.count(id)&&candidate.count(id)){const auto &c=*candidate.at(id);bool valid=std::any_of(windows.begin(),windows.end(),[&](const auto &w){return w.permission==EditPermission::PhysicalEdit&&w.finger==c.at("finger")&&w.begin<=c.at("startMs").get<double>()&&w.end>=c.at("endMs").get<double>();});if(valid){next["contacts"].push_back(c);changed=true;}else allowed=false;}
  json evidence={{"component",component.id},{"accepted",false},{"reason",allowed?"unchanged":"unauthorized-write"}};
  if(allowed&&changed){repair_checkpoint();const auto &before=current_report;
   // Use the producer's input ordering only when the component has actually
   // authorized the entire proposal. Partial commits retain their own order.
   if(proposal.contains("windowPnR")&&next.at("contacts").size()==candidate.size()&&
      std::all_of(next.at("contacts").begin(),next.at("contacts").end(),[&](const auto &c){
       auto row=candidate.find(c.at("id"));
       return row!=candidate.end()&&*row->second==c;
      }))next["contacts"]=proposal.at("contacts");
   auto after=assess(next);auto ref=eco_detail::reference(design.source(),out.layout,before,design.finger_grants());json reason;
   // An explicitly granted full-contact auxiliary write must use scoped
   // admission, rather than the legacy frozen-extra comparison. The strict
   // branch additionally requires a red-clean replay and accepted native
   // finger policy; no preparation interval creates a new physical grant.
   bool auxiliary_edit=false,all_auxiliary_edits_granted=true;
   for(const auto &[id,windows]:authorized)if(old.count(id)&&candidate.count(id)&&old.at(id)->at("finger")!="L.index"&&old.at(id)->at("finger")!="R.index"&&*old.at(id)!=*candidate.at(id)){
    auxiliary_edit=true;const auto &a=*old.at(id),&b=*candidate.at(id);
    // Moving the unchanged episode onto a base finger only relinquishes
    // auxiliary occupancy. The original full write grant still applies.
    auto reassigned=a;
    reassigned["finger"]=b.at("finger");
    const bool to_base=pnr_detail::base(b)&&reassigned==b;
    all_auxiliary_edits_granted&=std::any_of(windows.begin(),windows.end(),[&](const auto &w){return w.permission==EditPermission::PhysicalEdit&&w.finger==a.at("finger")&&(to_base||w.finger==b.at("finger"))&&w.begin<=std::min(a.at("startMs").get<double>(),b.at("startMs").get<double>())&&w.end>=std::max(a.at("endMs").get<double>(),b.at("endMs").get<double>());});
   }
   auto policy=assess_finger_scope(design.source(),next,design.finger_grants(),after,arc_hand_violations(design.source(),next,after));
   std::set<std::string> mutable_extras,resolved_unauthorized,path_only;
   bool authorized_auxiliary=true;
   if(!target){
    for(const auto &entry:authorized){
     const auto &id=entry.first;
     const auto &windows=entry.second;
     const json *prior=old.count(id)?old.at(id):nullptr,*proposed=candidate.count(id)?candidate.at(id):nullptr;
     if(prior&&proposed&&*prior!=*proposed&&!pnr_detail::base(*prior)&&same_contact_except_path(*prior,*proposed)&&
        std::any_of(windows.begin(),windows.end(),[](const auto &w){return w.permission==EditPermission::PathOnly;}))
      path_only.insert(id);
    }
   }
   if(target){
    const auto eligible=legality_auxiliary_grants(design,target->begin,target->end,target->kind=="finger-authorization");
    for(const auto &entry:authorized){
     const auto &id=entry.first;
     const auto &windows=entry.second;
     const json *prior=old.count(id)?old.at(id):nullptr,*proposed=candidate.count(id)?candidate.at(id):nullptr;
     if((prior&&proposed&&*prior==*proposed)||(!prior&&!proposed))continue;
     const bool modifies_aux=(prior&&!pnr_detail::base(*prior))||(proposed&&!pnr_detail::base(*proposed));
     if(!modifies_aux)continue;
     if(prior&&proposed&&same_contact_except_path(*prior,*proposed)&&
        std::any_of(windows.begin(),windows.end(),[](const auto &w){return w.permission==EditPermission::PathOnly;})){
      path_only.insert(id);
      continue;
     }
     mutable_extras.insert(id);
     const bool previously_unauthorized=prior&&target->unauthorized_episodes.count(id)&&
       std::any_of(ref.policy.at("extraEpisodes").begin(),ref.policy.at("extraEpisodes").end(),[&](const auto &episode){
        return episode.at("contact")==id&&episode.at("status")=="two-index-search-unresolved";
       });
     const bool removed=previously_unauthorized&&!proposed&&
       std::any_of(windows.begin(),windows.end(),[](const auto &w){return w.permission==EditPermission::RemoveOnly;});
     const bool released=previously_unauthorized&&proposed&&unchanged_prefix_release(*prior,*proposed)&&
       std::any_of(windows.begin(),windows.end(),[](const auto &w){return w.permission==EditPermission::ReleaseOnly;})&&
       std::any_of(policy.at("extraEpisodes").begin(),policy.at("extraEpisodes").end(),[&](const auto &episode){
        return episode.at("contact")==id&&episode.at("status")!="two-index-search-unresolved";
       });
     if(removed||released){resolved_unauthorized.insert(id);continue;}
     const auto check_grants=[&](const json *c,const json &native_policy){
      if(!c||pnr_detail::base(*c))return true;
      const auto grants=admitted_eco_grants(native_policy,id,eligible);
      return !grants.empty()&&std::any_of(windows.begin(),windows.end(),[&](const auto &w){
       return w.permission==EditPermission::PhysicalEdit&&w.begin<=c->at("startMs").get<double>()&&
              w.end>=c->at("endMs").get<double>()&&std::includes(w.auxiliary_grants.begin(),w.auxiliary_grants.end(),grants.begin(),grants.end());
      });
     };
     authorized_auxiliary&=check_grants(prior,ref.policy)&&check_grants(proposed,policy);
    }
   }
   const bool scoped_auxiliary_edit=target?!mutable_extras.empty()&&authorized_auxiliary:auxiliary_edit&&all_auxiliary_edits_granted;
   const auto causal_release=target?target->dye_release:std::nullopt;
   const std::string recovered_down_source=target&&target->kind=="missing-down"?target->source:std::string{};
   const bool native_admitted=authorized_auxiliary&&eco_detail::admission(design.source(),next,after,ref,design.finger_grants(),
     &reason,!target&&scoped_auxiliary_edit,target!=nullptr,mutable_extras,resolved_unauthorized,
     target?target->zipper_window:std::nullopt,path_only,causal_release,recovered_down_source);
   if(!authorized_auxiliary)reason="unlicensed-auxiliary-edit";
   if(reason=="lost-existing-judgment"){
    const auto remaining=pnr_detail::hits(after);
    const auto &previous=before.at("judgmentHits");
    const auto lost=std::find_if(previous.begin(),previous.end(),[&](const auto &hit){
     return !remaining.count(hit.at("judgment"));
    });
    if(lost!=previous.end())evidence["firstLostJudgment"]=*lost;
   }
   bool accepted=native_admitted;
   evidence["scopedPhysicalAuxiliaryEdit"]=scoped_auxiliary_edit;
   json ta_witness;const bool ta_admitted=refinement_touch_area_admitted(design.source(),out.layout,before,next,after,&ta_witness);accepted&=ta_admitted;
   evidence["nativeAdmitted"]=native_admitted;evidence["nativeAdmissionReason"]=reason;evidence["taWitness"]=ta_witness;
   auto a=review_route_motion(out.layout),b=review_route_motion(next);
   const auto &old_peak=a.at("route").at("peakSpeed"),&new_peak=b.at("route").at("peakSpeed");
   const bool peak_admitted=!target||!target->preserve_route_peak||b.at("yellowLineClear").get<bool>()||
     (old_peak.is_number()&&new_peak.is_number()&&new_peak.get<double>()<=old_peak.get<double>()+1e-7);
   // A targeted Legality ECO must repair its red defect on fresh replay.
   // Timed but yellow movement is still subject to Motion ECO and Signoff.
   const bool motion_admitted=b.at("invalidRouteConditions").get<int>()<=a.at("invalidRouteConditions").get<int>()&&
     b.at("route").at("untimedDisplacements")<=a.at("route").at("untimedDisplacements")&&
     (target||b.at("yellowRegionCount")<=a.at("yellowRegionCount"))&&peak_admitted;
   if(!peak_admitted&&reason.is_null())reason="directed-placement-peak-regression";
   accepted&=motion_admitted;
   evidence["taAdmitted"]=ta_admitted;evidence["motionNonRegression"]=motion_admitted;
   evidence["beforeYellowCount"]=a.at("yellowRegionCount");evidence["afterYellowCount"]=b.at("yellowRegionCount");
   evidence["beforePeakSpeed"]=old_peak;evidence["afterPeakSpeed"]=new_peak;
   if(ref.policy.value("fingerScopeSupported",false))accepted&=policy.value("fingerScopeSupported",false);
   // An unresolved seed supplies no grants. In a scoped legality step,
   // native admission already proved every changed auxiliary episode and
   // required the unresolved episodes outside the step to remain identical.
   if(!policy.value("fingerScopeSupported",false)&&!(target&&scoped_auxiliary_edit&&native_admitted))
   for(const auto &c:next.at("contacts")){
    const auto finger=c.at("finger").get<std::string>();if(finger=="L.index"||finger=="R.index")continue;
    auto original=std::find_if(out.layout.at("contacts").begin(),out.layout.at("contacts").end(),[&](const json &v){return v.at("id")==c.at("id");});
    if(original==out.layout.at("contacts").end()||*original!=c){
     accepted=false;
     if(reason.is_null())reason="unlicensed-auxiliary-edit";
    }
   }
   if(target&&accepted){
    if(!target->preserved_down_contacts.empty()){
     std::map<std::string,std::string> consumed;
     for(const auto &row:after.at("timelineAudit").at("physicalInputConsumptions"))
      consumed.emplace(row.at("source"),row.at("contact"));
     if(!std::includes(consumed.begin(),consumed.end(),target->preserved_down_contacts.begin(),target->preserved_down_contacts.end())){
      accepted=false;
      reason="changed-preserved-down-identity";
     }
    }
    const auto defects=[](const json &r){return stable_rule_events(r).size()+r.at("timelineAudit").at("ambiguities").size();};
    const auto in_target=[&](double first,double last){return first<=target->end&&last>=target->begin;};
    const auto local_defects=[&](const json &plan,const json &r){
     std::size_t count=0;
     for(const auto &row:r.at("issues"))if(row.at("rule")!="E007"&&
       (target->kind.empty()||row.at("rule")==target->kind||(target->kind=="dye-cascade"&&row.at("rule")=="E006"))&&
       (target->source.empty()||std::find(row.at("sources").begin(),row.at("sources").end(),json(target->source))!=row.at("sources").end()))
      count+=in_target(row.at("startMs"),row.at("endMs"));
     if(target->kind.empty()||target->kind=="E007"||target->kind=="dye-cascade")
      for(const auto &row:hand_detail::arc_hand_observations(design.source(),plan,r))if(target->source.empty()||row.at("source")==target->source)
       count+=in_target(row.at("timeMs"),row.at("timeMs"));
     if(target->kind.empty()||target->kind=="dye-ambiguity")
      for(const auto &row:r.at("timelineAudit").at("ambiguities"))if(row.contains("timeMs"))count+=in_target(row.at("timeMs"),row.at("timeMs"));
     return count;
    };
    const auto recovered_duty=[&](const char *field){
     const auto duties=[&](const json &r){
      std::set<std::string> ids;
      for(const auto &row:r.at("timelineAudit").value(field,json::array()))ids.insert(row.is_object()?row.at("source").get<std::string>():row.get<std::string>());
      return ids;
     };
     const auto old_duties=duties(before),new_duties=duties(after);
     for(const auto &o:design.source().objects)if((target->source.empty()||o.id==target->source)&&
       in_target(o.time,o.end)&&new_duties.count(o.id)&&!old_duties.count(o.id))return true;
     return false;
    };
    const bool reduced=defects(after)<defects(before)&&local_defects(next,after)<local_defects(out.layout,before);
    const bool authorization_restored=target->kind=="finger-authorization"&&!resolved_unauthorized.empty();
    const bool zipper_progress=target->zipper_window&&eco_detail::zipper_dye_progress(
      before,after,(*target->zipper_window)[0],(*target->zipper_window)[1]);
    const bool progress=reduced||zipper_progress||authorization_restored||((target->kind.empty()||target->kind=="missing-down")&&recovered_duty("physicalInputConsumptions"))||
       ((target->kind.empty()||target->kind=="missing-hold-activation")&&recovered_duty("holdStartedSources"));
    evidence["targetDefectReduced"]=progress;
    if(!progress&&accepted){accepted=false;reason="no-reduction-in-target-defect";}
   }
   if(target&&accepted&&(target->kind=="dye-ambiguity"||target->kind=="E007"||target->kind=="E006"||
                          target->kind=="dye-cascade"||target->kind=="finger-authorization"||!path_only.empty())){
    repair_checkpoint();
    auto reflection=cache?cache->reflection_:nullptr;
    if(!reflection)reflection=std::make_shared<const Reflection>(design.source());
    auto old_mirror=reflection->plan(out.layout),new_mirror=reflection->plan(next);
    auto mirror_design=cache?cache->mirror_design_:nullptr;
    if(!mirror_design)mirror_design=std::make_shared<const DesignSpec>(elaborate(*reflection->source,
      explicit_tool_request(validated_technique_invocations(*reflection->source,old_mirror))));
    if(cache){cache->reflection_=reflection;cache->mirror_design_=mirror_design;}
    const auto &mirrored_source=mirror_design->source();
    MotionFrame mirror_frame(mirrored_source);
    DrcOracle mirror_oracle(mirrored_source);
    const auto mirror_before=mirror_oracle.assess(old_mirror),mirror_after=mirror_oracle.assess(new_mirror);
    const auto mirror_ref=eco_detail::reference(mirrored_source,old_mirror,mirror_before,mirror_design->finger_grants());
    json mirror_reason;
    accepted=eco_detail::admission(mirrored_source,new_mirror,mirror_after,mirror_ref,mirror_design->finger_grants(),
      &mirror_reason,false,true,mutable_extras,resolved_unauthorized,target->zipper_window,path_only,causal_release,recovered_down_source);
    const auto mirror_motion_before=review_route_motion(old_mirror),mirror_motion_after=review_route_motion(new_mirror);
    if(mirror_motion_after.at("invalidRouteConditions")>mirror_motion_before.at("invalidRouteConditions")||
       mirror_motion_after.at("route").at("untimedDisplacements")>mirror_motion_before.at("route").at("untimedDisplacements")){
      accepted=false;
      if(mirror_reason.is_null())mirror_reason="motion-regression";
    }
    evidence["mirrorReplay"]={{"accepted",accepted},{"reason",mirror_reason},
      {"beforeIssues",mirror_before.at("issues").size()},{"afterIssues",mirror_after.at("issues").size()}};
    if(!accepted)reason="mirror-replay-regression";
   }
   evidence["reason"]=reason.is_null()?json(accepted?"fresh-full-replay":"physical-regression"):reason;evidence["accepted"]=accepted;evidence["beforeIssues"]=before.at("issues").size();evidence["afterIssues"]=after.at("issues").size();evidence["nativeReplayRebuilt"]=true;
   if(accepted){next["report"]=after;out.layout=std::move(next);current_report=std::move(after);++out.committed;}
  }
  out.components.push_back(evidence);
 }
 out.layout["report"]=std::move(current_report);return out;
}
}
