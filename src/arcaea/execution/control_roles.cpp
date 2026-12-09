#include "arcaea/execution/hand_posture.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/gray_fork.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/route_edits.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/policy.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>

namespace arcaea::schedule {
using namespace eda::hand_detail;
namespace {
int contact_hand(const json &contact){auto name=contact.at("finger").get<std::string>();return name.rfind("L.",0)==0?0:name.rfind("R.",0)==0?1:-1;}

}
ColorRoleScore ColorRoleModel::score(const std::function<int(const std::string &)> &owner) const {
  ColorRoleScore out;std::map<int,int> previous;
  for(const auto &e:events){int hand=owner(e.contact);if(hand<0)continue;
    auto p=required.find(e.color);if(p!=required.end()&&p->second!=hand)++out.violations;
    auto last=previous.find(e.color);if(last!=previous.end()&&last->second!=hand)++out.handovers;
    previous[e.color]=hand;
  }return out;
}
ColorRoleScore ColorRoleModel::score(const json &plan) const {
  std::map<std::string,int> owners;for(const auto &c:plan.at("contacts"))owners[c.at("id")]=contact_hand(c);
  return score([&](const std::string &id){auto i=owners.find(id);return i==owners.end()?-1:i->second;});
}
json ColorRoleModel::serialize(const json &plan) const {
  auto m=score(plan);json rows=json::array();for(const auto &e:events)rows.push_back({{"contact",e.contact},{"color",e.color},{"timeMs",e.time}});
  return {{"method","native-dye-conditioned-arc-hand-assignment/1"},{"acquisitionHandViolations",m.violations},{"sameColorHandovers",m.handovers},
    {"unit","actual physical-hand acquisition episodes and handovers"},{"assignments",anchors},{"acquisitions",rows},
    {"declaredRolesUsed",false},{"hardExecutionConstraint",true},{"gameMechanismClaim",false}};
}
json source_search_key(const judgment::Object &o,bool mirror){
  // Integer coordinates describe ordering only. No emitted path, Source
  // geometry, judgment clock or native acceptance threshold is rounded.
  auto coordinate=[](double x){return static_cast<long long>(std::nearbyint(x*1000000000.));};
  auto x=[&](double value){return mirror?1000000000LL-coordinate(value):coordinate(value);};
  json key={o.time,o.end,o.kind,o.group,o.score,o.width,o.auxiliary};
  if(o.kind=="arc"||o.kind=="auxiliary"){
    double color=o.arc.color;if(mirror&&(color==0||color==1))color=1-color;
    key.push_back({o.arc.curve,color,x(o.arc.x0),x(o.arc.x1),coordinate(o.arc.y0),coordinate(o.arc.y1)});
  }else key.push_back({x(o.point[0]),coordinate(o.point[1])});
  return key;
}
bool source_search_mirror(const judgment::Source &s){
  std::vector<json> direct,reflected;direct.reserve(s.objects.size());reflected.reserve(s.objects.size());
  for(const auto &o:s.objects){direct.push_back(source_search_key(o,false));reflected.push_back(source_search_key(o,true));}
  std::sort(direct.begin(),direct.end());std::sort(reflected.begin(),reflected.end());
  return reflected<direct;
}
ColorRoleModel color_role_model(const judgment::Source &s,const json &plan,const json &report){
  ColorRoleModel out;
  // Optional dual-Arc plans keep their named roles frozen. Pure role search
  // cannot model a time/source/finger-scoped exception as a global color role.
  const auto invocations=validated_technique_invocations(s,plan);
  const auto &hands=judgment::definition("execution").at("arcHandAssignment").at("colorToHand");
  for(auto it=hands.begin();it!=hands.end();++it){int color=std::stoi(it.key());out.required[color]=it.value()=="L"?0:1;out.anchors.push_back({{"color",color},{"requiredHand",it.value()},{"basis","hard-rule-E007"}});}
  if(report.contains("timelineAudit"))for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"){
    bool exempt=false;for(const auto &c:plan.at("contacts"))if(c.at("id")==e.at("contact"))
      exempt=invoked_arc_hand(invocations,e.value("source",json(nullptr)),c.at("finger"),e.at("timeMs"));
    if(exempt)out.excluded.push_back(e);else out.events.push_back({e.at("contact"),e.at("color"),e.at("timeMs")});
  }
  return out;
}
double continuous_judgment_lateness(const judgment::Source &s,const json &report){
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  double seconds=0;for(const auto &h:report.at("judgmentHits")){auto t=ticks.find(h.at("judgment"));if(t==ticks.end())continue;
    const auto &o=s.objects[t->second->object];if(o.kind=="arc"||o.kind=="hold")seconds+=std::max(0.,h.at("timeMs").get<double>()-t->second->time)/1000.;
  }return seconds;
}
json execution_quality_measurements(const judgment::Source &s,const json &plan,const json &report){
  MotionFrame motion_frame(s);
  std::map<std::string,std::string> kinds;for(const auto &o:s.objects)kinds[o.id]=o.kind;
  std::size_t continuous=0;for(const auto &h:report.at("judgmentHits")){auto k=kinds.at(h.at("source"));if(k=="arc"||k=="hold")++continuous;}
  auto hand_violations=arc_hand_violations(s,plan,report),color_roles=color_role_model(s,plan,report).serialize(plan);color_roles["hardRuleViolations"]=hand_violations.size();
  auto observations=hand_violations.empty()?json::array():arc_hand_observations(s,plan,report);
  json event_ledger=json::object();for(const auto &[key,count]:hand_ledger(observations))event_ledger[key]=count;
  json actual_events={{"count",observations.size()},{"ledger",event_ledger},{"identity","Source-keyed acquisitions with multiplicity and stable consumed judgment IDs; event clocks excluded"}};
  bool red_clear=report.at("status")=="valid"&&report.at("coverage").get<double>()==1.&&report.at("timelineAudit").at("ambiguities").empty()&&plan.value("fingerPolicy",json::object()).value("accepted",false)&&plan.value("fingerPolicy",json::object()).value("fingerScopeSupported",false);
  return {{"redLine",{{"clear",red_clear},{"hardReplayRequired",true},{"physicalTimeRules",{"no-zero-time-displacement","no-time-reversal","no-same-finger-overlap"}},{"speedLimitIsHardRule",false}}},{"format","execution-quality-measurements/2"},{"continuousJudgmentLatenessSeconds",continuous_judgment_lateness(s,report)},
    {"motionReview",review_execution_yellows(s,plan,report)},
    {"transitionMotion",measure_transition_motion(s,plan)},
    {"touchAreaStability",measure_touch_area_stability(s,plan,report)},
    {"continuousJudgmentsConsumed",continuous},{"latenessFormula","Sum max(0,actualHitMs-nominalJudgmentMs)/1000 for consumed Arc/Hold requirements, regardless of score weight"},
    {"colorRoles",color_roles},{"arcHandAssignmentViolations",hand_violations},{"arcHandActualEvents",actual_events},{"freshNativeLedgerRequired",true},{"missingJudgmentsAreSeparate",true},{"wholeBOrNecessityAcceptance",false}};
}
}
