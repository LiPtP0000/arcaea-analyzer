#include "arcaea/execution/retime.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/route_windows.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <tuple>
#include <vector>
#include <set>
#include <iterator>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
bool base(const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";}
using Offset=std::array<double,3>;
json perturb(json plan,const Offset &offset){
  for(auto &c:plan["contacts"])if(base(c)){
    c["startMs"]=c.at("startMs").get<double>()+offset[2];c["endMs"]=c.at("endMs").get<double>()+offset[2];
    for(auto &k:c["path"]){k["timeMs"]=k.at("timeMs").get<double>()+offset[2];
      k["point"][0]=k.at("point")[0].get<double>()+offset[0];k["point"][1]=k.at("point")[1].get<double>()+offset[1];}
  }return plan;
}
struct Recipe {std::size_t contact,knot;double old_time,new_time,reduction;};
json recipe_json(const Recipe &r,const json &input){return {{"contactIndex",r.contact},{"contact",input.at("contacts").at(r.contact).at("id")},
  {"knotIndex",r.knot},{"oldDepartureMs",r.old_time},{"newDepartureMs",r.new_time},{"predictedEnergyReduction",r.reduction}};}
std::set<std::string> actual_hits(const json &report){std::set<std::string> out;
  for(const auto &h:report.at("judgmentHits"))out.insert(h.at("judgment"));
  return out;
}
std::set<std::string> actual_risks(const json &report){std::set<std::string> out;
  for(const auto &w:report.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));
  return out;
}
std::multiset<std::string> issue_witnesses(const judgment::Source &s,const json &plan,const json &report){
  std::multiset<std::string> out;for(const auto &issue:report.at("issues")){
    auto witness=route_margin_witness_signature(s,plan,report,issue);out.insert(witness?*witness:issue.dump());
  }return out;
}
std::multiset<std::string> ambiguity_witnesses(const json &report){std::multiset<std::string> out;
  for(const auto &a:report.at("timelineAudit").at("ambiguities"))out.insert(a.dump());
  return out;
}
template<class T> bool subset(const T &part,const T &whole){return std::includes(whole.begin(),whole.end(),part.begin(),part.end());}
struct AdmissionReference {
  json report,policy;
  std::set<std::string> hits,risks;
  std::multiset<std::string> issues,ambiguities;
};
AdmissionReference admission_reference(const judgment::Source &s,const json &plan,const Necessity &necessity){
  const auto &r=plan.at("report");return {r,finger_policy(s,plan,necessity),actual_hits(r),actual_risks(r),
    issue_witnesses(s,plan,r),ambiguity_witnesses(r)};
}
json actual_admission(const judgment::Source &s,const json &plan,const Necessity &necessity,const AdmissionReference &before,
                      const FrozenExtraBoundary &extras,const std::set<std::string> &nominal_new={}){
  const auto &r=plan.at("report");auto hits=actual_hits(r),risk=actual_risks(r);auto policy=finger_policy(s,plan,necessity);
  json out={{"oldActualJudgmentsRetained",subset(before.hits,hits)},{"nominalNewJudgmentsRetained",subset(nominal_new,hits)},
    {"physicalLedgerEqual",r.at("timelineAudit").at("physicalInputConsumptions")==before.report.at("timelineAudit").at("physicalInputConsumptions")},
    {"sourceIssuesEqual",r.at("sourceIssues")==before.report.at("sourceIssues")},
    {"noNewIssueOrCompleteMarginWitness",subset(issue_witnesses(s,plan,r),before.issues)},
    {"noNewPrecisionRisk",subset(risk,before.risks)},
    {"noNewDyeAmbiguity",subset(ambiguity_witnesses(r),before.ambiguities)},
    {"supportedScopeRetained",!before.policy.at("fingerScopeSupported").get<bool>()||policy.at("fingerScopeSupported").get<bool>()},
    {"acceptedPolicyRetained",!before.policy.at("accepted").get<bool>()||policy.at("accepted").get<bool>()},
    {"physicalPeakNonincreasing",r.at("physicalContactPeak").get<int>()<=before.report.at("physicalContactPeak").get<int>()},
    {"actualFrozenExtrasPreserved",preserves_extra_boundary(s,extras,plan,r)}};
  bool pass=true;for(auto it=out.begin();it!=out.end();++it)if(!it.value().get<bool>())pass=false;
  out["valid"]=pass;out["baseDyeEventsEqual"]=r.at("timelineAudit").at("dye")==before.report.at("timelineAudit").at("dye");
  out["oldMarginWitnessesRemainUnresolved"]=true;out["gameplayLawAdded"]=false;return out;
}
using ActualScore=std::tuple<int,std::size_t,std::size_t,std::size_t,int,int,double,double,double,double>;
ActualScore actual_score(const judgment::Source &s,const json &plan,const Necessity &necessity,
                         const std::map<int,std::string> &anchors,double side,double work,double energy){
  const auto &r=plan.at("report");auto q=execution_quality_measurements(s,plan,r);auto p=finger_policy(s,plan,necessity);
  std::map<std::string,std::string> owners;for(const auto &c:plan.at("contacts"))if(base(c))owners[c.at("id")]=c.at("finger").get<std::string>().substr(0,1);
  int disagree=0,handover=0;std::map<int,std::string> previous;
  for(const auto &e:q.at("colorRoles").at("acquisitions")){
    int color=e.at("color");auto a=anchors.find(color);auto o=owners.find(e.at("contact"));
    if(a==anchors.end()||o==owners.end())continue;
    disagree+=o->second!=a->second;auto last=previous.find(color);handover+=last!=previous.end()&&last->second!=o->second;previous[color]=o->second;
  }
  return {p.at("fingerScopeSupported").get<bool>()?0:1,r.at("issues").size()+r.at("sourceIssues").size()+r.at("timelineAudit").at("ambiguities").size(),
    actual_risks(r).size(),s.ticks.size()-actual_hits(r).size(),disagree,handover,q.at("continuousJudgmentLatenessSeconds").get<double>(),side,work,energy};
}
}
json retime_stationary_departures(const judgment::Source &s,const json &input){
  const auto options=judgment::definition("execution").at("search").value("motionRetiming",json::object());
  json best=input,audit=json::array(),alternatives=json::array();int proposals=0,replays=0;bool applied=false;
  int maximum=std::clamp(options.value("maximumNominalProposals",36),0,36),check_limit=std::clamp(options.value("maximumReplayChecks",260),0,266);
  const bool actual_mode=options.value("actualGameAdmission",json::object()).value("enabled",false);
  std::string ranking=options.value("ranking",std::string("energy-reduction"));
  auto finish=[&](const char *status){best["motionRetiming"]={{"method","whole-plan-single-stationary-departure/1"},{"status",status},
    {"ranking",ranking},{"appliedDepartures",applied?1:0},{"nominalProposals",proposals},{"replayChecks",replays},
    {"audit",audit},{"admittedAlternatives",alternatives},{"objective",actual_mode?
      "actual obligations/full Source margins/frozen extras; fixed input W/tail; scope,hard,risk,missing,H,S,D,side,W,M":
      "unchanged hard/report/scope; fixed input W/tail gates; nonincreasing side/W/peak; side,W,raw motion energy"},
    {"energyUnit","analyzer coordinate squared per second"},{"newWorkCoefficient",false},{"bAccepted",false},
    {"actualGameAdmission",actual_mode},{"completeSourceMarginWitnesses",actual_mode},
    {"priorStructuralClockComposition","not-certified"},{"absoluteRobustnessClaim",false}};return best;};
  if(!options.value("enabled",false))return finish("disabled-by-rule");
  if(input.value("motionRetiming",json::object()).value("appliedDepartures",0)>0){
    best["motionRetiming"]["skipReason"]="existing-whole-plan-lineage-preserved";return best;
  }
  if(ranking!="energy-reduction"&&ranking!="chronological")return finish("unsupported-ranking");
  if(maximum==0||check_limit==0)return finish("budget-exhausted");
  if(!s.issues.empty())return finish("unsupported-source");
  auto initial=input;initial["report"]=check(s,initial);++replays;initial["measurements"]=demands(s,initial);best=initial;
  for(const auto &issue:initial.at("report").at("issues")){
    const auto rule=issue.at("rule").get<std::string>();
    if(rule=="E002"||rule=="E003"||rule=="E004"||rule=="E005")return finish("invalid-physical-path-or-finger-timeline");
  }
  bool has_extras=false;for(const auto &c:initial.at("contacts"))if(!base(c))has_extras=true;
  if(has_extras&&replays>=check_limit)return finish("budget-exhausted");
  auto boundary=freeze_extra_boundary(s,initial,options.value("allowUnresolvedExtraDiagnostic",false));
  if(has_extras)++replays; // The boundary helper independently replays once.
  if(!boundary.supported)return finish("extra-boundary-unresolved");
  auto necessity=finger_necessity(s);initial["fingerPolicy"]=finger_policy(s,initial,necessity);best=initial;
  auto motion=measure_contact_motion(initial);const auto &raw=motion.at("allContacts");
  if(!raw.at("measurementComplete").get<bool>())return finish("motion-unmeasurable");
  double energy0=raw.at("energyCoordinateSquaredPerSecond"),peak0=raw.at("peakSpeedCoordinatesPerSecond");
  const auto &cost=judgment::definition("execution").at("cost");
  double work0=initial.at("measurements").at("cost").at("total"),tail0=initial.at("measurements").at("tail2s");
  double side0=initial.at("measurements").at("ergonomics").at("baseIndexSideExposureCoordinateSquaredSeconds");
  double tail_limit=tail0+cost.at("nearTieFraction").get<double>()*std::max(1.,tail0);
  AdmissionReference nominal_reference;std::map<int,std::string> initial_anchors;
  if(actual_mode){nominal_reference=admission_reference(s,initial,necessity);auto initial_quality=execution_quality_measurements(s,initial,initial.at("report"));
    for(const auto &a:initial_quality.at("colorRoles").at("anchors"))
      if(a.contains("preferredHand"))initial_anchors[a.at("color")]=a.at("preferredHand");
  }
  std::vector<Recipe> recipes;
  for(std::size_t ci=0;ci<initial.at("contacts").size();++ci){const auto &c=initial.at("contacts")[ci];if(!base(c))continue;
    const auto &path=c.at("path");
    for(std::size_t ki=1;ki+1<path.size();++ki){const auto &a=path[ki-1],&b=path[ki],&z=path[ki+1];
      double ta=a.at("timeMs"),tb=b.at("timeMs"),tz=z.at("timeMs"),idle=tb-ta,dt=(tz-tb)/1000.;
      if(a.at("point")!=b.at("point")||idle<=0||dt<=0)continue;
      auto p=b.at("point").get<judgment::Point>(),q=z.at("point").get<judgment::Point>();
      double d=compat::hypot(q[0]-p[0],q[1]-p[1]);if(d<=0)continue;
      for(double fraction:{.25,.5,.75}){double shift=idle*fraction;
        recipes.push_back({ci,ki,tb,tb-shift,d*d/dt-d*d/(dt+shift/1000.)});}
    }
  }
  std::stable_sort(recipes.begin(),recipes.end(),[&](const Recipe &a,const Recipe &b){
    if(ranking=="energy-reduction"&&a.reduction!=b.reduction)return a.reduction>b.reduction;
    return std::tie(a.old_time,a.contact,a.knot,a.new_time)<std::tie(b.old_time,b.contact,b.knot,b.new_time);
  });
  const auto &margin=judgment::definition("techniques").at("margin");double phase=margin.at("phaseMs"),fraction=margin.at("spatialRadiusFraction");
  std::array<Offset,6> offsets{{{0,0,-phase},{0,0,phase},{-1.9/8.5*fraction,0,0},{1.9/8.5*fraction,0,0},{0,-2.5/8.5*fraction,0},{0,2.5/8.5*fraction,0}}};
  std::vector<json> baseline_reports,baseline_policies,baseline_geometry;bool baseline_ready=false;
  std::vector<AdmissionReference> baseline_references;std::vector<FrozenExtraBoundary> baseline_extras;
  auto best_score=std::tuple{side0,work0,energy0};
  ActualScore best_actual_score;if(actual_mode)best_actual_score=actual_score(s,initial,necessity,initial_anchors,side0,work0,energy0);
  for(const auto &recipe:recipes){
    if(proposals>=maximum||replays>=check_limit)break;
    ++proposals;auto candidate=initial;candidate["contacts"][recipe.contact]["path"][recipe.knot]["timeMs"]=recipe.new_time;
    auto report=check(s,candidate);++replays;candidate["report"]=report;json witness=recipe_json(recipe,initial);witness["status"]="rejected";
    std::set<std::string> nominal_new;
    if(actual_mode){witness["actualAdmission"]=actual_admission(s,candidate,necessity,nominal_reference,boundary);
      if(!witness.at("actualAdmission").at("valid").get<bool>()){witness["reason"]="actual-requirement-risk-margin-or-extra-regression";audit.push_back(std::move(witness));continue;}
      auto now=actual_hits(report);std::set_difference(now.begin(),now.end(),nominal_reference.hits.begin(),nominal_reference.hits.end(),std::inserter(nominal_new,nominal_new.end()));
      witness["nominalNewJudgments"]=nominal_new;
    }else if(report!=initial.at("report")){witness["reason"]="actual-full-report-changed";audit.push_back(std::move(witness));continue;}
    auto policy=finger_policy(s,candidate,necessity);
    if((!actual_mode&&policy!=initial.at("fingerPolicy"))||!preserves_extra_boundary(s,boundary,candidate,report)){
      witness["reason"]="actual-policy-or-frozen-extra-boundary";audit.push_back(std::move(witness));continue;
    }
    auto now_motion=measure_contact_motion(candidate);const auto &m=now_motion.at("allContacts");
    if(!m.at("measurementComplete").get<bool>()){witness["reason"]="motion-unmeasurable";audit.push_back(std::move(witness));continue;}
    double energy=m.at("energyCoordinateSquaredPerSecond"),peak=m.at("peakSpeedCoordinatesPerSecond");
    auto measures=demands(s,candidate);double work=measures.at("cost").at("total"),tail=measures.at("tail2s");
    double side=measures.at("ergonomics").at("baseIndexSideExposureCoordinateSquaredSeconds");
    witness["motion"]=now_motion;witness["W"]=work;witness["tail2s"]=tail;witness["sideExposure"]=side;
    if(energy>=energy0-eps||peak>peak0+eps||work>work0+eps||tail>tail_limit+eps||side>side0+eps){
      witness["reason"]="fixed-input-motion-work-side-or-tail-gate";audit.push_back(std::move(witness));continue;
    }
    if(!baseline_ready){
      if(replays+6+(actual_mode&&has_extras?6:0)>check_limit){witness["reason"]="baseline-probe-budget-exhausted";audit.push_back(std::move(witness));break;}
      for(const auto &offset:offsets){auto p=perturb(initial,offset);p["report"]=check(s,p);++replays;
        baseline_reports.push_back(p.at("report"));baseline_policies.push_back(finger_policy(s,p,necessity));
        baseline_geometry.push_back(has_extras?execution_ergonomics(p).at("sameHandGeometry"):json(nullptr));
        if(actual_mode){baseline_references.push_back(admission_reference(s,p,necessity));
          baseline_extras.push_back(freeze_extra_boundary(s,p,options.value("allowUnresolvedExtraDiagnostic",false)));if(has_extras)++replays;}
      }
      baseline_ready=true;
    }
    bool pass=true;json probe_audit=json::array();
    for(std::size_t pi=0;pi<offsets.size();++pi){
      if(replays>=check_limit){pass=false;witness["reason"]="candidate-probe-budget-exhausted";break;}
      auto p=perturb(candidate,offsets[pi]);auto r=check(s,p);++replays;p["report"]=r;
      bool equal=r==baseline_reports[pi]&&finger_policy(s,p,necessity)==baseline_policies[pi];
      json actual_validation;
      if(actual_mode){actual_validation=actual_admission(s,p,necessity,baseline_references[pi],baseline_extras[pi],nominal_new);
        equal=actual_validation.at("valid");}
      if(has_extras){auto geometry=execution_ergonomics(p).at("sameHandGeometry");const auto &before=baseline_geometry[pi];
        if(geometry.is_null()||before.is_null()){if(geometry!=before)equal=false;}
        else for(auto it=geometry.begin();it!=geometry.end();++it)if(it.value().get<double>()>before.at(it.key()).get<double>()+eps)equal=false;
      }
      probe_audit.push_back({{"offset",offsets[pi]},{"actualReportAndPolicyEqualToPerturbedInput",r==baseline_reports[pi]&&finger_policy(s,p,necessity)==baseline_policies[pi]},
        {"admissionPassed",equal},{"actualAdmission",actual_validation}});
      if(!equal){pass=false;witness["reason"]="full-final-hand-relative-probe-conflict";break;}
    }
    witness["finalHandProbes"]=std::move(probe_audit);
    if(pass){witness["status"]="replay-admissible";alternatives.push_back(witness);
      auto score=std::tuple{side,work,energy};ActualScore candidate_score;
      if(actual_mode)candidate_score=actual_score(s,candidate,necessity,initial_anchors,side,work,energy);
      bool better=actual_mode?candidate_score<best_actual_score:(!applied||score<best_score);
      if(better){
        if(actual_mode)best_actual_score=candidate_score;
        best_score=score;candidate["report"]=std::move(report);candidate["measurements"]=std::move(measures);
        candidate["fingerPolicy"]=std::move(policy);best=std::move(candidate);applied=true;}
    }
    audit.push_back(std::move(witness));
  }
  auto result=finish(applied?"retimed":"unchanged");
  result["motionRetiming"]["fixedInputWorkLimit"]=work0;result["motionRetiming"]["fixedInputTailLimit"]=tail_limit;
  result["motionRetiming"]["inputMotion"]=motion;result["motionRetiming"]["frozenExtras"]=extra_boundary_audit(boundary);
  if(actual_mode){json anchors=json::array();for(const auto &[color,hand]:initial_anchors)anchors.push_back({{"color",color},{"hand",hand}});
    result["motionRetiming"]["fixedInitialKnownColorHands"]=anchors;result["motionRetiming"]["wholePoolPublicSelectionStillRequired"]=true;}
  result["motionRetiming"]["candidatePoolSize"]=recipes.size();return result;
}
}
