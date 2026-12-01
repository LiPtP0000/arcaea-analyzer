#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/alternatives.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <map>
#include <optional>
#include <set>

namespace arcaea::schedule {
namespace {
using judgment::Point;
constexpr double eps=1e-7;
struct Event { std::string source,judgment,contact,finger;double time,nominal; };
using Run=std::array<Event,3>;
Point at(const json &c,double time){
  const auto &path=c.at("path");
  auto next=std::upper_bound(path.begin(),path.end(),time,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
  if(next==path.begin())return path.front().at("point").get<Point>();
  if(next==path.end())return path.back().at("point").get<Point>();
  const auto &a=*std::prev(next);double f=(time-a.at("timeMs").get<double>())/(next->at("timeMs").get<double>()-a.at("timeMs").get<double>());
  auto p=a.at("point").get<Point>(),q=next->at("point").get<Point>();return {p[0]+f*(q[0]-p[0]),p[1]+f*(q[1]-p[1])};
}
std::set<std::string> hits(const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
std::set<std::string> risks(const json &r){std::set<std::string> out;if(red_repair_phase)return out;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;}
bool includes(const std::set<std::string> &a,const std::set<std::string> &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
bool parent_supported(const json &plan,const json &report){
  if(report.at("status")!="valid"||!report.at("sourceIssues").empty()||!report.at("timelineAudit").at("ambiguities").empty())return false;
  for(const auto &c:plan.at("contacts"))if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")return false;
  return true;
}
json source_ids(const Run &run){json out=json::array();for(const auto &e:run)out.push_back(e.source);return out;}
std::vector<Run> runs(const judgment::Source &s,const json &plan,const json &report){
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const json*> contacts;for(const auto &c:plan.at("contacts"))contacts[c.at("id")]=&c;
  std::vector<Event> events;std::vector<double> nominal;
  for(const auto &h:report.at("judgmentHits")){
    const auto &o=*objects.at(h.at("source"));if(o.kind!="tap"&&o.kind!="sky")continue;
    const auto &c=*contacts.at(h.at("contact"));events.push_back({o.id,h.at("judgment"),h.at("contact"),c.at("finger"),h.at("timeMs"),o.time});nominal.push_back(o.time);
  }
  std::sort(events.begin(),events.end(),[](const Event &a,const Event &b){return a.time!=b.time?a.time<b.time:a.source<b.source;});std::sort(nominal.begin(),nominal.end());
  const auto spec=judgment::definition("techniques").at("taxonomy");double packet=spec.at("packetMs"),gap=spec.at("runBreakMs");
  std::vector<Run> out;std::vector<Event> current;
  auto flush=[&](){if(current.size()==3)out.push_back({current[0],current[1],current[2]});current.clear();};
  for(const auto &e:events){
    auto count=std::upper_bound(nominal.begin(),nominal.end(),e.nominal+packet)-std::lower_bound(nominal.begin(),nominal.end(),e.nominal-packet);
    if(count!=1){flush();continue;}
    // maximumRunMs bounds display motifs, not a complete comparison. Cutting
    // a longer run there could turn its final three inputs into a false
    // "whole" counterexample. Only actual hand/packet/gap boundaries qualify.
    if(!current.empty()&&(e.finger[0]!=current.back().finger[0]||e.time-current.back().time<=0||e.time-current.back().time>gap))flush();
    current.push_back(e);
  }
  flush();return out;
}
std::vector<double> leads(){
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  double transfer=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
  return {2*phase+dwell,2*phase+transfer/2,2*phase+transfer};
}
struct Recipe {Run run;const json *held=nullptr,*press=nullptr;double lead=0;std::string fresh;};
std::optional<Recipe> recipe(const judgment::Source &s,const json &plan,const json &report,const json &claim,std::string &reason){
  if(!claim.is_object()||!claim.contains("sources")||!claim.contains("heldContact")||!claim.contains("pressContact")||!claim.contains("leadMs")){reason="Missing recipe fields";return {};}
  auto choices=runs(s,plan,report);auto run=std::find_if(choices.begin(),choices.end(),[&](const Run &r){return source_ids(r)==claim.at("sources");});
  if(run==choices.end()){reason="Sources are not one complete maximal three-event same-hand run";return {};}
  double lead=claim.at("leadMs");auto registered=leads();if(std::none_of(registered.begin(),registered.end(),[&](double d){return std::abs(d-lead)<eps;})){reason="Release lead is outside the registered proposal family";return {};}
  const json *held=nullptr,*press=nullptr;
  for(const auto &c:plan.at("contacts")){if(c.at("id")==claim.at("heldContact"))held=&c;if(c.at("id")==claim.at("pressContact"))press=&c;}
  if(!held||!press||press->at("id")!=run->at(1).contact||held->at("finger")==press->at("finger")){reason="Recipe does not move the middle press to the opposite index";return {};}
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs"),t=run->at(1).time;
  if(press->at("endMs").get<double>()-press->at("startMs").get<double>()>dwell+eps||held->at("startMs").get<double>()+dwell+phase>=t-lead||held->at("endMs").get<double>()<=t+dwell+2*phase){reason="Insufficient isolated-down or control interior margin";return {};}
  auto point=press->at("path").front().at("point").get<Point>();
  for(const auto &k:press->at("path")){auto q=k.at("point").get<Point>();if(compat::hypot(q[0]-point[0],q[1]-point[1])>eps){reason="Moved down is not stationary";return {};}}
  int actual=0;for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==press->at("id")){++actual;if(h.at("source")!=run->at(1).source){reason="Moved episode has additional actual obligations";return {};}}
  if(actual!=1){reason="Moved episode is not one actual discrete input";return {};}
  std::string fresh=held->at("id").get<std::string>()+"-role-alternative-"+run->at(1).source;
  while(std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==fresh;}))fresh+="-next";
  return Recipe{*run,held,press,lead,fresh};
}
json alternative(const judgment::Source &s,const json &parent,const Recipe &r,double us,double ds){
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  double up=r.run[1].time-r.lead+us,down=r.run[1].time+ds,ret=down+dwell+phase;auto prefix=*r.held,suffix=*r.held;auto point=r.press->at("path").front().at("point");
  json a=json::array(),b=json::array();for(const auto &k:r.held->at("path"))if(k.at("timeMs").get<double>()<up)a.push_back(k);
  a.push_back({{"timeMs",up},{"point",at(*r.held,up)}});b.push_back({{"timeMs",down},{"point",point}});b.push_back({{"timeMs",down+dwell},{"point",point}});b.push_back({{"timeMs",ret},{"point",at(*r.held,ret)}});
  for(const auto &k:r.held->at("path"))if(k.at("timeMs").get<double>()>ret)b.push_back(k);
  prefix["path"]=std::move(a);prefix["endMs"]=up;prefix["method"]="protected-role-prefix";
  suffix["path"]=std::move(b);suffix["startMs"]=down;suffix["pressSource"]=r.run[1].source;suffix["id"]=r.fresh;suffix["method"]="protected-role-alternative";suffix["sources"]=json::array();
  std::set<std::string> discrete;for(const auto &o:s.objects)if(o.kind=="tap"||o.kind=="sky")discrete.insert(o.id);
  for(const auto &id:r.held->at("sources"))if(!discrete.count(id))suffix["sources"].push_back(id);suffix["sources"].push_back(r.run[1].source);
  json cs=json::array();for(const auto &c:parent.at("contacts"))if(c.at("id")==r.held->at("id"))cs.push_back(prefix);else if(c.at("id")!=r.press->at("id"))cs.push_back(c);cs.push_back(std::move(suffix));
  return {{"format","execution-plan/2"},{"contacts",std::move(cs)}};
}
json inspect(const json &old,const json &report,const json &alt,const Recipe &r,double us,double ds,const std::set<std::string> &nominal_hits){
  auto now=hits(report),old_hits=hits(old),now_risks=risks(report),old_risks=risks(old);json duplicate=json::array();
  if(ds!=0)for(const auto &w:report.at("warnings"))if(w.at("rule")=="T002"&&w.at("source")==r.run[1].source){now_risks.erase(w.at("judgment"));duplicate.push_back(w.at("judgment"));}
  bool protected_up=false,cooling_up=false,moved=false;double release=r.run[1].time-r.lead+us;
  for(const auto &e:report.at("timelineAudit").at("dye"))if(e.value("contact",json(nullptr))==r.held->at("id")&&std::abs(e.at("timeMs").get<double>()-release)<eps){
    if(e.at("kind")=="protected-up")protected_up=true;
    if(e.at("kind")=="cooldown-start")cooling_up=true;
  }
  // Every coloured up is explicitly logged by the common timeline. A colour-
  // free hold lift needs no stored protection; coloured unprotected ups do.
  bool color_free=!protected_up&&!cooling_up,safe_release=protected_up||color_free;
  std::map<std::string,std::string> fingers;for(const auto &c:alt.at("contacts"))fingers[c.at("id")]=c.at("finger");
  std::vector<std::pair<double,std::string>> motif;for(const auto &h:report.at("judgmentHits"))for(const auto &e:r.run)if(h.at("source")==e.source){motif.push_back({h.at("timeMs"),fingers.at(h.at("contact")).substr(0,1)});if(e.source==r.run[1].source&&h.at("contact")==r.fresh)moved=true;}
  std::sort(motif.begin(),motif.end());json hands=json::array();for(const auto &e:motif)hands.push_back(e.second);bool alternating=hands.size()==3&&hands[0]!=hands[1]&&hands[1]!=hands[2];
  bool valid=report.at("status")=="valid"&&report.at("sourceIssues").empty()&&report.at("timelineAudit").at("ambiguities").empty()&&
    includes(now,old_hits)&&includes(now,nominal_hits)&&includes(old_risks,now_risks)&&report.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&safe_release&&moved&&alternating;
  return {{"valid",valid},{"hands",hands},{"hits",now.size()},{"errors",report.at("issues").size()},{"reportedRisks",report.at("warnings").size()},
    {"duplicateTemporalProbeIds",duplicate},{"actualProtectedUp",protected_up},{"colorFreeRelease",color_free},{"unprotectedColoredUp",cooling_up},
    {"actualMiddlePressMoved",moved},{"wholeRunAlternates",alternating}};
}
}
json propose_role_alternatives(const judgment::Source &s,const json &plan){
  const auto settings=judgment::definition("execution").at("search").value("roleAlternatives",json::object());json claims=json::array();
  const auto &report=plan.at("report");if(!settings.value("enabled",false)||!parent_supported(plan,report))return claims;
  auto possibilities=runs(s,plan,report);double before=demands(s,plan).at("cost").at("total"),budget=judgment::definition("execution").at("cost").at("burdenBudget");int attempts=0,scanned=0;
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  for(const auto &run:possibilities){
    if(++scanned>settings.value("maximumRuns",6))break;
    for(const auto &held:plan.at("contacts")){
      if(held.at("finger")==run[1].finger)continue;
      for(double lead:leads()){
        if(attempts>=settings.value("maximumNominalProposals",4)||claims.size()>=settings.value("maximumClaims",2u))return claims;
        if(held.at("startMs").get<double>()+dwell+phase>=run[1].time-lead||held.at("endMs").get<double>()<=run[1].time+dwell+2*phase)continue;
        json claim={{"sources",source_ids(run)},{"heldContact",held.at("id")},{"pressContact",run[1].contact},{"leadMs",lead}};std::string reason;auto parsed=recipe(s,plan,report,claim,reason);if(!parsed)continue;
        ++attempts;auto alt=alternative(s,plan,*parsed,0,0);auto replay=check(s,alt);auto summary=inspect(report,replay,alt,*parsed,0,0,hits(replay));
        double work=demands(s,alt).at("cost").at("total");if(summary.at("valid")==true&&work<=before*budget+eps){claims.push_back(claim);break;}
      }
      if(!claims.empty()&&claims.back().at("sources")==source_ids(run))break;
    }
  }
  return claims;
}
json verify_role_alternatives(const judgment::Source &s,const json &plan,const json &report){
  json result={{"method","full-source-three-event-alternation-counterexample/2"},{"accepted",json::array()},{"rejected",json::array()},
    {"parentExecutionUnchanged",true},{"jointCompositionClaim",false},{"wholeMaximalRunRequired",true},{"displayDurationIsProofBoundary",false},{"proofScope","complete-maximal-runs-of-exactly-three-events"},{"longerRuns","out-of-proof-scope; no necessity or optimality claim"}};
  const auto settings=judgment::definition("execution").at("search").value("roleAlternatives",json::object());
  const auto &claims=plan.at("roleAlternativeClaims");
  if(!settings.value("enabled",false)||!parent_supported(plan,report)||!claims.is_array()||claims.size()>settings.value("maximumClaims",2u)){
    result["rejected"].push_back({{"reason","Unregistered recipe list or incomplete/ambiguous/non-index parent"}});return result;
  }
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),budget=judgment::definition("execution").at("cost").at("burdenBudget");
  auto old_measure=demands(s,plan);double before=old_measure.at("cost").at("total");
  for(const auto &claim:claims){
    try {
      std::string reason;auto parsed=recipe(s,plan,report,claim,reason);
      if(!parsed){result["rejected"].push_back({{"recipe",claim},{"reason",reason}});continue;}
      auto alt=alternative(s,plan,*parsed,0,0);auto nominal=check(s,alt);auto nominal_hits=hits(nominal);auto nominal_check=inspect(report,nominal,alt,*parsed,0,0,nominal_hits);auto measures=demands(s,alt);
      json witness={{"id","role-alternative-"+std::to_string(result.at("accepted").size()+result.at("rejected").size())},
        {"sources",claim.at("sources")},{"recipe",claim},{"oldFinger",parsed->press->at("finger")},{"alternativeFinger",parsed->held->at("finger")},
        {"beforeHands",json::array({parsed->run[0].finger.substr(0,1),parsed->run[1].finger.substr(0,1),parsed->run[2].finger.substr(0,1)})},
        {"nominal",nominal_check},{"WBefore",before},{"WAlternative",measures.at("cost").at("total")},{"tailBefore",old_measure.at("tail2s")},
        {"tailAlternative",measures.at("tail2s")},{"sourceJudgments",s.ticks.size()},{"phaseVariants",json::array()}};
      bool valid=nominal_check.at("valid")==true&&measures.at("cost").at("total").get<double>()<=before*budget+eps;
      if(valid)for(double us:endpoint_shifts(phase)){OuterNominalReplay outer_probe(us!=0);if(!valid)break;for(double ds:endpoint_shifts(phase)){OuterNominalReplay outer_probe(ds!=0);
        auto changed=alternative(s,plan,*parsed,us,ds);auto r=check(s,changed);auto summary=inspect(report,r,changed,*parsed,us,ds,nominal_hits);summary["upShiftMs"]=us;summary["downShiftMs"]=ds;witness["phaseVariants"].push_back(summary);
        if(summary.at("valid")!=true){valid=false;break;}
      }}
      witness["timingVariantsChecked"]=witness.at("phaseVariants").size();
      if(valid){witness["meaning"]="The complete three-event run has a stable alternating execution within the registered work allowance; the selected execution is unchanged";result["accepted"].push_back(std::move(witness));}
      else {witness["reason"]="Nominal or independently shifted execution fails full-source/margin/protection/work requirements";result["rejected"].push_back(std::move(witness));}
    } catch(const std::exception &error){result["rejected"].push_back({{"reason","Invalid recipe fields"},{"detail",error.what()}});}
  }
  return result;
}
json optimize_role_handoff(const judgment::Source &s,const json &input){
  const auto settings=judgment::definition("execution").at("search").value("handoffOptimization",json::object());
  if(!settings.value("enabled",false))return input;
  auto best=input;best["report"]=check(s,best);best["measurements"]=demands(s,best);
  // The cap belongs to this plan's lineage, including resumed portfolio runs.
  // Rechecking a previously refined seed must not compound untested handoffs.
  if(input.value("handoffOptimization",json::object()).value("appliedHandoffs",0)>0)return best;
  json audit={{"method","one-verified-index-handoff/1"},{"maximumAppliedHandoffs",1},{"appliedHandoffs",0},{"globalOptimalityClaim",false},{"candidates",json::array()}};
  if(!parent_supported(best,best.at("report"))){audit["status"]="not-applied";audit["reason"]="Parent lacks complete unambiguous two-index replay";best["handoffOptimization"]=audit;return best;}
  auto claims=propose_role_alternatives(s,best),claimed=best;claimed["roleAlternativeClaims"]=claims;
  auto verified=verify_role_alternatives(s,claimed,best.at("report"));
  const auto cost=judgment::definition("execution").at("cost");double before=best.at("measurements").at("cost").at("total"),tail_before=best.at("measurements").at("tail2s");
  double work_limit=before*cost.at("burdenBudget").get<double>(),tolerance=cost.at("nearTieFraction").get<double>()*std::max(1.,tail_before);
  double selected_work=before,selected_tail=tail_before;std::optional<json> selected;json selected_proof;
  for(const auto &proof:verified.at("accepted")){
    std::string reason;auto parsed=recipe(s,best,best.at("report"),proof.at("recipe"),reason);if(!parsed)continue;
    auto candidate=alternative(s,best,*parsed,0,0);candidate["report"]=check(s,candidate);candidate["measurements"]=demands(s,candidate);
    double work=candidate.at("measurements").at("cost").at("total"),tail=candidate.at("measurements").at("tail2s");
    bool wins=work<=work_limit+eps&&tail<=tail_before+tolerance+eps&&
      (tail<selected_tail-tolerance||(std::abs(tail-selected_tail)<=tolerance&&work<selected_work-eps));
    audit["candidates"].push_back({{"sources",proof.at("sources")},{"work",work},{"tail2s",tail},{"timingVariantsChecked",proof.at("timingVariantsChecked")},{"winsFixedObjective",wins}});
    if(wins){selected=std::move(candidate);selected_work=work;selected_tail=tail;selected_proof=proof;}
  }
  if(selected){
    best["contacts"]=std::move((*selected)["contacts"]);best["report"]=std::move((*selected)["report"]);best["measurements"]=std::move((*selected)["measurements"]);
    best.erase("roleAlternativeClaims");audit["status"]="improved";audit["appliedHandoffs"]=1;audit["selectedEvidence"]=std::move(selected_proof);
  }else audit["status"]="unchanged";
  audit["WBefore"]=before;audit["WAfter"]=selected_work;audit["tailBefore"]=tail_before;audit["tailAfter"]=selected_tail;
  audit["workLimit"]=work_limit;audit["fixedTailLimit"]=tail_before+tolerance;audit["verifiedAlternativeCount"]=verified.at("accepted").size();
  best["handoffOptimization"]=std::move(audit);return best;
}
}
