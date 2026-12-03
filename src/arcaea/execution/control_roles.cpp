#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/source_windows.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/policy.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>

namespace arcaea::schedule {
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
  return {{"method","rules-fixed-arc-hand-assignment/1"},{"acquisitionHandViolations",m.violations},{"sameColorHandovers",m.handovers},
    {"unit","actual physical-hand acquisition episodes and handovers"},{"assignments",anchors},{"acquisitions",rows},
    {"declaredRolesUsed",false},{"hardExecutionConstraint",true},{"gameMechanismClaim",false}};
}
std::string required_arc_hand(int color){
  const auto &hands=judgment::definition("execution").at("arcHandAssignment").at("colorToHand");
  auto key=std::to_string(color);return hands.contains(key)?hands.at(key).get<std::string>():std::string();
}
bool arc_hand_allowed(const judgment::Object &o,const std::string &finger){
  const auto bound=solve_tool_finger(o);if(!bound.empty())return bound==finger;
  if(o.kind!="arc")return true;auto hand=required_arc_hand(int(o.arc.color));
  return hand.empty()||(!finger.empty()&&finger.substr(0,1)==hand);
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
namespace {
json arc_hand_observations(const judgment::Source &s,const json &plan,const json &report,bool deduplicate=false,bool apply_exemptions=true){
  const auto invocations=witnessed_technique_invocations(s,plan,report);
  std::map<std::string,std::string> fingers;for(const auto &c:plan.at("contacts"))fingers[c.at("id")]=c.at("finger");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  json out=json::array();std::set<std::pair<std::string,int>> seen;
  auto observe=[&](const std::string &id,int color,double time,const json &source,const char *kind,const json &tick){
    auto hand=required_arc_hand(color);auto f=fingers.find(id);if(hand.empty()||f==fingers.end()||f->second.substr(0,1)==hand||(apply_exemptions&&invoked_arc_hand(invocations,source,f->second,time))||(deduplicate&&!seen.emplace(id,color).second))return;
    out.push_back({{"contact",id},{"finger",f->second},{"color",color},{"requiredHand",hand},{"timeMs",time},{"source",source},{"evidence",kind}});
    if(!deduplicate&&!tick.is_null())out.back()["judgment"]=tick;
  };
  // Acquisition counts even if no tick was earned; labels on a contact do not
  // authorize a hand. Incidental control and auxiliary dye are included.
  if(report.contains("timelineAudit"))for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"){
    // Native replay records the unit that actually acquired this contact.
    // Other simultaneously present units of the same color are not evidence.
    json source=e.value("source",json(nullptr));
    if(source.is_null())for(const auto &c:plan.at("contacts"))if(c.at("id")==e.at("contact")){
      double t=e.at("timeMs");auto p=stage2_util::path_at(c,t);
      for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color==e.at("color").get<int>()&&s.present(o,t)&&s.accepts(o,p,t)){source=o.id;break;}}
    }
    observe(e.at("contact"),e.at("color"),e.at("timeMs"),source,"actual-dye-acquisition",nullptr);
  }
  if(report.contains("judgmentHits"))for(const auto &h:report.at("judgmentHits")){
    auto o=objects.find(h.at("source"));if(o!=objects.end()&&o->second->kind=="arc")observe(h.at("contact"),int(o->second->arc.color),h.at("timeMs"),h.at("source"),"actual-arc-judgment",h.at("judgment"));
  }
  return out;
}
using HandLedger=std::map<std::string,std::size_t>;
HandLedger hand_ledger(const json &observations){
  HandLedger out;for(const auto &v:observations)++out[json({v.at("contact"),v.at("color"),v.at("source"),v.at("evidence"),v.value("judgment",json(nullptr))}).dump()];return out;
}
bool ledger_contains(const HandLedger &before,const HandLedger &after){
  for(const auto &[key,count]:after){auto i=before.find(key);if(i==before.end()||i->second<count)return false;}return true;
}
}
json arc_hand_violations(const judgment::Source &s,const json &plan,const json &report){
  // Public E007 accounting stays one issue per actual contact/color pair.
  // Repair progress additionally needs every acquisition and judgment, so
  // correcting one episode does not require clearing all other episodes first.
  return arc_hand_observations(s,plan,report,true);
}
json arc_hand_exemption_audit(const judgment::Source &s,const json &plan,const json &report){
  const auto declared=validated_technique_invocations(s,plan);
  const auto rows=witnessed_technique_invocations(s,plan,report);json events=json::array();
  if(!rows.empty())for(auto e:arc_hand_observations(s,plan,report,false,false))
    for(const auto &r:rows)if(invoked_arc_hand(json::array({r}),e.at("source"),e.at("finger"),e.at("timeMs"))){
      e["invocation"]=r.at("id");events.push_back(std::move(e));break;
    }
  return {{"rule","E007"},{"invocations",declared},{"witnessedInvocations",rows},{"exemptedEvents",events},{"otherRulesExempted",false},{"necessityClaim",false}};
}
std::size_t actual_arc_hand_event_count(const judgment::Source &s,const json &plan,const json &report){return arc_hand_observations(s,plan,report).size();}
json actual_arc_hand_events(const judgment::Source &s,const json &plan,const json &report){
  auto observations=arc_hand_observations(s,plan,report);json ledger=json::object();
  for(const auto &[key,count]:hand_ledger(observations))ledger[key]=count;
  return {{"count",observations.size()},{"ledger",ledger},{"identity","Source-keyed actual acquisitions and stable consumed judgment IDs, with multiplicity; clocks excluded"}};
}
bool preserves_actual_arc_hand_events(const judgment::Source &s,const json &before,const json &old,const json &after,const json &next){
  return ledger_contains(hand_ledger(arc_hand_observations(s,before,old)),hand_ledger(arc_hand_observations(s,after,next)));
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
json repair_arc_hand_controls(const judgment::Source &s,const json &input){
  RedRepairPhase repair_phase(input.at("report"));
  // Draft construction retains its existing budget. Explicit whole-plan
  // repair first closes composite input/margin obligations, then separates
  // the remaining physical acquisition packets.
  auto best=input;
  const bool has_extras=std::any_of(input.at("contacts").begin(),input.at("contacts").end(),[](const json &c){return c.at("finger")!="L.index"&&c.at("finger")!="R.index";});
  RepairBudget deadline(2.);
  if(input.contains("repairOptions")&&std::any_of(input.at("report").at("issues").begin(),input.at("report").at("issues").end(),[](const json &e){return e.at("rule")!="E007";})){
    const auto &pending=input.at("report").at("issues");
    bool composite=pending.size()>8&&std::any_of(pending.begin(),pending.end(),[](const json &e){return e.at("rule")=="E001"||e.at("rule")=="T003";});
    if(composite){json history=json::array(),prelude=json::array();stage2_transactions_pass(s,best,history,prelude,repair_deadline);if(!prelude.empty())best["acquisitionPreludeAudit"]=prelude;}
    best=repair_acquisition_packets(s,best);
  }
  json audit=json::array();
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  static const double transfer_ms=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
  const double rx=1.9/8.5,ry=2.5/8.5;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  auto chronological_arcs=s.arc_objects;
  std::stable_sort(chronological_arcs.begin(),chronological_arcs.end(),[&](auto a,auto b){return std::pair{s.objects[a].time,s.objects[a].end}<std::pair{s.objects[b].time,s.objects[b].end};});
  auto hits=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;};
  auto failures=[](const json &r){return stable_rule_keys(r,{"E007"});};
  auto risks=[](const json &r){std::set<std::string> ids;if(red_repair_phase)return ids;for(const auto &h:r.at("warnings"))ids.insert(h.at("rule").get<std::string>()+h.at("judgment").get<std::string>());return ids;};
  auto physical=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("timelineAudit").at("physicalInputConsumptions"))ids.insert(json({h.at("source"),h.at("contact"),h.at("targetJudgmentHit")}).dump());return ids;};
  auto contains=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  auto violations=[&](const json &p,const json &r){return arc_hand_observations(s,p,r);};
  auto preserves=[&](const json &p,const json &r,const json &old_plan,const json &old){return contains(hits(r),hits(old))&&contains(failures(old),failures(r))&&contains(risks(old),risks(r))&&physical(r)==physical(old)&&contains(stable_event_rows(old.at("timelineAudit").at("ambiguities")),stable_event_rows(r.at("timelineAudit").at("ambiguities")))&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&preserves_actual_arc_hand_events(s,old_plan,old,p,r);};
  auto shifted=[](json p,double delta){for(auto &c:p["contacts"]){if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;c["startMs"]=c.at("startMs").get<double>()+delta;c["endMs"]=c.at("endMs").get<double>()+delta;for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+delta;}return p;};
  int proposals=0,paired_proposals=0,corridor_proposals=0,terminal_proposals=0;json rejected=json::object();
  std::set<std::pair<std::string,std::string>> attempted;
  // Composite acquisition can spend the entire nested budget before the
  // first E007 proposal. Give certified multi-finger controls their own
  // bounded progress slice; restore the parent's deadline on every exit.
  struct ControlSlice {
    std::chrono::steady_clock::time_point saved=repair_deadline;
    explicit ControlSlice(bool enabled){if(enabled){auto now=std::chrono::steady_clock::now();repair_deadline=std::max(saved,std::min(now+std::chrono::seconds(2),solve_deadline-std::chrono::seconds(2)));}}
    ~ControlSlice(){repair_deadline=saved;}
  } control_slice(has_extras);
  try{
    best["report"]=check(s,best);
    auto boundary=freeze_extra_boundary(s,best);
    audit.push_back({{"method","arc-hand-boundary"},{"hasExtras",boundary.hasExtras},{"supported",boundary.supported}});
    if(!boundary.supported){best["arcHandRepairAudit"]=audit;return best;}
    const auto necessity=boundary.hasExtras?boundary.necessity:Necessity{};
    const int proposal_limit=(boundary.hasExtras?48:24)+25;
    for(int round=0;round<(boundary.hasExtras?24:12);++round){
      auto bad=arc_hand_violations(s,best,best.at("report"));if(bad.empty())break;
      auto before_observations=violations(best,best.at("report"));auto before_pairs=bad.size();
      // Repeated acquisition clocks alone are not progress: stable Source
      // identities and judgment IDs above form a multiset. A candidate must
      // remove actual events without introducing any other wrong-hand event.
      bad=before_observations;
      auto old_motion=measure_route_motion(best);const auto &old_peak=old_motion.at("peakSpeed");
      double peak_limit=route_peak_speed_trigger();
      if(!old_peak.is_null())peak_limit=std::max(peak_limit,old_peak.get<double>());
      bool progress=false;
      auto admit=[&](json candidate,const char *method,bool freeze_extras=false,bool preserve_peak=false){
        repair_checkpoint();if(proposals>=proposal_limit)return false;++proposals;
        auto reject=[&](const char *why){auto &n=rejected[std::string(method)+":"+why];n=n.is_number()?n.get<int>()+1:1;return false;};
        if(!review_repair_admission(s,best,candidate).at("admitted").get<bool>())return reject("transition-motion");
        auto motion=measure_route_motion(candidate);const auto &peak=motion.at("peakSpeed");if(peak.is_null()||peak.get<double>()>peak_limit+1e-7||(preserve_peak&&!old_peak.is_null()&&peak.get<double>()>old_peak.get<double>()+1e-7))return reject("route-motion");
        if(!same_hand_geometry_compliant(candidate)||!same_hand_techniques_compliant(s,candidate))return reject("same-hand-geometry");
        auto r=check(s,candidate);auto after_observations=violations(candidate,r);if(!preserves(candidate,r,best,best.at("report"))||after_observations.size()>=before_observations.size())return reject("replay-ledgers");
        if(freeze_extras&&!preserves_extra_boundary(s,boundary,candidate,r,false))return reject("extra-boundary");
        candidate["report"]=r;auto policy=finger_policy(s,candidate,necessity);
        if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>()||!contains(stable_rule_keys(best.at("report"),{"E001","E002","E003","E004","E005","E006"}),stable_rule_keys(r,{"E001","E002","E003","E004","E005","E006"})))return false;
        candidate["fingerPolicy"]=std::move(policy);
        if(repair_outer_gate())for(double shift:{-phase,phase}){OuterNominalReplay outer_probe;auto old=shifted(best,shift),next=shifted(candidate,shift);auto before=check(s,old),after=check(s,next);old["report"]=before;auto shifted_boundary=freeze_extra_boundary(s,old);if(!preserves(next,after,old,before)||!preserves_extra_boundary(s,shifted_boundary,next,after))return false;}
        audit.push_back({{"method",method},{"before",before_pairs},{"after",arc_hand_violations(s,candidate,r).size()},{"wrongHandEventsBefore",before_observations.size()},{"wrongHandEventsAfter",after_observations.size()},{"progressUnit","actual acquisitions and stable judgment IDs; Source-keyed multiset, not event-clock shifts"},{"peakSpeedBefore",old_peak},{"peakSpeedAfter",peak},{"peakSpeedLimit",peak_limit}});
        candidate["report"]=std::move(r);best=std::move(candidate);progress=true;return true;
      };
      // Adjacent short blue/red units can repeatedly reacquire both existing
      // controllers. Separate the pair in one transaction: clearing only the
      // first offending hand can move the same steal to its peer or next unit.
      // Offsets and horizons are proposals; all actual events, inputs, scope
      // and continuous motion still pass the unchanged full replay gates.
      for(const auto &v:bad){
        if(progress||proposals>=proposal_limit||paired_proposals>=9)break;
        const double time=v.at("timeMs");
        int short_units=0;bool blue=false,red=false;std::array<judgment::Point,2> centers{};std::array<int,2> counts{};
        for(auto oi:s.arc_objects){const auto &unit=s.objects[oi];
          if(unit.auxiliary||unit.end-unit.time>8*phase||unit.end<time-8*phase||unit.time>time+8*phase)continue;
          int color=int(unit.arc.color);if(color!=0&&color!=1)continue;
          auto q=s.target(unit,std::clamp(time,unit.time,unit.end));for(int axis=0;axis<2;++axis)centers[color][axis]+=q[axis];++counts[color];
          if(color==0){blue=true;++short_units;}else {red=true;++short_units;}
        }
        if(short_units<3||!blue||!red)continue;
        // Source geometry, rather than left/right screen placement, selects
        // the separation direction. Normalize by the same hitbox axes so
        // crossing and vertical chains reflect with their physical hands.
        judgment::Point direction{(centers[0][0]/counts[0]-centers[1][0]/counts[1])/rx,
                        (centers[0][1]/counts[0]-centers[1][1]/counts[1])/ry};
        double norm=std::hypot(direction[0],direction[1]);if(norm<1e-9){direction={-1,0};norm=1;}
        direction[0]/=norm;direction[1]/=norm;
        std::array<std::size_t,2> pair{};std::array<bool,2> found{};std::array<double,2> entry_delay{1e30,1e30};
        for(std::size_t i=0;i<best.at("contacts").size();++i){const auto &c=best.at("contacts")[i];
          const auto f=c.at("finger").get<std::string>();int hand=f=="L.index"?0:f=="R.index"?1:-1;
          double delay=std::max(0.,c.at("startMs").get<double>()-time);
          if(hand<0||delay>phase||c.at("endMs").get<double>()<=time||delay>=entry_delay[hand])continue;
          pair[hand]=i;found[hand]=true;entry_delay[hand]=delay;
        }
        if(!found[0]||!found[1])continue;
        double lo=time-3*phase;
        // A fresh continuous controller may start inside this corridor. Its
        // entry point can be selected before its first acquisition; no old
        // down/prefix exists there to ramp from. Actual discrete downs retain
        // their original dwell, and all free transfers remain motion-checked.
        for(auto i:pair){const auto &c=best.at("contacts")[i];if(!c.at("pressSource").is_null())lo=std::max(lo,c.at("startMs").get<double>()+8+phase);}
        if(lo>time)continue;
        for(double horizon:{16.,8.,24.})for(double fraction:{.75,.5,.25}){
          if(progress||proposals>=proposal_limit||paired_proposals>=9)break;
          const double hi=time+horizon*phase;
          auto candidate=best;
          for(int hand=0;hand<2;++hand){auto &c=candidate["contacts"][pair[hand]];const auto original=c;
            double start=c.at("startMs"),end=c.at("endMs");std::set<double> clocks;
            for(const auto &k:c.at("path"))clocks.insert(k.at("timeMs").get<double>());
            for(double t:{lo-phase,lo,hi,hi+phase})if(t>start&&t<end)clocks.insert(t);
            json path=json::array();for(double t:clocks){auto q=stage2_util::path_at(original,t);
              double weight=t<lo?std::clamp((t-lo+phase)/phase,0.,1.):t>hi?std::clamp((hi+phase-t)/phase,0.,1.):1.;
              double sign=hand==(required_arc_hand(0)=="R"?1:0)?1.:-1.;
              q[0]+=sign*fraction*rx*direction[0]*weight;
              q[1]+=sign*fraction*ry*direction[1]*weight;path.push_back({{"timeMs",t},{"point",q}});
            }c["path"]=std::move(path);c.erase("sourceWindowExclusive");
          }
          ++paired_proposals;
          if(admit(std::move(candidate),"paired-controller-clearance-corridor",true))break;
        }
      }
      if(progress)continue;
      for(const auto &v:bad){
        if(proposals>=proposal_limit)break;
        if(!attempted.emplace(v.at("contact").get<std::string>(),v.at("source").dump()).second)continue;
        repair_checkpoint();auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==v.at("contact");});if(ci==best.at("contacts").end())continue;
        std::size_t index=ci-best.at("contacts").begin();auto c=*ci;
        // A carried down with no correctly handed continuous duty may lift
        // after its real down. The proper owner must recover every old tick.
        bool own_duty=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")){const auto &o=*objects.at(h.at("source"));if(o.kind=="hold"||(o.kind=="arc"&&arc_hand_allowed(o,c.at("finger"))))own_duty=true;}
        double start=c.at("startMs");
        // A stolen or missed tick does not erase the correct controller's
        // usable future route. Protect only declared duties with an actual
        // geometric witness inside an unresolved judgment's current windows;
        // declarations alone are not a scoring or geometry certificate.
        if(!own_duty&&!c.at("pressSource").is_null()&&c.at("endMs").get<double>()>start+8){
          const auto scored=hits(best.at("report"));std::set<std::string> wrong_ticks;
          for(const auto &event:before_observations)if(event.contains("judgment"))wrong_ticks.insert(event.at("judgment"));
          for(const auto &id:c.at("sources")){auto at=objects.find(id.get<std::string>());if(at==objects.end())continue;const auto &duty=*at->second;
            if(duty.kind!="hold"&&(duty.kind!="arc"||!arc_hand_allowed(duty,c.at("finger"))))continue;
            for(auto ti:duty.ticks){const auto &tick=s.ticks[ti];if(scored.count(tick.id)&&!wrong_ticks.count(tick.id))continue;
              for(auto window:s.windows(tick)){double lo=std::max(window[0],start+8+1e-6),hi=std::min(window[1],c.at("endMs").get<double>()-1e-6);
                if(lo>hi)continue;repair_checkpoint();
                for(double t=lo;t<=hi+1e-7;t=std::min(hi,t+1.)){
                  if(s.accepts(duty,stage2_util::path_at(c,t),t)){own_duty=true;audit.push_back({{"method","retain-reachable-correct-control-duty"},{"contact",c.at("id")},{"source",duty.id},{"judgment",tick.id},{"geometricWitnessMs",t}});break;}
                  if(t>=hi)break;
                }
                if(own_duty)break;
              }
              if(own_duty)break;
            }
            if(own_duty)break;
          }
        }
        if(!own_duty&&!c.at("pressSource").is_null()&&c.at("endMs").get<double>()>start+8){auto p=best;auto &down=p["contacts"][index];auto point=c.at("path").front().at("point");down["endMs"]=start+8;down["path"]={{{"timeMs",start},{"point",point}},{{"timeMs",start+8},{"point",point}}};if(admit(std::move(p),"release-discrete-carrier-before-wrong-color"))break;}
        // A true stationary down can choose an interior position which still
        // consumes the same physical input without acquiring the other color.
        bool stationary=true;for(const auto &k:c.at("path"))if(k.at("point")!=c.at("path").front().at("point"))stationary=false;
        if(stationary&&!c.at("pressSource").is_null()){
          auto q=c.at("path").front().at("point").get<judgment::Point>();const auto &down=*objects.at(c.at("pressSource"));
          for(double dx:{-.75*rx,.75*rx,0.})for(double dy:{0.,-.75*ry,.75*ry}){if(progress)break;auto point=q;point[0]+=dx;point[1]+=dy;if(!s.accepts(down,point,start))continue;auto p=best;for(auto &k:p["contacts"][index]["path"])k["point"]=point;admit(std::move(p),"discrete-down-color-clearance");}
          if(progress)break;
        }
        if(v.at("source").is_null())continue;const auto &o=*objects.at(v.at("source"));if(o.kind!="arc")continue;
        // End clocks are exclusive. Keep an already valid terminal position
        // through the next head and its real margin, rather than transfer that
        // head to the other hand at the exact lift clock. The next actual down
        // is retained, and unchanged replay/motion gates decide the free gap.
        for(std::size_t other=0;other<best.at("contacts").size()&&!progress&&terminal_proposals<4;++other){
          const auto &carrier=best.at("contacts")[other];auto f=carrier.at("finger").get<std::string>();double actual=v.at("timeMs"),end=carrier.at("endMs");
          if((f!="L.index"&&f!="R.index")||!arc_hand_allowed(o,f)||end>actual+1e-6||end<actual-phase)continue;
          auto point=stage2_util::path_at(carrier,end);if(!s.accepts(o,point,actual))continue;
          double finish=actual+phase+4;bool free=true;
          for(std::size_t j=0;j<best.at("contacts").size();++j)if(j!=other){const auto &peer=best.at("contacts")[j];if(peer.at("finger")==f&&peer.at("startMs").get<double>()<finish&&peer.at("endMs").get<double>()>end)free=false;}
          if(!free)continue;
          auto p=best;auto &next=p["contacts"][other];next["endMs"]=finish;next["path"].push_back({{"timeMs",finish},{"point",point}});next.erase("sourceWindowExclusive");
          if(std::find(next["sources"].begin(),next["sources"].end(),json(o.id))==next["sources"].end())next["sources"].push_back(o.id);
          ++terminal_proposals;if(admit(std::move(p),"required-hand-terminal-margin-hold",true,true))break;
        }
        if(progress)break;
        // A free ingress can cross the tail of the other color after its
        // previous owner lifted. Move the complete corridor smoothly: pointwise
        // clipping at the hitbox boundary can create a new transfer spike.
        int short_units=0;bool blue_short=false,red_short=false;double event_time=v.at("timeMs");
        for(auto oi:s.arc_objects){const auto &unit=s.objects[oi];
          if(unit.auxiliary||unit.end-unit.time>8*phase||unit.end<event_time-8*phase||unit.time>event_time+8*phase)continue;
          if(unit.arc.color==0){blue_short=true;++short_units;}else if(unit.arc.color==1){red_short=true;++short_units;}}
        if(short_units>=3&&blue_short&&red_short&&(c.at("finger")=="L.index"||c.at("finger")=="R.index")){
          double actual=v.at("timeMs");auto q=stage2_util::path_at(c,actual),target=s.target(o,actual);
          for(int axis:{1,0})for(double fraction:{.5,.25,.75}){
            if(progress||corridor_proposals>=6)break;
            double offset=(q[axis]<target[axis]?-1.:1.)*fraction*(axis?ry:rx);
            auto p=best;p["contacts"][index]=stage2_util::overlay_fn(c,actual-phase,std::min(o.end+phase,c.at("endMs").get<double>()),[&](double t){auto point=stage2_util::path_at(c,t);point[axis]+=offset;return point;},2*phase);
            p["contacts"][index].erase("sourceWindowExclusive");++corridor_proposals;
            // A newly recovered tick also needs its complete margin. Join
            // adjacent same-hand Arc controllers across a short free transfer
            // when the next controller has no new down. Preserve the original
            // transfer endpoints and its actual physical input identity.
            auto joined=p;bool stitched=false;
            for(const std::string finger:{"L.index","R.index"}){
              std::vector<std::size_t> order;for(std::size_t i=0;i<joined.at("contacts").size();++i)if(joined.at("contacts")[i].at("finger")==finger)order.push_back(i);
              std::stable_sort(order.begin(),order.end(),[&](std::size_t a,std::size_t b){return joined.at("contacts")[a].at("startMs").get<double>()<joined.at("contacts")[b].at("startMs").get<double>();});
              for(std::size_t k=1;k<order.size();++k){auto a=order[k-1],b=order[k];const auto next=joined.at("contacts")[b];auto &first=joined["contacts"][a];double end=first.at("endMs"),gap=next.at("startMs").get<double>()-end;
                if(end<actual-4*phase||end>actual+12*phase||gap<=0||gap>2*phase||!next.at("pressSource").is_null()||next.at("sources").empty())continue;
                bool arcs=true;for(const auto &id:next.at("sources")){auto at=objects.find(id.get<std::string>());if(at==objects.end()||at->second->kind!="arc"||at->second->auxiliary||!arc_hand_allowed(*at->second,finger)){arcs=false;break;}}
                if(!arcs)continue;
                first["endMs"]=next.at("endMs");for(const auto &knot:next.at("path"))first["path"].push_back(knot);
                for(const auto &id:next.at("sources"))if(std::find(first["sources"].begin(),first["sources"].end(),id)==first["sources"].end())first["sources"].push_back(id);
                first.erase("sourceWindowExclusive");first.erase("judgmentHits");joined["contacts"].erase(joined["contacts"].begin()+b);stitched=true;break;
              }
            }
            if(stitched&&admit(std::move(joined),"incidental-owner-smooth-continuation-corridor",true,true))break;
            if(admit(std::move(p),"incidental-owner-smooth-clearance-corridor",true,true))break;
          }
          if(progress)break;
        }
        // Parallel same-color columns can straddle the other color's owner.
        // Geometric exclusivity then loses a legitimate shared obligation.
        // Derive a fixed common box for the correct existing controller;
        // chronological ownership and full replay decide whether sharing it
        // is legal, including every sibling judgment and future color event.
        for(std::size_t other=0;other<best.at("contacts").size()&&!progress;++other){
          const auto &carrier=best.at("contacts")[other];
          if(!arc_hand_allowed(o,carrier.at("finger"))||!carrier.at("pressSource").is_null()||carrier.at("startMs").get<double>()>v.at("timeMs").get<double>()+phase||carrier.at("endMs").get<double>()<=v.at("timeMs").get<double>())continue;
          double xlo=-1e30,xhi=1e30,ylo=-1e30,yhi=1e30,finish=o.time;int units=0;std::vector<const judgment::Object*> shared;
          for(auto oi:chronological_arcs){const auto &unit=s.objects[oi];
            if(unit.auxiliary||unit.arc.color!=o.arc.color||unit.time<o.time-phase)continue;
            if(unit.time>carrier.at("endMs").get<double>()||(units&&unit.time-finish>2*phase)||unit.arc.x0!=unit.arc.x1||unit.arc.y0!=unit.arc.y1)break;
            auto q=s.target(unit,unit.time);double a=std::max(xlo,q[0]-rx),b=std::min(xhi,q[0]+rx),c=std::max(ylo,q[1]-ry),d=std::min(yhi,q[1]+ry);
            if(a>=b||c>=d)break;xlo=a;xhi=b;ylo=c;yhi=d;finish=std::max(finish,unit.end);++units;shared.push_back(&unit);
          }
          if(units<2||xhi<=xlo||yhi<=ylo)continue;
          auto p=best;p["contacts"][other]=stage2_util::overlay_fn(carrier,o.time,std::min(finish,carrier.at("endMs").get<double>()),[&](double){return judgment::Point{(xlo+xhi)/2,(ylo+yhi)/2};},2*phase);
          p["contacts"][other].erase("sourceWindowExclusive");
          // Rebind the obligations whose common geometry was actually
          // constructed. Declarations only break simultaneous valid-hit ties;
          // they cannot make an absent or incorrectly dyed contact score.
          for(const auto *unit:shared){auto &declared=p["contacts"][other]["sources"];
            if(std::find(declared.begin(),declared.end(),json(unit->id))==declared.end())declared.push_back(unit->id);
            for(std::size_t j=0;j<p.at("contacts").size();++j)if(j!=other){auto &peer=p["contacts"][j];auto f=peer.at("finger").get<std::string>();
              if((f!="L.index"&&f!="R.index")||arc_hand_allowed(*unit,f))continue;
              auto &ids=peer["sources"];ids.erase(std::remove(ids.begin(),ids.end(),json(unit->id)),ids.end());
            }
          }
          if(admit(std::move(p),"same-color-common-box-controller",true))break;
        }
        if(progress)break;
        // Some complete episodes have the opposite physical role, including
        // auxiliary controllers. Exchange real finger calendars atomically;
        // replay still decides every acquisition, hit and certificate scope.
        if(boundary.hasExtras){
          auto finger=c.at("finger").get<std::string>();auto required=required_arc_hand(int(o.arc.color))+finger.substr(1);
          auto p=best;p["contacts"][index]["finger"]=required;
          if(admit(std::move(p),"required-hand-controller-role"))break;
          for(std::size_t other=0;other<best.at("contacts").size()&&!progress;++other){
            const auto &peer=best.at("contacts")[other];
            if(peer.at("finger")!=required||peer.at("startMs").get<double>()>=c.at("endMs").get<double>()||peer.at("endMs").get<double>()<=c.at("startMs").get<double>())continue;
            p=best;p["contacts"][index]["finger"]=required;p["contacts"][other]["finger"]=finger;
            if(admit(std::move(p),"paired-required-hand-controller-roles"))break;
          }
          if(progress)break;
        }
        // Keep the incidental route outside the actual competing hitbox.
        // A shared head can require a brief no-hit ingress before the proper
        // Source separates; replay, rather than a nominal color label, decides.
        if(boundary.hasExtras){
          const double direction=c.at("finger").get<std::string>()[0]=='L'?-1.:1.;
          for(double sign:{direction,-direction}){
            auto p=best;
            p["contacts"][index]=stage2_util::overlay_fn(c,o.time,std::min(o.end,c.at("endMs").get<double>()),[&](double t){
              auto q=stage2_util::path_at(c,t);auto target=s.target(o,t);
              if(s.accepts(o,q,t))q[0]=target[0]+sign*(rx+.01*rx);
              return q;
            },5*phase);
            if(admit(std::move(p),"incidental-owner-source-box-clearance"))break;
          }
          if(progress)break;
          for(double sign:{-1.,1.}){
            auto p=best;
            p["contacts"][index]=stage2_util::overlay_fn(c,o.time,std::min(o.end,c.at("endMs").get<double>()),[&](double t){
              auto q=stage2_util::path_at(c,t);auto target=s.target(o,t);
              if(s.accepts(o,q,t))q[1]=target[1]+sign*(ry+.01*ry);
              return q;
            },5*phase);
            if(admit(std::move(p),"incidental-owner-source-box-vertical-clearance"))break;
          }
          if(progress)break;
        }
        // A planned proper controller may start after the first actual hit.
        // Bring that real controller into the preceding idle Source window;
        // changing declarations alone cannot repair a physically absent hand.
        double actual=v.at("timeMs");
        // Close simultaneous crossings atomically. Moving only the required
        // owner can leave the incidental owner consuming the same first tick.
        // Both routes remain inside their own color windows; replay verifies
        // every prior hit and the Source-keyed wrong-hand event multiset.
        int own_color=-1;
        for(auto ai:s.arc_objects){const auto &own=s.objects[ai];
          if(!own.auxiliary&&arc_hand_allowed(own,c.at("finger"))&&s.present(own,actual)){own_color=int(own.arc.color);break;}}
        if(boundary.hasExtras&&own_color>=0){
          auto p=best;
          p["contacts"][index]=stage2_util::overlay_exclusive(s,c,actual-phase,std::min(c.at("endMs").get<double>(),o.end+phase),own_color,.22,.28,2*phase);
          if(admit(std::move(p),"incidental-owner-exclusive-window"))break;
        }
        if(boundary.hasExtras&&own_color>=0)for(std::size_t other=0;other<best.at("contacts").size()&&!progress;++other){
          const auto &carrier=best.at("contacts")[other];if(!arc_hand_allowed(o,carrier.at("finger")))continue;
          if(carrier.at("startMs").get<double>()>actual||carrier.at("endMs").get<double>()<actual)continue;
          auto p=best;
          p["contacts"][other]=stage2_util::overlay_exclusive(s,carrier,actual-phase,std::min(carrier.at("endMs").get<double>(),o.end+phase),int(o.arc.color),.22,.28,2*phase);
          p["contacts"][index]=stage2_util::overlay_exclusive(s,c,actual-phase,std::min(c.at("endMs").get<double>(),o.end+phase),own_color,.22,.28,2*phase);
          if(admit(std::move(p),"paired-required-hand-exclusive-windows"))break;
        }
        if(progress)break;
        for(std::size_t other=0;other<best.at("contacts").size()&&!progress;++other){
          const auto &carrier=best.at("contacts").at(other);if(!arc_hand_allowed(o,carrier.at("finger")))continue;
          // Only the already planned future controller can be advanced.
          // Filter before scanning its idle prefix; most contacts are unrelated.
          if(!carrier.at("pressSource").is_null()||carrier.at("startMs").get<double>()<=actual||std::find(carrier.at("sources").begin(),carrier.at("sources").end(),json(o.id))==carrier.at("sources").end())continue;
          double free_begin=-std::numeric_limits<double>::infinity(),start=carrier.at("startMs");
          for(const auto &peer:best.at("contacts"))if(peer.at("finger")==carrier.at("finger")&&peer.at("id")!=carrier.at("id")&&peer.at("startMs").get<double>()<start)free_begin=std::max(free_begin,peer.at("endMs").get<double>()+transfer_ms);
          auto extended=source_window_early_entry(s,carrier,o,actual,free_begin);if(!extended)continue;
          auto p=best;p["contacts"][other]=std::move(*extended);
          auto before=measure_route_motion(best).at("peakSpeed"),after=measure_route_motion(p).at("peakSpeed");
          if(before.is_null()||after.is_null()||after.get<double>()>before.get<double>()+1e-7)continue;
          if(admit(std::move(p),"required-hand-first-source-window-entry"))break;
        }
        if(progress)break;
        // A controller ending at a shared head must keep the real contact
        // through that Source window, including certified auxiliary owners.
        if(boundary.hasExtras)for(std::size_t other=0;other<best.at("contacts").size()&&!progress;++other){
          const auto &carrier=best.at("contacts")[other];if(!arc_hand_allowed(o,carrier.at("finger")))continue;
          double end=carrier.at("endMs");if(end<actual-phase||end>actual+phase)continue;
          double finish=o.end+phase+4;
          for(const auto &peer:best.at("contacts"))if(peer.at("finger")==carrier.at("finger")&&peer.at("id")!=carrier.at("id")&&peer.at("startMs").get<double>()>=end)finish=std::min(finish,peer.at("startMs").get<double>()-transfer_ms);
          if(finish<=end)continue;
          auto p=best;auto &next=p["contacts"][other];next["endMs"]=finish;
          for(double t=end+4;t<finish;t+=4)next["path"].push_back({{"timeMs",t},{"point",s.target(o,t)}});
          next["path"].push_back({{"timeMs",finish},{"point",s.target(o,finish)}});
          if(std::find(next["sources"].begin(),next["sources"].end(),json(o.id))==next["sources"].end())next["sources"].push_back(o.id);
          if(admit(p,"required-hand-continuation-window"))break;
          if(own_color>=0){
            p["contacts"][other]=stage2_util::overlay_exclusive(s,p.at("contacts")[other],actual-phase,std::min(finish,o.end+phase),int(o.arc.color),.22,.28,2*phase);
            p["contacts"][index]=stage2_util::overlay_exclusive(s,c,actual-phase,std::min(c.at("endMs").get<double>(),o.end+phase),own_color,.22,.28,2*phase);
            if(admit(std::move(p),"paired-required-hand-continuation"))break;
          }
        }
        if(progress)break;
        if(boundary.hasExtras)for(const std::string f:{required_arc_hand(int(o.arc.color))+".index"}){
          double begin=o.time,finish=o.end+phase+4;
          bool free=std::none_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &peer){return peer.at("finger")==f&&peer.at("startMs").get<double>()<finish&&peer.at("endMs").get<double>()>begin;});
          if(!free)continue;auto p=best;std::string id="required-owner-"+o.id;
          while(std::any_of(p.at("contacts").begin(),p.at("contacts").end(),[&](const json &peer){return peer.at("id")==id;}))id+="-next";
          json path=json::array();for(double t=begin;t<finish;t+=4)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});
          path.push_back({{"timeMs",finish},{"point",s.target(o,finish)}});
          p["contacts"].push_back({{"id",id},{"finger",f},{"startMs",begin},{"endMs",finish},{"pressSource",nullptr},{"sources",{o.id}},{"path",path},{"method","required-hand-idle-index-window"}});
          if(admit(std::move(p),"required-hand-idle-index-window"))break;
        }
        if(progress)break;
        // On released colors the first geometric hit still belongs to the
        // required hand. Visit its actual Source window before an incidental
        // opposite-hand hit can consume it; no game clocks are reinterpreted.
        for(std::size_t other=0;other<best.at("contacts").size()&&!progress;++other){const auto &carrier=best.at("contacts").at(other);if(!arc_hand_allowed(o,carrier.at("finger")))continue;
          for(double offset:{0.,-phase,phase}){double t=v.at("timeMs").get<double>()+offset;if(t<carrier.at("startMs").get<double>()+8+2*phase||t>carrier.at("endMs").get<double>()-2*phase)continue;auto p=best;p["contacts"][other]=stage2_util::overlay_fn(carrier,t-phase,t+phase,[&](double time){return s.target(o,time);});if(admit(std::move(p),"required-hand-source-window-visit"))break;}
        }
        if(progress)break;
      }
      if(!progress)break;
    }
  }catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  audit.push_back({{"method","arc-hand-proposal-summary"},{"proposals",proposals},{"rejections",rejected}});
  best["arcHandRepairAudit"]=std::move(audit);return best;
}
double continuous_judgment_lateness(const judgment::Source &s,const json &report){
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  double seconds=0;for(const auto &h:report.at("judgmentHits")){auto t=ticks.find(h.at("judgment"));if(t==ticks.end())continue;
    const auto &o=s.objects[t->second->object];if(o.kind=="arc"||o.kind=="hold")seconds+=std::max(0.,h.at("timeMs").get<double>()-t->second->time)/1000.;
  }return seconds;
}
json execution_quality_measurements(const judgment::Source &s,const json &plan,const json &report){
  std::map<std::string,std::string> kinds;for(const auto &o:s.objects)kinds[o.id]=o.kind;
  std::size_t continuous=0;for(const auto &h:report.at("judgmentHits")){auto k=kinds.at(h.at("source"));if(k=="arc"||k=="hold")++continuous;}
  auto hand_violations=arc_hand_violations(s,plan,report),color_roles=color_role_model(s,plan,report).serialize(plan);color_roles["hardRuleViolations"]=hand_violations.size();
  auto observations=hand_violations.empty()?json::array():arc_hand_observations(s,plan,report);
  json event_ledger=json::object();for(const auto &[key,count]:hand_ledger(observations))event_ledger[key]=count;
  json actual_events={{"count",observations.size()},{"ledger",event_ledger},{"identity","Source-keyed acquisitions with multiplicity and stable consumed judgment IDs; event clocks excluded"}};
  bool red_clear=report.at("status")=="valid"&&report.at("coverage").get<double>()==1.&&report.at("timelineAudit").at("ambiguities").empty()&&plan.value("fingerPolicy",json::object()).value("accepted",false)&&plan.value("fingerPolicy",json::object()).value("fingerScopeSupported",false);
  return {{"redLine",{{"clear",red_clear},{"hardReplayRequired",true},{"physicalTimeRules",{"no-zero-time-displacement","no-time-reversal","no-same-finger-overlap"}},{"speedLimitIsHardRule",false}}},{"format","execution-quality-measurements/2"},{"continuousJudgmentLatenessSeconds",continuous_judgment_lateness(s,report)},
    {"motionReview",review_route_motion(plan)},
    {"transitionMotion",measure_transition_motion(s,plan)},
    {"touchAreaStability",measure_touch_area_stability(s,plan,report)},
    {"continuousJudgmentsConsumed",continuous},{"latenessFormula","Sum max(0,actualHitMs-nominalJudgmentMs)/1000 for consumed Arc/Hold requirements, regardless of score weight"},
    {"colorRoles",color_roles},{"arcHandAssignmentViolations",hand_violations},{"arcHandActualEvents",actual_events},{"freshNativeLedgerRequired",true},{"missingJudgmentsAreSeparate",true},{"wholeBOrNecessityAcceptance",false}};
}
}
