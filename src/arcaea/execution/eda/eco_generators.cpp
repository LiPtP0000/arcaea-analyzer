#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <set>
#include <map>
#include <stdexcept>
namespace arcaea::schedule {
json invoke_techniques(const judgment::Source &s,const json &input){
  const auto rows=validated_technique_invocations(s,input);
  if(rows.empty())throw std::invalid_argument("invoke requires at least one technique invocation");
  // Replay first. Declared sources/hits do not choose which contact is moved.
  auto candidate=input;const auto report=check(s,input);
  std::map<std::string,std::string> assignments;
  json changed=json::array();
  for(const auto &r:rows)if(r.at("technique")=="single-hand-dual-arc")for(const auto &binding:r.at("bindings")){
    const auto sources=invocation_sources(binding);
    auto bound=[&](const json &id){return std::find(sources.begin(),sources.end(),id)!=sources.end();};
    std::set<std::string> controllers;
    for(const auto &h:report.at("judgmentHits"))if(bound(h.at("source"))&&
        h.at("timeMs").get<double>()>=r.at("startMs").get<double>()&&h.at("timeMs").get<double>()<=r.at("endMs").get<double>())controllers.insert(h.at("contact"));
    for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"&&bound(e.value("source",json(nullptr)))&&
        e.at("timeMs").get<double>()>=r.at("startMs").get<double>()&&e.at("timeMs").get<double>()<=r.at("endMs").get<double>())controllers.insert(e.at("contact"));
    if(controllers.empty())throw std::invalid_argument("No actual controller for an invoked Arc; supply an existing execution episode");
    for(const auto &id:controllers){
      auto [it,inserted]=assignments.emplace(id,binding.at("finger").get<std::string>());
      if(!inserted&&it->second!=binding.at("finger"))throw std::invalid_argument("One physical contact cannot implement both dual Arc bindings");
      for(auto &c:candidate["contacts"])if(c.at("id")==id){
        if(c.at("startMs").get<double>()<r.at("startMs").get<double>()||c.at("endMs").get<double>()>r.at("endMs").get<double>())
          throw std::invalid_argument("Invoked contact crosses the explicit interval; split the execution episode first");
        if(c.at("finger")!=binding.at("finger"))changed.push_back({{"contact",id},{"before",c.at("finger")},{"after",binding.at("finger")}});
        c["finger"]=binding.at("finger");
      }
    }
  }
  candidate["report"]=check(s,candidate);
  candidate["techniqueInvocationAudit"]={{"method","explicit-local-dual-arc/1"},{"changedContacts",changed},
    {"pathsAndClocksPreserved",true},{"necessityClaim",false},{"onlyExemptRule","E007"}};
  return candidate;
}
}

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
json causal_hand_acquisitions(const json &report,const json &wrong_judgments){
  json out=json::array();
  const auto &dye=report.at("timelineAudit").at("dye");
  for(const auto &hit:wrong_judgments){
    for(auto event=dye.rbegin();event!=dye.rend();++event){
      if(event->at("timeMs").get<double>()>hit.at("timeMs").get<double>()||
         event->at("color")!=hit.at("color"))continue;
      const auto kind=event->at("kind");
      if(kind=="proximity-release"||kind=="cooldown-start"||kind=="protected-up")break;
      if(kind!="acquire")continue;
      if(event->at("contact")==hit.at("contact")&&event->contains("source")){
        auto cause=hit;
        cause.erase("judgment");
        cause["source"]=event->at("source");
        cause["timeMs"]=event->at("timeMs");
        cause["evidence"]="actual-dye-acquisition";
        if(std::find(out.begin(),out.end(),cause)==out.end())out.push_back(std::move(cause));
      }
      break;
    }
  }
  return out;
}

// A hand exchange must include every overlapping index episode or two
// originally independent contacts could end up on the same physical finger.
std::optional<json> exchanged_index_calendar(const json &plan,const json &event,
                                             double phase,double transfer){
  const auto &contacts=plan.at("contacts");
  const auto &report=plan.at("report");
  auto is_index=[](const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";};
  std::vector<std::size_t> order;
  for(std::size_t i=0;i<contacts.size();++i)if(is_index(contacts[i]))order.push_back(i);
  std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){return contacts[a].at("startMs")<contacts[b].at("startMs");});
  for(std::size_t start=0;start<order.size();){
    std::size_t end=start;double finish=contacts[order[start]].at("endMs");
    bool target=false;
    do{
      const auto &c=contacts[order[end++]];
      target|=c.at("id")==event.at("contact");
      finish=std::max(finish,c.at("endMs").get<double>());
    }while(end<order.size()&&contacts[order[end]].at("startMs").get<double>()<finish);
    if(!target){start=end;continue;}
    std::map<std::string,std::string> exchanged;
    for(auto i=start;i<end;++i){
      const auto &c=contacts[order[i]];exchanged[c.at("id")]=c.at("finger")=="L.index"?"R.index":"L.index";
    }
    // Relabeling geometry preserves real colored acquisitions unless a
    // boundary is changed. Leave already correctly owned episodes alone.
    for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"){
      auto row=exchanged.find(e.at("contact"));
      auto hand=required_arc_hand(e.at("color"));
      if(row!=exchanged.end()&&!hand.empty()&&row->second.substr(0,1)!=hand)return std::nullopt;
    }
    auto candidate=plan;
    for(auto i=start;i<end;++i){
      auto index=order[i];auto &c=candidate["contacts"][index];c["finger"]=exchanged.at(c.at("id"));
    }
    // A formerly simultaneous release and opposite-hand down can now form
    // one transfer. An already scored predecessor may give that index time.
    for(auto i=start;i<end;++i){
      const auto &next=candidate.at("contacts")[order[i]];const double down=next.at("startMs");
      for(const auto j:order){
        const auto &before=contacts[j];const double up=before.at("endMs");
        if(exchanged.count(before.at("id"))||before.at("finger")!=next.at("finger")||up>down||up<=down-transfer)continue;
        double last=before.at("startMs").get<double>()+8;
        for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==before.at("id"))last=std::max(last,hit.at("timeMs").get<double>());
        const double release=last+2*phase;
        if(release>=up||release>down-transfer)continue;
        candidate["contacts"][j]=route_edits::clip_contact(before,before.at("startMs"),release);
        auto &clipped=candidate["contacts"][j];clipped.erase("judgmentHits");clipped.erase("sourceWindowExclusive");clipped.erase("upstreamShapeWitness");
      }
    }
    return candidate;
  }
  return std::nullopt;
}
// A common physical box can be shared by both colors while the authored
// units repeatedly release dye. Reenter only inside a witnessed gray span,
// after its margin, so the proper existing controller is older at the next
// acquisition. Intermediate packets are never admitted independently.
int reenter_gray_pair(const judgment::Source &s,json &plan,double lo,double hi,double phase){
  int resets=0;
  for(;resets<12;++resets){
    repair_checkpoint();auto replay=check(s,plan);const json *bad=nullptr;std::size_t index=0;
    for(const auto &event:replay.at("timelineAudit").at("dye")){
      if(event.at("kind")!="acquire"||event.at("timeMs").get<double>()<lo||event.at("timeMs").get<double>()>hi)continue;
      auto at=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==event.at("contact");});
      if(at==plan.at("contacts").end())continue;auto finger=at->at("finger").get<std::string>();
      if((finger=="L.index"||finger=="R.index")&&finger.substr(0,1)!=required_arc_hand(event.at("color"))){bad=&event;index=at-plan.at("contacts").begin();break;}
    }
    if(!bad)break;
    const auto old=plan.at("contacts")[index];double time=bad->at("timeMs"),proper_start=1e30;
    for(const auto &peer:plan.at("contacts")){auto finger=peer.at("finger").get<std::string>();
      if((finger=="L.index"||finger=="R.index")&&finger.substr(0,1)==required_arc_hand(bad->at("color"))&&peer.at("startMs").get<double>()<=time&&peer.at("endMs").get<double>()>time)proper_start=std::min(proper_start,peer.at("startMs").get<double>());
    }
    if(proper_start==1e30)return -1;
    double gray=old.at("startMs"),cut=-1,last_credit=old.at("startMs").get<double>()+8;bool gray_now=true;int held=-1;
    for(const auto &hit:replay.at("judgmentHits")){
      if(hit.at("contact")!=old.at("id")||hit.at("timeMs").get<double>()>=time)continue;
      auto at=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==hit.at("source");});
      if(at!=s.objects.end()&&(at->kind=="hold"||(at->kind=="arc"&&arc_hand_allowed(*at,old.at("finger")))))last_credit=std::max(last_credit,hit.at("timeMs").get<double>()+phase+4);
    }
    auto propose=[&](){return std::max({gray+1,proper_start+1,last_credit});};
    for(const auto &event:replay.at("timelineAudit").at("dye")){
      if(event.at("timeMs").get<double>()>=time)continue;
      bool contact=event.value("contact",json(nullptr))==old.at("id");
      if(!contact&&!(event.at("kind")=="colorless-group-end"&&event.at("color")==held))continue;
      double clock=event.at("timeMs");
      if(event.at("kind")=="acquire"){double next=propose();if(gray_now&&next+1<clock)cut=next;gray_now=false;held=event.at("color");}
      if(event.at("kind")=="proximity-release"||event.at("kind")=="colorless-group-end"){gray=clock;gray_now=true;held=-1;}
    }
    if(gray_now){double next=propose();if(next+1<time)cut=next;}
    if(cut<lo||cut<0)return -1;
    auto first=route_edits::clip_contact(old,old.at("startMs"),cut),next=route_edits::clip_contact(old,cut+1,old.at("endMs"));
    first["id"]=old.at("id").get<std::string>()+"/gray-prefix-"+std::to_string(resets);next["pressSource"]=nullptr;
    first.erase("judgmentHits");next.erase("judgmentHits");first.erase("sourceWindowExclusive");next.erase("sourceWindowExclusive");
    json duties=json::array();for(const auto &id:next.at("sources")){
      auto at=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
      if(at!=s.objects.end()&&at->kind!="tap"&&at->kind!="sky")duties.push_back(id);
    }
    next["sources"]=std::move(duties);plan["contacts"][index]=std::move(first);plan["contacts"].push_back(std::move(next));
  }
  return resets;
}

// Return the correct hand before the incidental owner after a native
// proximity release. The two paths are one geometry proposal.
template<class Admit>
bool place_paired_gray_reentry(const judgment::Source &s,const json &layout,const json &observations,
    double phase,int &proposals,int limit,Admit &&admit,
    std::optional<std::pair<double,double>> window=std::nullopt){
  const auto &contacts=layout.at("contacts");
  const auto &dye=layout.at("report").at("timelineAudit").at("dye");
  for(const auto &event:observations){
    if(proposals>=limit)break;
    if(event.at("source").is_null()||event.at("evidence")!="actual-dye-acquisition")continue;
    auto source=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==event.at("source");});
    if(source==s.objects.end()||source->kind!="arc"||source->end-source->time>16*phase||
       (source->arc.color!=0&&source->arc.color!=1))continue;
    const double clock=event.at("timeMs");
    const double begin=clock-phase;
    if(window&&(begin-2*phase<window->first||clock+4*phase>window->second))continue;
    const bool recent_release=std::any_of(dye.begin(),dye.end(),[&](const auto &row){
      const double time=row.at("timeMs");
      return row.at("kind")=="proximity-release"&&row.at("color")==int(source->arc.color)&&time>=clock-4*phase&&time<=clock+1e-7;
    });
    if(!recent_release)continue;
    auto carrier=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==event.at("contact");});
    if(carrier==contacts.end()||!route_edits::is_index(carrier->at("finger"))||
       carrier->at("startMs").template get<double>()>clock-3*phase)continue;
    const auto point=route_edits::path_at(*carrier,clock),target=s.target(*source,clock);
    for(auto peer=contacts.begin();peer!=contacts.end()&&proposals<limit;++peer){
      if(peer==carrier||!route_edits::is_index(peer->at("finger"))||!arc_hand_allowed(*source,peer->at("finger"))||
         peer->at("startMs").get<double>()>clock-3*phase||peer->at("endMs").get<double>()<=clock)continue;
      const auto wrong_index=std::size_t(carrier-contacts.begin()),right_index=std::size_t(peer-contacts.begin());
      for(int axis:{1,0})for(double direction:{point[axis]<target[axis]?-1.:1.,point[axis]<target[axis]?1.:-1.}){
        if(proposals>=limit)break;
        auto candidate=layout;
        bool ready=true;
        for(int hand=0;hand<2;++hand){
          const auto &original=hand?*peer:*carrier;
          const double end=clock+(hand?phase:2*phase),sign=hand?-direction:direction;
          const double radius=axis?2.5/8.5:1.9/8.5;
          const int competing_color=hand?1-int(source->arc.color):int(source->arc.color);
          std::set<double> clocks{begin,end};
          for(double time=begin;time<end;time+=4)clocks.insert(time);
          for(auto index:s.arc_objects){
            const auto &unit=s.objects[index];
            if(unit.time>=begin&&unit.time<=end)clocks.insert(unit.time);
            if(unit.end>=begin&&unit.end<=end)clocks.insert(unit.end);
          }
          double clearance=0;
          for(double time:clocks){
            const auto position=route_edits::path_at(original,time);
            for(auto index:s.arc_objects){
              const auto &unit=s.objects[index];
              if(unit.auxiliary||unit.arc.color!=competing_color||unit.time>time||unit.end<time||!s.accepts(unit,position,time))continue;
              clearance=std::max(clearance,radius*1.01-sign*(position[axis]-s.target(unit,time)[axis]));
            }
          }
          if(clearance<=0){ready=false;break;}
          auto &next=candidate["contacts"][hand?right_index:wrong_index];
          next=route_edits::overlay_fn(original,begin,end,[&](double time){
            auto position=route_edits::path_at(original,time);position[axis]+=sign*clearance;return position;
          },2*phase);
          next.erase("sourceWindowExclusive");
        }
        if(!ready)continue;
        ++proposals;
        if(admit(std::move(candidate)))return true;
      }
    }
  }
  return false;
}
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
  int calendar_proposals=0;
  int proposals=0,paired_proposals=0,corridor_proposals=0,terminal_proposals=0,head_terminal_proposals=0,entry_proposals=0,age_proposals=0,weave_proposals=0,visible_proposals=0,single_gray_proposals=0,ownership_proposals=0;json rejected=json::object();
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
    int proposal_limit=(boundary.hasExtras?48:24)+31;
    for(int round=0;round<(boundary.hasExtras?24:12);++round){
      auto bad=arc_hand_violations(s,best,best.at("report"));if(bad.empty())break;
      auto before_observations=violations(best,best.at("report"));auto before_pairs=bad.size();
      // Repeated acquisition clocks alone are not progress: stable Source
      // identities and judgment IDs above form a multiset. A candidate must
      // remove actual events without introducing any other wrong-hand event.
      bad=causal_hand_acquisitions(best.at("report"),before_observations);
      for(const auto &hit:before_observations)bad.push_back(hit);
      auto old_motion=measure_route_motion(best);const auto &old_peak=old_motion.at("peakSpeed");
      double peak_limit=route_peak_speed_trigger();
      if(!old_peak.is_null())peak_limit=std::max(peak_limit,old_peak.get<double>());
      bool progress=false;
      auto admit=[&](json candidate,const char *method,bool freeze_extras=false,bool preserve_peak=false,bool preserve_touch_area=false,bool exact_inputs=false,bool preserve_yellow=false){
        repair_checkpoint();if(proposals>=proposal_limit)return false;++proposals;
        auto reject=[&](const char *why){auto &n=rejected[std::string(method)+":"+why];n=n.is_number()?n.get<int>()+1:1;return false;};
        if(!review_repair_admission(s,best,candidate).at("admitted").get<bool>())return reject("transition-motion");
        auto motion=measure_route_motion(candidate);const auto &peak=motion.at("peakSpeed");if(peak.is_null()||peak.get<double>()>peak_limit+1e-7||(preserve_peak&&!old_peak.is_null()&&peak.get<double>()>old_peak.get<double>()+1e-7))return reject("route-motion");
        if(!same_hand_geometry_compliant(candidate,&s)||!same_hand_techniques_compliant(s,candidate))return reject("same-hand-geometry");
        auto r=check(s,candidate);auto after_observations=violations(candidate,r);if(!preserves(candidate,r,best,best.at("report"))||after_observations.size()>=before_observations.size())return reject("replay-ledgers");
        if(exact_inputs){auto rows=[](const json &r){std::multiset<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(e.dump());return out;};if(rows(r)!=rows(best.at("report")))return reject("physical-input-rows");}
        if(preserve_yellow&&review_route_motion(candidate).at("yellowRegionCount").get<int>()>review_route_motion(best).at("yellowRegionCount").get<int>())return reject("yellow-motion");
        if(freeze_extras&&!preserves_extra_boundary(s,boundary,candidate,r,false))return reject("extra-boundary");
        if(preserve_touch_area&&!nominal_acceptance_only){
          // A real handoff changes topology; compare native per-judgment TA
          // rather than the fixed-topology path-refinement witness.
          auto old_ta=measure_touch_area_stability(s,best,best.at("report")),next_ta=measure_touch_area_stability(s,candidate,r);
          if(next_ta.at("minimumStability").get<double>()+1e-14<old_ta.at("minimumStability").get<double>())return reject("touch-area");
          std::map<std::string,double> failed;
          for(const auto &w:failing_touch_area_witnesses(s,best,best.at("report")))failed[w.at("judgment")]=w.at("stability");
          for(const auto &w:failing_touch_area_witnesses(s,candidate,r)){
            auto old=failed.find(w.at("judgment"));if(old==failed.end()||w.at("stability").get<double>()+1e-14<old->second)return reject("touch-area");
          }
          std::set<std::string> old_risks,new_risks;
          for(const auto &w:best.at("report").at("warnings"))if(w.at("rule")=="T002")old_risks.insert(w.at("judgment"));
          for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")new_risks.insert(w.at("judgment"));
          if(!contains(old_risks,new_risks))return reject("new-precision-risk");
        }
        candidate["report"]=r;auto policy=finger_policy(s,candidate,necessity);
        if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>()||!contains(stable_rule_keys(best.at("report"),{"E001","E002","E003","E004","E005","E006"}),stable_rule_keys(r,{"E001","E002","E003","E004","E005","E006"})))return false;
        candidate["fingerPolicy"]=std::move(policy);
        if(repair_outer_gate())for(double shift:{-phase,phase}){OuterNominalReplay outer_probe;auto old=shifted(best,shift),next=shifted(candidate,shift);auto before=check(s,old),after=check(s,next);old["report"]=before;auto shifted_boundary=freeze_extra_boundary(s,old);if(!preserves(next,after,old,before)||!preserves_extra_boundary(s,shifted_boundary,next,after))return false;}
        audit.push_back({{"method",method},{"before",before_pairs},{"after",arc_hand_violations(s,candidate,r).size()},{"wrongHandEventsBefore",before_observations.size()},{"wrongHandEventsAfter",after_observations.size()},{"progressUnit","stable consumed judgment IDs; Source-keyed multiset"},{"peakSpeedBefore",old_peak},{"peakSpeedAfter",peak},{"peakSpeedLimit",peak_limit}});
        candidate["report"]=std::move(r);best=std::move(candidate);progress=true;return true;
      };
      for(const auto &v:bad){
        if(progress||ownership_proposals>=4||proposals>=proposal_limit)break;
        if(v.at("source").is_null()||v.at("evidence")!="actual-dye-acquisition")continue;
        const auto &o=*objects.at(v.at("source"));double time=v.at("timeMs");if(o.kind!="arc"||o.auxiliary||time<o.time-1e-7||time>o.end+1e-7)continue;
        auto wi=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==v.at("contact");});if(wi==best.at("contacts").end()||!wi->at("pressSource").is_null())continue;
        const auto wrong=*wi;auto index=std::size_t(wi-best.at("contacts").begin());bool ordinary=true;
        for(const auto &row:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(row.at("contact")==wrong.at("id"))ordinary=false;
        std::set<std::size_t> owned;
        auto add_owned=[&](const std::string &id){const auto &unit=*objects.at(id);if(unit.kind=="hold")ordinary=false;if(unit.kind=="arc"&&!unit.auxiliary&&arc_hand_color_preferred(unit,wrong.at("finger"))&&unit.end>=wrong.at("startMs").get<double>()&&unit.time<=wrong.at("endMs").get<double>())owned.insert(std::size_t(&unit-s.objects.data()));};
        for(const auto &id:wrong.at("sources"))add_owned(id);
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==wrong.at("id")){const auto &unit=*objects.at(h.at("source"));if(unit.kind!="arc"||(!arc_hand_color_preferred(unit,wrong.at("finger"))&&unit.id!=o.id))ordinary=false;add_owned(unit.id);}
        if(!ordinary||owned.empty())continue;std::vector<std::size_t> units(owned.begin(),owned.end());std::sort(units.begin(),units.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
        double last=-1e30;for(auto oi:units)last=std::max(last,s.objects[oi].end);std::optional<json> own_calendar;
        if(last<=o.time+1e-7)own_calendar=route_edits::clip_contact(wrong,wrong.at("startMs"),std::min(last,wrong.at("endMs").get<double>()));
        else{double start=std::max(wrong.at("startMs").get<double>(),s.objects[units.front()].time),finish=std::min(last,wrong.at("endMs").get<double>());if(start>=finish)continue;auto c=route_edits::clip_contact(wrong,start,finish);c["sources"].erase(std::remove(c["sources"].begin(),c["sources"].end(),json(o.id)),c["sources"].end());own_calendar=eda::route_macro_contact(s,c,units);}
        if(!own_calendar||own_calendar->at("endMs").get<double>()<=own_calendar->at("startMs").get<double>())continue;
        auto proper=required_arc_hand(int(o.arc.color))+".index";double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
        // Keep the old proper owner's complete prefix. Only append the
        // missing Source, or use a true later down if its old up precedes
        // the gray head. The idle wrong carrier starts at its own duties.
        for(std::size_t pi=0;pi<best.at("contacts").size()&&!progress&&ownership_proposals<4&&proposals<proposal_limit;++pi){const auto peer=best.at("contacts")[pi];double tail=peer.at("endMs");if(pi==index||peer.at("finger")!=proper||peer.at("startMs").get<double>()>=o.time||tail<o.time-phase||tail>o.time+phase)continue;
          for(bool short_tail:{false,true}){if(progress||ownership_proposals>=4||proposals>=proposal_limit)break;double finish=o.end;
            if(short_tail){finish=o.time+phase;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==o.id)finish=std::max(finish,h.at("timeMs").get<double>()+phase);finish=std::min(finish,o.end);if(finish>=o.end-1e-7)continue;}
            auto p=best;p["contacts"][index]=*own_calendar;
            if(tail<o.time-1e-7){double down=std::max(o.time,tail+quantum);if(down+phase>finish)continue;json helper={{"id",wrong.at("id").get<std::string>()+"/proper-source/"+o.id},{"finger",proper},{"startMs",down},{"endMs",finish},{"pressSource",nullptr},{"sources",{o.id}},{"path",{{{"timeMs",down},{"point",s.target(o,down)}},{{"timeMs",finish},{"point",s.target(o,finish)}}}}};auto path=eda::route_macro_contact(s,helper,{std::size_t(&o-s.objects.data())});if(!path)continue;p["contacts"].push_back(std::move(*path));}
            else{if(finish<=tail)continue;auto c=peer;auto a=route_edits::path_at(peer,tail),b=s.target(o,tail);if(std::hypot(a[0]-b[0],a[1]-b[1])>1e-6)continue;c["endMs"]=finish;c["sources"].push_back(o.id);for(double t=std::max(tail,o.time);t<finish;t+=4)if(t>tail)route_edits::push_knot(c["path"],t,s.target(o,t));route_edits::push_knot(c["path"],finish,s.target(o,finish));p["contacts"][pi]=std::move(c);}
            ++ownership_proposals;if(admit(std::move(p),short_tail?"actual-source-owner-short-tail":"actual-source-owner-calendar",true,true,true,true,true))break;
          }
        }
      }
      if(progress)continue;
      // A lone gray carrier can exit into the other hand's ordinary color.
      // Preserve its genuine opening down, let the idle proper index earn
      // the next duty, and return only at another actual native gray witness.
      for(const auto &v:bad){
        if(progress||single_gray_proposals>=6||proposals>=proposal_limit)break;
        if(v.at("evidence")!="actual-dye-acquisition"||v.at("source").is_null())continue;
        auto oi=objects.find(v.at("source"));if(oi==objects.end()||oi->second->kind!="arc")continue;
        const auto &o=*oi->second;double time=v.at("timeMs"),quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
        if(std::abs(time-o.time)>quantum+1e-7)continue;
        auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==v.at("contact");});
        if(ci==best.at("contacts").end()||(ci->at("finger")!="L.index"&&ci->at("finger")!="R.index"))continue;
        const auto carrier=*ci;auto index=std::size_t(ci-best.at("contacts").begin());
        std::string proper=required_arc_hand(int(o.arc.color))+".index";if(proper==carrier.at("finger"))continue;
        double cut=o.time-phase,entry=o.time+quantum,end=carrier.at("endMs");
        double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
        if(cut<=carrier.at("startMs").get<double>()+dwell+phase||entry+phase+dwell>=end)continue;
        int held=-1;for(const auto &d:best.at("report").at("timelineAudit").at("dye")){
          if(d.at("timeMs").get<double>()>cut)break;if(d.value("contact",json(nullptr))!=carrier.at("id"))continue;
          if(d.at("kind")=="acquire")held=d.at("color");
          if(d.at("kind")=="proximity-release"||d.at("kind")=="cooldown-start"||d.at("kind")=="protected-up")held=-1;
        }
        if(held>=0)continue;bool gray_cut=false;
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==carrier.at("id")&&h.value("nativeColorReleased",false)&&h.at("timeMs").get<double>()<=cut){
          auto prior=objects.find(h.at("source"));if(prior!=objects.end()&&prior->second->kind=="arc"&&s.present(*prior->second,cut)&&s.color_released(*prior->second,cut))gray_cut=true;
        }
        if(!gray_cut)continue;
        double last_colored_judgment=entry;
        for(const auto &hit:before_observations)
          if(hit.at("contact")==carrier.at("id")&&hit.at("source")==o.id)
            last_colored_judgment=std::max(last_colored_judgment,hit.at("timeMs").get<double>());
        for(double finish:{end,last_colored_judgment+phase+dwell,last_colored_judgment+2*phase+dwell}){
          if(progress||single_gray_proposals>=6||proposals>=proposal_limit)break;
          if(finish<=entry||finish>end)continue;bool free=true;
          for(const auto &c:best.at("contacts"))if(c.at("finger")==proper&&c.at("startMs").get<double>()<finish&&c.at("endMs").get<double>()>entry)free=false;
          if(!free){
            // The proper index can be busy with a separate duty inside this
            // Arc. Release the gray prefix early enough for its old index to
            // travel to that duty, and exchange the two physical calendars.
            if(finish!=end)continue;
            const auto &contacts=best.at("contacts");
            auto peer=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){
              return c.at("finger")==proper&&c.at("startMs").get<double>()<finish&&c.at("endMs").get<double>()>entry;
            });
            if(peer==contacts.end()||peer->at("startMs").get<double>()<entry||peer->at("endMs").get<double>()>std::min(o.end,end))continue;
            double last_gray=-std::numeric_limits<double>::infinity();
            for(const auto &h:best.at("report").at("judgmentHits")){
              if(h.at("contact")==carrier.at("id")&&h.value("nativeColorReleased",false)&&h.at("timeMs").get<double>()<=cut)
                last_gray=std::max(last_gray,h.at("timeMs").get<double>());
            }
            if(!std::isfinite(last_gray)||o.time-last_gray<2*phase)continue;
            double release=(last_gray+o.time)/2;
            if(release<=carrier.at("startMs").get<double>()+dwell||peer->at("startMs").get<double>()-release<transfer_ms)continue;
            auto candidate=best;
            auto prefix=route_edits::clip_contact(carrier,carrier.at("startMs"),release);
            auto suffix=route_edits::clip_contact(carrier,entry,end);
            auto id=carrier.at("id").get<std::string>()+"/gray-exchange/"+o.id;
            if(std::any_of(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==id;}))continue;
            suffix["id"]=id;suffix["finger"]=proper;suffix["pressSource"]=nullptr;
            for(auto *part:{&prefix,&suffix}){
              part->erase("judgmentHits");part->erase("sourceWindowExclusive");part->erase("upstreamShapeWitness");
              auto &duties=part->at("sources");
              duties.erase(std::remove_if(duties.begin(),duties.end(),[&](const json &source){
                auto it=objects.find(source.get<std::string>());if(it==objects.end())return false;
                return it->second->time>part->at("endMs").get<double>()||it->second->end<part->at("startMs").get<double>();
              }),duties.end());
            }
            candidate["contacts"][index]=std::move(prefix);
            candidate["contacts"][std::size_t(peer-contacts.begin())]["finger"]=carrier.at("finger");
            candidate["contacts"].push_back(std::move(suffix));
            ++single_gray_proposals;
            if(admit(std::move(candidate),"gray-exit-companion-exchange",true,true,true,true,true))break;
            continue;
          }
          double resume=end;
          if(finish<end){
            resume=std::numeric_limits<double>::infinity();
            for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==carrier.at("id")&&h.value("nativeColorReleased",false)&&h.at("timeMs").get<double>()>finish){
              double t=h.at("timeMs").get<double>()+quantum;auto source=objects.find(h.at("source"));
              if(t<end&&source!=objects.end()&&source->second->kind=="arc"&&s.present(*source->second,t)&&s.color_released(*source->second,t))resume=std::min(resume,t);
            }
            if(!std::isfinite(resume))continue;
          }
          auto candidate=best;
          auto prefix=route_edits::clip_contact(carrier,carrier.at("startMs"),cut),middle=route_edits::clip_contact(carrier,entry,finish);
          auto unique=[&](std::string id){while(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="/next";return id;};
          middle["id"]=unique(carrier.at("id").get<std::string>()+"/proper-gray-duty/"+o.id);middle["finger"]=proper;middle["pressSource"]=nullptr;
          prefix.erase("judgmentHits");prefix.erase("sourceWindowExclusive");prefix.erase("upstreamShapeWitness");middle.erase("judgmentHits");middle.erase("sourceWindowExclusive");middle.erase("upstreamShapeWitness");
          candidate["contacts"][index]=prefix;candidate["contacts"].push_back(middle);
          if(finish<end){auto suffix=route_edits::clip_contact(carrier,resume,end);suffix["id"]=unique(carrier.at("id").get<std::string>()+"/native-gray-return/"+o.id);suffix["pressSource"]=nullptr;suffix.erase("judgmentHits");suffix.erase("sourceWindowExclusive");suffix.erase("upstreamShapeWitness");candidate["contacts"].push_back(suffix);}
          ++single_gray_proposals;if(admit(std::move(candidate),"single-carrier-native-gray-handoff",true,true,true)){
            audit.back()["source"]=o.id;audit.back()["carrier"]=carrier.at("id");audit.back()["cutMs"]=cut;audit.back()["properDownMs"]=entry;audit.back()["properUpMs"]=finish;audit.back()["grayReturnMs"]=resume;break;
          }
        }
      }
      if(progress)continue;
      {
      // Two separated columns can each contain coincident opposite colors.
      // A fixed one-column-per-hand route then consumes the other color's
      // ticks. Visit both real Source windows with both existing indices,
      // assigning each hand its own color on both columns. Replay still
      // decides the actual tick winners, margins and global dye state.
      for(const auto &v:bad){
        if(progress||weave_proposals>=4||proposals>=proposal_limit)break;
        if(v.at("source").is_null())continue;auto at=objects.find(v.at("source").get<std::string>());if(at==objects.end()||at->second->kind!="arc")continue;
        const auto &anchor=*at->second;std::vector<const judgment::Object*> units,columns,opposite;
        double finish=anchor.end;
        for(auto oi:s.arc_objects){const auto &unit=s.objects[oi];if(unit.auxiliary||unit.time!=anchor.time||std::abs(unit.end-anchor.end)>phase)continue;
          units.push_back(&unit);finish=std::min(finish,unit.end);if(unit.arc.color==0)columns.push_back(&unit);else if(unit.arc.color==1)opposite.push_back(&unit);
        }
        if(units.size()!=4||columns.size()!=2||opposite.size()!=2||columns[0]->ticks.size()<2)continue;
        auto same_geometry=[](const auto &a,const auto &b){return a.arc.curve==b.arc.curve&&a.arc.x0==b.arc.x0&&a.arc.x1==b.arc.x1&&a.arc.y0==b.arc.y0&&a.arc.y1==b.arc.y1;};
        if(!((same_geometry(*columns[0],*opposite[0])&&same_geometry(*columns[1],*opposite[1]))||(same_geometry(*columns[0],*opposite[1])&&same_geometry(*columns[1],*opposite[0]))))continue;
        auto a=s.target(*columns[0],finish),b=s.target(*columns[1],finish);if(std::abs(a[0]-b[0])<=2*rx&&std::abs(a[1]-b[1])<=2*ry)continue;
        double first=s.ticks[columns[0]->ticks[0]].time,period=s.ticks[columns[0]->ticks[1]].time-first;
        if(period<4*phase||first<=anchor.time||finish<=first)continue;
        for(int initial:{0,1})for(double ramp:{2*phase,4*phase}){
          if(progress||weave_proposals>=4||proposals>=proposal_limit)break;auto candidate=best;bool ready=true;
          auto route=[&](double t){auto x=s.target(*columns[0],t),y=s.target(*columns[1],t);double side=.5;
            if(t>anchor.time&&t<first)side=.5+((initial?1.:0.)-.5)*(t-anchor.time)/(first-anchor.time);
            if(t>=first){double n=(t-first)/period;auto step=static_cast<long long>(std::floor(n));double fraction=n-step;side=(initial+int(step))%2?1-fraction:fraction;}
            return judgment::Point{x[0]+side*(y[0]-x[0]),x[1]+side*(y[1]-x[1])};};
          for(const std::string finger:{"L.index","R.index"}){
            auto it=std::find_if(candidate["contacts"].begin(),candidate["contacts"].end(),[&](const json &c){return c.at("finger")==finger&&c.at("startMs").get<double>()<anchor.time-ramp&&c.at("endMs").get<double>()>=finish;});
            if(it==candidate["contacts"].end()){ready=false;break;}*it=route_edits::overlay_fn(*it,anchor.time,finish,route,ramp);it->erase("sourceWindowExclusive");
            for(const auto *unit:units){auto &ids=(*it)["sources"];ids.erase(std::remove(ids.begin(),ids.end(),json(unit->id)),ids.end());if(arc_hand_allowed(*unit,finger))ids.push_back(unit->id);}
          }
          if(!ready)continue;++weave_proposals;++proposal_limit;
          if(admit(std::move(candidate),"paired-coincident-color-source-window-weave",true,true))break;
        }
      }
      if(progress)continue;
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
            json path=json::array();for(double t:clocks){auto q=route_edits::path_at(original,t);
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
                  if(s.accepts(duty,route_edits::path_at(c,t),t)){own_duty=true;audit.push_back({{"method","retain-reachable-correct-control-duty"},{"contact",c.at("id")},{"source",duty.id},{"judgment",tick.id},{"geometricWitnessMs",t}});break;}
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
        // Scroll-space presence can expose a future or past Source outside its
        // authored score interval. Separate this actual acquisition episode
        // until the next witnessed proximity reset, then restore the original
        // route for every proper duty. Authored clocks do not bound presence.
        double visible_time=v.at("timeMs");
        if(v.at("evidence")=="actual-dye-acquisition"&&(visible_time<o.time-phase||visible_time>o.end+phase)&&(c.at("finger")=="L.index"||c.at("finger")=="R.index")){
          double release=1e30;
          for(const auto &e:best.at("report").at("timelineAudit").at("dye"))if(e.at("kind")=="proximity-release"&&e.value("contact",json(nullptr))==c.at("id")&&e.at("timeMs").get<double>()>visible_time&&e.at("timeMs").get<double>()<=visible_time+32*phase)release=std::min(release,e.at("timeMs").get<double>());
          if(release!=1e30){auto point=route_edits::path_at(c,visible_time),target=s.target(o,visible_time);
            for(int axis:{1,0})for(double sign:{point[axis]<target[axis]?-1.:1.,point[axis]<target[axis]?1.:-1.}){
              if(progress||visible_proposals>=12)break;double need=0,radius=axis?ry:rx;std::set<double> clocks{visible_time-phase,visible_time,release};
              for(double t=visible_time-phase;t<release;t+=4)clocks.insert(t);
              for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>=visible_time-phase&&k.at("timeMs").get<double>()<=release)clocks.insert(k.at("timeMs").get<double>());
              for(double t:clocks){auto p=route_edits::path_at(c,t);
                for(auto oi:s.arc_objects){const auto &unit=s.objects[oi];if(unit.auxiliary||unit.arc.color!=o.arc.color||!s.accepts(unit,p,t))continue;auto aim=s.target(unit,t);need=std::max(need,radius*1.01-sign*(p[axis]-aim[axis]));}}
              if(need<=0)continue;auto candidate=best;double offset=sign*need;
              candidate["contacts"][index]=route_edits::overlay_fn(c,visible_time-phase,release,[&](double t){auto p=route_edits::path_at(c,t);p[axis]+=offset;return p;},2*phase);
              candidate["contacts"][index].erase("sourceWindowExclusive");++visible_proposals;++proposal_limit;
              if(admit(std::move(candidate),"revisited-source-control-clearance",true,true))break;
            }
          }
          if(progress)break;
        }
        // End clocks are exclusive. Keep an already valid terminal position
        // through the next head and its real margin, rather than transfer that
        // head to the other hand at the exact lift clock. The next actual down
        // is retained, and unchanged replay/motion gates decide the free gap.
        for(std::size_t other=0;other<best.at("contacts").size()&&!progress&&(terminal_proposals<4||head_terminal_proposals<4);++other){
          const auto &carrier=best.at("contacts")[other];auto f=carrier.at("finger").get<std::string>();double actual=v.at("timeMs"),end=carrier.at("endMs");
          if((f!="L.index"&&f!="R.index")||!arc_hand_allowed(o,f)||end>actual+1e-6||end<actual-phase)continue;
          auto point=route_edits::path_at(carrier,end);if(!s.accepts(o,point,actual))continue;
          // A late incidental judgment does not require holding the proper
          // hand that late. It can take the real head first, keep the same
          // margin, then retain the physical transfer to its next down.
          bool head_window=false;
          if(o.time>=end-1e-7&&o.time<actual-1e-7&&s.accepts(o,point,o.time))for(auto ti:o.ticks)for(auto window:s.windows(s.ticks[ti]))if(window[0]<=o.time&&window[1]>=o.time)head_window=true;
          for(bool from_head:{true,false}){
            if(from_head?(!head_window||head_terminal_proposals>=4):terminal_proposals>=4)continue;
            double finish=(from_head?o.time:actual)+phase+4;bool free=finish>end;
            for(std::size_t j=0;j<best.at("contacts").size();++j)if(j!=other){const auto &peer=best.at("contacts")[j];if(peer.at("finger")==f&&peer.at("startMs").get<double>()<finish&&peer.at("endMs").get<double>()>end)free=false;}
            if(!free)continue;
            auto p=best;auto &next=p["contacts"][other];next["endMs"]=finish;next["path"].push_back({{"timeMs",finish},{"point",point}});next.erase("sourceWindowExclusive");
            if(std::find(next["sources"].begin(),next["sources"].end(),json(o.id))==next["sources"].end())next["sources"].push_back(o.id);
            if(from_head){++head_terminal_proposals;++proposal_limit;}else ++terminal_proposals;
            if(admit(std::move(p),from_head?"required-hand-source-head-margin-hold":"required-hand-terminal-margin-hold",true,true))break;
          }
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
          double actual=v.at("timeMs");auto q=route_edits::path_at(c,actual),target=s.target(o,actual);
          for(int axis:{1,0})for(double fraction:{.5,.25,.75}){
            if(progress||corridor_proposals>=6)break;
            double offset=(q[axis]<target[axis]?-1.:1.)*fraction*(axis?ry:rx);
            auto p=best;p["contacts"][index]=route_edits::overlay_fn(c,actual-phase,std::min(o.end+phase,c.at("endMs").get<double>()),[&](double t){auto point=route_edits::path_at(c,t);point[axis]+=offset;return point;},2*phase);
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
          double earliest=o.time;auto anchor=s.target(o,o.time);double back_xlo=anchor[0]-rx,back_xhi=anchor[0]+rx,back_ylo=anchor[1]-ry,back_yhi=anchor[1]+ry;
          for(auto it=chronological_arcs.rbegin();it!=chronological_arcs.rend();++it){const auto &unit=s.objects[*it];
            if(unit.auxiliary||unit.arc.color!=o.arc.color||unit.time>o.time)continue;
            if(unit.end<carrier.at("startMs").get<double>()-phase||unit.end<earliest-2*phase||unit.arc.x0!=unit.arc.x1||unit.arc.y0!=unit.arc.y1)break;
            auto q=s.target(unit,unit.time);double a=std::max(back_xlo,q[0]-rx),b=std::min(back_xhi,q[0]+rx),c=std::max(back_ylo,q[1]-ry),d=std::min(back_yhi,q[1]+ry);
            if(a>=b||c>=d)break;back_xlo=a;back_xhi=b;back_ylo=c;back_yhi=d;earliest=unit.time;
          }
          double xlo=-1e30,xhi=1e30,ylo=-1e30,yhi=1e30,finish=o.time;int units=0;std::vector<const judgment::Object*> shared;
          for(auto oi:chronological_arcs){const auto &unit=s.objects[oi];
            if(unit.auxiliary||unit.arc.color!=o.arc.color||unit.time<earliest)continue;
            if(unit.time>carrier.at("endMs").get<double>()||(units&&unit.time-finish>2*phase)||unit.arc.x0!=unit.arc.x1||unit.arc.y0!=unit.arc.y1)break;
            auto q=s.target(unit,unit.time);double a=std::max(xlo,q[0]-rx),b=std::min(xhi,q[0]+rx),c=std::max(ylo,q[1]-ry),d=std::min(yhi,q[1]+ry);
            if(a>=b||c>=d)break;xlo=a;xhi=b;ylo=c;yhi=d;finish=std::max(finish,unit.end);++units;shared.push_back(&unit);
          }
          if(units<2||xhi<=xlo||yhi<=ylo)continue;
          auto p=best;p["contacts"][other]=route_edits::overlay_fn(carrier,earliest,std::min(finish,carrier.at("endMs").get<double>()),[&](double){return judgment::Point{(xlo+xhi)/2,(ylo+yhi)/2};},2*phase);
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
          // The opposite controller must cover its own common box as well.
          // Otherwise whichever same-color sibling is enumerated first can
          // acquire the older incidental hand during a one-color endpoint.
          // Keep the original ingress until the shared carrier is present,
          // and restore the original egress after the final opposite head's
          // margin rather than dragging a new center into its next duty.
          if(units>=4&&age_proposals<2&&(c.at("finger")=="L.index"||c.at("finger")=="R.index")&&c.at("pressSource").is_null()){
            double ax=-1e30,bx=1e30,ay=-1e30,by=1e30,last_head=-1e30;int opposite_units=0;
            for(auto oi:chronological_arcs){const auto &unit=s.objects[oi];
              if(unit.auxiliary||unit.arc.color==o.arc.color||unit.time<shared.front()->time-phase||unit.time>finish||!arc_hand_allowed(unit,c.at("finger")))continue;
              if(unit.arc.x0!=unit.arc.x1||unit.arc.y0!=unit.arc.y1){opposite_units=0;break;}
              auto q=s.target(unit,unit.time);ax=std::max(ax,q[0]-rx);bx=std::min(bx,q[0]+rx);ay=std::max(ay,q[1]-ry);by=std::min(by,q[1]+ry);
              last_head=std::max(last_head,unit.time);++opposite_units;
            }
            double begin=std::max(shared.front()->time,carrier.at("startMs").get<double>()+2*phase),end=std::min(last_head+phase,c.at("endMs").get<double>()-2*phase);
            if(opposite_units>=3&&ax<bx&&ay<by&&end>begin&&c.at("startMs").get<double>()<=begin-2*phase){
              auto coupled=p;auto entry=p.at("contacts")[index];
              // Until the common carrier actually arrives, its predecessor
              // may cover only one sibling. Keep the opposite controller in
              // its own box and outside the uncovered siblings' x intervals.
              std::vector<std::pair<double,double>> allowed{{ax,bx}};
              for(const auto *unit:shared){if(unit->time>carrier.at("startMs").get<double>()||unit->end<shared.front()->time)continue;
                double clock=std::max(shared.front()->time,unit->time);bool covered=false;
                for(const auto &peer:best.at("contacts"))if(arc_hand_allowed(*unit,peer.at("finger"))&&peer.at("startMs").get<double>()<=clock&&peer.at("endMs").get<double>()>clock&&s.accepts(*unit,route_edits::path_at(peer,clock),clock)){covered=true;break;}
                if(covered)continue;auto target=s.target(*unit,clock);std::vector<std::pair<double,double>> next;
                for(auto interval:allowed){if(interval.first<target[0]-rx*1.01)next.emplace_back(interval.first,std::min(interval.second,target[0]-rx*1.01));if(interval.second>target[0]+rx*1.01)next.emplace_back(std::max(interval.first,target[0]+rx*1.01),interval.second);}
                allowed=std::move(next);
              }
              if(!allowed.empty()){
                auto interval=*std::max_element(allowed.begin(),allowed.end(),[](auto a,auto b){return a.second-a.first<b.second-b.first;});
                judgment::Point target{(interval.first+interval.second)/2,(ay+by)/2};
                entry=route_edits::overlay_fn(entry,shared.front()->time-phase,carrier.at("startMs").get<double>(),[&](double){return target;},2*phase);
              }
              coupled["contacts"][index]=route_edits::overlay_fn(entry,begin,end,[&](double){return judgment::Point{(ax+bx)/2,(ay+by)/2};},2*phase);
              coupled["contacts"][index].erase("sourceWindowExclusive");++age_proposals;
              int resets=reenter_gray_pair(s,coupled,shared.front()->time,finish,phase);
              if(resets>0&&admit(std::move(coupled),"paired-common-box-gray-reentry",true,true))break;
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
            p["contacts"][index]=route_edits::overlay_fn(c,o.time,std::min(o.end,c.at("endMs").get<double>()),[&](double t){
              auto q=route_edits::path_at(c,t);auto target=s.target(o,t);
              if(s.accepts(o,q,t))q[0]=target[0]+sign*(rx+.01*rx);
              return q;
            },5*phase);
            if(admit(std::move(p),"incidental-owner-source-box-clearance"))break;
          }
          if(progress)break;
          for(double sign:{-1.,1.}){
            auto p=best;
            p["contacts"][index]=route_edits::overlay_fn(c,o.time,std::min(o.end,c.at("endMs").get<double>()),[&](double t){
              auto q=route_edits::path_at(c,t);auto target=s.target(o,t);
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
          p["contacts"][index]=route_edits::overlay_exclusive(s,c,actual-phase,std::min(c.at("endMs").get<double>(),o.end+phase),own_color,.22,.28,2*phase);
          if(admit(std::move(p),"incidental-owner-exclusive-window"))break;
        }
        if(boundary.hasExtras&&own_color>=0)for(std::size_t other=0;other<best.at("contacts").size()&&!progress;++other){
          const auto &carrier=best.at("contacts")[other];if(!arc_hand_allowed(o,carrier.at("finger")))continue;
          if(carrier.at("startMs").get<double>()>actual||carrier.at("endMs").get<double>()<actual)continue;
          auto p=best;
          p["contacts"][other]=route_edits::overlay_exclusive(s,carrier,actual-phase,std::min(carrier.at("endMs").get<double>(),o.end+phase),int(o.arc.color),.22,.28,2*phase);
          p["contacts"][index]=route_edits::overlay_exclusive(s,c,actual-phase,std::min(c.at("endMs").get<double>(),o.end+phase),own_color,.22,.28,2*phase);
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
          auto extended=eda::advance_macro_entry(s,carrier,o,actual,free_begin);if(!extended)continue;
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
            p["contacts"][other]=route_edits::overlay_exclusive(s,p.at("contacts")[other],actual-phase,std::min(finish,o.end+phase),int(o.arc.color),.22,.28,2*phase);
            p["contacts"][index]=route_edits::overlay_exclusive(s,c,actual-phase,std::min(c.at("endMs").get<double>(),o.end+phase),own_color,.22,.28,2*phase);
            if(admit(std::move(p),"paired-required-hand-continuation"))break;
          }
        }
        if(progress)break;
        if(boundary.hasExtras)for(const std::string &f:{required_arc_hand(int(o.arc.color))+".index"}){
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
          for(double offset:{0.,-phase,phase}){double t=v.at("timeMs").get<double>()+offset;if(t<carrier.at("startMs").get<double>()+8+2*phase||t>carrier.at("endMs").get<double>()-2*phase)continue;auto p=best;p["contacts"][other]=route_edits::overlay_fn(carrier,t-phase,t+phase,[&](double time){return s.target(o,time);});if(admit(std::move(p),"required-hand-source-window-visit"))break;}
        }
        if(progress)break;
      }
      }
      if(!progress)place_paired_gray_reentry(s,best,bad,phase,entry_proposals,4,[&](json candidate){
        ++proposal_limit;
        return admit(std::move(candidate),"paired-gray-source-window-reentry",true,true);
      });
      // Exchanging whole calendars while a color fork still lacks hits
      // changes the input to its joint acquisition search. Complete that
      // search before assigning the remaining real episodes to hands.
      const auto &residual=best.at("report");
      if(!progress&&residual.at("coverage")==1&&residual.at("timelineAudit").at("ambiguities").empty()&&
         std::all_of(residual.at("issues").begin(),residual.at("issues").end(),[](const json &e){return e.at("rule")=="E007";})){
        std::set<std::string> tested_calendars;
        for(const auto &v:bad){
          if(calendar_proposals>=6||proposals>=proposal_limit)break;
          if(v.at("evidence")!="actual-dye-acquisition"||!tested_calendars.insert(v.at("contact")).second)continue;
          auto calendar=exchanged_index_calendar(best,v,phase,transfer_ms);
          if(!calendar)continue;
          ++calendar_proposals;
          if(admit(std::move(*calendar),"exchange-overlapping-index-calendars",true,true,true,true,true))break;
        }
      }
      if(!progress)break;
    }
  }catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  audit.push_back({{"method","arc-hand-proposal-summary"},{"proposals",proposals},{"rejections",rejected}});
  best["arcHandRepairAudit"]=std::move(audit);return best;
}
json repair_incidental_gray_margins(const judgment::Source &s,const json &input){
  RepairBudget budget(2.);auto best=input;json audit=json::array(),rejections=json::object();int proposals=0;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double transfer=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  auto physical=[](const json &r){std::multiset<std::string> rows;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(e.dump());return rows;};
  auto hit_ids=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;};
  auto includes=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  try{
    repair_checkpoint();best["report"]=check(s,best);
    // These are legal gray judgments, so ordinary red repair has no target.
    // Derive targets only from the fresh native ledger, never supplied bits.
    const auto &initial=best.at("report");
    bool margin_only=initial.at("coverage")==1&&initial.at("sourceIssues").empty()&&initial.at("timelineAudit").at("ambiguities").empty()&&std::all_of(initial.at("issues").begin(),initial.at("issues").end(),[](const json &e){return e.at("rule")=="T003";})&&actual_arc_hand_event_count(s,best,initial)==0;
    if(!refinement_nominal_clean(initial)&&!margin_only)return best;
    auto boundary=freeze_extra_boundary(s,best);if(!boundary.supported)return best;
    auto necessity=boundary.hasExtras?boundary.necessity:Necessity{};
    for(int round=0;round<6&&proposals<12;++round){
      auto ta_failed=failing_touch_area_witnesses(s,best,best.at("report")),failed=ta_failed;bool progress=false;
      for(const auto &issue:best.at("report").at("issues"))if(issue.at("rule")=="T003"&&issue.at("sources").size()>=2)
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==issue.at("sources")[0]&&h.at("contact")==issue.at("sources")[1]&&std::abs(h.at("timeMs").get<double>()-issue.at("startMs").get<double>())<=phase&&std::none_of(failed.begin(),failed.end(),[&](const json &w){return w.at("judgment")==h.at("judgment");})){
          auto w=h;w["stability"]=nullptr;w["marginRule"]="T003";failed.push_back(std::move(w));}
      auto hard_margin=[&](const json &w){return std::any_of(best.at("report").at("issues").begin(),best.at("report").at("issues").end(),[&](const json &e){return e.at("rule")=="T003"&&e.at("sources").size()>=2&&e.at("sources")[0]==w.at("source")&&e.at("sources")[1]==w.at("contact");});};
      std::stable_sort(failed.begin(),failed.end(),[&](const json &a,const json &b){return hard_margin(a)>hard_margin(b);});
      for(const auto &w:failed){
        if(progress||proposals>=12)break;
        const auto &o=*objects.at(w.at("source"));if(o.kind!="arc"||!w.value("nativeColorReleased",false))continue;
        auto stolen=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==w.at("contact");});
        if(stolen==best.at("contacts").end()||arc_hand_color_preferred(o,stolen->at("finger")))continue;
        const double actual=w.at("timeMs");
        auto admit=[&](json candidate,const char *method,bool structural=false,const json *protected_up=nullptr,bool fork_addition=false){
          repair_checkpoint();if(proposals>=12)return false;++proposals;
          auto reject=[&](const char *why){auto &v=rejections[std::string(method)+":"+why];v=v.is_number()?v.get<int>()+1:1;return false;};
          auto old_motion=measure_route_motion(best),motion=measure_route_motion(candidate);
          if(motion.at("peakSpeed").is_null()||(!old_motion.at("peakSpeed").is_null()&&motion.at("peakSpeed").get<double>()>old_motion.at("peakSpeed").get<double>()+1e-7)||!review_repair_admission(s,best,candidate).at("admitted").get<bool>())return reject("motion");
          if(!same_hand_geometry_compliant(candidate,&s)||!same_hand_techniques_compliant(s,candidate))return reject("geometry");
          auto r=check(s,candidate);const auto &old=best.at("report");
          if(protected_up&&std::none_of(r.at("timelineAudit").at("dye").begin(),r.at("timelineAudit").at("dye").end(),[&](const json &e){return e.at("kind")=="protected-up"&&e.at("contact")==protected_up->at("contact")&&std::abs(e.at("timeMs").get<double>()-protected_up->at("timeMs").get<double>())<=1e-7;}))return reject("unprotected-up");
          if(!refinement_nominal_clean(r)||!includes(hit_ids(r),hit_ids(old))||physical(r)!=physical(old)||!preserves_actual_arc_hand_events(s,best,old,candidate,r)||r.at("physicalContactPeak").get<int>()>old.at("physicalContactPeak").get<int>()){
            if(structural){json rules=json::object();for(const auto &e:r.at("issues")){auto &n=rules[e.at("rule").get<std::string>()];n=n.is_number()?n.get<int>()+1:1;}
              audit.push_back({{"method","gray-margin-helper-rejected"},{"source",o.id},{"rules",rules},{"preservedInputs",physical(r)==physical(old)},{"preservedHits",includes(hit_ids(r),hit_ids(old))},{"oldPhysicalPeak",old.at("physicalContactPeak")},{"newPhysicalPeak",r.at("physicalContactPeak")},{"preservedActualE007",preserves_actual_arc_hand_events(s,best,old,candidate,r)}});}
            return reject("native-ledger");}
          if(!preserves_extra_boundary(s,boundary,candidate,r,false))return reject("extra-boundary");
          if(!structural&&!refinement_touch_area_admitted(s,best,old,candidate,r,nullptr,fork_addition?&candidate.at("contacts").back():nullptr))return reject("touch-area");
          auto next_failed=failing_touch_area_witnesses(s,candidate,r);
          if(structural){
            // The old carrier paths are untouched. Every judgment moved to
            // a new physical consumer must meet the original TA floor.
            std::map<std::string,std::string> consumers;for(const auto &h:old.at("judgmentHits"))consumers[h.at("judgment")]=h.at("contact");
            for(const auto &e:next_failed)if(!consumers.count(e.at("judgment"))||consumers.at(e.at("judgment"))!=e.at("contact"))return reject("touch-area");
          }
          for(const auto &e:next_failed)if(e.at("judgment")==w.at("judgment"))return reject("target-margin");
          std::map<std::string,double> old_failed;for(const auto &e:ta_failed)old_failed[e.at("judgment")]=e.at("stability");
          for(const auto &e:next_failed){auto it=old_failed.find(e.at("judgment"));if(it==old_failed.end()||e.at("stability").get<double>()+1e-14<it->second)return reject("other-margin");}
          auto precision=[](const json &report){std::set<std::string> ids;for(const auto &e:report.at("warnings"))if(e.at("rule")=="T002")ids.insert(e.at("judgment"));return ids;};
          if(!includes(precision(old),precision(r)))return reject("precision");
          auto old_review=review_route_motion(best),review=review_route_motion(candidate);
          if(review.at("yellowRegionCount").get<int>()>old_review.at("yellowRegionCount").get<int>())return reject("yellow-motion");
          candidate["report"]=r;auto policy=finger_policy(s,candidate,necessity);
          if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())return reject("scope");
          audit.push_back({{"method",method},{"judgment",w.at("judgment")},{"source",o.id},{"incidentalContact",w.at("contact")},{"beforeStability",w.at("stability")},{"remainingUnstable",next_failed.size()}});
          candidate["fingerPolicy"]=std::move(policy);best=std::move(candidate);progress=true;return true;
        };
        for(std::size_t i=0;i<best.at("contacts").size()&&!progress&&proposals<12;++i){
          const auto carrier=best.at("contacts")[i];
          if(!arc_hand_color_preferred(o,carrier.at("finger"))||std::find(carrier.at("sources").begin(),carrier.at("sources").end(),json(o.id))==carrier.at("sources").end())continue;
          if(carrier.at("startMs").get<double>()>actual){
            double free=-std::numeric_limits<double>::infinity(),start=carrier.at("startMs");
            for(const auto &peer:best.at("contacts"))if(peer.at("finger")==carrier.at("finger")&&peer.at("id")!=carrier.at("id")&&peer.at("startMs").get<double>()<start)free=std::max(free,peer.at("endMs").get<double>()+transfer);
            if(auto early=eda::advance_macro_entry(s,carrier,o,actual,free)){auto p=best;p["contacts"][i]=std::move(*early);if(admit(std::move(p),"gray-margin-first-source-window-entry"))break;}
          }else if(carrier.at("endMs").get<double>()>=actual+phase){
            // The declared owner may already be down for an earlier real Tap.
            // Advance only its idle arrival, retaining that down and all credit.
            double begin=std::max({o.time,actual-phase,carrier.at("startMs").get<double>()+(carrier.at("pressSource").is_null()?0:8.)});
            double end=std::min(o.end,actual+4*phase);
            if(begin>actual||end<actual+phase)continue;
            auto p=best;p["contacts"][i]=route_edits::overlay_fn(carrier,begin,end,[&](double t){return s.target(o,t);},2*phase);
            if(admit(std::move(p),"gray-margin-declared-owner-arrival"))break;
          }
        }
        if(!progress)for(std::size_t i=0;i<best.at("contacts").size()&&!progress&&proposals<12;++i){
          const auto carrier=best.at("contacts")[i];auto finger=carrier.at("finger").get<std::string>();
          if(finger!=required_arc_hand(int(o.arc.color))+".index"||carrier.at("startMs").get<double>()>=actual||carrier.at("endMs").get<double>()<=actual||std::find(carrier.at("sources").begin(),carrier.at("sources").end(),json(o.id))!=carrier.at("sources").end())continue;
          // An already-down proper index can have a genuine idle interval
          // before its next duty without declaring this gray branch yet.
          double lo=carrier.at("startMs").get<double>()+(carrier.at("pressSource").is_null()?0:8.)+phase,hi=carrier.at("endMs").get<double>()-phase;
          for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==carrier.at("id")){
            double t=h.at("timeMs");if(t<=actual)lo=std::max(lo,t+phase);else hi=std::min(hi,t-phase);}
          double begin=std::max(o.time,actual-phase),end=std::min(o.end,actual+phase),ramp=std::min(begin-lo,hi-end);
          if(end<=begin||ramp<phase)continue;
          auto p=best;p["contacts"][i]=route_edits::overlay_fn(carrier,begin,end,[&](double t){return s.target(o,t);},ramp);
          std::set<std::size_t> seen{std::size_t(&o-s.objects.data())};std::vector<std::size_t> chain(seen.begin(),seen.end());
          for(std::size_t qi=0;qi<chain.size();++qi){const auto &unit=s.objects[chain[qi]];
            for(const auto *neighbors:{&unit.predecessors,&unit.successors})for(auto oi:*neighbors){const auto &peer=s.objects[oi];if(peer.kind=="arc"&&!peer.auxiliary&&peer.arc.color==o.arc.color&&std::find(stolen->at("sources").begin(),stolen->at("sources").end(),json(peer.id))!=stolen->at("sources").end()&&seen.insert(oi).second)chain.push_back(oi);}}
          for(auto oi:chain)if(std::find(p["contacts"][i]["sources"].begin(),p["contacts"][i]["sources"].end(),json(s.objects[oi].id))==p["contacts"][i]["sources"].end())p["contacts"][i]["sources"].push_back(s.objects[oi].id);
          if(admit(std::move(p),"gray-margin-existing-owner-idle-visit"))break;
        }
        if(!progress){
          // A single legal gray carrier can declare both diverging colors.
          // There is then no existing proper controller to advance. Add an
          // idle ordinary index along its same-color connected Source chain;
          // keep the original carrier and every real scoring down intact.
          std::string proper=required_arc_hand(int(o.arc.color))+".index";
          std::set<std::size_t> chain{std::size_t(&o-s.objects.data())};std::vector<std::size_t> queue(chain.begin(),chain.end());
          for(std::size_t qi=0;qi<queue.size();++qi){const auto &unit=s.objects[queue[qi]];
            for(const auto *neighbors:{&unit.predecessors,&unit.successors})for(auto oi:*neighbors){const auto &peer=s.objects[oi];
              if(peer.kind=="arc"&&!peer.auxiliary&&peer.arc.color==o.arc.color&&std::find(stolen->at("sources").begin(),stolen->at("sources").end(),json(peer.id))!=stolen->at("sources").end()&&chain.insert(oi).second)queue.push_back(oi);}}
          std::vector<std::size_t> ordered(chain.begin(),chain.end());std::sort(ordered.begin(),ordered.end(),[&](auto a,auto b){return std::pair{s.objects[a].time,s.objects[a].end}<std::pair{s.objects[b].time,s.objects[b].end};});
          double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
          double begin=std::min(s.objects[ordered.front()].time-2*phase,stolen->at("startMs").get<double>()-quantum),end=s.objects[ordered.back()].end,free_begin=-std::numeric_limits<double>::infinity(),short_end=-std::numeric_limits<double>::infinity();bool free=true;
          for(const auto &c:best.at("contacts"))if(c.at("finger")==proper){
            double a=c.at("startMs"),b=c.at("endMs");if(a<=actual&&b>actual){free=false;break;}
            // A fresh helper is a physical up/down, not a fixed-duration
            // transfer estimate. Native motion admission below decides the
            // actual travel; zero-displacement reentry needs no cost padding.
            if(b<=actual)free_begin=std::max(free_begin,b+quantum);else end=std::min(end,a-quantum);}
          begin=std::max(begin,free_begin);
          ordered.erase(std::remove_if(ordered.begin(),ordered.end(),[&](auto oi){return s.objects[oi].end<begin||s.objects[oi].time>end;}),ordered.end());
          for(auto oi:ordered)for(auto ti:s.objects[oi].ticks)short_end=std::max(short_end,std::max(begin,s.ticks[ti].time)+phase);
          if(free&&!ordered.empty()&&begin<actual&&end>=actual+phase){
            // A helper older than the old gray carrier can hit a preceding
            // foreign-color unit before release. If that already-scored
            // unit ends at a protected tail before the witnessed gray head,
            // use the real empty gap for down and reset the carrier's age.
            const judgment::Object *foreign=nullptr;
            if(std::abs(actual-o.time)<=1e-7)for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==stolen->at("id")&&!h.value("nativeColorReleased",false)){
              const auto &unit=*objects.at(h.at("source"));if(unit.kind!="arc"||unit.arc.color==o.arc.color||!arc_hand_color_preferred(unit,stolen->at("finger"))||unit.end>=actual||unit.end<stolen->at("startMs").get<double>()+phase+8||unit.end<=free_begin)continue;
              double witness=std::max(begin,unit.time);
              if(!s.present(unit,witness)||!s.accepts(unit,s.target(s.objects[ordered.front()],witness),witness))continue;
              // Protection is global native state, possibly inherited from
              // another ended group. Only the actual protected-up seal in
              // admit may authorize this cut; a Source group is no proof.
              if(!foreign||unit.end>foreign->end)foreign=&unit;
            }
            if(foreign&&stolen->at("endMs").get<double>()>=actual+phase){
              double cut=foreign->end,down=(cut+actual)/2;auto head=s.target(s.objects[ordered.front()],down);bool clear=down>cut&&down<actual;
              for(auto oi:s.arc_objects){const auto &unit=s.objects[oi];if(unit.arc.color!=o.arc.color&&s.present(unit,down)&&s.accepts(unit,head,down))clear=false;}
              auto suffix=route_edits::clip_contact(*stolen,actual,stolen->at("endMs"));suffix["id"]=stolen->at("id").get<std::string>()+"-gray-gap-resume-"+o.id;suffix["pressSource"]=nullptr;
              for(auto oi:s.discrete_order){const auto &unit=s.objects[oi];for(auto ti:unit.ticks)for(auto window:s.windows(s.ticks[ti]))for(auto t:{down,actual})if(t>=window[0]&&t<=window[1]&&s.accepts(unit,t==down?head:route_edits::path_at(suffix,t),t))clear=false;}
              if(clear){
                json helper={{"id",stolen->at("id").get<std::string>()+"-gray-owner-"+o.id},{"finger",proper},{"pressSource",nullptr},{"sources",json::array()},{"startMs",down},{"endMs",end},{"path",{{{"timeMs",down},{"point",head}},{{"timeMs",end},{"point",s.target(s.objects[ordered.back()],end)}}}}};
                for(auto oi:ordered)helper["sources"].push_back(s.objects[oi].id);
                if(auto calendar=eda::route_macro_contact(s,helper,ordered)){
                  auto p=best;auto index=std::size_t(stolen-best.at("contacts").begin());p["contacts"][index]=route_edits::clip_contact(*stolen,stolen->at("startMs"),cut);p["contacts"].push_back(std::move(*calendar));p["contacts"].push_back(std::move(suffix));
                  json seal={{"contact",stolen->at("id")},{"timeMs",cut}};
                  if(admit(std::move(p),"gray-margin-protected-gap-age-reset",true,&seal)){audit.back()["protectedTailMs"]=cut;audit.back()["helperDownMs"]=down;audit.back()["grayReentryMs"]=actual;}
                }
              }
            }
            for(int variant=0;variant<3;++variant){
              double start=variant==2?std::max(free_begin,std::min(actual,stolen->at("startMs").get<double>())-quantum):begin;
              double finish=variant==1?std::min(end,short_end):end;
              if(variant==1&&std::abs(finish-end)<1e-7)continue;
              if(variant==2&&start<=begin+1e-7)continue;
              if(progress||proposals>=12)break;if(finish<actual+phase)continue;
              json helper={{"id",stolen->at("id").get<std::string>()+"-gray-owner-"+o.id},{"finger",proper},{"pressSource",nullptr},{"sources",json::array()},{"startMs",start},{"endMs",finish},{"path",json::array()},{"method","gray-margin-source-chain-helper"}};
              for(auto oi:ordered)helper["sources"].push_back(s.objects[oi].id);
              auto first=s.target(s.objects[ordered.front()],start),last=s.target(s.objects[ordered.back()],finish);
              helper["path"]={{{"timeMs",start},{"point",first}},{{"timeMs",finish},{"point",last}}};
              auto calendar=eda::route_macro_contact(s,helper,ordered);if(!calendar)continue;
              if(variant==2){
                std::set<std::string> pending;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("timeMs").get<double>()>=start)pending.insert(h.at("source"));
                std::vector<const judgment::Object*> peers;for(auto oi:s.arc_objects){const auto &peer=s.objects[oi];if(peer.arc.color!=o.arc.color&&s.present(peer,start)&&pending.count(peer.id))peers.push_back(&peer);}
                auto original=*calendar;double until=std::min(finish,start+2*phase);
                *calendar=route_edits::overlay_fn(original,start,until,[&](double t){auto q=route_edits::path_at(original,t);
                  for(auto peer:peers)if(s.present(*peer,t)){auto center=s.target(*peer,t),own=s.target(s.objects[ordered.front()],std::min(start+phase,s.objects[ordered.front()].end));auto reference=s.target(*peer,std::min(start+phase,peer->end));
                    double direction=own[0]>=reference[0]?1.:-1.,edge=center[0]+direction*(1.9/8.5+.005);q[0]=direction>0?std::max(q[0],edge):std::min(q[0],edge);}
                  return q;},phase,false);
              }
              // The helper's real down must not consume a pre-existing
              // Tap/Sky, even before the new Source itself appears.
              auto down=calendar->at("path").front().at("point").get<judgment::Point>();std::vector<const judgment::Object*> inputs;
              for(auto oi:s.discrete_order){const auto &unit=s.objects[oi];bool active=false;for(auto ti:unit.ticks)for(auto window:s.windows(s.ticks[ti]))if(start>=window[0]&&start<=window[1])active=true;if(active)inputs.push_back(&unit);}
              auto safe=[&](judgment::Point q){return std::none_of(inputs.begin(),inputs.end(),[&](auto unit){return s.accepts(*unit,q,start);});};
              if(!safe(down)){
                std::vector<judgment::Point> placements;for(auto unit:inputs)for(double sign:{-1.,1.}){auto q=down;q[0]=unit->point[0]+sign*(unit->kind=="tap"?.25:1.9/8.5*unit->width)+sign*.005;placements.push_back(q);}
                const auto &head=s.objects[ordered.front()];auto heading=s.target(head,std::min(head.end,head.time+phase)),origin=s.target(head,head.time);
                auto placement_cost=[&](auto q){return safe(q)?std::hypot(q[0]-down[0],q[1]-down[1])+1e-6*((q[0]-down[0])*(heading[0]-origin[0])+(q[1]-down[1])*(heading[1]-origin[1])):1e9;};
                auto selected=std::min_element(placements.begin(),placements.end(),[&](auto a,auto b){return placement_cost(a)<placement_cost(b);});
                if(selected==placements.end()||!safe(*selected))continue;
                auto original=*calendar;auto arrival=std::min(finish,std::max(start+phase,std::min(s.objects[ordered.front()].time,start+2*phase)));auto target=route_edits::path_at(original,arrival),placement=*selected;
                *calendar=route_edits::overlay_fn(original,start,arrival,[&](double t){double f=(t-start)/(arrival-start);return judgment::Point{placement[0]+f*(target[0]-placement[0]),placement[1]+f*(target[1]-placement[1])};},phase,false);
              }
              auto p=best;p["contacts"].push_back(std::move(*calendar));
              if(admit(std::move(p),"gray-margin-source-chain-helper",true))break;
            }
          }else{auto &n=rejections["gray-margin-source-chain-helper:occupied-calendar"];n=n.is_number()?n.get<int>()+1:1;}
        }
        if(!progress){
          // A physical owner already en route need not be accelerated. Keep
          // the incidental hand just outside the stolen Source's box until
          // its ordinary owner arrives. Its own scored duties remain native
          // replay and TA constraints, including the original real down.
          const auto carrier=*stolen;std::size_t index=stolen-best.at("contacts").begin();
          double begin=std::max(o.time,actual-phase),end=std::min(o.end,actual+phase);
          for(int axis=0;axis<2&&!progress&&proposals<12;++axis){
            double radius=axis?2.5/8.5:1.9/8.5;
            auto q=route_edits::path_at(carrier,actual),target=s.target(o,actual);
            double direction=q[axis]>=target[axis]?1.:-1.;
            auto p=best;p["contacts"][index]=route_edits::overlay_fn(carrier,begin,end,[&](double t){auto at=route_edits::path_at(carrier,t),center=s.target(o,t);at[axis]=direction>0?std::max(at[axis],center[axis]+radius+.005):std::min(at[axis],center[axis]-radius-.005);return at;},2*phase);
            if(admit(std::move(p),"gray-margin-incidental-owner-exclusion"))break;
          }
        }
        for(double down_shift:{0.,-phase,phase}){
          if(progress||proposals>=12)break;
          auto paired=paired_gray_fork(s,best,w,o,*stolen,phase,down_shift);
          if(paired){
            const bool added=paired->at("contacts").size()>best.at("contacts").size();
            admit(std::move(*paired),"paired-gray-fork-separation",false,nullptr,added);
          }
        }
      }
      if(!progress)break;
    }
  }catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  if(best.at("contacts")!=input.at("contacts"))best["measurements"]=demands(s,best);
  audit.push_back({{"method","gray-margin-proposal-summary"},{"proposals",proposals},{"rejections",rejections}});best["incidentalGrayMarginAudit"]=std::move(audit);return best;
}

}

namespace arcaea::schedule::eda {
namespace {
using judgment::Source;using judgment::Object;using judgment::Point;
constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
double distance(Point a,Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);}
}
// Acquisition clearance is constructed from the correct hand's Source boxes,
// not the color which happened to win an ambiguous native acquisition order.
std::optional<json> propose_acquisition_eco(const judgment::Source &s,const json &plan,json &audit,int &proposals,
    std::optional<std::pair<double,double>> window){
  auto hit_ids=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);
  const auto &settings=judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition");
  if(!boundary.supported||!settings.value("enabled",true))return {};
  const auto margin=judgment::definition("techniques").at("margin");
  const double phase=margin.at("phaseMs"),fraction=margin.at("spatialRadiusFraction");
  const bool mirror=source_search_mirror(s);
  std::map<std::string,std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)objects[s.objects[i].id]=i;
  json seeds=old.at("timelineAudit").at("ambiguities");
  for(const auto &e:arc_hand_violations(s,plan,old))seeds.push_back(e);
  std::set<std::pair<std::string,std::string>> attempted;
  auto physical=[](const json &r){std::multiset<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(json({e.at("source"),e.at("contact"),e.at("targetJudgmentHit")}).dump());return out;};
  auto accept=[&](const json &candidate,const json &r,const std::set<std::string> &nominal,const json &before,const json &reference,const FrozenExtraBoundary &frozen,bool require_strict=true){
    bool actual_events_preserved=preserves_actual_arc_hand_events(s,before,reference,candidate,r);
    bool progress=!require_strict||r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size()<reference.at("issues").size()+reference.at("timelineAudit").at("ambiguities").size()||actual_arc_hand_event_count(s,candidate,r)<actual_arc_hand_event_count(s,before,reference);
    return actual_events_preserved&&progress&&replay_repair_progress(reference,r,nominal,false,true)&&physical(r)==physical(reference)&&
      review_repair_admission(s,before,candidate).at("admitted").get<bool>()&&
      preserves_extra_boundary(s,frozen,candidate,r,false);
  };
  std::optional<json> paired;
  const auto paired_limit=std::min(proposals+4,std::min(8,settings.value("maximumNominalProposals",40)));
  place_paired_gray_reentry(s,plan,hand_detail::arc_hand_observations(s,plan,old),phase,proposals,paired_limit,[&](json candidate){
    repair_checkpoint();
    auto report=check(s,candidate);
    const auto before=measure_route_motion(plan).at("peakSpeed"),after=measure_route_motion(candidate).at("peakSpeed");
    if(after.is_null()||(!before.is_null()&&after.get<double>()>before.get<double>()+1e-7)||
       !accept(candidate,report,hit_ids(report),plan,old,boundary))return false;
    candidate["report"]=std::move(report);
    audit.push_back({{"method","paired-gray-source-window-reentry"},{"status","replay-admissible"}});
    paired=std::move(candidate);
    return true;
  },window);
  if(paired)return paired;
  auto perturb=[](json value,const std::array<double,3> &d){
    for(auto &contact:value["contacts"])if(contact.at("finger")=="L.index"||contact.at("finger")=="R.index"){
      contact["startMs"]=contact.at("startMs").get<double>()+d[2];contact["endMs"]=contact.at("endMs").get<double>()+d[2];
      for(auto &k:contact["path"]){k["timeMs"]=k.at("timeMs").get<double>()+d[2];k["point"][0]=k.at("point")[0].get<double>()+d[0];k["point"][1]=k.at("point")[1].get<double>()+d[1];}
    }
    return value;
  };
  // A short real input can accidentally re-acquire an already scored Arc
  // which SV still presents after its authored end. Its up then blocks the
  // next legitimate control. Place that same down inside its real input box,
  // outside the completed Source, without changing any Arc path or clock.
  struct PastInputWindow {std::size_t object;double begin,end;};
  std::vector<PastInputWindow> past;
  const auto old_hits=hit_ids(old);
  auto pure_input=[&](const json &c)->const Object*{
    if(c.at("path").empty()||c.at("pressSource").is_null()||(c.at("finger")!="L.index"&&c.at("finger")!="R.index")||
        c.at("sources").size()!=1||c.at("sources").front()!=c.at("pressSource")||
        c.at("endMs").get<double>()-c.at("startMs").get<double>()>judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>()+eps)return nullptr;
    auto it=objects.find(c.at("pressSource"));if(it==objects.end())return nullptr;const auto &o=s.objects[it->second];if(o.kind!="tap"&&o.kind!="sky")return nullptr;
    for(const auto &k:c.at("path"))if(k.at("point")!=c.at("path").front().at("point"))return nullptr;
    for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("source")!=o.id)return nullptr;
    return &o;
  };
  const auto input_choices=[&](const Object &input,Point original){
    std::vector<Point> choices{input.point};
    for(double dx:{-1.,0.,1.})for(double dy:{-1.,0.,1.}){
      auto point=input_interior(input,{input.point[0]+dx,input.point[1]+dy});
      if(std::none_of(choices.begin(),choices.end(),[&](Point previous){return distance(previous,point)<=eps;}))choices.push_back(point);
    }
    std::stable_sort(choices.begin(),choices.end(),[&](Point x,Point y){
      const double near_x=distance(x,input.point),near_y=distance(y,input.point);
      if(std::abs(near_x-near_y)>eps)return near_x<near_y;
      const double old_x=distance(x,original),old_y=distance(y,original);
      if(std::abs(old_x-old_y)>eps)return old_x<old_y;
      return std::pair{mirror?1-x[0]:x[0],x[1]}<std::pair{mirror?1-y[0]:y[0],y[1]};
    });
    return choices;
  };
  std::map<std::pair<std::string,int>,const json*> acquired;
  const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  const auto intersects=[&](double first,double last){return !window||(last>=window->first&&first<=window->second);};
  for(const auto &event:old.at("timelineAudit").at("dye")){
    if(!event.contains("contact")||!event.contains("color"))continue;auto key=std::make_pair(event.at("contact").get<std::string>(),event.at("color").get<int>());
    if(event.at("kind")=="acquire"){acquired[key]=&event;continue;}
    if(event.at("kind")!="cooldown-start"||!acquired.count(key)||
       !intersects(event.at("timeMs"),event.at("timeMs").get<double>()+cooldown))continue;const auto &acquisition=*acquired.at(key);
    auto oi=objects.find(acquisition.at("source"));if(oi==objects.end())continue;const auto &arc=s.objects[oi->second];
    if(arc.kind!="arc"||arc.auxiliary||arc.end>=acquisition.at("timeMs").get<double>()-eps||
        std::any_of(arc.ticks.begin(),arc.ticks.end(),[&](auto ti){return !old_hits.count(s.ticks[ti].id);}))continue;
    auto ci=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==event.at("contact");});
    if(ci==plan.at("contacts").end()||!pure_input(*ci))continue;
    double until=-std::numeric_limits<double>::infinity(),up=event.at("timeMs");
    for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006"&&!issue.at("sources").empty()){
      auto target=objects.find(issue.at("sources").front());double t=issue.at("startMs");
      if(target!=objects.end()&&s.objects[target->second].kind=="arc"&&int(s.objects[target->second].arc.color)==key.second&&t>=up-eps&&t<=up+cooldown+eps)until=std::max(until,t);
    }
    if(std::isfinite(until))past.push_back({oi->second,ci->at("startMs"),until});
  }
  if(!past.empty()){
    auto candidate=plan;json placements=json::array();const double mx=rx*fraction,my=ry*fraction;
    const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
    for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){repair_checkpoint();const auto &c=plan.at("contacts")[ci];const auto *input=pure_input(c);if(!input)continue;
      double a=c.at("startMs"),b=c.at("endMs");if(window&&(a<window->first||b>window->second))continue;std::vector<std::size_t> arcs;
      for(const auto &w:past)if(a>=w.begin-eps&&a<=w.end+eps)arcs.push_back(w.object);if(arcs.empty())continue;
      std::vector<double> clocks{a-phase,b+phase,a,b};for(double t=a-phase;t<b+phase;t+=step)clocks.push_back(t);
      const auto &presence=s.presence_windows(a-phase,b+phase);for(auto oi:arcs)for(auto w:presence[oi]){clocks.push_back(w[0]);clocks.push_back(w[1]);}
      std::sort(clocks.begin(),clocks.end());clocks.erase(std::unique(clocks.begin(),clocks.end()),clocks.end());
      auto free=[&](Point point,bool margin){for(double t:clocks)for(auto oi:arcs){const auto &arc=s.objects[oi];if(!s.present(arc,t))continue;
          for(Point d:std::vector<Point>{{0,0},{margin?mx:0,0},{margin?-mx:0,0},{0,margin?my:0},{0,margin?-my:0}})
            if(s.accepts(arc,{point[0]+d[0],point[1]+d[1]},t))return false;
        }
        return true;};
      Point original=c.at("path").front().at("point");if(free(original,false))continue;
      for(auto q:input_choices(*input,original))if(s.accepts(*input,q,a)&&free(q,true)){
        for(auto &k:candidate["contacts"][ci]["path"])k["point"]=q;
        candidate["contacts"][ci]["method"]="source-window-unserved-input-exclusive";
        placements.push_back({{"contact",c.at("id")},{"inputSource",input->id},{"oldPoint",original},{"point",q}});break;
      }
    }
    if(!placements.empty()){
      if(++proposals>std::min(8,settings.value("maximumNominalProposals",40)))return {};
      auto rows=[](const json &r){std::multiset<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(e.dump());return out;};
      auto r=check(s,candidate);auto nominal=hit_ids(r);
      bool pass=accept(candidate,r,nominal,plan,old,boundary)&&rows(r)==rows(old)&&refinement_touch_area_admitted(s,plan,old,candidate,r);
      json probes=json::array();
      if(pass&&repair_outer_gate())for(auto d:std::array<std::array<double,3>,6>{{{0,0,-phase},{0,0,phase},{-mx,0,0},{mx,0,0},{0,-my,0},{0,my,0}}}){
        OuterNominalReplay outer;repair_checkpoint();auto v=perturb(candidate,d),before=perturb(plan,d);auto reference=check(s,before);before["report"]=reference;auto frozen=freeze_extra_boundary(s,before);auto q=check(s,v);
        bool ok=frozen.supported&&accept(v,q,nominal,before,reference,frozen,false)&&rows(q)==rows(reference)&&refinement_touch_area_admitted(s,before,reference,v,q);
        probes.push_back({{"offset",d},{"passed",ok}});if(!ok){pass=false;break;}
      }
      audit.push_back({{"method","SourceWindowUnservedInputAcquisition"},{"source",s.objects[past.front().object].id},{"placements",placements},{"actualClocksPreserved",true},{"relativeProbes",probes},{"status",pass?"replay-admissible":"rejected"}});
      if(pass){candidate["report"]=std::move(r);return candidate;}
    }
  }
  for(const auto &e:seeds){repair_checkpoint();if(!e.contains("contact")||!intersects(e.at("timeMs"),e.at("timeMs")))continue;
    auto ci=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("contact");});
    if(ci==plan.at("contacts").end())continue;
    const auto &original=*ci;std::size_t index=ci-plan.at("contacts").begin();
    // A short real down can move inside its own input region while keeping
    // its episode, finger and clocks. Use the actual wrong-color acquisition
    // as an exclusion witness and let replay judge the remaining timeline.
    if(const auto *input=pure_input(original);input&&e.value("evidence",std::string())=="actual-dye-acquisition"&&
       !e.at("source").is_null()&&objects.count(e.at("source"))){
      const auto &rival=s.objects[objects.at(e.at("source"))];
      const double start=original.at("startMs"),end=original.at("endMs");
      const double clock=e.at("timeMs");
      const auto placement=original.at("path").front().at("point").get<Point>();
      if(!window||(window->first<=start&&end<=window->second))
        for(auto next:input_choices(*input,placement)){
          if(next==placement||!s.accepts(*input,next,start)||s.accepts(rival,next,clock))continue;
          if(++proposals>std::min(8,settings.value("maximumNominalProposals",40)))return {};
          auto candidate=plan;
          for(auto &k:candidate["contacts"][index]["path"])k["point"]=next;
          auto observed=check(s,candidate);
          const bool pass=accept(candidate,observed,hit_ids(observed),plan,old,boundary);
          audit.push_back({{"method","source-window-real-down-placement"},{"contact",original.at("id")},
            {"inputSource",input->id},{"competingSource",rival.id},{"actualClocksPreserved",true},
            {"status",pass?"replay-admissible":"rejected"}});
          if(pass){candidate["report"]=std::move(observed);return candidate;}
        }
    }
    std::set<std::size_t> duty_set;
    for(const auto &id:original.at("sources"))if(objects.count(id))duty_set.insert(objects.at(id));
    for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==original.at("id"))duty_set.insert(objects.at(h.at("source")));
    std::vector<std::size_t> duties(duty_set.begin(),duty_set.end()),targets;
    for(auto oi:duties){const auto &o=s.objects[oi];if(o.kind=="arc"&&arc_hand_candidate_allowed(s,o,original.at("finger"),e.at("timeMs"))&&s.present(o,e.at("timeMs")))targets.push_back(oi);}
    std::stable_sort(targets.begin(),targets.end(),[&](auto a,auto b){return source_search_key(s.objects[a],mirror)<source_search_key(s.objects[b],mirror);});
    for(auto oi:targets){const auto &own=s.objects[oi];
      if(!attempted.emplace(original.at("id"),own.id).second)continue;
      auto candidates=macro_translations(s,original,own,duties);
      auto translated=macro_translations(s,original,own,duties,true);
      candidates.insert(candidates.end(),translated.begin(),translated.end());
      if(candidates.empty()&&audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"contact",original.at("id")},{"status","not-proposed"},{"reason","no-common-exclusive-offset-or-idle-clock"}});
      for(const auto &proposal:candidates){
        repair_checkpoint();if(++proposals>std::min(8,settings.value("maximumNominalProposals",40)))return {};
        double entry_phase=phase;
        if(proposal.whole_contact&&!original.at("pressSource").is_null())entry_phase=std::min(phase,judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase);
        if(entry_phase<=0)continue;
        auto make=[&](double a,double b){auto contact=translate_macro_contact(s,original,own,proposal,a,b);if(!contact)return json(nullptr);auto out=plan;out["contacts"][index]=std::move(*contact);return out;};
        auto c=make(0,0);if(c.is_null())continue;auto physics=review_repair_admission(s,plan,c);
        if(!physics.at("admitted").get<bool>()){if(audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"status","nominal-rejected"},{"reason","physical-peak-regression"},{"physics",physics}});continue;}
        auto r=check(s,c);auto nominal=hit_ids(r);if(!accept(c,r,nominal,plan,old,boundary)){
          if(audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"status","nominal-rejected"},{"reason","full-ledger-or-event-nonregression"},{"issues",r.at("issues").size()},{"ambiguities",r.at("timelineAudit").at("ambiguities").size()},{"wrongHandEvents",actual_arc_hand_event_count(s,c,r)}});continue;
        }
        bool pass=true;json phases=json::array(),probes=json::array();
        for(double a:endpoint_shifts(entry_phase))for(double b:endpoint_shifts(phase)){OuterNominalReplay outer_probe(b!=0||a!=0);
          repair_checkpoint();auto v=make(a,b);bool ok=false;if(!v.is_null()){auto q=check(s,v);ok=accept(v,q,nominal,plan,old,boundary);}
          phases.push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok}});if(!ok){pass=false;break;}
        }
        // Same six relative probes as local refinement, without moving frozen
        // extras or increasing the enclosing repair's deadline/proposal quota.
        const double dx=1.9/8.5*fraction,dy=2.5/8.5*fraction;
        if(pass&&repair_outer_gate())for(auto d:std::array<std::array<double,3>,6>{{{0,0,-phase},{0,0,phase},{-dx,0,0},{dx,0,0},{0,-dy,0},{0,dy,0}}}){
          OuterNominalReplay outer_probe;repair_checkpoint();auto v=perturb(c,d),before=perturb(plan,d);auto reference=check(s,before);before["report"]=reference;
          auto frozen=freeze_extra_boundary(s,before);auto q=check(s,v);
          // Compare actual events against the same physical perturbation of
          // the old partial plan. Still retain every nominal new/old hit;
          // an unrelated unresolved packet cannot block local composition.
          bool ok=frozen.supported&&accept(v,q,nominal,before,reference,frozen,false);probes.push_back({{"offset",d},{"passed",ok}});if(!ok){pass=false;break;}
        }
        if(pass){audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"contact",original.at("id")},{"offset",proposal.offset},{"phaseVariants",phases},{"relativeProbes",probes},{"status","replay-admissible"},{"shapePreserved",true}});c["report"]=std::move(r);return c;}
        if(audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"contact",original.at("id")},{"status","probe-rejected"},{"phaseVariants",phases},{"relativeProbes",probes}});
      }
    }
  }return {};
}

}
