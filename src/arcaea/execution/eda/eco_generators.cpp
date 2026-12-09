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
