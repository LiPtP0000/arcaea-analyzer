#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/prefix_replay.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <numeric>
#include <limits>
#include <tuple>

namespace arcaea::schedule::eda {
namespace {
using judgment::Point;
struct ActionState {
  MacroSelection choices;
  std::vector<std::shared_ptr<const json>> contacts;
  std::vector<std::size_t> contact_macros;
  std::array<std::optional<std::size_t>,layout_detail::finger_count> last;
  std::set<std::size_t> missed_ticks,missed_inputs;
  double motion=0,peak=0;
  std::map<std::size_t,std::size_t> release_risks;
  std::size_t release_risk=0;
  std::size_t native_prefix_errors=0;
  std::size_t entry_errors=0,last_action=0;
  bool entry_checked=true;
  std::shared_ptr<const TimelineReplayState> native_state;
  std::shared_ptr<const json> native_boundary;
};
struct Obligation {bool down;std::size_t index;double clock;};
struct Terminal {Point point{};double time=0;};
struct SearchDomain {
  const PhraseMacro &phrase;
  const std::vector<std::size_t> &actions;
  std::set<std::size_t> ticks,inputs,allowed;
  SearchDomain(const PhraseMacro &p,const std::vector<std::size_t> &a,const DesignSpec &d):phrase(p),actions(a),ticks(p.ticks.begin(),p.ticks.end()),allowed(a.begin(),a.end()){
    std::set<std::size_t> notes(p.notes.begin(),p.notes.end());
    for(const auto &input:d.input_duties())if(notes.count(input.object))inputs.insert(input.object);
  }
};
struct Realization {
  std::shared_ptr<const json> contact;
  std::shared_ptr<const json> prefix_contact;
  Terminal entry,exit;
  double motion=0,peak=0;
};
struct CoupledRealization {
  Realization before,after;
  std::shared_ptr<const json> before_input,after_input;
};
Realization summarize(const DesignSpec &design,json contact){
  Realization result;if(contact.is_null())return result;
  const auto &path=contact.at("path");result.entry={path.front().at("point"),path.front().at("timeMs")};result.exit={path.back().at("point"),path.back().at("timeMs")};
  for(std::size_t k=1;k<path.size();++k){
    auto edge=assess_air_transfer(design,{contact.at("finger"),path[k-1].at("point"),path[k].at("point"),path[k-1].at("timeMs"),path[k].at("timeMs")});
    result.peak=std::max(result.peak,edge.speed);result.motion+=edge.projected_distance;
  }
  result.contact=std::make_shared<const json>(std::move(contact));return result;
}
json materialize(const ActionState &state,const DesignSpec &design){
  json plan={{"format","execution-plan/2"},{"contacts",json::array()}};
  for(const auto &c:state.contacts)plan["contacts"].push_back(*c);
  if(!design.tools().empty())plan["techniqueInvocations"]=design.tools();
  return plan;
}
std::optional<Obligation> frontier(const ActionState &state,const DesignSpec &design,const MacroGraph &graph,const MacroConstraintIndex &constraints,const SearchDomain *domain=nullptr){
  const auto &s=design.source();std::optional<Obligation> first;
  auto offer=[&](bool down,std::size_t index,double time){
    if(!first||std::tuple{time,!down,index}<std::tuple{first->clock,!first->down,first->index})first=Obligation{down,index,time};
  };
  // Dispatch by feasible macro entry domains. A later nominal Tick can
  // require a controller to enter earlier than the next discrete Source;
  // sorting only the native Tick/Source clocks would hide that causal edge.
  for(const auto &macro:graph.macros)if((!domain||domain->allowed.count(macro.id))&&macro.kind!=MacroKind::Handoff&&state.choices.admits(constraints,macro.id)){
    bool offered=false;
    for(auto input:macro.presses)if(!state.missed_inputs.count(input)){offer(true,input,macro.entry.time.earliest);offered=true;break;}
    if(!offered)for(auto tick:macro.covers)if(!state.missed_ticks.count(tick)){offer(false,tick,macro.entry.time.earliest);break;}
  }
  // Unsupported obligations remain explicit failures after all executable
  // macro alternatives, rather than silently disappearing from exact cover.
  if(!first){
    for(const auto &d:design.input_duties())if((!domain||domain->inputs.count(d.object))&&!state.choices.presses.count(d.object)&&!state.missed_inputs.count(d.object))offer(true,d.object,s.objects[d.object].time);
    for(std::size_t ti=0;ti<s.ticks.size();++ti)if((!domain||domain->ticks.count(ti))&&!state.choices.ticks.count(ti)&&!state.missed_ticks.count(ti))offer(false,ti,s.ticks[ti].time);
  }
  return first;
}
bool permitted(const DesignSpec &design,const RegionMacro &macro,int finger){
  const auto &s=design.source();const auto &name=layout_detail::owners[finger];
  for(auto oi:macro.sources){const auto &o=s.objects[oi];
    const auto bound=solve_tool_finger(o);if(!bound.empty()&&bound!=name)return false;
    if(finger>=2){
      const auto &grants=design.finger_grants();
      if(!grants.eligible_extra_sources.count(oi))return false;
      if(grants.thumb_only_extra_sources.count(oi)&&!grants.necessary_extra_sources.count(oi)&&finger!=6&&finger!=7)return false;
    }
    if(o.kind=="arc"&&!arc_hand_candidate_allowed(s,o,name,o.time))return false;
  }
  return true;
}
json episode(const DesignSpec &design,const RegionMacro &macro,int finger,double down,double up){
  const auto &s=design.source();const auto &o=s.objects[macro.sources.front()];
  Point point=macro.dwell_point.value_or(s.target(o,down));
  const bool discrete=o.kind=="tap"||o.kind=="sky";
  json c={{"id","macro-"+std::to_string(macro.id)},{"finger",layout_detail::owners[finger]},
    {"startMs",down},{"endMs",up},{"pressSource",macro.kind==MacroKind::Down&&discrete?json(o.id):json(nullptr)},
    {"sources",json::array()},{"path",json::array()},
    {"regionMacro",{{"id",macro.id},{"kind",int(macro.kind)}}}};
  for(auto oi:macro.sources)c["sources"].push_back(s.objects[oi].id);
  if(macro.kind==MacroKind::Down||macro.dwell_point){
    c["path"]={{{"timeMs",down},{"point",point}},{{"timeMs",up},{"point",point}}};
    return c;
  }
  std::vector<std::size_t> objects=macro.sources;
  auto clocks=macro_route_clocks(s,objects,macro.covers,down,up,down,0);
  if(clocks.empty())return nullptr;
  // Source queries only render an already selected Corridor. They neither
  // advance the search nor select a macro, Finger, release or handoff.
  std::vector<double> knots{down,up};
  for(double t=down+4;t<up;t+=4)knots.push_back(t);
  for(auto oi:objects)for(double t:s.objects[oi].target_times)if(t>down&&t<up)knots.push_back(t);
  for(const auto &clock:clocks){if(clock.arrive>down&&clock.arrive<up)knots.push_back(clock.arrive);if(clock.depart>down&&clock.depart<up)knots.push_back(clock.depart);}
  std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
  for(double t:knots)c["path"].push_back({{"timeMs",t},{"point",macro_route_point(s,clocks,t)}});
  return c;
}
bool covers(const DesignSpec &design,const RegionMacro &macro,const json &contact){
  const auto &s=design.source();const double radius=design.techfile().execution_rules().at("motionReview").at("touchAreaStability").at("radiusFraction");
  const double floor=design.techfile().execution_rules().at("motionReview").at("touchAreaStability").at("minimumStability");
  const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
  for(auto ti:macro.covers){const auto &tick=s.ticks[ti];const auto &o=s.objects[tick.object];bool supported=false;
    for(auto w:s.windows(tick)){
      // Up is half-open in the real timeline. A mathematical witness at the
      // very instant of up (or an unobservable nextafter sliver) cannot cover
      // a Tick whose native scoring window only opens at that instant.
      double lo=std::max(w[0],contact.at("startMs").get<double>()),hi=std::min(w[1],contact.at("endMs").get<double>()-quantum);
      if(lo>hi)continue;
      for(double t:{std::clamp(tick.time,lo,hi),(lo+hi)/2,lo,hi})if(s.accepts(o,layout_detail::path_at(contact,t),t)&&
        (o.kind!="arc"||arc_hand_candidate_allowed(s,o,contact.at("finger"),t))&&(nominal_acceptance_only||touch_area_stability(s,o,layout_detail::path_at(contact,t),t,radius)>=floor)){supported=true;break;}
      if(supported)break;
    }
    if(!supported)return false;
  }
  return true;
}
// This necessary capacity bound looks through the complete selected episode.
// It forces a release/reentry alternative before a later physical down packet,
// rather than discovering that packet only after choosing a long Corridor.
bool reserves_downs(const DesignSpec &design,const ActionState &state,const json &candidate,int finger){
  const auto &s=design.source();std::map<double,std::vector<std::size_t>> packets;
  for(const auto &d:design.input_duties())if(d.discrete_down&&!state.choices.presses.count(d.object))packets[s.objects[d.object].time].push_back(d.object);
  const double pure=design.techfile().judgment_rules().at("parameters").at("bigPureMs");
  for(const auto &[time,packet]:packets){
    if(time-pure<candidate.at("startMs").get<double>()||time+pure>candidate.at("endMs").get<double>())continue;
    // Certified extra downs have their separate native scope; this two-index
    // necessary bound makes no claim about their admissible allocation.
    if(std::any_of(packet.begin(),packet.end(),[&](auto oi){return design.finger_grants().eligible_extra_sources.count(oi);}))continue;
    int occupied=finger<2?1:0;
    for(int f=0;f<2;++f)if(f!=finger&&state.last[f]){const auto &c=*state.contacts[*state.last[f]];occupied+=c.at("startMs").get<double>()<=time-pure&&c.at("endMs").get<double>()>=time+pure;}
    if(int(packet.size())>2-occupied)return false;
  }
  return true;
}
std::size_t release_risk(const DesignSpec &design,const json &contact,const std::map<std::string,std::size_t> &objects){
  const auto &s=design.source();std::set<int> colors;
  for(const auto &id:contact.at("sources")){const auto &o=s.objects[objects.at(id)];if(o.kind=="arc")colors.insert(int(o.arc.color));}
  const double up=contact.at("endMs"),down=contact.at("startMs"),quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs"),cooldown=design.techfile().judgment_rules().at("dye").at("maximumCooldownMs");
  std::size_t result=0;
  for(int color:colors){bool released=false,protected_up=false,future=false;
    for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.arc.color!=color)continue;
      if(s.color_released(o,up-quantum))released=true;
      for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))future|=w[1]>up&&w[0]<up+cooldown;
    }
    for(const auto &group:s.color_groups)if(group.color==color&&group.end>=down&&group.end<=up)protected_up=true;
    // A proposal risk, never a replacement for actual protection ownership.
    // Prior groups or another carrier can change the real entry contract;
    // native prefix replay still decides its state and all final admission.
    result+=future&&!released&&!protected_up;
  }
  return result;
}
auto rank(const ActionState &s){return std::tuple{s.missed_ticks.size()+s.missed_inputs.size(),s.native_prefix_errors,s.entry_errors,s.release_risk,s.peak>route_peak_speed_trigger(),s.peak,s.motion,s.contacts.size()};}
std::vector<ActionState> retain_topologies(std::vector<ActionState> candidates,std::size_t outer_width,std::size_t inner_width,std::size_t *retained_topologies=nullptr){
  // One outer slot owns a bundle of internal boundary realizations. Clock
  // variants consume the explicit inner allowance, never another outer slot.
  std::map<std::string,std::set<std::string>> groups;std::vector<ActionState> kept;
  for(auto &state:candidates){json topology={state.choices.selected,state.contact_macros,state.missed_ticks,state.missed_inputs};
    json fingers=json::array();for(const auto &c:state.contacts)fingers.push_back({c->at("id"),c->at("finger")});topology.push_back(std::move(fingers));auto key=topology.dump();
    auto group=groups.find(key);if(group==groups.end()){if(groups.size()>=outer_width)continue;group=groups.emplace(key,std::set<std::string>{}).first;}
    if(group->second.size()>=inner_width)continue;
    json clocks=json::array();for(const auto &last:state.last)if(last)clocks.push_back(*state.contacts[*last]);else clocks.push_back(nullptr);
    if(group->second.insert(clocks.dump()).second)kept.push_back(std::move(state));
  }
  if(retained_topologies)*retained_topologies=groups.size();return kept;
}

}

struct RegionContinuation final:PhraseContinuation {
  ActionState state;
  std::shared_ptr<const DesignSpec> owner;
  std::shared_ptr<const PhraseActionGraph> graph;
  std::size_t phrase=0;
};

namespace {
LayoutSeed search_impl(const DesignSpec &design,const MacroGraph &graph,const DrcOracle &oracle,PnrBudget &budget,const json &settings,
    const SearchDomain *domain=nullptr,const std::shared_ptr<const RegionContinuation> &entry={},
    const std::shared_ptr<const PhraseActionGraph> &phrase_graph={},std::vector<PhraseAlternative> *rows=nullptr){
  if((&design.source()!=&graph.design->source()&&(!domain||design.source().input()!=graph.design->source().input()))||&oracle.design().source()!=&design.source())throw std::invalid_argument("MacroGraph/Oracle design ownership mismatch");
  MotionFrame frame(design.source());const auto &s=design.source();MacroConstraintIndex constraints(graph);
  std::vector<std::vector<std::size_t>> by_tick(s.ticks.size()),by_input(s.objects.size());
  for(const auto &m:graph.macros)if((!domain||domain->allowed.count(m.id))&&m.kind!=MacroKind::Handoff){for(auto ti:m.covers)by_tick.at(ti).push_back(m.id);for(auto oi:m.presses)by_input.at(oi).push_back(m.id);}
  const auto width=std::clamp(settings.value("beamWidth",12),1,design.techfile().execution_rules().at("search").at("maximumBeamWidth").get<int>());
  const auto inner_width=std::clamp(settings.value("macroRealizationsPerTopology",2),1,4);
  const double phase=design.techfile().technique_rules().at("margin").at("phaseMs");
  const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
  std::vector<ActionState> beam(1);std::size_t expansions=0,handoffs=0,prefix_calls=0,reused_steps=0,max_outer_seen=0,max_physical_seen=0;bool exhausted=false;
  if(entry){
    if(!domain||entry->graph!=phrase_graph||entry->phrase+1!=domain->phrase.id)
      throw std::invalid_argument("Phrase entry is not the preceding boundary of this action graph");
    beam.front()=entry->state;
    beam.front().native_state=rebind_replay_state(entry->state.native_state,entry->owner->source(),s);
  }
  const double frozen_before=entry?replay_state_view(entry->state.native_state).value("timeMs",-std::numeric_limits<double>::infinity()):-std::numeric_limits<double>::infinity();
  // Geometry and internal motion are immutable for this boundary contract.
  // Cache those inner solves; never cache native color/activation admission
  // independently of the outer branch's actual shared replay checkpoint.
  using RealizationKey=std::tuple<std::size_t,int,double,double>;
  std::map<RealizationKey,Realization> inner_cache;
  std::map<std::tuple<const json*,std::size_t,double>,Realization> continuation_cache;
  using HandoffKey=std::tuple<const json*,const json*,std::size_t,double>;
  std::map<HandoffKey,CoupledRealization> handoff_cache;
  std::map<std::pair<std::size_t,std::size_t>,std::vector<std::size_t>> seams;
  for(const auto &m:graph.macros)if((!domain||domain->allowed.count(m.id))&&m.kind==MacroKind::Handoff&&m.sources.size()==2)seams[{m.sources.front(),m.sources.back()}].push_back(m.id);
  std::size_t inner_knots=0,continuation_knots=0,handoff_knots=0;
  std::map<std::string,std::size_t> source_index;for(std::size_t oi=0;oi<s.objects.size();++oi)source_index[s.objects[oi].id]=oi;
  std::map<const json*,std::pair<std::shared_ptr<const json>,std::size_t>> release_cache;
  auto cached_release_risk=[&](const std::shared_ptr<const json> &c){auto found=release_cache.find(c.get());if(found==release_cache.end()){
    if(release_cache.size()>=4096)release_cache.clear();found=release_cache.emplace(c.get(),std::pair{c,release_risk(design,*c,source_index)}).first;
  }return found->second.second;};
  const auto obligations=domain?domain->ticks.size()+domain->inputs.size():s.ticks.size()+design.input_duties().size();
  const auto prefix_stride=domain?std::max<std::size_t>(8,(obligations+1)/2):std::max<std::size_t>(1,obligations/8);
  for(std::size_t step=0;step<obligations+1;++step){
    std::vector<ActionState> next;bool unfinished=false;
    for(const auto &state:beam){
      auto duty=frontier(state,design,graph,constraints,domain);if(!duty){next.push_back(state);continue;}unfinished=true;
      const auto &options=duty->down?by_input[duty->index]:by_tick[duty->index];bool any=false;
      for(auto index:options){const auto &macro=graph.macros[index];if(!state.choices.admits(constraints,index))continue;
        std::vector<double> entries{std::clamp(macro.entry.time.preferred,macro.entry.time.earliest,macro.entry.time.latest)};
        if(macro.kind==MacroKind::Down&&s.objects[macro.sources.front()].kind=="hold")entries={std::min(macro.entry.time.latest,macro.entry.time.preferred+phase+quantum)};
        else if(macro.kind==MacroKind::Down)for(double delta:{-phase,phase}){double t=macro.entry.time.preferred+delta;if(t>=macro.entry.time.earliest&&t<=macro.entry.time.latest)entries.push_back(t);}
        if(macro.kind!=MacroKind::Down){double t=std::max(macro.entry.time.earliest,entries.front()-phase);if(t!=entries.front())entries.push_back(t);
          if(macro.entry.time.latest>entries.front()+phase){entries.push_back((entries.front()+macro.entry.time.latest)/2);entries.push_back(macro.entry.time.latest);}
        }
        std::vector<double> releases{macro.exit.time.preferred,macro.exit.time.earliest};
        if(macro.kind==MacroKind::Down)releases={0};
        for(int finger:std::vector<int>{0,1,4,5,2,3,6,7}){
          if(!permitted(design,macro,finger))continue;
          for(double down:entries)for(double release:releases){
            if(!budget.spend()||optional_work_exhausted()){exhausted=true;break;}++work_usage.probeChecks;++expansions;
            double up=macro.kind==MacroKind::Down?down+8:std::clamp(release,macro.exit.time.earliest,macro.exit.time.latest);
            if(up<=down)continue;
            auto key=RealizationKey{index,finger,down,up};auto cached=inner_cache.find(key);
            if(cached==inner_cache.end()){
              if(inner_knots>600000){inner_cache.clear();inner_knots=0;}
              auto contact=episode(design,macro,finger,down,up);
              if(!contact.is_null()&&!covers(design,macro,contact))contact=nullptr;
              if(!contact.is_null())inner_knots+=contact.at("path").size();
              cached=inner_cache.emplace(key,summarize(design,std::move(contact))).first;
            }
            const auto &internal=cached->second;if(!internal.contact)continue;const auto &c=*internal.contact;
            bool tool_ok=true;for(auto oi:macro.sources)tool_ok&=solve_tool_contact_allowed(s.objects[oi],layout_detail::owners[finger],down,up);if(!tool_ok)continue;
            auto candidate=state;if(!candidate.choices.choose(constraints,index))continue;
            for(auto ti:macro.covers)candidate.missed_ticks.erase(ti);for(auto oi:macro.presses)candidate.missed_inputs.erase(oi);
            auto add=[&](ActionState v,const Realization &implementation,std::optional<std::pair<std::size_t,std::shared_ptr<const json>>> replacement=std::nullopt,std::optional<std::size_t> continuation=std::nullopt){
              const auto &contact=*implementation.contact;
              if(replacement)v.contacts[replacement->first]=replacement->second;
              // Full episode overlap and flight time are real constraints,
              // including a packet that lies later than this macro's entry.
              const json *predecessor=nullptr,*successor=nullptr;
              for(std::size_t i=0;i<v.contacts.size();++i){if(continuation&&i==*continuation)continue;const auto &old=*v.contacts[i];if(old.at("finger")!=contact.at("finger"))continue;
                if(old.at("startMs").get<double>()<contact.at("endMs").get<double>()&&old.at("endMs").get<double>()>contact.at("startMs").get<double>())return;
                if(old.at("endMs").get<double>()<=contact.at("startMs").get<double>()&&(!predecessor||old.at("endMs").get<double>()>predecessor->at("endMs").get<double>()))predecessor=&old;
                if(old.at("startMs").get<double>()>=contact.at("endMs").get<double>()&&(!successor||old.at("startMs").get<double>()<successor->at("startMs").get<double>()))successor=&old;
              }
              // A continuation can rerender an older episode. Its changed
              // entry must still connect to that episode's real predecessor;
              // checking only last[finger] misses a zero-time jump there.
              if(predecessor&&assess_air_transfer(design,{contact.at("finger"),predecessor->at("path").back().at("point"),implementation.entry.point,predecessor->at("endMs"),implementation.entry.time}).zero_time_displacement)return;
              if(successor&&assess_air_transfer(design,{contact.at("finger"),implementation.exit.point,successor->at("path").front().at("point"),implementation.exit.time,successor->at("startMs")}).zero_time_displacement)return;
              if(!reserves_downs(design,v,contact,finger))return;
              if(v.last[finger]&&!continuation)v.release_risks[*v.last[finger]]=cached_release_risk(v.contacts[*v.last[finger]]);
              if(replacement)v.release_risks[replacement->first]=cached_release_risk(v.contacts[replacement->first]);
              if(continuation)v.release_risks.erase(*continuation);
              v.release_risk=0;for(const auto &[episode,risk]:v.release_risks){(void)episode;v.release_risk+=risk;}
              if(v.last[finger]&&!continuation){const auto &old=*v.contacts[*v.last[finger]];
                auto flight=assess_air_transfer(design,{layout_detail::owners[finger],old.at("path").back().at("point"),implementation.entry.point,old.at("endMs"),implementation.entry.time});
                if(flight.zero_time_displacement)return;v.peak=std::max(v.peak,flight.speed);v.motion+=flight.projected_distance;
              }
              v.peak=std::max(v.peak,implementation.peak);v.motion+=implementation.motion;
              if(continuation){v.motion-=summarize(design,*v.contacts[*continuation]).motion;v.contacts[*continuation]=implementation.contact;v.contact_macros[*continuation]=index;v.last[finger]=*continuation;}
              else {v.last[finger]=v.contacts.size();v.contacts.push_back(implementation.contact);v.contact_macros.push_back(index);}
              v.last_action=index;v.entry_checked=false;next.push_back(std::move(v));any=true;
            };
            add(candidate,internal);
            // An entry may inherit a Finger that is already down. Compile
            // that conditional internal realization instead of inventing an
            // extra up/down at every macro boundary. The full shared native
            // replay still validates Hold activation and actual color carry.
            if(macro.kind!=MacroKind::Down&&macro.kind!=MacroKind::Handoff&&state.last[finger]){
              auto previous=*state.last[finger];const auto &old=*state.contacts[previous];const auto &old_macro=graph.macros[state.contact_macros[previous]];
              if(old.at("endMs").get<double>()>frozen_before&&c.at("endMs").get<double>()>old.at("endMs").get<double>()&&c.at("startMs").get<double>()<=old.at("endMs").get<double>()+phase){
                auto continuation_key=std::tuple{&old,index,c.at("endMs").get<double>()};auto memo=continuation_cache.find(continuation_key);
                if(memo==continuation_cache.end()){
                  if(continuation_knots>250000){continuation_cache.clear();continuation_knots=0;}
                  std::vector<std::size_t> sources;for(const auto &id:old.at("sources"))sources.push_back(source_index.at(id));sources.insert(sources.end(),macro.sources.begin(),macro.sources.end());std::sort(sources.begin(),sources.end());sources.erase(std::unique(sources.begin(),sources.end()),sources.end());
                  auto template_contact=old;template_contact["endMs"]=c.at("endMs");
                  for(auto oi:macro.sources)if(std::find(template_contact["sources"].begin(),template_contact["sources"].end(),json(s.objects[oi].id))==template_contact["sources"].end())template_contact["sources"].push_back(s.objects[oi].id);
                  Realization implementation;if(auto joined=route_macro_contact(s,template_contact,sources)){
                    if(std::isfinite(frozen_before)&&old.at("startMs").get<double>()<=frozen_before){
                      // Keep every old interpolation operand through the
                      // committed seam, including its first following knot.
                      // A black-box interior must not be rewritten when a
                      // later Macro asks its still-down Finger to continue.
                      json path=json::array();double through=-INFINITY;
                      for(const auto &k:old.at("path")){path.push_back(k);through=k.at("timeMs");if(through>frozen_before)break;}
                      for(const auto &k:joined->at("path"))if(k.at("timeMs").get<double>()>through)path.push_back(k);
                      (*joined)["path"]=std::move(path);
                    }
                    if(covers(design,macro,*joined)&&covers(design,old_macro,*joined))implementation=summarize(design,*joined);
                  }
                  // Pin the immutable cache-key input: an allocator-reused
                  // address must never retrieve another episode's geometry.
                  implementation.prefix_contact=state.contacts[previous];continuation_knots+=old.at("path").size();if(implementation.contact)continuation_knots+=implementation.contact->at("path").size();
                  memo=continuation_cache.emplace(continuation_key,std::move(implementation)).first;
                }
                if(memo->second.contact)add(candidate,memo->second,std::nullopt,previous);
              }
            }
            // Handoff is a coupled choice in global expansion. It changes
            // both actual boundary episodes before the branch is admitted.
            for(int prior_finger=0;prior_finger<2;++prior_finger)if(state.last[prior_finger]){
              auto prior_index=*state.last[prior_finger];const auto &prior_macro=graph.macros[state.contact_macros[prior_index]];const auto &prior=*state.contacts[prior_index];
              for(auto from:prior_macro.sources)for(auto to:macro.sources){auto seam=seams.find({from,to});if(seam==seams.end())continue;
              for(auto handoff_id:seam->second){const auto &handoff=graph.macros[handoff_id];if(!candidate.choices.admits(constraints,handoff.id))continue;
                if(handoff.handoff==HandoffMode::Overlap&&prior_finger==finger)continue;
                for(double clock:handoff.entry.time.choices()){
                  auto key=HandoffKey{&prior,&c,handoff.id,clock};auto memo=handoff_cache.find(key);
                  if(memo==handoff_cache.end()){
                    if(handoff_knots>250000){handoff_cache.clear();handoff_knots=0;}
                    CoupledRealization pair;pair.before_input=state.contacts[prior_index];pair.after_input=internal.contact;
                    if(auto real=realize_handoff(design,handoff,prior,c,clock,phase+quantum))if(covers(design,prior_macro,real->before)&&covers(design,macro,real->after)){pair.before=summarize(design,real->before);pair.after=summarize(design,real->after);}
                    handoff_knots+=prior.at("path").size()+c.at("path").size();if(pair.before.contact)handoff_knots+=pair.before.contact->at("path").size()+pair.after.contact->at("path").size();
                    memo=handoff_cache.emplace(key,std::move(pair)).first;
                  }
                  if(!memo->second.after.contact)continue;
                  auto choice=candidate;if(!choice.choices.choose(constraints,handoff.id))continue;
                  add(std::move(choice),memo->second.after,std::pair{prior_index,memo->second.before.contact});++handoffs;
                }
              }
              }
            }
          }
        }
      }
      if(!any){auto missing=state;if(duty->down)missing.missed_inputs.insert(duty->index);else missing.missed_ticks.insert(duty->index);next.push_back(std::move(missing));}
    }
    if(next.empty())break;
    std::stable_sort(next.begin(),next.end(),[](const auto &a,const auto &b){return rank(a)<rank(b);});
    // Inner entry solves consume the outer branch's actual native state.
    // Geometry alone cannot admit a control while its color is cooling or
    // its required Hold is inactive. This is a conditional first-duty check;
    // future overlapping actions and final Signoff still replay independently.
    next=retain_topologies(std::move(next),2*width,inner_width);
    if(!domain)try{
      RepairBudget native_work(1.);
      replay_prefix_cohort(next,0.,[&](ActionState &state,double){
        if(state.entry_checked)return;state.entry_checked=true;
        const auto &action=graph.macros[state.last_action];if(action.kind==MacroKind::Down||action.covers.empty())return;
        auto first=*std::min_element(action.covers.begin(),action.covers.end(),[&](auto a,auto b){return s.ticks[a].end<s.ticks[b].end;});
        auto plan=materialize(state,design);std::vector<const json*> contacts;for(const auto &c:plan.at("contacts"))contacts.push_back(&c);
        std::stable_sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
        ++work_usage.replayChecks;auto replay=replay_timeline_incremental(s,contacts,s.ticks[first].end,state.native_state);++prefix_calls;reused_steps+=replay.reusedSteps;
        bool hit=false;for(const auto &h:replay.report.at("judgmentHits"))hit|=h.at("judgment")==s.ticks[first].id;
        state.entry_errors+=!hit;
        json report={{"judgmentHits",replay.report.at("judgmentHits")},{"timelineAudit",replay.report}};
        for(const auto &e:arc_hand_violations(s,plan,report))if(e.at("timeMs").get<double>()<=s.ticks[first].end)++state.entry_errors;
        state.native_state=std::move(replay.checkpoint);state.native_boundary=std::make_shared<const json>(replay_state_view(state.native_state));
      });
      std::stable_sort(next.begin(),next.end(),[](const auto &a,const auto &b){return rank(a)<rank(b);});
    }catch(const RepairDeadlineReached &){exhausted=true;}
    if((step+1)%prefix_stride==0&&!exhausted){
      next=retain_topologies(std::move(next),domain?width:2*width,inner_width);
      double horizon=INFINITY;
      for(const auto &state:next){
        for(const auto &d:design.input_duties())if((!domain||domain->inputs.count(d.object))&&!state.choices.presses.count(d.object)&&!state.missed_inputs.count(d.object))horizon=std::min(horizon,s.objects[d.object].time-design.techfile().judgment_rules().at("parameters").at("bigPureMs").get<double>()-phase);
        for(std::size_t ti=0;ti<s.ticks.size();++ti)if((!domain||domain->ticks.count(ti))&&!state.choices.ticks.count(ti)&&!state.missed_ticks.count(ti))for(auto w:s.windows(s.ticks[ti]))horizon=std::min(horizon,w[0]-phase);
      }
      if(std::isfinite(horizon))try{
        RepairBudget native_work(1.);
        replay_prefix_cohort(next,horizon,[&](ActionState &state,double through){
          std::vector<const json*> contacts;for(const auto &c:state.contacts)contacts.push_back(c.get());
          std::stable_sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
          ++work_usage.replayChecks;auto replay=replay_timeline_incremental(s,contacts,through,state.native_state);
          state.native_prefix_errors=fixed_prefix_errors(replay.report,through);
          auto plan=materialize(state,design);json report={{"judgmentHits",replay.report.at("judgmentHits")},{"timelineAudit",replay.report}};
          for(const auto &event:arc_hand_violations(s,plan,report))if(event.at("timeMs").get<double>()<through)++state.native_prefix_errors;
          state.native_state=std::move(replay.checkpoint);state.native_boundary=std::make_shared<const json>(replay_state_view(state.native_state));reused_steps+=replay.reusedSteps;++prefix_calls;
        });
        std::stable_sort(next.begin(),next.end(),[](const auto &a,const auto &b){return rank(a)<rank(b);});
      }catch(const RepairDeadlineReached &){exhausted=true;}
    }
    std::size_t outer_seen=0;beam=retain_topologies(std::move(next),width,inner_width,&outer_seen);max_outer_seen=std::max(max_outer_seen,outer_seen);max_physical_seen=std::max(max_physical_seen,beam.size());
    if(settings.value("diagnosticTimings",false)&&(step+1)%32==0)std::cerr<<json{{"stage","macro-search-progress"},{"actionLayers",step+1},{"expansions",expansions},{"outerTopologies",outer_seen},{"physicalStates",beam.size()},{"innerCacheKnots",inner_knots},{"continuationCacheKnots",continuation_knots}}.dump()<<'\n';
    if(!unfinished||exhausted)break;
  }
  if(domain&&rows){
    struct Checked {PhraseAlternative row;std::tuple<std::size_t,std::size_t,bool,double> rank;};
    std::vector<Checked> checked;
    const auto limit=std::clamp(settings.value("phraseExitAlternatives",4),1,16);
    // No per-domain acceptance is issued. These are conditional transfer
    // rows, scored on real native credits; the complete composed plan still
    // goes through the Oracle, permissions, TA and absolute Signoff.
    for(auto &state:beam){
      auto plan=materialize(state,design);std::vector<const json*> contacts;
      for(const auto &c:plan.at("contacts"))contacts.push_back(&c);
      std::stable_sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
      ++work_usage.replayChecks;
      auto boundary=replay_timeline_incremental(s,contacts,domain->phrase.end,state.native_state);
      ++work_usage.replayChecks;
      auto replay=replay_timeline_incremental(s,contacts,domain->phrase.end+phase,boundary.checkpoint);
      std::set<std::string> hits,inputs;for(const auto &h:replay.report.at("judgmentHits"))hits.insert(h.at("judgment"));
      for(const auto &h:replay.report.at("physicalInputConsumptions"))inputs.insert(h.at("source"));
      std::size_t missed=0,errors=0;
      for(std::size_t ti=0;ti<s.ticks.size();++ti)if((entry&&s.ticks[ti].time<domain->phrase.end)||domain->ticks.count(ti))missed+=!hits.count(s.ticks[ti].id);
      const auto native=replay_state_view(replay.checkpoint);
      for(const auto &input:design.input_duties())if((entry&&s.objects[input.object].time<domain->phrase.end)||domain->inputs.count(input.object)){
        if(input.hold_activation)missed+=!native.contains("holdStarted")||!native.at("holdStarted").at(input.object).get<bool>();
        else missed+=!inputs.count(s.objects[input.object].id);
      }
      for(const auto &e:replay.report.at("issues")){
        bool relevant=entry&&e.at("endMs").get<double>()<domain->phrase.begin;
        for(auto ti:domain->ticks)for(const auto &id:e.at("sources"))relevant|=id==s.ticks[ti].id;
        errors+=relevant;
      }
      json report={{"judgmentHits",replay.report.at("judgmentHits")},{"timelineAudit",replay.report}};
      errors+=arc_hand_violations(s,plan,report).size()+replay.report.at("ambiguities").size();
      auto motion=review_route_motion(plan);
      errors+=motion.at("invalidRouteConditions").get<std::size_t>()+motion.at("route").at("untimedDisplacements").get<std::size_t>();
      const auto &measured_peak=motion.at("route").at("peakSpeed");
      const double peak=measured_peak.is_number()?measured_peak.get<double>():std::numeric_limits<double>::infinity();
      // Persist a canonical checkpoint at/before the musical seam, rather
      // than declaring end-of-phrase windows to be an independent timeline.
      auto continuation=std::make_shared<RegionContinuation>();continuation->state=state;
      continuation->state.native_state=std::move(boundary.checkpoint);
      continuation->owner=std::make_shared<const DesignSpec>(design);continuation->graph=phrase_graph;continuation->phrase=domain->phrase.id;
      auto view=replay_state_view(continuation->state.native_state);view["requestedSeamMs"]=domain->phrase.end;
      view["motion"]=motion;view["conditionalTransferRow"]=true;view["signoffIssued"]=false;
      view["entryHypothesis"]=entry?"actual preceding native checkpoint":"empty native entry; composition requires validation";
      if(settings.value("diagnosticTimings",false)){
        json missing=json::array();
        for(std::size_t ti=0;ti<s.ticks.size()&&missing.size()<12;++ti)if(((entry&&s.ticks[ti].time<domain->phrase.end)||domain->ticks.count(ti))&&!hits.count(s.ticks[ti].id))
          missing.push_back({{"tick",s.ticks[ti].id},{"source",s.objects[s.ticks[ti].object].id},{"nominal",s.ticks[ti].time}});
        view["diagnosticMissing"]=missing;
        view["diagnosticNativeIssues"]=replay.report.at("issues");
      }
      plan["search"]={{"method","phrase-conditioned-region-beam/1"},{"phrase",domain->phrase.id},{"candidates",expansions},{"workBudgetReached",exhausted},{"selectedMacros",state.choices.selected}};
      LayoutSeed seed{std::move(plan),state.choices.selected,report,json::array(),view};
      bool complete=!frontier(state,design,graph,constraints,domain)&&missed==0&&errors==0;
      PhraseAlternative row{std::move(seed),std::move(continuation),view,missed,errors,complete};
      checked.push_back({std::move(row),{missed,errors,!motion.at("yellowLineClear").get<bool>(),peak}});
    }
    std::stable_sort(checked.begin(),checked.end(),[](const auto &a,const auto &b){return a.rank<b.rank;});
    std::set<std::string> exits;
    for(auto &candidate:checked){auto signature=candidate.row.boundary;signature.erase("motion");
      // Native state plus the latest released pose of every Finger matters.
      // Equal coordinates alone must not merge different cooldown/Hold rows.
      json last=json::object();for(const auto &c:candidate.row.layout.physical_layout.at("contacts"))last[c.at("finger").get<std::string>()]={c.at("endMs"),c.at("path").back().at("point")};
      signature["lastReleasedPoses"]=last;
      if(!exits.insert(signature.dump()).second)continue;
      rows->push_back(std::move(candidate.row));if(rows->size()>=std::size_t(limit))break;
    }
    return rows->empty()?LayoutSeed{}:rows->front().layout;
  }
  json best;std::tuple<std::size_t,std::size_t,std::size_t,std::size_t,double> best_quality;ActionState *winner=nullptr;
  for(auto &state:beam){auto plan=materialize(state,design);auto report=oracle.assess(plan);
    std::map<std::string,std::string> actual;for(const auto &e:report.at("timelineAudit").at("physicalInputConsumptions"))actual[e.at("contact")]=e.at("source");bool rebound=false;
    for(auto &c:plan["contacts"]){json input=actual.count(c.at("id"))?json(actual.at(c.at("id"))):json(nullptr);if(input!=c.at("pressSource")){c["pressSource"]=input;rebound=true;}}
    if(rebound)report=oracle.assess(plan);
    auto policy=assess_finger_scope(s,plan,design.finger_grants(),report,oracle.responsibility(plan).at("violations"));auto ta=measure_touch_area_stability(s,plan,report);auto motion=review_route_motion(plan);
    auto quality=std::tuple{s.ticks.size()-report.at("judgmentHits").size(),report.at("issues").size()+report.at("timelineAudit").at("ambiguities").size()+std::size_t(!policy.value("accepted",false)),nominal_acceptance_only?std::size_t(0):ta.at("belowThresholdCount").get<std::size_t>(),motion.at("yellowRegionCount").get<std::size_t>(),motion.at("route").at("peakSpeed").get<double>()};
    if(best.is_null()||quality<best_quality){best_quality=quality;plan["report"]=std::move(report);plan["fingerPolicy"]=std::move(policy);best=std::move(plan);winner=&state;}
  }
  if(best.is_null()){best={{"format","execution-plan/2"},{"contacts",json::array()}};best["report"]=oracle.assess(best);}
  json edges=json::array();if(winner)for(const auto &edge:winner->choices.state_edges(graph))edges.push_back({edge.from,edge.to});
  best["search"]={{"method","macro-graph-exact-cover-beam/1"},{"searchUnit","RegionMacro"},{"selectedMacros",winner?json(winner->choices.selected):json::array()},
    {"requiresEdges",graph.requires.size()},{"excludesEdges",graph.excludes.size()},{"selectedStateDependencies",edges},{"handoffBranches",handoffs},
    {"generationCompleted",winner&&!frontier(*winner,design,graph,constraints)&&winner->missed_ticks.empty()&&winner->missed_inputs.empty()},
    {"generationBudget",{{"workBudgetReached",exhausted}}},{"candidates",expansions},{"beamWidth",width},{"sharedTimeline",true},{"independentPerMacroReplay",false},
    {"hierarchicalBeam",{{"outerMacroTopologies",width},{"innerRealizationsPerTopology",inner_width},{"physicalStateLimit",width*inner_width},{"maximumOuterTopologiesSeen",max_outer_seen},{"maximumPhysicalStatesSeen",max_physical_seen},{"cachedInnerRealizations",inner_cache.size()}}},
    {"prefixReplay",{{"calls",prefix_calls},{"reusedSteps",reused_steps},{"checkpointIncludesHoldDyeProtectionCooldown",true}}}};
  best["measurements"]=demands(s,best);
  return {best,winner?json(winner->choices.selected):json::array(),best.at("report"),best.at("report").at("issues"),{{"sharedTimeline",true},{"nativeReplayRebuilt",true}}};
}
}
LayoutSeed search_macro_graph(const DesignSpec &design,const MacroGraph &graph,const DrcOracle &oracle,PnrBudget &budget,const json &settings){
  return search_impl(design,graph,oracle,budget,settings);
}
std::vector<PhraseAlternative> search_phrase(const DesignSpec &design,
    std::shared_ptr<const PhraseActionGraph> graph,const PhraseMacro &phrase,
    std::shared_ptr<const PhraseContinuation> entry,PnrBudget &budget,const json &settings){
  if(!graph||phrase.id>=graph->actions.size())throw std::invalid_argument("Unknown phrase search domain");
  SearchDomain domain(phrase,graph->actions.at(phrase.id),design);DrcOracle oracle(design.source());
  auto previous=std::dynamic_pointer_cast<const RegionContinuation>(entry);
  if(entry&&!previous)throw std::invalid_argument("Phrase entry belongs to another inner search kernel");
  std::vector<PhraseAlternative> rows;search_impl(design,graph->graph,oracle,budget,settings,&domain,previous,graph,&rows);return rows;
}
}
