#include "arcaea/execution/eda/pnr_context.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/pnr_proposals.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/invocations.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <tuple>

namespace arcaea::schedule::eda::global_detail {
using namespace eda::layout_detail;
CongestionIndex::CongestionIndex(const DesignSpec &design,const TimelineContext &timeline,
    const std::vector<std::vector<std::size_t>> &overlaps,
    const std::map<double,std::vector<double>> &arc_starts,
    const std::vector<const judgment::ColorGroup*> &groups) {
  const auto &s=timeline.source;
  const double shoulder=margin_ms()+timeline.quantum;
  const auto add=[&](CongestionReason reason,double begin,double end){
    bands[static_cast<std::size_t>(reason)].push_back({begin-shoulder,end+shoulder});
  };
  for(auto oi:s.arc_objects){
    const auto &a=s.objects[oi];
    if(a.auxiliary)continue;
    for(auto peer:overlaps[oi]){
      if(peer>=oi)break;
      const auto &b=s.objects[peer];
      const double lo=std::max(a.time,b.time),hi=std::min(a.end,b.end);
      const auto ap=s.target(a,lo),aq=s.target(a,hi),bp=s.target(b,lo),bq=s.target(b,hi);
      const auto gap=[&](std::size_t axis){
        return std::max(std::min(ap[axis],aq[axis]),std::min(bp[axis],bq[axis]))-
          std::min(std::max(ap[axis],aq[axis]),std::max(bp[axis],bq[axis]));
      };
      // Easing is monotone per axis on the authored span. Allow extra space
      // for displaced candidates and the native low-sky region.
      if(gap(0)<=3*rx&&gap(1)<=3*ry)add(CongestionReason::proximity,lo,hi);
    }
  }
  for(const auto *group:groups){
    const auto starts=arc_starts.find(group->color);
    if(starts==arc_starts.end())continue;
    const auto next=std::upper_bound(starts->second.begin(),starts->second.end(),group->end);
    if(next!=starts->second.end()&&*next<=group->end+timeline.cooldown)
      add(CongestionReason::cooldown,group->end,*next+timeline.quantum);
  }
  for(auto oi:s.hold_objects){
    const auto &o=s.objects[oi];
    if(!o.auxiliary)add(CongestionReason::hold,o.time,o.end);
  }
  const auto &grants=design.finger_grants();
  for(auto oi:grants.eligible_extra_sources){
    const auto &o=s.objects[oi];add(CongestionReason::grant,o.time,o.end);
  }
  for(const auto &certificate:grants.certificates)
    add(CongestionReason::grant,certificate.at("startMs"),certificate.at("endMs"));
  for(const auto &binding:design.tools())
    add(CongestionReason::tool,binding.at("startMs"),binding.at("endMs"));

  for(auto &intervals:bands){
    std::sort(intervals.begin(),intervals.end());
    std::vector<Interval> merged;
    for(auto interval:intervals){
      if(merged.empty()||merged.back()[1]<interval[0])merged.push_back(interval);
      else merged.back()[1]=std::max(merged.back()[1],interval[1]);
    }
    intervals=std::move(merged);
  }
}

unsigned CongestionIndex::risks(double begin,double end) const {
  unsigned mask=0;
  for(std::size_t i=0;i<bands.size();++i){
    const auto &intervals=bands[i];
    const auto first=std::lower_bound(intervals.begin(),intervals.end(),begin,
      [](const Interval &interval,double time){return interval[1]<time;});
    if(first!=intervals.end()&&(*first)[0]<=end)mask|=1u<<i;
  }
  return mask;
}

bool required_multifinger(const json &proof) {
  return proof.at("basis")=="necessary" && proof.at("minimumDistinctFingers").get<int>()>2;
}

std::vector<Interval> coarse_windows(const Source &s,const Necessity &necessity,
    const std::map<std::string,std::size_t> &lookup,const std::vector<std::vector<std::size_t>> &peers) {
  struct Span { double begin,end; bool seed; };
  std::vector<Span> spans;
  for(const auto &p:necessity.certificates)
    spans.push_back({p.at("startMs"),p.at("endMs"),true});
  for(auto oi:necessity.eligible_extra_sources)
    spans.push_back({s.objects[oi].time,s.objects[oi].end,true});
  for(auto oi:s.hold_objects)if(!s.objects[oi].auxiliary)
    spans.push_back({s.objects[oi].time,s.objects[oi].end,false});
  auto add_group=[&](const auto &members){
    double lo=std::numeric_limits<double>::infinity(),hi=-lo;
    for(auto oi:members)if(!s.objects[oi].auxiliary){
      lo=std::min(lo,s.objects[oi].time);hi=std::max(hi,s.objects[oi].end);
    }
    if(lo<=hi)spans.push_back({lo,hi,false});
  };
  for(const auto &g:s.color_groups)add_group(g.members);
  for(const auto &lock:necessity.control_locks){
    std::vector<std::size_t> members;
    for(const auto &id:lock.at("sources"))members.push_back(lookup.at(id));
    add_group(members);
  }
  for(std::size_t i=0;i<peers.size();++i)
    for(auto j:peers[i])add_group(std::array<std::size_t,2>{i,j});
  std::sort(spans.begin(),spans.end(),[](const Span &a,const Span &b){return a.begin<b.begin;});
  std::vector<Interval> windows;
  for(std::size_t i=0;i<spans.size();){
    auto group=spans[i++];
    while(i<spans.size()&&spans[i].begin<=group.end+eps){
      group.end=std::max(group.end,spans[i].end);group.seed|=spans[i++].seed;
    }
    if(!group.seed)continue;
    Interval buffered={group.begin-500.,group.end+500.};
    if(windows.empty()||windows.back()[1]+eps<buffered[0])windows.push_back(buffered);
    else windows.back()[1]=std::max(windows.back()[1],buffered[1]);
  }
  return windows;
}

PnrContext::PnrContext(std::shared_ptr<const DesignSpec> input,
    std::shared_ptr<const PhraseActionGraph> actions,bool index_congestion)
    :design(std::move(input)),graph(std::move(actions)),timeline(design->source()),mirror(source_search_mirror(timeline.source)),
     dwell(timeline.source.objects.size()),primary_actions(timeline.source.objects.size(),std::numeric_limits<std::size_t>::max()),
     source_locks(timeline.source.objects.size(),-1),tool_fingers(timeline.source.objects.size(),-1),
     input_arcs(timeline.source.objects.size()),point_lock_arcs(timeline.source.objects.size()),
     controller_entry_distance(timeline.source.objects.size(),std::numeric_limits<double>::infinity()),
     intersecting_arcs(timeline.source.objects.size()),group_endings(timeline.source.objects.size()){
  const auto &s=timeline.source;
  const auto &macro_graph=*graph->whole_note_actions;
  std::set<std::size_t> seen_sources;
  std::vector<const RegionMacro*> mapping_order;
  for(const auto &macro:macro_graph.macros)mapping_order.push_back(&macro);
  std::map<double,std::vector<const Object*>> carrier_anchors;
  for(const auto &o:s.objects)if(o.auxiliary)carrier_anchors[o.arc.color].push_back(&o);
  std::map<const RegionMacro*,std::pair<std::size_t,std::size_t>> mapping_rank;
  for(auto macro:mapping_order)if(macro->kind==MacroKind::Dwell&&macro->dwell_point&&!macro->sources.empty()){
    std::size_t anchored=0;const double mid=(macro->entry.time.preferred+macro->exit.time.preferred)/2;
    auto found=carrier_anchors.find(s.objects[macro->sources.front()].arc.color);
    if(found!=carrier_anchors.end())for(auto o:found->second)anchored+=o->time<=mid&&o->end>=mid&&s.accepts(*o,*macro->dwell_point,mid);
    mapping_rank[macro]={macro->sources.size(),anchored};
  }
  std::stable_sort(mapping_order.begin(),mapping_order.end(),[&](auto a,auto b){
    return mapping_rank[a]>mapping_rank[b];
  });
  for(const auto *current:mapping_order){
    const auto &macro=*current;
    if(macro.kind==MacroKind::Down||macro.kind==MacroKind::Corridor){
      for(auto oi:macro.sources)if(!s.objects[oi].ticks.empty()&&seen_sources.insert(oi).second)
        mapped_order.push_back(oi);
      if(macro.sources.size()==1)primary_actions[macro.sources.front()]=macro.id;
    }
    if(macro.kind!=MacroKind::Dwell||!macro.dwell_point||macro.sources.empty())continue;
    const auto oi=macro.sources.front();
    double supported_release=macro.exit.time.earliest;
    bool hazard=false;
    if(mapping_rank[&macro].second)for(auto ai:s.arc_objects){
      const auto &peer=s.objects[ai];
      if(peer.arc.color!=s.objects[oi].arc.color&&std::abs(peer.time-macro.exit.time.preferred)<=timeline.quantum&&
         s.accepts(peer,*macro.dwell_point,macro.exit.time.preferred+timeline.quantum))hazard=true;
    }
    if(hazard&&!macro.selected_clocks.empty()){
      supported_release=-INFINITY;
      for(const auto &[tick,clock]:macro.selected_clocks){(void)tick;supported_release=std::max(supported_release,clock);}
      supported_release=std::min(macro.exit.time.preferred,supported_release+timeline.quantum);
    }
    const std::array<double,2> releases=hazard?std::array<double,2>{supported_release,macro.exit.time.preferred}:
      std::array<double,2>{macro.exit.time.preferred,macro.exit.time.earliest};
    for(double release:releases){
      if(!dwell[oi].empty()&&dwell[oi].back().macro==macro.id&&dwell[oi].back().release==release)continue;
      MappedPlacement choice(*macro.dwell_point);
      choice.dwell=true;choice.macro=macro.id;choice.release=release;
      dwell[oi].push_back(choice);
    }
  }
  if(!s.objects.empty()){
    std::vector<std::size_t> chronological_arcs;
    double begin=INFINITY,end=-INFINITY;
    for(const auto &o:s.objects){begin=std::min(begin,o.time-margin_ms());end=std::max(end,o.end+margin_ms());}
    for(auto ai:s.arc_objects)if(!s.objects[ai].auxiliary){
      chronological_arcs.push_back(ai);
      arc_starts_by_color[s.objects[ai].arc.color].push_back(s.objects[ai].time);
      for(auto w:s.compute_windows(judgment::Tick{"",ai,begin,end,0,{}})){
        arc_presence.push_back({w[0],ai,1});
        arc_presence.push_back({w[1]+2*eps,ai,-1});
      }
    }
    std::stable_sort(arc_presence.begin(),arc_presence.end(),[](const auto &a,const auto &b){
      return std::tie(a.time,a.delta,a.object)<std::tie(b.time,b.delta,b.object);
    });
    std::stable_sort(chronological_arcs.begin(),chronological_arcs.end(),[&](auto a,auto b){
      return s.objects[a].time<s.objects[b].time;
    });
    authored_arc_spans.reserve(chronological_arcs.size());
    // A start-sorted query can skip completed arcs without losing a long
    // carrier that began before the requested window.
    double latest_end=-INFINITY;
    std::vector<std::size_t> active;
    for(auto oi:chronological_arcs){
      const auto &o=s.objects[oi];
      latest_end=std::max(latest_end,o.end);
      authored_arc_spans.push_back({oi,o.time,latest_end});
      active.erase(std::remove_if(active.begin(),active.end(),[&](auto i){return s.objects[i].end<o.time;}),active.end());
      for(auto i:active)if(s.objects[i].arc.color!=o.arc.color){
        intersecting_arcs[oi].push_back(i);
        intersecting_arcs[i].push_back(oi);
      }
      active.push_back(oi);
    }
    for(auto &peers:intersecting_arcs)std::sort(peers.begin(),peers.end());
    for(auto &[color,starts]:arc_starts_by_color){(void)color;std::sort(starts.begin(),starts.end());}
    for(const auto &group:s.color_groups){
      groups_by_end.push_back(&group);
      for(auto member:group.members)group_endings[member].push_back(group.end);
    }
    std::sort(groups_by_end.begin(),groups_by_end.end(),[](auto a,auto b){return a->end<b->end;});
  }
  std::set<std::string> dual_arc_sources;
  for(const auto &row:design->tools())if(row.at("technique")=="single-hand-dual-arc")
    for(const auto &binding:row.at("bindings"))for(const auto &id:invocation_sources(binding))
      dual_arc_sources.insert(id.get<std::string>());
  for(auto oi:s.arc_objects)if(dual_arc_sources.count(s.objects[oi].id)){
    tool_fingers[oi]=finger(solve_tool_finger(s.objects[oi]));
    tool_arcs.push_back(oi);
  }
  const auto &necessity=design->finger_grants();
  const double pure=design->techfile().judgment_rules().at("parameters").at("bigPureMs");
  source_keys.reserve(s.objects.size());
  for(std::size_t oi=0;oi<s.objects.size();++oi){
    const auto &o=s.objects[oi];
    source_keys.push_back(source_search_key(o,mirror));
    source_lookup.emplace(o.id,oi);
    if(!discrete(o)&&o.kind!="hold")continue;
    for(auto ai:s.arc_objects){
      const auto &arc=s.objects[ai];
      if(arc.auxiliary)continue;
      const bool present=s.present(arc,o.time);
      const bool near_head=discrete(o)&&arc.time>=o.time-margin_ms()&&arc.time<=o.time+margin_ms();
      if(discrete(o)&&!arc.ticks.empty()&&o.time<=arc.time&&arc.time-o.time<=pure){
        const auto placements=press_points(o);
        if(std::any_of(placements.begin(),placements.end(),[&](Point p){
             return s.accepts(o,p,o.time)&&s.accepts(arc,p,arc.time);
           }))
          point_lock_arcs[oi].push_back(ai);
      }
      if(near_head||present||(discrete(o)&&s.present(arc,o.time+8)))input_arcs[oi].push_back(ai);
      if(discrete(o)&&present&&tool_fingers[ai]>=0)
        controller_entry_distance[oi]=std::min(controller_entry_distance[oi],distance(o.point,s.target(arc,o.time)));
    }
  }
  for(std::size_t i=0;i<necessity.control_locks.size();++i)
    if(necessity.control_locks[i].value("generationBinding",true))
      for(const auto &id:necessity.control_locks[i].at("sources"))source_locks[source_lookup.at(id)]=int(i);
  down_quotas.resize(s.objects.size());
  continuous_quotas.resize(s.objects.size());
  ring_windows.resize(s.objects.size());
  const double grant_padding=judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4;
  for(const auto &proof:necessity.certificates){
    if(proof.value("requiresExplicitInvocation",false)||proof.at("basis")=="optional")continue;
    const DownQuota span{proof.at("startMs").get<double>()-grant_padding,
                         proof.at("endMs").get<double>()+grant_padding,
                         proof.at("extraBeyondTwo").get<std::size_t>(),proof.at("basis")=="ergonomic"};
    for(int hand=0;hand<2;++hand)if(grant_detail::ring_grant(proof,hand?'R':'L'))
      for(const auto &id:proof.at("sources"))
        ring_windows.at(source_lookup.at(id))[hand].push_back({span.begin,span.end});
    for(const auto &id:proof.value("downSources",json::array()))
      down_quotas.at(source_lookup.at(id)).push_back(span);
    const auto &continuous=proof.at("kind")=="ergonomic-concurrent-occupancy"
        ?proof.value("holdActivationSources",json::array())
        :proof.value("continuousSources",json::array());
    for(const auto &id:continuous)
      continuous_quotas.at(source_lookup.at(id)).push_back(span);
  }
  tool_bindings.resize(s.objects.size());
  for(const auto &row:design->tools()){
    const auto index=tool_invocations.size();
    const bool hand_only=row.at("technique")==fixed_hold_arc_tool;
    tool_invocations.push_back({row.at("startMs"),row.at("endMs"),hand_only?json(nullptr):invocation_certificate(row)});
    const auto &bindings=row.at("bindings");
    for(std::size_t side=hand_only?1:0;side<bindings.size();++side)
      for(const auto &id:invocation_sources(bindings[side]))
        tool_bindings[source_lookup.at(id)].push_back({index,side,bindings[side].at("finger")});
  }
  std::map<int,int> colors;
  arc_color_slots.resize(s.objects.size(),-1);
  for(std::size_t oi=0;oi<s.objects.size();++oi)if(s.objects[oi].kind=="arc"){
    const auto slot=colors.try_emplace(int(s.objects[oi].arc.color),colors.size()).first;
    arc_color_slots[oi]=slot->second;
  }
  arc_color_count=colors.size();
  const auto &certificates=design->finger_grants().certificates;
  if(!tool_invocations.empty()||std::any_of(certificates.begin(),certificates.end(),required_multifinger)){
    for(const auto &o:s.objects)if(!o.auxiliary){topology_events.push_back(o.time);topology_events.push_back(o.end);}
    for(const auto &tick:s.ticks)for(auto window:s.windows(tick)){
      topology_events.push_back(window[0]);topology_events.push_back(window[1]);
    }
    const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
    for(const auto &group:s.color_groups){
      topology_events.push_back(group.end);topology_events.push_back(group.end+cooldown);
    }
    std::sort(topology_events.begin(),topology_events.end());
    topology_events.erase(std::unique(topology_events.begin(),topology_events.end()),topology_events.end());
  }
  if(index_congestion)congestion=CongestionIndex(*design,timeline,intersecting_arcs,arc_starts_by_color,groups_by_end);
}

std::vector<bool> PnrContext::witnessed_tools(const TimelinePrefixFacts &facts,const std::vector<TimelineContact> &contacts) const {
  if(tool_invocations.empty())return {};
  std::vector<std::array<std::set<int>,2>> controllers(tool_invocations.size());
  auto observe=[&](const TimelineArcObservation &event){
    for(const auto &binding:tool_bindings[event.object]){
      const auto &tool=tool_invocations[binding.invocation];
      if(event.time>=tool.begin&&event.time<=tool.end&&event.finger==binding.finger)
        controllers[binding.invocation][binding.side].insert(event.contact);
    }
  };
  for(const auto &event:facts.arc_acquisitions)observe(event);
  for(const auto &event:facts.arc_judgments)observe(event);
  std::vector<bool> witnessed(tool_invocations.size());
  for(std::size_t i=0;i<tool_invocations.size();++i){
    const auto &tool=tool_invocations[i];
    for(auto a:controllers[i][0])for(auto b:controllers[i][1]){
      const auto &left=contacts[a],&right=contacts[b];
      if(left.id!=right.id&&std::max({tool.begin,left.start,right.start})<std::min({tool.end,left.end,right.end}))
        witnessed[i]=true;
    }
  }
  return witnessed;
}

json PnrContext::witnessed_certificates(const std::vector<bool> &witnessed) const {
  json certificates=json::array();
  for(std::size_t i=0;i<witnessed.size();++i)
    if(witnessed[i]&&!tool_invocations[i].certificate.is_null())certificates.push_back(tool_invocations[i].certificate);
  return certificates;
}

bool PnrContext::tool_exempts(const TimelineArcObservation &event,const std::vector<bool> &witnessed) const {
  for(const auto &binding:tool_bindings[event.object]){
    const auto &tool=tool_invocations[binding.invocation];
    if(event.time<tool.begin||event.time>tool.end)continue;
    if(tool.certificate.is_null()||(witnessed[binding.invocation]&&event.finger==binding.finger))return true;
  }
  return false;
}

}
