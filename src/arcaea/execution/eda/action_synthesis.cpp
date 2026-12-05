#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/region_macros.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace arcaea::schedule::eda {
namespace {
RegionMacro make_macro(const DesignSpec &design,MacroKind kind,const std::vector<std::size_t> &objects){
  RegionMacro macro;macro.kind=kind;macro.sources=objects;
  const auto &s=design.source();double begin=INFINITY,end=-INFINITY,first=INFINITY,last=-INFINITY,deadline=-INFINITY;
  for(auto oi:objects){const auto &o=s.objects.at(oi);begin=std::min(begin,o.time);end=std::max(end,o.end);
    for(auto ti:o.ticks){const auto &tick=s.ticks[ti];
      macro.covers.push_back(ti);macro.keep_in.push_back({ti,s.windows(tick)});
      first=std::min(first,tick.time);last=std::max(last,tick.time);deadline=std::max(deadline,tick.end);
    }
    if(o.kind=="arc")macro.required_hands[oi]=required_arc_hand(int(o.arc.color));
    for(const auto &proof:design.finger_grants().certificates){
      const auto ids=proof.value("sources",json::array());
      if(std::find(ids.begin(),ids.end(),o.id)!=ids.end())macro.grant_refs.push_back(proof.at("id"));
    }
  }
  if(!std::isfinite(first)){first=begin;last=end;deadline=end;}
  macro.entry={{std::min(begin,first),std::max(begin,first),begin,true},true,false};
  // Last nominal judgment is a lower SEARCH bound, never a mandatory up.
  // Replay decides whether an earlier release actually retains all ticks.
  macro.exit={{std::min(last,end),std::max(deadline,end),end,true},false,true};
  return macro;
}
void add_dwell_candidates(MacroGraph &graph,const std::vector<std::size_t> &objects){
  if(objects.empty())return;
  const auto &s=graph.design->source();
  auto macro=make_macro(*graph.design,MacroKind::Dwell,objects);
  if(macro.covers.empty())return;
  std::vector<judgment::Point> points{{.5,3.25/8.5},{.5,5.5/8.5},{.5,1./8.5},{.25,5.5/8.5},{.75,5.5/8.5}};
  for(auto oi:objects){const auto &o=s.objects[oi];
    for(double t:{o.time,(o.time+o.end)/2,o.end}){
      auto p=s.target(o,t);if(std::find(points.begin(),points.end(),p)==points.end())points.push_back(p);
      if(points.size()>=32)break;
    }if(points.size()>=32)break;
  }
  for(auto point:points){auto candidate=macro;bool valid=true;
    for(auto tick:macro.covers){auto clock=geometric_support_clock(s,tick,point);if(!clock){valid=false;break;}candidate.selected_clocks[tick]=*clock;}
    if(valid){candidate.dwell_point=point;candidate.id=graph.macros.size();graph.macros.push_back(std::move(candidate));}
  }
}
void add_serial_dwells(MacroGraph &graph,std::vector<std::size_t> objects){
 const auto &s=graph.design->source();std::stable_sort(objects.begin(),objects.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
 std::vector<judgment::Point> points{{.5,3.25/8.5},{.5,5.5/8.5},{.5,1./8.5},{.25,5.5/8.5},{.75,5.5/8.5},{.25,3.25/8.5},{.75,3.25/8.5}};
 for(std::size_t sample=0;sample<std::min<std::size_t>(objects.size(),8);++sample){const auto &o=s.objects[objects[sample*objects.size()/std::min<std::size_t>(objects.size(),8)]];auto point=s.target(o,(o.time+o.end)/2);if(std::find(points.begin(),points.end(),point)==points.end())points.push_back(point);}
 for(auto point:points){std::vector<std::size_t> run;std::map<std::size_t,double> clocks;
  auto emit=[&]{if(run.size()>1){auto macro=make_macro(*graph.design,MacroKind::Dwell,run);macro.id=graph.macros.size();macro.dwell_point=point;macro.selected_clocks=clocks;graph.macros.push_back(std::move(macro));}run.clear();clocks.clear();};
  for(auto oi:objects){bool valid=true;std::map<std::size_t,double> local;for(auto ti:s.objects[oi].ticks){auto t=geometric_support_clock(s,ti,point);if(!t){valid=false;break;}local[ti]=*t;}
   if(valid){run.push_back(oi);clocks.insert(local.begin(),local.end());}else emit();
  }emit();
 }
}

}
MacroGraph synthesize_macros(const DesignSpec &input){
  MacroGraph graph;graph.design=std::make_shared<const DesignSpec>(input);const auto &s=input.source();
  std::map<std::pair<int,int>,std::vector<std::size_t>> serial;
  for(const auto &duty:input.input_duties()){
    auto macro=make_macro(input,MacroKind::Down,{duty.object});macro.presses={duty.object};
    if(duty.discrete_down&&!duty.ticks.empty()){
      const double nominal=s.ticks[duty.ticks.front()].time;
      const double pure=input.techfile().judgment_rules().at("parameters").at("bigPureMs");
      macro.entry.time={nominal-pure,nominal+pure,nominal,true};
    }
    if(duty.hold_activation){
      const auto &o=s.objects[duty.object];
      macro.entry.time={o.time,std::min(o.end,s.ticks[o.ticks.front()].end),o.time,true};
      macro.covers.clear();macro.keep_in.clear();
    }
    macro.id=graph.macros.size();graph.macros.push_back(std::move(macro));
  }
  for(std::size_t i=0;i<s.objects.size();++i){const auto &o=s.objects[i];
    if((o.kind!="arc"&&o.kind!="hold")||o.auxiliary||o.ticks.empty())continue;
    auto macro=make_macro(input,MacroKind::Corridor,{i});macro.id=graph.macros.size();graph.macros.push_back(std::move(macro));
    add_dwell_candidates(graph,{i});
    if(o.kind=="arc")serial[{o.group,int(o.arc.color)}].push_back(i);
    for(auto predecessor:o.predecessors)if(s.objects[predecessor].kind==o.kind){
      for(auto mode:{HandoffMode::Overlap,HandoffMode::Gap}){
        auto handoff=make_macro(input,MacroKind::Handoff,{predecessor,i});handoff.handoff=mode;
        handoff.entry.time={std::min(s.objects[predecessor].end,o.time),std::max(s.objects[predecessor].end,o.time),o.time,true};
        handoff.id=graph.macros.size();graph.macros.push_back(std::move(handoff));
      }
    }
  }
  for(const auto &[key,objects]:serial)if(objects.size()>1)add_serial_dwells(graph,objects);
  // Alternatives covering the same native Tick are exclusive choices; their
  // existence neither removes that Tick nor proves an additional Finger grant.
  std::map<std::size_t,std::vector<std::size_t>> by_tick;
  std::map<std::size_t,std::size_t> down;
  for(const auto &macro:graph.macros){
    if(macro.kind==MacroKind::Down)for(auto oi:macro.presses)down[oi]=macro.id;
    if(macro.kind!=MacroKind::Handoff)for(auto tick:macro.covers)by_tick[tick].push_back(macro.id);
  }
  std::set<std::pair<std::size_t,std::size_t>> exclusions,dependencies;
  for(const auto &[tick,choices]:by_tick){(void)tick;for(std::size_t i=0;i<choices.size();++i)for(std::size_t j=i+1;j<choices.size();++j)exclusions.emplace(choices[i],choices[j]);}
  for(auto [a,b]:exclusions)graph.excludes.push_back({a,b,false});
  for(const auto &macro:graph.macros)if(macro.kind!=MacroKind::Down)for(auto oi:macro.sources){
    if(s.objects[oi].kind=="hold"&&down.count(oi))graph.requires.push_back({down[oi],macro.id,true});
    for(auto prior:s.objects[oi].predecessors)for(const auto &other:graph.macros)if(other.id!=macro.id&&std::find(other.sources.begin(),other.sources.end(),prior)!=other.sources.end())dependencies.emplace(other.id,macro.id);
  }
  for(auto [a,b]:dependencies)graph.state_dependencies.push_back({a,b,true});
  return graph;
}
}

namespace arcaea::schedule::eda {
std::optional<HandoffRealization> realize_handoff(const DesignSpec &design,const RegionMacro &macro,const json &before,const json &after,double clock,double separation_ms){
 if(macro.kind!=MacroKind::Handoff||clock<macro.entry.time.earliest||clock>macro.entry.time.latest)return {};
 const double q=separation_ms>0?separation_ms:design.techfile().judgment_rules().at("dye").at("replayStepMs").get<double>();
 const bool overlap=macro.handoff==HandoffMode::Overlap;
 if(overlap&&before.at("finger")==after.at("finger"))return {};
 double up=clock+(overlap?q:-q),down=clock+(overlap?-q:q);
 if(up<=before.at("startMs").get<double>()||down>=after.at("endMs").get<double>())return {};
 auto a=before,b=after;auto last=layout_detail::path_at(a,up),first=layout_detail::path_at(b,down);
 auto &ap=a["path"];while(!ap.empty()&&ap.back().at("timeMs").get<double>()>=up)ap.erase(ap.size()-1);ap.push_back({{"timeMs",up},{"point",last}});a["endMs"]=up;
 auto &bp=b["path"];while(!bp.empty()&&bp.front().at("timeMs").get<double>()<=down)bp.erase(bp.begin());bp.insert(bp.begin(),json{{"timeMs",down},{"point",first}});b["startMs"]=down;
 std::optional<AirTransfer> air;
 if(!overlap&&a.at("finger")==b.at("finger")){air=AirTransfer{a.at("finger"),last,first,up,down};if(assess_air_transfer(design,*air).zero_time_displacement)return {};}
 return HandoffRealization{a,b,macro.handoff,air};
}
}
