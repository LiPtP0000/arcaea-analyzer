#include "arcaea/execution/eda/global_pnr.hpp"
#include "action_synthesis_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/region_macros.hpp"
#include <stdexcept>
#include <set>
void action_synthesis_regressions(){
  using namespace arcaea;using namespace schedule::eda;
  auto require=[](bool x,const char *m){if(!x)throw std::runtime_error(m);};
  std::string text="AudioOffset:0\n-\ntiming(0,150,4);(0,1);hold(100,1100,2);";
  for(int i=0;i<24;++i)text+="arc("+std::to_string(1200+i*50)+","+std::to_string(1250+i*50)+",.3,.7,s,1,1,0,none,false);";
  judgment::Source source(parse_aff(text));auto design=elaborate(source);auto graph=synthesize_macros(design);
  std::set<std::size_t> covered;bool serial=false,early_up=false;
  for(const auto &macro:graph.macros){for(auto ti:macro.covers)covered.insert(ti);
    if(macro.kind==MacroKind::Dwell&&macro.sources.size()==24){serial=true;
      for(auto tick:macro.covers)require(macro_supports(design,macro,tick,macro.selected_clocks.at(tick),*macro.dwell_point),"Dwell lost a native Tick's actual box/window");}
    early_up|=macro.exit.time.adjustable&&macro.exit.time.earliest<macro.exit.time.preferred;
  }
  require(covered.size()==source.ticks.size()&&serial,"Serial fragments require a genuine central Dwell alternative without deleting obligations");
  require(early_up,"Macro exit must retain an active-release search variable");
  auto transfer=assess_air_transfer(design,{"L.index",{0,0},{1,0},0,0});
  require(transfer.zero_time_displacement,"Air transfer cannot hide zero-time displacement");
  transfer=assess_air_transfer(design,{"L.index",{0,0},{1,0},0,1000});
  require(!transfer.zero_time_displacement&&transfer.speed>0,"Air transfer must account for physical speed and time");
  judgment::Source noinput(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);timinggroup(noinput){arc(0,1000,.5,.5,s,1,1,0,none,false);};"));
  auto hidden=synthesize_macros(elaborate(noinput));require(hidden.macros.empty(),"NoInput geometry created a new input obligation");
}

void pnr_regressions(){
 using namespace arcaea;using namespace schedule::eda;
 auto require=[](bool x,const char *m){if(!x)throw std::runtime_error(m);};
 judgment::Source s(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,500,.5,.5,s,1,1,0,none,false);arc(500,1000,.5,.5,s,1,1,0,none,false);"));auto design=elaborate(s);auto graph=synthesize_macros(design);
 DrcOracle oracle(design.source());PnrBudget zero;zero.maximum_states=0;
 auto unresolved=global_pnr_strategy().place_and_route(design,graph,oracle,zero);
 require(zero.states==0&&!unresolved.violations.empty(),"A zero PnR budget fabricated a complete physical layout");
 json before={{"id","before"},{"finger","L.index"},{"startMs",0},{"endMs",600},{"path",json::array({{{"timeMs",0},{"point",{.5,5.5/8.5}}},{{"timeMs",600},{"point",{.5,5.5/8.5}}}})}};
 auto after=before;after["id"]="after";after["finger"]="R.index";after["startMs"]=400;after["endMs"]=1000;after["path"][0]["timeMs"]=400;after["path"][1]["timeMs"]=1000;
 bool overlap=false,gap=false;
 for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Handoff){auto realized=realize_handoff(design,macro,before,after,500);require(bool(realized),"A native connected Arc boundary lost its Handoff mode");
  if(macro.handoff==HandoffMode::Overlap){overlap=true;require(realized->after["startMs"]<realized->before["endMs"],"Overlap Handoff did not lower the new Finger first");}
  else {gap=true;require(realized->before["endMs"]<realized->after["startMs"],"Gap Handoff did not lift the old Finger first");}
 }
 require(overlap&&gap,"Both Handoff modes must reach physical search candidates");
}
