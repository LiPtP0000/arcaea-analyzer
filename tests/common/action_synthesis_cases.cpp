#include "arcaea/execution/eda/global_pnr.hpp"
#include "action_synthesis_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/region_macros.hpp"
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/work_budget.hpp"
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
  MacroSelection selected;std::size_t activation=graph.macros.size(),control=activation;
  for(const auto &m:graph.macros)if(m.sources==std::vector<std::size_t>{1}){
    if(m.kind==MacroKind::Down)activation=m.id;
    if(m.kind==MacroKind::Corridor)control=m.id;
  }
  require(activation<graph.macros.size()&&control<graph.macros.size(),"Hold activation/control mapping missing");
  require(!selected.choose(graph,control),"Macro search ignored a required physical Hold activation");
  require(selected.choose(graph,activation)&&selected.choose(graph,control),"A satisfied action prerequisite did not admit its control macro");
  for(const auto &m:graph.macros)if(m.kind==MacroKind::Dwell&&std::find(m.covers.begin(),m.covers.end(),graph.macros[control].covers.front())!=m.covers.end())require(!selected.choose(graph,m.id),"Macro exact cover ignored an exclusion/shared Tick");
  auto transfer=assess_air_transfer(design,{"L.index",{0,0},{1,0},0,0});
  require(transfer.zero_time_displacement,"Air transfer cannot hide zero-time displacement");
  transfer=assess_air_transfer(design,{"L.index",{0,0},{1,0},0,1000});
  require(!transfer.zero_time_displacement&&transfer.speed>0,"Air transfer must account for physical speed and time");
  judgment::Source noinput(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);timinggroup(noinput){arc(0,1000,.5,.5,s,1,1,0,none,false);};"));
  auto hidden=synthesize_macros(elaborate(noinput));require(hidden.macros.empty(),"NoInput geometry created a new input obligation");
}

void phrase_macro_regressions(){
 using namespace arcaea;using namespace schedule::eda;
 auto require=[](bool x,const char *m){if(!x)throw std::runtime_error(m);};
 judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,120,4);(0,1);(1000,2);arc(500,1500,.2,.3,s,1,1,0,none,false);(4000,4);(5000,3);arc(4500,5500,.8,.7,s,1,1,1,none,false);(6000,5);"));
 auto design=elaborate(source);PhrasePartitionOptions options;options.maximum_bars=4;
 auto partition=partition_phrases(design,options);std::set<std::size_t> owned,ticks;bool mirror=false;
 for(const auto &m:partition.macros){
  require(m.bars>=2&&m.bars%2==0,"Phrase Macro length must be a multiple of two bars");
  for(auto i:m.notes)require(owned.insert(i).second,"One AFF Note was assigned to two musical Macros");
  for(auto i:m.ticks)require(ticks.insert(i).second,"One native Tick was assigned to two execution domains");
  if(m.mirror_of){mirror=true;const auto &original=partition.macros[*m.mirror_of];
   require(m.mirror_notes.size()==m.notes.size()&&m.notes.size()==original.notes.size(),"Mirror copy included keys from another section");
   for(auto [a,b]:m.mirror_notes){require(std::find(original.notes.begin(),original.notes.end(),a)!=original.notes.end()&&std::find(m.notes.begin(),m.notes.end(),b)!=m.notes.end(),"AFF mirror map escaped its two exact Note footprints");}
  }
 }
 require(mirror,"Musical partition failed to preserve the complete two-bar mirror association beside an unrelated key");
 require(owned.size()==source.objects.size()&&ticks.size()==source.ticks.size(),"Musical partition lost real AFF Notes or native obligations");
 judgment::Source crossing(parse_aff("AudioOffset:0\n-\ntiming(0,120,4);hold(100,10000,2);(2000,1);(4000,1);(6000,1);(8000,1);(10000,1);"));
 auto carried=partition_phrases(elaborate(crossing),options);std::size_t owners=0,references=0;
 for(const auto &m:carried.macros){owners+=std::count(m.notes.begin(),m.notes.end(),0);references+=std::count(m.incoming_carry.begin(),m.incoming_carry.end(),0);}
 require(owners==1&&references>0,"A crossing Hold must retain one Note owner and explicit boundary-state references");
 {
  schedule::WorkOperation independent;
  judgment::Source taps(parse_aff("AudioOffset:0\n-\ntiming(0,120,4);(0,1);(1000,2);(4000,4);(5000,3);"));
  auto input=elaborate(taps);PhrasePartitionOptions two;two.target_bars=2;two.maximum_bars=2;
  auto pieces=partition_phrases(input,two);auto actions=project_phrase_actions(pieces,synthesize_macros(input));
  require(pieces.macros.size()==2,"Two two-bar musical domains were not retained");
  PnrBudget first;first.maximum_states=10000;
  auto rows=search_phrase(input,actions,pieces.macros.front(),{},first,{{"beamWidth",12}});
  require(rows.size()>1&&rows.front().complete,"The inner beam must return multiple native boundary alternatives");
  require(rows.front().layout.physical_layout.at("contacts").size()==2,"A phrase interior solved Notes owned by its neighbor");
  auto mirrored=mirror_phrase_candidate(pieces,pieces.macros.back(),rows.front().layout.physical_layout);
  require(mirrored.has_value(),"A complete closed AFF mirror lost its directly copied physical candidate");
  auto mirrored_composition=rows.front().layout.physical_layout;
  for(const auto &c:mirrored->at("contacts"))mirrored_composition["contacts"].push_back(c);
  auto mirrored_report=DrcOracle(input.source()).assess(mirrored_composition);
  require(mirrored_report.at("coverage")==1.&&mirrored_report.at("issues").empty(),"Copied mirrored hand sequence failed fresh native composition");
  // The receiver has its own mutable Source caches; an immutable native
  // boundary is explicitly rebound, never shared by borrowed cache address.
  auto worker=elaborate(taps);PnrBudget second;second.maximum_states=10000;
  auto composed=search_phrase(worker,actions,pieces.macros.back(),rows.front().continuation,second,{{"beamWidth",12}});
  require(!composed.empty()&&composed.front().complete,"Boundary-conditioned receiver lost the prior physical inputs");
  DrcOracle fresh(worker.source());auto report=fresh.assess(composed.front().layout.physical_layout);
  require(report.at("coverage")==1.&&report.at("issues").empty(),"Two composed phrase interiors failed a fresh complete native replay");
  std::vector<PhraseJob> jobs{{pieces.macros.front(),{},{}},{pieces.macros.back(),{},{}}};
  auto run_batch=[&](int threads){schedule::WorkOperation isolated;PnrBudget work;work.maximum_states=20000;
    return search_phrase_jobs(input,actions,jobs,work,{{"beamWidth",12},{"phraseThreads",threads}});
  };
  auto serial=run_batch(1),parallel=run_batch(2);
  require(parallel.execution.at("threads")==2&&parallel.execution.at("maximumConcurrentJobs").get<int>()<=2,"Phrase work exceeded the shared thread limit");
  require(parallel.results.size()==serial.results.size(),"Parallel phrase solve lost a job");
  for(std::size_t i=0;i<serial.results.size();++i){
    require(!serial.results[i].empty()&&serial.results[i].size()==parallel.results[i].size(),"Parallel inner solve changed its boundary alternatives");
    for(std::size_t j=0;j<serial.results[i].size();++j){
      auto a=serial.results[i][j].layout.physical_layout,b=parallel.results[i][j].layout.physical_layout;
      // Search diagnostics include measured joint-planning durations. Compare
      // the physical output and actual native boundary, independent of timing.
      a.erase("search");b.erase("search");
      require(a==b&&serial.results[i][j].boundary==parallel.results[i][j].boundary&&
        serial.results[i][j].complete==parallel.results[i][j].complete,"Serial and parallel native transfer rows differ");
    }
  }
  schedule::WorkOperation topdown_work;PnrBudget hierarchy;hierarchy.maximum_states=20000;
  auto full=search_phrase_layout(input,pieces,actions,hierarchy,{{"phraseThreads",2}});
  require(full.drc_assessment.at("coverage")==1.&&full.drc_assessment.at("issues").empty(),"Top-down phrase planning lost real physical downs");
  require(full.physical_layout.at("search").at("searchUnit")=="PhraseMacro","Musical Macro did not become the outer search unit");
  const auto &hierarchy_search=full.physical_layout.at("search");
  require(hierarchy_search.at("parallelInteriorPrecomputation").at("directMirrorInteriors").get<int>()>0,
    "The AFF mirror target was re-solved instead of deriving its physical hand sequence");
  require(hierarchy_search.at("phraseStages").back().contains("mirroredFromPhrase"),
    "The receiving Macro discarded the validated mirrored interior");
 }
 {
  schedule::WorkOperation independent;
  judgment::Source hold(parse_aff("AudioOffset:0\n-\ntiming(0,120,4);hold(100,7500,2);"));
  auto input=elaborate(hold);PhrasePartitionOptions two;two.target_bars=2;two.maximum_bars=2;
  auto pieces=partition_phrases(input,two);auto actions=project_phrase_actions(pieces,synthesize_macros(input));
  PnrBudget work;work.maximum_states=20000;
  auto result=search_phrase_layout(input,pieces,actions,work,{{"phraseThreads",2}});
  require(result.drc_assessment.at("coverage")==1.&&result.drc_assessment.at("issues").empty(),"A Hold crossing the musical seam lost activation/native credits");
  auto fresh=DrcOracle(input.source()).assess(result.physical_layout);
  require(fresh.at("judgmentHits")==result.drc_assessment.at("judgmentHits"),"Conditional Hold carry was not preserved by a fresh full-clock replay");
 }
 {
  schedule::WorkOperation independent;
  judgment::Source taps(parse_aff("AudioOffset:0\n-\ntiming(0,120,4);(0,1);(0,4);(1000,2);(4000,1);(4000,4);"));
  auto input=elaborate(taps);PhrasePartitionOptions two;two.target_bars=2;two.maximum_bars=2;
  auto pieces=partition_phrases(input,two);auto actions=project_phrase_actions(pieces,synthesize_macros(input));
  PnrBudget work;work.maximum_states=30000;auto result=search_phrase_layout(input,pieces,actions,work,{{"phraseThreads",2}});
  require(result.drc_assessment.at("coverage")==1.&&result.drc_assessment.at("issues").empty(),"A Finger released before the musical seam became permanently unavailable to the next down packet");
 }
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
 {
  schedule::WorkOperation independent;
  PnrBudget work;work.maximum_states=12000;
  auto placed=search_macro_graph(design,graph,oracle,work,{{"beamWidth",12}});
  require(placed.physical_layout.at("search").at("searchUnit")=="RegionMacro","Global expansion did not select macro actions");
  require(placed.drc_assessment.at("coverage")==1.&&placed.drc_assessment.at("issues").empty(),"Composed macro layout lost native judgment/physical validity");
  MacroSelection composition;std::set<std::size_t> pending;
  for(const auto &id:placed.selected_macro_choices)pending.insert(id.get<std::size_t>());
  while(!pending.empty()){bool advanced=false;for(auto it=pending.begin();it!=pending.end();){if(composition.choose(graph,*it)){it=pending.erase(it);advanced=true;}else ++it;}require(advanced,"Global result violated macro requires/excludes");}
  require(composition.ticks.size()==s.ticks.size(),"Global result did not exactly cover native macro obligations");
 }
 {
  schedule::WorkOperation independent;
  judgment::Source taps(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(500,4);(1000,1);(1500,4);"));
  auto input=elaborate(taps);auto actions=synthesize_macros(input);DrcOracle ruler(input.source());PnrBudget work;work.maximum_states=20000;
  auto placed=search_macro_graph(input,actions,ruler,work,{{"beamWidth",12},{"macroRealizationsPerTopology",2}});
  const auto &beam=placed.physical_layout.at("search").at("hierarchicalBeam");
  require(beam.at("maximumOuterTopologiesSeen")==12,"Internal clock variants compressed the twelve outer macro topology slots");
  require(beam.at("maximumPhysicalStatesSeen").get<int>()>12&&beam.at("maximumPhysicalStatesSeen").get<int>()<=24,"Inner realization bundles must have a separate bounded allowance");
  require(placed.drc_assessment.at("coverage")==1.&&placed.drc_assessment.at("issues").empty(),"Hierarchical macro beam lost the four real physical downs");
 }
 {
  schedule::WorkOperation independent;
  judgment::Source arc(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.5,.5,s,1,1,0,none,false);"));
  auto input=elaborate(arc);MacroGraph actions;actions.design=std::make_shared<const DesignSpec>(input);
  RegionMacro m;m.id=0;m.kind=MacroKind::Dwell;m.sources={0};m.covers=input.source().objects[0].ticks;m.dwell_point=judgment::Point{.5,5.5/8.5};
  double up=input.source().windows(input.source().ticks[m.covers.back()]).front()[0];m.entry.time={0,0,0,false};m.exit.time={up,up,up,false};actions.macros.push_back(m);
  DrcOracle ruler(input.source());PnrBudget work;work.maximum_states=200;
  auto placed=search_macro_graph(input,actions,ruler,work);
  require(!placed.physical_layout.at("search").at("generationCompleted").get<bool>(),"A release at the last Tick window's opening fabricated complete macro coverage");
 }
}
