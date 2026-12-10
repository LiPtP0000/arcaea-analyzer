#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/eco_pnr_detail.hpp"
#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/robustness.hpp"
#include "eco_closure_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/eco_closure.hpp"
#include <stdexcept>
void eco_closure_regressions(bool components_only){
 using namespace arcaea;using namespace schedule::eda;
 auto require=[](bool ok,const char *why){if(!ok)throw std::runtime_error(why);};
 judgment::Source s(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(1000,4);"));auto design=elaborate(s);
 auto contact=[](const char *id,const char *finger,double down,double x){return json{{"id",id},{"finger",finger},{"sources",json::array()},{"pressSource",nullptr},{"startMs",down},{"endMs",down+10},{"path",json::array({{{"timeMs",down},{"point",{x,0}}},{{"timeMs",down+10},{"point",{x,0}}}})}};};
 json plan={{"format","execution-plan/2"},{"contacts",json::array({contact("left","L.index",0,s.target(s.objects[0],0)[0]),contact("right","R.index",1000,s.target(s.objects[1],1000)[0])})}};
 {
  judgment::Source arc_source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(100,200,0.4,0.4,s,1,1,0,none,false);"));
  json empty={{"format","execution-plan/2"},{"contacts",json::array()}};
  empty["report"]=DrcOracle(arc_source).assess(empty);
  const auto &arc=arc_source.objects.at(arc_source.arc_objects.at(0));
  require(eco_pnr_detail::visit_open_arc_window(arc_source,arc,empty,100.,200.,[&](json candidate){
   return signoff(arc_source,candidate).value("passed",false);
  }),"An open Arc window must admit an actual base-finger visit in both views");
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(0,1200,1);"));
  const auto &hold=source.objects.at(source.hold_objects.at(0));
  auto carrier=contact("hold","L.index",hold.time,hold.point[0]);
  const double cut=(hold.time+hold.end)/2.;
  carrier["endMs"]=cut;
  carrier["path"].back()["timeMs"]=cut;
  json seed={{"format","execution-plan/2"},{"contacts",{carrier}}};
  seed["report"]=DrcOracle(source).assess(seed);
  require(seed.at("report").at("coverage")<1.,"Truncated Hold fixture must lose a native tick");
  require(eco_pnr_detail::extend_witnessed_hold(source,hold,seed,hold.time,hold.end,[&](json candidate){
   return signoff(source,candidate).value("passed",false);
  }),"An uninterrupted witnessed Hold tail must reach dual Signoff");
  seed["contacts"].push_back(contact("next-duty","L.index",cut,hold.point[0]));
  require(!eco_pnr_detail::extend_witnessed_hold(source,hold,seed,hold.time,hold.end,[](json){return true;}),
    "A Hold extension must respect the next physical occupation");
 }
 std::vector<EcoWindow> write{{"left","L.index",0,10},{"right","R.index",1000,1010}};
 auto cone=derive_eco_cone(design,plan,write);
 require(cone.components.size()==2,"Independent opposite-hand input duties must remain separate");
 const auto full=cone.describe(),compact=cone.describe(false);
 require(compact.at("readWindowCount")==full.at("read").size()&&!compact.contains("read")&&
   compact.at("write")==full.at("write")&&compact.at("components")==full.at("components")&&
   compact.at("entry").at("timeMs")==full.at("entry").at("timeMs")&&
   !compact.at("entry").contains("native")&&!compact.at("exit").contains("native"),
   "Compact cone audit must retain write authority without duplicating whole-chart read context");
 auto wider=derive_eco_cone(design,plan,write,10000);
 require(cone.describe()["write"]==wider.describe()["write"],"Preparation grew write permissions");
 auto proposed=plan;for(auto &k:proposed["contacts"][0]["path"])k["point"][0]=s.target(s.objects[0],0)[0]+.02;
 for(auto &k:proposed["contacts"][1]["path"])k["point"][0]=2.;
 auto committed=commit_eco_components(design,plan,proposed,cone);
 if(committed.committed!=1)throw std::runtime_error(cone.describe().dump()+committed.components.dump());
 require(committed.committed==1&&committed.layout["contacts"][0]==proposed["contacts"][0]&&committed.layout["contacts"][1]==plan["contacts"][1],"A rejected independent component discarded an admitted repair");
 auto unknown=derive_eco_cone(design,plan,{{"unknown","R.thumb",0,100}});
 require(unknown.status==ConeStatus::NeedsWiderCone,"Unknown extra Finger gained write permission");
 require(derive_eco_cone(design,plan,{}).status==ConeStatus::Unsupported,"Empty authorization accepted");
 {
  const auto issue=[](const char *rule,const char *source,const char *contact,double time){
   return json{{"rule",rule},{"sources",{source,contact}},{"startMs",time},{"endMs",time}};
  };
  const auto report=[](json issues){
   return json{{"issues",std::move(issues)},{"timelineAudit",{{"ambiguities",json::array()}}}};
  };
  const auto before=report(json::array({issue("E007","target","a",100),issue("E007","suffix","b",200)}));
  const auto rebound=report(json::array({issue("E007","suffix","c",201)}));
  require(eco_detail::zipper_dye_progress(before,rebound,75,125),
          "A cleared dye window can rebind an existing suffix Source");
  require(eco_detail::zipper_dye_progress(before,
          report(json::array({issue("E007","unrelated","c",201)})),75,125),
          "A cleared window with a later and smaller dye suffix is monotone");
  require(!eco_detail::zipper_dye_progress(before,
          report(json::array({issue("E007","unrelated","c",60)})),75,125),
          "A smaller dye suffix cannot introduce a frozen-prefix defect");
  require(!eco_detail::zipper_dye_progress(before,
          report(json::array({issue("E003","suffix","c",201)})),75,125),
          "A cleared dye window cannot trade for a new physical violation");
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(100,1);(145,4);"));
  auto first=contact("first","L.index",100,source.target(source.objects[0],100)[0]);
  auto second=contact("second","L.index",145,source.target(source.objects[1],145)[0]);
  for(auto *episode:{&first,&second}){
   const double up=episode->at("startMs").get<double>()+1.;
   (*episode)["endMs"]=up;
   (*episode)["path"].back()["timeMs"]=up;
  }
  first["pressSource"]=source.objects[0].id;
  second["pressSource"]=source.objects[1].id;
  json seed={{"format","execution-plan/2"},{"contacts",json::array({first,second})}};
  const auto baseline=signoff(source,seed);
  require(baseline.at("complete")&&baseline.at("scenarios").front().at("native").at("issues").empty()&&
    !baseline.at("scenarios").front().at("motion").at("yellowLineClear").get<bool>(),
    "The replacement fixture must start with legal input and a yellow transfer");
  const auto disabled=macro_replace_layout(source,seed,{{"maximumMacroReplacements",0}});
  require(disabled.at("contacts")==seed.at("contacts"),"A zero macro allowance changed contacts");
  const auto fixed=macro_replace_layout(source,seed,{{"maximumMacroSeconds",5},{"maximumMacroReplacements",1}});
  const auto checked=signoff(source,fixed);
  require(checked.at("protocol")=="dual-nominal-native/1"&&checked.at("passed"),
    "Macro replacement must preserve both physical downs and clear yellow in both nominal views");
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
   "arc(500,1200,.1,.1,s,1,1,0,none,false);hold(1000,1800,1);hold(1600,2200,4);"));
  require(close_pnr_window_right(source,400,800,2500)==2200,
   "A window must close over continuous duties starting in its expanded right shoulder");
  require(close_pnr_window_right(source,400,800,1900)==1800,
   "An oversized carry belongs to the frozen suffix past the bounded window");
 }
 {
  auto long_touch=contact("crossing","L.index",0,.25);
  long_touch["endMs"]=8500;
  long_touch["path"].back()["timeMs"]=8500;
  auto seed=json{{"contacts",json::array({long_touch})},
   {"report",{{"judgmentHits",json::array()},{"timelineAudit",{
    {"physicalInputConsumptions",json::array()},{"holdActivations",json::array()},{"dye",json::array()}}}}}};
  const eco_pnr_detail::EcoTarget target{1100,1400,"E006","",{"crossing"}};
  const auto split=eco_pnr_detail::split_crossing_index(seed,target,1000,1500);
  require(split&&split->second==8500,"A long index can retain its exterior past the search window");
  const auto &prefix=split->first.at("contacts").at(0),&suffix=split->first.at("contacts").at(1);
  require(prefix.at("startMs")==0&&prefix.at("endMs")==1000&&
          suffix.at("startMs")==1500&&suffix.at("endMs")==8500&&suffix.at("pressSource").is_null()&&
          prefix.at("path").front()==long_touch.at("path").front()&&suffix.at("path").back()==long_touch.at("path").back(),
   "Splitting a crossing index must preserve the retained exterior geometry");
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
   "arc(500,800,.1,.1,s,1,1,0,none,false);arc(850,1200,.1,.1,s,1,1,0,none,false);"));
  const auto &head=source.objects[source.arc_objects.front()],&tail=source.objects[source.arc_objects.back()];
  json report={{"issues",json::array({
   {{"rule","E007"},{"startMs",500},{"endMs",500},{"sources",{head.id,"wrong-hand"}}},
   {{"rule","E006"},{"startMs",880},{"endMs",920},{"sources",{tail.id}}}})},
   {"timelineAudit",{{"physicalInputConsumptions",json::array()},{"ambiguities",json::array()},
    {"dye",json::array({
     {{"kind","acquire"},{"color",0},{"timeMs",500},{"source",head.id},{"contact","wrong-hand"}},
     {{"kind","cooldown-start"},{"color",0},{"timeMs",800},{"contact","wrong-hand"}}})}}}};
  const auto targets=eco_pnr_detail::legality_defects(source,report);
  require(targets.size()==1&&targets.front().kind=="dye-cascade"&&targets.front().begin==500&&
          targets.front().dye_release==800,"The wrong capture and its later cooldown need one target and two clocks");
 }
 // A repaired early down and the frozen later episode share one fresh replay.
 auto missing=plan;
 missing["contacts"].erase(missing["contacts"].begin());
 missing["contacts"][0]["pressSource"]=s.objects[1].id;
 auto recovered=missing;
 auto down=plan.at("contacts")[0];down["pressSource"]=s.objects[0].id;
 recovered["contacts"].push_back(down);
 auto bounded=derive_eco_cone(design,missing,{{"left","L.index",-25,25}});
 const EcoLegalityTarget early{-10,10};
 auto applied=commit_eco_components(design,missing,recovered,bounded,nullptr,&early);
 require(applied.committed==1&&applied.layout.at("report").at("coverage")==1,
   "Atomic legality replay did not preserve the suffix and recover the real down");
 require(applied.layout.at("contacts")[0]==missing.at("contacts")[0],"Legality changed a frozen suffix contact");
 const EcoLegalityTarget wrong{990,1010};
 auto rejected=commit_eco_components(design,missing,recovered,bounded,nullptr,&wrong);
 require(rejected.committed==0&&rejected.layout.at("contacts")==missing.at("contacts"),
   "An unrelated improvement was committed as a target defect reduction");
 {
  auto seed=missing;
  seed["contacts"].push_back(contact("idle","L.index",20,s.target(s.objects[1],1000)[0]));
  auto proposal=seed;
  proposal["contacts"].push_back(down);
  require(schedule::review_route_motion(seed).at("yellowLineClear")&&
          !schedule::review_route_motion(proposal).at("yellowLineClear"),
   "The recovered down must introduce a timed yellow transfer in the fixture");
  auto cone=derive_eco_cone(design,seed,{{"left","L.index",-25,15}});
  auto repair=commit_eco_components(design,seed,proposal,cone,nullptr,&early);
  require(repair.committed==1&&repair.layout.at("report").at("coverage")==1&&
          !schedule::review_route_motion(repair.layout).at("yellowLineClear"),
   "Legality can recover a true down and leave a timed yellow transfer for Motion ECO");
 }

 // Two color locks require a short extra real down. The same physical change
 // must fail when its commit target does not intersect that certificate.
 judgment::Source packet_source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
   "arc(0,3000,.1,.1,s,1,1,0,none,false);arc(0,3000,.9,.9,s,1,1,1,none,false);(1000,1);(2000,1);"));
 auto packet_design=elaborate(packet_source);
 const auto &p=packet_design.source();
 json packet={{"format","execution-plan/2"},{"contacts",json::array()}};
 std::string tap,later_tap;
 for(const auto &o:p.objects){
  if(o.kind=="tap"){(o.time==1000?tap:later_tap)=o.id;continue;}
  const auto q=p.target(o,o.time);
  packet["contacts"].push_back({{"id",o.id},{"finger",int(o.arc.color)==0?"L.index":"R.index"},
    {"startMs",o.time},{"endMs",o.end},{"pressSource",nullptr},{"sources",{o.id}},
    {"path",{{{"timeMs",o.time},{"point",q}},{{"timeMs",o.end},{"point",q}}}}});
 }
 DrcOracle oracle(p);packet["report"]=oracle.assess(packet);
 auto suffix=schedule::complete_necessary_packets(p,packet,packet_design.finger_grants(),later_tap);
 require(suffix.at("contacts").size()==3,"The fixture must contain a frozen future auxiliary episode");
 const auto &future_extra=suffix.at("contacts").back();
 PnrWindowScope scope;
 scope.auxiliary_fingers.insert(future_extra.at("finger"));
 const auto window_search=prepare_pnr_window_search(std::make_shared<const DesignSpec>(packet_design));
 json window_evidence;
 const auto exits=replan_pnr_window(*window_search,suffix,880,1120,json::object(),&scope,&window_evidence);
 require(window_evidence.at("entryContacts")==2&&window_evidence.at("frozenSuffixAuxiliaryContacts")==1,
   "A frozen future auxiliary episode blocked the local window entry");
 require(!exits.empty()&&exits.front().at("report").at("coverage")==1&&
   std::find(exits.front().at("contacts").begin(),exits.front().at("contacts").end(),future_extra)!=exits.front().at("contacts").end(),
   "Native window search must recover an earlier certified down and preserve the frozen suffix");
 packet=std::move(suffix);
 auto completed=schedule::complete_necessary_packets(p,packet,packet_design.finger_grants(),tap);
 require(completed.at("contacts").size()==packet.at("contacts").size()+1,"The necessary three-down fixture yields a local extra episode");
 const auto extra_it=std::find_if(completed.at("contacts").begin(),completed.at("contacts").end(),
   [&](const json &c){return c.at("pressSource")==tap;});
 require(extra_it!=completed.at("contacts").end(),"Expected an actual down for the earlier tap");
 const auto &extra=*extra_it;
 const std::string id=extra.at("id"),finger=extra.at("finger");
 const auto local=legality_auxiliary_grants(packet_design,1000,1000);
 const auto evidence=admitted_eco_grants(completed.at("fingerPolicy"),id,local);
 require(!evidence.empty(),"Actual necessary packet replay binds the extra to the local certificate");
 auto auxiliary=derive_eco_cone(packet_design,packet,{{id,finger,975,1030,EditPermission::PhysicalEdit,evidence}},0,true);
 const EcoLegalityTarget packet_target{1000,1000,"missing-down",tap};
 auto repaired=commit_eco_components(packet_design,packet,completed,auxiliary,nullptr,&packet_target);
 require(repaired.committed==1&&repaired.layout.at("report").at("coverage")==1,"A verified packet extra commits in the certified defect window");
 const EcoLegalityTarget outside_packet{2500,2500,"missing-down",tap};
 auto out_of_scope=commit_eco_components(packet_design,packet,completed,auxiliary,nullptr,&outside_packet);
 require(out_of_scope.committed==0&&out_of_scope.layout.at("contacts")==packet.at("contacts"),"Claimed local write evidence cannot expand the native auxiliary clock scope");
 {
  const auto &later=packet.at("contacts").back();
  require(later.at("pressSource")==later_tap,"Path-only fixture needs an already certified auxiliary down");
  const auto path_only=derive_eco_cone(packet_design,packet,
   {{later.at("id"),later.at("finger"),1900,2100,EditPermission::PathOnly}},0,true);
  auto removed=packet;
  removed["contacts"].erase(removed["contacts"].end()-1);
  auto moved_down=packet;
  moved_down["contacts"].back()["startMs"]=1999;
  moved_down["contacts"].back()["path"].front()["timeMs"]=1999;
  auto reassigned=packet;
  reassigned["contacts"].back()["pressSource"]=tap;
  for(const auto &invalid:{removed,moved_down,reassigned}){
   const auto denied=commit_eco_components(packet_design,packet,invalid,path_only,nullptr,&packet_target);
   require(denied.committed==0&&denied.components.front().at("reason")=="unauthorized-write",
     "Path-only authority must not delete or move an existing auxiliary down");
  }
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(120,1);"));
  auto idle_tail=contact("idle-tail","L.index",0,source.objects[0].point[0]);
  idle_tail["endMs"]=200.;idle_tail["path"][1]["timeMs"]=200.;
  json draft={{"format","execution-plan/2"},{"contacts",json::array({idle_tail})}};
  const auto recovered=legalize_layout_seed(source,draft,{{"maximumLegalityWindows",1}});
  require(recovered.at("report").at("coverage")==1.&&recovered.at("report").at("issues").empty(),
          "Legality ECO must free an uncredited tail and recover the real down");
  require(recovered.at("contacts")[0].at("endMs").get<double>()<120.&&
          recovered.at("report").at("timelineAudit").at("physicalInputConsumptions").size()==2,
          "A recovered down must preserve the original physical input as well");
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);hold(500,2500,4);"));
  const json draft={{"format","execution-plan/2"},{"contacts",json::array()}};
  const auto result=legalize_layout_seed(source,draft,{{"maximumLegalityWindows",0}});
  require(result.at("report").at("issues").size()>2,
          "The missing Hold fixture must produce multiple missed judgments");
  require(result.at("legalityEco").at("initialDefectCount")==2,
          "Missing judgment reports must share their causal down or Hold activation target");
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(0,4000,4);"));
  const auto &hold=source.objects.front();
  const double middle=source.ticks[hold.ticks[hold.ticks.size()/2]].time;
  const auto open=contact("hold-activation","L.index",0.,hold.point[0]);
  const auto scored=contact("hold-middle","L.index",middle,hold.point[0]);
  const json draft={{"format","execution-plan/2"},{"contacts",json::array({open,scored})}};
  const auto result=legalize_layout_seed(source,draft,{{"maximumLegalityWindows",0}});
  require(result.at("report").at("issues").size()>2&&
          result.at("report").at("timelineAudit").at("holdStartedSources")==json::array({hold.id}),
          "The activated Hold fixture must leave multiple ticks unscored around the middle contact");
  require(result.at("legalityEco").at("initialDefectCount")==2,
          "A credited run must separate the missing tick targets of an activated Hold");
 }
 {
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(1000,1);hold(1025,1450,4);"));
  auto tap=contact("isolated-tap","L.index",1000.,source.objects[0].point[0]);
  tap["pressSource"]=source.objects[0].id;
  tap["sources"]={source.objects[0].id};
  auto hold=contact("following-hold","L.index",1025.,source.objects[1].point[0]);
  hold["endMs"]=1451.;hold["path"][1]["timeMs"]=1451.;hold["sources"]={source.objects[1].id};
  const json draft={{"format","execution-plan/2"},{"contacts",json::array({tap,hold})}};
  schedule::NominalAcceptanceScope nominal;
  const auto result=refine_layout_seed(source,draft,{{"strength","deep"}});
  require(result.at("trajectoryRefinement").at("yellowLineClear")==true,
          "Motion ECO should clear the airborne transition through the free peer index");
  const auto &contacts=result.at("contacts");
  require(std::find(contacts.begin(),contacts.end(),hold)!=contacts.end(),
          "Reassigning an isolated down must preserve the following actual Hold");
  const auto &downs=result.at("report").at("timelineAudit").at("physicalInputConsumptions");
  require(downs.size()==1&&downs.front().at("source")==source.objects[0].id&&downs.front().at("timeMs")==1000.,
          "The free peer must consume the original down at its original clock");
 }
 if(components_only)return;
 plan["contacts"][1]["finger"]="L.index";
 require(derive_eco_cone(design,plan,write).components.size()==1,"Same-Finger state and transfer must not split");
 LayoutSeed seed;seed.physical_layout=plan;seed.drc_assessment={{"forged",true}};PnrBudget budget;budget.maximum_states=2;
 auto eco=repair_layout_seed(design,synthesize_macros(design),seed,write,budget);
 require(eco.seed.drc_assessment.contains("coverage")&&!eco.seed.drc_assessment.contains("forged"),"ECO trusted a producer assessment");
 require(!eco.attempts.empty(),"Invalid seed returned no searchable or unsupported reason");
 auto episode=[](const char *id,const char *finger,double a,double b,judgment::Point point){return json{{"id",id},{"finger",finger},{"sources",json::array()},{"pressSource",nullptr},{"startMs",a},{"endMs",b},{"path",json::array({{{"timeMs",a},{"point",point}},{{"timeMs",b},{"point",point}}})}};};
 auto linked=[&](const std::string &notes,json contacts,DependencyKind kind){
  judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"+notes));auto spec=elaborate(source);
  auto facts=physical_dependencies(spec,json{{"format","execution-plan/2"},{"contacts",contacts}});
  require(std::any_of(facts.edges.begin(),facts.edges.end(),[&](const auto &edge){return edge.kind==kind;}),"A real state dependency was absent from physical cone facts");
  require(facts.domains.size()==1,"A dependent pair was falsely separated into independently committable domains");
 };
 linked("",json::array({episode("a","L.index",0,50,{0,0}),episode("b","L.index",100,150,{0,0})}),DependencyKind::FingerTrack);
 linked("",json::array({episode("a","L.index",0,100,{0,0}),episode("b","L.thumb",0,100,{0,0})}),DependencyKind::SameHand);
 linked("",json::array({episode("a","L.thumb",0,100,{0,0}),episode("b","R.thumb",0,100,{0,0})}),DependencyKind::GrantQuota);
 linked("(0,1);",json::array({episode("a","L.index",0,10,{-.25,0}),episode("b","R.index",0,10,{-.23,0})}),DependencyKind::DiscretePacket);
 linked("hold(0,1000,2);",json::array({episode("a","L.index",0,50,{.25,0}),episode("b","R.index",100,1000,{.25,0})}),DependencyKind::HoldActivation);
 linked("arc(0,1000,.5,.5,s,1,1,0,none,false);arc(0,1000,.5,.5,s,1,1,1,none,false);",json::array({episode("a","L.index",0,1000,{.28,5.5/8.5}),episode("b","R.index",100,1000,{.5,5.5/8.5})}),DependencyKind::SharedDuty);
 linked("arc(0,400,.2,.2,s,1,1,0,none,false);arc(1500,1900,.8,.8,s,1,1,0,none,false);",json::array({episode("a","L.index",0,400,{.2,5.5/8.5}),episode("b","R.index",1500,1900,{.8,5.5/8.5})}),DependencyKind::DyeState);

 // Exhaust optional work after a real accepted edit. Return that freshly
 // committed component rather than losing it during stack unwinding.
 auto marginal=json{{"format","execution-plan/2"},{"contacts",json::array({contact("left","L.index",0,-.01),contact("right","R.index",1000,1.49)})}};
 marginal["contacts"][0]["pressSource"]=s.objects[0].id;
 marginal["contacts"][1]["pressSource"]=s.objects[1].id;
 bool retained_partial=false;
 for(std::size_t quota:{8,12,16,24,32}){
  schedule::WorkOperation operation({quota,quota,1000000,1000000});
  LayoutSeed original;original.physical_layout=marginal;PnrBudget proposals;proposals.maximum_states=64;
  EcoResult tested;
  try{schedule::RepairBudget optional(1);tested=repair_layout_seed(design,synthesize_macros(design),original,write,proposals);}catch(const schedule::RepairDeadlineReached &){continue;}
  if(tested.search_exhausted&&tested.improved){
   require(tested.committed_components>0&&tested.seed.physical_layout.at("contacts")!=marginal.at("contacts"),"Budget unwinding lost an accepted physical component");
   retained_partial=true;break;
  }
 }
 require(retained_partial,"No interrupted ECO retained its independently accepted partial repair");

}
