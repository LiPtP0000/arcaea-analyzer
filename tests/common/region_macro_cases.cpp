#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "region_macro_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/work_budget.hpp"
#include <iostream>
#include <stdexcept>
using namespace arcaea;
void region_macro_regressions(){
  using judgment::Point;
  auto require=[](bool pass,const char *why){if(!pass)throw std::runtime_error(why);};
  auto make=[](std::vector<std::pair<double,Point>> knots){json path=json::array();for(const auto &[t,p]:knots)path.push_back({{"timeMs",t},{"point",p}});return json{{"id","calendar"},{"finger","L.index"},{"startMs",knots.front().first},{"endMs",knots.back().first},{"pressSource",nullptr},{"sources",json::array()},{"path",path}};};
  auto plan=[](const json &c){return json{{"format","execution-plan/2"},{"contacts",{c}}};};
  for(bool right:{false,true}){
    schedule::WorkOperation work;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "arc(0,300,.25,.25,s,1.6,1.6,0,none,false);"
      "hold(380,530,2);arc(620,920,.25,.25,s,1.6,1.6,0,none,false);");
    if(right)for(auto &e:parsed["events"]){
      if(e.at("kind")=="arc"){e["x0"]=.75;e["x1"]=.75;e["color"]=1;}
      if(e.at("kind")=="hold")e["lane"]=3;
    }
    auto chart=execution::prepare(parsed,false);const auto &source=*chart.judgments;
    const auto &first=source.objects[source.arc_objects.front()],&last=source.objects[source.arc_objects.back()];
    auto position=source.target(first,first.time);
    auto controller=make({{first.time,position},{last.end,position}});controller["finger"]=right?"R.index":"L.index";
    controller["sources"]={first.id,last.id};
    auto seed=plan(controller);seed["report"]=schedule::check(source,seed);
    require(seed.at("report").at("issues").size()==1,"a held Arc controller has not activated the lower lane");
    auto need=schedule::finger_necessity(source);
    auto repaired=schedule::recover_hold_activations(source,seed,need);
    auto replay=schedule::check(source,repaired);
    require(replay.at("coverage")==1&&replay.at("issues").empty()&&replay.at("physicalContactPeak")==1&&
            repaired.at("holdActivationRecoveryAudit").front().value("method","")=="between-judgment-hold-visit",
            "one index may activate the short Hold between scored visits and return for its next Arc");
  }
  {
    schedule::WorkOperation work;
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,240,4);"
      "arc(0,125,.5,.75,s,1,0,1,none,false);"
      "arc(125,250,-.25,-.25,s,.5,.5,0,none,true)[arctap(250)];"
      "arc(125,250,1.25,1.25,s,.5,.5,1,none,true)[arctap(250)];"
      "arc(250,312,-.25,-.25,s,.5,.5,0,none,false);"
      "arc(312,500,-.25,-.25,s,.5,.5,0,none,false);"
      "arc(250,312,1.25,1.25,s,.5,.5,1,none,false);"
      "arc(312,500,1.25,1.25,s,.5,.5,1,none,false);"),false);
    const auto &s=*chart.judgments;
    const judgment::Object *prior=nullptr,*left=nullptr,*right=nullptr,*blue=nullptr,*red=nullptr,*blue_tail=nullptr,*red_tail=nullptr;
    for(const auto &o:s.objects){
      if(o.kind=="sky")(o.point[0]<.5?left:right)=&o;
      if(o.kind=="arc"&&!o.auxiliary){if(o.time<250)prior=&o;else if(o.time==250)(o.arc.color==0?blue:red)=&o;else (o.arc.color==0?blue_tail:red_tail)=&o;}
    }
    require(prior&&left&&right&&blue&&red&&blue_tail&&red_tail,"paired Sky and colored Arc heads exist");
    auto r=make({{0,s.target(*prior,0)},{125,s.target(*prior,125)},{250,right->point},{425,right->point}});
    r["id"]="carried";r["finger"]="R.index";r["sources"]={prior->id,red->id,red_tail->id};
    auto l=make({{250,right->point},{258,right->point},{284,left->point},{425,left->point}});
    l["id"]="crossed";l["sources"]={right->id,blue->id,blue_tail->id};l["pressSource"]=right->id;
    auto rt=make({{425,right->point},{500,right->point}}),lt=make({{425,left->point},{500,left->point}});
    rt["id"]="right-return";rt["finger"]="R.index";rt["sources"]={red_tail->id};
    lt["id"]="left-return";lt["sources"]={blue_tail->id};
    json seed={{"format","execution-plan/2"},{"contacts",{r,l,rt,lt}}};seed["report"]=schedule::check(s,seed);
    schedule::RedRepairPhase red_phase(seed.at("report"));json audit;
    auto solved=schedule::plan_joint_conflict_windows(s,seed,audit);
    require(solved&&audit.at("acceptedByAction").value("paired-head-repress",0)==1,
            "restore two separate Sky presses on their existing Arc controllers");
    auto replay=schedule::check(s,*solved);
    require(replay.at("coverage")==1&&replay.at("issues").empty()&&replay.at("physicalContactPeak")==2&&
            replay.at("timelineAudit").at("ambiguities").empty(),"paired Sky heads conserve independent native judgments and Arc hand roles");
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,178,4);(0,1);(0,2);(0,3);(0,4);"
      "timing(1000,1335,4);hold(1000,5046,1);hold(1000,5046,4);timing(1001,178,4);"
      "arc(1001,1002,-.63,-.63,s,1.61,1.61,0,none,true)[arctap(1001)];"
      "arc(1001,1002,.5,.5,s,1.61,1.61,0,none,true)[arctap(1001)];"
      "arc(1001,1002,1.63,1.63,s,1.61,1.61,0,none,true)[arctap(1001)];"
      "arc(1001,5046,-.63,.5,so,1.61,1,0,none,false);"
      "arc(1001,5046,1.63,.5,so,1.61,1,1,none,false);");
    if(mirrored)for(auto &event:parsed["events"]){
      if(event["kind"]=="arc"){
        event["x0"]=1-event.at("x0").get<double>();event["x1"]=1-event.at("x1").get<double>();
        event["color"]=1-event.at("color").get<int>();
      }
      if(event["kind"]=="tap"||event["kind"]=="hold")event["lane"]=5-event.at("lane").get<double>();
    }
    auto chart=execution::prepare(parsed,false);const auto &s=*chart.judgments;
    auto seed=json{{"format","execution-plan/2"},{"contacts",json::array()}};
    for(const auto &o:s.objects){
      if(o.kind!="tap"&&o.kind!="sky"&&o.kind!="hold")continue;
      double down=o.time,up=down+8;const double x=o.point[0];std::string finger;
      if(o.kind=="tap")finger=x<0?"L.thumb":x<.5?"L.index":x<1?"R.index":"R.thumb";
      if(o.kind=="sky")finger=x<0?"L.thumb":x>.99?"R.index":"L.index";
      if(o.kind=="hold"){down+=10;up=o.end;finger=x<.5?"R.index":"L.index";}
      auto c=make({{down,o.point},{up,o.point}});c["finger"]=finger;c["id"]="seed-"+o.id;
      c["sources"]={o.id};if(o.kind!="hold")c["pressSource"]=o.id;seed["contacts"].push_back(c);
    }
    seed["report"]=schedule::check(s,seed);
    auto need=schedule::finger_necessity(s);
    auto repaired=schedule::recover_hold_activations(s,seed,need);
    auto replay=schedule::check(s,repaired);
    require(seed.at("report").at("coverage").get<double>()<1&&replay.at("coverage").get<double>()==1,
            "coincident Sky heads and held lanes recover the missing Arc judgments");
    require(replay.at("issues").empty()&&replay.at("timelineAudit").at("ambiguities").empty(),
            "stacked head allocation must replay the entire neighbouring calendar");
    require(seed.at("report").at("timelineAudit").at("physicalInputConsumptions")==replay.at("timelineAudit").at("physicalInputConsumptions"),
            "stacked head allocation must preserve the actual input rows");
    auto policy=schedule::finger_policy(s,repaired,need);
    require(policy.at("fingerScopeSupported")&&policy.at("sameHandGeometryCompliant"),
            "stacked head allocation must retain authorized finger roles and reach");
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,178,4);(1000,2);(1000,3);"
      "arc(1000,1001,.5,.5,s,1.61,1.61,0,none,true)[arctap(1000)];"
      "arc(1000,1084,.5,-.5,s,1.61,1.61,0,none,false);"
      "arc(1000,1084,.5,1.5,s,1.61,1.61,1,none,false);"
      "arc(1084,1253,-.5,-.5,s,1.61,1.61,0,none,false);"
      "arc(1084,1253,1.5,1.5,s,1.61,1.61,1,none,false);");
    if(mirrored)for(auto &e:parsed["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();
      e["color"]=1-e.at("color").get<int>();
    }
    auto chart=execution::prepare(parsed,false);const auto &s=*chart.judgments;
    json contacts=json::array();
    for(const auto &o:s.objects)if(o.kind=="tap"||o.kind=="sky"){
      auto down=make({{o.time,o.point},{o.time+8,o.point}});
      down["id"]="press-"+o.id;down["pressSource"]=o.id;down["sources"]={o.id};
      down["finger"]=o.kind=="sky"?(mirrored?"R.thumb":"L.thumb"):(o.point[0]<.5?"L.middle":"R.middle");
      contacts.push_back(down);
    }
    for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary||o.successors.empty())continue;
      const auto &next=s.objects[o.successors.front()];
      auto carrier=make({{o.time+42,s.target(o,o.time+42)},{o.end,s.target(o,o.end)},{next.end,s.target(next,next.end)}});
      carrier["finger"]=schedule::required_arc_hand(int(o.arc.color))+".index";carrier["id"]="index-"+o.id;
      carrier["sources"]={o.id,next.id};contacts.push_back(carrier);
    }
    json seed={{"format","execution-plan/2"},{"contacts",contacts}};seed["report"]=schedule::check(s,seed);
    auto need=schedule::finger_necessity(s);auto repaired=schedule::apply_ergonomic_candidates(s,seed,need);
    auto replay=schedule::check(s,repaired);
    require(seed["report"]["issues"].empty()&&seed["report"]["coverage"]==1&&replay["issues"].empty()&&replay["coverage"]==1,
            "a natively correct incidental Sky head does not require a perturbation-margin repair");
    auto policy=schedule::finger_policy(s,repaired,need);
    require(policy["fingerScopeSupported"]&&policy["sameHandGeometryCompliant"],
            "removing a margin veto cannot expand an incidental press's finger scope");
    require(replay["timelineAudit"]["physicalInputConsumptions"]==seed["report"]["timelineAudit"]["physicalInputConsumptions"],
            "incidental head margin diagnostics cannot alter actual input consumption");
  }
  for(bool mirror:{false,true}){
    schedule::WorkOperation operation;
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,180,4);hold(0,1010,1);"
      "hold(0,1010,4);(1000,1);(1000,2);(1000,3);(1000,4);"),false);
    const auto &s=*chart.judgments;json cs=json::array();std::string missing;
    for(const auto &o:s.objects){
      const double x=mirror?1-o.point[0]:o.point[0];std::string hand=mirror?"R.":"L.",other=mirror?"L.":"R.";
      if(o.kind=="tap"&&x>1){missing=o.id;continue;}
      double a=o.time,b=o.end;std::string finger;
      if(o.kind=="hold")finger=(x<.5?hand:other)+"index";
      else {finger=(x<.5?hand:other)+"thumb";if(x<0){a+=20;finger=other+"index";}b=a+8;}
      auto c=make({{a,o.point},{b,o.point}});c["id"]="packet-"+o.id;c["finger"]=finger;c["sources"]={o.id};
      if(o.kind=="tap")c["pressSource"]=o.id;cs.push_back(c);
    }
    json seed={{"format","execution-plan/2"},{"contacts",cs}};seed["report"]=schedule::check(s,seed);
    auto need=schedule::finger_necessity(s);
    auto solved=schedule::complete_necessary_packets(s,seed,need);auto replay=schedule::check(s,solved);
    require(seed.at("report").at("coverage").get<double>()<1&&replay.at("coverage")==1&&replay.at("issues").empty(),
            "certified packet recovers the outstanding down in the margin-safe early interval");
    auto press=std::find_if(solved.at("contacts").begin(),solved.at("contacts").end(),[&](const auto &c){return c.at("pressSource")==missing;});
    require(press!=solved.at("contacts").end()&&press->at("startMs")<1000&&press->at("endMs")==1000&&
            press->at("finger")==std::string(mirror?"L.middle":"R.middle"),
            "four real packet downs must stay distinct while two index controllers remain occupied");
    require(replay.at("physicalContactPeak")==4&&schedule::finger_policy(s,solved,need).at("fingerScopeSupported"),
            "an early packet episode must preserve the Source-scoped peak");
  }
  for(bool mirror:{false,true})for(int mode=0;mode<3;++mode){
    schedule::WorkOperation operation;
    std::string aff="AudioOffset:0\n-\ntiming(0,190,4);hold(0,3158,2);hold(0,3158,3);arc(631,2525,0,-.25,s,1,.5,0,none,false);";
    aff+=mode==1?"arc(1263,1894.5,1,1.125,s,1,.75,1,none,false);arc(1894.5,2526,1.125,1.25,s,.75,.5,1,none,false);":"arc(1263,2526,1,1.25,s,1,.5,1,none,false);";
    aff+="arc(2526,7600,-.25,-.25,s,.5,.5,0,none,false);arc(2526,7600,1.25,1.25,s,.5,.5,1,none,false);hold(4000,7600,2);hold(4000,7600,3);";
    if(mode==2)aff+="arc(4000,4001,.75,.75,s,0,0,1,none,true)[arctap(4000)];";
    auto parsed=parse_aff(aff);if(mirror)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;json cs=json::array();auto hand=[&](bool right,const char *digit){return std::string(right!=mirror?"R.":"L.")+digit;};
    const judgment::Object *initial=nullptr,*sky=nullptr;for(const auto &o:s.objects)if(o.kind=="hold"&&o.time==0&&std::abs(o.point[0]-(mirror?.25:.75))<1e-8)initial=&o;else if(o.kind=="sky")sky=&o;
    for(const auto &o:s.objects)if(o.kind=="hold"){
      bool right=std::abs(o.point[0]-(mirror?.25:.75))<1e-8;auto c=make({{o.time,o.point},{o.end,o.point}});c["id"]="ground-"+o.id;c["finger"]=hand(right,right?"index":"thumb");c["sources"]={o.id};
      if(right&&o.time>0){c["sources"].push_back(initial->id);if(sky){c["sources"].push_back(sky->id);c["pressSource"]=sky->id;}}
      cs.push_back(c);
    }
    for(bool right:{false,true}){json ids=json::array(),path=json::array();double begin=right?2526:607;
      for(double t=begin;t<=7600;t+=4){const judgment::Object *active=nullptr;for(const auto &o:s.objects)if(o.kind=="arc"&&!o.auxiliary&&int(o.arc.color)==int(right!=mirror)&&o.time<=t&&(right?o.time>=2526:true)&&(!active||o.time>active->time))active=&o;
        if(active)path.push_back({{"timeMs",t},{"point",s.target(*active,t)}});else {for(const auto &o:s.objects)if(o.kind=="arc"&&!o.auxiliary&&o.time==631)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});}}
      for(const auto &o:s.objects)if(o.kind=="arc"&&!o.auxiliary&&int(o.arc.color)==int(right!=mirror)&&(right?o.time>=2526:true))ids.push_back(o.id);
      if(path.back().at("timeMs")!=7600)path.push_back({{"timeMs",7600},{"point",path.back().at("point")}});
      json c={{"id",right?"future-arc":"opposite-arc"},{"finger",hand(right,right?"thumb":"index")},{"startMs",begin},{"endMs",7600},{"pressSource",nullptr},{"sources",ids},{"path",path}};cs.push_back(c);
    }
    json seed={{"format","execution-plan/2"},{"contacts",cs}};seed["report"]=schedule::check(s,seed);auto necessity=schedule::finger_necessity(s);auto fixed=schedule::certified_arc_carriers(s,seed,necessity);bool applied=false;
    for(const auto &a:fixed.value("ergonomicCandidateAudit",json::array()))if(a.value("method","")=="shared-predecessor-role-transfer")applied|=a.value("usedInPlan",false);
    if(applied!=(mode!=2))std::cerr<<json{{"sharedPrefixMode",mode},{"mirror",mirror},{"issues",seed.at("report").at("issues")},{"audit",fixed.value("ergonomicCandidateAudit",json::array())}}.dump()<<"\n";
    require(applied==(mode!=2),"A complete shared predecessor transfers the existing Arc suffix and pure Hold calendar in both orientations and after equivalent Source splitting; a real input calendar is never rewritten");
    if(mode!=2){require(fixed.at("report").at("issues").empty()&&fixed.at("report").at("coverage")==1.&&fixed.at("fingerPolicy").at("fingerScopeSupported")==true,"A shared predecessor earns its old missing judgments with actual Source scope");
      require(schedule::measure_touch_area_stability(s,fixed,fixed.at("report")).at("minimumStability").get<double>()>=.995,"The shared prefix and every transferred old obligation retain full touch-area margin");
      require(schedule::review_route_motion(fixed).at("yellowLineClear")==true&&fixed.at("report").at("physicalContactPeak")==seed.at("report").at("physicalContactPeak"),"Shared Source role transfer preserves the original physical peak and clear motion screen");}
    require(schedule::stable_event_rows(fixed.at("report").at("timelineAudit").at("physicalInputConsumptions"))==schedule::stable_event_rows(seed.at("report").at("timelineAudit").at("physicalInputConsumptions")),"Shared role transfer preserves complete input rows, including the genuine negative-fixture Sky input");
  }
  // A scoring Hold return need not consume the first idle millisecond after
  // a Sky input. Actual tick windows permit a real physical transfer; a new
  // down must still leave another finger's future Tap consumption unchanged.
  for(bool mirror:{false,true})for(int mode=0;mode<4;++mode){
    schedule::WorkOperation operation;
    auto parsed=parse_aff(std::string("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1,.75,.75,s,1,1,1,none,true)[arctap(0)];hold(0,")+
      (mode==3?"75":mode==1?"400":"280")+",2);"+(mode==1?"(160,2);":"")+(mode==2?"arc(0,8,.75,.75,s,1,1,1,none,false);":""));
    if(mirror)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}if(e["kind"]=="hold"||e["kind"]=="tap")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;const judgment::Object *sky=nullptr,*hold=nullptr,*tap=nullptr;
    for(const auto &o:s.objects){if(o.kind=="sky")sky=&o;if(o.kind=="hold")hold=&o;if(o.kind=="tap")tap=&o;}
    require(sky&&hold,"A Hold return fixture has the real Sky and Hold Sources");
    auto air=make({{0,sky->point},{8,sky->point}});air["id"]="real-sky";air["finger"]=mirror?"L.index":"R.index";air["sources"]={sky->id};air["pressSource"]=sky->id;
    auto ground=make({{9,hold->point},{hold->end,hold->point}});ground["id"]="hold-return";ground["finger"]=air.at("finger");ground["sources"]={hold->id};
    json seed={{"format","execution-plan/2"},{"contacts",{air,ground}}};
    if(tap){auto input=make({{160,tap->point},{168,tap->point}});input["id"]="future-tap";input["finger"]=mirror?"R.index":"L.index";input["sources"]={tap->id};input["pressSource"]=tap->id;seed["contacts"].push_back(input);}
    seed["report"]=schedule::check(s,seed);if(!seed.at("report").at("issues").empty()||seed.at("report").at("coverage")!=1.)std::cerr<<json{{"holdReturnMode",mode},{"mirror",mirror},{"report",seed.at("report")}}.dump()<<"\n";require(seed.at("report").at("issues").empty()&&seed.at("report").at("coverage")==1.,"The return timing fixture begins with all real judgments earned");
    auto fixed=schedule::recover_hold_activations(s,seed,schedule::finger_necessity(s));const auto &next=fixed.at("contacts")[1];
    require((next.at("startMs").get<double>()>9)==(mode<2),"Only a pure Sky followed by a Hold with real score-window room receives a deferred return, in both orientations");
    if(mode<2){require(fixed.at("report").at("issues").empty()&&fixed.at("report").at("coverage")==1.&&fixed.at("fingerPolicy").at("fingerScopeSupported")==true,"Deferred Hold entry independently preserves every native obligation and Source scope");
      require(next.at("path").front().at("point")==hold->point&&next.at("endMs")==ground.at("endMs")&&fixed.at("contacts")[0]==air,"Only the pure Hold down changes; its point/end and prior Sky remain exact");
      require(schedule::stable_event_rows(fixed.at("report").at("timelineAudit").at("physicalInputConsumptions"))==schedule::stable_event_rows(seed.at("report").at("timelineAudit").at("physicalInputConsumptions")),"Later Hold downs retain the complete real input ledger including actual clocks and controller identity");}
    if(mode==1){bool rejected=false;for(const auto &a:fixed.at("holdActivationRecoveryAudit"))rejected|=a.value("rejection","")=="physical-input-ledger";
      require(rejected&&next.at("startMs").get<double>()>160,"An otherwise legal early Hold down which steals the future Tap is rejected before a later valid entry is tried");}
  }
  for(bool mirror:{false,true}){
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.25,.25,s,.5,.5,0,none,false);arc(0,1000,.75,.75,s,.5,.5,1,none,false);hold(400,1000,1);hold(400,1000,2);");
    if(mirror)for(auto &e:parsed["events"]){if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<double>();
      if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;json contacts=json::array();
    auto hand=[&](const char *finger){std::string f=finger;if(mirror)f[0]=f[0]=='L'?'R':'L';return f;};
    const judgment::Object *outer=nullptr,*inner=nullptr;
    for(const auto &o:s.objects){if(o.kind=="arc"){
        auto c=make({{0,s.target(o,0)},{1000,s.target(o,1000)}});c["id"]=o.id;c["sources"]={o.id};c["finger"]=int(o.arc.color)?"R.index":"L.index";contacts.push_back(c);
      }else if(o.kind=="hold"){if(std::abs(o.point[0]-(mirror?1.25:-.25))<1e-9)outer=&o;else inner=&o;}}
    require(outer&&inner,"The hand-local technique fixture has both actual ground duties");
    auto ground=make({{400,outer->point},{1000,outer->point}});ground["id"]="middle-ground";ground["sources"]={outer->id};ground["finger"]=hand("L.middle");contacts.push_back(ground);
    json shared={{"format","execution-plan/2"},{"contacts",contacts}};
    require(schedule::same_hand_techniques_compliant(s,shared),"An Arc on the opposite hand is not a second Arc controller on the middle finger's hand");
    auto two=shared;for(auto &c:two["contacts"])if(c.at("finger")==hand("R.index"))c["finger"]=hand("L.thumb");
    require(!schedule::same_hand_techniques_compliant(s,two),"Two actual same-hand Arc controllers still exclude a simultaneous middle ground duty");
    auto three=shared;for(auto &c:three["contacts"])if(c.at("finger")==hand("L.index"))c["finger"]=hand("L.thumb");
    auto index=make({{400,inner->point},{1000,inner->point}});index["id"]="index-ground";index["sources"]={inner->id};index["finger"]=hand("L.index");three["contacts"].push_back(index);
    require(!schedule::same_hand_techniques_compliant(s,three),"The same hand's thumb Arc, index ground and middle ground remain a rejected three-digit technique");
  }
  // Partial admission identifies actual competing controllers/Source units,
  // not an acquisition clock. Moving an unresolved ambiguity is not progress;
  // changing its controller or increasing its multiplicity is a new failure.
  auto empty=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"),false);
  auto clean=schedule::check(*empty.judgments,{{"format","execution-plan/2"},{"contacts",json::array()}});
  auto event=[](double t,const char *contact,const char *a,const char *b){return json{{"kind","simultaneous-color-priority"},{"contact",contact},{"sources",{a,b}},{"timeMs",t}};};
  auto old_ambiguity=clean,moved_ambiguity=clean;
  old_ambiguity["timelineAudit"]["ambiguities"]={event(100,"C","A","B"),event(200,"D","E","F")};
  moved_ambiguity["timelineAudit"]["ambiguities"]=json::array({event(120,"C","A","B")});
  require(schedule::replay_repair_progress(old_ambiguity,moved_ambiguity,{},true)&&schedule::replay_repair_progress(old_ambiguity,moved_ambiguity,{},true,true),"Clearing one actual ambiguity while moving the surviving episode is genuine progress under an independently guarded hand ledger");
  auto shifted_only=old_ambiguity;shifted_only["timelineAudit"]["ambiguities"][0]["timeMs"]=120;
  require(!schedule::replay_repair_progress(old_ambiguity,shifted_only,{},true,true),"Moving only a clock cannot count as repair progress");
  auto new_controller=moved_ambiguity;new_controller["timelineAudit"]["ambiguities"][0]["contact"]="NEW";
  require(!schedule::replay_repair_progress(old_ambiguity,new_controller,{},false,true),"A new actual ambiguous controller cannot hide behind a reused Source pair");
  auto repeated_old=old_ambiguity,repeated_new=clean;
  repeated_old["timelineAudit"]["ambiguities"].push_back(event(140,"C","A","B"));
  repeated_new["timelineAudit"]["ambiguities"]={event(110,"C","A","B"),event(130,"C","A","B"),event(150,"C","A","B")};
  require(!schedule::replay_repair_progress(repeated_old,repeated_new,{},false,true),"New repeats cannot be offset by removing an unrelated ambiguity");
  auto old_other=clean,new_other=clean;json missing={{"rule","E006"},{"sources",{"Source","judgment"}}};
  old_other["issues"]=json::array({missing});new_other["issues"]={missing,missing};
  require(!schedule::replay_repair_progress(old_other,new_other,{},false,true),"Source hand-event progress cannot hide increased multiplicity of another hard failure");
  const double y=5.5/8.5;
  auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,400,.1,.1,s,1,1,0,none,false);arc(500,900,.9,.9,s,1,1,0,none,false);");
  auto chart=execution::prepare(parsed,false);
  auto old=make({{0,{.1,y}},{440,{.1,y}},{460,{.9,y}},{940,{.9,y}}});
  auto route=schedule::eda::route_macro_contact(*chart.judgments,old,{0,1});
  require(bool(route),"Serial Source windows provide a joint control calendar");
  require(schedule::check(*chart.judgments,plan(*route))["status"]=="valid","Shared Source calendar retains actual scoring and dye legality");
  auto motion=schedule::review_route_motion(plan(*route));
  require(motion["yellowLineClear"].get<bool>()&&motion["route"]["peakSpeed"].get<double>()<2,"Use actual first/last Source-window slack instead of a fixed20ms seam");
  auto left=make({{0,{.1,y}},{440,{.1,y}}}),right=make({{460,{.9,y}},{940,{.9,y}}});
  left["sources"]={chart.judgments->objects[0].id};right["sources"]={chart.judgments->objects[1].id};right["id"]="next";
  auto joined=schedule::eda::stitch_macro_contacts(*chart.judgments,left,right);
  require(bool(joined)&&schedule::check(*chart.judgments,plan(*joined))["status"]=="valid","LNS seam uses the shared Source-window planner and retains full actual legality");
  require(schedule::review_route_motion(plan(*joined))["yellowLineClear"].get<bool>(),"Real LNS stitch spends the available gap rather than waiting for the next head");
  auto mirror_parsed=parsed;for(auto &e:mirror_parsed["events"])if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1;}
  auto mirror=execution::prepare(mirror_parsed,false);auto mirrored=old;mirrored["finger"]="R.index";for(auto &k:mirrored["path"])k["point"][0]=1-k["point"][0].get<double>();
  auto other=schedule::eda::route_macro_contact(*mirror.judgments,mirrored,{0,1});
  require(bool(other)&&schedule::check(*mirror.judgments,plan(*other))["status"]=="valid","Required-hand joint clocks are legal in both orientations");
  require(other->at("path").size()==route->at("path").size(),"Mirroring preserves calendar knots");
  for(std::size_t i=0;i<route->at("path").size();++i){auto a=route->at("path")[i],b=other->at("path")[i];require(a["timeMs"]==b["timeMs"]&&std::abs(1-a["point"][0].get<double>()-b["point"][0].get<double>())<1e-10&&a["point"][1]==b["point"][1],"Source-window geometry is handed mirror symmetric");}
  auto normal=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.8,s,1,1,0,none,false);"),false);
  auto healthy=make({{0,{.2,y}},{1000,{.8,y}}});auto preserved=schedule::eda::route_macro_contact(*normal.judgments,healthy,{0});
  require(bool(preserved),"Healthy snake has a Source calendar");
  for(const auto &k:preserved->at("path")){auto q=normal.judgments->target(normal.judgments->objects[0],k["timeMs"]);require(std::hypot(q[0]-k["point"][0].get<double>(),q[1]-k["point"][1].get<double>())<1e-10,"Normal moving Source keeps its complete geometry");}
  auto entry=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,2);arc(0,400,.2,.2,s,1,1,0,none,false);"),false);
  auto carrier=make({{0,{.25,0}},{8,{.25,0}},{12,{.2,y}},{400,{.2,y}}});carrier["pressSource"]=entry.judgments->objects[0].id;
  auto placed=schedule::eda::route_macro_contact(*entry.judgments,carrier,{1});
  require(bool(placed)&&schedule::check(*entry.judgments,plan(*placed))["status"]=="valid","Real input placement and return share the actual scoring window");
  require(schedule::review_route_motion(plan(*placed))["yellowLineClear"].get<bool>(),"Four-millisecond sample spacing never becomes the real return clock");
  // Released geometry can be consumed by either actual hand. A separately
  // constructed early entry remains a real path operation, not a requirement
  // for making an already valid gray shared judgment appear hand-correct.
  auto released=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(200,300,.5,.5,s,1,1,0,none,false);arc(200,1000,.51,.51,s,1,1,1,none,false);");
  for(bool flip:{false,true}){
    auto input=released;if(flip)for(auto &e:input["events"])if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}
    auto fixture=execution::prepare(input,false);const auto &target=fixture.judgments->objects[0],&peer=fixture.judgments->objects[1];
    auto late=make({{260,target.point},{340,target.point}});late["id"]="late-controller";late["finger"]=flip?"R.index":"L.index";late["sources"]={target.id};
    auto wrong=make({{0,peer.point},{1020,peer.point}});wrong["id"]="proper-peer";wrong["finger"]=flip?"L.index":"R.index";wrong["sources"]={peer.id};
    auto before=plan(late);before["contacts"].push_back(wrong);before["report"]=schedule::check(*fixture.judgments,before);
    require(before["report"]["coverage"]==1&&schedule::arc_hand_violations(*fixture.judgments,before,before["report"]).empty(),"Released first-control geometry earns every score with either actual hand under the user's E007 rule");
    require(!schedule::eda::advance_macro_entry(*fixture.judgments,late,target,200,201),"Occupied prefix cannot be borrowed as a free first-control window");
    auto early=schedule::eda::advance_macro_entry(*fixture.judgments,late,target,200,0);
    require(early&&early->at("startMs").get<double>()<200,"A requested early entry really moves the contact before its selected Source clock");
    for(const auto &k:late["path"]){bool exact=false;for(const auto &q:early->at("path"))if(q==k)exact=true;require(exact,"The original continuous trajectory remains exact after explicitly advancing its prefix");}
    auto repaired=schedule::repair_arc_hand_controls(*fixture.judgments,before);
    require(repaired["report"]["status"]=="valid"&&repaired.at("contacts")==before.at("contacts"),"Hand repair preserves an already valid released shared controller in both orientations");
    require(repaired["report"]["timelineAudit"]["physicalInputConsumptions"]==before["report"]["timelineAudit"]["physicalInputConsumptions"],"First-control entry preserves actual discrete input consumption");
    auto integrated=schedule::repair_dye_tracks(*fixture.judgments,before,false);
    require(integrated["report"]["status"]=="valid"&&integrated.at("contacts")==before.at("contacts"),"The production dye repair path does not manufacture a handed repair for released geometry");
    auto admission=schedule::review_repair_admission(before,integrated);
    require(!admission["contactsChanged"].get<bool>(),"The production admission audit records that the valid released path was unchanged");
  }
  for(bool mirror:{false,true}){
    auto isolated=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(200,300,.5,.5,s,1,1,0,none,false);");
    if(mirror)for(auto &e:isolated["events"])if(e["kind"]=="arc")e["color"]=1;
    auto fixture=execution::prepare(isolated,false);const auto &s=*fixture.judgments;const auto &o=s.objects.front();
    auto wrong=make({{0,{.73,y}},{200,{.73,y}},{220,{.51,y}},{340,{.51,y}}});wrong["id"]="late-wrong-controller";wrong["finger"]=mirror?"L.index":"R.index";wrong["sources"]={o.id};
    auto late=make({{260,o.point},{340,o.point}});late["id"]="proper-late-controller";late["finger"]=mirror?"R.index":"L.index";late["sources"]={o.id};
    auto input=plan(late);input["contacts"].push_back(wrong);input["report"]=schedule::check(s,input);
    require(input["report"].at("coverage")==1.&&schedule::arc_hand_violations(s,input,input["report"]).size()==1,"A fully scored non-released Arc still rejects the wrong hand in either orientation");
    auto early=schedule::eda::advance_macro_entry(s,late,o,200,0);require(bool(early),"The non-gray control has a real free-prefix early-entry candidate");
    auto manual=input;manual["contacts"][0]=*early;auto rr=schedule::check(s,manual);
    require(rr.at("status")=="valid"&&schedule::arc_hand_violations(s,manual,rr).empty(),"An actual required-hand early entry covers the non-gray Source without weakening E007");
    for(bool integrated:{false,true}){
      auto repaired=integrated?schedule::repair_dye_tracks(s,input,false):schedule::repair_arc_hand_controls(s,input);
      require(repaired["report"]["status"]=="valid"&&schedule::arc_hand_violations(s,repaired,repaired["report"]).empty(),"Production required-hand repair advances a real non-gray first-control entry in both orientations");
      const auto &fixed=repaired["contacts"][0];require(fixed["startMs"].get<double>()<200,"Required-hand repair really advances the previously late physical down");
      for(const auto &k:late["path"]){bool exact=false;for(const auto &q:fixed["path"])if(k==q)exact=true;require(exact,"Non-gray first-control repair preserves every original late-controller knot");}
      require(repaired["report"]["timelineAudit"]["physicalInputConsumptions"]==input["report"]["timelineAudit"]["physicalInputConsumptions"],"Required-hand first-control repair preserves actual physical input consumption");
    }
  }

  // A gray prefix does not exempt the later colored visits of the same Source.
  for(bool mirror:{false,true}){
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(200,1000,.5,.5,s,1,1,0,none,false);arc(200,450,.51,.51,s,1,1,1,none,false);");
    if(mirror)for(auto &e:parsed["events"])if(e["kind"]=="arc")e["color"]=1-e["color"].get<int>();
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;const judgment::Object *blue=nullptr;
    for(const auto &o:s.objects)if(o.kind=="arc"&&o.end==1000)blue=&o;
    require(blue!=nullptr,"Mixed gray/colored Source fixture retains its complete control");
    auto c=make({{900,blue->point},{1040,blue->point}});c["finger"]=mirror?"L.index":"R.index";c["sources"]={blue->id};
    require(bool(schedule::eda::advance_macro_entry(s,c,*blue,400,0)),"The actual gray-prefix visit permits either physical hand");
    require(!schedule::eda::advance_macro_entry(s,c,*blue,800,0),"Separation restores required hand at a later visit of the same Source");
    auto whole=make({{200,blue->point},{1040,blue->point}});whole["finger"]=c["finger"];whole["sources"]=c["sources"];
    auto oi=std::size_t(blue-s.objects.data());
    require(!schedule::eda::route_macro_contact(s,whole,{oi}),"A single released prefix cannot exempt a whole Source calendar");
  }

  // Four real Hold controls can use two ground-sharing Arc indices and two
  // outer middles. The witness stays local to the actual four-control span.
  for(bool mirror:{false,true})for(int invalid=0;invalid<7;++invalid){
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(0,1400,2);hold(0,1400,3);hold(500,"+std::to_string(invalid==4?600:1400)+","+std::to_string(invalid==5?2:1)+");hold(500,"+std::to_string(invalid==4?600:1400)+",4);arc(0,1400,.25,.25,s,"+std::string(invalid==1?"1,1":"0,0")+",0,none,false);arc(0,1400,.75,.75,s,0,0,1,none,false);");
    if(mirror)for(auto &e:parsed["events"]){if(e["kind"]=="hold")e["lane"]=5-e["lane"].get<double>();
      if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;
    auto reflect=[&](Point p){if(mirror)p[0]=1-p[0];return p;};
    auto hand=[&](std::string f){if(mirror)f[0]=f[0]=='L'?'R':'L';return f;};
    json input={{"format","execution-plan/2"},{"contacts",json::array()}};
    for(const auto &entry:std::vector<std::tuple<const char*,double,const char*>>{{"L.index",.25,"shared-left-index"},{"R.index",.75,"shared-right-index"},{"L.middle",invalid==5?.25:-.25,"outer-left-middle"},{invalid==3?"R.thumb":"R.middle",1.25,"outer-right-middle"}}){
      auto [finger,x,id]=entry;bool index=std::string(finger).find("index")!=std::string::npos;
      double start=index?20.:invalid==2?480.:520.,end=index?1400.:invalid==4?600.:invalid==6?1424.:1400.;
      auto c=make({{start,reflect({x,0})},{end,reflect({x,0})}});c["id"]=id;c["finger"]=hand(finger);input["contacts"].push_back(c);
    }
    input["report"]=schedule::check(s,input);auto policy=schedule::finger_policy(s,input,schedule::finger_necessity(s));
    require(policy.at("fingerScopeSupported").get<bool>()==(invalid==0),"Only complete actual four-Hold sharing admits paired middle episodes, with no absent Arc duty, premature activation, asymmetric digit, short proof, shared control or unsupported tail");
    if(invalid==0)require(input["report"]["coverage"]==1.&&input["report"]["physicalContactPeak"]==4&&policy["sameHandGeometryCompliant"]==true&&policy["arcHandAssignment"]["accepted"]==true,"Shared middle admission retains four true controls, full native scoring, hand roles and same-hand geometry in both orientations");
  }

  // A different Source clock and constant floor tail exercise production
  // construction, including mirrored physical roles and untouched real input.
  for(bool mirror:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(-300,2);hold(0,2400,2);hold(0,2400,3);hold(1200,2400,1);hold(1200,2400,4);arc(0,600,.5,-.25,s,1,1,0,none,false);arc(600,1200,-.25,.38,s,1,0,0,none,false);arc(1200,2400,.38,.38,s,0,0,0,none,false);arc(0,600,.5,1.25,s,1,1,1,none,false);arc(600,1200,1.25,.62,s,1,0,1,none,false);arc(1200,2400,.62,.62,s,0,0,1,none,false);");
    if(mirror)for(auto &e:parsed["events"]){if(e["kind"]=="hold"||e["kind"]=="tap")e["lane"]=5-e["lane"].get<double>();if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;json input={{"format","execution-plan/2"},{"contacts",json::array()}};
    auto reflect=[&](Point p){if(mirror)p[0]=1-p[0];return p;};auto hand=[&](std::string f){if(mirror)f[0]=f[0]=='L'?'R':'L';return f;};
    const judgment::Object *tap=nullptr;for(const auto &o:s.objects)if(o.kind=="tap")tap=&o;
    auto down=make({{-300,tap->point},{-292,tap->point}});down["id"]="preserved-real-down";down["finger"]=hand("L.index");down["pressSource"]=tap->id;down["sources"]={tap->id};input["contacts"].push_back(down);
    for(int h=0;h<2;++h){auto c=make({{20,reflect({h?.75:.25,0})},{2420,reflect({h?.75:.25,0})}});c["id"]=h?"seed-right-hold":"seed-left-hold";c["finger"]=hand(h?"R.index":"L.index");
      for(const auto &o:s.objects)if(o.kind=="hold"&&o.time==0&&o.point==reflect({h?.75:.25,0}))c["sources"].push_back(o.id);input["contacts"].push_back(c);
      json path=json::array(),ids=json::array();std::vector<const judgment::Object*> arcs;
      for(const auto &o:s.objects)if(o.kind=="arc"&&schedule::arc_hand_allowed(o,hand(h?"R.thumb":"L.thumb"))){arcs.push_back(&o);ids.push_back(o.id);}
      for(double t=-20;t<=2420;t+=4){const auto *o=arcs.front();for(auto next:arcs)if(next->time<=t)o=next;path.push_back({{"timeMs",t},{"point",s.target(*o,t)}});}
      input["contacts"].push_back({{"id",h?"seed-right-arc":"seed-left-arc"},{"finger",hand(h?"R.thumb":"L.thumb")},{"startMs",-20},{"endMs",2420},{"pressSource",nullptr},{"sources",ids},{"path",path}});
    }
    input["report"]=schedule::check(s,input);schedule::RedRepairPhase repair_phase(input.at("report"));
    auto fixed=schedule::apply_ergonomic_candidates(s,input,schedule::finger_necessity(s));bool constructed=false;
    for(const auto &a:fixed.value("sharedHoldOpeningAudit",json::array()))constructed|=a.value("usedInPlan",false);
    require(constructed&&fixed["report"]["coverage"]==1.&&fixed["report"]["status"]=="valid"&&fixed["fingerPolicy"]["fingerScopeSupported"]==true&&fixed["fingerPolicy"]["sameHandGeometryCompliant"]==true,"Production construction uses Source clocks to share the two inner Holds and earn both outer Holds in either orientation");
    require(fixed["report"]["physicalContactPeak"]==input["report"]["physicalContactPeak"]&&fixed["report"]["timelineAudit"]["physicalInputConsumptions"]==input["report"]["timelineAudit"]["physicalInputConsumptions"],"The shared Source constructor preserves physical peak and the exact pre-existing real input ledger");
  }

  // A scored Hold tail must not keep a thumb pinned after its last real
  // obligation. A later required tick still forbids the shortened candidate.
  for(bool mirror:{false,true})for(bool later_tick:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,271,4);(-100,2);arc(0,1400,.5,.5,s,.7,.7,0,none,false);arc(1400,1600,.5,0,s,.7,1,0,none,false);arc(1600,2000,0,0,s,1,1,0,none,false);arc(0,2000,-.25,-.25,s,0,0,1,none,false);hold(1000,"+std::to_string(later_tick?1900:1554)+",4);");
    if(mirror)for(auto &e:parsed["events"]){if(e["kind"]=="hold"||e["kind"]=="tap")e["lane"]=5-e["lane"].get<double>();if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;json input={{"format","execution-plan/2"},{"contacts",json::array()}};const judgment::Object *hold=nullptr,*tap=nullptr;
    for(const auto &o:s.objects){if(o.kind=="hold")hold=&o;if(o.kind=="tap")tap=&o;}
    auto press=make({{-100,tap->point},{-92,tap->point}});press["id"]="tail-preserved-real-down";press["finger"]=mirror?"R.index":"L.index";press["pressSource"]=tap->id;press["sources"]={tap->id};input["contacts"].push_back(press);
    for(const std::string finger:{"L.index","R.index"}){std::vector<const judgment::Object*> arcs;json ids=json::array(),path=json::array();for(const auto &o:s.objects)if(o.kind=="arc"&&schedule::arc_hand_allowed(o,finger)){arcs.push_back(&o);ids.push_back(o.id);}
      for(double t=-20;t<=2020;t+=4){const auto *o=arcs.front();for(auto next:arcs)if(next->time<=t)o=next;path.push_back({{"timeMs",t},{"point",s.target(*o,t)}});}
      input["contacts"].push_back({{"id","tail-carrier-"+finger},{"finger",finger},{"startMs",-20},{"endMs",2020},{"pressSource",nullptr},{"sources",ids},{"path",path}});
    }
    input["report"]=schedule::check(s,input);schedule::RedRepairPhase red(input.at("report"));auto fixed=schedule::apply_ergonomic_candidates(s,input,schedule::finger_necessity(s));bool trimmed=false;
    for(const auto &a:fixed.value("certifiedHoldCompletionAudit",json::array()))if(a.value("applied",false)&&a.at("source")==hold->id&&a.value("endMs",hold->end)<hold->end)trimmed=true;
    require(trimmed==!later_tick,"Only a complete scored Hold window permits a Source-derived short tail; a later genuine tick prevents that construction in both orientations");
    if(!later_tick){require(fixed["report"]["status"]=="valid"&&fixed["report"]["coverage"]==1.&&fixed["fingerPolicy"]["fingerScopeSupported"]==true&&fixed["fingerPolicy"]["sameHandGeometryCompliant"]==true,"The shortened Hold retains complete native scoring, original Source Scope and original same-hand geometry");
      require(fixed["report"]["timelineAudit"]["physicalInputConsumptions"]==input["report"]["timelineAudit"]["physicalInputConsumptions"],"A real required Hold tail preserves every earlier physical input clock and owner");
      for(const auto &c:fixed["contacts"])if(c.value("method","")=="certified-hold-completion")require(c["endMs"].get<double>()-c["startMs"].get<double>()>=150,"The actual shortened extra episode retains the original sustained span");}
  }

  // Stopped SV can show an already scored Arc during a later pure Sky.
  // The Sky needs an exclusive real input point; a genuinely scored Arc
  // responsibility on that same short episode must never be discarded.
  for(bool mirror:{false,true})for(bool genuine_duty:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,400,.3,.3,s,1,1,0,none,false);timing(400,0,4);timinggroup(){timing(0,150,4);arc(500,500,.4,.4,s,1,1,3,none,false);arc(900,1000,.8,.6,s,1,0,0,none,false);arc(1000,1200,.6,.6,s,0,0,0,none,false);};");
    if(mirror)for(auto &e:parsed["events"])if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();if(e["color"]!=3)e["color"]=1-e["color"].get<int>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;const judgment::Object *past=nullptr,*sky=nullptr;std::vector<const judgment::Object*> future;
    for(const auto &o:s.objects){if(o.kind=="arc"&&o.time==0)past=&o;if(o.kind=="sky")sky=&o;if(o.kind=="arc"&&o.time>=900)future.push_back(&o);}
    auto first=make({{-20,past->point},{genuine_duty?88.:424.,past->point}});first["id"]="sv-old-scored-control";first["finger"]=mirror?"R.index":"L.index";first["sources"]={past->id};
    auto down=make({{500,past->point},{508,past->point}});down["id"]="sv-pure-sky";down["finger"]=first["finger"];down["pressSource"]=sky->id;down["sources"]={sky->id};
    json path=json::array(),ids=json::array();for(auto o:future)ids.push_back(o->id);for(double t=880;t<=1220;t+=4){const auto *o=future.front();for(auto next:future)if(next->time<=t)o=next;path.push_back({{"timeMs",t},{"point",s.target(*o,t)}});}
    auto input=plan(first);input["contacts"].push_back(down);input["contacts"].push_back({{"id","sv-future-control"},{"finger",first["finger"]},{"startMs",880},{"endMs",1220},{"pressSource",nullptr},{"sources",ids},{"path",path}});input["report"]=schedule::check(s,input);
    bool blocked=false,actual_old_duty=false;for(const auto &e:input["report"]["issues"])blocked|=e["rule"]=="E006";for(const auto &h:input["report"]["judgmentHits"])if(h["contact"]==down["id"]&&h["source"]==past->id)actual_old_duty=true;
    require(blocked&&actual_old_duty==genuine_duty,"The SV fixture contains a real native cooldown and accurately distinguishes a scored old Arc duty");
    json audit=json::array();int proposals=0;auto fixed=schedule::eda::propose_acquisition_eco(s,input,audit,proposals);
    require(bool(fixed)==!genuine_duty,"Only an actually pure discrete input can avoid an unserved post-tail acquisition; real continuous scores remain protected in both orientations");
    if(fixed){require(fixed->at("report")["status"]=="valid"&&fixed->at("report")["coverage"]==1.&&fixed->at("report")["physicalContactPeak"]==input["report"]["physicalContactPeak"],"Source-window input placement clears actual cooldown without a larger physical peak");
      require(fixed->at("report")["timelineAudit"]["physicalInputConsumptions"]==input["report"]["timelineAudit"]["physicalInputConsumptions"],"Exclusive Sky placement preserves the exact real input identity and timestamp");
      for(std::size_t i:{std::size_t(0),std::size_t(2)})require(fixed->at("contacts")[i]==input["contacts"][i],"Both authored Arc controller paths and every physical clock remain unchanged");}
  }

  // One wrong hand/color pair can contain independently repairable scoring
  // episodes. Clearing the first episode leaves the public E007 count at1.
  // The internal actual-event ledger must nevertheless retain that progress.
  // The two scored episodes are colored. A genuine scored gray pair in
  // their gap resets the first owner so the second episode stays independent.
  auto repeated=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(200,300,.5,.5,s,1,1,0,none,false);arc(600,700,.5,.5,s,1,1,0,none,false);arc(350,450,.51,.51,s,1,1,0,none,false);arc(350,450,.52,.52,s,1,1,1,none,false);");
  json left_checkpoint;
  for(bool flip:{false,true}){
    auto input=repeated;if(flip)for(auto &e:input["events"])if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}
    auto fixture=execution::prepare(input,false);
    auto idle=make({{1,{-1,y}},{6,{-.5,y}},{1020,{-.5,y}}});idle["id"]="proper-idle";
    auto peer=make({{0,{.73,y}},{200,{.73,y}},{220,{.51,y}},{300,{.73,y}},{600,{.73,y}},{620,{.51,y}},{700,{.73,y}},{1020,{.73,y}}});peer["id"]="older-peer";peer["finger"]="R.index";
    if(flip)for(auto *c:{&idle,&peer}){(*c)["finger"]=c->at("finger")=="L.index"?"R.index":"L.index";for(auto &k:(*c)["path"])k["point"][0]=1-k["point"][0].get<double>();}
    for(const auto &o:fixture.judgments->objects)if(o.kind=="arc"){auto &c=int(o.arc.color)==(flip?1:0)?idle:peer;c["sources"].push_back(o.id);}
    auto before=plan(idle);before["contacts"].push_back(peer);before["report"]=schedule::check(*fixture.judgments,before);
    require(before["report"]["coverage"]==1&&schedule::arc_hand_violations(*fixture.judgments,before,before["report"]).size()==1,"Repeated episodes initially collapse to one public hand/color issue");
    bool native_reset=false;int gray_hits=0;
    for(const auto &e:before["report"]["timelineAudit"]["dye"])if(e["kind"]=="proximity-release"&&e["timeMs"]==350)native_reset=true;
    for(const auto &h:before["report"]["judgmentHits"])if(h.value("nativeColorReleased",false))++gray_hits;
    require(native_reset&&gray_hits==2,"Independent episodes have a real native dye release and two actual gray shared judgments");
    auto partial=before;const judgment::Object *first_blue=nullptr;
    for(const auto &o:fixture.judgments->objects)if(o.kind=="arc"&&o.time==200&&schedule::arc_hand_allowed(o,idle["finger"]))first_blue=&o;
    require(first_blue!=nullptr,"Partial ledger regression has a real first blue Source");
    auto first_path=make({{1,idle["path"].front()["point"].get<Point>()},{6,idle["path"][1]["point"].get<Point>()},{180,first_blue->point},{250,first_blue->point},{280,idle["path"].back()["point"].get<Point>()},{1020,idle["path"].back()["point"].get<Point>()}});
    first_path["id"]=idle["id"];first_path["finger"]=idle["finger"];first_path["sources"]=idle["sources"];partial["contacts"][0]=first_path;partial["report"]=schedule::check(*fixture.judgments,partial);
    std::set<std::string> partial_hits;for(const auto &h:partial["report"]["judgmentHits"])partial_hits.insert(h["judgment"]);
    require(partial["report"]["coverage"]==1&&schedule::arc_hand_violations(*fixture.judgments,partial,partial["report"]).size()==1&&schedule::actual_arc_hand_event_count(*fixture.judgments,partial,partial["report"])<schedule::actual_arc_hand_event_count(*fixture.judgments,before,before["report"]),"One real wrong-hand episode is removed while the public E007 pair remains unresolved");
    require(schedule::preserves_actual_arc_hand_events(*fixture.judgments,before,before["report"],partial,partial["report"])&&schedule::replay_repair_progress(before["report"],partial["report"],partial_hits,false)&&schedule::replay_repair_progress(before["report"],partial["report"],partial_hits,false,true),"Independent actual-event proof admits genuine progress when E007's remaining first Source representative changes in either orientation");
    auto repaired=schedule::repair_arc_hand_controls(*fixture.judgments,before);bool partial_event_progress=false;
    for(const auto &a:repaired["arcHandRepairAudit"])if(a.contains("wrongHandEventsBefore")){
      require(a["wrongHandEventsAfter"].get<int>()<a["wrongHandEventsBefore"].get<int>(),"Every retained hand repair removes actual wrong-hand events");
      partial_event_progress|=a["before"]==a["after"];
    }
    require(partial_event_progress&&repaired["report"]["status"]=="valid"&&schedule::arc_hand_violations(*fixture.judgments,repaired,repaired["report"]).empty(),"Compose independent event corrections without relaxing the final zero-E007 gate in either orientation");
    require(schedule::measure_route_motion(repaired)["peakSpeed"].get<double>()<=schedule::measure_route_motion(before)["peakSpeed"].get<double>()+1e-7,"Partial hand-event repair cannot increase an already excessive peak");
    if(!flip)left_checkpoint=repaired;else for(std::size_t i=0;i<repaired["contacts"].size();++i){
      const auto &a=left_checkpoint["contacts"][i],&b=repaired["contacts"][i];
      require(a["startMs"]==b["startMs"]&&a["endMs"]==b["endMs"]&&a["path"].size()==b["path"].size(),"Hand-event composition preserves reflected clocks and knot topology");
      for(std::size_t j=0;j<a["path"].size();++j){const auto &x=a["path"][j],&z=b["path"][j];double expected=1-x["point"][0].get<double>(),actual=z["point"][0];
        require(x["timeMs"]==z["timeMs"]&&x["point"][1]==z["point"][1]&&std::abs(expected-actual)<=8*std::numeric_limits<double>::epsilon()*std::max({1.,std::abs(expected),std::abs(actual)}),"Actual partial hand-event repair is mirror symmetric within arithmetic roundoff");
      }
    }
  }

  // Two independent post-gray forks. In one orientation native priority can
  // choose the correct color while still reporting a true ambiguity: zero
  // E007 must not suppress construction. Both forks need the same loop.
  auto forks=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(100,500,.5,-.25,s,1,1,0,none,false);arc(100,500,.5,1,s,1,1,1,none,false);arc(1100,1500,.5,-.25,s,1,1,0,none,false);arc(1100,1500,.5,1,s,1,1,1,none,false);");
  json exclusive_original;bool ambiguity_without_hand_error=false;
  for(bool real_input:{false,true})for(double tail_slack:{40.,0.})for(bool flip:{false,true}){
    auto input=forks;
    if(real_input){auto taps=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(40,3);(1040,3);");for(const auto &e:taps["events"])if(e["kind"]=="tap")input["events"].push_back(e);}
    if(flip)for(auto &e:input["events"]){if(e["kind"]=="tap")e["lane"]=5-e["lane"].get<double>();if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}}
    auto fixture=execution::prepare(input,false);json before={{"format","execution-plan/2"},{"contacts",json::array()}};
    for(const auto &o:fixture.judgments->objects)if(o.kind=="arc"){
      bool older=int(o.arc.color)==(flip?0:1);double head=o.time,tail=o.end;
      auto first=fixture.judgments->target(o,head),last=fixture.judgments->target(o,tail);
      auto c=older?make({{head-60,first},{head+20,first},{tail,last},{tail+40,last}}):make({{head-20,first},{head,first},{tail,last},{tail+40,last}});
      c["id"]=(older?"older-":"proper-")+std::to_string(int(head));c["finger"]=schedule::required_arc_hand(int(o.arc.color))+".index";c["sources"]={o.id};
      if(tail_slack==0){c["path"].erase(std::prev(c["path"].end()));c["endMs"]=tail;}
      if(older&&real_input){const judgment::Object *tap=nullptr;for(const auto &q:fixture.judgments->objects)if(q.kind=="tap"&&q.time==head-60)tap=&q;
        require(tap!=nullptr,"Input-carry clearance fixture has an actual scoring down");c["pressSource"]=tap->id;c["sources"].push_back(tap->id);c["path"][0]["point"]=tap->point;c["path"].insert(std::next(c["path"].begin()),json{{"timeMs",head-52},{"point",tap->point}});
      }
      before["contacts"].push_back(c);
      if(older){auto wrong=std::find_if(fixture.judgments->objects.begin(),fixture.judgments->objects.end(),[&](const auto &peer){return peer.kind=="arc"&&peer.time==o.time&&peer.arc.color!=o.arc.color;});
        require(wrong!=fixture.judgments->objects.end()&&schedule::eda::macro_translations(*fixture.judgments,c,*wrong,{}).empty(),"Exclusive construction cannot follow the opposite-color Source along its wrong actual owner");}
    }
    std::sort(before["contacts"].begin(),before["contacts"].end(),[](const json &a,const json &b){return a.at("id")<b.at("id");});
    before["report"]=schedule::check(*fixture.judgments,before);
    if(before["report"]["timelineAudit"]["ambiguities"].size()!=2)std::cerr<<json{{"forkBaselineMirror",flip},{"coverage",before["report"]["coverage"]},{"issues",before["report"]["issues"]},{"ambiguities",before["report"]["timelineAudit"]["ambiguities"]},{"dye",before["report"]["timelineAudit"]["dye"]}}.dump()<<'\n';
    require(before["report"]["timelineAudit"]["ambiguities"].size()==2,"Fresh forks expose two independent actual acquisition ambiguities; score coverage can differ with actual native priority");
    ambiguity_without_hand_error|=schedule::actual_arc_hand_event_count(*fixture.judgments,before,before["report"])==0;
    auto repaired=schedule::repair_dye_tracks(*fixture.judgments,before,true);
    if(repaired["report"]["status"]!="valid"||!repaired["report"]["timelineAudit"]["ambiguities"].empty())std::cerr<<json{{"exclusiveMirror",flip},{"issues",repaired["report"]["issues"]},{"ambiguities",repaired["report"]["timelineAudit"]["ambiguities"]},{"audit",repaired["continuityRepairAudit"]},{"repairs",repaired["replayRepairs"]}}.dump()<<'\n';
    require(repaired["report"]["status"]=="valid"&&repaired["report"]["coverage"]==1&&repaired["report"]["timelineAudit"]["ambiguities"].empty(),"Production Source-window construction clears both acquisition packets in both orientations");
    int corrected=0;
    for(const auto &step:repaired["continuityRepairAudit"])if(step.value("method",std::string())=="SourceWindowExclusiveCurve"&&step.value("status",std::string())=="replay-admissible"){
      ++corrected;require(step["phaseVariants"].size()==1&&step["relativeProbes"].empty(),"Red repair uses nominal replay rather than unrelated endpoint and global perturbation hard gates");
    }
    require(corrected==2||(repaired.value("jointPlannerAudit",json::object()).value("acceptedActions",0)>=1&&corrected+repaired["jointPlannerAudit"]["constraintsBefore"].get<int>()-repaired["jointPlannerAudit"]["constraintsAfter"].get<int>()>=2),"Independent acquisition repairs compose through the joint planner or legacy Source-window loop");
    require(schedule::review_route_motion(repaired)["yellowLineClear"].get<bool>()&&schedule::measure_route_motion(repaired)["peakSpeed"].get<double>()<=schedule::measure_route_motion(before)["peakSpeed"].get<double>()+1e-7,"Source clearance retains executable motion and never raises the old peak");
    for(const auto &c:repaired["contacts"])if(c.contains("sourceWindowExclusive")){
      auto detail=c["sourceWindowExclusive"];const judgment::Object *own=nullptr;for(const auto &o:fixture.judgments->objects)if(o.id==detail["source"])own=&o;
      require(own&&schedule::arc_hand_allowed(*own,c["finger"]),"The actual proper hand owns the entire translated Source shape");
      if(detail.value("construction",std::string())=="whole-contact-translation"){
        auto original=std::find_if(before["contacts"].begin(),before["contacts"].end(),[&](const json &q){return q.at("id")==c.at("id");});
        require(original!=before["contacts"].end()&&original->at("path").size()==c.at("path").size()&&original->at("startMs")==c.at("startMs")&&original->at("endMs")==c.at("endMs"),"Whole-contact clearance retains every original clock and knot");
        auto delta=detail.at("offset").get<Point>();for(std::size_t k=0;k<c.at("path").size();++k){const auto &a=original->at("path")[k],&b=c.at("path")[k];require(a.at("timeMs")==b.at("timeMs")&&std::abs(a.at("point")[0].get<double>()+delta[0]-b.at("point")[0].get<double>())<1e-12&&std::abs(a.at("point")[1].get<double>()+delta[1]-b.at("point")[1].get<double>())<1e-12,"All original normal shapes and real input placements undergo only the derived constant translation");}
      }else{
        auto a=schedule::stage2_util::path_at(c,own->time),b=schedule::stage2_util::path_at(c,own->end),u=fixture.judgments->target(*own,own->time),v=fixture.judgments->target(*own,own->end);
        require(std::abs((b[0]-a[0])-(v[0]-u[0]))<1e-12&&std::abs((b[1]-a[1])-(v[1]-u[1]))<1e-12,"Normal Source amplitude and shape survive clearance instead of stationary simplification");
      }
    }
    if(!flip)exclusive_original=repaired;else for(std::size_t i=0;i<repaired["contacts"].size();++i){
      const auto &a=exclusive_original["contacts"][i],&b=repaired["contacts"][i];require(a["startMs"]==b["startMs"]&&a["endMs"]==b["endMs"]&&a["path"].size()==b["path"].size(),"Independent Source clearance has reflected clocks and knot topology");
      for(std::size_t j=0;j<a["path"].size();++j){const auto &x=a["path"][j],&z=b["path"][j];require(x["timeMs"]==z["timeMs"]&&x["point"][1]==z["point"][1]&&std::abs(1-x["point"][0].get<double>()-z["point"][0].get<double>())<=8*std::numeric_limits<double>::epsilon(),"Complete production Source clearance is mirror symmetric within arithmetic roundoff");}
    }
  }
  require(ambiguity_without_hand_error,"The Source repair regression includes a genuine ambiguity-only zeroE007 baseline");
  auto overlap=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(100,500,.5,-.25,s,1,1,0,none,false);arc(100,500,.5,1,s,1,1,1,none,false);arc(200,300,.75,.8,s,.8,.9,1,none,false);"),false);
  std::vector<std::size_t> same_hand;const judgment::Object *own=nullptr;
  for(std::size_t i=0;i<overlap.judgments->objects.size();++i){const auto &o=overlap.judgments->objects[i];if(o.kind=="arc"&&o.arc.color==1){same_hand.push_back(i);if(o.time==100)own=&o;}}
  auto occupied=make({{40,{.5,y}},{120,{.5,y}},{500,{1,y}},{540,{1,y}}});occupied["finger"]="R.index";
  require(own&&schedule::eda::macro_translations(*overlap.judgments,occupied,*own,same_hand).empty(),"Another overlapping normal Source duty blocks replacement rather than being flattened by acquisition repair");

  // A shareable extra Arc can overlap either of two Holds without making the
  // three spatially separated Holds one two-finger control. Its calendar cuts
  // must not erase their longer, Source-derived ergonomic support.
  auto subset_holds=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(0,2200,1);hold(200,2400,2);hold(400,2600,3);");
  for(bool flip:{false,true})for(int arc_case:{0,1,2})for(int hold_count:{3,4}){
    auto parsed=subset_holds;
    if(hold_count==4){auto more=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(600,2800,4);");for(auto e:more["events"])if(e["kind"]=="hold")parsed["events"].push_back(e);}
    if(arc_case){auto arcs=parse_aff(arc_case==1?"AudioOffset:0\n-\ntiming(0,150,4);arc(900,1000,0,0,s,0,0,0,none,false);":"AudioOffset:0\n-\ntiming(0,150,4);arc(900,950,0,0,s,0,0,0,none,false);arc(950,1000,0,0,s,0,0,0,none,false);");
      for(auto e:arcs["events"])if(e["kind"]=="arc")parsed["events"].push_back(e);}
    if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<double>();
      if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}}
    auto fixture=execution::prepare(parsed,false);auto necessity=schedule::finger_necessity(*fixture.judgments);
    std::set<std::string> holds;for(const auto &o:fixture.judgments->objects)if(o.kind=="hold")holds.insert(o.id);
    bool supported=false,long_three=false;
    for(const auto &proof:necessity.certificates)if(proof.at("kind")=="ergonomic-sustained-overlap"&&proof.at("basis")=="ergonomic"&&
        proof.at("minimumDistinctFingers")==hold_count&&proof.at("startMs").get<double>()<=(hold_count==3?400:600)&&proof.at("endMs").get<double>()>=2200){
      std::set<std::string> ids;for(const auto &id:proof.at("continuousSources"))ids.insert(id);
      supported|=std::includes(ids.begin(),ids.end(),holds.begin(),holds.end());
    }
    for(const auto &proof:necessity.certificates)if(proof.at("kind")=="ergonomic-sustained-overlap"&&proof.at("basis")=="ergonomic"&&
        proof.at("minimumDistinctFingers")==3&&proof.at("startMs").get<double>()<=400&&proof.at("endMs").get<double>()>=2200)long_three=true;
    require(supported,"A compatible extra Source and its splitting cannot erase separated three/four-Hold ergonomic support in either orientation");
    require(long_three,"A later fourth control preserves the longer three-control ergonomic witness");
    for(const auto &proof:necessity.certificates)if(proof.contains("supportMethod"))for(const auto &existing:necessity.certificates)
      if(!existing.contains("supportMethod")&&existing.at("kind")=="ergonomic-sustained-overlap"&&
          existing.at("minimumDistinctFingers").get<int>()>=proof.at("minimumDistinctFingers").get<int>()&&
          existing.at("startMs").get<double>()<=proof.at("startMs").get<double>()&&existing.at("endMs").get<double>()>=proof.at("endMs").get<double>())
        require(!std::all_of(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),[&](const json &id){return std::find(existing.at("continuousSources").begin(),existing.at("continuousSources").end(),id)!=existing.at("continuousSources").end();}),"An existing complete stronger witness must not flood the finite physical search with redundant subset proofs");
  }
  auto compatible_three=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(0,2200,1);hold(200,2400,2);arc(400,2300,0,0,s,0,0,0,none,false);"),false);
  for(const auto &proof:schedule::finger_necessity(*compatible_three.judgments).certificates)
    require(proof.value("supportMethod","")!="continuous-separated-source-subset","Three overlapping objects alone do not establish separated three-control support");
  for(bool flip:{false,true})for(int hold_count:{3,4}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff(std::string("AudioOffset:0\n-\ntiming(0,150,4);hold(300,900,1);hold(300,900,2);hold(300,900,3);")+(hold_count==4?"hold(300,900,4);":""));
    if(flip)for(auto &e:parsed["events"])if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<double>();
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;
    json seed={{"format","execution-plan/2"},{"contacts",json::array()}};seed["report"]=schedule::check(s,seed);
    auto fixed=schedule::apply_ergonomic_candidates(s,seed,schedule::finger_necessity(s));
    require(schedule::check(s,fixed).at("coverage")==1.&&fixed.at("fingerPolicy").at("fingerScopeSupported")==true,"Complete three/four-Hold ergonomic groups really activate and earn every judgment with admitted fingers in both orientations");
    for(const auto &c:fixed.at("contacts")){require(c.at("startMs").get<double>()>=300&&c.at("startMs").get<double>()<900,"Generated ergonomic Hold candidates down while the real Hold is present");
      for(const auto &k:c.at("path"))require(k.at("timeMs").get<double>()>=c.at("startMs").get<double>()&&k.at("timeMs").get<double>()<=c.at("endMs").get<double>(),"Hold onset adjustment keeps every motion knot inside the actual episode");}
  }
  for(bool flip:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(100,200,.2,.3,s,1,1,0,none,false);(300,4);");
    if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1;}
      if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;auto necessity=schedule::finger_necessity(s);
    require(necessity.certificates.empty(),"A single ordinary Arc supplies no extra-finger proof");
    const auto &tap=*std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="tap";});
    auto down=make({{tap.time,tap.point},{tap.time+8,tap.point}});down["finger"]=flip?"L.index":"R.index";down["pressSource"]=tap.id;down["sources"]={tap.id};
    auto seed=plan(down);seed["report"]=schedule::check(s,seed);
    auto fixed=schedule::certified_arc_carriers(s,seed,necessity);
    require(schedule::check(s,fixed).at("coverage")==1.&&fixed.at("fingerPolicy").at("fingerScopeSupported")==true,"An actual free index window repairs an ordinary Arc without an extra-finger certificate");
    for(const auto &c:fixed.at("contacts"))require(c.at("finger")=="L.index"||c.at("finger")=="R.index","Certificate-free continuous repair adds only real base-index episodes");
  }
  for(bool flip:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(100,200,.2,.3,s,1,1,0,none,false);arc(200,700,.3,.8,s,1,1,0,none,false);(1200,4);");
    if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1;}
      if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;
    const auto &tap=*std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="tap";});
    auto down=make({{tap.time,tap.point},{tap.time+8,tap.point}});down["finger"]=flip?"L.index":"R.index";down["pressSource"]=tap.id;down["sources"]={tap.id};
    auto seed=plan(down);seed["report"]=schedule::check(s,seed);auto fixed=schedule::certified_arc_carriers(s,seed,schedule::finger_necessity(s));
    for(const auto &h:fixed.at("report").at("judgmentHits"))require(h.at("source")!=s.objects.front().id,"A short isolated hit cannot reserve an up whose cooldown blocks an unresolved connected continuation in either orientation");
  }
  for(bool flip:{false,true})for(bool one_long_source:{false,true})for(bool unrelated_packet:{false,true}){
    schedule::WorkOperation operation;
    std::string aff=one_long_source?"AudioOffset:0\n-\ntiming(0,150,4);arc(100,1000,.2,.3,s,1,1,0,none,false);(1200,4);":
      "AudioOffset:0\n-\ntiming(0,150,4);arc(100,200,.2,.3,s,1,1,0,none,false);arc(400,500,.7,.8,s,1,1,1,none,false);(800,4);";
    if(unrelated_packet)aff+="(2000,1);(2000,2);(2000,4);";auto parsed=parse_aff(aff);
    if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
      if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;auto necessity=schedule::finger_necessity(s);
    const auto &tap=*std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="tap";});
    auto down=make({{tap.time,tap.point},{tap.time+8,tap.point}});down["finger"]=flip?"L.index":"R.index";down["pressSource"]=tap.id;down["sources"]={tap.id};
    auto seed=plan(down);seed["report"]=schedule::check(s,seed);const auto checks=schedule::work_usage.replayChecks;
    auto fixed=schedule::certified_arc_carriers(s,seed,necessity);
    require(necessity.certificates.empty()==!unrelated_packet&&fixed.at("contacts")==seed.at("contacts")&&schedule::work_usage.replayChecks==checks,"A many-Source or many-judgment uncertified itinerary retains its original closure contacts and budget even with a packet certificate elsewhere, in both orientations");
  }
  for(bool flip:{false,true}){
    schedule::WorkOperation operation;
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,2000,0,0,s,1,1,0,none,false);hold(200,1700,3);arc(500,1400,1,1,s,1,1,1,none,false);");
    if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
      if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;
    const auto &blue=*std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="arc"&&o.time==0;});
    const auto &hold=*std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="hold"&&o.time==200;});
    auto arc=make({{0,blue.point},{2000,blue.point}});arc["id"]="existing-arc";arc["finger"]=flip?"R.index":"L.index";arc["sources"]={blue.id};
    auto ground=make({{220,hold.point},{1700,hold.point}});ground["id"]="existing-hold";ground["finger"]=flip?"L.index":"R.index";ground["sources"]={hold.id};
    auto seed=plan(arc);seed["contacts"].push_back(ground);seed["report"]=schedule::check(s,seed);
    auto fixed=schedule::apply_ergonomic_candidates(s,seed,schedule::finger_necessity(s));
    require(schedule::check(s,fixed).at("coverage")==1.&&fixed.at("fingerPolicy").at("fingerScopeSupported")==true&&fixed.at("fingerPolicy").at("arcHandAssignment").at("accepted")==true,"Flexible Hold completion and fixed-hand missing Arcs retain complete independently replayed coverage in both orientations");
  }
  // An eight-ms real Hold activation can hand all its score windows to an
  // existing index. Admission must identify the causal down, without using
  // the episode's declared Source list as evidence.
  for(bool flip:{false,true})for(int invalid=0;invalid<8;++invalid){
    schedule::WorkOperation operation;
    auto parsed=parse_aff(invalid==7?"AudioOffset:0\n-\ntiming(0,60,4);hold(300,900,4);":
      "AudioOffset:0\n-\ntiming(0,60,4);hold(300,900,1);hold(300,900,2);hold(300,900,4);");
    if(flip)for(auto &e:parsed["events"])if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<double>();
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;
    auto reflect=[&](Point p){if(flip)p[0]=1-p[0];return p;};
    const auto target=reflect({1.25,0}),peer=reflect({.25,0}),left=reflect({-.25,0});
    auto a=make({{320,left},{900,left}});a["id"]="activation-left-index";a["finger"]=flip?"R.index":"L.index";
    auto b=make({{320,peer},{500,peer},{600,target},{900,target}});b["id"]="activation-handoff-index";b["finger"]=flip?"L.index":"R.index";
    if(invalid==4||invalid==6)b=make({{invalid==4?310.:320.,target},{500,peer},{600,target},{900,target}}),b["id"]="activation-handoff-index",b["finger"]=flip?"L.index":"R.index";
    if(invalid==5)b=make({{320,peer},{900,peer}}),b["id"]="activation-handoff-index",b["finger"]=flip?"L.index":"R.index";
    double down=invalid==1?290.:invalid==2?920.:320.;auto q=target;if(invalid==3)q[0]+=flip?-.4:.4;
    auto extra=make({{down,q},{down+8,q}});extra["id"]="actual-short-activation";extra["finger"]=flip?"L.thumb":"R.thumb";
    auto input=plan(a);input["contacts"].push_back(b);input["contacts"].push_back(extra);input["report"]=schedule::check(s,input);
    auto admission=schedule::finger_policy(s,input,schedule::finger_necessity(s));
    const auto &episode=admission.at("extraEpisodes").front();
    require(admission.at("fingerScopeSupported").get<bool>()==(invalid==0),"Only a unique first in-range actual Hold down with later real handoff scores and Source proof admits a short extra episode, in both orientations");
    require(!episode.at("holdActivationSources").empty()==(invalid==0||invalid==7),"Premature, late, outside, redundant, tied or unscored downs cannot invent Hold activation evidence");
    require(input.at("report").at("timelineAudit").at("physicalInputConsumptions").empty(),"Short Hold activation never fabricates a Tap/Sky physical consumption");
  }
  // One continuous carrier keeps its original three-control prefix and both
  // adjacent four-control witnesses. An actual gap between witnesses still
  // rejects a fourth physical contact; their quota spans are never bridged.
  for(bool flip:{false,true})for(bool tail_supported:{false,true}){
    schedule::WorkOperation operation;
    std::string aff="AudioOffset:0\n-\ntiming(0,150,4);hold(0,1000,2);hold(300,600,3);arc(0,300,.2,.2,s,1,1,0,none,false);arc(300,1000,.2,.2,s,1,1,0,none,false);arc(0,1000,.8,.8,s,1,1,1,none,false);";
    aff+=tail_supported?"hold(600,1000,3);":"hold(750,1000,3);";auto parsed=parse_aff(aff);
    if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<double>();
      if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;auto reflect=[&](Point p){if(flip)p[0]=1-p[0];return p;};
    auto blue=make({{-24,reflect({.2,y})},{1024,reflect({.2,y})}});blue["id"]="adjacent-blue-carrier";blue["finger"]=flip?"R.thumb":"L.thumb";
    auto red=make({{-24,reflect({.8,y})},{1024,reflect({.8,y})}});red["id"]="adjacent-red-carrier";red["finger"]=flip?"L.thumb":"R.thumb";
    for(const auto &o:s.objects)if(o.kind=="arc")(schedule::arc_hand_allowed(o,blue["finger"])?blue:red)["sources"].push_back(o.id);
    auto first=make({{20,reflect({.25,0})},{1024,reflect({.25,0})}});first["id"]="adjacent-first-hold";first["finger"]=flip?"R.index":"L.index";
    auto middle=make({{320,reflect({.75,0})},{624,reflect({.75,0})}});middle["id"]="adjacent-middle-hold";middle["finger"]=flip?"L.index":"R.index";
    auto tail=make({{tail_supported?644.:770.,reflect({.75,0})},{1024,reflect({.75,0})}});tail["id"]="adjacent-tail-hold";tail["finger"]=flip?"L.index":"R.index";
    auto input=plan(blue);for(const auto &c:{red,first,middle,tail})input["contacts"].push_back(c);input["report"]=schedule::check(s,input);
    if(!tail_supported){auto gap=make({{644,reflect({.75,0})},{724,reflect({.75,0})}});gap["id"]="unsupported-quota-gap";gap["finger"]=tail["finger"];input["contacts"].push_back(gap);input["report"]=schedule::check(s,input);}
    auto policy=schedule::finger_policy(s,input,schedule::finger_necessity(s));
    require(input.at("report").at("coverage")==1.&&input.at("report").at("physicalContactPeak")==4,"Adjacent Source quota fixture really scores its obligations with a four-contact tail");
    require(policy.at("fingerScopeSupported").get<bool>()==tail_supported,"Actual Source-bound adjacent quota witnesses cover their own spans, while an unsupported fourth-contact tail remains rejected in both orientations");
  }
  // A real, certified color carrier can finish its connected successor by
  // retaining the same down and its entire old path. Other real downs keep
  // their calendar, and an unrelated or unproved carrier is not borrowed.
  for(bool flip:{false,true})for(int mode=0;mode<5;++mode){
    schedule::WorkOperation operation;
    std::string aff="AudioOffset:0\n-\ntiming(0,150,4);(-100,2);arc(0,1200,.1,.1,s,1,1,0,none,false);arc(0,600,.9,.9,s,1,1,1,none,false);";
    aff+=mode==1?"arc(600,1200,.6,.5,s,1,1,1,none,false);":mode==4?"arc(600,900,.9,.7,s,1,1,1,none,false);arc(900,1200,.7,.5,s,1,1,1,none,false);":"arc(600,1200,.9,.5,s,1,1,1,none,false);";
    if(mode!=3)aff+="hold(0,1200,2);hold(0,1200,3);";if(mode==2)aff+="(900,3);";
    auto parsed=parse_aff(aff);if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
      if(e["kind"]=="hold"||e["kind"]=="tap")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;auto reflect=[&](Point p){if(flip)p[0]=1-p[0];return p;};
    const auto &tap=*std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="tap"&&o.time==-100;});
    const auto &root=*std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.kind=="arc"&&o.end==600;});
    auto opening=make({{-100,tap.point},{-92,tap.point}});opening["id"]="retained-opening";opening["finger"]=flip?"R.index":"L.index";opening["sources"]={tap.id};opening["pressSource"]=tap.id;
    auto left=make({{20,reflect({.25,0})},{1224,reflect({.25,0})}});left["id"]="fixed-left-hold";left["finger"]=flip?"R.index":"L.index";
    auto right=make({{20,reflect({.75,0})},{1224,reflect({.75,0})}});right["id"]="fixed-right-hold";right["finger"]=flip?"L.index":"R.index";
    auto blue=make({{-24,reflect({.1,y})},{1224,reflect({.1,y})}});blue["id"]="fixed-blue-carrier";blue["finger"]=flip?"R.thumb":"L.thumb";
    for(const auto &o:s.objects)if(o.kind=="arc"&&schedule::arc_hand_allowed(o,blue["finger"]))blue["sources"].push_back(o.id);
    auto red=make({{-24,root.point},{600,root.point}});red["id"]="real-red-carrier";red["finger"]=flip?"L.thumb":"R.thumb";red["sources"]={root.id};
    auto seed=plan(opening);for(const auto &c:{left,right,blue,red})seed["contacts"].push_back(c);
    if(mode==2){const auto &later=*std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="tap"&&o.time==900;});auto c=make({{900,later.point},{908,later.point}});c["id"]="retained-future-down";c["finger"]=red["finger"];c["pressSource"]=later.id;c["sources"]={later.id};seed["contacts"].push_back(c);}
    seed["report"]=schedule::check(s,seed);auto necessity=schedule::finger_necessity(s);
    auto fixed=schedule::certified_arc_carriers(s,seed,necessity);bool applied=false;
    for(const auto &row:fixed.value("ergonomicCandidateAudit",json::array()))if(row.value("method","")=="connected-carrier-continuation")applied|=row.value("usedInPlan",false);
    require(applied==(mode==0||mode==4),"Only a connected, Source-certified existing carrier with a free physical tail is extended, in both orientations and after an equivalent Source split");
    if(mode==0||mode==4){require(fixed.at("report").at("issues").empty()&&fixed.at("report").at("coverage")==1.&&fixed.at("fingerPolicy").at("fingerScopeSupported")==true&&fixed.at("report").at("physicalContactPeak")==seed.at("report").at("physicalContactPeak"),"Connected carrier completion clears the real residual without another down or a larger physical peak");
      const auto &extended=*std::find_if(fixed.at("contacts").begin(),fixed.at("contacts").end(),[](const auto &c){return c.at("id")=="real-red-carrier";});
      require(extended.at("startMs")==red.at("startMs"),"Carrier completion retains the original physical down clock");for(const auto &k:red.at("path"))require(std::find(extended.at("path").begin(),extended.at("path").end(),k)!=extended.at("path").end(),"Carrier completion retains every old physical path knot");
      require(fixed.at("report").at("timelineAudit").at("physicalInputConsumptions")==seed.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Connected carrier completion retains the exact old real input ledger");}
    if(mode==0||mode==4)require(schedule::finger_policy(s,fixed,necessity).at("fingerScopeSupported")==fixed.at("fingerPolicy").at("fingerScopeSupported"),"Carrier audit remains consumable by an independent final policy pass");
  }
  // A short Hold is a real input duty even when it has only one score.
  // Its entire input window needs two established, separated Arc controls;
  // one Arc, a new onset, a short tail or a shared ground box proves no duty.
  for(bool flip:{false,true})for(int mode=0;mode<11;++mode){
    schedule::WorkOperation operation;
    std::string aff="AudioOffset:0\n-\ntiming(0,150,4);(-100,1);(-100,2);(-100,4);";
    aff+=mode==3?"arc(600,1200,.1,.1,s,1,1,0,none,false);":mode==6?"arc(0,640,.1,.1,s,1,1,0,none,false);arc(640,1200,.1,.1,s,1,1,0,none,false);":"arc(0,1200,.1,.1,s,1,1,0,none,false);";
    if(mode!=1)aff+=mode==2?"arc(0,610,.9,.9,s,1,1,1,none,false);":mode==3?"arc(600,1200,.9,.9,s,1,1,1,none,false);":mode==4?"arc(0,1200,.75,.75,s,0,0,1,none,false);":mode==6?"arc(0,640,.9,.9,s,1,1,1,none,false);arc(640,1200,.9,.9,s,1,1,1,none,false);":mode==8?"arc(0,630,.9,.9,s,1,1,1,none,false);arc(640,1200,.9,.9,s,1,1,1,none,false);":mode==9?"arc(0,1200,.15,.15,s,1,1,1,none,false);":"arc(0,1200,.9,.9,s,1,1,1,none,false);";
    aff+=mode==5?"hold(600,640,3);":mode==7?"hold(600,794,3);":mode==10?"hold(600,938,3);":"hold(600,679,3);";
    auto parsed=parse_aff(aff);if(flip)for(auto &e:parsed["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
      if(e["kind"]=="hold"||e["kind"]=="tap")e["lane"]=5-e.at("lane").get<double>();}
    auto fixture=execution::prepare(parsed,false);const auto &s=*fixture.judgments;auto necessity=schedule::finger_necessity(s);
    bool proof=false;for(const auto &p:necessity.certificates)if(p.value("supportMethod","")=="single-judgment-hold-input-window"){
      proof=true;require(p.at("basis")=="ergonomic"&&p.at("minimumDistinctFingers")==3&&p.at("downSources").empty()&&p.at("holdActivationSources").size()==1&&p.at("controls").size()==2,"Short-Hold input evidence retains the local ergonomic three-control meaning without entering Tap/Sky packet placement");}
    require(proof==(mode==0||mode==6),"Only the whole actual Hold input window under two established separated Arc controls is a packet duty in both orientations and after equivalent Arc splitting");
    if(mode==7)require(std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[](const auto &p){return p.at("kind")=="ergonomic-sustained-overlap"&&p.at("minimumDistinctFingers")==3;}),"An existing complete sustained witness remains available without duplicate Hold input evidence");
    if(mode==10){const auto &h=s.objects[s.hold_objects.front()];require(h.ticks.size()==1&&s.windows(s.ticks[h.ticks.front()]).front()[0]>h.time,"A delayed Hold score really permits an earlier real activation outside that score window");}
    if(mode!=0&&mode!=6)continue;
    json seed={{"format","execution-plan/2"},{"contacts",json::array()}};int tap=0;
    for(const auto &o:s.objects)if(o.kind=="tap"){
      auto c=make({{-100,o.point},{-92,o.point}});c["id"]="old-input-"+o.id;c["finger"]=std::array<std::string,3>{"L.index","L.thumb","R.index"}[tap++];
      if(flip)c["finger"]=c.at("finger").get<std::string>()[0]=='L'?"R"+c.at("finger").get<std::string>().substr(1):"L"+c.at("finger").get<std::string>().substr(1);
      c["sources"]={o.id};c["pressSource"]=o.id;seed["contacts"].push_back(c);
    }else if(o.kind=="arc"){std::string finger=int(o.arc.color)==0?"L.index":"R.index";
      auto old=std::find_if(seed["contacts"].begin(),seed["contacts"].end(),[&](const auto &c){return c.at("finger")==finger&&c.at("pressSource").is_null();});
      if(old!=seed["contacts"].end())(*old)["sources"].push_back(o.id);
      else {auto c=make({{-24,o.point},{1224,o.point}});c["id"]="old-arc-"+o.id;c["finger"]=finger;c["sources"]={o.id};seed["contacts"].push_back(c);}}
    seed["report"]=schedule::check(s,seed);
    {schedule::RedRepairPhase phase(seed.at("report"));auto discrete_packets=schedule::complete_necessary_packets(s,seed,necessity);
      require(discrete_packets.at("contacts")==seed.at("contacts"),"Hold activation duties never enter the discrete packet builder even during red repair");}
    auto fixed=schedule::apply_ergonomic_candidates(s,seed,necessity);
    require(fixed.at("report").at("issues").empty()&&fixed.at("report").at("coverage")==1.&&fixed.at("fingerPolicy").at("fingerScopeSupported")==true,"A Source-certified short Hold down is actually generated and independently admitted");
    require(fixed.at("report").at("physicalContactPeak")==seed.at("report").at("physicalContactPeak"),"Short Hold activation does not enlarge the old physical peak");
    for(const auto &old:seed.at("contacts"))require(std::find(fixed.at("contacts").begin(),fixed.at("contacts").end(),old)!=fixed.at("contacts").end(),"Short Hold completion preserves every original physical controller exactly");
    auto unproved=seed;std::string hand=flip?"L":"R";
    for(auto &c:unproved["contacts"])if(c.at("finger")==hand+".index"&&c.at("pressSource").is_null())c["finger"]=hand+".thumb";
    unproved["report"]=schedule::check(s,unproved);
    require(!schedule::finger_policy(s,unproved,necessity).at("fingerScopeSupported").get<bool>(),"A Hold input packet cannot authorize an unrelated auxiliary Arc carrier");
  }
  // Native generation must preserve ordinary moving snakes even when one
  // stationary contact could legally earn every judgment inside the boxes.
  auto ordinary=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1,.25,.25,s,.5,.5,0,none,true)[arctap(0)];arc(0,1000,.2,.3,s,.5,.5,0,none,false);");
  // Here the left index has a continuous blue responsibility. The right
  // index is free before the later sky. Carrying that sky on the left can
  // save an episode while forcing a very short return to the blue window.
  auto return_clock=parse_aff("AudioOffset:0\n-\ntiming(-500,216,4);arc(-500,400,.75,.75,s,0,0,1,none,false);arc(0,1,1.25,1.25,s,.5,.5,0,none,true)[arctap(0)];arc(300,1200,-.25,-.25,s,.5,.5,0,none,false);arc(600,601,1.25,1.25,s,.5,.5,0,none,true)[arctap(600)];");
  json generation_original;bool generation_frame=false;
  for(bool input_return:{false,true})for(bool flip:{false,true}){
    auto parsed=input_return?return_clock:ordinary;
    if(flip)for(auto &e:parsed["events"])if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}
    // Fresh AFF generation uses the same rebased Source preparation as the
    // production worker. Earlier explicit-contact fixtures intentionally use
    // raw clocks; they are not the production normalization contract.
    auto fixture=execution::prepare(parsed);
    if(!flip)generation_frame=schedule::source_search_mirror(*fixture.judgments);
    else require(generation_frame!=schedule::source_search_mirror(*fixture.judgments),"Whole-Source proposal frame reverses with independent AFF geometry and fixed Arc hand reflection");
    auto solved=schedule::solve(*fixture.judgments,{{"beamWidth",4},{"maximumSeconds",6.},{"deferTrajectoryRefinement",true}});
    auto motion=schedule::review_route_motion(solved);
    if(solved["report"]["status"]!="valid"||!motion["yellowLineClear"].get<bool>())std::cerr<<json{{"generationCase",input_return?"return-clock":"ordinary-moving"},{"mirror",flip},{"report",solved["report"]},{"motion",motion},{"search",solved["search"]}}.dump()<<'\n';
    require(solved["report"]["status"]=="valid"&&motion["yellowLineClear"].get<bool>(),"Fresh Source generation preserves legality and chooses an executable time-aware candidate in both orientations");
    if(!flip)generation_original=solved;else{
      require(generation_original["contacts"].size()==solved["contacts"].size(),"Fresh generation is mirror symmetric in contact count");
      for(std::size_t i=0;i<solved["contacts"].size();++i){
        const auto &a=generation_original["contacts"][i],&b=solved["contacts"][i];
        require(a["startMs"]==b["startMs"]&&a["endMs"]==b["endMs"]&&a["path"].size()==b["path"].size()&&a["finger"].get<std::string>().substr(1)==b["finger"].get<std::string>().substr(1)&&a["finger"].get<std::string>()[0]!=b["finger"].get<std::string>()[0],"Fresh generation mirrors actual fingers, clocks and knot topology");
        for(std::size_t j=0;j<a["path"].size();++j){const auto &x=a["path"][j],&z=b["path"][j];double expected=1-x["point"][0].get<double>(),actual=z["point"][0];
          require(x["timeMs"]==z["timeMs"]&&x["point"][1]==z["point"][1]&&std::abs(expected-actual)<=8*std::numeric_limits<double>::epsilon()*std::max({1.,std::abs(expected),std::abs(actual)}),"Fresh generation reflects geometry within arithmetic roundoff");
        }
      }
    }
    if(!input_return){
      const auto ta=schedule::measure_touch_area_stability(*fixture.judgments,solved,solved.at("report"));
      require(ta.at("belowThresholdCount")==0&&solved.at("report").at("coverage")==1.,"A mapped Dwell retains every real Tick and full TA without a mandatory centerline amplitude");
    }else{
      const judgment::Object *sky=nullptr;for(const auto &o:fixture.judgments->objects)if(o.kind=="sky"&&(!sky||o.time>sky->time))sky=&o;
      bool proper=false;for(const auto &c:solved["contacts"])if(c["pressSource"]==sky->id)proper=c["finger"]==(flip?"L.index":"R.index");
      require(proper,"Spend the other index's actual idle window instead of forcing the required Arc hand through a fast return");
    }
  }
}
