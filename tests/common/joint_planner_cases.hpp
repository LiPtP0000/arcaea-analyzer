#pragma once
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/robustness.hpp"

static void joint_planner_regressions(){
  auto require=[](bool ok,const char *why){if(!ok)throw std::runtime_error(why);};
  auto contact=[](const char *id,const char *finger,double a,double b,judgment::Point p,judgment::Point q){
    return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",nullptr},
      {"sources",json::array()},{"path",{{{"timeMs",a},{"point",p}},{{"timeMs",b},{"point",q}}}}};
  };
  auto plan=[](json cs){return json{{"format","execution-plan/2"},{"contacts",std::move(cs)}};};
  // Restoring an authored fast segment must not spend the transition budget.
  auto fast=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,10,.1,.9,s,1,1,0,none,false);"),false);
  const auto &fs=*fast.judgments;double y=5.5/8.5;
  auto before=plan(json::array());
  auto authored=plan({contact("authored","L.index",0,10,{.1,y},{.9,y})});
  auto admitted=schedule::review_repair_admission(fs,before,authored);
  require(schedule::route_peak_speed_trigger()<80,"Fixture exceeds the transition trigger");
  require(admitted.at("admitted")&&admitted.at("authoredFastFollowingExemptCount").get<int>()>0,"Authored fast following is admitted");
  auto spike=authored;spike["contacts"].push_back(contact("transfer","L.index",11,20,{.1,y},{.1,y}));
  auto rejected=schedule::review_repair_admission(fs,before,spike);
  require(!rejected.at("admitted").get<bool>()&&rejected.at("transitionPeakCandidate").get<double>()>schedule::route_peak_speed_trigger(),"New free-transfer spike is rejected");

  auto knot=[&](double t,double x){return json{{"timeMs",t},{"point",{x,y}}};};
  auto fixture_contact=[](const char *id,const char *finger,double a,double b,json path){return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",nullptr},{"sources",json::array()},{"path",std::move(path)}};};
  for(int n=0;n<3;++n){
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);";json cs;
    if(n==0){text+="timinggroup(noinput){arc(0,200,.5,.5,s,1,1,0,none,false);arc(0,200,.5,.5,s,1,1,1,none,false);};arc(180,1000,.3654,.3654,s,1,1,0,none,false);arc(180,1000,.6346,.6346,s,1,1,1,none,false);";
    cs={fixture_contact("bad","R.index",100,1000,{knot(100,.5),knot(1000,.5)}),fixture_contact("legal","L.index",150,1000,{knot(150,.3654),knot(1000,.3654)})};}
    if(n==1){text+="arc(200,1000,.3654,.3654,s,1,1,0,none,false);arc(200,1000,.9,.9,s,1,1,1,none,false);";
    cs={fixture_contact("bad","R.index",100,1000,{knot(100,.3654),knot(200,.3654),knot(300,.9),knot(1000,.9)}),fixture_contact("legal","L.index",80,1000,{knot(80,-.3),knot(200,.14),knot(250,.3654),knot(1000,.3654)})};}
    if(n==2){text+="timinggroup(noinput){arc(150,170,.8,.8,s,1,1,0,none,false);};arc(0,180,.3,.3,s,1,1,0,none,false);arc(200,1000,.3,.3,s,1,1,0,none,false);arc(0,1000,.8,.8,s,1,1,1,none,false);";
    cs={fixture_contact("prev","L.index",0,200,{knot(0,.3),knot(200,.3)}),fixture_contact("next","L.index",220,1000,{knot(220,.3),knot(1000,.3)}),fixture_contact("bad","R.index",10,1000,{knot(10,.8),knot(150,.8),knot(190,.3),knot(200,.3),knot(240,.8),knot(1000,.8)})};}
    auto prepared=execution::prepare(parse_aff(text),false);const auto &source=*prepared.judgments;
    auto input=plan(cs);input["report"]=schedule::check(source,input);
    require(std::any_of(input["report"]["issues"].begin(),input["report"]["issues"].end(),[](const json &e){return e.at("rule")=="E007";}),"Action fixture starts with an actual wrong-hand steal");
    schedule::RedRepairPhase repair_phase(input.at("report"));json audit;
    auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    const char *action=n==0?"post-gray-age-reset":n==1?"crossing-avoidance-bump":"legal-owner-bridge";
    require(fixed&&audit.at("clearedByAction").value(action,0)>0,"Dedicated action independently clears its physical conflict");
    require(fixed->at("report")==schedule::check(source,*fixed),"Action result independently replays");
    require(fixed->at("report").at("judgmentHits").size()>=input.at("report").at("judgmentHits").size(),"Action preserves every old hit");
    if(n==0)for(const auto &d:fixed->at("report").at("timelineAudit").at("dye"))require(d.at("kind")!="cooldown-start"||d.at("timeMs").get<double>()>=1000,"Gray age reset introduces no cooldown in the colorless gap");
    if(n==2)require(fixed->at("contacts").size()==2,"Protected-up bridge deletes the unpressed suffix after stitching");
  }

  // Two gray-released ages must reset together across staggered endpoints.
  for(bool mirror:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,200,.1,.5,s,1,1,0,none,false);arc(0,201,.9,.5,s,1,1,1,none,false);arc(201,800,.5,.5,s,1,1,0,none,false);");
    if(mirror)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();
    }
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x){return knot(t,mirror?1-x:x);};
    auto older=fixture_contact("older",mirror?"R.index":"L.index",0,800,{k(0,.1),k(200,.5),k(800,.5)});
    auto peer=fixture_contact("peer",mirror?"L.index":"R.index",20,800,{k(20,.86),k(201,.5),k(500,0),k(800,0)});
    for(const auto &o:source.objects)if(o.kind=="arc")(schedule::arc_hand_allowed(o,older.at("finger"))?older:peer)["sources"].push_back(o.id);
    auto input=plan({older,peer});input["report"]=schedule::check(source,input);
    bool staggered=false;for(const auto &e:input.at("report").at("issues"))staggered|=e.at("rule")=="E007"&&e.value("subtype","")=="wrong-hand-acquisition"&&std::abs(e.value("startMs",0.)-200)<.001;
    require(staggered,"Staggered gray fixture reproduces the endpoint acquisition");
    json audit;schedule::RedRepairPhase phase(input.at("report"));auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    if(!fixed)std::cerr<<audit.dump()<<"\n";
    require(fixed&&audit.at("clearedByAction").value("post-gray-age-reset",0)>0,"Atomic gray age reset clears the staggered handoff in both orientations");
    auto replay=schedule::check(source,*fixed);
    require(replay.at("issues").empty(),"Paired reset introduces no downstream E006 or other issue");
    require(replay.at("judgmentHits").size()>=input.at("report").at("judgmentHits").size(),"Paired reset preserves hits");
    require(fixed->at("contacts").size()==4,"Paired reset creates two non-press suffixes atomically");
    for(const auto &w:audit.at("windows"))if(w.contains("finalistReplays"))require(w.at("finalistReplays").get<int>()<=16,"Paired reset respects the replay cap");
  }
  // Identical opposite-color heads one ms apart require an onset-safe peer
  // dodge, since a single lift or bump merely transfers the wrong-hand hit.
  for(bool mirror:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,170,4);arc(0,200,0,1,s,1,1,0,none,false);arc(200,553,1,.1,s,1,1,1,none,false);arc(201,554,1,-.2,s,1,0,0,none,false);");
    if(mirror)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();
    }
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double py){return json{{"timeMs",t},{"point",{mirror?1-x:x,py}}};};
    auto older=fixture_contact("older",mirror?"R.index":"L.index",0,554,{k(0,-.12,y),k(200,.88,y),k(201,.88,y),k(554,-.32,100/850.)});
    auto peer=fixture_contact("peer",mirror?"L.index":"R.index",150,553,{k(150,1.25,0),k(200,1,y),k(553,.1,y)});
    for(const auto &o:source.objects)if(o.kind=="arc")(schedule::arc_hand_allowed(o,older.at("finger"))?older:peer)["sources"].push_back(o.id);
    auto input=plan({older,peer});input["report"]=schedule::check(source,input);
    require(!input.at("report").at("issues").empty(),"Staggered equal-head fixture starts with a real conflict");
    json audit;schedule::RedRepairPhase phase(input.at("report"));auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    if(!fixed)std::cerr<<audit.dump()<<"\n";
    require(fixed&&fixed->at("report").at("issues").empty(),"Paired onset dodge clears both staggered equal-head judgments");
    require(schedule::check(source,*fixed)==fixed->at("report"),"Paired onset dodge independently replays");
  }

  // A Source-certified thumb keeps its identity and duties when its onset
  // moves from a continuous judgment-window midpoint to nominal time.
  for(bool mirror:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(200,449,.5,.1,s,1,1,0,none,false);arc(200,449,.5,.7,s,1,1,1,none,false);arc(449,1000,.1,-.2,s,1,1,0,none,false);arc(449,1000,.7,.9,s,1,1,1,none,false);hold(0,1000,4);");
    if(mirror)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();
    }else if(e["kind"]=="hold")e["lane"]=1;}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x){return knot(t,mirror?1-x:x);};
    auto wrong=fixture_contact("wrong",mirror?"R.index":"L.index",0,1000,{k(0,.5),k(200,.5),k(449,.1),k(1000,-.2)});
    auto thumb=fixture_contact("thumb",mirror?"L.thumb":"R.thumb",324.5,1000,{k(324.5,.6),k(449,.7),k(1000,.9)});
    json floor;
    for(const auto &o:source.objects){if(o.kind=="arc")(schedule::arc_hand_allowed(o,wrong.at("finger"))?wrong:thumb)["sources"].push_back(o.id);
      else if(o.kind=="hold"){floor=contact("floor",mirror?"L.index":"R.index",0,1000,o.point,o.point);floor["pressSource"]=nullptr;floor["sources"]={o.id};}}
    auto input=plan({wrong,floor,thumb});input["report"]=schedule::check(source,input);
    auto necessity=schedule::finger_necessity(source);auto initial_policy=schedule::finger_policy(source,input,necessity);
    require(initial_policy.at("fingerScopeSupported")&&initial_policy.at("sameHandGeometryCompliant"),"Late thumb fixture has an independent Source certificate and legal hand geometry");
    bool late=false;for(const auto &e:input.at("report").at("issues"))late|=e.at("rule")=="E007"&&e.value("subtype","")=="wrong-hand-judgment";
    if(!late)std::cerr<<input.at("report").at("issues").dump()<<"\n";
    require(late,"Certified late thumb reproduces wrong-hand judgment");
    json audit;schedule::RedRepairPhase phase(input.at("report"));auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    if(!fixed)std::cerr<<audit.dump()<<"\n";
    require(fixed&&audit.at("clearedByAction").value("joint-synchronized-entry",0)>0,"Certified thumb synchronization clears the late onset");
    auto replay=schedule::check(source,*fixed);auto policy=schedule::finger_policy(source,*fixed,necessity);
    require(replay.at("issues").empty()&&policy.at("fingerScopeSupported")&&policy.at("sameHandGeometryCompliant"),"Synchronized thumb independently replays within scope and same-hand geometry");
    require(replay.at("physicalContactPeak")==input.at("report").at("physicalContactPeak"),"Thumb synchronization does not increase peak contacts");
    bool pulled=false;for(const auto &c:fixed->at("contacts"))if(c.at("id")=="thumb")pulled=c.at("startMs")==200&&c.at("finger")==thumb.at("finger");
    require(pulled,"Synchronization pulls the existing thumb to nominal onset");
  }

  // A legal Blue duty must survive an incidental Red judgment in its replay.
  {
    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.3,.3,s,1,1,0,none,false);arc(0,1000,.5,.5,s,1,1,1,none,false);"),false);
    const auto &source=*prepared.judgments;
    auto blue=fixture_contact("blue","L.index",0,1000,{knot(0,.3),knot(300,.3),knot(400,.277),knot(600,.277),knot(700,.25),knot(1000,.25)});
    auto red=fixture_contact("red","R.index",20,1000,{knot(20,.72),knot(300,.72),knot(400,.85),knot(500,.85),knot(600,.72),knot(1000,.72)});
    for(const auto &o:source.objects)if(o.kind=="arc"){if(o.arc.color==0)blue["sources"]={o.id};else red["sources"]={o.id};}
    auto input=plan({blue,red});input["report"]=schedule::check(source,input);
    bool incidental=false;for(const auto &e:input.at("report").at("issues"))if(e.at("rule")=="E007"&&e.at("subtype")=="wrong-hand-judgment")incidental=true;
    require(incidental,"Legal Blue control incidentally earns a wrong-hand Red judgment");
    json audit;schedule::RedRepairPhase phase(input.at("report"));auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    require(audit.at("beamExpansions").get<int>()>0,"Incidental wrong-hand hits do not eliminate beam expansion");
    bool survives=false;for(const auto &w:audit.at("windows"))if(w.value("beamSurvivors",0)>0)survives=true;
    require(survives,"Beam retains variants with only their intended same-hand duties");
    if(!fixed||schedule::actual_arc_hand_event_count(source,*fixed,fixed->at("report"))!=0)std::cerr<<audit.dump()<<"\n";
    require(fixed&&schedule::actual_arc_hand_event_count(source,*fixed,fixed->at("report"))==0,"Joint planner clears incidental E007 without losing duties");
    require(fixed->at("report")==schedule::check(source,*fixed),"Incidental-duty repair independently replays");
  }
  // A Sky down carrying Blue must not steal a coincident Red onset.
  for(bool mirror:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(200,1000,.5,.2,s,1,1,0,none,false);arc(200,240,.5,.515,s,1,1,1,none,false);arc(240,1000,.515,.8,s,1,1,1,none,false);arc(200,210,.5,.5,s,1,1,0,none,true)[arctap(200)];");
    if(mirror)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();
    }
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto carry=fixture_contact("c.press",mirror?"R.index":"L.index",200,1004,{knot(200,.5),knot(208,.5),knot(1000,mirror?.8:.2),knot(1004,mirror?.8:.2)});
    auto late=fixture_contact("late",mirror?"L.index":"R.index",242,1004,{knot(242,mirror?.48425:.51575),knot(1000,mirror?.2:.8),knot(1004,mirror?.2:.8)});
    for(const auto &o:source.objects){
      if(o.kind=="sky"){carry["pressSource"]=o.id;carry["sources"].push_back(o.id);}
      if(o.kind=="arc"&&!o.auxiliary)(o.arc.color==(mirror?1:0)?carry:late)["sources"].push_back(o.id);
    }
    auto input=plan({carry,late});input["report"]=schedule::check(source,input);
    bool judgment=false;for(const auto &e:input.at("report").at("issues"))judgment|=e.at("rule")=="E007"&&e.value("subtype","")=="wrong-hand-judgment";
    require(judgment,"Delayed peer fixture starts with wrong-hand judgment");
    json audit;schedule::RedRepairPhase phase(input.at("report"));auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    if(!fixed||audit.at("clearedByAction").value("joint-synchronized-entry",0)==0)std::cerr<<audit.dump()<<"\n";
    require(fixed&&audit.at("acceptedByAction").value("joint-synchronized-entry",0)>0&&audit.at("clearedByAction").value("joint-synchronized-entry",0)>0,"Synchronized entry clears coincident onset with Sky carry");
    const auto replay=schedule::check(source,*fixed);
    require(schedule::arc_hand_violations(source,*fixed,replay).empty()&&schedule::actual_arc_hand_event_count(source,*fixed,replay)==0,"Synchronized entry independently clears E007");
    require(replay.at("judgmentHits").size()==source.ticks.size(),"Synchronized entry loses no hits");
    bool sky=false;for(const auto &c:fixed->at("contacts"))if(c.at("id")=="c.press")sky=c.at("pressSource")==carry.at("pressSource")&&c.at("startMs")==carry.at("startMs");
    require(sky,"Sky press source and down clock are preserved");
    for(const auto &w:audit.at("windows"))if(w.contains("finalistReplays"))require(w.at("finalistReplays").get<int>()<=16,"Synchronized entry respects replay cap");
  }

  // Coarse diagnostics register pending conflicts before Detailed Placement.
  {
    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.3,.3,s,1,1,0,none,false);arc(0,1000,.6,.6,s,1,1,1,none,false);arc(0,1000,.5,.5,s,1,1,0,none,true)[arctap(400)];"),false);
    const auto &source=*prepared.judgments;
    auto raw=schedule::solve(source,{{"nativeDraftOnly",true},{"maximumSeconds",10}});
    auto fresh=schedule::check(source,raw);const auto &signoff=raw.at("nativeInitialDraft").at("coarseDrcSignoff");
    require(signoff.at("declaredHandCompliant")&&!signoff.at("coarseGateApplied").get<bool>(),"Coarse exit only registers declared-hand compliance");
    require(signoff.at("pendingActualE007")==schedule::arc_hand_violations(source,raw,fresh).size(),"Pending E007 agrees with independent replay");
    if(signoff.at("pendingActualE007").get<int>()>0)require(!signoff.at("passed").get<bool>(),"Pending E007 never passes Coarse signoff");
    require(signoff==raw.at("search").at("coarseDrcSignoff"),"Coarse signoff is shared by observation and search metadata");
    require(signoff.at("pendingActualWrongHandEvents")==schedule::actual_arc_hand_event_count(source,raw,fresh),"Coarse events agree with independent replay");
    const auto pending=signoff.at("pendingActualE007").get<std::size_t>();
    const auto pending_events=signoff.at("pendingActualWrongHandEvents").get<std::size_t>();
    for(const char *field:{"beamRawE007","afterCoarseGateE007"})
      require(signoff.at(field).get<std::size_t>()==pending,"Coarse E007 counts remain unchanged");
    for(const char *field:{"beamRawWrongHandEvents","afterCoarseGateWrongHandEvents"})
      require(signoff.at(field).get<std::size_t>()==pending_events,"Coarse wrong-hand event counts remain unchanged");
    require(signoff.at("e007Clear").get<bool>()==(pending==0&&pending_events==0),"Coarse clear flag requires both pending counters to be zero");
    require(raw.at("nativeInitialDraft").at("missedJudgments")==0,"Avoiding wrong-hand arcs preserves discrete and continuous coverage");
    require(!raw.contains("replayRepairAudit"),"Coarse signoff precedes detailed internal repair");
    auto full=schedule::solve(source,{{"maximumSeconds",10}});
    require(full.at("nativeInitialDraft").at("coarseDrcSignoff")==signoff,"Full solve observes the same Coarse signoff");
    auto replay=schedule::check(source,full);
    require(schedule::arc_hand_violations(source,full,replay).empty()&&schedule::actual_arc_hand_event_count(source,full,replay)==0,"Detailed Placement clears E007 under independent replay");
  }

  auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(100,500,.5,-.25,s,1,1,0,none,false);arc(100,500,.5,1,s,1,1,1,none,false);");
  json original_audit;
  for(bool mirror:{false,true}){
    auto aff=parsed;
    if(mirror)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();
    }
    auto prepared=execution::prepare(aff,false);const auto &s=*prepared.judgments;
    json cs=json::array();
    for(std::size_t i=0;i<s.objects.size();++i){const auto &o=s.objects[i];
      bool older=int(o.arc.color)==(mirror?0:1);
      auto first=s.target(o,o.time),last=s.target(o,o.end);
      auto c=contact(i?"peer":"owner",int(o.arc.color)==0?"L.index":"R.index",older?40:80,540,first,last);
      c["path"]=json::array({{{"timeMs",older?40:80},{"point",first}},{{"timeMs",older?120:100},{"point",first}},{{"timeMs",500},{"point",last}},{{"timeMs",540},{"point",last}}});
      c["sources"]={o.id};cs.push_back(c);
    }
    auto input=plan(cs);input["report"]=schedule::check(s,input);
    bool conflict=!input["report"]["timelineAudit"]["ambiguities"].empty();
    for(const auto &e:input["report"]["issues"])conflict|=e["rule"]=="E007";
    require(conflict,"Opposite-color fixture starts with E007/J010 conflict");
    schedule::RedRepairPhase repair_phase(input.at("report"));
    json audit;auto fixed=schedule::plan_joint_conflict_windows(s,input,audit);
    require(bool(fixed),"Joint planner repairs opposite-color conflict in either orientation");
    require(audit.at("acceptedActions").get<int>()>=1&&audit.at("constraintsAfter")<audit.at("constraintsBefore"),"Joint planner commits strict constraint progress");
    for(const auto &window:audit.at("windows"))if(window.contains("surgicalPatches")){
      require(window.at("surgicalPatches").get<int>()<=144&&window.at("pairedPatchesGenerated").get<int>()<=16&&window.at("maximumContactVariants").get<int>()<=8&&window.at("finalistReplays").get<int>()<=16,"Planner generation and replay stay within memory caps");
    }
    require(fixed->at("report")==schedule::check(s,*fixed),"Joint result has a fresh independent report");
    if(!mirror)original_audit=audit;
    else require(audit["constraintsAfter"]==original_audit["constraintsAfter"]&&audit["acceptedActions"]==original_audit["acceptedActions"],"Mirroring preserves planner progress");
    // Dense windows retain a deterministic nearest-48 working set.
    auto dense=input;
    for(int i=2;i<49;++i){auto duplicate=cs[0];duplicate["id"]="dense-"+std::to_string(i);dense["contacts"].push_back(std::move(duplicate));}
    dense["report"]=schedule::check(s,dense);
    json dense_audit;schedule::plan_joint_conflict_windows(s,dense,dense_audit);
    require(dense_audit.at("beamExpansions").get<int>()>0,"Dense windows still generate candidates");
    for(const auto &window:dense_audit.at("windows"))if(window.contains("contacts"))require(window.at("contacts").get<int>()<=48,"Nearest-contact trim keeps 48 contacts");
    auto repaired=schedule::repair_dye_tracks(s,input);
    require(repaired.contains("jointPlannerAudit")&&repaired.contains("legacyOperatorHits"),"Repair always exposes joint and legacy telemetry");
    require(repaired["legacyOperatorHits"].contains("repair_arc_hand_controls")&&repaired["legacyOperatorHits"].contains("certified_continuous_portfolio"),"Pre-joint repair attempts are counted even without legacy fallback");
    auto clean=*fixed;auto unchanged=schedule::repair_dye_tracks(s,clean);
    require(unchanged.contains("jointPlannerAudit")&&unchanged.at("legacyOperatorHits").contains("repair_arc_hand_controls"),"Unchanged repair retains telemetry");
    require(repaired["jointPlannerAudit"].is_object()&&repaired["legacyOperatorHits"].is_object(),"Telemetry is an operator map");
    // An expired caller budget must still return a complete, replayable result.
    for(bool expensive:{false,true})for(const auto *seed:{&input,&clean}){
      json exhausted;
      const auto previous=schedule::repair_deadline;
      {
        schedule::RepairBudget parent(0.);
        const auto expired=schedule::repair_deadline;
        exhausted=schedule::repair_dye_tracks(s,*seed,expensive);
        require(schedule::repair_deadline==expired,"Repair restores the expired caller deadline after boundary/final replay");
        require(exhausted.at("repairBudgetExhausted").get<bool>(),"Expired parent budget is reported");
        require(exhausted.contains("replayRepairAudit")&&exhausted.contains("measurements"),"Expired repair retains final diagnostics and measurements");
      }
      require(schedule::repair_deadline==previous,"Parent budget restores the enclosing deadline");
      require(exhausted.at("report")==schedule::check(s,exhausted),"Expired repair returns an independently replayable report");
    }
  }
}
