#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/repair.hpp"
#include "joint_planner_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/schedule.hpp"
#include <iostream>
#include <stdexcept>
using namespace arcaea;
void joint_planner_regressions(){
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
  auto authored=plan(json::array({contact("authored","L.index",0,10,{.1,y},{.9,y})}));
  auto admitted=schedule::review_repair_admission(fs,before,authored);
  require(schedule::route_peak_speed_trigger()<80,"Fixture exceeds the transition trigger");
  require(admitted.at("admitted")&&admitted.at("authoredFastFollowingExemptCount").get<int>()>0,"Authored fast following is admitted");
  auto spike=authored;spike["contacts"].push_back(contact("transfer","L.index",11,20,{.1,y},{.1,y}));
  auto rejected=schedule::review_repair_admission(fs,before,spike);
  require(!rejected.at("admitted").get<bool>()&&rejected.at("transitionPeakCandidate").get<double>()>schedule::route_peak_speed_trigger(),"New free-transfer spike is rejected");

  auto knot=[&](double t,double x){return json{{"timeMs",t},{"point",{x,y}}};};
  auto fixture_contact=[](const char *id,const char *finger,double a,double b,json path){return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",nullptr},{"sources",json::array()},{"path",std::move(path)}};};
  // A brief native gray head can credit the idle wrong carrier, which then
  // acquires color after the peer ends. Preserve the old correct owner and
  // append its real successor; the idle carrier starts at its own red duty.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,180,4);arc(0,1000,0,.88,s,1,0,0,none,false)[arctap(0)];timinggroup(noinput){arc(800,1001,1.13,.88,s,0,0,1,none,false);};arc(1000,1400,.88,0,si,0,0,0,none,false);arc(1200,1400,1,0,sisi,1,0,1,none,false);arc(1400,1600,0,1,s,0,0,1,none,false);arc(2000,2100,0,1,s,1,1,1,none,false);");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;const judgment::Object *parent=nullptr,*branch=nullptr,*next=nullptr,*press=nullptr,*reference=nullptr;
    for(const auto &o:source.objects){if(o.kind=="sky")press=&o;if(o.kind!="arc"||o.auxiliary)continue;if(o.time==0)parent=&o;if(o.time==1000)branch=&o;if(o.time==1400)next=&o;if(o.time==2000)reference=&o;}
    require(parent&&branch&&next&&press&&reference,"Ownership calendar fixture has the native gray seam and real original input");
    auto curve=[&](const char *id,const char *finger,double a,double b,const auto &at){json path=json::array();for(double t=a;t<b;t+=4)path.push_back({{"timeMs",t},{"point",at(t)}});path.push_back({{"timeMs",b},{"point",at(b)}});return fixture_contact(id,finger,a,b,path);};
    auto owner=curve("old-correct-owner",reflected?"R.index":"L.index",0,1000,[&](double t){return source.target(*parent,t);});owner["pressSource"]=press->id;owner["sources"]={parent->id,press->id};
    auto wrong=curve("idle-gray-carrier",reflected?"L.index":"R.index",980,1600,[&](double t){return t<=1400?source.target(*branch,t):source.target(*next,t);});
    for(const auto &o:source.objects)if(o.kind=="arc"&&!o.auxiliary&&o.time>=1000&&o.time<2000)wrong["sources"].push_back(o.id);
    auto peak=curve("original-reference",reflected?"L.index":"R.index",2000,2100,[&](double t){return source.target(*reference,t);});peak["sources"]={reference->id};
    auto input=plan(json::array({owner,wrong,peak}));input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"The old gray carrier acquires the wrong color only after native head sharing");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    if(!replay.at("issues").empty())std::cerr<<json{{"calendarMirror",reflected},{"issues",replay.at("issues")},{"audit",fixed.at("arcHandRepairAudit")}}.dump()<<std::endl;
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"The physical Source ownership calendar clears delayed nongray acquisition in both frames");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Appending the proper Source preserves the real original Sky identity and clock");
    bool used=false;for(const auto &a:fixed.at("arcHandRepairAudit"))used|=a.value("method",std::string{})=="actual-source-owner-calendar"||a.value("method",std::string{})=="actual-source-owner-short-tail";require(used,"The brief-gray seam exercises the actual ownership constructor");
  }
  // Legal gray sharing can score a moving branch on the other branch's
  // controller. TA follows that actual consumer, so restore the declared
  // owner's first window instead of manufacturing a wrong-hand violation.
  for(bool reflected:{false,true})for(bool delayed_arrival:{false,true}){
    auto aff=parse_aff(delayed_arrival?
      "AudioOffset:0\n-\ntiming(0,174,4);(828,5);(914,0);arc(1000,1690,.5,0,si,1,1,0,none,false);arc(1000,1690,.5,1,si,1,1,1,none,false);":
      "AudioOffset:0\n-\ntiming(0,200,4);arc(1000,1149,.5,-.25,sisi,1,0,0,none,false);arc(1000,1149,.5,1.25,sisi,1,0,1,none,false);");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;json cs=json::array();
    for(const auto &o:source.objects)if(o.kind=="arc"){
      bool left=reflected?o.arc.color==1:o.arc.color==0;
      double start=delayed_arrival?(left?914:828):(left?900:1075),arrival=o.time;
      judgment::Point down=source.target(o,o.time);
      const judgment::Object *tap=nullptr;
      if(delayed_arrival){for(const auto &unit:source.objects)if(unit.kind=="tap"&&unit.time==start)tap=&unit;
        require(tap!=nullptr,"Gray arrival fixture retains its real original Tap");down=source.target(*tap,start);
        if(left)arrival=source.ticks[o.ticks.at(1)].time;}
      auto at=[&](double t){if(!delayed_arrival||t>=arrival)return source.target(o,t);
        if(t<=start+8)return down;double f=(t-start-8)/(arrival-start-8);auto q=source.target(o,arrival);return judgment::Point{down[0]+f*(q[0]-down[0]),down[1]+f*(q[1]-down[1])};};
      std::set<double> clocks{start,o.time,o.end,arrival};if(delayed_arrival)clocks.insert(start+8);
      for(double t=start;t<o.end;t+=delayed_arrival?20:4)clocks.insert(t);
      json path=json::array();for(double t:clocks)if(t>=start&&t<=o.end)path.push_back({{"timeMs",t},{"point",at(t)}});
      auto c=fixture_contact(left?"left-branch":"right-branch",o.arc.color==0?"L.index":"R.index",start,o.end,path);c["sources"]={o.id};
      if(tap){c["pressSource"]=tap->id;c["sources"].push_back(tap->id);}cs.push_back(c);
    }
    auto input=plan(cs);input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").empty()&&input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"Incidental gray scoring is legal and completely covered");
    auto old_ta=schedule::measure_touch_area_stability(source,input,input.at("report"));
    require(old_ta.at("belowThresholdCount")==1,"The actual incidental consumer has one deficient moving margin");
    auto fixed=schedule::repair_incidental_gray_margins(source,input);auto replay=schedule::check(source,fixed);
    require(replay==fixed.at("report")&&replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Gray margin construction retains independently replayed legality and every score");
    require(schedule::measure_touch_area_stability(source,fixed,replay).at("belowThresholdCount")==0,"The physical gray consumer margin clears in either reflection");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Gray margin construction retains every genuine input identity and clock");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted")&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=schedule::measure_route_motion(input).at("peakSpeed").get<double>()+1e-7,"Gray margin recovery preserves native and whole-route motion gates");
    const char *method=delayed_arrival?"gray-margin-incidental-owner-exclusion":"gray-margin-first-source-window-entry";bool used=false;
    for(const auto &a:fixed.at("incidentalGrayMarginAudit"))used|=a.value("method",std::string{})==method;
    require(used,"Gray margin fixture exercises the intended physical construction");
    auto stable=schedule::repair_incidental_gray_margins(source,fixed);
    require(stable.at("contacts")==fixed.at("contacts"),"A margin-complete legal gray share remains unchanged");
  }
  for(bool reflected:{false,true})for(bool blocked:{false,true}){
    auto aff=parse_aff(blocked?
      "AudioOffset:0\n-\ntiming(0,225,4);(333,1);arc(580,620,-.25,-.25,s,0,0,0,none,false);arc(600,733,.5,-.25,s,1,0,0,none,false);arc(600,733,.5,1.25,s,1,0,1,none,false);arc(733,1000,-.25,-.25,s,0,0,0,none,false);":
      "AudioOffset:0\n-\ntiming(0,225,4);(333,1);arc(600,733,.5,-.25,s,1,0,0,none,false);arc(600,733,.5,1.25,s,1,0,1,none,false);arc(733,1000,-.25,-.25,s,0,0,0,none,false);");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;const judgment::Object *blue=nullptr,*red=nullptr,*tap=nullptr;
    for(const auto &o:source.objects){if(o.kind=="tap")tap=&o;else if(o.time==600){if(int(o.arc.color)==(reflected?1:0))blue=&o;else red=&o;}}
    require(blue&&red&&tap,"Idle existing owner fixture has its actual duties");auto down=source.target(*tap,333),tail=source.target(*blue,blue->end);
    auto proper=fixture_contact("already-down-owner",reflected?"R.index":"L.index",333,1000,{{{"timeMs",333},{"point",down}},{{"timeMs",341},{"point",down}},{{"timeMs",733},{"point",tail}},{{"timeMs",1000},{"point",tail}}});proper["pressSource"]=tap->id;proper["sources"]={tap->id};
    for(const auto &o:source.objects)if(o.kind=="arc"&&o.time!=600)proper["sources"].push_back(o.id);
    auto incidental=contact("shared-other-branch",reflected?"L.index":"R.index",600,733,source.target(*red,600),source.target(*red,733));incidental["sources"]={blue->id,red->id};
    auto reference=contact("existing-motion-peak","R.index",2000,2100,{0,y},{1.15,y});
    auto input=plan(json::array({proper,incidental,reference}));input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").empty()&&schedule::measure_touch_area_stability(source,input,input.at("report")).at("belowThresholdCount")==1,"Idle owner fixture starts with legal native gray theft only");
    auto fixed=schedule::repair_incidental_gray_margins(source,input);auto replay=schedule::check(source,fixed);
    if(blocked)require(fixed.at("contacts")==input.at("contacts"),"An old actual duty at the phase boundary blocks the undeclared idle visit");
    else{
      require(replay.at("issues").empty()&&schedule::measure_touch_area_stability(source,fixed,replay).at("belowThresholdCount")==0,"An already-down proper owner closes the undeclared gray duty in both mirror frames");
      require(fixed.at("contacts").size()==input.at("contacts").size()&&fixed.at("contacts")[0].at("startMs")==333&&fixed.at("contacts")[0].at("pressSource")==tap->id&&fixed.at("contacts")[1]==incidental,"Idle visit retains the genuine down, contact topology and complete incidental route");
      bool used=false;for(const auto &a:fixed.at("incidentalGrayMarginAudit"))used|=a.value("method",std::string{})=="gray-margin-existing-owner-idle-visit";require(used,"The undeclared actual-duty gap exercises the idle-owner construction");
    }
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Idle existing owner retains the original actual Tap credit");
  }
  for(bool reflected:{false,true})for(bool other_red:{false,true}){
    auto aff=parse_aff(other_red?
      "AudioOffset:0\n-\ntiming(0,200,4);arc(1000,1149,.5,-.25,siso,1,0,0,none,false);arc(1000,1149,.5,1.25,siso,1,0,1,none,false);(2000,0);":
      "AudioOffset:0\n-\ntiming(0,200,4);arc(1000,1149,.5,-.25,siso,1,0,0,none,false);arc(1000,1149,.5,1.25,siso,1,0,1,none,false);");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;json cs=json::array();
    for(const auto &o:source.objects)if(o.kind=="arc"){
      bool own=int(o.arc.color)==(reflected?1:0);double start=own?900:1075;json path=json::array();
      for(double t=start;t<o.end;t+=4){auto q=source.target(o,t);if(own)q[0]+=reflected?.1:-.1;path.push_back({{"timeMs",t},{"point",q}});}auto last=source.target(o,o.end);if(own)last[0]+=reflected?.1:-.1;path.push_back({{"timeMs",o.end},{"point",last}});
      auto c=fixture_contact(own?"gray-fast-carrier":"later-real-owner",o.arc.color==0?"L.index":"R.index",start,o.end,path);c["sources"]={o.id};cs.push_back(c);
    }
    auto input=plan(cs);input["report"]=schedule::check(source,input);bool t003=false;for(const auto &e:input.at("report").at("issues"))t003|=e.at("rule")=="T003";
    require(t003,"An offset diverging native gray head exposes the existing partial-control T003");
    auto fixed=schedule::repair_incidental_gray_margins(source,input);
    if(other_red)require(fixed.at("contacts")==input.at("contacts"),"The narrow T003 entry never admits another old red rule");
    else require(fixed.at("report").at("issues").empty()&&schedule::measure_touch_area_stability(source,fixed,fixed.at("report")).at("belowThresholdCount")==0,"Only-T003 legal gray entry still requires fully red-clear native repair in both frames");
  }
  // A grouped single carrier has no other controller to advance. A new
  // proper index may follow the real connected branch, provided the frozen
  // whole-chart physical peak and every genuine Sky down survive.
  for(bool reflected:{false,true})for(bool sky:{false,true})for(bool peak_two:{false,true}){
    auto aff=parse_aff(sky?
      "AudioOffset:0\n-\ntiming(0,200,4);arc(1000,1149,.5,-.25,sisi,1,0,0,none,false);arc(1000,1149,.5,1.25,sisi,1,0,1,none,false);arc(980,980,.5,.5,s,1,1,0,none,true)[arctap(980)];":
      "AudioOffset:0\n-\ntiming(0,200,4);arc(1000,1149,.5,-.25,sisi,1,0,0,none,false);arc(1000,1149,.5,1.25,sisi,1,0,1,none,false);");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;const judgment::Object *own=nullptr,*press=nullptr;
    for(const auto &o:source.objects){if(o.kind=="arc"&&int(o.arc.color)==(reflected?1:0))own=&o;if(o.kind=="sky")press=&o;}
    require(own!=nullptr,"Single gray carrier has its original authored branch");double start=sky?980:1000;json path=json::array();
    for(double t=start;t<own->end;t+=4)path.push_back({{"timeMs",t},{"point",source.target(*own,t)}});
    path.push_back({{"timeMs",own->end},{"point",source.target(*own,own->end)}});
    auto c=fixture_contact("single-gray-carrier",reflected?"R.index":"L.index",start,own->end,path);for(const auto &o:source.objects)c["sources"].push_back(o.id);if(press)c["pressSource"]=press->id;
    json cs=json::array({c});if(peak_two){cs.push_back(contact("later-left","L.index",2000,2100,{.5,y},{.5,y}));cs.push_back(contact("later-right","R.index",2000,2100,{.5,y},{.5,y}));}
    auto input=plan(cs);input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").empty()&&schedule::measure_touch_area_stability(source,input,input.at("report")).at("belowThresholdCount")==1,"A legal single gray carrier reproduces the missing-branch margin");
    auto fixed=schedule::repair_incidental_gray_margins(source,input);auto replay=schedule::check(source,fixed);
    if(peak_two){
      require(replay.at("issues").empty()&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0&&schedule::measure_touch_area_stability(source,fixed,replay).at("belowThresholdCount")==0,"A real proper branch helper clears the single-carrier margin in either mirror frame");
      require(fixed.at("contacts").at(0)==c&&fixed.at("contacts").size()==cs.size()+1,"The helper preserves the complete original carrier including its actual down and path");
      bool used=false;for(const auto &e:fixed.at("incidentalGrayMarginAudit"))used|=e.value("method",std::string{})=="gray-margin-source-chain-helper";require(used,"Single carrier exercises the real Source-chain helper");
    }else require(fixed.at("contacts")==input.at("contacts")&&replay.at("physicalContactPeak")==1,"A whole-chart one-contact peak cannot silently grow to two for a helper");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"The new helper never steals the original genuine Sky input");
  }
  for(bool reflected:{false,true})for(bool has_gap:{false,true}){
    auto aff=parse_aff(has_gap?
      "AudioOffset:0\n-\ntiming(0,160,4);arc(20,40,.5,.5,s,1,1,0,none,false)[arctap(20)];arc(100,299,.5,.5,s,1,1,0,none,false);arc(300,393,.5,0,s,1,0,0,none,false);arc(300,393,.5,1,s,1,0,1,none,false);":
      "AudioOffset:0\n-\ntiming(0,160,4);arc(20,40,.5,.5,s,1,1,0,none,false)[arctap(20)];arc(100,300,.5,.5,s,1,1,0,none,false);arc(300,393,.5,0,s,1,0,0,none,false);arc(300,393,.5,1,s,1,0,1,none,false);");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;const judgment::Object *blue=nullptr,*press=nullptr;
    for(const auto &o:source.objects){if(o.kind=="sky")press=&o;if(o.kind=="arc"&&o.time==300&&int(o.arc.color)==(reflected?1:0))blue=&o;}
    require(blue&&press,"Protected gap fixture retains the real down and original authored branch");json path=json::array();
    for(double t=press->time;t<393;t+=4)path.push_back({{"timeMs",t},{"point",source.target(*blue,t)}});
    path.push_back({{"timeMs",300},{"point",source.target(*blue,300)}});std::sort(path.begin(),path.end(),[](const json &a,const json &b){return a.at("timeMs")<b.at("timeMs");});path.push_back({{"timeMs",393},{"point",source.target(*blue,393)}});
    auto c=fixture_contact("colored-prefix-and-gray-branches",reflected?"R.index":"L.index",press->time,393,path);c["pressSource"]=press->id;for(const auto &o:source.objects)c["sources"].push_back(o.id);
    auto input=plan(json::array({c,contact("later-peak-left","L.index",1000,1100,{.5,y},{.5,y}),contact("later-peak-right","R.index",1000,1100,{.5,y},{.5,y})}));input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").empty()&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0&&schedule::measure_touch_area_stability(source,input,input.at("report")).at("belowThresholdCount")==1,"Colored prefix followed by legal gray shared credit reproduces only the branch TA defect");
    auto fixed=schedule::repair_incidental_gray_margins(source,input);auto replay=schedule::check(source,fixed);
    if(has_gap){
      require(replay.at("issues").empty()&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0&&schedule::measure_touch_area_stability(source,fixed,replay).at("belowThresholdCount")==0,"A protected empty gap admits real older-helper and newer-carrier downs in either mirror frame");
      require(fixed.at("contacts")[0].at("id")==c.at("id")&&fixed.at("contacts")[0].at("pressSource")==press->id&&fixed.at("contacts")[0].at("startMs")==press->time&&fixed.at("contacts")[0].at("endMs")==299,"The original genuine Sky input remains on its physical prefix until the actual protected tail");
      bool used=false,protected_up=false;for(const auto &a:fixed.at("incidentalGrayMarginAudit"))if(a.value("method",std::string{})=="gray-margin-protected-gap-age-reset")used=a.at("protectedTailMs")==299&&a.at("helperDownMs")==299.5&&a.at("grayReentryMs")==300;
      for(const auto &a:replay.at("timelineAudit").at("dye"))protected_up|=a.at("kind")=="protected-up"&&a.at("contact")==c.at("id")&&a.at("timeMs")==299;
      require(used&&protected_up,"The age reset uses native protected-up evidence and a real interior down clock");
    }else{
      // A newer helper can separate the gray fork without resetting the
      // original carrier's age. Only the invented older-helper gap is banned.
      const auto &retained=fixed.at("contacts")[0];
      require(retained.at("id")==c.at("id")&&retained.at("pressSource")==c.at("pressSource")&&retained.at("startMs")==c.at("startMs")&&retained.at("endMs")==c.at("endMs")&&replay.at("issues").empty()&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Touching spans preserve the original physical episode and native color ledger");
      for(const auto &a:fixed.at("incidentalGrayMarginAudit"))require(a.value("method",std::string{})!="gray-margin-protected-gap-age-reset","Touching foreign and gray spans cannot invent a protected empty gap");
      for(std::size_t i=input.at("contacts").size();i<fixed.at("contacts").size();++i){const auto &helper=fixed.at("contacts")[i];
        require(helper.at("startMs").get<double>()>=c.at("startMs").get<double>()&&helper.at("pressSource").is_null(),"A legal fork helper is genuinely newer and cannot steal the original physical down");
      }
    }
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Protected gray reentry preserves the real original Sky row and clock");
    require(schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=schedule::measure_route_motion(input).at("peakSpeed").get<double>()+1e-7,"Protected gap reentry does not increase the physical route peak");
  }
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,200,4);arc(1000,1149,.5,1.25,sisi,1,0,1,none,false);");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;const auto &o=source.objects.front();json path=json::array();
    for(double t=o.time;t<o.end;t+=4)path.push_back({{"timeMs",t},{"point",source.target(o,t)}});
    path.push_back({{"timeMs",o.end},{"point",source.target(o,o.end)}});
    auto c=fixture_contact("forged-gray",reflected?"R.index":"L.index",o.time,o.end,path);c["sources"]={o.id};auto input=plan(json::array({c}));input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"Isolated wrong-hand Arc has real colored acquisitions");
    input["report"]["issues"]=json::array();input["report"]["status"]="valid";for(auto &h:input["report"]["judgmentHits"])h["nativeColorReleased"]=true;
    auto fixed=schedule::repair_incidental_gray_margins(source,input);
    require(fixed.at("contacts")==input.at("contacts")&&schedule::actual_arc_hand_event_count(source,fixed,fixed.at("report"))>0,"Forged supplied gray hits cannot disguise actual nongray E007 or open the legal-margin repair");
    for(const auto &h:fixed.at("report").at("judgmentHits"))require(!h.value("nativeColorReleased",false),"Margin repair restores the independent producer bit");
  }
  // A Sky at a closed Arc endpoint must not take back its already-scored
  // color after the proper owner lifts. Otherwise the short Sky up poisons
  // the following Arc until its final, marginless judgment.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,200,.25,.75,s,1,.9,0,none,false)[arctap(200)];arc(500,700,.75,.75,s,.9,.8,0,none,false)[arctap(700)];");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;json cs=json::array();
    for(const auto &o:source.objects){
      auto c=contact(o.id.c_str(),reflected?"R.index":"L.index",o.time,o.kind=="sky"?o.time+8:o.end,source.target(o,o.time),source.target(o,o.end));
      c["sources"]={o.id};if(o.kind=="sky")c["pressSource"]=o.id;cs.push_back(c);
    }
    auto input=plan(cs);input["repairOptions"]=json::object();input["report"]=schedule::check(source,input);
    require(input.at("report").at("coverage")==1&&input.at("report").at("issues").size()==1&&input.at("report").at("issues")[0].at("rule")=="T003","Closed-endpoint reacquisition reproduces the real downstream margin defect with complete nominal score");
    bool poisoned=false;for(const auto &e:input.at("report").at("timelineAudit").at("dye"))poisoned|=e.at("kind")=="cooldown-start"&&e.at("timeMs")==208;
    require(poisoned,"The actual short Sky up starts the color debt before the later Arc");
    auto naive=input;for(auto &c:naive["contacts"])if(c.at("endMs")==200){c["endMs"]=201;c["path"].push_back({{"timeMs",201},{"point",c.at("path").back().at("point")}});}
    auto invalid=schedule::check(source,naive);bool overlap=false;for(const auto &e:invalid.at("issues"))overlap|=e.at("rule")=="E005";
    require(overlap,"Extending the old up without retaining a separate later real down violates the same-finger calendar");
    auto fixed=schedule::repair_dye_tracks(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Coupled owner release and real Sky down clear the entire later dye and margin chain");
    require(fixed.contains("protectedGroupEndDownAudit")&&fixed.at("protectedGroupEndDownAudit").size()==1,"The source-derived transaction changes only its actual causal closed-endpoint seam");
    require(fixed.at("contacts").size()==input.at("contacts").size(),"The transaction retains the number and identities of physical input episodes");
    for(std::size_t i=0;i<cs.size();++i){const auto &a=cs[i],&b=fixed.at("contacts")[i];
      require(a.at("id")==b.at("id")&&a.at("finger")==b.at("finger")&&a.at("pressSource")==b.at("pressSource")&&a.at("sources")==b.at("sources"),"Source/contact/finger/down identity remains exact");
      if(a.at("startMs")==200)require(b.at("startMs")==202&&b.at("endMs")==210,"The true Sky down remains distinct, Big-Pure-valid and eight milliseconds long");
      else if(a.at("endMs")==200)require(b.at("startMs")==a.at("startMs")&&b.at("endMs")==201&&b.at("path")[0]==a.at("path")[0],"The old actual owner remains down until after its original Source group ends");
      else require(a==b,"Every unrelated and downstream contact is unchanged");
    }
    require(schedule::review_repair_admission(source,input,fixed).at("admitted")&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=schedule::measure_route_motion(input).at("peakSpeed").get<double>()+1e-7,"The complete transaction preserves the original physical peak");
  }
  // A lone gray carrier needs the idle opposite index when only that
  // color survives. Return through a later native gray span before the
  // borrowed index's next genuine down; retain the opening Sky unchanged.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,199,.5,.5,s,0,0,0,none,false);arc(0,200,.5,.5,s,0,0,1,none,false);arc(200,400,.5,.6,s,0,1,0,none,false);arc(400,600,.6,.7,s,1,1,0,none,false);timinggroup(noinput){arc(400,600,.6,.7,s,1,1,1,none,false);};arc(0,0,.5,.5,s,0,0,0,none,true)[arctap(0)];(400,1);");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double yy){return json{{"timeMs",t},{"point",{reflected?1-x:x,yy}}};};
    auto carrier=fixture_contact("gray-carrier",reflected?"L.index":"R.index",0,624,{k(0,.5,1./8.5),k(8,.5,1./8.5),k(199,.5,1./8.5),k(200,.5,1./8.5),k(400,.6,y),k(600,.7,y),k(624,.7,y)});
    json down;for(const auto &o:source.objects){if(o.kind=="tap"){down=contact("later-real-down",reflected?"R.index":"L.index",400,408,o.point,o.point);down["pressSource"]=o.id;down["sources"]={o.id};}
      else {carrier["sources"].push_back(o.id);if(o.kind=="sky")carrier["pressSource"]=o.id;}}
    auto peak=fixture_contact("unchanged-transfer",carrier.at("finger").get<std::string>().c_str(),1000,1100,{k(1000,0,y),k(1100,1,y)});
    auto input=plan({carrier,down,peak});input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").size()==1&&input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==1,"Single gray carrier reproduces only the real opposite-color acquisition after separation");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Real idle-index entry and native gray return close the entire ordinary-color duty");
    require(fixed.at("contacts")[0].at("id")==carrier.at("id")&&fixed.at("contacts")[0].at("pressSource")==carrier.at("pressSource")&&fixed.at("contacts")[0].at("startMs")==0&&fixed.at("contacts")[0].at("path")[0]==carrier.at("path")[0]&&fixed.at("contacts")[0].at("path")[1]==carrier.at("path")[1],"The original Sky down and complete opening dwell remain on the original controller");
    require(fixed.at("contacts")[1]==down&&fixed.at("contacts")[2]==peak&&replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Both real input identities/clocks and the unrelated transfer remain exact");
    bool used=false;for(const auto &e:fixed.at("arcHandRepairAudit"))used|=e.value("method",std::string{})=="single-carrier-native-gray-handoff";
    require(used&&schedule::review_repair_admission(source,input,fixed).at("admitted")&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=10+1e-7,"Both frames exercise the bounded native-gray handoff within the original physical peak");
  }
  // The proper index already owns a separate Hold when the shared gray
  // head separates. The freed index must take that same Hold on its calendar.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,95,4);arc(0,157,.5,.5,s,1,1,1,none,false)[arctap(0)];arc(158,315,.5,.5,s,1,1,0,none,false);arc(158,316,.5,.5,s,1,1,1,none,false);arc(316,474,.5,.5,s,1,1,0,none,false);hold(316,474,4);");
    if(reflected)for(auto &e:aff["events"]){
      if(e["kind"]=="arc")e["color"]=1-e.at("color").get<int>();
      if(e["kind"]=="hold")e["lane"]=5-e.at("lane").get<int>();
    }
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    const char *old_hand=reflected?"L.index":"R.index",*proper=reflected?"R.index":"L.index";
    auto carrier=contact("shared-prefix",old_hand,0,474,{.5,y},{.5,y});
    json peer;
    for(const auto &o:source.objects){
      if(o.kind=="hold"){peer=contact("hold-duty",proper,337,339,o.point,o.point);peer["sources"]={o.id};}
      else{carrier["sources"].push_back(o.id);if(o.kind=="sky")carrier["pressSource"]=o.id;}
    }
    auto remote=contact("remote-transfer",old_hand,1100,1160,{0,y},{1,y});
    auto input=plan({carrier,peer,remote});input["report"]=schedule::check(source,input);
    require(input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==1,"Shared head and concurrent Hold expose one true opposite-hand acquisition");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("coverage")==1&&replay.at("issues").empty()&&replay.at("timelineAudit").at("ambiguities").empty(),"Both separated roles and the complete prior score replay cleanly");
    auto exchanged=peer;exchanged["finger"]=old_hand;
    require(fixed.at("contacts")[1]==exchanged&&fixed.at("contacts")[2]==remote&&replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Only the Hold controller changes, with all original input rows and the remote route preserved");
    bool used=false;for(const auto &row:fixed.at("arcHandRepairAudit"))used|=row.value("method",std::string{})=="gray-exit-companion-exchange";
    require(used&&schedule::review_repair_admission(source,input,fixed).at("admitted"),"Both frames use the gray prefix to exchange the occupied physical roles");
  }
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,180,4);arc(0,0,.5,.5,s,1,1,0,none,true)[arctap(0)];arc(0,500,.5,.5,s,1,1,0,none,false);(180,1);(320,4);");
    if(reflected)for(auto &e:aff["events"]){
      if(e["kind"]=="arc")e["color"]=1-e.at("color").get<int>();
      if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();
    }
    auto chart=execution::prepare(aff,false);const auto &source=*chart.judgments;
    const char *wrong=reflected?"L.index":"R.index",*proper=reflected?"R.index":"L.index";
    auto carry=contact("long-control",wrong,0,500,{.5,y},{.5,y});json cs=json::array();
    for(const auto &o:source.objects){
      if(o.kind=="tap"){auto tap=contact(o.id.c_str(),proper,o.time,o.time+8,o.point,o.point);tap["pressSource"]=o.id;tap["sources"]={o.id};cs.push_back(tap);}
      else {carry["sources"].push_back(o.id);if(o.kind=="sky")carry["pressSource"]=o.id;}
    }
    cs.push_back(carry);auto input=plan(cs);input["report"]=schedule::check(source,input);
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0&&replay.at("issues").empty()&&replay.at("coverage")==1,"A colored carry and both overlapping true downs exchange hands as a unit");
    for(std::size_t i=0;i<cs.size();++i){auto expected=cs[i];expected["finger"]=cs[i].at("finger")==wrong?proper:wrong;require(fixed.at("contacts")[i]==expected,"Every path, down, source declaration and endpoint survives the paired calendar exchange");}
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Both orientations preserve the exact input ledger");
  }
  // The old coupled-reset head is natively colorless, so its shared judgment
  // is legal under the user's E007 rule and must not trigger hand repairs.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,139,4);(0,2);arc(569,1000,.5,.5,s,0,0,1,none,false);arc(893,1001,-.25,-.25,s,0,0,0,none,false);arc(1000,1431,.5,.5,s,0,0,0,none,false);arc(1001,1324,.5,1,sisi,0,1,1,none,false);arc(1324,1432,1,1,s,1,1,1,none,false);");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double yy){return json{{"timeMs",t},{"point",{reflected?1-x:x,yy}}};};
    auto origin=fixture_contact("clock-origin",reflected?"R.index":"L.index",0,8,{k(0,.25,0),k(8,.25,0)});
    for(const auto &o:source.objects)if(o.kind=="tap"){origin["pressSource"]=o.id;origin["sources"].push_back(o.id);}
    json path=json::array();std::set<double> clocks{500,569,980,1000,1001,1324,1432,1500};
    for(double t=1005;t<1324;t+=4)clocks.insert(t);
    for(double t:clocks){double v=std::sin(std::clamp((t-1001)/323,0.,1.)*std::acos(-1.)/2);path.push_back(k(t,.5+.5*v,1./8.5+4.5/8.5*v+.2019781));}
    auto wrong=fixture_contact("incidental",reflected?"L.index":"R.index",500,1500,path);
    auto proper=fixture_contact("proper",reflected?"R.index":"L.index",500,1500,{k(500,-.25,1./8.5),k(1500,-.25,1./8.5)});
    auto peak=fixture_contact("existing-peak",reflected?"L.index":"R.index",3000,3020,{k(3000,0,y),k(3020,.725,y)});
    auto input=plan(json::array({origin,wrong,proper,peak}));input["report"]=schedule::check(source,input);input["repairOptions"]=json::object();
    bool released_head=false;for(const auto &h:input.at("report").at("judgmentHits"))
      if(h.at("contact")==wrong.at("id")&&h.at("timeMs")==1000&&h.value("nativeColorReleased",false))released_head=true;
    require(released_head&&input.at("report").at("issues").empty()&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"The actual released head is legal without a fixed-hand waiver or a replacement controller");
    auto boundary=schedule::freeze_extra_boundary(source,input);
    auto fixed=schedule::repair_dye_tracks(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Both Source frames retain complete legal shared-head replay");
    require(fixed.at("contacts")==input.at("contacts"),"A legal native released head preserves every actual contact and unrelated transfer");
    for(std::size_t i:{1,2})require(fixed.at("contacts")[i].at("startMs")==500&&fixed.at("contacts")[i].at("endMs")==1500&&fixed.at("contacts")[i].at("pressSource").is_null(),"Coupled visit retains both real controller clocks without another down");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions")&&schedule::preserves_extra_boundary(source,boundary,fixed,replay,false),"Coupled visit preserves the complete actual input and extra boundary");
    require(schedule::measure_route_motion(fixed)==schedule::measure_route_motion(input)&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=36.25+1e-7,"The unchanged legal released head preserves the complete original physical motion");
  }
  // A genuine Sky down also scores a moving Arc head. Its untouched dwell
  // needs a stationary temporal tail, rather than an immediate moving chase.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(1000,1187,0,1,s,1,0,1,none,false)[arctap(1000)];");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double yy){return json{{"timeMs",t},{"point",{reflected?1-x:x,yy}}};};
    const char *finger=reflected?"L.index":"R.index";
    auto down=fixture_contact("genuine-sky-head",finger,1000,1008,{k(1000,0,y),k(1008,0,y)});
    auto continuation=fixture_contact("later-continuation",finger,1093.5,1191,{k(1093.5,.582,.38235294117647056),k(1187,1,1./8.5),k(1191,1,1./8.5)});
    auto transfer=fixture_contact("original-transfer",finger,2000,2100,{k(2000,0,y),k(2100,1,y)});
    for(const auto &o:source.objects){down["sources"].push_back(o.id);if(o.kind=="sky")down["pressSource"]=o.id;else continuation["sources"].push_back(o.id);}
    auto input=plan(json::array({down,continuation,transfer}));input["report"]=schedule::check(source,input);input["repairOptions"]=json::object();
    require(input.at("report").at("issues").size()==1&&input.at("report").at("issues")[0].at("rule")=="T003","Genuine short down reproduces only the moving-head temporal margin defect");
    auto boundary=schedule::freeze_extra_boundary(source,input);
    auto fixed=schedule::repair_dye_tracks(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Stationary down tail fully closes the real moving-head margin in both frames");
    require(fixed.at("contacts")[0].at("startMs")==1000&&fixed.at("contacts")[0].at("endMs")==1024&&fixed.at("contacts")[0].at("pressSource")==down.at("pressSource"),"Margin tail retains the actual down and extends only its up");
    require(fixed.at("contacts")[0].at("path")[0]==down.at("path")[0]&&fixed.at("contacts")[0].at("path")[1]==down.at("path")[1]&&fixed.at("contacts")[1]==continuation&&fixed.at("contacts")[2]==transfer,"Real dwell and all other controller paths remain exact");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions")&&schedule::preserves_extra_boundary(source,boundary,fixed,replay,false),"Short down tail preserves actual input and extra-finger state");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted")&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=schedule::measure_route_motion(input).at("peakSpeed").get<double>()+1e-7,"Short down tail retains the original physical peak");
    require(fixed.at("replayRepairs")[0].at("method")=="short-down-source-head-margin","Both frames exercise the stationary temporal-tail closure");
  }
  // A late incidental hit must not push the proper hand's up onto its next
  // real down. Taking the Source head leaves the original transfer available.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,2);(1040,3);arc(1000,1100,.5,.5,s,1,1,0,none,false);arc(1040,1140,.5,.5,s,1,1,1,none,false);");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double yy){return json{{"timeMs",t},{"point",{reflected?1-x:x,yy}}};};
    auto owner=fixture_contact("head-owner",reflected?"R.index":"L.index",0,1000,{k(0,.25,0),k(8,.25,0),k(980,.5,y),k(1000,.5,y)});
    auto down=fixture_contact("next-real-down",reflected?"R.index":"L.index",1040,1048,{k(1040,.75,0),k(1048,.75,0)});
    auto wrong=fixture_contact("late-incidental",reflected?"L.index":"R.index",200,1200,{k(200,1,y),k(1000,1,y),k(1028.936170212766,.5,y),k(1200,.5,y)});
    auto peak=fixture_contact("existing-transfer-peak",reflected?"L.index":"R.index",2000,2010,{k(2000,0,y),k(2010,1,y)});
    for(const auto &o:source.objects){if(o.kind=="tap"){auto &c=o.time==0?owner:down;c["pressSource"]=o.id;c["sources"].push_back(o.id);}else if(o.kind=="arc")wrong["sources"].push_back(o.id);}
    auto input=plan(json::array({owner,down,wrong,peak}));input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"Late incidental fixture reproduces actual wrong-hand events");
    auto late=input;late["contacts"][0]["endMs"]=1040;late["contacts"][0]["path"].push_back(k(1040,.5,y));
    require(!schedule::review_repair_admission(source,input,late).at("admitted"),"A late up at the different-point next down remains physically rejected");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Source-head terminal recovery preserves every judgment with the proper hand");
    auto at=std::find_if(fixed.at("contacts").begin(),fixed.at("contacts").end(),[](const json &c){return c.at("id")=="head-owner";});
    require(at!=fixed.at("contacts").end()&&at->at("endMs")==1024,"Source-head margin ends before the unchanged next down");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted")&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=100+1e-7,"Source-head margin retains the existing physical peak");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Source-head recovery preserves both actual downs");
    bool used=false;for(const auto &e:fixed.at("arcHandRepairAudit"))used|=e.value("method",std::string{})=="required-hand-source-head-margin-hold";
    require(used,"Late incidental fixture exercises the Source-head candidate in both frames");
  }
  // A timinggroup with a delayed first timing exposes its future first Arc
  // at earlier scroll positions. Avoid the real acquisition until a proper
  // present-time duty releases both colors; do not use authored time bounds.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,3);arc(400,500,1,1,s,1,1,1,none,false);timinggroup(){timing(6000,150,4);arc(6000,6200,1,1,s,1,1,0,none,false);};");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double yy){return json{{"timeMs",t},{"point",{reflected?1-x:x,yy}}};};
    auto early=fixture_contact("early-carried-down",reflected?"L.index":"R.index",0,800,{k(0,.75,0),k(8,.75,0),k(400,1,y),k(480,1,y),k(520,.5,y),k(800,.5,y)});
    auto late=fixture_contact("future-proper-owner",reflected?"R.index":"L.index",5980,6240,{k(5980,1,y),k(6240,1,y)});
    for(const auto &o:source.objects){if(o.kind=="tap"){early["pressSource"]=o.id;early["sources"].push_back(o.id);}else if(o.kind=="arc")(o.time==400?early:late)["sources"].push_back(o.id);}
    auto input=plan(json::array({early,late}));input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"Delayed timinggroup fixture reproduces a future Source acquisition");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Actual visible-episode clearance keeps present and future judgments with their proper hands");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted")&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=schedule::measure_route_motion(input).at("peakSpeed").get<double>()+1e-7,"Visible-episode clearance retains the original physical peak");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Visible-episode clearance retains the real carried down");
    bool used=false;for(const auto &e:fixed.at("arcHandRepairAudit"))used|=e.value("method",std::string{})=="revisited-source-control-clearance";
    require(used,"Delayed timinggroup fixture exercises the actual visibility-based candidate in both frames");
  }
  // Both separated columns contain both colors. Native color release makes
  // one physical controller per column legal; no cross-column weave is needed.
  for(bool reflected:{false,true})for(int stagger:{0,1}){
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);arc(1000,3800,.25,-.25,s,0,0,1,none,false);arc(1000,3800,.75,1.25,s,0,0,0,none,false);";
    text+="arc(1000,"+std::to_string(3800+stagger)+",.25,-.25,s,0,0,0,none,false);arc(1000,"+std::to_string(3800+stagger)+",.75,1.25,s,0,0,1,none,false);";
    auto aff=parse_aff(text);if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x){return json{{"timeMs",t},{"point",{reflected?1-x:x,1./8.5}}};};
    auto left=fixture_contact("fixed-right-column",reflected?"R.index":"L.index",0,3800,{k(0,.75),k(1000,.75),k(3800,1.25)});
    auto right=fixture_contact("fixed-left-column",reflected?"L.index":"R.index",0,3800,{k(0,.25),k(1000,.25),k(3800,-.25)});
    auto transfer=fixture_contact("existing-wide-transfer",reflected?"L.index":"R.index",5000,5100,{k(5000,0),k(5100,1)});
    for(const auto &o:source.objects)if(o.kind=="arc"){
      if(schedule::arc_hand_allowed(o,left.at("finger"))&&o.arc.x0==(reflected?.25:.75))left["sources"].push_back(o.id);
      if(schedule::arc_hand_allowed(o,right.at("finger"))&&o.arc.x0==(reflected?.75:.25))right["sources"].push_back(o.id);
    }
    auto input=plan(json::array({left,right,transfer}));input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").empty()&&input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"Coincident opposite-color columns have complete legal native released judgments");
    for(const auto &h:input.at("report").at("judgmentHits"))require(h.value("nativeColorReleased",false),"Every coincident-column judgment carries native release evidence");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Shared-column control remains independently legal in both frames");
    require(fixed.at("contacts")==input.at("contacts")&&schedule::measure_route_motion(fixed)==schedule::measure_route_motion(input)&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=10+1e-7,"Native released columns retain every contact and their complete physical motion without a weave");
  }
  // A short alternating chain releases and reacquires color repeatedly. A
  // controller which drifts into the common box must be separated together
  // with its peer, not move the steal to the next authored unit.
  for(bool reflected:{false,true})for(bool crossed:{false,true}){
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);";
    for(int i=0;i<16;++i){const int start=200+44*i;const double x=i%2?.58:.42;
      text+="arc("+std::to_string(start)+","+std::to_string(start+66)+","+std::to_string(x)+","+std::to_string(x)+",s,0,0,"+std::to_string(i%2)+",none,false);";}
    auto aff=parse_aff(text);
    if(crossed)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();}
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x){if(crossed)x=1-x;return json{{"timeMs",t},{"point",{reflected?1-x:x,1./8.5}}};};
    auto left=fixture_contact("chain-left",reflected?"R.index":"L.index",0,1400,{k(0,.334),k(486,.334),k(526,.42),k(1400,.42)});
    auto right=fixture_contact("chain-right",reflected?"L.index":"R.index",0,1400,{k(0,.58),k(1400,.58)});
    for(const auto &o:source.objects)if(o.kind=="arc")(schedule::arc_hand_allowed(o,left.at("finger"))?left:right)["sources"].push_back(o.id);
    auto input=plan(json::array({left,right}));input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"Alternating chain reproduces actual wrong-hand acquisitions");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1,"Paired clearance preserves every alternating-chain judgment");
    require(schedule::actual_arc_hand_event_count(source,fixed,replay)==0&&replay.at("physicalContactPeak").get<int>()==2,"Paired clearance eliminates actual events with two fingers");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted"),"Paired clearance retains transition-motion admission");
    bool used=false;for(const auto &e:fixed.at("arcHandRepairAudit"))used|=e.value("method",std::string{})=="paired-controller-clearance-corridor";
    require(used,"Alternating-chain regression exercises atomic paired clearance in both orientations");
  }
  // An opposite-color neighbor releases both sibling colors; the actual
  // common carrier can score both without changing fingers or declarations.
  for(bool reflected:{false,true}){
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);";
    for(int i=0;i<5;++i){int t=200+76*i;
      text+="arc("+std::to_string(t)+","+std::to_string(t+100)+",.5,.5,s,0,0,1,none,false);";
      for(const char *x:{".38",".63"})text+="arc("+std::to_string(t+1)+","+std::to_string(t+57)+","+x+","+x+",s,0,0,0,none,false);";}
    auto aff=parse_aff(text);if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x){return json{{"timeMs",t},{"point",{reflected?1-x:x,1./8.5}}};};
    auto left=fixture_contact("shared-blue",reflected?"R.index":"L.index",201,700,{k(201,.254),k(700,.254)});
    auto right=fixture_contact("earlier-red",reflected?"L.index":"R.index",200,700,{k(200,.5),k(700,.5)});
    for(const auto &o:source.objects)if(o.kind=="arc")right["sources"].push_back(o.id);
    auto input=plan(json::array({left,right}));input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").empty()&&input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"Native released sibling sharing is legal with complete coverage");
    auto relabeled=input;
    relabeled["contacts"][0]["sources"]=json::array();relabeled["contacts"][1]["sources"]=json::array();
    for(const auto &o:source.objects)if(o.kind=="arc")relabeled["contacts"][schedule::arc_hand_allowed(o,left.at("finger"))?0:1]["sources"].push_back(o.id);
    auto relabeled_report=schedule::check(source,relabeled);
    require(relabeled_report.at("issues").empty()&&relabeled_report.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,relabeled,relabeled_report)==0,"Source declarations cannot alter actual native sharing legality or coverage");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Common-box carrier covers both siblings without acquiring the wrong color");
    require(fixed.at("contacts")==input.at("contacts")&&schedule::measure_route_motion(fixed)==schedule::measure_route_motion(input),"Legal native released siblings preserve the complete physical control");
  }
  // Staggered static endpoints alternate which color is present alone. A
  // shared box needs both controllers' real gray reentries; Source ordering
  // must not select the incidental older hand at the next sibling endpoint.
  for(bool reflected:{false,true})for(bool future_tail:{false,true}){
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);";
    for(int i=0;i<5;++i){int t=200+76*i;
      text+="arc("+std::to_string(t)+","+std::to_string(t+56)+",.5,.5,s,0,0,1,none,false);";
      for(const char *x:{".38",".63"})text+="arc("+std::to_string(t+1)+","+std::to_string(t+57)+","+x+","+x+",s,0,0,0,none,false);";
    }
    if(future_tail)text+="arc(1100,1200,1,1,s,0,0,0,none,false);arc(1100,1200,1,1,s,0,0,1,none,false);";
    auto aff=parse_aff(text);if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x){return json{{"timeMs",t},{"point",{reflected?1-x:x,1./8.5}}};};
    auto left=fixture_contact("gray-shared-blue",reflected?"R.index":"L.index",201,700,{k(201,.254),k(700,.254)});
    auto right=fixture_contact("gray-shared-red",reflected?"L.index":"R.index",200,700,{k(200,.5),k(700,.5)});
    auto transfer=fixture_contact("existing-transfer",reflected?"L.index":"R.index",900,1000,{k(900,0),k(1000,1)});
    if(future_tail){right["endMs"]=1400;right["path"]={k(200,.5),k(700,.5),k(900,0),k(1000,1),k(1400,1)};}
    for(const auto &o:source.objects)if(o.kind=="arc")right["sources"].push_back(o.id);
    auto input=plan(future_tail?json::array({left,right}):json::array({left,right,transfer}));input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"Staggered siblings reproduce actual wrong-color ownership");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Paired common boxes remove the real non-released sibling acquisitions");
    if(future_tail){
      bool future_hit=false;for(const auto &h:replay.at("judgmentHits"))if(h.at("timeMs").get<double>()>=1100){future_hit=true;require(h.value("nativeColorReleased",false),"The independent coincident future pair is natively released");}
      require(future_hit,"Gray prefix repair preserves actual future tail coverage");
    }
    require(replay.at("coverage")==1,"Paired common boxes preserve every old judgment");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted")&&schedule::measure_route_motion(fixed).at("peakSpeed").get<double>()<=10+1e-7,"Gray reentries retain the existing physical peak");
    require(schedule::actual_arc_hand_event_count(source,fixed,replay)<schedule::actual_arc_hand_event_count(source,input,input.at("report")),"Staggered common-box repair makes strict actual-event progress in both frames");
  }
  // A short lifted gap lets the future blue controller steal red. Recovering
  // only nominal color exposes both handoff margins; close them atomically.
  for(bool reflected:{false,true}){
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);(0,3);(100,2);";
    for(int color=0;color<2;++color)for(int i=0;i<4;++i){int t=(color?200:400)+50*i;double x=1-.25*i;
      text+="arc("+std::to_string(t)+","+std::to_string(t+50)+","+std::to_string(x)+","+std::to_string(x-.25)+",s,1,.99,"+std::to_string(color)+",none,false);";}
    auto aff=parse_aff(text);if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double yy){return json{{"timeMs",t},{"point",{reflected?1-x:x,yy}}};};
    auto red=fixture_contact("red-down",reflected?"L.index":"R.index",0,260,{k(0,.75,0),k(8,.75,0),k(200,1,y),k(230,.75,y-.005),k(260,.75,y-.001)});
    auto blue=fixture_contact("blue-down",reflected?"R.index":"L.index",100,460,{k(100,.25,0),k(108,.25,0),k(400,1,y),k(430,.75,y-.005),k(460,.75,y-.001)});
    auto red_next=fixture_contact("red-next",reflected?"L.index":"R.index",280,400,{k(280,.5,y),k(300,.5,y),k(330,.25,y-.005),k(370,.25,y),k(400,0,y-.005)});
    auto blue_next=fixture_contact("blue-next",reflected?"R.index":"L.index",480,600,{k(480,.5,y),k(500,.5,y),k(530,.25,y-.005),k(570,.25,y),k(600,0,y-.005)});
    for(const auto &o:source.objects){if(o.kind=="tap"){auto &c=o.time==0?red:blue;c["pressSource"]=o.id;c["sources"].push_back(o.id);}
      else if(o.kind=="arc"){bool is_red=schedule::arc_hand_allowed(o,red.at("finger"));auto &c=is_red?(o.time<300?red:red_next):(o.time<500?blue:blue_next);c["sources"].push_back(o.id);}}
    auto input=plan(json::array({red,blue,red_next,blue_next}));input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"Lifted handoff fixture reproduces actual wrong-color ingress");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Smooth ingress and real continuous handoffs close color and margin together");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted"),"Continuous handoffs preserve the original transfer peak");
    require(replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Continuous handoffs preserve both actual downs");
    bool used=false;for(const auto &e:fixed.at("arcHandRepairAudit"))used|=e.value("method",std::string{})=="incidental-owner-smooth-continuation-corridor";
    require(used,"Lifted handoff fixture exercises the atomic smooth continuation candidate");
  }
  // A terminal tick shared with an opposite-color neighbor is natively
  // released. Keeping the real exclusive up requires no hand repair.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(-100,600,.7,.7,s,1,1,1,none,false);arc(0,79,.5,.55,s,1,.9,0,none,false);arc(79,158,.55,.6,s,1,.9,0,none,false);arc(0,0,.5,.5,s,1,1,0,none,true)[arctap(0)];arc(119,119,.55,.55,s,.9,.9,0,none,true)[arctap(119)];");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;double yy=(1+4.5*.9)/8.5;
    auto k=[&](double t,double x,double h){return json{{"timeMs",t},{"point",{reflected?1-x:x,h}}};};
    auto red=fixture_contact("earlier-color",reflected?"L.index":"R.index",-100,600,{k(-100,.95,y),k(-60,.7,y),k(600,.7,y)});
    auto blue=fixture_contact("exclusive-up",reflected?"R.index":"L.index",0,79,{k(0,.5,y),k(8,.5,y),k(79,.55,yy)});
    auto next=fixture_contact("next-real-down",reflected?"R.index":"L.index",119,127,{k(119,.55,yy),k(127,.55,yy)});
    for(const auto &o:source.objects){if(o.kind=="sky"){auto &c=o.time==0?blue:next;c["pressSource"]=o.id;c["sources"].push_back(o.id);}else if(o.kind=="arc"){
      if(schedule::arc_hand_allowed(o,red.at("finger")))red["sources"].push_back(o.id);else if(o.time==0)blue["sources"].push_back(o.id);}}
    auto input=plan(json::array({red,blue,next}));input["report"]=schedule::check(source,input);
    require(input.at("report").at("issues").empty()&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"Native released terminal tick is legal at the original up");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Terminal hold closes both ownership and shared margin");
    auto old_downs=input.at("report").at("timelineAudit").at("physicalInputConsumptions"),new_downs=replay.at("timelineAudit").at("physicalInputConsumptions");
    for(auto &down:new_downs)for(const auto &old:old_downs)if(down.at("source")==old.at("source")&&down.at("contact")==old.at("contact")&&std::abs(down.at("timeMs").get<double>()-old.at("timeMs").get<double>())<1e-7)down["timeMs"]=old.at("timeMs");
    require(new_downs==old_downs,"Terminal hold retains both original real downs");
    require(fixed.at("contacts")==input.at("contacts"),"Legal released terminal sharing retains all original controller clocks and paths");
  }
  // A proper future route may have no own hit yet because its tick was stolen.
  // Releasing its real down must not discard that reachable recovery route.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,168,4);(0,3);arc(0,267,0,.75,sisi,1,0,0,none,false);arc(20,100,.5,.5,s,0,0,1,none,false);arc(178,267,.65,1,s,.14,1,1,none,false);");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();
    }else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x,double h){return json{{"timeMs",t},{"point",{reflected?1-x:x,h}}};};
    auto proper=fixture_contact("reachable-future",reflected?"R.index":"L.index",0,267,{k(0,.5447058823529412,0),k(8,.5447058823529412,0),k(178,.9,0),k(200,.61,.2),k(267,.75,1./8.5)});
    auto peer=fixture_contact("stolen-owner",reflected?"L.index":"R.index",178,446,{k(178,.65,(1+4.5*.14)/8.5),k(267,1,y),k(446,1,y)});
    const judgment::Object *duty=nullptr;
    for(const auto &o:source.objects){if(o.kind=="tap"){proper["pressSource"]=o.id;proper["sources"].push_back(o.id);}else if(o.kind=="arc"){
      if(schedule::arc_hand_allowed(o,proper.at("finger"))){proper["sources"].push_back(o.id);duty=&o;}else peer["sources"].push_back(o.id);}}
    require(duty&&source.accepts(*duty,proper.at("path")[3].at("point").get<judgment::Point>(),200),"Future duty has a real geometric witness");
    auto input=plan(json::array({proper,peer}));input["report"]=schedule::check(source,input);
    bool own_hit=false;for(const auto &h:input.at("report").at("judgmentHits"))own_hit|=h.at("contact")==proper.at("id")&&h.at("source")==duty->id;
    require(!own_hit&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"A stolen tick hides the proper carrier's actual duty");
    auto fixed=schedule::repair_arc_hand_controls(source,input);bool retained=false;
    for(const auto &c:fixed.at("contacts"))if(c.at("id")==proper.at("id"))retained=c.at("endMs").get<double>()>8;
    require(retained&&fixed.at("contacts")==input.at("contacts"),"Recovery cannot discard the reachable route when its later shared judgment is natively released");
    auto replay=schedule::check(source,fixed);
    require(schedule::actual_arc_hand_event_count(source,fixed,replay)==schedule::actual_arc_hand_event_count(source,input,input.at("report")),"Unresolved earlier non-released acquisitions remain explicit after preserving the route");
  }
  // Authored near-simultaneous inputs cannot roll through the same finger.
  // The idle peer can take a standalone down at its unchanged actual clock.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,3);arc(1,1,.25,.25,s,1,1,0,none,true)[arctap(1)];(500,3);arc(501,501,.25,.25,s,1,1,0,none,true)[arctap(501)];");
    if(reflected)for(auto &e:aff["events"]){if(e["kind"]=="arc"){e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();}else if(e["kind"]=="tap")e["lane"]=5-e.at("lane").get<int>();}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;json cs=json::array();
    for(const auto &o:source.objects)if(o.kind=="tap"||o.kind=="sky"){
      double t=o.time+(o.kind=="sky"?20:0);auto point=o.point;if(o.kind=="tap")point={reflected?1-.5447058823529412:.5447058823529412,.27058823529411763};
      auto c=contact(o.id.c_str(),reflected?"R.index":"L.index",t,t+8,point,point);c["pressSource"]=o.id;c["sources"].push_back(o.id);cs.push_back(c);}
    auto input=plan(cs);input["report"]=schedule::check(source,input);int rolls=0;for(const auto &e:input.at("report").at("issues"))rolls+=e.at("rule")=="T001";
    require(rolls==2&&input.at("report").at("coverage")==1,"Both rolled chord packets reproduce real input legality failures");
    auto fixed=schedule::repair_dye_tracks(source,input,true);auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("coverage")==1,"Idle-peer down roles close both simultaneous input packets");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted"),"Idle-peer input roles preserve the actual transfer budget");
    for(const auto &old:cs){auto found=std::find_if(fixed.at("contacts").begin(),fixed.at("contacts").end(),[&](const json &c){return c.at("id")==old.at("id");});
      require(found!=fixed.at("contacts").end()&&found->at("pressSource")==old.at("pressSource")&&found->at("startMs")==old.at("startMs")&&found->at("endMs")==old.at("endMs"),"Offloading retains each real down, source and clock");}
    require(fixed.contains("rolledInputRepairAudit")&&fixed.at("rolledInputRepairAudit").size()==2,"Both packets use ordinary idle-index offloading");
  }
  // A single-sided fix at a gray crossing can steal the opposite head two
  // milliseconds later. Both physical owners must return in one transaction.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,136,4);arc(-220,-110,.5,.25,siso,1,.5,0,none,false);arc(-220,0,1.25,.5,so,0,0,1,none,false);arc(-110,1,.25,.5,sosi,.5,0,0,none,false);arc(2,112,.5,.75,siso,0,.5,1,none,false);arc(2,223,.5,0,si,0,0,0,none,false);arc(112,222,.75,.5,sosi,.5,1,1,none,false);");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e.at("x0").get<double>();e["x1"]=1-e.at("x1").get<double>();e["color"]=1-e.at("color").get<int>();}
    for(auto &e:aff["events"])if(e["kind"]=="arc"){e["time"]=e.at("time").get<double>()+2000;e["end"]=e.at("end").get<double>()+2000;}
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;json left=json::array(),right=json::array();
    auto point=[&](double x,double yy){return judgment::Point{reflected?1-x:x,yy};};
    auto add=[&](json &path,double t,judgment::Point p){path.push_back({{"timeMs",t+2000},{"point",p}});};
    add(left,-1000,point(.5,y));add(right,-1000,point(1.25,1./8.5));add(right,-950,point(.75,1./8.5));
    for(double t=-220;t<=300;t+=2){const judgment::Object *blue=nullptr,*red=nullptr;
      for(const auto &o:source.objects)if(o.kind=="arc"&&o.time<=t+2000&&o.end>=t+2000){if(schedule::arc_hand_allowed(o,reflected?"R.index":"L.index"))blue=&o;else red=&o;}
      if(blue)add(left,t,source.target(*blue,t+2000));if(red)add(right,t,source.target(*red,t+2000));}
    add(left,301,left.back().at("point").get<judgment::Point>());add(right,301,right.back().at("point").get<judgment::Point>());
    auto l=fixture_contact("gray-blue",reflected?"R.index":"L.index",1000,2301,left),r=fixture_contact("gray-red",reflected?"L.index":"R.index",1000,2301,right);
    for(const auto &o:source.objects)if(o.kind=="arc")(schedule::arc_hand_allowed(o,l.at("finger"))?l:r)["sources"].push_back(o.id);
    auto input=plan(json::array({r,l}));input["repairOptions"]=json::object();input["deferredGrayReentryOnly"]=true;input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))>0,"Gray crossing fixture exposes real ownership reentry");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    if(!replay.at("issues").empty())std::cerr<<json{{"pairedGrayReflected",reflected},{"issues",replay.at("issues")},{"dye",input.at("report").at("timelineAudit").at("dye")},{"audit",fixed.at("arcHandRepairAudit")}}.dump()<<std::endl;
    require(replay.at("issues").empty()&&replay.at("coverage")==1&&schedule::actual_arc_hand_event_count(source,fixed,replay)==0,"Paired reentry closes the whole crossing without moving a steal to its peer");
    require(schedule::review_repair_admission(source,input,fixed).at("admitted"),"Paired gray reentry retains physical motion admission");
    bool used=false;for(const auto &e:fixed.at("arcHandRepairAudit"))used|=e.value("method",std::string{})=="paired-gray-source-window-reentry";
    require(used,"Both crossing orientations exercise the complete paired reentry candidate");
  }
  // Tight handoff and coincident diverging heads must replay in either frame.
  for(bool reflected:{false,true})for(int shape=0;shape<2;++shape){
    auto aff=parse_aff(shape==0?
      "AudioOffset:0\n-\ntiming(0,150,4);arc(0,199,.5,.5,s,1,1,1,none,false);arc(200,700,.5,.5,s,1,1,0,none,false);timinggroup(noinput){arc(200,350,.5,.5,s,1,1,1,none,false);};":
      "AudioOffset:0\n-\ntiming(0,150,4);arc(200,1000,.5,0,si,1,1,0,none,false);arc(200,1000,.5,1,si,1,1,1,none,false);");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();
    }
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    json cs=json::array();
    for(const auto &o:source.objects)if(o.kind=="arc"&&!o.auxiliary){
      const bool earlier=shape==0&&o.time==0;
      double start=earlier?0:shape==0?420:(o.arc.color==(reflected?1:0)?100:140);
      double finish=shape==0?700:1040;
      auto c=contact(o.arc.color==0?"blue":"red",o.arc.color==0?"L.index":"R.index",start,finish,source.target(o,o.time),source.target(o,o.end));
      c["sources"]={o.id};c["path"]=json::array();
      auto entry=[&](double at){auto q=source.target(o,std::clamp(at,o.time,o.end));
        if(shape==1&&o.arc.color==(reflected?0:1))q[0]+=(reflected?-1.:1.)*.4*std::clamp((500-at)/200.,0.,1.);
        return q;};
      c["path"].push_back({{"timeMs",start},{"point",entry(start)}});
      for(double at=std::max(start+4,o.time);at<finish;at+=4)c["path"].push_back({{"timeMs",at},{"point",entry(at)}});
      c["path"].push_back({{"timeMs",finish},{"point",source.target(o,o.end)}});cs.push_back(c);
    }
    auto input=plan(cs);input["report"]=schedule::check(source,input);
    if(shape==1){
      require(input.at("report").at("issues").empty()&&input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"Diverging heads share legal native release before their correctly handed separated duties");
      auto fixed=schedule::repair_arc_hand_controls(source,input);
      require(fixed.at("contacts")==input.at("contacts")&&schedule::check(source,fixed).at("issues").empty(),"Legal native released divergence preserves both original controller paths");
      continue;
    }
    require(!input.at("report").at("issues").empty(),"Tight handoff fixture reproduces a genuine acquisition conflict");
    schedule::RedRepairPhase phase(input.at("report"));json audit;
    auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    if(!fixed)std::cerr<<"shape "<<shape<<" "<<input.at("report").at("issues").dump()<<" "<<audit.dump()<<"\n";
    require(fixed&&schedule::actual_arc_hand_event_count(source,*fixed,schedule::check(source,*fixed))==0,"Tight/overlapping repair clears actual E007 in both orientations");
    auto replay=schedule::check(source,*fixed);
    require(replay.at("issues").empty()&&replay.at("physicalContactPeak").get<int>()<=2,"Tight/overlapping repair preserves coverage and two-index peak");
    const auto policy=schedule::finger_policy(source,*fixed,schedule::finger_necessity(source));
    require(policy.at("fingerScopeSupported")&&policy.at("sameHandGeometryCompliant"),"Tight/overlapping repair preserves physical finger policy");
  }
  // The steal occurs upstream of a missing tick: lifting the wrong owner
  // later starts cooldown, so repairing only the E006 clock cannot help.
  for(bool reflected:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,150,.8,.8,s,1,1,1,none,false);arc(200,600,.3,.3,s,1,1,0,none,false);timinggroup(noinput){arc(100,180,.8,.8,s,1,1,0,none,false);};");
    if(reflected)for(auto &e:aff["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();
    }
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto k=[&](double t,double x){return knot(t,reflected?1-x:x);};
    auto wrong=fixture_contact("upstream",reflected?"L.index":"R.index",0,240,{k(0,.8),k(150,.8),k(200,.3),k(240,.3)});
    auto legal=fixture_contact("downstream",reflected?"R.index":"L.index",260,600,{k(260,.3),k(600,.3)});
    for(const auto &o:source.objects)if(o.kind=="arc"&&!o.auxiliary)(schedule::arc_hand_allowed(o,wrong.at("finger"))?wrong:legal)["sources"].push_back(o.id);
    auto input=plan({wrong,legal});input["report"]=schedule::check(source,input);
    bool dyed=false;for(const auto &e:input.at("report").at("issues"))dyed|=e.at("rule")=="E006";
    require(dyed,"Upstream excursion produces downstream E006 cooldown");
    schedule::RedRepairPhase phase(input.at("report"));json audit;auto fixed=schedule::plan_joint_conflict_windows(source,input,audit);
    if(!fixed)std::cerr<<input.at("report").at("issues").dump()<<" "<<audit.dump()<<"\n";
    require(fixed&&schedule::check(source,*fixed).at("issues").empty(),"Causal repair removes upstream steal and downstream E006");
    require(fixed->at("report").at("physicalContactPeak").get<int>()<=2,"Causal cooldown repair retains the two-index limit");
  }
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

  // A Source-certified thumb keeps its identity and duties when a natively
  // released shared head already permits the later continuous entry.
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
    require(input.at("report").at("issues").empty()&&input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"Late thumb's shared head is already legal under native release");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);auto policy=schedule::finger_policy(source,fixed,necessity);
    require(replay.at("issues").empty()&&policy.at("fingerScopeSupported")&&policy.at("sameHandGeometryCompliant"),"Native release still requires independent thumb scope and hand geometry");
    require(fixed.at("contacts")==input.at("contacts")&&replay.at("physicalContactPeak")==input.at("report").at("physicalContactPeak"),"A legal shared head preserves the certified thumb's exact original onset, identity and path");
  }

  // Native released incidental opposite-color judgments must still satisfy
  // the unchanged physical shared-control margin rule.
  {
    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.3,.3,s,1,1,0,none,false);arc(0,1000,.5,.5,s,1,1,1,none,false);"),false);
    const auto &source=*prepared.judgments;
    auto blue=fixture_contact("blue","L.index",0,1000,{knot(0,.3),knot(300,.3),knot(400,.277),knot(600,.277),knot(700,.25),knot(1000,.25)});
    auto red=fixture_contact("red","R.index",20,1000,{knot(20,.72),knot(300,.72),knot(400,.85),knot(500,.85),knot(600,.72),knot(1000,.72)});
    for(const auto &o:source.objects)if(o.kind=="arc"){if(o.arc.color==0)blue["sources"]={o.id};else red["sources"]={o.id};}
    auto input=plan({blue,red});input["report"]=schedule::check(source,input);
    require(schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0&&input.at("report").at("coverage")==1,"Native release permits incidental opposite-color judgments");
    require(input.at("report").at("issues").size()==1&&input.at("report").at("issues")[0].at("rule")=="T003","Native color release does not waive the independent shared-control margin defect");
    auto fixed=schedule::repair_arc_hand_controls(source,input);auto replay=schedule::check(source,fixed);
    require(fixed.at("contacts")==input.at("contacts")&&replay.at("issues")==input.at("report").at("issues"),"Hand repair cannot hide unresolved T003 by treating native release as a general exemption");
  }
  // A Sky down carrying Blue may share a natively released Red onset;
  // the actual discrete down remains unchanged.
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
    require(input.at("report").at("issues").empty()&&input.at("report").at("coverage")==1&&schedule::actual_arc_hand_event_count(source,input,input.at("report"))==0,"Sky carry can score a natively released opposite-color head");
    auto fixed=schedule::repair_arc_hand_controls(source,input);const auto replay=schedule::check(source,fixed);
    require(replay.at("issues").empty()&&replay.at("judgmentHits").size()==source.ticks.size(),"Original Sky carry independently retains every score judgment");
    require(fixed.at("contacts")==input.at("contacts")&&replay.at("timelineAudit").at("physicalInputConsumptions")==input.at("report").at("timelineAudit").at("physicalInputConsumptions"),"Native released Sky carry preserves the genuine down clock, consumed Source and both complete controller paths");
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
        schedule::repair_work_end=schedule::work_usage.replayChecks;
        const auto expired=schedule::repair_deadline;
        exhausted=schedule::repair_dye_tracks(s,*seed,expensive);
        require(schedule::repair_deadline==expired,"Repair restores the expired caller deadline after boundary/final replay");
        require(exhausted.at("repairBudgetExhausted").get<bool>(),"Exhausted parent work budget is reported");
        require(exhausted.contains("replayRepairAudit")&&exhausted.contains("measurements"),"Expired repair retains final diagnostics and measurements");
      }
      require(schedule::repair_deadline==previous,"Parent budget restores the enclosing deadline");
      require(exhausted.at("report")==schedule::check(s,exhausted),"Expired repair returns an independently replayable report");
    }
  }
  // Motion ECO operates on scoring duties, including a continuous Source that
  // extends well beyond the local window. Run all fixtures in both Source frames.
  for(int fixture=0;fixture<3;++fixture){
    json original_contacts,original_stage;double original_peak=0;
    for(bool mirrored:{false,true}){
      const int duration=fixture==2?4000:1000;
      std::string text="AudioOffset:0\n-\ntiming(0,150,4);arc(0,"+std::to_string(duration)+",.25,.25,s,1,1,0,none,false);arc(0,1,.9,.9,s,1,1,0,none,true)[arctap(0)];";
      if(fixture==1)text+="hold(120,300,3);";
      auto aff=parse_aff(text);
      if(mirrored)for(auto &e:aff["events"]){if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();if(e["color"]==0||e["color"]==1)e["color"]=1-e["color"].get<int>();}else if(e["kind"]=="hold")e["lane"]=5-e["lane"].get<int>();}
      auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
      const judgment::Object *arc=nullptr,*sky=nullptr,*hold=nullptr;
      for(const auto &o:source.objects){if(o.kind=="arc"&&!o.auxiliary)arc=&o;if(o.kind=="sky")sky=&o;if(o.kind=="hold")hold=&o;}
      require(arc&&sky,"Synthetic split contains Arc and Sky tasks");
      auto sky_point=source.target(*sky,0),arc_point=source.target(*arc,0);
      auto donor=contact("donor",mirrored?"R.index":"L.index",0,duration+4,sky_point,arc_point);
      donor["pressSource"]=sky->id;donor["sources"]={sky->id,arc->id};
      donor["path"]={{{"timeMs",0},{"point",sky_point}},{{"timeMs",8},{"point",sky_point}},{{"timeMs",10},{"point",arc_point}},{{"timeMs",duration+4},{"point",arc_point}}};
      if(fixture==0)donor["path"]={{{"timeMs",0},{"point",sky_point}},{{"timeMs",8},{"point",sky_point}},{{"timeMs",8.4},{"point",arc_point}},{{"timeMs",8.8},{"point",sky_point}},{{"timeMs",9.2},{"point",arc_point}},{{"timeMs",9.6},{"point",sky_point}},{{"timeMs",10},{"point",arc_point}},{{"timeMs",duration+4},{"point",arc_point}}};
      auto input=plan(json::array({donor}));
      if(hold){auto q=source.target(*hold,120);auto receiver=contact("hold",mirrored?"L.index":"R.index",120,304,q,q);receiver["sources"]={hold->id};input["contacts"].push_back(receiver);}
      if(!hold){auto q=judgment::Point{mirrored?.2:.8,5.5/8.5};input["contacts"].push_back(contact("receiver",mirrored?"L.index":"R.index",120,304,q,q));}
      auto report=schedule::check(source,input);
      require(report.at("status")=="valid"&&report.at("judgmentHits").size()==source.ticks.size(),"Split fixture starts judgment clean");
      const auto before=schedule::review_route_motion(input);json audit=json::array();
      auto fixed=schedule::replan_window(source,schedule::replan_contacts(input),input,report,{0,40,120},schedule::ReplanReason::Motion,audit);
      if(!fixed)std::cerr<<"split fixture "<<fixture<<" mirrored "<<mirrored<<": "<<audit.dump()<<"\n";
      require(bool(fixed),"Motion ECO splits shared Sky/Arc duty in either Source frame");
      require(audit.back().at("nativeReplays").get<int>()<=2,"Motion ECO uses at most two native screenings");
      if(fixture==0){
        // A clearing in-box route retains priority over a topology change.
        auto local=schedule::refine_trajectory(source,input,{{"strength","deep"}});
        require(local.at("trajectoryRefinement").at("yellowLineClear").get<bool>()&&local.at("trajectoryRefinement").at("appliedEcoMoves").empty(),"Stage 3 keeps an in-box clearing route local");
        auto stage_input=input;stage_input["contacts"][0]["path"]={{{"timeMs",0},{"point",sky_point}},{{"timeMs",8},{"point",sky_point}},{{"timeMs",10},{"point",arc_point}},{{"timeMs",duration+4},{"point",arc_point}}};
        auto &receiver=stage_input["contacts"][1];auto q=receiver.at("path")[0].at("point").get<judgment::Point>(),far=q;far[0]=mirrored?-.4:1.4;
        receiver["path"]={{{"timeMs",120},{"point",q}},{{"timeMs",200},{"point",q}},{{"timeMs",200.4},{"point",far}},{{"timeMs",200.8},{"point",q}},{{"timeMs",201.2},{"point",far}},{{"timeMs",201.6},{"point",q}},{{"timeMs",202},{"point",far}},{{"timeMs",304},{"point",q}}};
        require(schedule::check(source,stage_input).at("status")=="valid","Stage 3 split fixture starts red clean");
        auto staged=schedule::refine_trajectory(source,stage_input,{{"strength","deep"}});
        require(staged.at("trajectoryRefinement").at("completed").get<bool>()&&staged.at("trajectoryRefinement").at("yellowLineClear").get<bool>()&&staged.at("trajectoryRefinement").at("appliedTransactions").get<int>()>0,"Stage 3 clears both coupled duties through its unified gate; a natural window may avoid a topology change");
        require(schedule::check(source,staged).at("status")=="valid","Stage 3 task split has a fresh legal replay");
        auto again=schedule::refine_trajectory(source,stage_input,{{"strength","deep"}});require(again.at("contacts")==staged.at("contacts"),"Stage 3 task reconstruction is deterministic");
        if(!mirrored)original_stage=staged;
        else{const auto &a=original_stage.at("contacts"),&b=staged.at("contacts");require(a.size()==b.size(),"Stage 3 split is mirror equivariant in topology");
          for(std::size_t i=0;i<a.size();++i){require(a[i].at("finger")!=b[i].at("finger")&&a[i].at("path").size()==b[i].at("path").size(),"Stage 3 mirrors hands and splice knots");
            for(std::size_t j=0;j<a[i].at("path").size();++j){const auto &u=a[i].at("path")[j],&v=b[i].at("path")[j];double x=u.at("point")[0],y=v.at("point")[0];if(u.at("timeMs")!=v.at("timeMs")||std::abs((1-x)-y)>8*std::numeric_limits<double>::epsilon()||u.at("point")[1]!=v.at("point")[1])std::cerr<<"Stage split mirror "<<a[i].at("id")<<" "<<u.dump()<<" "<<v.dump()<<"\n";require(u.at("timeMs")==v.at("timeMs")&&std::abs((1-x)-y)<=8*std::numeric_limits<double>::epsilon()&&u.at("point")[1]==v.at("point")[1],"Stage 3 task split stays within eight ULP of reflection");}
          }
        }
      }
      const auto replay=schedule::check(source,fixed->plan);const auto after=schedule::review_route_motion(fixed->plan);
      require(replay.at("status")=="valid"&&replay.at("timelineAudit").at("ambiguities").empty()&&replay.at("judgmentHits").size()==source.ticks.size(),"Split preserves every duty and unambiguous replay");
      require(after.at("route").at("peakSpeed").get<double>()<before.at("route").at("peakSpeed").get<double>()&&after.at("yellowLineClear").get<bool>(),"Split removes the donor speed spike");
      for(const auto &c:fixed->plan.at("contacts"))if(c.at("pressSource")==sky->id){
        const auto q=c.at("path").front().at("point").get<judgment::Point>();
        require(std::abs(q[0]-sky_point[0])<=1e-9&&q[1]==sky_point[1],"Detached Motion presses use the Source center in either canonical frame");
      }
      const auto &new_donor=fixed->plan.at("contacts").front();
      require(new_donor.at("pressSource").is_null()&&new_donor.at("finger")==donor.at("finger")&&new_donor.at("startMs")==donor.at("startMs")&&new_donor.at("endMs")==donor.at("endMs"),"Continuous donor retains ownership and real exterior clocks");
      require(new_donor.at("path").back()==donor.at("path").back(),"Continuous exterior suffix is frozen exactly");
      bool boundary=false;for(const auto &k:new_donor.at("path"))if(k.at("timeMs")==fixed->end_ms){boundary=true;require(k.at("point")==arc_point,"Long Arc boundary coordinate remains pinned");}
      require(boundary,"Long Arc is spliced at the local window boundary");
      if(hold)require(fixed->plan.at("contacts")[1]==input.at("contacts")[1],"Receiver's nearby Hold is unchanged");
      if(hold){auto blocked=input;auto &h=blocked["contacts"][1];h["startMs"]=-40;h["path"][0]["timeMs"]=-40;auto checked=schedule::check(source,blocked);json blocked_audit=json::array();
        auto rejected=schedule::replan_window(source,schedule::replan_contacts(blocked),blocked,checked,{0,40,120},schedule::ReplanReason::Motion,blocked_audit);
        require(!rejected,"Motion ECO rejects a receiver Hold overlapping the proposed press dwell");
      }
      for(std::size_t i=0;i<fixed->contacts.size();++i)for(std::size_t j=i+1;j<fixed->contacts.size();++j){const auto &a=fixed->contacts[i],&b=fixed->contacts[j];require(a.finger!=b.finger||a.end_ms<=b.begin_ms||b.end_ms<=a.begin_ms,"Reconstructed episodes never overlap on one finger");}
      json repeat_audit=json::array();auto repeat=schedule::replan_window(source,schedule::replan_contacts(input),input,report,{0,40,120},schedule::ReplanReason::Motion,repeat_audit);
      require(repeat&&repeat->plan==fixed->plan&&repeat_audit==audit,"Motion ECO is deterministic");
      require(audit.back().at("nativeReplays").get<int>()<=2,"Primary splits and fallback chain handoffs share a two-replay budget");

      if(!mirrored){original_contacts=fixed->plan.at("contacts");original_peak=after.at("route").at("peakSpeed");}
      else{
        const auto &cs=fixed->plan.at("contacts");require(cs.size()==original_contacts.size(),"Mirror preserves reconstructed topology");
        for(std::size_t i=0;i<cs.size();++i){require(cs[i].at("finger")!=original_contacts[i].at("finger"),"Mirror swaps reconstructed hand ownership");
          const auto &a=original_contacts[i].at("path"),&b=cs[i].at("path");require(a.size()==b.size(),"Mirror preserves splice knot count");
          for(std::size_t j=0;j<a.size();++j){double x=a[j].at("point")[0],y=b[j].at("point")[0];double expected=1-x;double ulp=std::abs(std::nextafter(expected,INFINITY)-expected);require(a[j].at("timeMs")==b[j].at("timeMs")&&std::abs(y-expected)<=8*ulp&&a[j].at("point")[1]==b[j].at("point")[1],"Motion ECO mirror coordinates agree within eight ULP");}
        }
        require(std::abs(after.at("route").at("peakSpeed").get<double>()-original_peak)<1e-12,"Mirror preserves motion measurements");
      }
    }
  }
  // A neutral continuous duty can cross hands without introducing a third
  // simultaneous finger when the receiver is already a live controller.
  auto chain_chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,500,1.25,1.25,s,0,0,1,none,false);hold(400,1000,1);hold(400,1000,2);"),false);
  const auto &chain_source=*chain_chart.judgments;
  auto donor=contact("chain-donor","R.index",0,1000,{1.25,1./8.5},{-.25,0});
  donor["path"]={{{"timeMs",0},{"point",{1.25,1./8.5}}},{{"timeMs",500},{"point",{1.25,1./8.5}}},{{"timeMs",517},{"point",{-.25,0}}},{{"timeMs",1000},{"point",{-.25,0}}}};
  // Activate the first Hold before the donor slides in; the same left index
  // then opens the second Hold. Sliding alone cannot activate either Hold.
  auto activation=contact("chain-activation","L.index",400,408,{-.25,0},{-.25,0});
  auto receiver=contact("chain-receiver","L.index",410,1000,{.25,0},{.25,0});
  for(const auto &o:chain_source.objects){if(o.kind=="arc"||o.point[0]<0)donor["sources"].push_back(o.id);else receiver["sources"].push_back(o.id);}
  auto chain_plan=plan({donor,activation,receiver});auto chain_report=schedule::check(chain_source,chain_plan);
  require(chain_report.at("status")=="valid","Continuous chain handoff fixture starts red clean");
  json chain_audit=json::array();auto handoff=schedule::replan_window(chain_source,schedule::replan_contacts(chain_plan),chain_plan,chain_report,{480,640,120},schedule::ReplanReason::Motion,chain_audit);
  require(chain_audit.back().at("nativeReplays").get<int>()<=2,"Continuous chain handoff obeys the native replay cap");
  require(bool(handoff),"A busy receiver can accept a bounded neutral continuous handoff");
  if(handoff){auto checked=schedule::check(chain_source,handoff->plan);require(checked.at("status")=="valid"&&checked.at("physicalContactPeak").get<int>()<=2,"A returned cross-hand continuous handoff preserves two-index scope and red legality");}

  // Exercise the paired suffix proposal in both canonical Source frames.
  // The receiver is already down, so introducing another index is forbidden.
  for(bool mirrored:{false,true}){
    auto aff=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,500,1.25,1.25,s,0,0,1,none,false);hold(400,1000,1);hold(400,1000,2);");
    auto input=chain_plan;
    if(mirrored){
      for(auto &e:aff["events"]){if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}else if(e["kind"]=="hold")e["lane"]=5-e["lane"].get<int>();}
      for(auto &c:input["contacts"]){auto finger=c["finger"].get<std::string>();finger[0]=finger[0]=='L'?'R':'L';c["finger"]=finger;for(auto &k:c["path"])k["point"][0]=1-k["point"][0].get<double>();}
    }
    auto prepared=execution::prepare(aff,false);const auto &source=*prepared.judgments;
    auto report=schedule::check(source,input);require(report["status"]=="valid","Mirrored paired-suffix fixture starts red clean");
    json audit=json::array();auto fixed=schedule::replan_window(source,schedule::replan_contacts(input),input,report,{480,640,120},schedule::ReplanReason::Motion,audit);
    require(audit.back().value("suffixPairsTried",0)>0,"Both active controllers participate in the neutral suffix search");
    require(bool(fixed)&&schedule::check(source,fixed->plan)["status"]=="valid","Paired suffix alternatives retain every continuous judgment in both frames");
    require(fixed->report["physicalContactPeak"].get<int>()<=2,"Cross-hand suffix search preserves pure two-index scope");
  }

}
