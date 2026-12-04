#include "refine_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_windows.hpp"
#include <iostream>
#include <stdexcept>
#include <limits>
using namespace arcaea;
void trajectory_refinement_regressions(){
  using judgment::Point;
  auto require=[](bool passed,const char *message){if(!passed)throw std::runtime_error(message);};
  auto contact=[](const std::string &id,const std::string &finger,const std::vector<std::pair<double,Point>> &knots){json path=json::array();for(const auto &[t,p]:knots)path.push_back({{"timeMs",t},{"point",p}});return json{{"id",id},{"finger",finger},{"startMs",knots.front().first},{"endMs",knots.back().first},{"pressSource",nullptr},{"sources",json::array()},{"path",path}};};
  auto plan=[](json c){return json{{"format","execution-plan/2"},{"contacts",{c}}};};
  auto reflect=[](json parsed){for(auto &e:parsed["events"]){if(e["kind"]=="tap"||e["kind"]=="hold")e["lane"]=5-e["lane"].template get<double>();if(e["kind"]=="arc"){for(const char *k:{"x0","x1"})e[k]=1-e[k].template get<double>();if(e["color"]==0||e["color"]==1)e["color"]=1-e["color"].template get<double>();}}return parsed;};
  auto reflected=[](json p){for(auto &c:p["contacts"]){auto f=c["finger"].template get<std::string>();f[0]=f[0]=='L'?'R':'L';c["finger"]=f;for(auto &k:c["path"])k["point"][0]=1-k["point"][0].template get<double>();}return p;};
  auto split=[](json p){for(auto &c:p["contacts"]){json result=json::array();const auto path=c["path"];for(std::size_t i=1;i<path.size();++i){double a=path[i-1]["timeMs"],b=path[i]["timeMs"];auto x=path[i-1]["point"].template get<Point>(),y=path[i]["point"].template get<Point>();for(int j=0;j<7;++j){double r=j/7.;result.push_back({{"timeMs",a+r*(b-a)},{"point",Point{x[0]+r*(y[0]-x[0]),x[1]+r*(y[1]-x[1])}}});}}result.push_back(path.back());c["path"]=result;}return p;};
  // The judgment path stays in world coordinates; only motion uses camera
  // projection, shared with tracking. The physical speed limit is unchanged.
  auto camera_source=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);scenecontrol(0,enwidencamera,0,1);hold(0,1000,0);"),false);
  auto camera_plan=plan(contact("camera-horizontal","L.index",{{0,{0,0}},{100,{1.2,0}}}));
  const auto raw_camera_plan=camera_plan;
  auto raw_motion=schedule::measure_route_motion(camera_plan);
  {
    schedule::MotionFrame frame(*camera_source.judgments);
    auto measured=schedule::measure_route_motion(camera_plan);
    require(std::abs(measured["peakSpeed"].get<double>()-8.)<1e-10,"Full enwiden uses 2/3 screen scale at the same physical threshold");
    require(schedule::review_route_motion(camera_plan)["yellowLineClear"]==true,"A raw 1.07x horizontal move becomes physically subthreshold under full enwiden");
    require(schedule::measure_route_speed_excess(camera_plan)==0,"Final speed-excess uses the same camera projection as yellow review");
    require(schedule::screen_speed_excess({0,0},0,{1.2,0},100,schedule::route_peak_speed_trigger())==0,"Beam speed-excess agrees with final projected route");
    require(camera_plan==raw_camera_plan,"Motion projection never rewrites judgment coordinates");
    auto held_world=plan(contact("camera-world-judgment","L.index",{{0,{-.75,0}},{1000,{-.75,0}}}));
    require(schedule::check(*camera_source.judgments,held_world)["coverage"]==1.,"Judgment and hold activation retain world coordinates under a projected motion frame");
    auto invalid=camera_plan;invalid["contacts"][0]["path"][1]["timeMs"]=0;
    require(schedule::review_route_motion(invalid)["invalidRouteConditions"].get<int>()>0,"Projection preserves zero-time displacement failures");
  }
  require(schedule::measure_route_motion(camera_plan)==raw_motion,"Camera scope restores the caller frame");
  auto changing_camera=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);scenecontrol(0,enwidencamera,100,1);"),false);
  {
    schedule::MotionFrame frame(*changing_camera.judgments);
    auto stationary=plan(contact("camera-pan","L.index",{{0,{1,1}},{100,{1,1}}}));
    auto projected=schedule::screen_motion_path(stationary["contacts"][0]["path"]);
    require(projected.size()>2&&projected.front()["point"]==json::array({1.,1.}),"Camera transition inserts time-dependent projected knots");
    require(std::abs(projected.back()["point"][0].get<double>()-5./6)<1e-12,"Transition endpoint uses its own camera state");
    require(schedule::measure_route_motion(stationary)["peakSpeed"].get<double>()>0,"A stationary world target moves on screen during camera transition");
    auto transfer=plan(contact("camera-before","L.index",{{-8,{0,0}},{0,{0,0}}}));
    transfer["contacts"].push_back(contact("camera-after","L.index",{{100,{2,0}},{108,{2,0}}}));
    require(std::abs(schedule::measure_route_speed_excess(transfer)-schedule::screen_speed_excess({0,0},0,{2,0},100,schedule::route_peak_speed_trigger(),true))<1e-10,"Camera-changing free transfers share one screen-space lower-bound ruler in beam and final meter");
  }
  // A released pair has independent Source boxes even when one physical
  // controller scores both colors. Candidate constraints must retain both
  // per-clock obligations without reimposing fixed-hand separation.
  auto shared_source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.6,.6,s,1,1,0,none,false);arc(0,1000,.82,.82,s,1,1,1,none,false);");
  auto shared_plan=plan(contact("released-controller","R.index",{{0,{.71,5.5/8.5}},{400,{.71,5.5/8.5}},{405,{.82,5.5/8.5}},{410,{.63,5.5/8.5}},{415,{.71,5.5/8.5}},{1000,{.71,5.5/8.5}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(shared_source):shared_source,false);
    auto initial=mirrored_case?reflected(shared_plan):shared_plan;
    for(const auto &o:prepared.judgments->objects)initial["contacts"][0]["sources"].push_back(o.id);
    auto before=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"A released shared-color controller begins fully covered with a real yellow detour");
    for(const auto &h:before["judgmentHits"])require(h.value("nativeColorReleased",false),"Shared-color refinement starts from actual native release evidence");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",8}});
    auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Per-visit gray permission retains both Source ledgers through complete mirrored/coherent trajectory admission");
    require(result["trajectoryRefinement"]["ecoRoundsTriggered"]==8&&result["trajectoryRefinement"]["appliedEcoMoves"].empty(),"Gray path fitting preserves the already consumed cumulative ECO allowance");
  }
  // Preserve the actual scoring path and release its unobserved Arc tail
  // before fitting a fast following ground transfer. Only one ECO remains.
  const auto tail_source=parse_aff("AudioOffset:0\n-\ntiming(0,600,4);arc(0,914,1.5,1.5,s,1,1,0,none,false);arc(0,1200,.9,.9,s,1,1,1,none,false);(934,1);\n");
  auto tail_plan=plan(contact("observed-tail","L.index",{{0,{1.5,5.5/8.5}},{914,{1.5,5.5/8.5}}}));
  tail_plan["contacts"].push_back(contact("ground-after-tail","L.index",{{934,{-.25,0}},{942,{-.25,0}}}));
  tail_plan["contacts"].push_back(contact("tail-opposite","R.index",{{0,{.9,5.5/8.5}},{1200,{.9,5.5/8.5}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(tail_source):tail_source,false);
    auto initial=mirrored_case?reflected(tail_plan):tail_plan;
    for(const auto &o:prepared.judgments->objects){auto i=o.kind=="tap"?1:o.arc.color==(mirrored_case?1:0)?0:2;initial["contacts"][i]["sources"].push_back(o.id);if(o.kind=="tap")initial["contacts"][i]["pressSource"]=o.id;}
    const auto before=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"An observed Arc tail begins legal with a real fast following ground transfer");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",7}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Credited idle-tail release clears the transfer with complete mirrored/coherent/TA admission");
    const auto &audit=result["trajectoryRefinement"];require(audit["ecoRoundsTriggered"]==8&&audit["appliedEcoMoves"].size()==1&&audit["appliedEcoMoves"][0].value("creditedIdleTailRelease",false)&&audit["appliedEcoMoves"][0].value("idleTailEgress",false),"One credited-tail proposal uses its unobserved egress and spends exactly the one remaining cumulative ECO");
    require(result["contacts"][0]["endMs"]<914&&result["contacts"][1]==initial["contacts"][1]&&result["contacts"][2]==initial["contacts"][2],"Tail release leaves the following physical press and opposite controller frozen");
    double last=0;for(const auto &h:before["judgmentHits"])if(h["contact"]=="observed-tail")last=std::max(last,h["timeMs"].get<double>());
    for(const auto &k:result["contacts"][0]["path"])if(k["timeMs"].get<double>()<=last)require(k["point"]==initial["contacts"][0]["path"][0]["point"],"Unobserved egress preserves every observed stationary scoring pose");
    auto exhausted=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",8}});
    require(exhausted["trajectoryRefinement"]["ecoRoundsTriggered"]==8&&exhausted["trajectoryRefinement"]["appliedEcoMoves"].empty()&&exhausted["contacts"][0]["endMs"]==914,"An exhausted cumulative ECO allowance cannot release an otherwise useful idle tail");
  }
  // A short last Source can be nominally caught at its head while a later
  // smoothed shared pose needs a real clock shoulder before the next down.
  std::string phase_aff="AudioOffset:0\n-\ntiming(0,190,4);arc(0,100,1,1,s,1,1,1,none,false);arc(0,500,-1,-1,s,1,1,0,none,false);";
  std::vector<std::pair<double,Point>> phase_path{{0,{1,5.5/8.5}},{80,{1,5.5/8.5}}};
  const Point head{.75,3.25/8.5},tip{1,5.5/8.5};
  for(int t:{100,153,206,259,312}){
    phase_aff+="arc("+std::to_string(t)+","+std::to_string(t+52)+",.75,1,s,.5,1,1,none,false);";
    if(t>259)continue;phase_path.push_back({double(t),head});const double travel=t==259?13:40;
    phase_path.push_back({t+travel,{head[0]+travel/52*(tip[0]-head[0]),head[1]+travel/52*(tip[1]-head[1])}});
  }
  auto phase_source=parse_aff(phase_aff+"\n");auto phase_plan=plan(contact("terminal-phase","R.index",phase_path));
  phase_plan["contacts"].push_back(contact("phase-following","R.index",{{292,head},{312,head},{364,tip},{384,tip}}));
  phase_plan["contacts"].push_back(contact("phase-normal","L.index",{{0,{-1,5.5/8.5}},{500,{-1,5.5/8.5}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(phase_source):phase_source,false);auto initial=mirrored_case?reflected(phase_plan):phase_plan;
    for(const auto &o:prepared.judgments->objects){std::size_t i=o.arc.color==(mirrored_case?1:0)?2:o.time>=312?1:0;initial["contacts"][i]["sources"].push_back(o.id);}
    require(schedule::refinement_nominal_clean(schedule::check(*prepared.judgments,initial)),"A short final Source is initially legal on its actual head pose");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",7}});auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"A genuine terminal Source shoulder lets the joint path fit pass native, coherent and TA gates");
    const auto &a=result["trajectoryRefinement"];require(a["ecoRoundsTriggered"]==8&&a["appliedEcoMoves"].size()==1&&a["appliedEcoMoves"][0].value("terminalArcPhaseExtension",false),"Terminal phase reconstruction consumes the single remaining ECO without resetting its allowance");
    require(result["contacts"][0]["endMs"]>272&&result["contacts"][1]["startMs"]==292&&result["contacts"][2]==initial["contacts"][2],"The real terminal up moves while the following down clock and healthy opposite controller stay fixed");
  }
  // A foreign color outlives a coincident gray prefix by one millisecond.
  // Releasing the completed prefix and delaying the same-color suffix gives
  // both real epochs their own full clock shoulder without a fast escape.
  auto gap_source=parse_aff("AudioOffset:0\n-\ntiming(0,190,4);(0,4);arc(157,314,.5,.5,s,1,1,1,none,false);arc(157,315,.5,.5,s,1,1,0,none,false);arc(316,474,.5,.5,s,1,1,1,none,false);\n");
  const double gap_y=5.5/8.5,escape=.7458824529411765;
  auto gap_plan=plan(contact("gray-prefix","R.index",{{0,{1.25,0}},{8,{1.25,0}},{157,{.5,gap_y}},{285,{.5,gap_y}},{305,{escape,gap_y}},{325,{escape,gap_y}},{345,{.5,gap_y}},{474,{.5,gap_y}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(gap_source):gap_source,false);auto initial=mirrored_case?reflected(gap_plan):gap_plan;
    for(const auto &o:prepared.judgments->objects){initial["contacts"][0]["sources"].push_back(o.id);if(o.kind=="tap")initial["contacts"][0]["pressSource"]=o.id;}
    const auto before=schedule::check(*prepared.judgments,initial);require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"A shared gray prefix and foreign-only millisecond begin legal with a real fast escape");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",7}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Real release and delayed same-color reentry clear the escape under complete mirrored/coherent/TA admission");
    const auto &a=result["trajectoryRefinement"];require(a["ecoRoundsTriggered"]==8&&a["appliedEcoMoves"].size()==1&&a["appliedEcoMoves"][0].value("colorGapReleaseReentry",false),"The gray-gap transaction consumes exactly one remaining cumulative ECO");
    require(result["contacts"].size()==2&&result["contacts"][0]["pressSource"]==initial["contacts"][0]["pressSource"]&&schedule::stable_event_rows(before["timelineAudit"]["physicalInputConsumptions"])==schedule::stable_event_rows(after["timelineAudit"]["physicalInputConsumptions"]),"A new Arc-only epoch preserves the exact original physical press identity ledger");
  }
  auto recovery_source=parse_aff("AudioOffset:0\n-\ntiming(0,75,4);arc(0,400,-.25,.75,si,0,0,0,none,false);arc(0,300,-.25,1.25,si,0,0,1,none,false);arc(300,500,1.25,1.25,s,0,0,1,none,false);arc(410,800,.75,.75,s,0,0,0,none,false);arc(410,411,.75,.75,s,1,1,0,none,true)[arctap(410)];\n");
  auto curve=[](double t,double duration,double width){return -.25+width*std::sin(t/duration*std::acos(-1.)/2);};
  std::vector<std::pair<double,Point>> owner_path;for(double t=0;t<390;t+=10)owner_path.push_back({t,{curve(t,400,1),1./8.5}});owner_path.push_back({390,{curve(390,400,1),1./8.5}});
  const double crossing=62.5,shared_x=(curve(crossing,400,1)+curve(crossing,300,1.5))/2;
  std::vector<std::pair<double,Point>> crossing_path{{crossing,{shared_x,1./8.5}}};for(double t=100;t<=300;t+=10)crossing_path.push_back({t,{curve(t,300,1.5),1./8.5}});crossing_path.push_back({324,{1.25,1./8.5}});
  auto recovery_plan=plan(contact("gray-owner","L.index",owner_path));recovery_plan["contacts"].push_back(contact("sky-recovery","L.index",{{410,{.75,3.25/8.5}},{418,{.75,3.25/8.5}},{438,{.75,1./8.5}},{800,{.75,1./8.5}}}));recovery_plan["contacts"].push_back(contact("crossing-peer","R.index",crossing_path));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(recovery_source):recovery_source,false);auto initial=mirrored_case?reflected(recovery_plan):recovery_plan;
    for(const auto &o:prepared.judgments->objects){std::size_t i=o.kind=="sky"?1:o.arc.color==(mirrored_case?1:0)?(o.time==0?0:1):2;initial["contacts"][i]["sources"].push_back(o.id);if(o.kind=="sky")initial["contacts"][i]["pressSource"]=o.id;}
    auto before=schedule::check(*prepared.judgments,initial);require(schedule::refinement_nominal_clean(before),"A gray owner protects an intersecting peer before a legal exact-shoulder sky down");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",7}});auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"A late owner release and unobserved post-down recovery pass complete mirrored/coherent/TA admission");
    const auto &a=result["trajectoryRefinement"];require(a["ecoRoundsTriggered"]==8&&a["appliedEcoMoves"].size()==1&&a["appliedEcoMoves"][0].value("postPressRecoveryRetimed",false)&&a["appliedEcoMoves"][0].value("lateGrayOwnerRelease",false),"The complete owner/down-recovery transaction uses one remaining ECO");
    require(result["contacts"][1]["startMs"]==410&&result["contacts"][1]["path"][0]["point"]==initial["contacts"][1]["path"][0]["point"]&&result["contacts"][2]==initial["contacts"][2],"Recovery preserves the exact sky down clock and pose and the healthy crossing peer");
  }
  auto roles_source=parse_aff("AudioOffset:0\n-\ntiming(0,75,4);arc(0,400,-.38,-.38,s,0,0,0,none,false);arc(100,600,1.38,1.38,s,0,0,1,none,false);arc(100,101,0,0,s,1,1,0,none,true)[arctap(100)];arc(100,101,1,1,s,1,1,0,none,true)[arctap(100)];\n");
  auto roles_plan=plan(contact("incoming-blue","L.index",{{0,{-.38,1./8.5}},{80,{-.38,1./8.5}}}));
  roles_plan["contacts"].push_back(contact("right-sky-on-left","L.index",{{100,{1,5.5/8.5}},{108,{1,5.5/8.5}}}));
  roles_plan["contacts"].push_back(contact("left-sky-red-tail","R.index",{{100,{0,5.5/8.5}},{108,{0,5.5/8.5}},{348,{1.38,1./8.5}},{400,{1.38,1./8.5}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(roles_source):roles_source,false);auto initial=mirrored_case?reflected(roles_plan):roles_plan;
    for(const auto &o:prepared.judgments->objects){std::size_t i=o.kind=="sky"?(o.point[0]==(mirrored_case?0:1)?1:2):o.arc.color==(mirrored_case?1:0)?0:2;initial["contacts"][i]["sources"].push_back(o.id);if(o.kind=="sky")initial["contacts"][i]["pressSource"]=o.id;}
    auto before=schedule::check(*prepared.judgments,initial);require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"Crossed simultaneous sky roles begin legal with a fast incoming Arc transfer");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",7}});auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Coupled sky exchange retains the colored continuation and clears motion with complete mirrored admission");
    const auto &a=result["trajectoryRefinement"];require(a["ecoRoundsTriggered"]==8&&a["appliedEcoMoves"].size()==1&&a["appliedEcoMoves"][0].value("pairedSkyArcRoleExchange",false),"One three-episode sky/Arc role transaction spends the single remaining ECO");
    require(result["contacts"][1]["finger"]==initial["contacts"][2]["finger"]&&result["contacts"][2]["finger"]==initial["contacts"][1]["finger"]&&schedule::stable_event_rows(before["timelineAudit"]["physicalInputConsumptions"])==schedule::stable_event_rows(after["timelineAudit"]["physicalInputConsumptions"]),"Both real sky press identities survive while the Arc remains on its required hand");
  }
  // Alternating short ground snakes need finite turns and real release
  // shoulders together; compressing one controller alone changes the final
  // simultaneous color acquisition under a coherent late clock.
  std::string turns_aff="AudioOffset:0\n-\ntiming(0,174,4);arc(0,50,.25,.25,s,0,0,0,none,false);arc(0,50,.75,.75,s,0,0,1,none,false);";
  std::vector<std::pair<double,Point>> turns_left{{0,{.25,1./8.5}},{60,{.25,1./8.5}}},turns_right{{20,{.75,1./8.5}},{60,{.75,1./8.5}}};
  for(int j=0;j<5;++j){const int t=100+j*43,end=t+(j==4?44:43);const double x=j%2?.75:.25;
    const std::string blue="arc("+std::to_string(t)+","+std::to_string(end)+","+std::to_string(x)+","+std::to_string(1-x)+",s,0,0,0,none,false);";
    const std::string red="arc("+std::to_string(t)+","+std::to_string(end)+","+std::to_string(1-x)+","+std::to_string(x)+",s,0,0,1,none,false);";
    turns_aff+=j%2?red+blue:blue+red;turns_left.push_back({double(t),{x,1./8.5}});turns_right.push_back({double(t),{j%2?.451176471:.548823529,1./8.5}});
  }
  turns_left.push_back({316,{.75,1./8.5}});turns_right.push_back({316,{.503042667,1./8.5}});
  auto turns_source=parse_aff(turns_aff+"\n"),turns_plan=plan(contact("sharp-ground-turns","L.index",turns_left));turns_plan["contacts"].push_back(contact("compressed-peer","R.index",turns_right));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(turns_source):turns_source,false);auto initial=mirrored_case?reflected(turns_plan):turns_plan;
    for(const auto &o:prepared.judgments->objects)initial["contacts"][o.arc.color==(mirrored_case?1:0)?0:1]["sources"].push_back(o.id);
    auto before=schedule::check(*prepared.judgments,initial);require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"Alternating ground snakes begin legal with near-limit sharp reversals");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Rounded Source turns and real release shoulders pass complete mirrored/coherent/TA admission");
    const auto &a=result["trajectoryRefinement"];require(a["ecoRoundsTriggered"]==1&&a["appliedEcoMoves"].size()==1&&a["appliedEcoMoves"][0].value("roundedSourceTurns",false),"One bounded rounded-turn reconstruction consumes one cumulative ECO");
    require(result["contacts"][0]["endMs"]==340&&result["contacts"][1]["endMs"]==340,"Both real protected releases retain a complete clock shoulder");
    auto exhausted=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",8}});
    require(exhausted["trajectoryRefinement"]["ecoRoundsTriggered"]==8&&exhausted["trajectoryRefinement"]["appliedEcoMoves"].empty()&&exhausted["contacts"][0]["endMs"]==316,"Rounded turns cannot reconstruct release clocks after the cumulative ECO allowance is exhausted");
  }
  // A one-tick curved Arc is already scored at the real down. Its remaining
  // seventeen-ms endpoint recovery needs no scored visit, but its real up
  // still needs a full phase shoulder for the complete transaction.
  auto one_tick_source=parse_aff("AudioOffset:0\n-\ntiming(0,200,4);arc(0,37,.75,.25,siso,0,.5,0,none,false);(300,1);\n");
  const Point scored_pose{.37466384737363784,.20746845557321372};
  auto one_tick_plan=plan(contact("single-arc-tail","L.index",{{20,scored_pose},{37,{.25,3.25/8.5}}}));
  one_tick_plan["contacts"].push_back(contact("single-arc-next","L.index",{{300,{-.25,0}},{308,{-.25,0}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(one_tick_source):one_tick_source,false);auto initial=mirrored_case?reflected(one_tick_plan):one_tick_plan;
    for(const auto &o:prepared.judgments->objects){const int i=o.kind=="tap"?1:0;initial["contacts"][i]["sources"].push_back(o.id);if(o.kind=="tap")initial["contacts"][i]["pressSource"]=o.id;}
    const auto before=schedule::check(*prepared.judgments,initial);require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"A one-tick short curved tail starts legal with an unnecessary fast recovery");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",7}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"The actual scored pose and reconstructed up pass full mirrored/coherent/TA admission");
    const auto &a=result["trajectoryRefinement"];require(a["ecoRoundsTriggered"]==8&&a["appliedEcoMoves"].size()==1&&a["appliedEcoMoves"][0].value("singleTickArcTailShoulder",false),"The one-tick tail transaction consumes only the remaining cumulative ECO");
    bool same_pose=true;for(int axis=0;axis<2;++axis)same_pose&=std::abs(result["contacts"][0]["path"][0]["point"][axis].get<double>()-initial["contacts"][0]["path"][0]["point"][axis].get<double>())<=1e-9;
    require(result["contacts"][0]["startMs"]==20&&result["contacts"][0]["endMs"]==44&&same_pose&&result["contacts"][1]==initial["contacts"][1],"The observed down retains its canonical-grid pose and the following real press stays exact while only tail clocks/up change");
  }
  // A near-limit interior recovery has idle approach time, although its
  // existing last knot is already required by later Source observations.
  auto recovery_room_source=parse_aff("AudioOffset:0\n-\ntiming(0,300,4);arc(0,100,0,0,s,1,1,1,none,false);arc(300,500,.25,.25,s,1,1,1,none,false);\n");
  auto recovery_room_plan=plan(contact("interior-recovery","R.index",{{0,{0,5.5/8.5}},{100,{0,5.5/8.5}},{120,{.25,5.5/8.5}},{500,{.25,5.5/8.5}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(recovery_room_source):recovery_room_source,false);auto initial=mirrored_case?reflected(recovery_room_plan):recovery_room_plan;
    for(const auto &o:prepared.judgments->objects)initial["contacts"][0]["sources"].push_back(o.id);
    const auto before=schedule::check(*prepared.judgments,initial);require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"An interior recovery begins legal with a near-limit speed seam");
    auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",8}});const auto after=schedule::check(*prepared.judgments,polished);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(polished)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,polished,after)["belowThresholdCount"]==0,"Borrowed approach time clears an interior recovery through complete mirrored/coherent/TA admission");
    bool used=false;for(const auto &a:polished["trajectoryRefinement"]["audit"])used|=a.value("family",std::string{})=="short-recovery-phase-headroom"&&a.value("status",std::string{})=="accepted";
    require(used&&polished["trajectoryRefinement"]["ecoRoundsTriggered"]==8&&polished["trajectoryRefinement"]["appliedEcoMoves"].empty()&&polished["contacts"][0]["startMs"]==0&&polished["contacts"][0]["endMs"]==500,"A direct recovery proposal retains all real epochs without spending or resetting the exhausted ECO allowance");
  }
  // Rounded scope boundaries may differ from a real knot by sub-epsilon
  // milliseconds. Ignore only that sliver, retaining real exterior motion.
  for(bool mirrored_case:{false,true}){
    const double edge=1000./3,sliver=1e-9;
    auto before=plan(contact("boundary","L.index",{{0,{.2,0}},{edge,{.2,0}},{edge+sliver,{.2,0}},{edge+100,{.2,0}}}));
    auto after=before;after["contacts"][0]["path"][2]["point"][0]=.2+1e-11;
    after["contacts"][0]["path"][3]["point"][0]=.2+1e-11;
    if(mirrored_case){before=reflected(before);after=reflected(after);}
    const auto finger=before["contacts"][0]["finger"].get<std::string>();json evidence;
    json scope=json::array({{{"finger",finger},{"startMs",0},{"endMs",edge}}});
    require(schedule::outside_physics_contract(before["contacts"][0],after["contacts"][0],finger,scope,evidence),"Boundary rounding micro-slivers cannot create an exterior speed rejection in either frame");
    after["contacts"][0]["path"][3]["point"][0]=before["contacts"][0]["path"][3]["point"][0].get<double>()+(mirrored_case?-.3:.3);
    require(!schedule::outside_physics_contract(before["contacts"][0],after["contacts"][0],finger,scope,evidence),"Real exterior motion remains protected after ignoring micro-slivers");
  }
  // A long busy block forces a bounded solve. The next global idle boundary
  // can precede the next endpoint of the edited finger; keep authorization
  // inside both closures so that the real exterior transfer remains frozen.
  for(bool mirrored_case:{false,true}){
    auto p=plan(contact("long-control","R.index",{{0,{0,0}},{2600,{0,0}}}));
    p["contacts"].push_back(contact("other-hand-idle","L.index",{{3000,{1,0}},{3008,{1,0}}}));
    p["contacts"].push_back(contact("next-input","R.index",{{3100,{0,0}},{3108,{0,0}}}));
    if(mirrored_case)p=reflected(p);
    const auto finger=p["contacts"][0]["finger"];
    const auto windows=schedule::heuristic_repair_windows(p,json::array({{{"finger",finger},{"startMs",2400},{"endMs",2460},{"contacts",{"long-control"}}}}),{{"minimumSpanMs",1000},{"minimumIdleMs",40},{"maximumSpanMs",2000},{"maximumContacts",128},{"maximumPathKnots",4096}});
    require(windows.size()==1&&windows[0]["startMs"]==1930&&windows[0]["endMs"]==3000,"A bounded finger closure never extends past the independent natural idle boundary in either frame");
  }
  auto fast=plan(contact("fast","L.index",{{0,{0,0}},{20,{1,0}}}));
  auto fm=schedule::review_route_motion(fast),fs=schedule::review_route_motion(split(fast));
  require(!fm["yellowLineClear"].template get<bool>(),"Exactly20ms wide motion is a yellow trigger");
  require(fs["yellowLineClear"]==fm["yellowLineClear"]&&fs["yellowRegionCount"]==fm["yellowRegionCount"],"Redundant segmentation cannot clear or multiply yellow regions");
  require(std::abs(fs["route"]["peakSpeed"].template get<double>()-50)<1e-8,"True peak speed survives arbitrary straight-line subdivision");
  require(std::abs(fs["windowMeasurements"][0]["maximumDisplacement"].template get<double>()-1)<1e-8,"Continuous-window displacement spans many adjacent nodes");
  auto idle_tail=fast;idle_tail["contacts"][0]["endMs"]=40;idle_tail["contacts"][0]["path"].push_back({{"timeMs",40},{"point",Point{1,0}}});
  auto shorter_tail=idle_tail;shorter_tail["contacts"][0]["endMs"]=30;shorter_tail["contacts"][0]["path"].back()["timeMs"]=30;
  require(!schedule::refinement_yellow_progress(schedule::review_route_motion(idle_tail),schedule::review_route_motion(shorter_tail)),"Trimming idle ECO time cannot spend a round without local yellow progress");
  auto slower=fast;slower["contacts"][0]["endMs"]=40;slower["contacts"][0]["path"].back()["timeMs"]=40;
  require(schedule::refinement_yellow_progress(fm,schedule::review_route_motion(slower)),"Measured local yellow reduction remains eligible for ECO admission");
  auto tiny=plan(contact("tiny","L.index",{{0,{0,0}},{4,{.2,0}},{100,{.2,0}}}));
  require(!schedule::review_route_motion(tiny)["yellowLineClear"].template get<bool>(),"Short high-speed moves below the old distance radius still trigger peak review");
  auto fold=plan(contact("fold","L.index",{{0,{0,0}},{50,{.3,0}},{100,{0,0}}}));
  auto f=schedule::review_route_motion(fold),sf=schedule::review_route_motion(split(fold)),mf=schedule::review_route_motion(reflected(fold));
  require(f["peakSpeedRatio"].template get<double>()<1&&f["maximumReversalRatio"].template get<double>()<1,"Gentle 100ms fold stays clear under short-window reversal review");
  require(std::abs(sf["maximumReversalRatio"].template get<double>()-f["maximumReversalRatio"].template get<double>())<1e-8&&std::abs(mf["maximumReversalRatio"].template get<double>()-f["maximumReversalRatio"].template get<double>())<1e-8,"Reversal is invariant under segmentation and handed reflection");
  for(auto [half,speed]:std::vector<std::pair<double,double>>{{20,5},{50,9.2},{50,9.61},{20,10.5},{18,12.2}}){
    auto wiggle=plan(contact("wiggle","L.index",{{0,{0,0}},{half,{half*speed/1000,0}},{2*half,{0,0}}}));
    auto review=schedule::review_route_motion(wiggle),segmented=schedule::review_route_motion(split(wiggle));
    bool sharp=speed>10;
    require(review["yellowLineClear"].get<bool>()!=sharp,"Calibrated short-window reversal catches only sharp whips");
    require(std::abs(review["maximumReversalRatio"].get<double>()-segmented["maximumReversalRatio"].get<double>())<1e-8,"Whip ruler is segmentation invariant");
    bool reversal=false;for(const auto &event:review["yellowEvents"]){if(event["kind"]=="acute-reversal"){reversal=true;require(event["windowMs"]!=100,"100ms never triggers reversal");}}
    require(reversal==sharp,"Short windows catch the sub-peak 10.5 whip and 12.2 zigzag");
  }
  auto displaced=schedule::review_route_motion(plan(contact("displaced","L.index",{{0,{0,0}},{100,{1.2,0}}})));
  bool hundred=false;for(const auto &event:displaced["yellowEvents"])if(event["kind"]=="window-displacement"&&event["windowMs"]==100)hundred=true;
  require(hundred,"100ms displacement threshold remains active");
  auto ta=[](double u,double v){return schedule::disk_box_area_ratio({u,v},.1,{-1,-1},{1,1});};
  require(ta(0,0)==1&&ta(.9,.9)==1,"TA center and 90 percent core are fully stable");
  require(ta(.9041,0)>=.995&&ta(.9045,0)<.995,"TA exact single-edge boundary");
  require(ta(.90259,.90259)>=.995&&ta(.903,.903)<.995,"TA exact corner boundary");
  require(std::abs(ta(.9026,.9026)-.9949870560121776)<1e-13&&ta(.9026,.9026)<.995,"Rounded 90.26 percent corner is strictly below threshold");
  for(double u:{0.,.9,.9041,1.,1.05})require(ta(u,.903)==ta(-u,.903),"Disk area has exact horizontal mirror symmetry");
  auto empty=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"),false);
  auto zero=plan(contact("zero","L.index",{{0,{0,0}},{10,{0,0}},{10,{1,0}},{20,{1,0}}}));
  require(schedule::check(*empty.judgments,zero)["status"]!="valid","Zero-time displacement is a hard red error");
  auto finite=plan(contact("finite","L.index",{{0,{0,0}},{1e-9,{1,0}}}));
  require(schedule::check(*empty.judgments,finite)["status"]=="valid"&&!schedule::review_route_motion(finite)["yellowLineClear"].template get<bool>(),"Positive-time excessive speed belongs to yellow, not an arbitrary numerical zero-time rule");
  auto conflict=fast;conflict["contacts"].push_back(contact("other","L.index",{{5,{0,0}},{25,{0,0}}}));
  require(schedule::check(*empty.judgments,conflict)["status"]!="valid"&&schedule::check(*empty.judgments,split(conflict))["status"]!="valid","Same-finger overlap remains hard and subdivision independent");
  const double y=5.5/8.5;
  auto zig_source=parse_aff("AudioOffset:0\n-\ntiming(0,600,4);arc(0,40,.2,.7,s,1,1,0,none,false);arc(40,80,.7,.2,s,1,1,0,none,false);");
  auto zig_chart=execution::prepare(zig_source,false);
  auto zig_plan=plan(contact("zig","L.index",{{0,{.2,y}},{40,{.7,y}},{80,{.2,y}}}));
  require(schedule::check(*zig_chart.judgments,zig_plan)["status"]=="valid"&&!schedule::review_route_motion(zig_plan)["yellowLineClear"].get<bool>(),"Fast moving zigzag starts red clean and exceeds the peak ruler");
  auto zig_result=schedule::refine_trajectory(*zig_chart.judgments,zig_plan,{{"strength","deep"}});
  require(zig_result["trajectoryRefinement"]["yellowLineClear"]==true&&schedule::refinement_touch_area_admitted(*zig_chart.judgments,zig_plan,schedule::check(*zig_chart.judgments,zig_plan),zig_result,zig_result["report"]),"Separate moving phase nodes clear zigzag yellow with sustained TA admission");
  require(schedule::measure_touch_area_stability(*zig_chart.judgments,zig_result,zig_result["report"])["minimumStability"].get<double>()>=.995,"Moving zigzag keeps sustained phase TA above the calibrated threshold");
  auto normal_source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.8,s,1,1,0,none,false);arc(1000,2000,.8,.2,s,1,1,0,none,false);");
  auto normal=execution::prepare(normal_source,false);
  auto normal_plan=plan(contact("normal","L.index",{{0,{.2,y}},{500,{.5,y}},{1000,{.8,y}},{1500,{.5,y}},{2000,{.2,y}}}));
  require(schedule::check(*normal.judgments,normal_plan)["status"]=="valid","Normal-following fixture replays every judgment");
  auto instant_graze=plan(contact("moving-graze","L.index",{{100,{.66,y}},{120,{.272,y}},{140,{.684,y}}}));
  auto instant_report=schedule::check(*normal.judgments,instant_graze);
  require(!instant_report["judgmentHits"].empty()&&schedule::measure_touch_area_stability(*normal.judgments,instant_graze,instant_report)["minimumStability"].get<double>()<.995,"A moving arc cannot pass sustained TA with an isolated center graze");
  auto gate_measurements=schedule::refinement_gate_measurements(*normal.judgments,normal_plan),full_measurements=schedule::demands(*normal.judgments,normal_plan);
  require(gate_measurements["cost"]["total"]==full_measurements["cost"]["total"]&&gate_measurements["tail2s"]==full_measurements["tail2s"]&&gate_measurements["ergonomics"]["baseIndexSideExposureCoordinateSquaredSeconds"]==full_measurements["ergonomics"]["baseIndexSideExposureCoordinateSquaredSeconds"],"Fast refinement gates exactly match complete W/tail/side measurements");
  auto untouched=schedule::refine_trajectory(*normal.judgments,normal_plan);
  require(untouched["contacts"]==normal_plan["contacts"]&&untouched["trajectoryRefinement"]["status"]=="early-accept","Normal executable snakes retain their whole shape and bypass local refinement");
  auto large=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.8,s,1,1,0,none,false);arc(1000,2000,.8,.2,s,1,1,0,none,false);"),false);
  auto large_plan=plan(contact("large","L.index",{{0,{.2,y}},{900,{.74,y}},{990,{.59,y}},{1000,{.8,y}},{1010,{.59,y}},{1100,{.74,y}},{2000,{.2,y}}}));
  auto large_result=schedule::refine_trajectory(*large.judgments,large_plan,{{"strength","deep"}});
  require(large_result["trajectoryRefinement"]["appliedTransactions"].get<int>()>0,"Large-amplitude extremum inside yellowRegions cannot deadlock retraction");
  auto object=normal.judgments->objects.front();
  object.kind="sky";object.point={.5,1.2};object.width=2;
  require(schedule::touch_area_stability(*normal.judgments,object,{.5+.9041*(1.9/8.5)*2,1.2},0,.1)>=.995,"Sky TA uses width-scaled horizontal axis");
  object.kind="tap";object.point={.5,0};
  require(schedule::touch_area_stability(*normal.judgments,object,{.5,-100},0,.1)==1,"Ground TA bottom is unbounded");
  object.kind="hold";
  require(schedule::touch_area_stability(*normal.judgments,object,{.5+.9045*.25,0},0,.1)<.995,"Ground Hold uses quarter-coordinate half width");
  object.kind="sky";object.width=1;object.point={.5,y};
  require(schedule::touch_area_stability(*normal.judgments,object,{.5,100},0,.1)==1,"Low-sky TA top is unbounded");
  auto source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.2,s,1,1,0,none,false);");
  auto chart=execution::prepare(source,false),mirror=execution::prepare(reflect(source),false);
  auto input=plan(contact("spike","L.index",{{0,{.2,y}},{250,{.2,y}},{400,{.2,y}},{410,{1.2,y}},{420,{.2,y}},{600,{.2,y}},{1000,{.2,y}}}));
  require(schedule::check(*chart.judgments,input)["status"]=="valid","Local spike fixture starts red-legal");
  // A healthy three-down packet follows a yellow controller window. Moving
  // one base down under a real phase probe changes derived occupancy counts,
  // while the necessary thumb's exact input, Source and quota stay admitted.
  auto quota_source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.2,s,1,1,0,none,false);(1100,1);(1100,2);(1100,3);\n");
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(quota_source):quota_source,false);
    auto initial=plan(contact("quota-controller","L.index",{{0,{.2,y}},{680,{.2,y}},{690,{1.2,y}},{700,{.2,y}},{1000,{.2,y}}}));
    for(auto [id,finger,point]:std::vector<std::tuple<std::string,std::string,Point>>{{"quota-left","L.index",{-.25,1./8.5}},{"quota-thumb","L.thumb",{.25,1./8.5}},{"quota-right","R.index",{.75,1./8.5}}})initial["contacts"].push_back(contact(id,finger,{{1100,point},{1108,point}}));
    if(mirrored_case)initial=reflected(initial);
    for(auto &c:initial["contacts"]){for(const auto &o:prepared.judgments->objects){
      bool owns=c["id"]=="quota-controller"?o.kind=="arc":o.kind=="tap"&&o.point[0]==c["path"][0]["point"][0].get<double>();
      if(owns){c["sources"].push_back(o.id);if(o.kind=="tap")c["pressSource"]=o.id;}
    }}
    initial["report"]=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(initial["report"]),"The three-down frozen-thumb fixture begins independently red clear");
    auto boundary=schedule::freeze_extra_boundary(*prepared.judgments,initial);
    require(boundary.supported&&boundary.hasExtras,"The real three-down packet independently certifies its frozen necessary thumb");
    const auto &left=initial["contacts"][1];
    auto stressed=schedule::coherent_local_perturb(initial,json::array({{{"contact",left["id"]},{"finger",left["finger"]},{"startMs",1100},{"endMs",1108}}}),{0,0,20});
    stressed["report"]=schedule::check(*prepared.judgments,stressed);
    auto checked_policy=schedule::finger_policy(*prepared.judgments,stressed,schedule::finger_necessity(*prepared.judgments));
    require(checked_policy["accepted"]==true&&checked_policy["fingerScopeSupported"]==true,"Fresh Source applicability and actual quota accept the phase-shifted base packet");
    require(checked_policy["extraEpisodes"]!=boundary.policy["extraEpisodes"],"Only base timing changed the frozen thumb's derived occupancy diagnostic");
    require(schedule::preserves_extra_boundary(*prepared.judgments,boundary,stressed,stressed["report"]),"The shared frozen boundary accepts derived count changes with exact actual extra evidence");
    auto moved_extra=initial;auto &thumb=moved_extra["contacts"][2];thumb["startMs"]=1101;thumb["endMs"]=1109;for(auto &k:thumb["path"])k["timeMs"]=k["timeMs"].get<double>()+1;
    moved_extra["report"]=schedule::check(*prepared.judgments,moved_extra);
    require(schedule::finger_policy(*prepared.judgments,moved_extra,schedule::finger_necessity(*prepared.judgments))["accepted"]==true,"The shifted thumb is otherwise Source-admitted, isolating the exact frozen-event rejection");
    require(!schedule::preserves_extra_boundary(*prepared.judgments,boundary,moved_extra,moved_extra["report"]),"A real extra down/consumption clock change remains rejected by the frozen boundary");
    auto refined=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    const auto report=schedule::check(*prepared.judgments,refined);
    require(schedule::refinement_nominal_clean(report)&&schedule::review_route_motion(refined)["yellowLineClear"]==true,"A yellow controller next to frozen extra input can refine in both frames");
    require(refined["contacts"][2]==initial["contacts"][2]&&schedule::preserves_extra_boundary(*prepared.judgments,boundary,refined,report),"Refinement preserves the thumb's complete physical record and independently checked boundary");
  }
  auto stable_plan=plan(contact("stable","L.index",{{0,{.2,y}},{1000,{.2,y}}}));
  auto stable_report=schedule::check(*chart.judgments,stable_plan);
  auto edge_plan=stable_plan;for(auto &k:edge_plan["contacts"][0]["path"])k["point"][0]=.2+.9045*(1.9/8.5);
  auto edge_report=schedule::check(*chart.judgments,edge_plan);
  require(!schedule::refinement_touch_area_admitted(*chart.judgments,stable_plan,stable_report,edge_plan,edge_report),"Refinement rejects edited hits below the strict TA floor");
  auto area=schedule::measure_touch_area_stability(*chart.judgments,edge_plan,edge_report);
  require(area["belowThresholdCount"].get<int>()>0&&area["minimumStability"].get<double>()<.995&&!area["worstWitness"].is_null(),"TA ledger records the exact actual-hit worst witness");
  for(bool mirrored_case:{false,true}){
    auto initial=mirrored_case?reflected(edge_plan):edge_plan;
    const auto &prepared=mirrored_case?mirror:chart;
    auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    auto report=schedule::check(*prepared.judgments,polished);
    auto ta=schedule::measure_touch_area_stability(*prepared.judgments,polished,report);
    require(report["status"]=="valid"&&schedule::review_route_motion(polished)["yellowLineClear"]==true,"TA polish keeps the complete red and yellow gates clear");
    require(ta["minimumStability"].get<double>()>=.995&&ta["belowThresholdCount"]==0,"A yellow-clear edge grazer is polished above the strict TA floor in both frames");
    require(!polished["trajectoryRefinement"]["taPolishWindows"].empty(),"TA-only geometry edits expose bounded hit supports to the runner audit");
  }
  // A ground tap is scored at its nominal clock; fitting a shifted support
  // must not leave the actual hit at the old edge of its quarter-width box.
  auto tap_source=parse_aff("AudioOffset:0\n-\ntiming(0,120,4);(500,2);\n");
  auto tap_plan=plan(contact("ground-edge","L.index",{{500,{.25+.24,0}},{550,{.25+.24,0}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(tap_source):tap_source,false);
    auto initial=mirrored_case?reflected(tap_plan):tap_plan;
    const auto &tap=prepared.judgments->objects.front();initial["contacts"][0]["pressSource"]=tap.id;initial["contacts"][0]["sources"]={tap.id};
    auto initial_report=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(initial_report),"A discrete edge grazer starts nominally legal");
    require(schedule::measure_touch_area_stability(*prepared.judgments,initial,initial_report)["belowThresholdCount"].get<int>()>0,"Discrete ground fixture needs TA recovery");
    auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    require(schedule::measure_touch_area_stability(*prepared.judgments,polished,polished["report"])["belowThresholdCount"]==0,"Yellow-clean ground tap polish repairs the actual hit in both orientations");
    auto missing=initial;missing["contacts"][0]["path"][0]["point"][0]=10;missing["contacts"][0]["path"][1]["point"][0]=10;
    auto rejected=schedule::refine_trajectory(*prepared.judgments,missing,{{"strength","deep"}});
    require(rejected["trajectoryRefinement"]["status"]=="requires-unambiguous-legal-input"&&rejected["trajectoryRefinement"]["replayChecks"]==1&&rejected["trajectoryRefinement"]["audit"].empty(),"A nominal-invalid discrete fixture stops after one replay without TA construction or summaries");
    auto invalid=initial_report;invalid["status"]="invalid";
    require(!schedule::refinement_nominal_clean(invalid),"Invalid nominal replay is ineligible for expensive TA work");
    invalid=initial_report;invalid["issues"].push_back({{"rule","synthetic"}});
    require(!schedule::refinement_nominal_clean(invalid),"Replay issues bypass TA nudge even if a status is stale");
    invalid=initial_report;invalid["timelineAudit"]["ambiguities"].push_back({{"kind","synthetic"}});
    require(!schedule::refinement_nominal_clean(invalid),"Ambiguous nominal replay bypasses TA work");
    invalid=initial_report;invalid["warnings"].push_back({{"rule","T002"}});
    require(schedule::refinement_nominal_clean(invalid),"Precision warnings alone keep TA recovery available");
    require(!schedule::failed_probe_non_regression(initial_report,initial_report),"A valid baseline never activates relative probe admission");
    auto failed_probe=initial_report;failed_probe["status"]="invalid";failed_probe["issues"].push_back({{"rule","synthetic-old"}});
    require(schedule::failed_probe_non_regression(failed_probe,failed_probe),"The same already-failing coherent baseline is admissible without regression");
    auto more_issues=failed_probe;more_issues["issues"].push_back({{"rule","synthetic-new"}});
    require(!schedule::failed_probe_non_regression(more_issues,failed_probe),"Relative probe admission rejects increased issue counts");
    auto lost_hit=failed_probe;lost_hit["judgmentHits"]=json::array();
    require(!schedule::failed_probe_non_regression(lost_hit,failed_probe),"Relative coherent probes retain every baseline judgment identity");
  }
  // A freely movable edge hit can be repaired while later hits are pinned
  // by touching physical episode boundaries. Retain the independent repair
  // without misreporting the remaining TA failures as a completed solution.
  auto partial_source=parse_aff("AudioOffset:0\n-\ntiming(0,120,4);(0,2);(2492,2);(2500,2);(2508,2);\n");
  auto partial_plan=plan(contact("partial-free","L.index",{{0,{.49,0}},{50,{.49,0}}}));
  for(int t:{2492,2500,2508})partial_plan["contacts"].push_back(contact("partial-pinned-"+std::to_string(t),"L.index",{{double(t),{.49,0}},{double(t+8),{.49,0}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(partial_source):partial_source,false);auto initial=mirrored_case?reflected(partial_plan):partial_plan;
    for(const auto &o:prepared.judgments->objects)for(auto &c:initial["contacts"])if(c.at("startMs")==o.time){c["pressSource"]=o.id;c["sources"]={o.id};}
    auto before=schedule::check(*prepared.judgments,initial);const auto before_ta=schedule::measure_touch_area_stability(*prepared.judgments,initial,before);
    require(schedule::refinement_nominal_clean(before)&&before_ta["belowThresholdCount"]==4,"Partial TA fixture begins legal with four edge hits");
    auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",8}});const auto after=schedule::check(*prepared.judgments,polished);const auto ta=schedule::measure_touch_area_stability(*prepared.judgments,polished,after);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(polished)["yellowLineClear"]==true&&ta["belowThresholdCount"].get<int>()<4&&ta["belowThresholdCount"].get<int>()>0,"A safe partial TA correction passes full mirrored/coherent admission while retaining unresolved failures");
    require(schedule::refinement_touch_area_admitted(*prepared.judgments,initial,before,polished,after)&&schedule::stable_event_rows(before["timelineAudit"]["physicalInputConsumptions"])==schedule::stable_event_rows(after["timelineAudit"]["physicalInputConsumptions"]),"Partial progress retains every existing per-judgment TA and physical input ledger gate");
    bool accepted=false;for(const auto &a:polished["trajectoryRefinement"]["audit"])accepted|=a.value("family",std::string{})=="ta-polish"&&a.value("status",std::string{})=="accepted"&&a.at("taProgress").value("partial",false);
    require(accepted&&polished["trajectoryRefinement"]["ecoRoundsTriggered"]==8&&polished["trajectoryRefinement"]["appliedEcoMoves"].empty(),"Partial TA acceptance neither spends nor resets the exhausted ECO allowance");
    const auto &progress=polished["trajectoryRefinement"]["taProgress"];require(progress["partial"]==true&&progress["beforeBelowThresholdCount"]==4&&progress["afterBelowThresholdCount"]==ta["belowThresholdCount"],"Partial TA metadata agrees with the independent actual count and leaves the final threshold unchanged");
    for(int i=1;i<4;++i)require(polished["contacts"][i]==initial["contacts"][i],"Unresolved pinned physical episodes remain exact");
  }
  // A legitimate down can be recorded one ULP before its stored contact
  // start. TA construction must use the same physical boundary, and moving
  // that boundary point must not accelerate the incoming free transfer.
  auto rounded_source=parse_aff("AudioOffset:0\n-\ntiming(0,120,4);(39834,3);\n");
  const double rounded_down=std::nextafter(39834.,std::numeric_limits<double>::infinity());
  for(bool with_transfer:{false,true})for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(rounded_source):rounded_source,false);
    auto initial=plan(contact("rounded-ground","L.index",{{rounded_down,{.5224538823529411,.27058823529411763}},{rounded_down+100,{.5224538823529411,.27058823529411763}}}));
    if(with_transfer)initial["contacts"].push_back(contact("free-approach","L.index",{{rounded_down-200,{0,5.5/8.5}},{rounded_down-100,{0,5.5/8.5}}}));
    if(mirrored_case)initial=reflected(initial);
    initial["contacts"][0]["pressSource"]=prepared.judgments->objects.front().id;
    initial["contacts"][0]["sources"]={prepared.judgments->objects.front().id};
    const auto before=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&schedule::measure_touch_area_stability(*prepared.judgments,initial,before)["belowThresholdCount"]==1,"Rounded physical-down fixture begins legal but TA-marginal");
    const auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*prepared.judgments,polished);
    require(schedule::refinement_nominal_clean(after)&&schedule::measure_touch_area_stability(*prepared.judgments,polished,after)["belowThresholdCount"]==0,"A sub-epsilon down boundary remains eligible for actual TA repair in both frames");
    require(before["timelineAudit"]["physicalInputConsumptions"]==after["timelineAudit"]["physicalInputConsumptions"],"Rounded-boundary TA correction preserves the real down clock and Source consumption");
    require(polished["contacts"][0]["startMs"]==initial["contacts"][0]["startMs"]&&polished["contacts"][0]["endMs"]==initial["contacts"][0]["endMs"],"TA boundary correction changes neither physical contact clock");
    if(with_transfer)require(schedule::measure_route_motion(polished)["peakSpeed"].get<double>()<=schedule::measure_route_motion(initial)["peakSpeed"].get<double>()+1e-8,"A TA-corrected down never accelerates its unedited incoming transfer");
  }
  // A late TA witness before a neighboring color's acquisition needs its
  // original exit side. Merely raising that witness enters the other box.
  auto late_source=parse_aff("AudioOffset:0\n-\ntiming(0,195,4);arc(37999,38076,1,1,s,.96,.98,1,none,false);arc(38076,38128,.97,.99,s,1,1,0,none,false);\n");
  auto late=plan(contact("late-red","R.index",{{37944,{1,.36302055013672535}},{37964,{1.1921162192528654,.3666967149484164}},{38025,{1.2158824529411765,.3728933640699526}},{38036,{1.0971471016646885,.37604121786327566}},{38076,{1,.35110294117647056}},{38096,{1,.35110294117647056}}}));
  late["contacts"].push_back(contact("late-blue","L.index",{{38076,{.97,5.5/8.5}},{38128,{.99,5.5/8.5}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(late_source):late_source,false);
    auto initial=mirrored_case?reflected(late):late;
    initial["contacts"][0]["sources"]={prepared.judgments->objects[0].id};initial["contacts"][1]["sources"]={prepared.judgments->objects[1].id};
    const auto before=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&schedule::review_route_motion(initial)["yellowLineClear"]==true,"Late-witness opposite-color fixture begins completely nominal and motion clear");
    require(schedule::measure_touch_area_stability(*prepared.judgments,initial,before)["belowThresholdCount"].get<int>()>0,"Late-witness fixture retains an actual sustained TA deficit");
    const auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*prepared.judgments,polished);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(polished)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,polished,after)["belowThresholdCount"]==0,"A bounded late TA fit preserves the other color's acquisition corridor in both frames");
    for(const auto &w:polished["trajectoryRefinement"]["taPolishWindows"]){double anchor=w["hitTimeMs"],lo=w["startMs"],hi=w["endMs"];bool supported=false;
      for(const auto &h:before["judgmentHits"])supported|=h["contact"]==w["contact"]&&std::abs(h["timeMs"].get<double>()-anchor)<=40.;
      require(supported&&lo<=anchor&&anchor<=hi&&lo>=anchor-40.&&hi<=anchor+40.,"Late TA support keeps the existing independent runner clock bounds");
    }
  }
  // While two colors are actually gray their raw boxes may overlap. A
  // former exterior corner cannot remain mandatory when the TA core lies
  // across it; exact native replay still guards the later colored exit.
  auto gray_source=parse_aff("AudioOffset:0\n-\ntiming(0,175,4);arc(0,342,0,1,si,1,1,0,none,false);arc(343,514,1,.5,s,1,0,0,none,false);arc(343,514,1,.5,s,1,1,1,none,false);\n");
  auto gray_plan=plan(contact("gray-red","R.index",{{200,{.5949485564351,.227095136634047}},{280,{.75,1./8.5}},{343,{1.109463263318769,.6070237050043898}},{359,{1.1917457860337117,y}},{363,{1.180049879600963,y}},{514,{.7385,y}}}));
  gray_plan["contacts"].push_back(contact("gray-blue","L.index",{{0,{0,y}},{342,{1,y}},{343,{1,y}},{363,{1.-10./171,y-90./(8.5*171)-.1}},{514,{.5,1./8.5-.1}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(gray_source):gray_source,false);
    auto initial=mirrored_case?reflected(gray_plan):gray_plan;
    for(const auto &o:prepared.judgments->objects)initial["contacts"][o.time==0||o.arc.y1==0?1:0]["sources"].push_back(o.id);
    const auto before=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&schedule::review_route_motion(initial)["yellowLineClear"]==true,"The gray overlapping-box fixture begins red and motion clear");
    require(schedule::measure_touch_area_stability(*prepared.judgments,initial,before)["belowThresholdCount"].get<int>()>0,"The gray overlap retains a genuine sustained TA deficit");
    const auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*prepared.judgments,polished);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(polished)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,polished,after)["belowThresholdCount"]==0,"Released opposing geometry cannot exclude a feasible TA core in either frame");
  }
  // A diagonal arc needs a speed budget for both axes at its phase sample.
  auto diagonal_source=parse_aff("AudioOffset:0\n-\ntiming(0,180,4);arc(0,170,.25,1,s,0,1,0,none,false);\n");
  auto diagonal_plan=plan(contact("diagonal-phase","L.index",{{-100,{0,1./8.5}},{0,{.43,1./8.5}},{20,{.58,.19}},{40,{.74,.29}},{170,{1.3,5.5/8.5}},{200,{1.3,5.5/8.5}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(diagonal_source):diagonal_source,false);
    auto initial=mirrored_case?reflected(diagonal_plan):diagonal_plan;
    auto report=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(report)&&schedule::review_route_motion(initial)["yellowLineClear"]==true,"Diagonal phase fixture starts red and yellow clear");
    require(schedule::measure_touch_area_stability(*prepared.judgments,initial,report)["belowThresholdCount"].get<int>()>0,"Diagonal phase fixture exposes sustained TA failure");
    auto polished=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    require(schedule::refinement_nominal_clean(polished["report"])&&schedule::review_route_motion(polished)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,polished,polished["report"])["belowThresholdCount"]==0,"Euclidean phase fitting recovers TA without adding red or yellow in either frame");
    for(const auto &w:polished["trajectoryRefinement"]["taPolishWindows"]){
      double anchor=w["hitTimeMs"],lo=w["startMs"],hi=w["endMs"];bool supported=false;
      for(const auto &h:report["judgmentHits"])supported|=h["contact"]==w["contact"]&&std::abs(h["timeMs"].get<double>()-anchor)<=40.;
      require(lo<=anchor&&anchor<=hi&&lo>=anchor-40.&&hi<=anchor+40.&&supported,"Every widened TA fit retains runner-authorized bounded hit supports");
    }
  }
  auto approach=plan(contact("approach","L.index",{{100,{.2+1.9/8.5,y}},{120,{.2,y}},{1000,{.2,y}}}));
  auto approach_report=schedule::check(*chart.judgments,approach);
  require(approach_report["judgmentHits"].front()["timeMs"]==100,"Approaching bridge records first outer-edge entry, before reaching center");
  require(std::abs(schedule::touch_area_stability(*chart.judgments,chart.judgments->objects.front(),{.2+1.9/8.5,y},100,.1)-.5)<1e-12,"TA at first entry alone is approximately one half");
  auto approach_area=schedule::measure_touch_area_stability(*chart.judgments,approach,approach_report);
  require(approach_area["minimumStability"]==1&&approach_area["belowThresholdCount"]==0,"A bridge reaching center within its judgment window has full TA stability");
  require(approach_area["worstWitness"]["timeMs"]==100&&approach_area["worstWitness"]["witnessTimeMs"].get<double>()>=120,"TA witness time is separate from the unchanged first-hit ledger clock");
  auto approach_edit=approach;approach_edit["contacts"][0]["path"][0]["point"][0]=.2+.99*(1.9/8.5);
  auto approach_next=schedule::check(*chart.judgments,approach_edit);
  require(schedule::refinement_touch_area_admitted(*chart.judgments,approach,approach_report,approach_edit,approach_next),"Refinement admission uses the interior TA witness rather than rejecting first edge entry");
  auto grazer=approach;for(auto &k:grazer["contacts"][0]["path"])k["point"][0]=.2+.95*(1.9/8.5);
  auto grazer_report=schedule::check(*chart.judgments,grazer);
  require(!grazer_report["judgmentHits"].empty()&&schedule::measure_touch_area_stability(*chart.judgments,grazer,grazer_report)["minimumStability"].get<double>()<.995,"A true edge grazer remains below the TA floor throughout the judgment window");
  require(!schedule::refinement_touch_area_admitted(*chart.judgments,approach,approach_report,grazer,grazer_report),"Window-based TA still rejects an edited edge grazer");
  // Editing the start and one local span must not impose a new absolute
  // floor on a marginal but unchanged hit five seconds later on this contact.
  auto long_chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,6200,.2,.82,s,1,1,0,none,false);"),false);
  auto long_plan=plan(contact("long","L.index",{{100,{.21,y}},{120,{.212,y}},{1000,{.3,y}},{1100,{.31,y}},{1200,{.32,y}},{5000,{.7,y}},{5800,{.78+.95*(1.9/8.5),y}},{5900,{.79+.95*(1.9/8.5),y}},{5920,{.792+.95*(1.9/8.5),y}}}));
  auto long_old=schedule::check(*long_chart.judgments,long_plan);
  auto local_change=long_plan;local_change["contacts"][0]["path"][0]["point"][0]=.211;
  local_change["contacts"][0]["path"][3]["point"][0]=.32;
  auto long_new=schedule::check(*long_chart.judgments,local_change);
  require(long_new["judgmentHits"]==long_old["judgmentHits"]&&schedule::measure_touch_area_stability(*long_chart.judgments,long_plan,long_old)["belowThresholdCount"].get<int>()>0,"Long-contact fixture retains actual marginal hits outside its local edits");
  require(schedule::refinement_touch_area_admitted(*long_chart.judgments,long_plan,long_old,local_change,long_new),"Local TA admission preserves distant marginal hits and skips phase samples before the fixed contact start");
  auto end_plan=long_plan;for(auto &k:end_plan["contacts"][0]["path"])k["point"][0]=.2+k["timeMs"].get<double>()*.0001;
  auto end_old=schedule::check(*long_chart.judgments,end_plan);
  auto end_change=end_plan;end_change["contacts"][0]["path"].back()["point"][0]=.793;
  auto end_new=schedule::check(*long_chart.judgments,end_change);
  require(schedule::refinement_touch_area_admitted(*long_chart.judgments,end_plan,end_old,end_change,end_new),"A stable phase sample exactly at the fixed contact end is admitted");
  end_change["contacts"][0]["path"].back()["point"][0]=.792+.95*(1.9/8.5);
  end_new=schedule::check(*long_chart.judgments,end_change);json end_witness;
  auto endpoint_admitted=schedule::refinement_touch_area_admitted(*long_chart.judgments,end_plan,end_old,end_change,end_new,&end_witness);
  require(!endpoint_admitted&&end_witness["sampleTimeMs"]==5920,"An edited unstable phase sample exactly at the contact end is still checked");
  auto a=schedule::refine_trajectory(*chart.judgments,input,{{"strength","deep"}}),b=schedule::refine_trajectory(*mirror.judgments,reflected(input),{{"strength","deep"}});
  require(a["trajectoryRefinement"]["appliedTransactions"].template get<int>()>0,"Unified local loop repairs an avoidable yellow spike");
  require(schedule::check(*chart.judgments,a)["status"]=="valid","Every committed local proposal retains full red replay");
  require(schedule::review_route_motion(a)["yellowLineClear"].template get<bool>(),"A local committed correction clears the hotspot, not just its old adjacent-node alarm");
  require(schedule::measure_route_motion(a)["peakSpeed"].template get<double>()<schedule::measure_route_motion(input)["peakSpeed"].template get<double>(),"Local repair physically lowers peak speed instead of editing node counts");
  require(reflected(a)["contacts"][0]["path"]==b["contacts"][0]["path"],"Local operators and admission have exact handed mirror symmetry");
  require(a["trajectoryRefinement"]["localShapeExemptions"].size()>0&&a["trajectoryRefinement"]["normalMotionFrozen"]==true,"Shape relief is explicitly bound to Source-checked heuristic windows");
  const auto authorized=schedule::heuristic_repair_windows(input,schedule::review_route_motion(input).at("yellowRegions"),judgment::definition("execution").at("search").at("trajectoryRelaxation").at("windowHeuristic"));
  for(double t:{0.,250.,600.,1000.}){bool inside=false;for(const auto &w:authorized)inside|=t>=w.at("startMs").get<double>()&&t<=w.at("endMs").get<double>();if(inside)continue;bool same=false;for(const auto &k:a["contacts"][0]["path"])if(k["timeMs"]==t&&k["point"]==Point{.2,y})same=true;require(same,"Normal geometry outside the independently derived dependency windows stays unchanged");}
  const double raw_x=.2123456789123;
  auto two=plan(contact("two","L.index",{{0,{raw_x,y}},{200,{raw_x,y}},{210,{raw_x+1,y}},{220,{raw_x,y}},{400,{raw_x,y}},{600,{raw_x,y}},{610,{raw_x+1,y}},{620,{raw_x,y}},{800,{raw_x,y}},{1000,{raw_x,y}}}));
  require(schedule::check(*chart.judgments,two)["status"]=="valid","Two independent hotspots start red legal");
  auto together=schedule::refine_trajectory(*chart.judgments,two,{{"strength","small"}});
  require(together["trajectoryRefinement"]["completed"].template get<bool>()&&schedule::review_route_motion(together)["yellowLineClear"].template get<bool>(),"One bounded composition clears independent Source-window hotspots");
  for(const auto &entry:together["trajectoryRefinement"]["candidateConstruction"]){
    const auto family=entry.value("family",std::string());
    require(family.find("safe-box")==std::string::npos&&family.find("zigzag-clock-relaxation")==std::string::npos,"A successful nominal composition never activates fallback operators");
  }
  require(together["trajectoryRefinement"]["yellowLineClear"].get<bool>()&&together["trajectoryRefinement"]["appliedTransactions"].get<int>()>0&&together["trajectoryRefinement"]["replayChecks"].template get<int>()<=32,"Coupled hotspots share one complete proof in their natural window within a small work budget");
  for(double t:{0.,400.,800.,1000.}){bool inside=false;for(const auto &w:together["trajectoryRefinement"]["localShapeExemptions"])inside|=t>=w.at("startMs").get<double>()&&t<=w.at("endMs").get<double>();if(inside)continue;bool exact=false;for(const auto &k:together["contacts"][0]["path"])if(k["timeMs"]==t&&k["point"]==Point{raw_x,y})exact=true;require(exact,"Non-grid normal coordinates outside heuristic windows remain exact");}
  auto two_mirror=schedule::refine_trajectory(*mirror.judgments,reflected(two),{{"strength","small"}});
  require(reflected(together)["contacts"][0]["path"]==two_mirror["contacts"][0]["path"],"Source-window composition and raw frozen geometry retain exact grid-mirror behavior");
  auto bounded=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);arc(0,400,1.8,1.8,s,1,1,0,none,false);"),false);
  auto narrow=plan(contact("narrow-clock","L.index",{{0,{-.25,0}},{8,{-.25,0}},{12,{1.8,y}},{400,{1.8,y}}}));narrow["contacts"][0]["pressSource"]=bounded.judgments->objects[0].id;
  require(schedule::check(*bounded.judgments,narrow)["status"]=="valid","Clock-box obstruction fixture is red-legal before physical screening");
  auto blocked=schedule::refine_trajectory(*bounded.judgments,narrow,{{"strength","small"},{"ecoRoundsUsed",8}});bool bounded_rejection=false;
  for(const auto &c:blocked["trajectoryRefinement"]["candidateConstruction"])if(c.value("reason","")=="unreachable-selected-clock-boxes"){
    bounded_rejection=true;require(c["minimumRequiredPeakSpeed"].get<double>()>c["peakSpeedLimit"].get<double>(),"Pruning carries a strict necessary speed lower-bound witness");
    require(c.contains("infeasibilityScope"),"A fixed-clock rejection never claims whole-chart infeasibility");
  }
  if(blocked["trajectoryRefinement"]["yellowLineClear"].get<bool>())require(blocked["trajectoryRefinement"]["completed"].get<bool>()&&schedule::check(*bounded.judgments,blocked)["status"]=="valid","An expanded natural window may select a legal clearing clock without ECO");
  else require(bounded_rejection&&blocked["contacts"]==narrow["contacts"]&&!blocked["trajectoryRefinement"]["completed"].get<bool>(),"Unreachable remaining clocks preserve the legal checkpoint without claiming completion");
  auto swap_source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(20,4);");
  auto swap_chart=execution::prepare(swap_source,false),swap_mirror=execution::prepare(reflect(swap_source),false);
  auto swap_plan=plan(contact("first","L.index",{{0,{-.25,0}},{8,{-.25,0}}}));
  swap_plan["contacts"].push_back(contact("second","L.index",{{20,{1.25,0}},{28,{1.25,0}}}));
  for(std::size_t i=0;i<2;++i){swap_plan["contacts"][i]["pressSource"]=swap_chart.judgments->objects[i].id;swap_plan["contacts"][i]["sources"]={swap_chart.judgments->objects[i].id};}
  require(schedule::check(*swap_chart.judgments,swap_plan)["status"]=="valid","ECO jump fixture is red clean before rerouting");
  auto swapped=schedule::refine_trajectory(*swap_chart.judgments,swap_plan,{{"strength","deep"}});
  require(swapped["trajectoryRefinement"]["ecoRoundsTriggered"]==1&&swapped["trajectoryRefinement"]["yellowLineClear"]==true&&!swapped["trajectoryRefinement"]["appliedEcoMoves"].empty(),"An all-clock unreachable jump triggers one bounded ECO and clears yellow");
  require((swapped["trajectoryRefinement"]["appliedEcoMoves"][0]["kind"]=="eco-hand-swap"||swapped["trajectoryRefinement"]["appliedEcoMoves"][0]["kind"]=="eco-task-replan")&&schedule::check(*swap_chart.judgments,swapped)["status"]=="valid","ECO hand swap retains independent nominal legality");
  auto capped_swap=schedule::refine_trajectory(*swap_chart.judgments,swap_plan,{{"strength","deep"},{"ecoRoundsUsed",8}});
  require(capped_swap["contacts"]==swap_plan["contacts"]&&capped_swap["trajectoryRefinement"]["ecoRoundsTriggered"]==8&&capped_swap["trajectoryRefinement"]["appliedEcoMoves"].empty(),"The per-chart ECO cap survives repeated outer refinement calls");
  auto swap_reflected=schedule::refine_trajectory(*swap_mirror.judgments,reflected(swap_plan),{{"strength","deep"}});
  require(reflected(swapped)["contacts"]==swap_reflected["contacts"]&&schedule::check(*swap_mirror.judgments,swap_reflected)["status"]=="valid","ECO canonical candidates and complete commits have exact mirror symmetry");
  auto calendar=schedule::source_window_calendar(*bounded.judgments,narrow["contacts"][0],{1});
  require(bool(calendar),"The same AFF still has a wider Source-window control calendar");
  auto reachable=plan(*calendar);
  require(schedule::check(*bounded.judgments,reachable)["status"]=="valid"&&schedule::review_route_motion(reachable)["yellowLineClear"].get<bool>(),"Fixed-clock obstruction is not chart infeasibility: an actual Source calendar clears red and yellow");
  auto margin=judgment::definition("techniques")["margin"];double phase=margin["phaseMs"],fraction=margin["spatialRadiusFraction"];
  for(auto shift:std::array<std::array<double,3>,6>{{{1.9/8.5*fraction,0,0},{-1.9/8.5*fraction,0,0},{0,2.5/8.5*fraction,0},{0,-2.5/8.5*fraction,0},{0,0,phase},{0,0,-phase}}}){
    auto variant=reachable;for(auto &c:variant["contacts"]){c["startMs"]=c["startMs"].get<double>()+shift[2];c["endMs"]=c["endMs"].get<double>()+shift[2];for(auto &k:c["path"]){k["timeMs"]=k["timeMs"].get<double>()+shift[2];k["point"][0]=k["point"][0].get<double>()+shift[0];k["point"][1]=k["point"][1].get<double>()+shift[1];}}
    require(schedule::check(*bounded.judgments,variant)["status"]=="valid","The wider Source calendar preserves all six registered input perturbations");
  }
  auto forged=input;for(auto &k:forged["contacts"][0]["path"])k["point"]={5.,5.};forged["report"]=schedule::check(*chart.judgments,input);
  auto rejected=schedule::refine_trajectory(*chart.judgments,forged);
  require(rejected["contacts"]==forged["contacts"]&&rejected["report"]["status"]!="valid","Supplied reports never override a fresh red replay");
  auto interrupted=schedule::refine_trajectory(*chart.judgments,input,{{"maximumReplayChecks",0}});
  require(interrupted["contacts"]==input["contacts"]&&!interrupted["trajectoryRefinement"]["completed"].template get<bool>(),"An interrupted local transaction returns the unmodified checkpoint");
  auto uniform=plan(contact("local-uniform","L.index",{{0,{0.,0.}},{100,{.1,0.}}}));
  auto changed=uniform;changed["contacts"][0]["path"][1]["point"][0]=.2;
  auto changed_scope=schedule::changed_motion_windows(uniform,changed);
  require(changed_scope.size()==1,"Actual changed geometry defines one robustness window, independent of candidate labels");
  auto early=schedule::coherent_local_perturb(changed,changed_scope,{0,0,-20});
  require(early["contacts"][0]["startMs"]==-20&&early["contacts"][0]["endMs"]==80,"A whole changed episode moves coherently: identical entry and exit phase, no duration compression");
  auto local_before=plan(contact("local-window","L.index",{{0,{0.,0.}},{100,{0.,0.}},{200,{0.,0.}},{300,{0.,0.}},{400,{0.,0.}}}));
  auto local_after=local_before;local_after["contacts"][0]["path"][2]["point"][0]=.1;
  auto scope=schedule::changed_motion_windows(local_before,local_after);
  require(scope.size()==1&&scope[0]["startMs"]==100&&scope[0]["endMs"]==300,"Only intervals whose physical interpolation changed belong to the local robustness scope");
  auto stressed=schedule::coherent_local_perturb(local_after,scope,{.01,0,20});
  const auto &trajectory=stressed["contacts"][0]["path"];
  require(trajectory.front()==local_after["contacts"][0]["path"].front()&&trajectory.back()==local_after["contacts"][0]["path"].back(),"Local stress leaves unchanged tight regions and physical episode endpoints untouched");
  for(std::size_t i=1;i<trajectory.size();++i)require(trajectory[i]["timeMs"].get<double>()>trajectory[i-1]["timeMs"].get<double>(),"Coherent local clock taper cannot reverse time or create a zero-time jump");
  auto mirror_stress=schedule::coherent_local_perturb(reflected(local_after),schedule::changed_motion_windows(reflected(local_before),reflected(local_after)),{-.01,0,20});
  auto expected=reflected(stressed);require(expected["contacts"][0]["path"].size()==mirror_stress["contacts"][0]["path"].size(),"Mirrored local probes retain identical physical topology");
  for(std::size_t i=0;i<trajectory.size();++i){const auto &a=expected["contacts"][0]["path"][i],&b=mirror_stress["contacts"][0]["path"][i];require(a["timeMs"]==b["timeMs"]&&std::abs(a["point"][0].get<double>()-b["point"][0].get<double>())<1e-12,"Local coherent probes have mirrored clocks and reflected physical coordinates");}

  // Short boundary episodes fail the same coherent phase in independent
  // regions. One composition must retain every failing contact witness.
  auto boundary_source=parse_aff("AudioOffset:0\n-\ntiming(0,216,4);arc(100,146,0,1,s,1,1,0,none,false);arc(900,946,0,1,s,1,1,0,none,false);arc(1800,2800,.2,.2,s,1,1,0,none,false);");
  auto boundary_plan=plan(contact("short-a","L.index",{{123,{.5,y}},{125,{1,y}},{180,{1,y}}}));
  boundary_plan["contacts"].push_back(contact("short-b","L.index",{{923,{.5,y}},{925,{1,y}},{980,{1,y}}}));
  boundary_plan["contacts"].push_back(contact("smooth-control","L.index",{{1800,{.2,y}},{2200,{.2,y}},{2210,{1.2,y}},{2220,{.2,y}},{2800,{.2,y}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(boundary_source):boundary_source,false);
    auto initial=mirrored_case?reflected(boundary_plan):boundary_plan;
    require(schedule::check(*prepared.judgments,initial)["status"]=="valid","Independent short boundary episodes start red legal");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    require(schedule::check(*prepared.judgments,result)["status"]=="valid","Boundary phase pruning preserves the complete red checkpoint");

    for(const auto &entry:result["trajectoryRefinement"]["audit"]){

      if(entry.value("reason",std::string{})=="nominal-full-replay-or-fixed-physical-gate"&&entry.contains("nominalGate")&&entry["nominalGate"].value("touchAreaChecks",std::string{})=="not-run")
        require(!entry.contains("taNudge")&&!entry.contains("touchAreaSummary")&&!entry.contains("touchAreaMirrorSummary"),"Nominal-invalid proposals reject before TA nudge and full-chart summaries");
      if(!entry.contains("failedProbe"))continue;
      const auto &probe=entry["failedProbe"];
      if(probe.value("issues",json::array()).size()<2||!probe.contains("sourceWitness"))continue;
      require(probe["sourceWitness"].is_array()&&probe["sourceWitness"].size()>=2,"A multi-issue composition extracts all boundary witnesses together");

    }
    require(result["trajectoryRefinement"]["appliedTransactions"].get<int>()>0,"Boundary clock safety still permits the independent smooth region to commit");
    // A stronger clock corridor can prevent the old failure during construction.
    // If replay exposes it, the exclusion must survive unrelated commits.
    std::set<std::size_t> excluded;
    for(const auto &entry:result["trajectoryRefinement"]["audit"]){
      if(entry.value("family",std::string{})=="composition"){
        for(const auto &target:entry.at("targetRegions"))require(!excluded.count(target.get<std::size_t>()),"Failed composition regions stay excluded across local commits");
        json failures=entry.value("nominalFailureWitness",json::array());
        if(entry.contains("failedProbe"))failures=entry["failedProbe"].value("sourceWitness",json::array());
        if(!failures.is_array())failures=json::array({failures});
        for(const auto &failure:failures)if(failure.contains("contact")&&failure.contains("sampleTimeMs"))
          for(const auto &target:entry.at("targetRegions")){
            const auto &region=result["trajectoryRefinement"]["constructionScope"].at(target.get<std::size_t>()-1);
            const double t=failure.at("sampleTimeMs");
            if(t>=region["startMs"].get<double>()-20&&t<=region["endMs"].get<double>()+20)
              for(const auto &id:region["contacts"])if(id==failure["contact"])excluded.insert(target.get<std::size_t>());
          }
      }
      if(entry.value("status",std::string{})=="accepted"&&entry.value("family",std::string{}).find("eco-")==0)excluded.clear();
    }
  }
  // A healthy late down earns a short first Arc before the yellow spike.
  // Replacing that entry shifts it outside the first Source under +phase;
  // retain the real entry prefix and fit only the later motion instead.
  auto entry_source=parse_aff("AudioOffset:0\n-\ntiming(0,216,4);arc(0,23,.75,.75,s,.33,.33,1,none,false);arc(23,700,.8,.8,s,.5,.5,1,none,false);\n");
  auto entry_plan=plan(contact("late-controller","R.index",{{20,{.75,.29235294117647065}},{23,{.77,.2817647058823529}},{28,{.77,.2817647058823529}},{100,{.8,.38235294117647056}},{150,{.8,.38235294117647056}},{160,{1.7,.38235294117647056}},{170,{.8,.38235294117647056}},{700,{.8,.38235294117647056}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(entry_source):entry_source,false);
    auto initial=mirrored_case?reflected(entry_plan):entry_plan;
    const auto before=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&schedule::review_route_motion(initial)["yellowLineClear"]==false,"A late first-Arc entry is red legal before its later yellow spike");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Entry-preserving reconstruction clears the spike with full mirrored admission");
    require(after["judgmentHits"].front()["timeMs"]==before["judgmentHits"].front()["timeMs"]&&result["contacts"][0]["startMs"]==20,"The first short Source retains its real down and actual judgment clock");
    bool repaired=false;for(const auto &a:result["trajectoryRefinement"]["audit"])repaired|=a.value("family",std::string{})=="entry-preserving-composition"&&a.value("status",std::string{})=="accepted";
    require(repaired,"A witnessed first-judgment loss reaches the bounded entry-preserving family");
  }
  // Two independent late discrete downs follow idle controller tails by
  // exactly one phase. Keeping each down exposes a zero-time transfer under
  // +phase; reclaim real post-score tail time on the original group-end side.
  auto transfer_source=parse_aff("AudioOffset:0\n-\ntiming(0,600,4);arc(0,143,.75,1.25,s,1,1,1,none,false);arc(0,1,.75,.75,s,1,1,0,none,true)[arctap(0)];arc(286,287,.955,.955,s,.289,.289,0,none,true)[arctap(286)];arc(2000,2143,.75,1.25,s,1,1,1,none,false);arc(2000,2001,.75,.75,s,1,1,0,none,true)[arctap(2000)];arc(2286,2287,.955,.955,s,.289,.289,0,none,true)[arctap(2286)];\n");
  auto transfer_plan=plan(contact("tail-controller","R.index",{{0,{.75,y}},{8,{.75,y}},{143,{1.25,y}},{286,{1.25,y}}}));
  const double next_y=(1+4.5*.289)/8.5;
  transfer_plan["contacts"].push_back(contact("tail-following","R.index",{{306,{.955,next_y}},{314,{.955,next_y}}}));
  for(std::size_t i=0;i<2;++i){auto c=transfer_plan["contacts"][i];c["id"]=c["id"].get<std::string>()+"-second";c["startMs"]=c["startMs"].get<double>()+2000;c["endMs"]=c["endMs"].get<double>()+2000;for(auto &k:c["path"])k["timeMs"]=k["timeMs"].get<double>()+2000;transfer_plan["contacts"].push_back(std::move(c));}
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(transfer_source):transfer_source,false);
    auto initial=mirrored_case?reflected(transfer_plan):transfer_plan;
    for(const auto &o:prepared.judgments->objects){const std::size_t packet=o.time>=2000?2:0;const auto target=packet+(o.kind=="sky"&&o.time!=0&&o.time!=2000?1:0);initial["contacts"][target]["sources"].push_back(o.id);if(o.kind=="sky")initial["contacts"][target]["pressSource"]=o.id;}
    require(schedule::refinement_nominal_clean(schedule::check(*prepared.judgments,initial)),"Both late-down packets begin with independently legal actual consumptions");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Successive post-score tail repairs retain full mirrored red, yellow and TA admission");
    for(std::size_t i:{1,3}){
      bool same_path=true;for(const auto &k:result["contacts"][i]["path"])for(int axis=0;axis<2;++axis)same_path&=std::abs(k["point"][axis].get<double>()-initial["contacts"][i]["path"][0]["point"][axis].get<double>())<1e-12;
      require(result["contacts"][i]["startMs"]==initial["contacts"][i]["startMs"]&&result["contacts"][i]["endMs"]==initial["contacts"][i]["endMs"]&&same_path&&result["contacts"][i]["pressSource"]==initial["contacts"][i]["pressSource"],"The following discrete downs retain exact clocks and Source, with geometric path equal through reflection roundoff");
    }
    std::size_t repaired=0;for(const auto &move:result["trajectoryRefinement"]["appliedEcoMoves"])repaired+=move.value("transferPhaseHeadroom",false);
    require(repaired==2,"An earlier strict ECO proof does not hide the next real entry/transfer witness");
  }
  // Two parallel same-color Sources have overlapping wide calendars.
  // Moving both clocks early/middle/late keeps their 40ms separation; an
  // independent pair can use the existing approach time without an ECO.
  const auto independent_source=parse_aff("AudioOffset:0\n-\ntiming(0,204,4);arc(0,200,0,0,s,1,1,0,none,false);arc(40,240,1,1,s,1,1,0,none,false);arc(1000,1200,0,0,s,1,1,0,none,false);arc(1040,1240,1,1,s,1,1,0,none,false);\n");
  auto independent_plan=plan(contact("independent-controller","L.index",{{0,{-.6,y}},{8,{-.6,y}},{100,{-.6,y}},{101,{0,y}},{110,{0,y}},{120,{1,y}},{240,{1,y}}}));
  auto independent_second=independent_plan["contacts"][0];independent_second["id"]="independent-second";independent_second["startMs"]=1000;independent_second["endMs"]=1240;
  for(auto &k:independent_second["path"])k["timeMs"]=k["timeMs"].get<double>()+1000;
  independent_plan["contacts"].push_back(std::move(independent_second));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(independent_source):independent_source,false);
    auto initial=mirrored_case?reflected(independent_plan):independent_plan;
    require(schedule::refinement_nominal_clean(schedule::check(*prepared.judgments,initial))&&schedule::review_route_motion(initial)["yellowRegionCount"]==2,"Two independent Source-clock packets start red legal with actual fast visits");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"maximumReplayChecks",64}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Independent Source clocks pass complete mirrored red, motion, TA and coherent admission");
    require(result["trajectoryRefinement"]["ecoRoundsTriggered"]==0&&result["contacts"][0]["startMs"]==0&&result["contacts"][0]["endMs"]==240,"The independent phase fit retains the original physical down/up clocks without spending an ECO");
    require(result["contacts"][1]["startMs"]==1000&&result["contacts"][1]["endMs"]==1240,"The second independent packet also retains its physical down/up clocks");
    for(const auto &a:result["trajectoryRefinement"]["audit"])for(const auto &family:a.value("operatorFamilies",json::array()))if(family.get<std::string>().find("independent-arc-clock-relaxation")!=std::string::npos)
      require(a.at("targetRegions").size()==1,"Independent Arc patterns do not expand the old composition/pairing Cartesian portfolio");
    bool used=false;for(const auto &a:result["trajectoryRefinement"]["audit"])if(a.value("status",std::string{})=="accepted")for(const auto &family:a.value("operatorFamilies",json::array()))used|=family.get<std::string>().find("independent-arc-clock-relaxation")!=std::string::npos;
    require(used,"The actual accepted transaction uses independent per-judgment clocks");
  }
  // Both final arcs score at their crossing. The last part of each Arc
  // offers a distinct scoring region after the colors have separated.
  auto divergent_source=parse_aff("AudioOffset:0\n-\ntiming(0,170,4);arc(400,488,0,1,s,1,0,0,none,false);arc(400,488,1,0,s,1,0,1,none,false);");
  auto divergent=plan(contact("left-tail","L.index",{{444,{.5,3.25/8.5}},{488,{1,1./8.5}}}));
  divergent["contacts"].push_back(contact("right-tail","R.index",{{444,{.5,3.25/8.5}},{488,{0,1./8.5}}}));
  for(bool mirror:{false,true}){
    auto chart=execution::prepare(mirror?reflect(divergent_source):divergent_source,false);
    auto initial=mirror?reflected(divergent):divergent;
    for(auto &c:initial["contacts"])for(const auto &o:chart.judgments->objects)
      if((o.arc.color==0)==(c["finger"]=="L.index"))c["sources"]={o.id};
    const auto before=schedule::check(*chart.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&schedule::review_route_motion(initial)["yellowRegionCount"]==2,"Both crossing singletons are covered before their rapid terminal sweeps");
    const auto result=schedule::refine_trajectory(*chart.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*chart.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"].get<bool>()&&
      schedule::measure_touch_area_stability(*chart.judgments,result,after)["belowThresholdCount"]==0,"Two separate terminal entries preserve the stable Arc judgments and clear both sweeps");
    bool paired=false;for(const auto &move:result["trajectoryRefinement"]["appliedEcoMoves"])paired|=move.value("pairedSingletonTailEntry",false);
    require(paired&&result["contacts"][0]["startMs"]>444&&result["contacts"][1]["startMs"]>444,"The coupled candidate retimes both real terminal downs together");
  }
  // An isolated speed spike on an otherwise reachable Arc needs a new
  // knot clock. The original spatial samples, down and up can all stay.
  auto uneven_source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,200,0,1,s,0,0,0,none,false);");
  auto uneven=plan(contact("uneven-clock","L.index",{{0,{0,2./17}},{80,{.4,2./17}},
    {100,{.46,2./17}},{105,{.56,2./17}},{125,{.625,2./17}},{200,{1,2./17}}}));
  for(bool mirror:{false,true}){
    auto chart=execution::prepare(mirror?reflect(uneven_source):uneven_source,false);
    auto initial=mirror?reflected(uneven):uneven;
    initial["contacts"][0]["sources"]={chart.judgments->objects[0].id};
    const auto before=schedule::check(*chart.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"A short speed excursion keeps its real Arc hit");
    const auto result=schedule::refine_trajectory(*chart.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*chart.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"].get<bool>()&&
      schedule::measure_touch_area_stability(*chart.judgments,result,after)["belowThresholdCount"]==0,"Reallocated interior knot clocks clear speed and retain the stable Arc hit");
    bool used=false;for(const auto &move:result["trajectoryRefinement"]["audit"])if(move.value("status","")=="accepted"&&move["family"]=="speed-limited-knot-clocks")used=true;
    require(used&&result["contacts"][0]["startMs"]==0&&result["contacts"][0]["endMs"]==200,"The direct speed fit retains both physical contact clocks");
  }
  // The press and the singleton Hold have separate clocks even at the same
  // authored onset. A late Hold down can spend the real scoring window on
  // a slower cross-lane transfer while the discrete input stays exact.
  auto return_source=parse_aff("AudioOffset:0\n-\ntiming(0,40,4);(1000,4);hold(1000,1400,1);(1900,1);");
  auto return_plan=plan(contact("ground-press","R.index",{{1000,{1.25,0}},{1008,{1.25,0}}}));
  return_plan["contacts"].push_back(contact("return-hold","R.index",{{1009,{-.25,0}},{1021,{-.25,0}}}));
  return_plan["contacts"].push_back(contact("later-press","R.index",{{1900,{-.25,0}},{1908,{-.25,0}}}));
  for(bool mirror:{false,true}){
    auto chart=execution::prepare(mirror?reflect(return_source):return_source,false);
    auto initial=mirror?reflected(return_plan):return_plan;
    for(const auto &o:chart.judgments->objects){
      auto &c=initial["contacts"][o.kind=="hold"?1:o.time==1000?0:2];
      c["sources"]={o.id};if(o.kind=="tap")c["pressSource"]=o.id;
    }
    const auto before=schedule::check(*chart.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&!schedule::review_route_motion(initial)["yellowLineClear"].get<bool>(),"The singleton Hold starts covered after an excessive cross-lane transfer");
    const auto result=schedule::refine_trajectory(*chart.judgments,initial,{{"strength","deep"}});
    const auto after=schedule::check(*chart.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"].get<bool>()&&
      schedule::measure_touch_area_stability(*chart.judgments,result,after)["belowThresholdCount"]==0,"A later real Hold down clears motion and remains inside the stable scoring window");
    require(after["timelineAudit"]["physicalInputConsumptions"]==before["timelineAudit"]["physicalInputConsumptions"]&&
      result["contacts"][0]["startMs"]==1000&&result["contacts"][1]["startMs"]>1009,"The return preserves the discrete press clock and consumption");
  }
  // Three short moving Sources admit a common physical placement. The
  // original down followed the first Source head, creating a needless jump
  // from the previous controller and preserving that bad entry in box fits.
  const auto seed_entry_source=parse_aff("AudioOffset:0\n-\ntiming(0,165,4);arc(45,46,.5,.5,s,1,1,0,none,true)[arctap(45)];arc(227,500,.5,.5,s,1,1,0,none,false);arc(500,530,0,1,s,1,1,0,none,false);arc(530,561,1,.38,s,1,1,0,none,false);arc(561,591,.38,.63,s,1,1,0,none,false);\n");
  auto seed_entry_plan=plan(contact("seed-previous","L.index",{{45,{.5,y}},{460,{.5,y}}}));
  seed_entry_plan["contacts"].push_back(contact("seed-controller","L.index",{{480,{0,y}},{500,{0,y}},{520,{2./3,y}},{530,{1,y}},{540,{.8,y}},{550,{.6,y}},{560,{.4,y}},{561,{.38,y}},{580,{.5383333333333333,y}},{581,{.5466666666666666,y}},{591,{.63,y}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(seed_entry_source):seed_entry_source,false);
    auto initial=mirrored_case?reflected(seed_entry_plan):seed_entry_plan;
    for(const auto &o:prepared.judgments->objects)if(o.kind=="sky"){initial["contacts"][0]["pressSource"]=o.id;initial["contacts"][0]["sources"].push_back(o.id);}
    require(schedule::refinement_nominal_clean(schedule::check(*prepared.judgments,initial))&&schedule::review_route_motion(initial)["yellowLineClear"]==false,"A short multi-Arc controller begins red legal with a yellow entry and fast source-following motion");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"maximumReplayChecks",64}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"The real previous endpoint clears the short controller under full mirrored admission");
    require(result["contacts"][0]==initial["contacts"][0]&&result["contacts"][1]["startMs"]==480&&result["contacts"][1]["endMs"]==591&&result["trajectoryRefinement"]["ecoRoundsTriggered"]==0,"The old controller, physical down/up clocks and ECO allowance remain intact");
    bool used=false;for(const auto &a:result["trajectoryRefinement"]["audit"])used|=a.value("family",std::string{})=="seed-stationary-entry"&&a.value("status",std::string{})=="accepted";
    require(used,"The bounded seed placement is the actual accepted transaction");
  }
  // A seven-ms late tail cannot retain a positive clock shoulder. The
  // bounded existing ECO must get a turn before fallback fits use the quota.
  const auto late_short_source=parse_aff("AudioOffset:0\n-\ntiming(0,552,4);arc(200,227,.25,-.5,s,0,0,0,none,false);arc(200,227,.75,1.5,s,0,0,1,none,false);\n");
  auto late_short_plan=plan(contact("late-short-left","L.index",{{220,{-.3055555555555556,2./17}},{227,{-.5,2./17}}}));
  late_short_plan["contacts"].push_back(contact("late-short-right","R.index",{{220,{1.3055555555555556,2./17}},{227,{1.5,2./17}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(late_short_source):late_short_source,false);
    auto initial=mirrored_case?reflected(late_short_plan):late_short_plan;
    for(const auto &o:prepared.judgments->objects)if(o.kind=="arc")initial["contacts"][o.arc.color==(mirrored_case?1:0)?0:1]["sources"].push_back(o.id);
    require(schedule::refinement_nominal_clean(schedule::check(*prepared.judgments,initial))&&schedule::review_route_motion(initial)["yellowLineClear"]==false,"The late singleton pair has complete real hits and excessive short-tail motion");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"The existing short-Arc ECO retains full mirrored red, yellow and TA admission");
    bool early=false;for(const auto &a:result["trajectoryRefinement"]["ecoAudit"]["windowReplans"])early|=a.value("earlyShortArcEntry",false)&&a.value("shortArcHeadHold",false);
    require(early&&result["trajectoryRefinement"]["ecoRoundsTriggered"]==1&&result["trajectoryRefinement"]["nominalProposals"].get<int>()<128,"Exactly one early existing ECO turn clears the pair inside the original nominal quota");
  }
  // A gray crossing has a real later reacquisition. The short detour is
  // yellow, but a plain chord reaches the exclusive side too late under
  // +phase. Preserve healthy context and advance the old acquisition pose.
  const auto acquisition_source=parse_aff("AudioOffset:0\n-\ntiming(0,153,4);arc(0,108,.5,.5,s,0,0,0,none,false);arc(0,108,.5,.5,s,1,1,1,none,false);arc(108,304,.5,0,sisi,0,1,0,none,false);arc(304,500,0,0,s,1,1,0,none,false);arc(108,402,.5,1.25,sisi,1,0,1,none,false);arc(500,696,0,.5,sisi,1,0,1,none,false);arc(500,892,0,.5,si,1,1,0,none,false);arc(696,892,.5,.5,s,0,0,1,none,false);\n");
  auto acquisition_plan=plan(contact("acquisition-left","L.index",{{0,{.5,2./17}},{108,{.5,2./17}},{128,{.4202000524833104,.20214112090002428}},{160,{.2976083284388031,.3319441228295026}},{200,{.1638495548693416,.4735710595501089}},{240,{.0643406479383053,.5789334315947355}},{280,{.009220421504467335,.6372960242893875}},{304,{0,y}},{500,{0,y}},{520,{.04002845329504668,y}},{524.34210527691,{.04866305404156973,y}},{540,{-.06020005236033471,y}},{560,{-.020940826759756226,y}},{564,{-.013241839580823006,y}},{579.65789472309,{.15689564297661573,y}},{580,{.15755410901181033,y}},{600,{.19503764040452345,y}},{620,{.23126914512041763,y}},{660,{.299055265245608,y}},{892,{.5,y}},{3000,{.5,y}}}));
  acquisition_plan["contacts"].push_back(contact("acquisition-right","R.index",{{0,{.8,y}},{40,{.546096321436504,y}},{108,{.5,y}},{128,{.5858042117154281,.5864911446714625}},{160,{.7202836577915941,.49156447685299237}},{200,{.877479644819374,.38060260365691245}},{240,{1.0149128437569392,.2835909338186311}},{280,{1.1253879972588217,.20560847252318476}},{300,{1.168644851585662,.175074222410121}},{340,{1.2283643825299406,.13291925939063007}},{382,{1.25,2./17}},{500,{.09765625,.6056985294117647}},{510,{0,y}},{520,{.04217553302149869,.6024023768007661}},{520.7478696206,{.04528482838257447,.5991101817125682}},{540,{.2946413342386336,.48332094068253234}},{560,{.37422523050757756,.3990556387507093}},{564,{.3889756443401643,.38343755351620573}},{580,{.3072634650786593,.3467614088881917}},{583.2521303794,{.2893651923168542,.34067214931156614}},{600,{.3444834595378569,.28231163107756324}},{620,{.40050054723467504,.22299942057504996}},{660,{.4770696282000222,.1419262760235059}},{696,{.5,2./17}},{3000,{.5,2./17}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(acquisition_source):acquisition_source,false);
    auto initial=mirrored_case?reflected(acquisition_plan):acquisition_plan;
    for(const auto &o:prepared.judgments->objects)if(o.kind=="arc")initial["contacts"][o.arc.color==(mirrored_case?1:0)?0:1]["sources"].push_back(o.id);
    const auto acquisition_before=schedule::check(*prepared.judgments,initial);const auto acquisition_motion=schedule::review_route_motion(initial);
    require(schedule::refinement_nominal_clean(acquisition_before)&&acquisition_motion["yellowRegionCount"]==1,"A gray crossing begins with correct real acquisition and one local yellow detour");
    // Equal down clocks retain the real gray priority conflict. Exhausting
    // the existing ECO ledger isolates the fixed-topology fallback here.
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"ecoRoundsUsed",8}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"The acquisition pose chord retains full mirrored red, motion, TA and coherent admission");
    bool used=false;for(const auto &a:result["trajectoryRefinement"]["audit"])if(a.value("family",std::string{})=="seed-acquisition-chord"&&a.value("status",std::string{})=="accepted"){
      used=true;for(const auto &w:a.at("robustnessScope"))require(w.at("startMs").get<double>()>=500&&w.at("endMs").get<double>()<600,"Actual probes exclude raw context outside the explicit seed edit");
    }
    require(used,"The actual transaction uses the real acquisition pose instead of a plain chord");
    require(result["trajectoryRefinement"]["ecoRoundsTriggered"]==8&&result["trajectoryRefinement"]["appliedEcoMoves"].empty(),"The path-only proof does not reset or exceed the consumed ECO budget");
    json old_context;for(const auto &k:initial["contacts"][1]["path"])if(k["timeMs"]==300)old_context=k["point"];
    bool unchanged=false;for(const auto &k:result["contacts"][1]["path"])if(k["timeMs"]==300){unchanged=k["point"]==old_context;break;}
    require(unchanged,"Caller coordinates outside the explicit edit survive canonical frame construction exactly");
  }
  // Three adjacent tight transfers share one connected bounded proof,
  // retaining the ordinary opposite controller throughout the long block.
  std::string connected_aff="AudioOffset:0\n-\ntiming(0,600,4);arc(0,5000,-1,-1,s,1,1,0,none,false);";
  json connected_plan={{"format","execution-plan/2"},{"contacts",json::array()}};
  for(int shift:{0,500,1000}){
    connected_aff+="arc("+std::to_string(shift)+","+std::to_string(shift+143)+",.75,1.25,s,1,1,1,none,false);arc("+std::to_string(shift)+","+std::to_string(shift+1)+",.75,.75,s,1,1,0,none,true)[arctap("+std::to_string(shift)+")];arc("+std::to_string(shift+286)+","+std::to_string(shift+287)+",.955,.955,s,.289,.289,0,none,true)[arctap("+std::to_string(shift+286)+")];";
    const double clock=shift;
    connected_plan["contacts"].push_back(contact("connected-controller-"+std::to_string(shift),"R.index",{{clock,{.75,y}},{clock+8,{.75,y}},{clock+143,{1.25,y}},{clock+286,{1.25,y}}}));
    connected_plan["contacts"].push_back(contact("connected-down-"+std::to_string(shift),"R.index",{{clock+306,{.955,next_y}},{clock+314,{.955,next_y}}}));
  }
  connected_plan["contacts"].push_back(contact("connected-normal","L.index",{{0,{-1,y}},{5000,{-1,y}}}));
  const auto connected_source=parse_aff(connected_aff+"\n");
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(connected_source):connected_source,false);
    auto initial=mirrored_case?reflected(connected_plan):connected_plan;
    for(const auto &o:prepared.judgments->objects){
      if(o.kind=="arc"&&o.arc.color==(mirrored_case?1:0)){initial["contacts"][6]["sources"].push_back(o.id);continue;}
      const auto packet=std::size_t(o.time/500);const auto target=2*packet+(o.kind=="sky"&&o.time>500*packet?1:0);initial["contacts"][target]["sources"].push_back(o.id);if(o.kind=="sky")initial["contacts"][target]["pressSource"]=o.id;
    }
    require(schedule::refinement_nominal_clean(schedule::check(*prepared.judgments,initial))&&schedule::review_route_motion(initial)["yellowRegionCount"]==3,"Connected packets begin independently legal with three real transfer defects");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"One connected transaction clears all three transfers under complete mirrored admission");
    require(result["trajectoryRefinement"]["ecoRoundsTriggered"]==1&&result["contacts"][6]==initial["contacts"][6],"Combining actual packet edits saves real ECO proofs and preserves the normal opposite path exactly");
    const auto &move=result["trajectoryRefinement"]["appliedEcoMoves"].front();
    require(move["region"]["connectedSeedTargets"].size()==3&&move["endMs"].get<double>()-move["startMs"].get<double>()<=judgment::definition("execution")["search"]["trajectoryRelaxation"]["windowHeuristic"]["maximumSpanMs"].get<double>(),"The combined proof records all seeds within the unchanged physical-window budget");
  }
  // Separate Source clocks recover two local Arc/Hold transitions while a
  // healthy opposite controller occupies the long surrounding block.
  auto interleaved_source=parse_aff("AudioOffset:0\n-\ntiming(0,204,4);hold(0,1471,4);arc(0,294,0,1,si,1,1,0,none,false);arc(294,1765,1,-.5,soso,1,0,0,none,false);arc(200,5000,-1,-1,s,1,1,1,none,false);\n");
  auto interleaved_plan=plan(contact("mixed-controller","L.index",{{183.73529411764684,{0.8314259578912723,0.6470588235294118}},{203.73529411764684,{0.8859442601391053,0.6470588235294118}},{223.73529411764684,{0.9303561224688806,0.6470588235294118}},{243.73529411764684,{0.9641549150185627,0.6470588235294118}},{263.73529411764684,{0.9869550768882455,0.6470588235294118}},{283.73529411764684,{0.9984965144395077,0.6470588235294118}},{294.0,{1.0,0.6470588235294118}},{303.73529411764684,{1.25,0.0}},{418.58823529411893,{1.25,0.0}},{492.58823529411893,{0.9585779727499697,0.6324392844999893}},{536.5882352941189,{0.9585779727499697,0.6324392844999893}},{610.5882352941189,{1.25,0.0}},{848.7647058823532,{1.25,0.0}},{933.7647058823532,{0.6408016805648624,0.5202829460817161}},{977.7647058823532,{0.6408016805648624,0.5202829460817161}},{1062.7647058823532,{1.25,0.0}},{1254.9411764705874,{1.25,0.0}},{1374.9411764705874,{0.07448212573541824,0.3204054561419123}},{1418.9411764705874,{0.07448212573541824,0.3204054561419123}},{1471.0,{0.5844494388355025,0.18140603031563923}},{1512.5,{0.9321007513584357,0.10107921283970227}},{1538.9411764705874,{0.8642788724569028,0.05985903841467112}},{1632.5,{-0.2922010122625218,0.16381287635576613}},{1676.5,{-0.35463007015128467,0.19612909455700803}},{1765,{0.4881826627714399,0.22779548176603}}}));
  interleaved_plan["contacts"].push_back(contact("normal-controller","R.index",{{350,{-1,y}},{5000,{-1,y}}}));
  interleaved_plan["contacts"].push_back(contact("captured-hold-head","R.index",{{0,{1.25,0}},{80,{1.25,0}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(interleaved_source):interleaved_source,false);
    auto initial=mirrored_case?reflected(interleaved_plan):interleaved_plan;
    for(const auto &o:prepared.judgments->objects){
      if(o.kind=="hold"){initial["contacts"][0]["sources"].push_back(o.id);initial["contacts"][2]["sources"].push_back(o.id);}
      else initial["contacts"][o.arc.color==(mirrored_case?1:0)?0:1]["sources"].push_back(o.id);
    }
    const auto before=schedule::check(*prepared.judgments,initial);
    require(schedule::refinement_nominal_clean(before)&&schedule::review_route_motion(initial)["yellowRegionCount"]==2,"The captured Hold and moving Arc fixture begins red legal with two yellow transitions");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"},{"maximumReplayChecks",64}});
    const auto after=schedule::check(*prepared.judgments,result);
    require(schedule::refinement_nominal_clean(after)&&schedule::review_route_motion(result)["yellowLineClear"]==true&&schedule::measure_touch_area_stability(*prepared.judgments,result,after)["belowThresholdCount"]==0,"Independent Source clocks clear both transitions under the original mirrored physical and TA gates");
    require(result["contacts"][1]==initial["contacts"][1]&&result["contacts"][2]==initial["contacts"][2],"Independent Source clocks preserve the healthy opposite controller and already captured Hold head exactly");
    bool used=false;for(const auto &a:result["trajectoryRefinement"]["audit"])if(a.value("status",std::string{})=="accepted")for(const auto &family:a.value("operatorFamilies",json::array()))used|=family.get<std::string>().find("interleaved-clock-relaxation")!=std::string::npos;
    require(used,"The composed proof actually uses the independent Arc/Hold clock family");
  }
  // Two simultaneous moving colors share the clock solver, including the
  // boundary return. Both physical orientations retain full native legality.
  auto dual_source=parse_aff("AudioOffset:0\n-\ntiming(0,600,4);arc(0,40,.1,.6,s,0,0,0,none,false);arc(40,80,.6,.1,s,0,0,0,none,false);arc(0,40,.9,.4,s,1,1,1,none,false);arc(40,80,.4,.9,s,1,1,1,none,false);");
  auto dual_plan=plan(contact("dual-left","L.index",{{0,{.1,1./8.5}},{40,{.6,1./8.5}},{80,{.1,1./8.5}}}));
  dual_plan["contacts"].push_back(contact("dual-right","R.index",{{0,{.9,y}},{40,{.4,y}},{80,{.9,y}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(dual_source):dual_source,false);
    auto initial=mirrored_case?reflected(dual_plan):dual_plan;
    require(schedule::check(*prepared.judgments,initial)["status"]=="valid","Dual zigzag fixture starts red legal");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    require(schedule::check(*prepared.judgments,result)["status"]=="valid","Dual clock relaxation never commits opposite-color or boundary failures");
    require(result["trajectoryRefinement"]["yellowLineClear"]==true,"Simultaneous dual-hand zigzag clocks clear yellow in both frames");
  }
  auto transit_source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(100,500,.2,.2,s,1,1,0,none,false);arc(0,500,.9,.9,s,1,1,1,none,false);");
  auto transit_plan=plan(contact("idle-entry","L.index",{{0,{1.4,y}},{80,{.2,y}},{500,{.2,y}}}));
  transit_plan["contacts"].push_back(contact("opposite-controller","R.index",{{0,{.9,y}},{500,{.9,y}}}));
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(transit_source):transit_source,false);
    auto initial=mirrored_case?reflected(transit_plan):transit_plan;
    require(schedule::check(*prepared.judgments,initial)["status"]=="valid","Hitless entry has an independently controlled opposite color");
    auto result=schedule::refine_trajectory(*prepared.judgments,initial,{{"strength","deep"}});
    require(schedule::check(*prepared.judgments,result)["status"]=="valid","Hitless transit refinement preserves opposite-color legality");
    require(result["trajectoryRefinement"]["appliedTransactions"].get<int>()>0,"Hitless transit fixture exercises a committed refinement");
  }

  // Four continuous duties admit the natural sky/index and ground/thumb
  // exchange without changing any Source obligation or judgment threshold.
  auto layered_source=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(0,1000,1);hold(0,1000,4);arc(0,1000,.2,.2,s,1,1,0,none,false);arc(0,1000,.8,.8,s,1,1,1,none,false);");
  for(bool mirrored_case:{false,true}){
    auto prepared=execution::prepare(mirrored_case?reflect(layered_source):layered_source,false);
    const auto &source=*prepared.judgments;auto necessity=schedule::finger_necessity(source);
    json initial={{"format","execution-plan/2"},{"contacts",json::array()}};
    for(const auto &o:source.objects){
      bool left=o.point[0]<.5;std::string finger=(left?"L.":"R.")+std::string(o.kind=="hold"?"index":"thumb");
      auto c=contact(o.id,finger,{{0,o.point},{1000,o.point}});c["sources"]={o.id};
      initial["contacts"].push_back(c);
    }
    initial["report"]=schedule::check(source,initial);
    auto candidates=schedule::local_layer_candidates(source,initial,necessity,0,1000);
    bool legal_exchange=false;
    for(auto &candidate:candidates){
      auto r=schedule::check(source,candidate);
      if(r["status"]=="valid"&&r["coverage"]==1.){
        for(const auto &c:candidate["contacts"])if((c["finger"]=="L.thumb"||c["finger"]=="R.thumb")&&c["path"][0]["point"][1]==0.)legal_exchange=true;
      }
    }
    require(legal_exchange,"Full replay retains a legal ground/thumb continuous role exchange in both orientations");
    require(!candidates.empty(),"Continuous overlap builds a bounded role portfolio");
    auto before_scope=initial,after_scope=candidates.front();
    before_scope["contacts"].push_back(contact("base-context","L.index",{{1500,{0,0}},{1508,{0,0}}}));
    after_scope["contacts"].push_back(contact("base-context","L.index",{{1500,{.1,0}},{1508,{.1,0}}}));
    require(schedule::local_roles_scoped(source,before_scope["contacts"],after_scope["contacts"],necessity),"Base ECO context does not freeze independently certified auxiliary duties");
    after_scope["contacts"].push_back(contact("unauthorized-extra","L.thumb",{{1500,{0,0}},{1508,{0,0}}}));
    require(!schedule::local_roles_scoped(source,before_scope["contacts"],after_scope["contacts"],necessity),"Auxiliary duties still cannot escape certified Source support");
    require(schedule::local_layer_candidates(source,initial,necessity,1100,1200).empty(),"Local role proposals do not reach outside the requested action window");
  }

}
