#include "arcaea/execution/work_budget.hpp"
#include <filesystem>
#include <fstream>
#include <cstdlib>
#include "arcaea/execution/eda/support_witness.hpp"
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
  std::size_t failures=0;
  auto require=[&](bool passed,const char *message){if(!passed){++failures;std::cerr<<"REFINE FAIL: "<<message<<'\n';}};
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
  auto object=normal.judgments->objects.front();
  object.kind="sky";object.point={.5,1.2};object.width=2;
  require(schedule::touch_area_stability(*normal.judgments,object,{.5+.9041*(1.9/8.5)*2,1.2},0,.1)>=.995,"Sky TA uses width-scaled horizontal axis");
  object.kind="tap";object.point={.5,0};
  require(schedule::touch_area_stability(*normal.judgments,object,{.5,-100},0,.1)==1,"Ground TA bottom is unbounded");
  object.kind="hold";
  require(schedule::touch_area_stability(*normal.judgments,object,{.5+.9045*.25,0},0,.1)<.995,"Ground Hold uses quarter-coordinate half width");
  object.kind="sky";object.width=1;object.point={.5,y};
  require(schedule::touch_area_stability(*normal.judgments,object,{.5,100},0,.1)==1,"Low-sky TA top is unbounded");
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


  // A real native hit at the exact disk edge cannot be admitted by merely
  // keeping nominal coverage or copying a producer's previous report.
  judgment::Source strict_source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.2,s,1,1,0,none,false);"));
  auto stable=plan(contact("strict-floor","L.index",{{0,{.2,y}},{1000,{.2,y}}}));
  auto edge=stable;for(auto &k:edge["contacts"][0]["path"])k["point"][0]=.2+.9045*(1.9/8.5);
  auto stable_report=schedule::check(strict_source,stable),edge_report=schedule::check(strict_source,edge);
  require(schedule::measure_touch_area_stability(strict_source,edge,edge_report).at("minimumStability").get<double>()<.995,"Native edge graze stays below the actual TA floor");
  require(!schedule::refinement_touch_area_admitted(strict_source,stable,stable_report,edge,edge_report),"A nominally covered edited native hit below the strict TA floor is rejected");
  // Every original physical fixture remains subject to the current transaction
  // contract. Search is bounded and may return an unresolved seed; no recipe
  // name or successful nominal repair is a substitute for final Signoff.
  auto path=std::filesystem::path(__FILE__).parent_path().parent_path()/"fixtures/eda_refinement.json";
  std::ifstream stream(path);if(!stream)throw std::runtime_error("Missing physical ECO fixtures");
  json fixtures;stream>>fixtures;require(fixtures.size()>=70,"Original physical ECO fixture coverage was lost");
  for(const auto &fixture:fixtures){
    schedule::WorkOperation operation;
    judgment::Source source(fixture.at("source"));schedule::MotionFrame frame(source);
    const auto &before=fixture.at("input");const auto &options=fixture.at("options");
    auto old=schedule::check(source,before);
    auto result=schedule::refine_trajectory(source,before,options);auto fresh=schedule::check(source,result);
    auto ensure=[&](bool passed,const char *message){if(!passed){std::cerr<<"ECO fixture "<<fixture.at("case")<<": ";require(false,message);}};
    std::set<std::string> old_hits,new_hits;
    for(const auto &h:old.at("judgmentHits"))old_hits.insert(h.at("judgment"));
    for(const auto &h:fresh.at("judgmentHits"))new_hits.insert(h.at("judgment"));
    ensure(std::includes(new_hits.begin(),new_hits.end(),old_hits.begin(),old_hits.end()),"ECO lost an actual native judgment");
    auto old_events=schedule::stable_rule_events(old),events=schedule::stable_rule_events(fresh);
    ensure(std::includes(old_events.begin(),old_events.end(),events.begin(),events.end()),"ECO introduced a game/TA/E007 rule violation");
    auto inputs=[](json rows){for(auto &r:rows){r.erase("contact");r.erase("finger");}return schedule::stable_event_rows(rows);};
    ensure(inputs(old.at("timelineAudit").at("physicalInputConsumptions"))==inputs(fresh.at("timelineAudit").at("physicalInputConsumptions")),"ECO changed native input duties or multiplicity");
    if(before.at("contacts")!=result.at("contacts")){
      ensure(schedule::refinement_touch_area_admitted(source,before,old,result,fresh),"ECO violated native per-hit TA admission");
      auto old_motion=schedule::review_route_motion(before),motion=schedule::review_route_motion(result);
      ensure(motion.at("invalidRouteConditions").get<int>()<=old_motion.at("invalidRouteConditions").get<int>()&&motion.at("yellowRegionCount").get<int>()<=old_motion.at("yellowRegionCount").get<int>(),"ECO introduced a physical motion regression");
      auto grants=schedule::finger_necessity(source);auto original=before;original["report"]=old;
      auto checked=result;checked["report"]=fresh;
      if(schedule::finger_policy(source,original,grants).value("fingerScopeSupported",false))ensure(schedule::finger_policy(source,checked,grants).value("fingerScopeSupported",false),"ECO expanded Finger permission or quota");
    }
    const auto &audit=result.at("trajectoryRefinement");
    ensure(!audit.at("signoffIssued").get<bool>()&&!audit.at("absoluteRobustnessClaim").get<bool>(),"A local proposal issued final Signoff");
    ensure(audit.at("ecoRoundsTriggered").get<int>()<=8,"Cumulative topology budget exceeded");
    if(options.value("ecoRoundsUsed",0)==8)ensure(audit.at("appliedEcoMoves").empty(),"An exhausted topology budget was reset");
    if(options.value("maximumReplayChecks",1)==0)ensure(before.at("contacts")==result.at("contacts"),"An interrupted proposal changed the checkpoint");
    if(audit.at("completed").get<bool>())ensure(schedule::refinement_nominal_clean(fresh)&&schedule::measure_touch_area_stability(source,result,fresh).at("belowThresholdCount")==0&&schedule::review_route_motion(result).at("yellowLineClear").get<bool>(),"Completed ECO retained an unresolved native defect");
  }

  if(failures)throw std::runtime_error("Physical refinement assertions failed: "+std::to_string(failures));
}
