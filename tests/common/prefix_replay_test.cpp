#include <fstream>
#include <cstdlib>
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/prefix_replay.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/repair_windows.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/arc_clock_phases.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include <stdexcept>

namespace arcaea::schedule {
json search(const judgment::Source &,const json &,int,const Necessity &,json *,double *);
}

void prefix_replay_regressions(){
  using namespace arcaea;
  schedule::WorkOperation independent_operation;
  auto require=[](bool value,const char *message){if(!value)throw std::runtime_error(message);};
  // The user's E007 rule follows actual dye release, including its end.
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto x=[&](double v){return mirrored?1-v:v;};
    auto own=[&](int side){return (side^int(mirrored))?"R.index":"L.index";};
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,190,4);(0,1);arc(0,157,.5,.5,s,1,1,1,none,false);arc(158,315,.5,.5,s,1,1,0,none,false);arc(158,316,.5,.5,s,1,1,1,none,false);hold(316,474,4);arc(316,474,.5,.5,s,1,1,0,none,false);");
    if(mirrored)for(auto &e:parsed["events"]){if(e["kind"]=="hold"||e["kind"]=="tap")e["lane"]=5-e["lane"].get<double>();
      if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}}
    auto chart=execution::prepare(parsed,false);const auto &s=*chart.judgments;
    auto knot=[&](double t,double px,double py){return json{{"timeMs",t},{"point",{x(px),py}}};};
    json contacts=json::array({
      json{{"id","credited-gray-prefix"},{"finger",own(1)},{"startMs",0.},{"endMs",316.},{"pressSource",nullptr},{"sources",json::array()},
        {"path",{knot(0,-.04470588235294118,.27058823529411763),knot(8,-.04470588235294118,.27058823529411763),knot(82.5,.5,5.5/8.5),knot(316,.5,5.5/8.5)}}},
      json{{"id","gray-to-blue-tail"},{"finger",own(1)},{"startMs",316.},{"endMs",474.},{"pressSource",nullptr},{"sources",json::array()},
        {"path",{knot(316,.5,5.5/8.5),knot(474,.5,5.5/8.5)}}},
      json{{"id","outer-hold"},{"finger",own(0)},{"startMs",336.05263157894734},{"endMs",337.05263157894734},{"pressSource",nullptr},{"sources",json::array()},
        {"path",{knot(336.05263157894734,1.25,0),knot(337.05263157894734,1.25,0)}}}
    });
    for(const auto &o:s.objects){int i=o.kind=="hold"?2:o.kind=="arc"&&o.time==316?1:0;contacts[i]["sources"].push_back(o.id);if(o.kind=="tap")contacts[0]["pressSource"]=o.id;}
    json before={{"format","execution-plan/2"},{"contacts",contacts}};before["report"]=schedule::check(s,before);
    require(before["report"]["coverage"]==1.&&before["report"]["issues"].size()==1&&before["report"]["issues"][0]["rule"]=="E007","A gray head is scored before its foreign controller reacquires the separated colored tail");
    schedule::RedRepairPhase red(before.at("report"));json audit;auto after=schedule::plan_joint_conflict_windows(s,before,audit,true);
    require(after&&after->at("report").at("issues").empty()&&after->at("report").at("coverage")==1.,"A shared-budget role exchange clears the restored color and preserves all actual credits");
    require(audit["acceptedByAction"].value("gray-continuation-role-exchange",0)==1,"The solver constructs the complete gray-prefix release and paired Arc/Hold exchange");
    require(after->at("report").at("timelineAudit").at("physicalInputConsumptions")==before["report"]["timelineAudit"]["physicalInputConsumptions"],"The paired duty exchange preserves the exact real input records");
    require(after->at("contacts")[0]["endMs"]<316&&after->at("contacts")[1]["finger"]==own(0)&&after->at("contacts")[2]["finger"]==own(1),"The real idle gray tail supplies transfer time without deleting its preceding input or future Hold activation");
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(200,400,.5,.5,s,0,0,0,none,false);arc(200,400,.5,.5,s,0,0,1,none,false);"),false);
    const auto &s=*chart.judgments;json sources=json::array();for(const auto &o:s.objects)sources.push_back(o.id);
    json shared={{"format","execution-plan/2"},{"contacts",json::array({json{{"id","one-gray-controller"},{"finger",mirrored?"R.index":"L.index"},
      {"startMs",180.},{"endMs",420.},{"pressSource",nullptr},{"sources",sources},
      {"path",json::array({json{{"timeMs",180.},{"point",{.5,1./8.5}}},json{{"timeMs",420.},{"point",{.5,1./8.5}}}})}}})}};
    auto r=schedule::check(s,shared);
    for(const auto &h:r.at("judgmentHits"))require(h.value("nativeColorReleased",false),"Every gray Arc hit carries the true native replay release decision");
    require(r.at("coverage")==1.&&std::none_of(r.at("issues").begin(),r.at("issues").end(),[](const json &e){return e.at("rule")=="E007";}),"One actual controller may consume both colored Sources while native dye is released");
    auto x=[&](double v){return mirrored?1-v:v;};
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);arc(200,600,"+std::to_string(x(.3))+","+std::to_string(x(.3))+",s,0,0,"+std::to_string(int(mirrored))+",none,false);";
    text+="arc(200,400,"+std::to_string(x(.3))+","+std::to_string(x(.3))+",s,0,0,"+std::to_string(1^int(mirrored))+",none,false);";
    text+="arc(400,600,"+std::to_string(x(.3))+","+std::to_string(x(.8))+",s,0,0,"+std::to_string(1^int(mirrored))+",none,false);";
    auto split=execution::prepare(parse_aff(text),false);const auto &ss=*split.judgments;json contacts=json::array();
    for(int color:{0,1}){json ids=json::array();for(const auto &o:ss.objects)if(int(o.arc.color)==(color^int(mirrored)))ids.push_back(o.id);
      json path=json::array();for(double t:{180.,200.,400.,600.,620.})path.push_back({{"timeMs",t},{"point",{x(color?.3+.5*std::clamp((t-400)/200,0.,1.):.3),1./8.5}}});
      contacts.push_back({{"id",color?"moving-controller":"stationary-controller"},{"finger",(color^int(mirrored))?"L.index":"R.index"},
        {"startMs",180.},{"endMs",620.},{"pressSource",nullptr},{"sources",ids},{"path",path}});
    }
    auto separated=schedule::check(ss,{{"format","execution-plan/2"},{"contacts",contacts}});bool restored=false;
    for(const auto &e:separated.at("issues"))if(e.at("rule")=="E007"){
      require(e.at("startMs").get<double>()>=400,"A shared head cannot be reclassified as wrong hand before the Sources separate");restored=true;
    }
    require(restored,"Leaving dye release restores the original fixed-hand restriction on the same continuing controllers");
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto x=[&](double v){return mirrored?1-v:v;};
    auto own=[&](int side){return (side^int(mirrored))?"R.index":"L.index";};
    auto lane=[&](int v){return std::to_string(mirrored?5-v:v);};
    const auto red=std::to_string(int(mirrored)),blue=std::to_string(1^int(mirrored));
    std::string text="AudioOffset:0\n-\ntiming(0,185,4);arc(595,757,.5,.5,s,1,1,"+red+",none,false);(595,"+lane(4)+");(838,"+lane(1)+");";
    text+="arc(838,919,"+std::to_string(x(0))+","+std::to_string(x(.75))+",s,1,0,"+blue+",none,false);";
    text+="arc(919,1000,"+std::to_string(x(.75))+","+std::to_string(x(.75))+",s,0,0,"+blue+",none,false);(1081,"+lane(2)+");(1081,"+lane(3)+");";
    auto chart=execution::prepare(parse_aff(text),false);const auto &s=*chart.judgments;
    json contacts=json::array();auto add=[&](const char *id,int side,double a,double b,json sources,json press,json path){contacts.push_back({{"id",id},{"finger",own(side)},{"startMs",a},{"endMs",b},{"sources",sources},{"pressSource",press},{"path",path}});};
    auto knot=[&](double t,double px,double py){return json{{"timeMs",t},{"point",{x(px),py}}};};
    const judgment::Object *previous=nullptr,*tap=nullptr,*head=nullptr,*tail=nullptr;
    for(const auto &o:s.objects){if(o.kind=="arc"&&o.time==595)previous=&o;if(o.kind=="tap"&&o.time==838)tap=&o;if(o.kind=="arc"&&o.time==838)head=&o;if(o.kind=="arc"&&o.time==919)tail=&o;}
    require(previous&&tap&&head&&tail,"The shared-press fixture contains its real Source duties");
    add("previous-arc",0,595,757,{previous->id},nullptr,{knot(595,.5,5.5/8.5),knot(757,.5,5.5/8.5)});
    for(const auto &o:s.objects)if(o.kind=="tap"&&o.time!=838){int side=o.time==595?1:s.target(o,o.time)[0]==x(.25)?0:1;auto q=s.target(o,o.time);
      add(o.time==595?"previous-tap":side?"next-right":"next-left",side,o.time,o.time+8,{o.id},o.id,json::array({json{{"timeMs",o.time},{"point",q}},json{{"timeMs",o.time+8},{"point",q}}}));}
    add("shared-press",1,838,1000,{head->id,tail->id,tap->id},tap->id,{knot(838,-.04470588235294118,.27058823529411763),knot(846,-.04470588235294118,.27058823529411763),knot(858,.10545617333691468,.29873757722266986),knot(878,.35572626615334113,.3456531471035903),knot(919,.75,1./8.5),knot(1000,.75,1./8.5)});
    json input={{"format","execution-plan/2"},{"contacts",contacts}};input["report"]=schedule::check(s,input);
    require(schedule::refinement_nominal_clean(input.at("report"))&&!schedule::review_route_motion(input).at("yellowLineClear").get<bool>(),"The shared real press has complete coverage and a measured yellow excursion");
    json audit=json::array();auto result=schedule::replan_window(s,schedule::replan_contacts(input),input,input.at("report"),{650,1050,250,false},schedule::ReplanReason::Motion,audit);
    require(result.has_value()&&audit.back().contains("sharedPressScreens")&&schedule::review_route_motion(result->plan).at("yellowLineClear").get<bool>(),"A rejected center trajectory cannot deduplicate its distinct Source-box-smoothed shared-press handoff");
    require(schedule::measure_touch_area_stability(s,result->plan,result->report).at("minimumStability").get<double>()>=.995,"The shared-press handoff retains spatial and clock margin");
    json windows=json::array();for(const auto &c:result->plan.at("contacts"))windows.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",c.at("startMs")},{"endMs",c.at("endMs")}});
    for(auto offset:schedule::coherent_offsets()){
      auto probe=schedule::coherent_local_perturb(result->plan,windows,offset);
      schedule::OuterNominalReplay nominal_only;
      require(schedule::refinement_nominal_clean(schedule::check(s,probe)),"The real shared-press handoff survives all coherent shifts in both orientations");
    }
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto chart=execution::prepare(parse_aff(std::string("AudioOffset:0\n-\ntiming(0,552,4);arc(200,227,")+
      (mirrored?".75,1.5":".25,-.5")+",s,0,0,"+(mirrored?"1":"0")+",none,false);"),false);
    const auto &source=*chart.judgments;const auto &arc=source.objects.front();
    json input={{"format","execution-plan/2"},{"contacts",json::array({json{{"id","late-short-arc"},{"finger",mirrored?"R.index":"L.index"},
      {"startMs",220.},{"endMs",227.},{"pressSource",nullptr},{"sources",json::array({arc.id})},
      {"path",json::array({json{{"timeMs",220.},{"point",source.target(arc,220)}},json{{"timeMs",227.},{"point",source.target(arc,227)}}})}}})}};
    input["report"]=schedule::check(source,input);
    require(arc.ticks.size()==1&&schedule::refinement_nominal_clean(input.at("report")),"The late short Arc is a complete real input before repair");
    require(!schedule::review_route_motion(input).at("yellowLineClear").get<bool>(),"The seven-ms tail sweep has actual excessive motion");
    json audit=json::array();auto result=schedule::replan_window(source,schedule::replan_contacts(input),input,input.at("report"),{200,227,120,false},schedule::ReplanReason::Motion,audit);
    require(result.has_value()&&audit.back().value("shortArcHeadHold",false),"A late one-tick Arc can acquire early and retain both clock shoulders");
    require(schedule::refinement_nominal_clean(result->report)&&schedule::review_route_motion(result->plan).at("yellowLineClear").get<bool>(),"A real stationary short Arc controller preserves all hits and clears motion");
    require(schedule::measure_touch_area_stability(source,result->plan,result->report).at("minimumStability").get<double>()>=.995,"The retained short contact has full spatial and temporal margin");
    for(auto offset:schedule::coherent_offsets()){
      auto probe=schedule::coherent_local_perturb(result->plan,schedule::changed_motion_windows(input,result->plan),offset);
      schedule::OuterNominalReplay nominal_only;
      require(schedule::refinement_nominal_clean(schedule::check(source,probe)),"Both clock shifts and all spatial shifts retain the short Arc judgment");
    }
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto chart=execution::prepare(parse_aff(std::string("AudioOffset:0\n-\ntiming(0,170,4);arc(200,288,")+
      (mirrored?"1,0":"0,1")+",s,1,0,"+(mirrored?"1":"0")+",none,false);"),false);
    const auto &source=*chart.judgments;const auto &arc=source.objects.front();
    json path=json::array();for(double t=200;t<288;t+=4)path.push_back({{"timeMs",t},{"point",source.target(arc,t)}});
    path.push_back({{"timeMs",288.},{"point",source.target(arc,288)}});
    json input={{"format","execution-plan/2"},{"contacts",json::array({json{{"id","short-arc"},{"finger",mirrored?"R.index":"L.index"},
      {"startMs",200.},{"endMs",288.},{"pressSource",nullptr},{"sources",json::array({arc.id})},{"path",path}}})}};
    input["report"]=schedule::check(source,input);
    require(arc.ticks.size()==1&&schedule::refinement_nominal_clean(input.at("report")),("Short Arc fixture is a complete real input before motion refinement: "+input.at("report").at("issues").dump()).c_str());
    require(!schedule::review_route_motion(input).at("yellowLineClear").get<bool>(),"Following the entire unscored short Arc tail triggers the motion ruler");
    json audit=json::array();auto result=schedule::replan_window(source,schedule::replan_contacts(input),input,input.at("report"),{200,288,120,false},schedule::ReplanReason::Motion,audit);
    require(result.has_value()&&audit.back().value("shortArcHeadRelease",false),"A standalone Arc can receive a real early release even without discrete/Hold reassignment tasks");
    require(schedule::refinement_nominal_clean(result->report)&&schedule::review_route_motion(result->plan).at("yellowLineClear").get<bool>(),"Head release preserves the full judgment ledger and clears the actual route motion");
    require(schedule::measure_touch_area_stability(source,result->plan,result->report).at("minimumStability").get<double>()>=.995,"The shortened real Arc contact retains the required touch-area margin");
    const auto windows=schedule::changed_motion_windows(input,result->plan);
    for(auto offset:schedule::coherent_offsets()){
      auto probe=schedule::coherent_local_perturb(result->plan,windows,offset);
      schedule::OuterNominalReplay nominal_only;
      auto replay=schedule::check(source,probe);
      require(schedule::refinement_nominal_clean(replay),("Short Arc release coherent replay "+json(offset).dump()+": "+replay.at("issues").dump()).c_str());
    }
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto x=[&](double q){return mirrored?1-q:q;};
    auto color=[&](int side){return side^int(mirrored);};
    std::string text="AudioOffset:0\n-\ntiming(0,200,4);";
    auto arc=[&](double a,double b,double p,double q,int side,double y,const char *curve){text+="arc("+std::to_string(a)+","+std::to_string(b)+","+std::to_string(x(p))+","+std::to_string(x(q))+","+curve+","+std::to_string(y)+","+std::to_string(y)+","+std::to_string(color(side))+",none,false);";};
    arc(0,500,.1,.48,0,.1,"s");arc(0,500,.9,.52,1,.1,"s");
    for(int n=0;n<10;++n)for(int side:{0,1}){
      double head=side?.52:.48,outer=side?1.38:-.38;
      arc(500+50*n,550+50*n,n%2?outer:head,n==9?.5:n%2?head:outer,side,.1,"s");
    }
    arc(1000,1225,.42,0,0,1,"so");arc(1000,1225,.58,1,1,1,"so");
    text+=mirrored?"(3000,4);":"(3000,1);";
    auto chart=execution::prepare(parse_aff(text),false);const auto &s=*chart.judgments;
    json contacts=json::array();
    for(int side:{0,1}){
      const judgment::Object *next=nullptr;for(const auto &o:s.objects)if(o.kind=="arc"&&int(o.arc.color)==color(side)&&o.time==1000)next=&o;
      require(next,"The paired tail fixture has its real incoming Arc");
      double end=side?1000:974;std::set<double> times{0,end};for(double t=0;t<end;t+=4)times.insert(t);
      json sources=json::array();for(const auto &o:s.objects)if(o.kind=="arc"&&int(o.arc.color)==color(side)&&o.time<1000){sources.push_back(o.id);if(o.time<=end)times.insert(o.time);if(o.end<=end)times.insert(o.end);}
      json path=json::array();for(double t:times){const judgment::Object *active=nullptr;for(const auto &o:s.objects)if(o.kind=="arc"&&int(o.arc.color)==color(side)&&o.time<1000&&o.time<=t&&(!active||o.time>active->time))active=&o;require(active,"Every original tail knot has an authored Source");path.push_back({{"timeMs",t},{"point",s.target(*active,t)}});}
      if(side){end=1061.5;sources.push_back(next->id);auto q=s.target(*next,1037.5);path.push_back({{"timeMs",1037.5},{"point",q}});path.push_back({{"timeMs",end},{"point",q}});}
      else{json prefix=json::array();judgment::Point q{};for(const auto &k:path)if(k.at("timeMs").get<double>()<=960){prefix.push_back(k);q=k.at("point").get<judgment::Point>();}prefix.push_back({{"timeMs",end},{"point",q}});path=std::move(prefix);}
      const std::string own=color(side)?"R.index":"L.index";
      contacts.push_back({{"id",side?"long-right":"short-left"},{"finger",own},{"startMs",0.},{"endMs",end},{"pressSource",nullptr},{"sources",sources},{"path",path}});
      if(!side){auto q=s.target(*next,1021);contacts.push_back({{"id","incoming-left"},{"finger",own},{"startMs",1021.},{"endMs",1061.5},{"pressSource",nullptr},{"sources",json::array({next->id})},{"path",json::array({json{{"timeMs",1021.},{"point",q}},json{{"timeMs",1061.5},{"point",q}}})}});}
    }
    const auto later_down=std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="tap";});
    require(later_down!=s.objects.end(),"The Motion ECO fixture has a real suffix input");
    const json frozen_suffix={{"id","suffix-down"},{"finger",mirrored?"R.index":"L.index"},
      {"startMs",3000.},{"endMs",3008.},{"pressSource",later_down->id},{"sources",{later_down->id}},
      {"path",json::array({json{{"timeMs",3000.},{"point",later_down->point}},
        json{{"timeMs",3008.},{"point",later_down->point}}})}};
    contacts.push_back(frozen_suffix);
    json input={{"format","execution-plan/2"},{"contacts",contacts}};input["report"]=schedule::check(s,input);
    require(schedule::refinement_nominal_clean(input.at("report")),("The coupled tail fixture is red legal: "+input.at("report").at("issues").dump()).c_str());
    const auto initial_motion=schedule::review_route_motion(input);
    require(!initial_motion.at("yellowLineClear").get<bool>(),"The authored zigzag and premature incoming down have measurable yellow motion");
    schedule::NominalAcceptanceScope nominal_acceptance;
    auto refined=schedule::refine_trajectory(s,input,{{"strength","deep"},{"maximumReplayChecks",512}});auto report=schedule::check(s,refined);
    const auto &refinement=refined.at("trajectoryRefinement");
    require(refinement.at("appliedTransactions").get<int>()>0,"The coupled tail needs an independently committed Motion ECO edit");
    require(refinement.at("yellowLineClear").get<bool>()&&schedule::review_route_motion(refined).at("yellowLineClear").get<bool>(),"Motion ECO clears the actual route motion with the current yellow-line ruler");
    auto score_ids=[](const json &r){std::set<std::string> ids;for(const auto &row:r.at("judgmentHits"))ids.insert(row.at("judgment"));return ids;};
    const auto &before=input.at("report");
    require(schedule::refinement_nominal_clean(report)&&score_ids(report)==score_ids(before),"The coupled edit preserves actual judgment coverage");
    require(report.at("timelineAudit").at("physicalInputConsumptions")==before.at("timelineAudit").at("physicalInputConsumptions"),"Motion ECO preserves actual discrete input records");
    const auto &after=refined.at("contacts");
    require(std::find(after.begin(),after.end(),frozen_suffix)!=after.end(),
      "Motion ECO preserves the exact downstream Down outside the writable action domains");
    for(const auto &c:refined.at("contacts"))require(c.at("finger")=="L.index"||c.at("finger")=="R.index","Motion ECO uses only the base indices on this fixture");
    if(const char *directory=std::getenv("EDA_DEBUG_DIR")){
      const auto stem=std::string(directory)+"/coupled-tail-"+(mirrored?"mirror":"original");
      std::ofstream(stem+".aff")<<text;std::ofstream(stem+"-input.json")<<input.dump();std::ofstream(stem+"-refined.json")<<refined.dump();
    }
    require(schedule::eda::signoff(s,refined).at("passed").get<bool>(),"The coupled tail passes independent original/mirror native replay and the unchanged motion ruler");
  }
  std::vector<std::vector<double>> phase_clocks;
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    const std::string color=mirrored?"1":"0",left=mirrored?"1":"0",right=mirrored?"0":"1";
    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,100,"+left+","+right+",s,1,1,"+color+",none,false);arc(100,200,"+right+","+left+",s,1,1,"+color+",none,false);"),false);
    const auto &s=*prepared.judgments;
    const auto &first=s.objects[0],&second=s.objects[1];
    std::vector<schedule::ArcClockDuty> duties{{s.ticks[first.ticks.front()].id,first.id,{{0,100}},0,false},{s.ticks[second.ticks.front()].id,second.id,{{100,200}},100,false}};
    auto patterns=schedule::independent_arc_clock_patterns(s,duties,20);
    require(!patterns.empty()&&patterns.size()<=4,"Independent Arc clocks have a finite candidate set");
    std::vector<double> selected;bool slower=false;
    for(const auto &pattern:patterns){
      double a=pattern.at(duties[0].judgment),b=pattern.at(duties[1].judgment);
      require(a>=0&&a<=100&&b>=100&&b<=200,"Every independently selected clock belongs to its actual Source window");
      selected.push_back(a);selected.push_back(b);
      auto p=s.target(first,a),q=s.target(second,b);
      if(b>a&&std::hypot(q[0]-p[0],q[1]-p[1])*1000/(b-a)<5){
        json c={{"id","phase-controller"},{"finger",mirrored?"R.index":"L.index"},{"startMs",a},{"endMs",b+8},{"pressSource",nullptr},{"sources",json::array({first.id,second.id})},{"path",json::array({json{{"timeMs",a},{"point",p}},json{{"timeMs",b},{"point",q}},json{{"timeMs",b+8},{"point",q}}})}};
        auto checked=schedule::check(s,{{"format","execution-plan/2"},{"contacts",json::array({c})}});
        slower|=checked.at("status")=="valid"&&checked.at("coverage")==1;
      }
    }
    require(slower,"Independent clocks produce a complete real replay with lower transition speed than common early phases");
    duties[0].preserveEntry=true;
    for(const auto &pattern:schedule::independent_arc_clock_patterns(s,duties,20))require(pattern.at(duties[0].judgment)==0,"A frozen real entry clock cannot be moved by independent Arc phasing");
    phase_clocks.push_back(std::move(selected));
  }
  require(phase_clocks[0]==phase_clocks[1],"Arc clock proposals commute with Source reflection");
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto x=[&](double value){return mirrored?1-value:value;};
    std::string text="AudioOffset:0\n-\ntiming(0,150,4);arc(200,300,"+std::to_string(x(.75))+","+std::to_string(x(.75))+",s,.5,.5,"+std::to_string(mirrored?1:0)+",none,false);";
    text+="arc(300,300,"+std::to_string(x(1))+","+std::to_string(x(1))+",s,1,1,3,none,true)[arctap(300)];";
    text+="arc(500,600,"+std::to_string(x(.75))+","+std::to_string(x(.75))+",s,.5,.5,"+std::to_string(mirrored?1:0)+",none,false);";
    auto chart=execution::prepare(parse_aff(text),false);const auto &s=*chart.judgments;
    const judgment::Object *first=nullptr,*sky=nullptr,*next=nullptr;
    for(const auto &o:s.objects){if(o.kind=="sky")sky=&o;else if(o.kind=="arc"&&o.time==200)first=&o;else if(o.kind=="arc"&&o.time==500)next=&o;}
    require(first&&sky&&next,"Causal press fixture has all three actual Sources");
    auto contact=[&](std::string id,double a,double b,judgment::Point point,const judgment::Object &source,bool press){return json{{"id",id},{"finger",mirrored?"R.index":"L.index"},{"startMs",a},{"endMs",b},{"pressSource",press?json(source.id):json(nullptr)},{"sources",json::array({source.id})},{"path",json::array({json{{"timeMs",a},{"point",point}},json{{"timeMs",b},{"point",point}}})}};};
    json before={{"format","execution-plan/2"},{"contacts",json::array({contact("first",200,240,first->point,*first,false),contact("sky",300,308,{x(.8211764705882353),.411764705882353},*sky,true),contact("next",500,600,next->point,*next,false)})}};
    before["report"]=schedule::check(s,before);
    require(before.at("report").at("issues").size()==1&&before.at("report").at("issues")[0].at("rule")=="E006","A valid-hand sky margin placement can restart cooldown after a group endpoint");
    schedule::RedRepairPhase repair_phase(before.at("report"));json audit;
    auto after=schedule::plan_joint_conflict_windows(s,before,audit);
    require(after.has_value()&&after->at("report").at("status")=="valid"&&after->at("report").at("coverage")==1,"Re-centering the actual sky input removes accidental color acquisition in both orientations");
    require(audit.at("acceptedByAction").value("causal-press-center",0)>0,"Causal discrete placement uses the dedicated bounded proposal");
    require(after->at("contacts")[1].at("startMs")==300&&after->at("contacts")[1].at("endMs")==308,"Causal placement preserves the real input clock and dwell");
    require(schedule::continuous_red_repair_admitted(s,before,*after),"Causal re-centering passes actual transition motion admission");
    auto fresh=schedule::solve(s,{{"nativeDraftOnly",true},{"beamWidth",12}});
    require(fresh.at("report").at("status")=="valid"&&fresh.at("report").at("coverage")==1,"Fresh construction avoids the endpoint cooldown before auxiliary ledgers are frozen");
  }
  for(bool mirrored:{false,true}){
    schedule::WorkOperation operation;
    auto x=[&](double value){return mirrored?1-value:value;};
    auto color=[&](int value){return mirrored?1-value:value;};
    auto name=[&](int hand,const char *digit){return std::string((hand^int(mirrored))?"R.":"L.")+digit;};
    std::string text="AudioOffset:0\n-\ntiming(0,200,4);";
    auto arc=[&](int a,int b,double left,double right,double y0,double y1,int c,bool press){
      text+="arc("+std::to_string(a)+","+std::to_string(b)+","+std::to_string(x(left))+","+std::to_string(x(right))+",soso,"+std::to_string(y0)+","+std::to_string(y1)+","+std::to_string(color(c))+",none,false)";
      if(press)text+="[arctap("+std::to_string(a)+")]";text+=";";
    };
    arc(0,200,0,0,1,1,0,false);arc(0,200,1,1,1,1,1,false);
    arc(700,1000,0,.5,1,0,0,false);arc(700,1000,1,.5,1,0,1,false);
    text+="arc(1000,1000,.5,.5,s,1,1,3,none,true)[arctap(1000)];";
    arc(1500,2200,0,0,1,1,0,false);arc(1500,2200,1,1,1,1,1,false);
    text+="hold(1500,2200,"+std::to_string(mirrored?4:1)+");hold(1500,2200,"+std::to_string(mirrored?1:4)+");";
    auto chart=execution::prepare(parse_aff(text));const auto &s=*chart.judgments;
    auto object=[&](const char *kind,double time,double px)->const judgment::Object&{
      auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.kind==kind&&o.time==time&&std::abs(o.point[0]-x(px))<1e-7;});
      if(it==s.objects.end())throw std::runtime_error("Terminal down fixture object missing");return *it;
    };
    json contacts=json::array();
    for(int hand:{0,1}){
      const auto &head=object("arc",0,hand),&tail=object("arc",700,hand),&future=object("arc",1500,hand),&hold=object("hold",1500,hand?1.25:-.25);
      json path=json::array({json{{"timeMs",0.},{"point",s.target(head,0)}},json{{"timeMs",200.},{"point",s.target(head,200)}}});
      double tail_credit=700;for(auto ti:tail.ticks)tail_credit=std::max(tail_credit,s.ticks[ti].time);
      const double followed=std::min(900.,tail_credit+40);
      for(double t=700;t<=followed;t+=5)path.push_back({{"timeMs",t},{"point",s.target(tail,t)}});
      // The unused tail has already left both colored boxes, but the old
      // contact stays down until the later sky clock and blocks its new down.
      const judgment::Point gray{x(.5),1.};
      path.push_back({{"timeMs",950.},{"point",gray}});path.push_back({{"timeMs",1000.},{"point",gray}});
      contacts.push_back({{"id",name(hand,"index-old")},{"finger",name(hand,"index")},{"startMs",0.},{"endMs",1000.},{"pressSource",nullptr},{"sources",json::array({head.id,tail.id})},{"path",path}});
      double last=1500;for(auto ti:future.ticks)last=std::max(last,s.ticks[ti].time);double end=std::min(2199.,last+40.);
      contacts.push_back({{"id",name(hand,"thumb-future")},{"finger",name(hand,"thumb")},{"startMs",1500.},{"endMs",end},{"pressSource",nullptr},{"sources",json::array({future.id})},{"path",json::array({json{{"timeMs",1500.},{"point",future.point}},json{{"timeMs",end},{"point",future.point}}})}});
      contacts.push_back({{"id",name(hand,"index-hold")},{"finger",name(hand,"index")},{"startMs",1500.},{"endMs",2200.},{"pressSource",nullptr},{"sources",json::array({hold.id})},{"path",json::array({json{{"timeMs",1500.},{"point",hold.point}},json{{"timeMs",2200.},{"point",hold.point}}})}});
    }
    json before={{"format","execution-plan/2"},{"contacts",contacts}};before["report"]=schedule::check(s,before);
    require(before.at("report").at("issues").size()==1&&before.at("report").at("issues")[0].at("rule")=="E001","Terminal down fixture has exactly the missing sky input");
    int protected_thumbs=0;
    for(const auto &e:before.at("report").at("timelineAudit").at("dye"))if(e.at("kind")=="protected-up"&&e.value("contact",std::string{}).find("thumb-future")!=std::string::npos)++protected_thumbs;
    require(protected_thumbs==2,"Terminal fixture carries both real protection tokens into later thumb releases");
    auto boundary=schedule::freeze_extra_boundary(s,before);
    if(!boundary.supported)throw std::runtime_error("Future terminal fixture scope: "+boundary.policy.dump());
    require(boundary.supported&&boundary.hasExtras,"Future Arc thumbs retain source-supported admission");
    schedule::RedRepairPhase repair_phase(before.at("report"));
    json audit;auto after=schedule::plan_joint_conflict_windows(s,before,audit);
    require(after.has_value()&&after->at("report").at("status")=="valid"&&after->at("report").at("coverage")==1,"Post-score fresh down clears the missed terminal sky");
    require(audit.at("acceptedByAction").value("post-score-required-down",0)>0,"Terminal recovery is reached by the new actual-clock proposal family");
    require(schedule::preserves_extra_boundary(s,boundary,*after,after->at("report"),false),"Earlier up cannot consume protection needed by unchanged future thumbs");
    require(schedule::continuous_red_repair_admitted(s,before,*after),"Terminal down retains the existing transition-motion admission");
    bool actual=false;const auto &target=object("sky",1000,.5);
    for(const auto &input:after->at("report").at("timelineAudit").at("physicalInputConsumptions"))if(input.at("source")==target.id&&input.at("timeMs")==1000.)actual=true;
    require(actual,"Terminal proposal presses at the Source clock rather than the early judgment-window edge");
  }
  {
    auto episode=[](const char *id,double a,double b){return json{{"id",id},{"finger","L.index"},{"startMs",a},{"endMs",b},{"path",{{{"timeMs",a},{"point",{0.,0.}}},{{"timeMs",b},{"point",{0.,0.}}}}}};};
    json p={{"contacts",{episode("control",0,900),episode("next",1200,1208),episode("outside",3000,3008)}}};
    json seeds={{{"finger","L.index"},{"startMs",400.},{"endMs",800.},{"contacts",{"control"}}}};
    auto windows=schedule::heuristic_repair_windows(p,seeds,json::object());
    require(windows[0]["startMs"]==0&&windows[0]["endMs"]==1200,"Natural repair includes the outgoing air transfer and anchors at the next down");
    auto limited=schedule::heuristic_repair_windows(p,seeds,{{"maximumPathKnots",1}});
    require(limited[0]["selection"]=="bounded-seed-transfer-closure","Dense or continuous components fall back by work estimate");
    require(limited[0]["endMs"].get<double>()<3000,"Heuristic closure does not swallow an unrelated later action");
    json long_plan={{"contacts",{episode("long-control",0,10000),episode("later",12000,12008)}}};
    json local_seed={{{"finger","L.index"},{"startMs",5000.},{"endMs",5050.},{"contacts",{"long-control"}}}};
    auto bounded=schedule::heuristic_repair_windows(long_plan,local_seed,{{"maximumSpanMs",2000.}});
    require(bounded[0]["selection"]=="bounded-seed-transfer-closure"&&bounded[0]["startMs"]==4525.&&bounded[0]["endMs"]==5525.,"A sparse long controller uses the local defect support instead of optimizing unrelated crossings in its entire busy block");
    auto expanded=schedule::heuristic_repair_windows(long_plan,local_seed,{{"maximumSpanMs",15000.}});
    require(expanded[0]["selection"]=="idle-boundary-dependency-closure"&&expanded[0]["endMs"]==12000.,"The configured chart-time span still permits a complete idle-boundary closure");
  }
  {
    schedule::WorkLimits limits;limits.replayChecks=100;
    schedule::WorkOperation operation(limits);
    {schedule::WorkSlice first(.35);schedule::work_usage.replayChecks=35;
      require(schedule::optional_work_exhausted(),"The first phase stops at its work share");}
    require(!schedule::optional_work_exhausted(),"Later phases retain their reserved work");
    {schedule::WorkSlice next(.40);schedule::work_usage.replayChecks=75;
      require(schedule::optional_work_exhausted(),"The second phase has a separate bounded share");}
    require(!schedule::optional_work_exhausted(),"Finalization retains the unspent operation allowance");
  }
  {
    schedule::WorkLimits limits;limits.replayChecks=2;limits.stageReplayChecks=1;
    schedule::WorkOperation operation(limits);
    {
      schedule::RepairBudget budget(0.);
      const auto saved=schedule::repair_deadline;
      schedule::repair_deadline=std::chrono::steady_clock::time_point::min();
      schedule::repair_checkpoint();
      ++schedule::work_usage.replayChecks;
      bool stopped=false;try{schedule::repair_checkpoint();}catch(const schedule::RepairDeadlineReached &){stopped=true;}
      require(stopped,"One replay exhausts a one-replay stage independent of elapsed time");
      schedule::repair_deadline=std::chrono::steady_clock::time_point::max();
      schedule::repair_checkpoint();
      schedule::repair_deadline=saved;
    }
    require(!schedule::optional_work_exhausted(),"A stage cap does not exhaust the whole operation");
    ++schedule::work_usage.replayChecks;
    require(schedule::solve_expired(),"Whole solve stops optional work at its replay quota");
  }
  {
    json report={{"issues",{{{"rule","E001"},{"endMs",100.}},{{"rule","E006"},{"endMs",300.}},{{"rule","J007"},{"endMs",50.}}}},
      {"ambiguities",{{{"timeMs",150.}},{{"timeMs",350.}}}}};
    require(schedule::fixed_prefix_errors(report,100.)==0,"An obligation at the mutable boundary is not irreversibly lost");
    require(schedule::fixed_prefix_errors(report,200.)==2,"Only expired fixed coverage and past ambiguities rank as settled errors");
    require(schedule::fixed_prefix_errors(report,400.)==4,"Consumption hint mismatches never become game-law coverage failures");
    std::vector<int> candidates{10,20,30,40,50,60};int calls=0;
    try{schedule::replay_prefix_cohort(candidates,123.,[&](int &v,double horizon){
      require(horizon==123.,"All cohort members share one horizon");v=0;
      if(++calls==3)throw schedule::RepairDeadlineReached{};
    });}catch(const schedule::RepairDeadlineReached &){}
    require(candidates==std::vector<int>({10,20,30,40,50,60}),"An interrupted third replay cannot overwrite the first two candidates' old evidence");
    calls=0;schedule::replay_prefix_cohort(candidates,456.,[&](int &v,double horizon){require(horizon==456.,"A fresh cohort uses its new horizon");v=++calls;});
    require(candidates==std::vector<int>({1,2,3,4,5,6}),"All six checked candidates commit together beyond the former four-candidate cap");
  }
  auto pointers=[](const json &contacts){std::vector<const json*> out;for(const auto &c:contacts)out.push_back(&c);return out;};
  auto contact=[](std::string id,std::string finger,double a,double b,judgment::Point p,judgment::Point q,json source=nullptr){
    return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",source},{"sources",json::array()},
      {"path",{{{"timeMs",a},{"point",p}},{{"timeMs",b},{"point",q}}}}};
  };
  for(bool mirror:{false,true}){
    const double x=mirror?.75:.25,away=mirror?1.25:-.25;
    const std::string lane=mirror?"3":"2";
    auto short_prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,195,4);hold(1077,1127,"+lane+");"),false);
    const auto &source=*short_prepared.judgments;
    // Braces around one returned JSON value copy the object; replay needs an array.
    json dragged=json::array({contact("drag","L.index",1000,1127,{x,5.5/8.5},{x,0})});
    auto rejected=schedule::replay_timeline(source,pointers(dragged));
    require(rejected["judgmentHits"].empty(),"An untouched single-tick Hold cannot be activated by sliding an old sky contact into it");
    json clicked=json::array({contact("click","R.index",1077,1085,{x,0},{x,0})});
    require(schedule::replay_timeline(source,pointers(clicked))["judgmentHits"].size()==1,"A fresh click covers the single-tick Hold without a Tap timing conversion");
    auto checkpoint=schedule::replay_timeline_incremental(source,pointers(dragged),1077.);
    auto resumed=schedule::replay_timeline_incremental(source,pointers(dragged),std::nullopt,checkpoint.checkpoint);
    require(resumed.report==rejected&&resumed.reusedSteps>0,"Prefix replay preserves the unactivated Hold state");

    auto long_prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(1000,2000,"+lane+");"),false);
    const auto &long_source=*long_prepared.judgments;
    json handed={contact("activate","L.index",1000,1120,{x,0},{x,0}),
      contact("handoff","R.index",1150,2000,{away,0},{x,0})};
    handed[1]["path"].insert(handed[1]["path"].begin()+1,json{{"timeMs",1250},{"point",{x,0}}});
    auto long_report=schedule::replay_timeline(long_source,pointers(handed));
    require(long_report["judgmentHits"].size()==long_source.ticks.size(),"Hold activation survives release and permits a later dragged contact from the other hand");
    auto activated_prefix=schedule::replay_timeline_incremental(long_source,pointers(handed),1120.);
    auto activated_resume=schedule::replay_timeline_incremental(long_source,pointers(handed),std::nullopt,activated_prefix.checkpoint);
    require(activated_resume.report==long_report&&activated_resume.reusedSteps>0,"Resumed replay retains Hold activation after the activating contact has lifted");
    handed.erase(handed.begin());
    require(schedule::replay_timeline(long_source,pointers(handed))["judgmentHits"].empty(),"The same long-Hold handoff cannot invent a missing initial activation");

    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,195,4);(0,4);arc(1000,1001,"+
      std::to_string(x)+","+std::to_string(x)+",s,1,1,0,none,true)[arctap(1000)];hold(1077,1127,"+lane+");"));
    auto plan=schedule::solve(*prepared.judgments,{{"nativeDraftOnly",true}});
    require(plan["report"]["status"]=="valid","The current solver generates a fresh activating down after a sky note for a short Hold");
    bool activated=false;
    for(const auto &c:plan["contacts"]){double t=c["startMs"];if(t>=1077&&t<=1127&&prepared.judgments->accepts(prepared.judgments->objects.back(),c["path"][0]["point"].get<judgment::Point>(),t))activated=true;}
    require(activated,"The short Hold must have an actual down, not just a declared continuous hit");
  }
  for(int lane:{1,2,3,4}){
    const double x=lane==1?0.:lane==2?.25:lane==3?.75:1.;
    std::string text="AudioOffset:0\n-\ntiming(0,174,4);(0,4);hold(1000,1690,"+std::to_string(lane)+");";
    for(int i=0;i<5;++i){int t=1000+172*i;double u=x+(lane<=2?1.:-1.)*.167*i;
      text+="arc("+std::to_string(t)+","+std::to_string(t+1)+","+std::to_string(u)+","+std::to_string(u)+",s,1,1,0,none,true)[arctap("+std::to_string(t)+")];";}
    auto prepared=execution::prepare(parse_aff(text));
    auto plan=schedule::solve(*prepared.judgments,{{"nativeDraftOnly",true},{"beamWidth",1}});
    require(plan["report"]["status"]=="valid","A one-state beam must not retain a discarded Hold activation when its down is replaced by a sky excursion");
    require(schedule::check(*prepared.judgments,plan)["coverage"]==1.,"A fresh independent replay confirms all retained Hold duties");
  }
  {
    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);hold(0,1500,2);arc(0,1500,1,1,s,1,1,1,none,false);arc(500,501,.25,.25,s,1,1,0,none,true)[arctap(500)];"));
    auto plan=schedule::solve(*prepared.judgments,{{"nativeDraftOnly",true},{"beamWidth",12}});
    require(plan["report"]["status"]=="valid","Preserving the actual activating prefix still permits a continuous Hold/sky excursion");
  }
  {
    using Span=schedule::ContactQuotaSpan;
    require(schedule::contact_quota_allows({Span{0,100,6,1},Span{0,100,7,1},Span{20,30,0,{}}}),"Two thumbs plus one index use one additional physical contact");
    require(!schedule::contact_quota_allows({Span{0,100,6,1},Span{0,100,7,1},Span{20,30,0,{}},Span{20,30,1,{}}}),"A three-contact certificate cannot admit four simultaneous contacts");
    require(schedule::contact_quota_allows({Span{0,100,6,1},Span{0,100,7,1},Span{20,30,0,{}},Span{30,40,1,{}}}),"Alternating indexes do not overlap at a common up/down boundary");
    std::string text="AudioOffset:0\n-\ntiming(0,180,4);arc(0,2000,.2,.2,s,0,0,0,none,false);arc(0,2000,.8,.8,s,0,0,1,none,false);";
    for(int i=0;i<13;++i){int t=400+83*i;std::string x=i%2?".75":".25";
      text+="arc("+std::to_string(t)+","+std::to_string(t+1)+","+x+","+x+",s,1,1,0,none,true)[arctap("+std::to_string(t)+")];";}
    auto prepared=execution::prepare(parse_aff(text));const auto &source=*prepared.judgments;json contacts=json::array();
    for(const auto &o:source.objects){if(o.auxiliary)continue;
      const bool arc=o.kind=="arc";std::string finger=(arc?(o.arc.color==0?"L":"R"):(o.point[0]<.5?"L":"R"))+std::string(arc?".thumb":".index");
      contacts.push_back(contact(o.id,finger,o.time,arc?o.end:o.time+8,o.point,o.point,arc?json(nullptr):json(o.id)));
    }
    json plan={{"format","execution-plan/2"},{"contacts",contacts}};plan["report"]=schedule::check(source,plan);
    const auto necessity=schedule::finger_necessity(source);auto policy=schedule::finger_policy(source,plan,necessity);
    require(plan.at("report").at("status")=="valid"&&plan.at("report").at("physicalContactPeak")==3,"The elicited two-thumb/alternating-index recipe has an independently legal three-contact witness");
    require(policy.at("sameHandGeometryCompliant")==true&&policy.at("fingerScopeSupported")==true&&policy.at("accepted")==true,"Digit names cannot disqualify a legal certified three-contact recipe");
    auto frozen=schedule::freeze_extra_boundary(source,plan);
    auto preparation=plan;preparation["contacts"].push_back(contact("base-preparation","R.index",0,8,{.75,.6470588235294118},{.75,.6470588235294118}));
    preparation["report"]=schedule::check(source,preparation);
    require(schedule::preserves_extra_boundary(source,frozen,preparation,preparation.at("report"),false),"Recomputed physical quota counters cannot invalidate unchanged certified auxiliary contacts during a legal base-only repair");
    auto over=plan;over["contacts"].push_back(contact("unneeded-fourth","R.index",400,408,{1.25,0},{1.25,0}));
    over["report"]=schedule::check(source,over);auto over_policy=schedule::finger_policy(source,over,necessity);
    require(over.at("report").at("status")=="valid"&&over.at("report").at("physicalContactPeak")==4,"The extra-contact counterexample is game-legal before scope admission");
    require(over_policy.at("fingerScopeSupported")==false,"The same certificates must still reject a gratuitous fourth physical contact");
  }
  // Exercise the real engine's color ownership, gray release, cooling,
  // protection, holds and simultaneous discrete consumption in combinations.
  for(int variant=0;variant<8;++variant){
    double offset=variant*.013;
    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "arc(0,400,.2,.6,s,1,.6,0,none,false);arc(500,1400,.6,.2,s,.6,1,0,none,false);"
      "arc(0,1400,.8,.8,s,1,1,1,none,false);arc(200,260,.2,.8,s,1,1,0,none,true);"
      "(100,1);(100,4);hold(650,1250,2);arc(700,701,.5,.5,s,1,1,0,none,true)[arctap(700)];"));
    const auto &s=*prepared.judgments;json contacts=json::array();
    contacts.push_back(contact("left","L.index",0,variant%2?380:700,{.2+offset,.6470588235294118},{.6,.43529411764705883}));
    contacts.push_back(contact("right","R.index",0,1500,{.8,.6470588235294118},{.8,.6470588235294118}));
    contacts.push_back(contact("reentry","L.index",500,1500,{.6,.43529411764705883},{.2,.6470588235294118}));
    for(const auto &o:s.objects)if(o.kind=="tap"||o.kind=="sky")
      contacts.push_back(contact("down-"+o.id,o.point[0]<.5?"L.thumb":"R.thumb",o.time,o.time+8,o.point,o.point,o.id));
    std::stable_sort(contacts.begin(),contacts.end(),[](const auto &a,const auto &b){return a.at("startMs").template get<double>()<b.at("startMs").template get<double>();});
    auto actual=pointers(contacts);std::shared_ptr<const schedule::TimelineReplayState> state;
    const schedule::TimelineContext timeline(s);
    std::vector<schedule::TimelineContact> native;
    for(const auto &c:contacts)native.push_back(schedule::timeline_contact_from_json(c));
    std::size_t reused=0;
    for(double horizon:{-1.,0.,19.123,99.75,100.,201.123,259.999,380.,499.9,500.,702.33,1000.,1490.}){
      auto next=schedule::replay_timeline_incremental(timeline,native,horizon,state);
      require(next.report==schedule::replay_timeline(s,actual,horizon),"Resumed native prefix must exactly equal fresh canonical replay");
      reused+=next.reusedSteps;state=next.checkpoint;
    }
    require(reused>0,"Unchanged prefixes actually reuse native state");
    auto complete=schedule::replay_timeline_incremental(s,actual,std::nullopt,state);
    require(complete.report==schedule::replay_timeline(s,actual),"Segment composition equals independent full replay including expired obligations");
    auto rewind=schedule::replay_timeline_incremental(s,actual,100.,state);
    require(rewind.reusedSteps==0&&rewind.report==schedule::replay_timeline(s,actual,100.),"A rewound horizon restarts the engine");
  }
  auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.2,s,1,1,0,none,false);(1500,4);"));
  const auto &s=*prepared.judgments;
  json contacts=json::array({contact("carrier","L.index",0,1000,{.2,.6470588235294118},{.2,.6470588235294118}),
    contact("future","R.index",1500,1508,{1.25,0},{1.25,0},s.objects.back().id)});
  auto seed=schedule::replay_timeline_incremental(s,pointers(contacts),200.);
  auto native_view=schedule::replay_state_view(seed.checkpoint);
  require(native_view.at("observed")==true&&native_view.at("activeContacts").size()==1&&native_view.at("colorHolders").size()==1,"Macro entry contract lost the actual colored carrier");
  auto early=contacts;early[0]["endMs"]=250.;early[0]["path"].back()["timeMs"]=250.;
  auto released=schedule::replay_timeline_incremental(s,pointers(early),300.);
  auto released_view=schedule::replay_state_view(released.checkpoint);
  require(released_view.at("cooldowns").size()==1&&released_view.at("cooldowns")[0].at("expiresAtMs")==1250.,"Macro exit contract omitted native 1000ms unprotected-up cooldown");
  require(native_view==schedule::replay_state_view(seed.checkpoint)&&native_view.at("compositionCertified")==false,"Read-only native contract mutated its checkpoint or certified independent composition");
  judgment::Source worker_source(s.input());
  auto rebound=schedule::rebind_replay_state(released.checkpoint,s,worker_source);
  auto worker_replay=schedule::replay_timeline_incremental(worker_source,pointers(early),400.,rebound);
  require(worker_replay.report==schedule::replay_timeline(s,pointers(early),400.)&&worker_replay.reusedSteps>0,"A worker-local Source failed to resume the identical native boundary state");
  auto chart_input=s.input();chart_input["events"].push_back({{"kind","timing"},{"group",0},{"time",2000},{"bpm",170},{"beats",4}});
  judgment::Source another_chart(chart_input);bool rejected=false;
  try{schedule::rebind_replay_state(seed.checkpoint,s,another_chart);}catch(const std::invalid_argument &){rejected=true;}
  require(rejected,"A native Macro boundary was transferred to a different AFF");
  for(int mutation=0;mutation<5;++mutation){
    auto changed=contacts;
    if(mutation==0)changed[0]["path"][0]["point"][0]=.25;
    if(mutation==1)changed[0]["path"].back()["point"][0]=.5;
    if(mutation==2)changed[0]["endMs"]=100.;
    if(mutation==3)changed[0]["sources"]={s.objects.front().id};
    if(mutation==4)changed[0]["startMs"]=1.;
    auto actual=pointers(changed);auto result=schedule::replay_timeline_incremental(s,actual,500.,seed.checkpoint);
    require(result.reusedSteps==0&&result.report==schedule::replay_timeline(s,actual,500.),"Any changed historical input, interpolation, release or declaration invalidates reuse");
  }
  auto changed=contacts;changed[1]["startMs"]=1600.;changed[1]["endMs"]=1608.;
  changed[1]["path"][0]["timeMs"]=1600.;changed[1]["path"][1]["timeMs"]=1608.;
  auto extended=schedule::replay_timeline_incremental(s,pointers(changed),800.,seed.checkpoint);
  require(extended.reusedSteps>0&&extended.report==schedule::replay_timeline(s,pointers(changed),800.),"Future-only edits reuse the identical prefix and recompute the next canonical clock");
  json prefix=json::array({contacts[0]});
  auto ended=schedule::replay_timeline_incremental(s,pointers(prefix),1200.);
  auto appended=schedule::replay_timeline_incremental(s,pointers(contacts),std::nullopt,ended.checkpoint);
  require(appended.reusedSteps>0&&appended.report==schedule::replay_timeline(s,pointers(contacts)),"A completed contact prefix can continue after a gap when later inputs are appended");
  auto unchanged=schedule::replay_timeline_incremental(s,pointers(prefix),std::nullopt,ended.checkpoint);
  require(unchanged.steps==0&&unchanged.report==schedule::replay_timeline(s,pointers(prefix)),"Reusing an ended timeline must not process its final clock twice");
  const schedule::TimelineContext timeline(s);
  std::vector<schedule::TimelineContact> native;
  for(const auto &c:contacts)native.push_back(schedule::timeline_contact_from_json(c));
  const auto at_up=schedule::replay_timeline_incremental(timeline,native,1000.);
  native.front().end=1010.;
  native.front().path.push_back({1010.,native.front().path.back().point});
  const auto fallback=schedule::replay_timeline_incremental(timeline,native,1100.,at_up.checkpoint,seed.checkpoint);
  const auto fresh=schedule::replay_timeline_incremental(timeline,native,1100.);
  require(fallback.reusedFallback&&fallback.reusedSteps>0&&fallback.report==fresh.report,
    "Changing an up at the later checkpoint must replay from the earlier compatible checkpoint");

  // More than four separated certified segments must receive atomic feedback.
  std::string text="AudioOffset:0\n-\ntiming(0,150,4);";
  for(int i=0;i<6;++i){int a=i*2500;text+="arc("+std::to_string(a)+","+std::to_string(a+500)+",.1,.1,s,1,1,0,none,false);";
    text+="arc("+std::to_string(a)+","+std::to_string(a+500)+",.9,.9,s,1,1,1,none,false);("+std::to_string(a+250)+",1);";}
  auto segmented=execution::prepare(parse_aff(text));auto necessity=schedule::finger_necessity(*segmented.judgments);
  // solve() already reserves its outer finishing slice. A five-second search
  // must not be completely blinded by a second hard-coded six-second reserve.
  schedule::SolveBudget budget(5.);json draft;
  auto plan=schedule::search(*segmented.judgments,{{"beamWidth",2},{"nativeDraftOnly",true},{"phraseTargetBars",2},{"phraseMaximumBars",2},{"phrasePrecompute",false}},1,necessity,&draft,nullptr);
  const auto &audit=plan.at("search").at("phraseStages");
  require(audit.size()>4,"Native feedback is distributed across every musical boundary, beyond the former first four");
  for(const auto &entry:audit){
    require(entry.at("candidateEntries").get<int>()>0&&entry.at("retainedExits").get<int>()>0&&entry.at("bestLocalComplete").get<bool>(),"A musical boundary retains a natively complete actual-input transfer");
    require(entry.at("bestPrefixMissingObligations")==0&&entry.at("bestPrefixErrors")==0,"Native prefix legality and physical-input duties hold at every retained boundary");
  }
  auto whole=schedule::check(*segmented.judgments,plan);
  require(whole.at("coverage")==1.&&whole.at("issues").empty()&&whole.at("timelineAudit").at("ambiguities").empty(),"Composed musical boundaries must reproduce a clean independent full replay");
}
