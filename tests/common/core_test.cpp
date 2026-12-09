#include "arcaea/execution/eda/hand_geometry.hpp"
#include "signoff_cases.hpp"
#include "eco_closure_cases.hpp"
#include "action_synthesis_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/common/io.hpp"
#include "arcaea/model/predict.hpp"
#include "arcaea/common/types.hpp"
#include "arcaea/judgment/geometry.hpp"
#include "arcaea/app/store.hpp"
#include "arcaea/demands/extract.hpp"
#include "arcaea/demands/mechanics.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/route_windows.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/planning_budget.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <chrono>
#include <cmath>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace arcaea;
#include "drc_oracle_cases.hpp"
#include "refine_cases.hpp"
#include "region_macro_cases.hpp"
#include "joint_planner_cases.hpp"
#include "sprint3_dye_cases.hpp"
static void check(bool v, const char *text) {
  if (!v)
    throw std::runtime_error(text);
}
template <class F> static void rejects(F f) {
  bool threw = false;
  try {
    f();
  } catch (const std::exception &) {
    threw = true;
  }
  check(threw, "Expected rejection");
}
namespace arcaea::schedule {
json search(const judgment::Source &,const json &,int,const Necessity &,json *,double *);
}
void prefix_replay_regressions();
static void sprint2c_regressions(){
  {
    auto pure=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(100,1);(200,4);"));
    auto necessity=schedule::finger_necessity(*pure.judgments);
    auto seed=schedule::solve(*pure.judgments,{{"nativeDraftOnly",true}});
    auto result=schedule::apply_ergonomic_candidates(*pure.judgments,seed,necessity);
    check(result.at("contacts")==seed.at("contacts"),"Pure two-index input is untouched by ergonomic candidates");
  }
  for(bool mirror:{false,true}){
    auto prepared=execution::prepare(parse_aff(std::string("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.1,.1,s,1,1,0,none,false);arc(0,1000,.9,.9,s,1,1,1,none,false);")+(mirror?"(500,4);":"(500,1);")));
    const auto &source=*prepared.judgments;auto necessity=schedule::finger_necessity(source);
    auto mode1=schedule::search(source,{{"beamWidth",4}},1,necessity,nullptr,nullptr);
    auto mode1_policy=schedule::finger_policy(source,mode1,necessity);
    check(mode1_policy.at("fingerScopeSupported")==true&&mode1_policy.at("sameHandGeometryCompliant")==true,"Certified search keeps carry and fresh-open sources within thumb scope and geometry");
    auto seed=schedule::solve(source,{{"nativeDraftOnly",true},{"beamWidth",2}});
    seed["contacts"]=json::array();
    for(const auto &o:source.objects)if(o.kind=="arc"){
      auto point=source.target(o,0);seed["contacts"].push_back({{"id",o.id},{"finger",point[0]<.5?"L.index":"R.index"},{"startMs",0},{"endMs",1000},{"pressSource",nullptr},{"sources",{o.id}},{"path",{{{"timeMs",0},{"point",point}},{{"timeMs",1000},{"point",point}}}}});
    }
    seed["report"]=schedule::check(source,seed);
    auto result=schedule::apply_ergonomic_candidates(source,seed,necessity);
    check(result.at("report").at("issues").size()<seed.at("report").at("issues").size(),"Concurrent missing down must gain a stationary thumb hit");
    check(result.at("fingerPolicy").at("fingerScopeSupported")==true&&result.at("fingerPolicy").at("sameHandGeometryCompliant")==true,"Concurrent thumbs preserve scope and geometry");
    auto saved=schedule::repair_deadline;schedule::repair_deadline=std::chrono::steady_clock::now()-std::chrono::seconds(1);
    auto packets=schedule::complete_necessary_packets(source,seed,necessity);
    check(packets.at("packetCompletion").at("packetsAttempted").get<int>()>0,"Expired prior repair cannot starve packet attempts");
    check(schedule::repair_deadline< std::chrono::steady_clock::now(),"Packet budget restores caller deadline");schedule::repair_deadline=saved;
  }
}
static void discrete_mirror_regressions() {
  using Point=judgment::Point;
  auto packet=[](const std::vector<Point> &targets,const std::vector<Point> &points,
                const std::vector<int> &expected,bool complete=true) {
    std::vector<json> reports;
    for(bool mirror:{false,true}){
      auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);");
      for(auto point:targets){
        auto event=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(107513,107514,0,0,s,0,0,0,none,true)[arctap(107513)];")["events"][1];
        event["x0"]=event["x1"]=mirror?1-point[0]:point[0];
        event["y0"]=event["y1"]=(point[1]*8.5-1)/4.5;
        parsed["events"].push_back(event);
      }
      auto prepared=execution::prepare(parsed,false);const auto &s=*prepared.judgments;
      std::vector<std::string> ids;
      for(auto point:targets){
        if(mirror)point[0]=1-point[0];
        auto found=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return std::abs(o.point[0]-point[0])<1e-12&&std::abs(o.point[1]-point[1])<1e-12;});
        check(found!=s.objects.end(),"Mirror fixture source identity");ids.push_back(found->id);
      }
      json contacts=json::array();
      for(std::size_t i=0;i<points.size();++i){auto point=points[i];if(mirror)point[0]=(1000000000LL-static_cast<long long>(std::nearbyint(point[0]*1e9)))/1e9;
        std::string finger=std::vector<std::string>{"L.index","R.index","L.thumb"}.at(i);
        if(mirror)finger[0]=finger[0]=='L'?'R':'L';
        contacts.push_back({{"id","down-"+std::to_string(i)},{"finger",finger},
          {"startMs",107513},{"endMs",107521},{"pressSource",ids[expected[i]]},{"sources",{ids[expected[i]]}},
          {"path",{{{"timeMs",107513},{"point",point}},{{"timeMs",107521},{"point",point}}}}});
      }
      std::vector<const json*> inputs;for(const auto &c:contacts)inputs.push_back(&c);
      auto r=schedule::replay_timeline(s,inputs);
      check(r["physicalInputConsumptions"].size()==points.size(),"Maximum simultaneous discrete matching");
      for(std::size_t i=0;i<points.size();++i){
        check(r["physicalInputConsumptions"][i]["source"]==ids[expected[i]],"Actual hit mapping must strictly reflect");
        check(r["judgmentHits"][i]["source"]==ids[expected[i]]&&r["judgmentHits"][i]["contact"]==contacts[i]["id"]&&r["judgmentHits"][i]["timeMs"]==107513,"Actual judgment mapping must strictly reflect");
      }
      for(const auto &issue:r["issues"])
        check(issue["rule"]!="J007"&&(!complete||issue["rule"]!="E001"),"Mirrored packet must retain all expected inputs and hits");
      if(complete)check(r["issues"].empty(),"Complete mirrored packet is legal");
      // Deliberately lie in BOTH planned fields. Physical assignment must stay
      // identical and J007 must expose the lie rather than steer selection.
      for(auto &c:contacts){c["pressSource"]="invented";c["sources"]={"invented"};}
      auto lied=schedule::replay_timeline(s,inputs);
      check(lied["physicalInputConsumptions"]==r["physicalInputConsumptions"]&&lied["judgmentHits"]==r["judgmentHits"],"Planned source hints cannot affect discrete matching");
      check(std::any_of(lied["issues"].begin(),lied["issues"].end(),[](const auto &v){return v["rule"]=="J007";}),"False hints remain diagnostic errors");
      check(schedule::replay_timeline(s,inputs)==lied,"Matching is deterministic");
      reports.push_back(r);
    }
    check(reports[0]["judgmentHits"].size()==reports[1]["judgmentHits"].size(),"Mirror conserves judgments");
  };
  // Exact local geometry and down points of acheron:future at107513ms.
  packet({{.08426519384872738,.6470588235294118},{.20898563569410916,.11764705882352941}},
         {{.08426519384872738,.411764705882353},{.20898563569410916,.32941176470588235}},{0,1});
  packet({{.4,.6470588235294118},{.6,.6470588235294118}},{{.55,.6470588235294118},{.65,.6470588235294118}},{0,1});
  packet({{.4,.6470588235294118},{.6,.6470588235294118}},{{.58,.6470588235294118},{.42,.6470588235294118}},{1,0});
  packet({{.35,.6470588235294118},{.5,.6470588235294118},{.65,.6470588235294118}},
         {{.64,.6470588235294118},{.36,.6470588235294118},{.51,.6470588235294118}},{2,0,1});
  packet({{.4,.6470588235294118},{.6,.6470588235294118}},{{.5,.6470588235294118},{.5,.6470588235294118}},{1,0});
  packet({{.4,.6470588235294118},{.6,.6470588235294118}},{{.5,.6470588235294118}},{1},false);
  packet({{.5,.6470588235294118}},{{.5,.6470588235294118}},{0});
  // Ties at half a coordinate-grid unit must use the same ties-to-even rule
  // as the specified integer-grid reflection, not positive half-away rounding.
  packet({{.2000000005,.6470588235294118},{.3999999995,.6470588235294118}},{{.3,.6470588235294118}},{1},false);
  // Source priority across overlapping time windows, and Sky/ground/Hold.
  auto replay=[](const std::string &notes,Point point,double down){
    auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"+notes),false);
    json c={{"id","priority"},{"finger","L.index"},{"startMs",down},{"endMs",down+8},{"pressSource",nullptr},{"sources",json::array()},
      {"path",{{{"timeMs",down},{"point",point}},{{"timeMs",down+8},{"point",point}}}}};
    return schedule::replay_timeline(*prepared.judgments,{&c});
  };
  auto early=replay("arc(1000,1001,.4,.4,s,1,1,0,none,true)[arctap(1000)];arc(1010,1011,.5,.5,s,1,1,0,none,true)[arctap(1010)];",{.5,5.5/8.5},1010);
  check(early["physicalInputConsumptions"][0]["source"]=="object-0","Earlier nominal target wins despite a closer later target");
  auto mixed=replay("(1000,2);arc(1000,1001,.25,.25,s,0,0,0,none,true)[arctap(1000)];",{.25,0},1000);
  check(mixed["physicalInputConsumptions"].size()==1&&mixed["physicalInputConsumptions"][0]["source"]=="object-1","One down consumes Sky before same-time ground");
  auto hold=replay("hold(1000,1500,2);arc(1000,1001,.25,.25,s,0,0,0,none,true)[arctap(1000)];",{.25,0},1000);
  check(hold["physicalInputConsumptions"].empty(),"Untouched Hold retains priority over Sky");
}
static void arc_acquisition_regressions() {
  for(bool mirror:{false,true})for(bool pair:{false,true}){
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "timinggroup(noinput){arc(0,200,.5,.5,s,1,1,0,none,false);arc(0,200,.5,.5,s,1,1,1,none,false);};"
      "arc(0,1000,.3654,.3654,s,1,1,0,none,false);"
      "arc(0,1000,.6346,.6346,s,1,1,1,none,false);"
      "arc(180,1000,.37,.37,s,1,1,0,none,false);"
      "arc(180,1000,.62,.62,s,1,1,1,none,false);");
    if(!pair){
      auto only=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.5,.5,s,1,1,0,none,false);");
      parsed["events"].erase(parsed["events"].begin()+3,parsed["events"].end());
      parsed["events"].push_back(only["events"][1]);
    }
    if(mirror)for(auto &e:parsed["events"])if(e["kind"]=="arc"){
      e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();
      if(e["color"]==0||e["color"]==1)e["color"]=1-e["color"].get<int>();
    }
    auto chart=execution::prepare(parsed,false);
    json contacts=json::array();
    for(int i=0;i<2;++i){double start=i?150:100,x=pair?(i?.6346:.41):(i?.55:.45);
      if(mirror)x=1-x;
      contacts.push_back({{"id",i?"new":"old"},{"finger",(i==0)!=mirror?"L.index":"R.index"},
        {"startMs",start},{"endMs",1000},{"pressSource",nullptr},{"sources",json::array()},
        {"path",{{{"timeMs",start},{"point",{x,5.5/8.5}}},{{"timeMs",1000},{"point",{x,5.5/8.5}}}}}});
    }
    auto report=schedule::replay_timeline(*chart.judgments,{&contacts[0],&contacts[1]});
    check(report["issues"].empty(),"Mirrored per-unit color acquisition preserves every Arc judgment");
    std::map<int,std::string> acquired;
    for(const auto &e:report["dye"])if(e["kind"]=="acquire"&&e["timeMs"].get<double>()>200&&e["timeMs"].get<double>()<201)
      acquired[e["color"].get<int>()]=e["contact"].get<std::string>();
    check(acquired.size()==(pair?2u:1u),"Acquisition occurs after actual gray release");
    check(acquired.at(mirror?1:0)=="old","Oldest touch retains priority on an actually touched unit");
    if(pair)check(acquired.at(mirror?0:1)=="new","Later same-color geometry cannot borrow an earlier unit's priority");
  }
  for(bool mirror:{false,true}){
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.3,.3,s,1,1,0,none,false);arc(0,1000,.65,.65,s,1,1,1,none,false);");
    if(mirror)for(auto &e:parsed["events"])if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}
    auto chart=execution::prepare(parsed,false);json contacts=json::array();
    // Opposite hands overlapping both boxes acquire their own required color without ambiguity.
    for(int i=0;i<2;++i){double x=.5,start=i?-10:-20;if(mirror)x=1-x;
      contacts.push_back({{"id",i?"new":"old"},{"finger",(i==0)!=mirror?"L.index":"R.index"},{"startMs",start},{"endMs",1020},{"pressSource",nullptr},{"sources",json::array()},
        {"path",{{{"timeMs",start},{"point",{x,5.5/8.5}}},{{"timeMs",1020},{"point",{x,5.5/8.5}}}}}});
    }
    auto report=schedule::replay_timeline(*chart.judgments,{&contacts[0],&contacts[1]});
    check(report["issues"].empty(),"Hand-matched simultaneous acquisition preserves actual Source coverage");
    check(report["ambiguities"].empty(),"Matching hands in a shared box acquire their own colors unambiguously");
    std::map<int,std::string> actual;for(const auto &e:report["dye"])if(e["kind"]=="acquire")actual[e["color"].get<int>()]=e["contact"].get<std::string>();
    check(actual.at(mirror?1:0)=="old"&&actual.at(mirror?0:1)=="new","Each Arc acquires its matching hand regardless of touch age");
  }

}
static void multi_contact_regressions() {
  auto test=[](const std::string &notes,bool expected,const char *message) {
    auto record=features::measure(parse_aff("AudioOffset:0\n-\ntiming(0,180,4);"+notes),true);
    check((record.at("features").at("multi").get<double>()>0)==expected,message);
    if(!expected) {
      check(record.at("evidence").at("multi").at("score")==0,"Two-finger mechanics must be exactly zero");
      check(record.at("diagnostics").at("execution").at("candidates").empty(),"Two-finger display cannot retain multi regions");
      for(auto &c:record.at("diagnostics").at("execution").at("clicks"))
        check(!c.at("multifinger").get<bool>(),"Two-finger click cannot retain a multi flag");
    }
    return record;
  };
  test("(1000,1);(1000,2);(1000,4);",true,"Three distinct ground downs require a third contact");
  auto four=test("(1000,1);(1000,2);(1000,3);(1000,4);",true,"Four distinct ground downs retain multi");
  check(four.at("diagnostics").at("execution").at("candidates").at(0).at("demand")==4,
        "Display must preserve the four-contact peak after filtering");
  test("(1000,1);(1000,4);arc(900,1100,-.25,-.25,s,1,1,0,none,true)[arctap(1000)];arc(900,1100,1.25,1.25,s,1,1,1,none,true)[arctap(1000)];",true,"Aligned ground/sky require four distinct consumed downs");
  test("(1000,1);(1000,4);arc(900,1100,0,0,s,1,1,0,none,true)[arctap(1000)];arc(900,1100,1,1,s,1,1,1,none,true)[arctap(1000)];",true,"Adjacent hitboxes do not merge four distinct downs");
  test("hold(1000,1500,1);hold(1000,1500,4);arc(1000,1500,-.25,-.25,s,0,0,0,none,false);arc(1000,1500,1.25,1.25,s,0,0,1,none,false);",false,"Low Arc/hold heads and bodies may share contacts");
  test("arc(1000,3000,0,0,s,1,1,0,none,false);arc(1000,3000,1,1,s,1,1,1,none,false);hold(1500,1500,2);",false,"Zero-duration hold cannot introduce a multi onset");
  const std::string anchors="arc(1000,3000,.42,.42,s,1,1,0,none,false);arc(1000,3000,.58,.58,s,1,1,1,none,false);";
  test(anchors+"arc(1400,1900,.5,.5,s,1,1,0,none,true)[arctap(1500)];",false,"An isolated shared down does not prove an unavoidable multi requirement");
  test(anchors+"arc(1400,1900,.5,.5,s,1,1,0,none,true)[arctap(1500),arctap(1580),arctap(1660),arctap(1740)];",false,"Nearby different-color Arc centers remain released and share one index while the other presses");
  test("arc(1000,1300,-.25,-.5,s,0,0,0,none,false);arc(1000,1300,1.25,1.5,s,0,0,1,none,false);arc(1000,1001,.5,.5,s,1,1,3,none,true)[arctap(1000)];",false,"One head-lock down can precede entry to a new Arc window");
  test("arc(1000,1188,.4,.4,s,0,0,0,none,false);arc(1000,1188,.6,.6,s,0,0,1,none,false);arc(1000,1001,-.25,-.25,s,1,1,3,none,true)[arctap(1000)];arc(1000,1001,1.25,1.25,s,1,1,3,none,true)[arctap(1000)];",false,"Both downs can precede new Arc windows when joint entry replay retains every tick");
  test("arc(1000,3000,-.5,-.5,s,1,1,0,none,false);arc(1000,3000,.5,.5,s,1,1,1,none,false);arc(1000,3000,1.5,1.5,s,1,1,2,none,false);",true,"Three disjoint sustained Arc regions retain multi load");
}
static void multi_finger_certificate_regressions() {
  auto necessity=[](const std::string &notes){auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"+notes));return schedule::finger_necessity(*prepared.judgments);};
  for(bool mirror:{false,true}){
    auto high=[&](int a,int b,double x,int color){return "arc("+std::to_string(a)+","+std::to_string(b)+","+std::to_string(x)+","+std::to_string(x)+",s,1,1,"+std::to_string(color)+",none,false);";};
    const double left=mirror?1.:0.,right=mirror?0.:1.;
    std::string split="hold(0,480,"+std::string(mirror?"4":"1")+");";
    for(int t=0;t<480;t+=30)split+=high(t,t+30,left,mirror?1:0)+high(t,t+30,right,mirror?0:1);
    auto chain=necessity(split),whole=necessity("hold(0,480,"+std::string(mirror?"4":"1")+");"+high(0,480,left,mirror?1:0)+high(0,480,right,mirror?0:1));
    auto peak=[](const schedule::Necessity &n){int v=0;for(const auto &p:n.certificates)if(p.at("kind")=="ergonomic-sustained-overlap")v=std::max(v,p.at("minimumDistinctFingers").get<int>());return v;};
    check(peak(chain)==3&&peak(whole)==3,"Splitting connected snakes into short Arcs preserves sustained three-control evidence under mirror");
    bool full=false;for(const auto &p:chain.certificates)if(p.at("kind")=="ergonomic-sustained-overlap"&&p.at("startMs")==0&&p.at("endMs")==480)full=true;
    check(full,"Short connected Arc pieces retain a complete sustained interval");
  }
  auto prefix=necessity("hold(0,663,1);arc(0,994,.5,0,sisi,0,1,1,none,false);arc(0,1658,.5,.5,s,1,1,0,none,false);");
  bool prefix_found=false;for(const auto &p:prefix.certificates)if(p.at("kind")=="ergonomic-sustained-overlap"&&p.at("startMs")==0&&p.at("endMs").get<double>()<663)prefix_found=true;
  check(prefix_found,"A separated prefix remains eligible when a moving Arc approaches the Hold near the tail");
  auto islands=necessity("hold(0,1000,1);arc(0,500,.5,0,s,0,0,1,none,false);arc(500,1000,0,.5,s,0,0,1,none,false);arc(0,1000,.5,.5,s,1,1,0,none,false);");
  int island_count=0;for(const auto &p:islands.certificates)if(p.at("kind")=="ergonomic-sustained-overlap")++island_count;
  check(island_count==2,"A shared middle interval separates independent eligible prefix and suffix evidence");
  {
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,0,0,s,1,1,0,none,false);arc(0,1000,1,1,s,1,1,1,none,false);hold(200,700,4);hold(400,900,1);"));
    const auto &s=*chart.judgments;auto n=schedule::finger_necessity(s);bool three=false,four=false;
    for(const auto &p:n.certificates)if(p.at("kind")=="ergonomic-sustained-overlap"){three|=p.at("minimumDistinctFingers")==3;four|=p.at("minimumDistinctFingers")==4;}
    check(three&&four,"Adjacent three- and four-control phases retain separate evidence");
    json contacts=json::array();for(const auto &o:s.objects)if(o.kind=="arc")contacts.push_back({{"id",o.id},{"finger",o.arc.color==0?"L.index":"R.index"},{"startMs",0},{"endMs",1000},{"pressSource",nullptr},{"sources",{o.id}},
      {"path",{{{"timeMs",0},{"point",o.point}},{{"timeMs",1000},{"point",o.point}}}}});
    json plan={{"format","execution-plan/2"},{"contacts",contacts}};plan["report"]=schedule::check(s,plan);
    auto fixed=schedule::apply_ergonomic_candidates(s,plan,n);
    check(fixed.at("report").at("status")=="valid"&&schedule::check(s,fixed).at("coverage")==1.,"Certified missing ground controllers complete without replacing either Arc carrier");
    check(fixed.at("fingerPolicy").at("fingerScopeSupported")==true,"Completed Hold contacts keep independently reconstructed finger admission");
    const auto variants=judgment::definition("execution").at("search").at("robustnessAcceptance").value("legacyEndpointDiagnostics",false)?9u:1u;
    for(const auto &a:fixed.at("certifiedHoldCompletionAudit"))if(a.value("applied",false))check(a.at("phaseVariants").size()==variants,"Each Hold completion follows the configured endpoint diagnostic policy");
  }
  {
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,2000,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);hold(200,700,4);hold(900,1400,4);"));
    const auto &s=*chart.judgments;auto n=schedule::finger_necessity(s);json contacts=json::array();
    for(const auto &o:s.objects)if(o.kind=="arc")contacts.push_back({{"id",o.id},{"finger",o.arc.color==0?"L.index":"R.index"},{"startMs",0},{"endMs",2000},{"pressSource",nullptr},{"sources",{o.id}},
      {"path",{{{"timeMs",0},{"point",o.point}},{{"timeMs",2000},{"point",o.point}}}}});
    auto old=std::find_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="hold"&&o.time==200;});
    contacts.push_back({{"id","completed-thumb-tail"},{"finger","R.thumb"},{"startMs",220},{"endMs",1600},{"pressSource",nullptr},{"sources",{old->id}},
      {"path",{{{"timeMs",220},{"point",old->point}},{{"timeMs",1600},{"point",old->point}}}}});
    json plan={{"format","execution-plan/2"},{"contacts",contacts}};plan["report"]=schedule::check(s,plan);
    auto fixed=schedule::apply_ergonomic_candidates(s,plan,n);
    check(fixed.at("report").at("status")=="valid"&&schedule::check(s,fixed).at("coverage")==1.,"A completed thumb tail cannot strand the next certified Hold activation");
    auto prior=std::find_if(fixed.at("contacts").begin(),fixed.at("contacts").end(),[](const auto &c){return c.at("id")=="completed-thumb-tail";});
    check(prior!=fixed.at("contacts").end()&&prior->at("startMs")==220&&prior->at("endMs").get<double>()<900,"Calendar reclamation preserves the actual down and trims only its completed tail");
  }
  for(bool released:{false,true}){
    schedule::WorkOperation operation;
    const std::string red=released?".25":".75";
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,2000,.25,.25,s,0,0,0,none,false);arc(0,2000,"+red+","+red+",s,0,0,1,none,false);hold(500,1500,2);"));
    const auto &s=*chart.judgments;auto n=schedule::finger_necessity(s);json contacts=json::array();
    for(const auto &o:s.objects)if(o.kind=="arc")contacts.push_back({{"id",o.id},{"finger",o.arc.color==0?"L.index":"R.index"},{"startMs",0},{"endMs",2000},{"pressSource",nullptr},{"sources",{o.id}},
      {"path",{{{"timeMs",0},{"point",o.point}},{{"timeMs",2000},{"point",o.point}}}}});
    json plan={{"format","execution-plan/2"},{"contacts",contacts}};plan["report"]=schedule::check(s,plan);
    auto fixed=schedule::recover_hold_activations(s,plan,n);
    if(released){
      check(fixed.at("report").at("status")=="valid"&&schedule::check(s,fixed).at("coverage")==1.,"A real index repress activates the untouched Hold without adding any finger");
      for(const auto &c:fixed.at("contacts"))check(c.at("finger")=="L.index"||c.at("finger")=="R.index","Hold activation repair retains the two-index scope");
    }else check(fixed.at("contacts")==plan.at("contacts"),"An activation repress cannot discard the existing Arc's cooldown obligations");
  }
  auto shared=necessity("hold(0,1000,2);arc(0,1000,.25,.25,s,0,0,0,none,false);(500,4);");
  check(!shared.shiki_macro_cells.empty(),"Inset shared Hold/Arc controls leave an explicit shiki audit");
  for(const auto &proof:shared.certificates)check(proof.at("kind")!="ergonomic-concurrent-occupancy"&&proof.at("kind")!="ergonomic-sustained-overlap","A shared macro-cell and one down do not certify three controls");
  auto prepared=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.1,.1,s,1,1,0,none,false);arc(0,1000,.9,.9,s,1,1,1,none,false);(500,1);"));
  auto occupancy=schedule::finger_necessity(*prepared.judgments);bool found=false;
  for(const auto &proof:occupancy.certificates)if(proof.at("kind")=="ergonomic-concurrent-occupancy")found=true;
  check(found,"Two occupied Arc controls and a fresh down carry Track 1 evidence");
  for(std::size_t i=0;i<prepared.judgments->objects.size();++i){const auto &o=prepared.judgments->objects[i];
    if(o.kind=="tap")check(occupancy.eligible_extra_sources.count(i)&&occupancy.thumb_only_extra_sources.count(i),"Track 1 discrete downs authorize thumbs");
    if(o.kind=="arc")check(!occupancy.eligible_extra_sources.count(i),"Occupancy evidence cannot offload continuous controls");
  }
  auto dual=necessity("hold(0,1000,4);arc(0,1000,.1,.1,s,1,1,0,none,false);arc(0,1000,.4,.4,s,1,1,1,none,false);(500,4);(650,4);");
  found=false;for(const auto &proof:dual.certificates)if(proof.at("kind")=="single-hand-dual-arc"){
    found=true;check(proof.at("ownerLimitPerColor")==1&&proof.at("maximumArcSpan").get<double>()<=1.&&proof.at("spanMs")[1].get<double>()-proof.at("spanMs")[0].get<double>()>=100,"Dual Arc evidence retains color quota and proven geometry");
  }
  check(found,"An independently certified sustained span can register the dual Arc special case");
  auto pure=necessity("arc(0,1000,.1,.1,s,1,1,0,none,false);arc(0,1000,.4,.4,s,1,1,1,none,false);");
  for(const auto &proof:pure.certificates)check(proof.at("kind")!="single-hand-dual-arc","Two-index regions cannot acquire dual Arc exemptions");
}
static void thumb_identity_regressions() {
  check(schedule::physical_finger_id("L.thumb")!=schedule::physical_finger_id("L.index"),"Thumb and same-hand index retain distinct physical identities");
  check(schedule::physical_finger_id("R.thumb")%2==schedule::physical_finger_id("R.index")%2,"Thumb keeps actual hand parity");
  for(const std::string side:{"L","R"}){
    const double x=side=="L"?.25:.75;
    auto track=[&](const char *digit,double height){
      return json{{"finger",side+"."+digit},{"startMs",0},{"endMs",100},
        {"path",{{{"timeMs",0},{"point",{x,height}}},{{"timeMs",100},{"point",{x,height}}}}}};
    };
    auto isolated=json{{"contacts",{track("thumb",.49)}}};
    check(schedule::same_hand_geometry_compliant(isolated),"An isolated thumb below the ceiling is admissible");
    auto &isolated_path=isolated["contacts"][0]["path"];
    isolated_path.insert(isolated_path.begin()+1,json{{"timeMs",50},{"point",{x,.5}}});
    check(!schedule::same_hand_geometry_compliant(isolated),"A thumb cannot reach the height ceiling even mid-contact and alone");
    isolated["contacts"][0]["finger"]=side+".index";
    check(schedule::same_hand_geometry_compliant(isolated),"The absolute height ceiling applies only to thumbs");
    auto arc_fixture=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "arc(0,1000,.25,.25,s,.4,1,0,none,false);arc(0,1000,.25,.25,s,.85,.4,1,none,false);"));
    const auto &arc_source=*arc_fixture.judgments;
    auto carrier=track("thumb",550/850.);
    carrier["sources"]={arc_source.objects.front().id};
    auto arc_overlap=json{{"contacts",{carrier,track("index",.51*550/850)}}};
    check(!schedule::same_hand_geometry_compliant(arc_overlap,&arc_source),"A high Arc start is forbidden even without a discrete press");
    arc_overlap["contacts"][0]["path"][0]["point"][1]=.49;
    check(schedule::same_hand_geometry_compliant(arc_overlap,&arc_source),"A moving continuous thumb Arc uses the thumb-Arc vertical allowance");
    arc_overlap["contacts"][1]=track("index",.49*550/850);
    check(!schedule::same_hand_geometry_compliant(arc_overlap,&arc_source),"A half-sky inversion remains the continuous thumb Arc limit");
    arc_overlap["contacts"][1]=track("index",.51*550/850);
    arc_overlap["contacts"][0]["pressSource"]="fresh-input";
    check(schedule::same_hand_geometry_compliant(arc_overlap,&arc_source),"A low down can carry into a moving high Arc");
    auto roles=json{{"contacts",{track("index",.25),track("thumb",.25)}}};
    check(schedule::same_hand_geometry_compliant(roles),"A thumb level with its same-hand index is admissible");
    auto &thumb_path=roles["contacts"][1]["path"];
    const double allowance=.05*550/850;
    thumb_path.insert(thumb_path.begin()+1,json{{"timeMs",50},{"point",{x,.25+allowance}}});
    check(schedule::same_hand_geometry_compliant(roles),"A thumb at the vertical allowance is admissible");
    thumb_path[1]["point"][1]=.25+allowance+.001;
    check(!schedule::same_hand_geometry_compliant(roles),"The vertical allowance is enforced at interior path knots");
    const std::array<const char *,4> digits{"thumb","index","middle","ring"};
    for(std::size_t i=0;i<digits.size();++i)for(std::size_t j=i+1;j<digits.size();++j){
      const json ordered={{"contacts",{track(digits[i],.25),track(digits[j],.4)}}};
      const json tolerated={{"contacts",{track(digits[j],.25),track(digits[i],.25+allowance-.001)}}};
      const json inverted={{"contacts",{track(digits[j],.25),track(digits[i],.25+allowance+.001)}}};
      check(schedule::same_hand_geometry_compliant(ordered),"Each ordered digit pair is admissible");
      check(schedule::same_hand_geometry_compliant(tolerated),"Every digit pair shares the vertical allowance");
      check(!schedule::same_hand_geometry_compliant(inverted),"The vertical allowance cannot accumulate across intermediate digits");
    }
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(1000,1);(1000,"+std::string(side=="L"?"2":"3")+");(1000,4);");
    auto prepared=execution::prepare(parsed);json contacts=json::array();
    for(const auto &o:prepared.judgments->objects){
      // Calibrated tablet hand standard places middle outside index on the same hand.
      std::string name=side=="L"?(o.point[0]<0?"L.middle":o.point[0]>1?"R.index":"L.index"):(o.point[0]<0?"L.index":o.point[0]>1?"R.middle":"R.index");
      contacts.push_back({{"id",o.id},{"finger",name},{"startMs",o.time},{"endMs",o.time+8},{"pressSource",o.id},{"sources",{o.id}},
        {"path",{{{"timeMs",o.time},{"point",o.point}},{{"timeMs",o.time+8},{"point",o.point}}}}});
    }
    json middle={{"format","execution-plan/2"},{"contacts",contacts}},thumb=middle;
    for(auto &c:thumb["contacts"])if(c.at("finger")==side+".middle")c["finger"]=side+".thumb";
    auto before=features::measure(parsed,true,nullptr,middle),after=features::measure(parsed,true,nullptr,thumb);
    for(const char *axis:{"burst","endurance","aim","arc","rhythm","coordination","multi","reading"})
      check(std::abs(before.at("features").at(axis).get<double>()-after.at("features").at(axis).get<double>())<1e-10,"Same-geometry same-hand middle/thumb substitution preserves raw formula inputs without collapsing contacts");
    check(after.at("features").at("multi").get<double>()>0,"Thumb does not erase a source-proven third contact");
  }
}
static void frozen_extra_boundary_regressions() {
  auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(0,2);(0,4);(1000,1);"));
  const auto &s=*chart.judgments;json contacts=json::array();
  for(const auto &o:s.objects){std::string finger=o.time==0&&o.point[0]<0?"L.middle":o.time==0&&o.point[0]>1?"R.index":"L.index";
    contacts.push_back({{"id","c"+std::to_string(contacts.size())},{"finger",finger},{"startMs",o.time},{"endMs",o.time+8},
      {"pressSource",o.id},{"sources",{o.id}},{"method","stationary"},{"path",{{{"timeMs",o.time},{"point",o.point}},{{"timeMs",o.time+8},{"point",o.point}}}}});
  }
  json plan={{"format","execution-plan/2"},{"contacts",contacts},{"report",json::object()}};
  // The factory ignores a supplied empty report and derives actual consumption.
  auto boundary=schedule::freeze_extra_boundary(s,plan);auto report=schedule::check(s,plan);
  check(boundary.hasExtras&&boundary.supported,"Fresh three-down necessity authorizes exactly one frozen extra");
  check(report.at("status")=="valid"&&schedule::preserves_extra_boundary(s,boundary,plan,report),"Unchanged complete boundary passes");
  auto moved=plan;for(auto &c:moved["contacts"])if(c.at("finger")=="L.middle")c["path"][0]["point"][0]=c["path"][0]["point"][0].get<double>()+.01;
  auto moved_report=schedule::check(s,moved);check(moved_report.at("status")=="valid","Moving the necessary down within its hitbox is still game legal");
  check(!schedule::preserves_extra_boundary(s,boundary,moved,moved_report),"A legal perturbation cannot alter a frozen extra path");
  auto crossed=plan;for(auto &c:crossed["contacts"])if(c.at("finger")=="L.index")c["finger"]="R.index";else if(c.at("finger")=="R.index")c["finger"]="L.index";
  auto crossed_report=schedule::check(s,crossed);
  check(crossed_report.at("status")=="valid"&&crossed_report.at("judgmentHits")==report.at("judgmentHits"),"Base reorientation keeps the actual game ledger");
  check(!schedule::preserves_extra_boundary(s,boundary,crossed,crossed_report),"Larger same-hand span rejects an otherwise legal base reorientation");
  check(schedule::preserves_extra_boundary(s,boundary,crossed,crossed_report,false),"Legality repair permits geometry increase with identical frozen extra ledger and scope");
  check(!schedule::preserves_extra_boundary(s,boundary,moved,moved_report,false),"Legality repair still rejects changed frozen extra contacts");
  auto optional=plan;for(auto &c:optional["contacts"])if(c.at("startMs")==1000)c["finger"]="L.middle";
  auto optional_report=schedule::check(s,optional);check(optional_report.at("status")=="valid","An optional extra is not itself game-illegal");
  check(!schedule::preserves_extra_boundary(s,boundary,optional,optional_report),"Frozen scope cannot authorize convenient extra work elsewhere");

  auto shadow_chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,700,-.25,-.25,s,0,0,0,none,false);arc(800,1800,-.25,-.25,s,0,0,0,none,false);(1000,1);(1000,3);(1000,4);"));
  const auto &shadow=*shadow_chart.judgments;
  auto make_contact=[](const std::string &id,const std::string &finger,double a,double b,judgment::Point point,json press){
    return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",press},{"sources",json::array()},{"method","explicit"},
      {"path",{{{"timeMs",a},{"point",point}},{{"timeMs",b},{"point",point}}}}};
  };
  json shadow_contacts=json::array({make_contact("controller","L.index",0,1050,{-.25,100/850.},nullptr)});
  for(const auto &o:shadow.objects)if(o.kind=="tap"){
    std::string finger=o.point[0]<0?"L.thumb":o.point[0]>1?"R.middle":"R.index";
    shadow_contacts.push_back(make_contact("down-"+o.id,finger,1000,1008,o.point,o.id));
  }
  json shadow_plan={{"format","execution-plan/2"},{"contacts",shadow_contacts}};
  auto shadow_boundary=schedule::freeze_extra_boundary(shadow,shadow_plan,true);
  check(shadow_boundary.supported&&shadow_boundary.diagnosticOnly,"An unresolved extra policy remains an explicit frozen diagnostic");
  auto changed=shadow_plan;changed["contacts"][0]["endMs"]=950;changed["contacts"][0]["path"].back()["timeMs"]=950;
  auto changed_report=schedule::check(shadow,changed);
  check(!schedule::preserves_extra_boundary(shadow,shadow_boundary,changed,changed_report),"Unscored extra color acquisition cannot change a frozen boundary");
  auto all_other_gates=shadow_boundary;all_other_gates.dye=json::array();
  for(const auto &e:changed_report.at("timelineAudit").at("dye"))if(e.contains("contact")&&all_other_gates.ids.count(e.at("contact")))all_other_gates.dye.push_back(e);
  check(!all_other_gates.dye.empty()&&all_other_gates.dye!=shadow_boundary.dye,"Protected basic release changes the fixed extra color events between score ticks");
  auto updated=changed;updated["report"]=changed_report;
  auto updated_policy=schedule::finger_policy(shadow,updated,shadow_boundary.necessity);
  check(shadow_boundary.policy.at("fingerScopeSupported")==false&&updated_policy.at("fingerScopeSupported")==true,"Releasing a base contact reduces actual peak from four to three without changing auxiliary digit names");
  // Isolate the dye ledger: physical quota admission now genuinely changes
  // after the base release, so align that independent gate in this mock.
  all_other_gates.policy=updated_policy;
  check(schedule::preserves_extra_boundary(shadow,all_other_gates,changed,changed_report),"Contacts,actual extra hits,policy and geometry alone would admit this color-state regression");
}
static void precision_margin_regressions() {
  auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,10,.4,.6,s,1,1,0,none,false);"));
  const auto &s=*chart.judgments;
  json c={{"id","margin-a"},{"finger","L.index"},{"startMs",0},{"endMs",10},{"pressSource",nullptr},{"sources",json::array()},
    {"path",{{{"timeMs",0},{"point",{.5,1.}}},{{"timeMs",10},{"point",{.5,1.}}}}}};
  json p={{"format","execution-plan/2"},{"contacts",{c}}};auto report=schedule::check(s,p);

  json outer;
  {schedule::OuterNominalReplay probe;outer=schedule::check(s,p);}
  check(outer.at("issues").empty()&&outer.at("coverage")==1&&outer.at("warnings").empty(),"An outer path probe uses complete nominal replay without a second T002 margin layer");
  check(schedule::check(s,p).at("issues")==report.at("issues"),"Leaving an outer probe preserves nominal legality");
  auto wrong_hand=p;wrong_hand["contacts"][0]["finger"]="R.index";
  {schedule::OuterNominalReplay probe;auto wrong=schedule::check(s,wrong_hand);check(std::any_of(wrong.at("issues").begin(),wrong.at("issues").end(),[](const json &e){return e.at("rule")=="E007";}),"Nominal outer replay must still enforce blue-left/red-right");}
  check(schedule::endpoint_shifts(20)==std::vector<double>{0}&&schedule::endpoint_shifts(20,false).empty(),"Default repair cannot construct independent late-entry/early-exit compression probes");
  auto tap_chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);"));
  const auto &tap=tap_chart.judgments->objects.front();double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  auto shifted=p;auto &down=shifted["contacts"][0];down["startMs"]=phase;down["endMs"]=phase+8;down["pressSource"]=tap.id;
  down["path"]={{{"timeMs",phase},{"point",tap.point}},{{"timeMs",phase+8},{"point",tap.point}}};
  auto nested=schedule::check(*tap_chart.judgments,shifted);json single;
  {schedule::OuterNominalReplay probe;single=schedule::check(*tap_chart.judgments,shifted);}
  check(nested.at("coverage")==1&&!nested.at("warnings").empty(),"A coherent twenty-ms late Pure down demonstrates the old second twenty-ms margin warning");
  check(single.at("coverage")==1&&single.at("issues").empty()&&single.at("warnings").empty(),"The same already shifted physical down is nominally legal without a nested forty-ms pressure");

  for(double shift:{-phase,phase}){
    auto probe_plan=shifted;double down_time=-3+shift;
    auto &contact=probe_plan["contacts"][0];contact["startMs"]=down_time;contact["endMs"]=down_time+8;
    contact["path"]={{{"timeMs",down_time},{"point",tap.point}},{{"timeMs",down_time+8},{"point",tap.point}}};
    {schedule::OuterNominalReplay scope;auto replay=schedule::check(*tap_chart.judgments,probe_plan);
      check(replay["coverage"]==1&&replay["warnings"].empty(),"A 22ms single-layer timing margin passes both outer phase directions without nested T002");
      {schedule::OuterNominalReplay nested(false);check(schedule::outer_nominal_replay,"Nested disabled scope preserves outer replay mode");}
    }
    check(!schedule::outer_nominal_replay,"Outer replay mode is restored after each probe");
  }

  check(report.at("coverage")==1&&report.at("issues").empty(),"A natively scored stationary shortcut is not a hard margin failure");
  check(std::any_of(report.at("warnings").begin(),report.at("warnings").end(),[](const json &e){return e.at("rule")=="T002";}),"Low-margin control retains its optional precision warning");
  auto renamed=p;renamed["contacts"][0]["id"]="margin-b";
  auto renamed_report=schedule::check(s,renamed);
  check(renamed_report.at("coverage")==1&&renamed_report.at("issues").empty(),"Renaming a contact cannot restore the removed shortcut veto");
  auto missing=p;missing["contacts"]=json::array();auto missing_report=schedule::check(s,missing);
  check(missing_report.at("coverage")==0&&!missing_report.at("issues").empty(),"Removing the shortcut veto must not forgive missing native judgments");

}
static void contact_motion_regressions() {
  auto plan=[](double duration,bool divided=false,bool mirror=false,double shift=0){
    json path=json::array({{{"timeMs",shift},{"point",{mirror?1.:0.,0.}}}});
    if(divided)path.push_back({{"timeMs",shift+duration*.25},{"point",{mirror?.75:.25,0.}}});
    path.push_back({{"timeMs",shift+duration},{"point",{mirror?0.:1.,0.}}});
    return json{{"contacts",{{{"id","motion"},{"finger",mirror?"R.index":"L.index"},{"startMs",shift},{"endMs",shift+duration},{"path",path}}}}};
  };
  auto slow=schedule::measure_contact_motion(plan(1000)).at("allContacts");
  check(std::abs(slow.at("lengthCoordinates").get<double>()-1)<1e-12,"One-coordinate motion length");
  check(std::abs(slow.at("energyCoordinateSquaredPerSecond").get<double>()-1)<1e-12,"One coordinate per second has energy1coordinate squared/second");
  check(std::abs(slow.at("peakSpeedCoordinatesPerSecond").get<double>()-1)<1e-12,"Contact speed has coordinate/second units");
  auto fast=schedule::measure_contact_motion(plan(100)).at("allContacts");
  check(std::abs(fast.at("energyCoordinateSquaredPerSecond").get<double>()-10)<1e-12,"Same route ten times faster has ten times the energy");
  for(auto p:{plan(1000,true),plan(1000,true,true,3000)}){
    auto m=schedule::measure_contact_motion(p).at("allContacts");
    check(std::abs(m.at("energyCoordinateSquaredPerSecond").get<double>()-1)<1e-12,"Collinear subdivision,translation and hand-mirror preserve motion energy");
  }
  double excess=schedule::measure_route_speed_excess(plan(20)),trigger=schedule::route_peak_speed_trigger();
  check(excess>0&&schedule::measure_route_speed_excess(plan(1000))==0,"Time-sensitive proposal ranking penalizes fast travel without penalizing a normal path");
  for(auto p:{plan(20,true),plan(20,true,true,3000)})check(std::abs(schedule::measure_route_speed_excess(p)-excess)<1e-10,"Proposal excess integral is invariant under collinear subdivision, time shift and hand mirror");
  check(schedule::speed_excess_energy(1,20,trigger)>schedule::speed_excess_energy(1,40,trigger),"Same displacement receives a smaller physical penalty when actual movement time is longer");
  check(std::isinf(schedule::speed_excess_energy(1,0,trigger))&&std::isinf(schedule::speed_excess_energy(0,-1,trigger)),"Untimed displacement and reversed time cannot acquire a cheap finite proposal score");
  auto transfer=plan(10);transfer["contacts"][0]["path"].back()["point"]={0.,0.};auto next=transfer["contacts"][0];next["id"]="transfer-next";next["startMs"]=30;next["endMs"]=40;next["path"]={{{"timeMs",30},{"point",{1.,0.}}},{{"timeMs",40},{"point",{1.,0.}}}};transfer["contacts"].push_back(next);
  check(std::abs(schedule::measure_route_speed_excess(transfer)-excess)<1e-10,"Proposal ranking measures actual same-finger free-transfer time, not a nominal press gap");
  auto paused=plan(1500);paused["contacts"][0]["path"][0]["timeMs"]=500;
  json idle_start={{"timeMs",0},{"point",{0.,0.}}};paused["contacts"][0]["path"].insert(paused["contacts"][0]["path"].begin(),idle_start);
  auto pm=schedule::measure_contact_motion(paused).at("allContacts");
  check(std::abs(pm.at("energyCoordinateSquaredPerSecond").get<double>()-1)<1e-12&&pm.at("stationarySeconds")==.5,"A pause is reported separately and does not change moving-route energy");
  auto tiny=plan(1000);tiny["contacts"][0]["path"].back()["point"][0]=1e-9;
  check(schedule::measure_contact_motion(tiny).at("allContacts").at("energyCoordinateSquaredPerSecond").get<double>()>0,"Small positive motion is not erased by a geometric admission epsilon");
  auto duplicate=plan(1000);json same={{"timeMs",0},{"point",{0.,0.}}};duplicate["contacts"][0]["path"].insert(duplicate["contacts"][0]["path"].begin()+1,same);
  check(schedule::measure_contact_motion(duplicate).at("allContacts").at("measurementComplete"),"A zero-distance repeated clock is measurable");
  duplicate["contacts"][0]["path"][1]["point"][0]=.1;
  auto invalid=schedule::measure_contact_motion(duplicate).at("allContacts");
  check(!invalid.at("measurementComplete").get<bool>()&&invalid.at("energyCoordinateSquaredPerSecond").is_null(),"An untimed nonzero jump is not assigned cheap finite energy");
  auto two=plan(1000);auto extra=two.at("contacts")[0];extra["id"]="extra";extra["finger"]="R.middle";two["contacts"].push_back(extra);
  auto breakdown=schedule::measure_contact_motion(two);
  check(breakdown.at("baseIndices").at("energyCoordinateSquaredPerSecond")==1&&breakdown.at("extraFingers").at("energyCoordinateSquaredPerSecond")==1&&breakdown.at("allContacts").at("energyCoordinateSquaredPerSecond")==2,"Necessary/unresolved extra motion remains in a separate raw account");
}
static void source_geometry_regressions() {
    auto chart =
        parse_aff("\xef\xbb\xbf"
                  "AudioOffset:0\r\n-\r\ntiming(0,180,4);timinggroup(noinput){(20,2);};(100,1);"
                  "hold(200,500,3);arc(500,1000,0,1,siso,0,1,0,none,false)[arctap(750)];");
    check(chart["events"].size() == 5, "Event count");
    check(chart["events"][1]["noinput"] == true, "Nested noinput");
    check(chart["events"][4]["taps"][0] == 750, "Sky tap");
    auto a = arc_position(chart["events"][4], 500), b = arc_position(chart["events"][4], 1000);
    check(std::abs(a[0]) < 1e-12 && std::abs(b[0] - 1) < 1e-12, "Arc endpoints");
    rejects([] { parse_aff("AudioOffset:0\n-\ntiming(0,180,4);(10,6);"); });
    rejects([] { parse_aff("AudioOffset:nan\n-\ntiming(0,180,4);"); });
    rejects([] { parse_aff("AudioOffset:0\n-\n(10,1);"); });
    rejects([] { parse_aff("AudioOffset:0\n-\ntiminggroup(noinput){timing(0,180,4);"); });
    auto measured = measure_events(chart);
    check(measured["legalityStatus"] == "not-evaluated", "Must not claim a legal contact plan");
    check(measured["values"].size() == 11, "Measurement duration");
    check(measured["events"].size() == 5, "Events preserved");
    auto negative = measure_events(
        parse_aff("AudioOffset:0\n-\ntiming(-200,180,4);(-150,1);(-50,2);hold(-100,100,3);"));
    check(negative["startMs"] == -200 && negative["values"][0][0] == 1 &&
              negative["values"][1][0] == 1,
          "Negative chart times keep distinct measurement bins");
    auto arc = geometry::make_arc(chart["events"][4]);
    arc.end = arc.time + 99;
    auto short_requests=geometry::requests(arc,100,false);
    check(short_requests.size()==1&&short_requests[0].lo==arc.time,"Short continuation uses the source tick");
    arc.end=arc.time+100;
    auto strict=geometry::requests(arc,100,false);
    check(strict.size()==1&&strict[0].rule=="source-judgment"&&strict[0].hi==arc.end,"Quarter-beat source window at the half-beat boundary");
    auto geometry = geometry::inspect(chart);
    check(geometry["chains"].size() == 1, "Native chain construction");
    check(geometry["contactStateLegality"] == "not-evaluated",
          "Geometric witness cannot prove contact state");
}
static void execution_tail_regressions() {
    auto feasible_tail=schedule::feasible_role_tail_minimum({{100,100},{90,120}},92.7);
    check(feasible_tail&&*feasible_tail==120,"An infeasible cheap-pressure original cannot exclude every W-feasible role candidate");
    check(schedule::feasible_role_tail_minimum({{90,120},{1000,0},{100,100}},92.7)==feasible_tail,"Infeasible additions and order cannot set a feasible tail band");
    check(!schedule::feasible_role_tail_minimum({{100,100}},92.7),"No W-feasible role candidate has no fabricated tail anchor");
}
static void planning_budget_regressions(){
  using namespace schedule;
  WorkOperation independent_work;
  WholePlanningBudget whole;
  auto &window=planning_windows[7];window.limit=2;window.maximum=1;
  {PlanningCandidateBudget candidate(window,planning_chart_seconds,1);planning_checkpoint();}
  {PlanningCandidateBudget candidate(window,planning_chart_seconds,1);planning_checkpoint();}
  bool stopped=false;try{PlanningCandidateBudget candidate(window,planning_chart_seconds,1);}catch(const PlanningBudgetExpired &){stopped=true;}
  check(stopped&&window.states==2,"Joint planning has a shared deterministic window state cap");
  auto saved=planning_chart_seconds;
  {WholePlanningBudget nested;check(planning_windows.empty()&&planning_chart_seconds==0,"Nested solve gets independent planning accounting");}
  check(planning_windows.at(7).states==2&&planning_chart_seconds==saved,"Nested solve restores outer planning budget");
  auto prior=planning_deadline;planning_deadline=std::chrono::steady_clock::time_point::min();
  stopped=false;try{planning_checkpoint();}catch(const PlanningBudgetExpired &){stopped=true;}
  planning_deadline=prior;check(stopped,"An expired emergency deadline rejects the joint candidate without admitting a partial result");
  window.states=0;window.seconds=0;planning_chart_seconds=1;
  stopped=false;try{PlanningCandidateBudget candidate(window,planning_chart_seconds,1);}catch(const PlanningBudgetExpired &){stopped=true;}
  check(stopped&&window.states==0,"The chart emergency time cap rejects new work before consuming a deterministic state");
}
bool sprint3_multi_finger_regressions();
int main(int argc,char **argv) {
  try {
    if(argc==2&&std::string(argv[1])=="--prefix-replay"){prefix_replay_regressions();std::cout<<"native prefix replay: passed\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--eda-signoff"){signoff_regressions();std::cout<<"native EDA Signoff: passed\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--eda-pnr"){pnr_regressions();std::cout<<"native EDA PnR: passed\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--eda-eco"){eco_closure_regressions();std::cout<<"native EDA ECO: passed\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--eda-eco-components"){eco_closure_regressions(true);std::cout<<"native EDA ECO components: passed\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--eda-synthesis"){action_synthesis_regressions();phrase_macro_regressions();std::cout<<"native EDA synthesis: passed\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--eda-oracle"){
      drc_oracle_regressions();
      std::cout<<"native EDA oracle: passed\n";
      return 0;
    }
    bool group_failure=false;
    auto run_group=[&](const char *name,auto function){try{function();}catch(const std::exception &e){group_failure=true;std::cerr<<"GROUP FAIL "<<name<<": "<<e.what()<<'\n';}};
    const bool resume_core=argc==2&&std::string(argv[1])=="--resume-native-core";
    if(!resume_core){
    run_group("action_synthesis_regressions",[&]{schedule::WorkOperation independent;action_synthesis_regressions();});
    run_group("phrase_macro_regressions",[&]{schedule::WorkOperation independent;phrase_macro_regressions();});
    run_group("pnr_regressions",[&]{schedule::WorkOperation independent;pnr_regressions();});
    run_group("drc_oracle_regressions",[&]{drc_oracle_regressions();});
    run_group("prefix_replay_regressions",[&]{prefix_replay_regressions();});
    run_group("sprint3_multi_finger_regressions",[&]{sprint3_multi_finger_regressions();});
    }
    if(argc==2&&std::string(argv[1])=="--joint-planner"){
      run_group("joint_planner_regressions",[&]{joint_planner_regressions();});
      std::cout<<"native joint planner: passed\n";
      return group_failure?1:0;
    }
    if(argc==2&&std::string(argv[1])=="--execution-judgment"){
      planning_budget_regressions();
      sprint2c_regressions();
    discrete_mirror_regressions();
      arc_acquisition_regressions();
      multi_contact_regressions();
      frozen_extra_boundary_regressions();
      precision_margin_regressions();
      contact_motion_regressions();
      multi_finger_certificate_regressions();
      thumb_identity_regressions();
      source_geometry_regressions();
      execution_tail_regressions();
      run_group("region_macro_regressions",[&]{region_macro_regressions();});
      run_group("joint_planner_regressions",[&]{joint_planner_regressions();});
      run_group("trajectory_refinement_regressions",[&]{trajectory_refinement_regressions();});
      std::cout<<(group_failure?"native execution/judgment: failed\n":"native execution/judgment: passed\n");
      return group_failure?1:0;
    }
    sprint2c_regressions();
    discrete_mirror_regressions();
    arc_acquisition_regressions();
    run_group("region_macro_regressions",[&]{region_macro_regressions();});
    run_group("joint_planner_regressions",[&]{joint_planner_regressions();});
    run_group("trajectory_refinement_regressions",[&]{trajectory_refinement_regressions();});
    std::vector<int> fingers{0,2,1,3};
    std::vector<geometry::Point> slow{{0,0},{.1,0},{0,0},{0,0}},fast_other=slow;
    fast_other[2]=fast_other[3]={5,0};
    double independent=mechanics::independent_motion_rate(fingers,slow);
    check(independent>0,"A moving finger against its same-hand anchor has independent demand");
    check(std::abs(mechanics::independent_motion_rate(fingers,fast_other)-independent)<1e-12,"Other-hand common speed cannot inflate independent demand");
    check(mechanics::independent_motion_rate(fingers,{{1,0},{1,0},{-1,0},{-1,0}})==0,"Opposite hand translations have no same-hand independence");
    slow[1]={.2,0};check(mechanics::independent_motion_rate(fingers,slow)>independent,"Same-pair speed raises independent demand");
    check(mechanics::independent_motion_rate({0,2},{{0,0},{1,0}})==0,"Two contacts do not invent extra-finger demand");
    multi_contact_regressions();
    frozen_extra_boundary_regressions();
    precision_margin_regressions();
    contact_motion_regressions();
    multi_finger_certificate_regressions();
    thumb_identity_regressions();
    execution_tail_regressions();
    source_geometry_regressions();
    json refs = json::object(), features = json::object();
    for (auto &axis : axes) {
      refs[axis] = 10;
      features[axis] = 5;
    }
    json low = {{"reference", refs}, {"components", json::array()}, {"parameters", {7., 2.}}};
    low["definition"] =
        json::array({{{"axis", 0}, {"feature", "burst"}, {"start", 0}, {"end", nullptr}}});
    json model = {{"modelVersion", "test"}};
    model["predictor"] = {{"method", "simple-additive"}, {"lowModel", low}};
    auto scored = score_record({{"features", features}}, model);
    double expected = 7 + 2 * std::log1p(5) / std::log1p(10);
    check(std::abs(scored["estimate"].get<double>() - expected) < 1e-12, "Score formula");
    check(std::abs(scored["contributions"]["burst"].get<double>() +
                   scored["scoreOffset"].get<double>() - expected) < 1e-12,
          "Contribution reconciliation");
    auto missing = features;
    missing.erase("aim");
    rejects([&] { score_record({{"features", missing}}, model); });
    // Difficulty metadata and manual reading labels survive repeated imports.
    auto fixture_root = fs::temp_directory_path() /
        ("arcaea-import-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(fixture_root / "corpus/songs/fixture");
    atomic_write(fixture_root / "corpus/songs/fixture/fixture_2.aff",
                 "AudioOffset:0\n-\ntiming(0,180,4);(0,1);(100,2);");
    atomic_write(fixture_root / "corpus/songlist/songlist",
        R"({"songs":[{"id":"fixture","title_localized":{"en":"Fixture"},"side":0,"bg":"base_light","difficulties":[{"ratingClass":2,"rating":9,"side":1,"bg":"base_conflict"}]}]})");
    atomic_write(fixture_root / "catalog.json",
        R"([{"song_id":"fixture","difficulty":"future","constant":9.0}])");
    {
      Store library(":memory:");
      library.import_library(fixture_root / "corpus", fixture_root / "catalog.json");
      auto item = library.chart("fixture:future").at("metadata");
      check(item.at("visualContext").at("readingClass") == "dark", "Difficulty background wins");
      item["visualContext"] = {{"readingClass", "light"}, {"source", "manual"}};
      library.put_chart(item);
      library.import_library(fixture_root / "corpus", fixture_root / "catalog.json");
      check(library.charts()[0].at("visualContext").at("readingClass") == "light",
            "Reimport must preserve manual background");
    }
    fs::remove_all(fixture_root);
    Store db(":memory:");
    std::promise<void> entered, release;
    auto entered_future = entered.get_future(), release_future = release.get_future();
    std::thread writer([&] {
      db.transaction([&] {
        db.execute("INSERT INTO settings VALUES('transaction-owner','committed')");
        entered.set_value();
        release_future.wait();
      });
    });
    entered_future.wait();
    auto concurrent = std::async(std::launch::async, [&] {
      db.execute("INSERT INTO settings VALUES('transaction-other','committed')");
    });
    bool isolated =
        concurrent.wait_for(std::chrono::milliseconds(20)) == std::future_status::timeout;
    release.set_value();
    writer.join();
    concurrent.get();
    check(isolated, "Transaction must exclude other connection users until commit");
    rejects([&] {
      db.transaction([&] {
        db.execute("INSERT INTO settings VALUES('rolled-back','never-visible')");
        throw std::runtime_error("rollback fixture");
      });
    });
    check(db.query("SELECT * FROM settings WHERE key='rolled-back'").empty(),
          "Transaction rollback");

    auto job = db.create_job("extract", {});
    check(job["status"] == "queued", "Job creation");
    db.update_job(job["id"], "completed", {{"done", 1}});
    check(db.job(job["id"])["progress"]["done"] == 1, "Job completion");
    db.save_draft("client", {{"revision", 2}, {"text", "new"}});
    db.save_draft("client", {{"revision", 1}, {"text", "old"}});
    check(db.get_draft("client")["text"] == "new", "Stale draft cannot overwrite");
    db.execute("INSERT INTO annotation_tasks VALUES(?,?,?,?,0)",
               {"task", "burst", "aspects/1", "{}"});
    db.annotate({{"taskId", "task"}, {"definitionVersion", "aspects/1"}, {"answer", "left"}});
    db.annotate({{"taskId", "task"}, {"definitionVersion", "aspects/1"}, {"answer", "tie"}});
    check(db.annotations().size() == 1 && db.annotations()[0]["revision"] == 2,
          "Annotation history");
    rejects([&] {
      db.annotate({{"taskId", "task"}, {"definitionVersion", "wrong"}, {"answer", "left"}});
    });
    sprint3_dye_cases();
    std::cout << (group_failure?"native core: failed\n":"native core: passed\n");
    return group_failure?1:0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
