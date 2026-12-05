#include "arcaea/execution/robustness.hpp"
#include "drc_oracle_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include <stdexcept>

void drc_oracle_regressions(){
  using namespace arcaea;
  auto require=[](bool ok,const char *message){if(!ok)throw std::runtime_error(message);};
  // A low-margin stationary realization can be natively correct. Optional
  // margin diagnostics must not turn that realization into a hard failure.
  {
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,10,.4,.6,s,1,1,0,none,false);"));
    auto point=source.target(source.objects.front(),5);
    json c={{"id","short-control"},{"finger","L.index"},{"startMs",0},{"endMs",10},
      {"pressSource",nullptr},{"sources",json::array()},
      {"path",json::array({{{"timeMs",0},{"point",point}},{{"timeMs",10},{"point",point}}})}};
    json plan={{"format","execution-plan/2"},{"contacts",json::array({c})}};
    schedule::eda::DrcOracle oracle(source);
    auto report=oracle.assess(plan);
    require(!source.ticks.empty()&&report.at("coverage")==1.&&report.at("issues").empty(),"Low perturbation margin rejected a natively correct stationary control");
    bool risk=false;for(const auto &warning:report.at("warnings"))risk|=warning.at("rule")=="T002";
    require(risk,"Optional margin diagnostics lost the low-margin witness");
    auto wrong=plan;wrong["contacts"][0]["finger"]="R.index";
    auto wrong_report=oracle.assess(wrong);bool hand=false;
    for(const auto &issue:wrong_report.at("issues"))hand|=issue.at("rule")=="E007";
    require(hand,"Removing a margin veto waived actual Arc hand responsibility");
    auto empty=plan;empty["contacts"]=json::array();
    auto missing=oracle.assess(empty);
    require(missing.at("coverage")==0.&&!missing.at("issues").empty(),"Removing a margin veto waived actual missed judgments");
  }
  for(const auto &notes:{"(0,1);", "hold(0,1000,1);",
      "arc(0,1000,.5,.5,s,1,1,0,none,false);",
      "arc(0,1000,.4,.4,s,1,1,0,none,false);arc(0,1000,.6,.6,s,1,1,1,none,false);",
      "timinggroup(noinput){arc(0,1000,.5,.5,s,1,1,1,none,false);};arc(0,1000,.5,.5,s,1,1,0,none,false);"}){
    judgment::Source source(parse_aff(std::string("AudioOffset:0\n-\ntiming(0,150,4);")+notes));
    const auto &o=source.objects.front();
    auto point=source.target(o,0);
    json records=json::array({{{"id","actual"},{"finger","L.index"},{"startMs",0},{"endMs",1100},
      {"pressSource",nullptr},{"sources",json::array()},
      {"path",json::array({{{"timeMs",0},{"point",point}},{{"timeMs",1100},{"point",point}}})}}});
    std::vector<const json*> contacts{&records[0]};
    schedule::eda::DrcOracle oracle(source);
    auto plain=schedule::replay_timeline(source,contacts);
    auto observed=oracle.observe(contacts);
    require(plain==observed.report,"Observer changed native replay ledger");
    require(observed.frames>0,"Observer never saw a native frame");
    require(&oracle.techfile().judgment_rules()==&judgment::definition("judgment"),"Techfile copied rule truth");
    records[0]["sources"]={"forged"};
    auto changed=oracle.observe(contacts);
    require(changed.report["physicalInputConsumptions"]==plain["physicalInputConsumptions"],"Labels changed physical consumption");
    require(changed.report["dye"]==plain["dye"],"Labels changed native dye");
    require(changed.support.size()==observed.support.size(),"Labels changed eligible physical support");
    require(oracle.observe({}).report==schedule::replay_timeline(source,{}),"Empty observer changed missing judgments");
  }
  // A real state trace must retain activation, cooldown and down/up boundaries.
  for(const auto &notes:{"hold(0,1000,1);","arc(0,2000,.5,.5,s,1,1,0,none,false);"}){
    judgment::Source source(parse_aff(std::string("AudioOffset:0\n-\ntiming(0,150,4);")+notes));
    json contact={{"id","stateful"},{"finger","L.index"},{"startMs",0},{"endMs",2100},{"pressSource",nullptr},{"sources",json::array()},
      {"path",json::array({{{"timeMs",0},{"point",{2.,0.}}},{{"timeMs",200},{"point",{.5,5.5/8.5}}},{{"timeMs",2100},{"point",{.5,5.5/8.5}}}})}};
    json plan={{"contacts",json::array({contact})}};
    schedule::eda::SupportTrace trace(source,plan);
    require(!trace.eligible(0,plan["contacts"][0],2200),"Ended contact supplied support");
    require(!trace.eligible(0,plan["contacts"][0],-10),"Future contact supplied support");
    if(source.objects.front().kind=="hold")require(!trace.eligible(0,plan["contacts"][0],300),"Unactivated Hold supplied support");
  }

  {
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,2000,.5,.5,s,1,1,0,none,false);"));
    auto contact=[](const char *id,const char *finger,double down,double up){return json{{"id",id},{"finger",finger},{"startMs",down},{"endMs",up},{"pressSource",nullptr},{"sources",{"fake"}},
      {"path",json::array({{{"timeMs",down},{"point",{.5,5.5/8.5}}},{{"timeMs",up},{"point",{.5,5.5/8.5}}}})}};};
    json plan={{"contacts",json::array({contact("donor","L.index",0,400),contact("cooling","L.thumb",500,1300)})}};
    schedule::eda::SupportTrace trace(source,plan);
    require(!trace.eligible(0,plan["contacts"][1],600,false),"A cooling color supplied geometric-only support");
    require(!trace.eligible(0,plan["contacts"][0],1900),"Expired tick window supplied support");
    json wrong={{"contacts",json::array({contact("wrong","R.index",0,2100)})}};
    schedule::eda::SupportTrace wrong_trace(source,wrong);
    require(!wrong_trace.eligible(0,wrong["contacts"][0],200),"Illegal hand supplied responsibility support");
    auto failed=schedule::failing_touch_area_witnesses(source,wrong,wrong_trace.native_report());
    require(!failed.empty()&&failed.front().contains("nativeColorReleased")&&failed.front().at("contact")=="wrong","Failure proposal retains a fresh native consumer/release diagnostic even without eligible support");
    json empty={{"contacts",json::array()}};schedule::eda::SupportTrace empty_trace(source,empty);
    require(!empty_trace.best(0,.1).eligible,"An absent physical contact supplied support");
  }

  {
    judgment::Source original(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);hold(200,1200,2);arc(200,1200,.3,.8,s,1,1,0,none,false);timinggroup(noinput){arc(200,1200,.3,.8,s,1,1,1,none,false);};"));
    auto design=schedule::eda::elaborate(original);
    require(&design.source()!=&original&&design.source().serialize()==original.serialize(),"Elaboration owns native state without changing obligations");
    require(design.input_duties().size()==2,"NoInput Arc did not create a physical input duty");
    for(const auto &o:design.source().objects)for(double t:{o.time,(o.time+o.end)/2,o.end})
      for(judgment::Point p:std::vector<judgment::Point>{{-.5,-100},{.5,100},{o.point[0]-.25,0},{o.point[0]+.25,0}})
        require(design.source().region(o,t).contains(p)==original.accepts(original.objects[&o-design.source().objects.data()],p,t),"Native region changed strict or unbounded acceptance");
    auto other=schedule::eda::elaborate(original);
    require(&design.source()!=&other.source(),"Independent elaborations share no Source-owned replay cache");
  }

}
