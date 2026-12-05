#include "drc_oracle_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include <stdexcept>

void drc_oracle_regressions(){
  using namespace arcaea;
  auto require=[](bool ok,const char *message){if(!ok)throw std::runtime_error(message);};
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
}
