#pragma once
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

static void sprint3_dye_cases(){
  using namespace arcaea;
  using judgment::Point;
  auto require=[](bool value,const char *why){if(!value)throw std::runtime_error(why);};
  auto contact=[](const char *id,const char *finger,double a,double b,Point p){return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",nullptr},{"sources",json::array()},{"path",{{{"timeMs",a},{"point",p}},{{"timeMs",b},{"point",p}}}}};};
  for(bool mirror:{false,true}){
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.3,.3,s,1,1,0,none,false);arc(0,1000,.65,.65,s,1,1,1,none,false);");
    if(mirror)for(auto &e:parsed["events"])if(e["kind"]=="arc"){e["x0"]=1-e["x0"].get<double>();e["x1"]=1-e["x1"].get<double>();e["color"]=1-e["color"].get<int>();}
    auto chart=execution::prepare(parsed,false);auto &s=*chart.judgments;
    json p={{"format","execution-plan/2"},{"contacts",{contact("a",mirror?"R.index":"L.index",-300,1100,{.5,5.5/8.5}),contact("b",mirror?"L.index":"R.index",-300,1100,{.5,5.5/8.5})}}};
    p["report"]=schedule::check(s,p);
    require(p["report"]["issues"].empty()&&p["report"]["timelineAudit"]["ambiguities"].empty(),"Matching hands in a shared dual-color box acquire their own colors cleanly");
  }
  {
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.2,s,1,1,0,none,false);arc(500,1000,1,1,s,1,1,1,none,false);"),false);auto &s=*chart.judgments;
    auto wrong=contact("early","R.index",-200,1100,{.4,5.5/8.5});
    wrong["path"]={{{"timeMs",-200},{"point",{.4,5.5/8.5}}},{{"timeMs",0},{"point",{.4,5.5/8.5}}},{{"timeMs",500},{"point",{1.,5.5/8.5}}},{{"timeMs",1100},{"point",{1.,5.5/8.5}}}};
    json p={{"format","execution-plan/2"},{"contacts",{contact("proper","L.index",100,1100,{.2,5.5/8.5}),wrong}}};
    p["report"]=schedule::check(s,p);
    const auto &dye=p["report"]["timelineAudit"]["dye"];
    require(std::any_of(dye.begin(),dye.end(),[](const json &e){return e["kind"]=="acquire"&&e["contact"]=="early"&&e["color"]==0;}),"Cascade fixture starts with actual wrong-hand acquisition");
    require(std::none_of(p["report"]["issues"].begin(),p["report"]["issues"].end(),[](const json &e){return e["rule"]=="E007";}),"Only the resulting blocked judgment is a defect in this fixture");
    require(std::any_of(p["report"]["issues"].begin(),p["report"]["issues"].end(),[](const json &e){return e["rule"]=="E006";}),"Cascade fixture must contain a dye-blocked judgment");
    auto fixed=schedule::eda::legalize_layout_seed(s,p,{{"maximumLegalitySeconds",30.}});
    require(fixed["report"]["issues"].empty()&&fixed["report"]["timelineAudit"]["ambiguities"].empty(),"Removing the causal acquisition recovers the dye-blocked judgments");
  }
  {
    auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(500,501,0,0,s,1,1,0,none,true)[arctap(500)];(500,4);"),false);auto &s=*chart.judgments;
    json p={{"format","execution-plan/2"},{"contacts",{contact("carry","L.index",0,1000,{0,5.5/8.5}),contact("down","R.index",500,508,{0,5.5/8.5})}}};
    for(const auto &o:s.objects)if(o.kind=="sky"){p["contacts"][1]["pressSource"]=o.id;p["contacts"][1]["sources"]={o.id};}
    p["report"]=schedule::check(s,p);require(!p["report"]["issues"].empty(),"Exchange fixture starts with a missing down");
    auto fixed=schedule::eda::legalize_layout_seed(s,p,{{"maximumLegalitySeconds",30.}});
    require(fixed["report"]["issues"].empty(),"A carried Sky and a free Tap require two actual downs");
  }
}
