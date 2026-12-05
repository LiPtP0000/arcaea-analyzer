#include "signoff_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/robustness.hpp"
#include <stdexcept>
void signoff_regressions(){
 using namespace arcaea;using namespace schedule::eda;auto require=[](bool x,const char *m){if(!x)throw std::runtime_error(m);};
 judgment::Source s(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(1000,1);"));auto point=s.target(s.objects.front(),1000);
 json c={{"id","actual"},{"finger","L.index"},{"startMs",1000},{"endMs",1010},{"path",json::array({{{"timeMs",1000},{"point",point}},{{"timeMs",1010},{"point",point}}})}};
 json p={{"format","execution-plan/2"},{"contacts",json::array({c})},{"report",{{"passed",true}}},{"signoff",{{"passed",true}}}};
 auto report=signoff(s,p);require(report.at("complete").get<bool>()&&report.at("actualScenarios")==2,"Signoff needs exactly original and mirror unperturbed replays");
 if(!report.at("passed").get<bool>())throw std::runtime_error(report.dump());
 auto forged=p;for(auto &k:forged["contacts"][0]["path"])k["point"]={10,10};
 require(!signoff(s,forged).at("passed").get<bool>(),"Forged producer pass authorized an absent physical input");
 p["contacts"][0]["sources"]={"forged"};p["contacts"][0]["pressSource"]="forged";
 auto labeled=signoff(s,p),unlabeled=report;labeled.erase("timing");unlabeled.erase("timing");
 require(labeled==unlabeled,"Explanatory labels altered independent signoff");
 p["contacts"][0]["finger"]="L.thumb";require(!signoff(s,p).at("passed").get<bool>(),"An unauthorized extra Finger passed signoff");
 p["contacts"][0]["path"][0]["point"][0]=nullptr;require(!signoff(s,p).at("complete").get<bool>(),"Malformed path claimed a complete signoff");
 auto edge=json{{"format","execution-plan/2"},{"contacts",{c}}};
 for(auto &k:edge["contacts"][0]["path"])k["point"][0]=point[0]+.249;
 auto nominal=signoff(s,edge,{{"includeRobustnessDiagnostics",true}});
 require(nominal.at("passed").get<bool>()&&nominal.at("softwareAccepted").get<bool>(),"A legal unperturbed edge hit was vetoed by robustness");
 require(nominal.at("robustnessDiagnostics").at("complete").get<bool>()&&!nominal.at("robustnessDiagnostics").at("passed").get<bool>(),"Optional failing fixed probes were lost or made mandatory");
 {
  schedule::NominalAcceptanceScope production;
  require(schedule::coherent_offsets().empty()&&schedule::endpoint_shifts(30)==std::vector<double>{0.},
    "Production repair retained a perturbation veto behind nominal Signoff");
  auto explicit_diagnostic=signoff(s,edge,{{"includeRobustnessDiagnostics",true}});
  require(explicit_diagnostic.at("passed").get<bool>()&&explicit_diagnostic.at("robustnessDiagnostics").at("complete").get<bool>()&&
    !explicit_diagnostic.at("robustnessDiagnostics").at("passed").get<bool>(),
    "Explicit robustness diagnostics disappeared inside nominal production scope");
  require(schedule::nominal_acceptance_only&&schedule::coherent_offsets().empty(),"Optional diagnostics leaked into later production admission");
 }
 judgment::Source fast(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(1000,1);(1010,4);"));
 auto d=c;d["id"]="second";d["startMs"]=1010;d["endMs"]=1011;d["path"]={{{"timeMs",1010},{"point",{1.25,0}}},{{"timeMs",1011},{"point",{1.25,0}}}};
 auto first=c;first["endMs"]=1001;first["path"][1]["timeMs"]=1001;
 auto yellow=signoff(fast,{{"format","execution-plan/2"},{"contacts",{first,d}}});
 require(!yellow.at("passed").get<bool>()&&!yellow.at("scenarios")[0].at("motion").at("yellowLineClear").get<bool>(),"The nominal protocol stopped enforcing existing motion yellow lines");
}
