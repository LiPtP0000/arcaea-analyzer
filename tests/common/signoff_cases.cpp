#include "signoff_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include <stdexcept>
void signoff_regressions(){
 using namespace arcaea;using namespace schedule::eda;auto require=[](bool x,const char *m){if(!x)throw std::runtime_error(m);};
 judgment::Source s(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(1000,1);"));auto point=s.target(s.objects.front(),1000);
 json c={{"id","actual"},{"finger","L.index"},{"startMs",1000},{"endMs",1010},{"path",json::array({{{"timeMs",1000},{"point",point}},{{"timeMs",1010},{"point",point}}})}};
 json p={{"format","execution-plan/2"},{"contacts",json::array({c})},{"report",{{"passed",true}}},{"signoff",{{"passed",true}}}};
 auto report=signoff(s,p);require(report.at("complete").get<bool>()&&report.at("actualScenarios")==14,"One actual domain needs 14 complete scenarios");
 if(!report.at("passed").get<bool>())throw std::runtime_error(report.dump());
 auto forged=p;for(auto &k:forged["contacts"][0]["path"])k["point"]={10,10};
 require(!signoff(s,forged).at("passed").get<bool>(),"Forged producer pass authorized an absent physical input");
 p["contacts"][0]["sources"]={"forged"};p["contacts"][0]["pressSource"]="forged";
 require(signoff(s,p)==report,"Explanatory labels altered independent signoff");
 p["contacts"][0]["finger"]="L.thumb";require(!signoff(s,p).at("passed").get<bool>(),"An unauthorized extra Finger passed signoff");
 p["contacts"][0]["path"][0]["point"][0]=nullptr;require(!signoff(s,p).at("complete").get<bool>(),"Malformed path claimed a complete signoff");
}
