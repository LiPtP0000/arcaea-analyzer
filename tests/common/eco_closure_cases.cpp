#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "eco_closure_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/eco_closure.hpp"
#include <stdexcept>
void eco_closure_regressions(){
 using namespace arcaea;using namespace schedule::eda;
 auto require=[](bool ok,const char *why){if(!ok)throw std::runtime_error(why);};
 judgment::Source s(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(1000,4);"));auto design=elaborate(s);
 auto contact=[](const char *id,const char *finger,double down,double x){return json{{"id",id},{"finger",finger},{"sources",json::array()},{"pressSource",nullptr},{"startMs",down},{"endMs",down+10},{"path",json::array({{{"timeMs",down},{"point",{x,0}}},{{"timeMs",down+10},{"point",{x,0}}}})}};};
 json plan={{"format","execution-plan/2"},{"contacts",json::array({contact("left","L.index",0,s.target(s.objects[0],0)[0]),contact("right","R.index",1000,s.target(s.objects[1],1000)[0])})}};
 std::vector<EcoWindow> write{{"left","L.index",0,10},{"right","R.index",1000,1010}};
 auto cone=derive_eco_cone(design,plan,write);
 require(cone.components.size()==2,"Independent opposite-hand input duties must remain separate");
 auto wider=derive_eco_cone(design,plan,write,10000);
 require(cone.describe()["write"]==wider.describe()["write"],"Preparation grew write permissions");
 auto proposed=plan;for(auto &k:proposed["contacts"][0]["path"])k["point"][0]=s.target(s.objects[0],0)[0]+.02;
 for(auto &k:proposed["contacts"][1]["path"])k["point"][0]=2.;
 auto committed=commit_eco_components(design,plan,proposed,cone);
 if(committed.committed!=1)throw std::runtime_error(cone.describe().dump()+committed.components.dump());
 require(committed.committed==1&&committed.layout["contacts"][0]==proposed["contacts"][0]&&committed.layout["contacts"][1]==plan["contacts"][1],"A rejected independent component discarded an admitted repair");
 plan["contacts"][1]["finger"]="L.index";
 require(derive_eco_cone(design,plan,write).components.size()==1,"Same-Finger state and transfer must not split");
 LayoutSeed seed;seed.physical_layout=plan;seed.drc_assessment={{"forged",true}};PnrBudget budget;budget.maximum_states=2;
 auto eco=repair_layout_seed(design,synthesize_macros(design),seed,write,budget);
 require(eco.seed.drc_assessment.contains("coverage")&&!eco.seed.drc_assessment.contains("forged"),"ECO trusted a producer assessment");
 require(!eco.attempts.empty(),"Invalid seed returned no searchable or unsupported reason");
 auto unknown=derive_eco_cone(design,plan,{{"unknown","R.thumb",0,100}});
 require(unknown.status==ConeStatus::NeedsWiderCone,"Unknown extra Finger gained write permission");
 require(derive_eco_cone(design,plan,{}).status==ConeStatus::Unsupported,"Empty authorization accepted");
}
