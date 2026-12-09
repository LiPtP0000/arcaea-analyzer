#include "signoff_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/posture_eco.hpp"
#include "arcaea/execution/eda/red_clear_checkpoint.hpp"
#include "arcaea/execution/hand_posture.hpp"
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
 auto quick=json{{"format","execution-plan/2"},{"contacts",{first,d}}};
 RedClearCheckpoint retained;
 require(retained.observe(quick,yellow),"A dual-red route with motion yellows must be retained");
 quick["contacts"][1]["finger"]="R.index";
 const auto cleared=signoff(fast,quick);
 auto one_red=cleared;
 one_red["passed"]=false;
 one_red["scenarios"][1]["redLineClear"]=false;
 require(!retained.observe(quick,one_red),"A cleaner original-only route must not replace the checkpoint");
 require(cleared.at("passed")==true&&retained.observe(quick,cleared)&&
   !retained.observe(quick,yellow),"A worse yellow candidate must not replace a clean checkpoint");
 json resumed=json::object();
 retained.restore(resumed);
 require(resumed.at("contacts")==quick.at("contacts")&&resumed.at("softwareAccepted")==true,
   "The checkpoint must preserve its independently verified physical contacts");
 // Three real simultaneous downs authorize the extra contact. The same
 // paths below/above the pose allowance exercise independent classification.
 judgment::Source chord(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(1000,1);(1000,2);(1000,4);"));
 auto pose=json{{"format","execution-plan/2"},{"contacts",json::array()}};
 const std::array<const char*,3> digits{"L.thumb","L.index","R.index"};
 for(std::size_t i=0;i<digits.size();++i){
   auto contact=c;
   contact["id"]="pose-"+std::to_string(i);
   contact["finger"]=digits[i];
   for(auto &k:contact["path"])k["point"]=chord.target(chord.objects[i],1000);
   pose["contacts"].push_back(std::move(contact));
 }
 const auto set_thumb_height=[&](double y){
   for(auto &k:pose["contacts"][0]["path"])k["point"][1]=y;
 };
 set_thumb_height(.025);
 require(signoff(chord,pose).at("passed")==true,"A sub-five-percent thumb inversion triggered a yellow");
 set_thumb_height(.045);
 const auto above=signoff(chord,pose);
 require(above.at("passed")==false,"A significant thumb inversion passed final signoff");
 for(const auto &view:above.at("scenarios")){
   const auto &motion=view.at("motion");
   require(view.at("redLineClear")==true&&motion.at("kinematicYellowLineClear")==true&&
     motion.at("handPostureYellowCount")==1&&motion.at("yellowEvents")[0].at("kind")=="thumb-above-index",
     "Thumb inversion must be a posture yellow in each orientation");
 }

 pose["signoff"]=above;
 repair_thumb_index_posture(chord,pose,json::object());
 require(pose.at("signoff").at("passed")==true&&pose.at("handPostureEco").at("committed").size()==1&&
   pose.at("contacts")[0].at("finger")=="L.index"&&pose.at("contacts")[1].at("finger")=="L.thumb",
   "A same-hand reversal must be repairable without losing any chord input");

 judgment::Source weave(parse_aff(
   "AudioOffset:0\n-\ntiming(0,150,4);"
   "arc(1000,2000,.2,.8,s,.2,.6,0,none,false);"
   "arc(1000,2000,.8,.2,s,.6,.2,1,none,false);"));
 json crossing={{"contacts",json::array()}},evidence={{"judgmentHits",json::array()}};
 for(std::size_t i=0;i<weave.arc_objects.size();++i){
   const auto &arc=weave.objects[weave.arc_objects[i]];
   const auto id="weave-"+std::to_string(i);
   crossing["contacts"].push_back({{"id",id},{"finger",i?"L.thumb":"L.index"},
     {"startMs",arc.time},{"endMs",arc.end},{"sources",{arc.id}},{"path",{
       {{"timeMs",arc.time},{"point",weave.target(arc,arc.time)}},
       {{"timeMs",arc.end},{"point",weave.target(arc,arc.end)}}}}});
   evidence["judgmentHits"].push_back({{"contact",id},{"source",arc.id}});
 }
 require(schedule::thumb_index_yellows(weave,crossing,evidence).empty(),
   "A witnessed vertical weave must receive the fifty-percent tolerance");
 evidence["judgmentHits"].erase(evidence["judgmentHits"].begin());
 require(!schedule::thumb_index_yellows(weave,crossing,evidence).empty(),
   "A claimed Arc duty cannot activate the weave allowance without two actual witnesses");

}
