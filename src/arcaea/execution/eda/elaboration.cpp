#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/techfile.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include <utility>
namespace arcaea::schedule::eda {
DesignSpec::DesignSpec(std::shared_ptr<const judgment::Source> source,std::vector<InputDuty> inputs,
    std::vector<ArcResponsibilityFact> facts,Necessity grants,json tools,json profile,rates::View projection):
  source_(std::move(source)),input_duties_(std::move(inputs)),responsibility_facts_(std::move(facts)),
  grants_(std::move(grants)),tools_(std::move(tools)),profile_(std::move(profile)),projection_(std::move(projection)){}
DesignSpec elaborate(const judgment::Source &input,const json &tools){
  auto source=std::make_shared<const judgment::Source>(input.input());
  MotionFrame frame(*source);
  std::vector<InputDuty> duties;std::vector<ArcResponsibilityFact> facts;
  for(std::size_t i=0;i<source->objects.size();++i){const auto &o=source->objects[i];
    if(o.kind=="tap"||o.kind=="sky"||o.kind=="hold")
      duties.push_back({i,o.kind!="hold",o.kind=="hold",o.ticks});
    if(o.kind=="arc"||o.auxiliary)facts.push_back({i,int(o.arc.color),required_arc_hand(int(o.arc.color)),o.auxiliary});
  }
  // Validate Tool facts independently of any PnR output. No failed layout can
  // add a grant or turn an unknown Tool into a supported one.
  auto validated=validated_technique_invocations(*source,tools);
  SolveToolScope tool_scope(*source,explicit_tool_request(validated));
  auto grants=derive_finger_grants(*source);
  auto profile=TechfileView{}.execution_rules().at("profile");
  auto projection=rates::view(source->input());
  return DesignSpec(std::move(source),std::move(duties),std::move(facts),std::move(grants),
    std::move(validated),std::move(profile),std::move(projection));
}
}
