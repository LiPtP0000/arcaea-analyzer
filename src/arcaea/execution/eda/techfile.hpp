#pragma once
#include "arcaea/judgment/source.hpp"
#include "arcaea/execution/eda/finger_grants.hpp"
#include "arcaea/demands/rates.hpp"
#include <memory>

namespace arcaea::schedule {
inline constexpr const char *version="execution/2";
}

namespace arcaea::schedule::eda {
// References the existing rule deck. This view owns no alternative constants.
class TechfileView {
public:
  const json &judgment_rules() const { return judgment::definition("judgment"); }
  const json &execution_rules() const { return judgment::definition("execution"); }
  const json &technique_rules() const { return judgment::definition("techniques"); }
};
class NativeDesignView {
public:
  explicit NativeDesignView(const judgment::Source &source): source_(source) {}
  const judgment::Source &source() const { return source_; }
  const std::vector<judgment::Object> &objects() const { return source_.objects; }
  const std::vector<judgment::Tick> &ticks() const { return source_.ticks; }
private:
  const judgment::Source &source_;
};
}

namespace arcaea::schedule::eda {
struct InputDuty {
  std::size_t object;
  bool discrete_down,hold_activation;
  std::vector<std::size_t> ticks;
};
struct ArcResponsibilityFact {
  std::size_t object;
  int color;
  std::string required_hand;
  bool auxiliary;
};
// Source ownership also owns every native proximity/presence cache. A mirror
// gets a different Source, never an address-keyed borrowed cache.
class DesignSpec {
  std::shared_ptr<const judgment::Source> source_;
  std::vector<InputDuty> input_duties_;
  std::vector<ArcResponsibilityFact> responsibility_facts_;
  Necessity grants_;
  json tools_,profile_;
  rates::View projection_;
public:
  DesignSpec(std::shared_ptr<const judgment::Source>,std::vector<InputDuty>,
      std::vector<ArcResponsibilityFact>,Necessity,json tools,json profile,rates::View);
  const judgment::Source &source() const{return *source_;}
  NativeDesignView native() const{return NativeDesignView(*source_);}
  const auto &input_duties() const{return input_duties_;}
  const auto &responsibility_facts() const{return responsibility_facts_;}
  const Necessity &finger_grants() const{return grants_;}
  const json &tools() const{return tools_;}
  const json &profile() const{return profile_;}
  const rates::View &projection() const{return projection_;}
  TechfileView techfile() const{return {};}
};
DesignSpec elaborate(const judgment::Source &,const json &explicit_tools=json::object(),bool include_low_carriers=true);
}
