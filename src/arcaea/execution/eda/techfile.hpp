#pragma once
#include "arcaea/judgment/source.hpp"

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
