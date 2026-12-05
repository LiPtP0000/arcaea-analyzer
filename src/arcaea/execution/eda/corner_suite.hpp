#pragma once
#include "arcaea/judgment/source.hpp"
#include <memory>
#include <array>
namespace arcaea::schedule::eda {
struct Reflection {
  std::shared_ptr<judgment::Source> source;
  std::map<std::string,std::string> objects,judgments,inverse_objects,inverse_judgments;
  explicit Reflection(const judgment::Source &);
  json plan(const json &,bool inverse=false) const;
};
using Offset=std::array<double,3>;
json perturb(json,Offset,bool include_extras=false);
}
