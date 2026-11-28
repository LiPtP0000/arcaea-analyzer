#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
namespace arcaea::schedule {
std::optional<json> recover_idle_index(const judgment::Source &,const json &,json &audit,int &proposals);
std::optional<json> recover_idle_following(const judgment::Source &,const json &,json &audit,int &proposals);
json recover_discrete_inputs(const judgment::Source &,const json &,bool repair_context=false);
}
