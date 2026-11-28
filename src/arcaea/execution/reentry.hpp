#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
namespace arcaea::schedule {
// Proposal generation and independent full replay; never a necessity proof.
std::optional<json> ordered_color_reentry(const judgment::Source &,const json &,json &audit,int &proposals);
std::optional<json> protected_owner_refresh(const judgment::Source &,const json &,json &audit,int &proposals);
}
