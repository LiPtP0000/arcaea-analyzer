#pragma once
#include "arcaea/common/types.hpp"
namespace arcaea::visual {
// Raw game sides remain distinct from the reading environment classification.
json resolve(const json &context = json::object());
json imported(const json &song, const json &difficulty);
double factor(const json &context, const json &bundle);
}
