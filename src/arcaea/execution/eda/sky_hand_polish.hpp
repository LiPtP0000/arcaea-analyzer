#pragma once

#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule::eda {
void polish_crossed_sky_entries(const judgment::Source &,json &plan,const json &settings);
}
