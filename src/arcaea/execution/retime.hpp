#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
// One interior departure changes against the complete original calendar.
// No extra-finger, contact-endpoint or gameplay-law change is permitted.
json retime_stationary_departures(const judgment::Source &, const json &);
}
