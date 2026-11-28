#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
struct Necessity;
json repair_dye_tracks(const judgment::Source &,const json &,bool allow_expensive_reentry=true);
json complete_necessary_packets(const judgment::Source &,const json &,const Necessity &);
// Preserve a Source-certified six-input packet as an unsupported diagnostic;
// never expands the supported five-contact search/policy scope.
json preserve_unsupported_six_packet_inputs(const judgment::Source &,const json &,const Necessity &);
}
