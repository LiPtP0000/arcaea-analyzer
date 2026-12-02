#pragma once
#include "arcaea/judgment/source.hpp"
#include <set>
namespace arcaea::schedule {
struct Necessity;
// Stable Source comparison is valid only when the caller independently checks
// the complete actual wrong-hand event multiset. Raw reports are never edited.
bool replay_repair_progress(const json &before_report,const json &after_report,
    const std::set<std::string> &nominal_new_hits,bool require_strict=true,
    bool actual_hand_events_guarded=false);
json repair_dye_tracks(const judgment::Source &,const json &,bool allow_expensive_reentry=true);
json complete_necessary_packets(const judgment::Source &,const json &,const Necessity &);
void reserved_multifinger_stage_two(const judgment::Source &,json &,const Necessity &);
// Preserve a Source-certified six-input packet as an unsupported diagnostic;
// never expands the supported five-contact search/policy scope.
json preserve_unsupported_six_packet_inputs(const judgment::Source &,const json &,const Necessity &);
}
