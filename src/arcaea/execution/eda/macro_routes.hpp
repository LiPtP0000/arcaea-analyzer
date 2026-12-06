#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
#include <utility>

namespace arcaea::schedule::eda {
struct MacroRouteClock {
  std::size_t object;
  double arrive, depart, source_begin, source_end;
};
// Candidate construction only. A clock is not a game scoring certificate.
std::vector<MacroRouteClock> macro_route_clocks(
    const judgment::Source &,const std::vector<std::size_t> &objects,
    const std::vector<std::size_t> &ticks,double start,double end,
    double down_dwell_end,double entry_return);
judgment::Point macro_route_point(const judgment::Source &,
    const std::vector<MacroRouteClock> &,double time);
// One Source-derived calendar for repair and LNS seams; no four-millisecond
// or one-phase travel assumption. Real down and full replay remain mandatory.
std::optional<json> route_macro_contact(const judgment::Source &,const json &contact,
    const std::vector<std::size_t> &objects,double entry_shift=0,double exit_shift=0);
// Advance an existing required-hand continuous controller into its preceding
// idle interval. Its original trajectory and real scoring downs stay intact.
std::optional<json> advance_macro_entry(const judgment::Source &,const json &contact,
    const judgment::Object &,double actual_judgment_ms,double earliest_free_ms);
std::optional<json> stitch_macro_contacts(const judgment::Source &,const json &before,const json &after);
// A shape-preserving proposal, not a scoring certificate. The full own Source
// span is translated with idle ingress/egress, or the complete existing
// contact is translated without changing its nominal geometry or clocks.
struct MacroTranslation {
  judgment::Point offset;
  double before,begin,end,after;
  bool whole_contact=false;
};
std::vector<MacroTranslation> macro_translations(
    const judgment::Source &,const json &contact,const judgment::Object &own,
    const std::vector<std::size_t> &duties,bool whole_contact=false);
std::optional<json> translate_macro_contact(const judgment::Source &,
    const json &contact,const judgment::Object &own,const MacroTranslation &,
    double entry_shift=0,double exit_shift=0);
std::optional<json> propose_acquisition_eco(const judgment::Source &,
    const json &plan,json &audit,int &shared_proposals,
    std::optional<std::pair<double,double>> window=std::nullopt);
}
