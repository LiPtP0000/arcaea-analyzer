#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>

namespace arcaea::schedule {
struct SourceControlClock {
  std::size_t object;
  double arrive, depart, source_begin, source_end;
};
// Candidate construction only. A clock is not a game scoring certificate.
std::vector<SourceControlClock> source_control_clocks(
    const judgment::Source &,const std::vector<std::size_t> &objects,
    const std::vector<std::size_t> &ticks,double start,double end,
    double down_dwell_end,double entry_return);
judgment::Point source_control_point(const judgment::Source &,
    const std::vector<SourceControlClock> &,double time);
// One Source-derived calendar for repair and LNS seams; no four-millisecond
// or one-phase travel assumption. Real down and full replay remain mandatory.
std::optional<json> source_window_calendar(const judgment::Source &,const json &contact,
    const std::vector<std::size_t> &objects,double entry_shift=0,double exit_shift=0);
// Advance an existing required-hand continuous controller into its preceding
// idle interval. Its original trajectory and real scoring downs stay intact.
std::optional<json> source_window_early_entry(const judgment::Source &,const json &contact,
    const judgment::Object &,double actual_judgment_ms,double earliest_free_ms);
std::optional<json> source_window_stitch(const judgment::Source &,const json &before,const json &after);
// A shape-preserving proposal, not a scoring certificate. The full own Source
// span is translated with idle ingress/egress, or the complete existing
// contact is translated without changing its nominal geometry or clocks.
struct SourceExclusiveCurve {
  judgment::Point offset;
  double before,begin,end,after;
  bool whole_contact=false;
};
std::vector<SourceExclusiveCurve> source_window_exclusive_curves(
    const judgment::Source &,const json &contact,const judgment::Object &own,
    const std::vector<std::size_t> &duties,bool whole_contact=false);
std::optional<json> source_window_exclusive_variant(const judgment::Source &,
    const json &contact,const judgment::Object &own,const SourceExclusiveCurve &,
    double entry_shift=0,double exit_shift=0);
std::optional<json> source_window_exclusive_acquisition(const judgment::Source &,
    const json &plan,json &audit,int &shared_proposals);
}
