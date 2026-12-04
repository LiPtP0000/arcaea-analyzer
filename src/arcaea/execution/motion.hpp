#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
// Actual contact motion in fixed-screen reference coordinates/seconds under
// a trusted MotionFrame (identity without a Source frame). World paths remain
// unchanged; no ability limit, necessity inference or public work addition.
json measure_contact_motion(const json &);
// Includes straight-line lower bounds between episodes of the same finger.
json measure_route_motion(const json &);
json measure_transition_motion(const judgment::Source &,const json &);
json review_repair_admission(const judgment::Source &,const json &,const json &);
// The same fixed-screen reference-radius/phase trigger as the continuous meter.
double route_peak_speed_trigger();
// Proposal ranking only: integral max(0,speed-trigger)^2 dt, in screen-coordinate^2/s.
// This never replaces the full continuous-window yellow review.
double speed_excess_energy(double displacement,double duration_ms,double trigger);
double measure_route_speed_excess(const json &plan);
// Native search admission only, not a full legality or completion certificate.
// Callers must supply an independently replayed candidate report.
json review_repair_admission(const json &before,const json &candidate);
// Fixed-screen reference screening only, never a calibrated human speed limit.
json review_route_motion(const json &);
}
