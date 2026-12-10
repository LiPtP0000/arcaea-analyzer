#pragma once

#include "arcaea/execution/eda/eco_pnr.hpp"
#include <chrono>
#include <functional>
#include <map>

namespace arcaea::schedule::eda {
class DrcOracle;
}

namespace arcaea::schedule::eda::eco_pnr_detail {

struct EcoTarget {
 double begin,end;
 std::string kind,source;
 std::vector<std::string> contacts={};
 std::string related_source={};
 std::optional<double> dye_release={};
};

using HoldVisit = std::pair<const judgment::Tick *,double>;
struct HoldVisitRoute {
 json path;
 std::vector<judgment::Interval> writes;
};

using ProposalSink = std::function<bool(json)>;
bool contract_motion_witness(const judgment::Source &source,const json &layout,const json &motion,const ProposalSink &accept);

using EndSink = std::function<bool(json, double)>;
using SpanSink = std::function<bool(json, double, double)>;

std::vector<EcoTarget> legality_defects(const judgment::Source &source,const json &report);

bool base_finger(const json &contact);

void enqueue_scope_targets(const judgment::Source &source,std::vector<EcoTarget> &queue,
                           const json &layout,const json &policy,double maximum_span);

void include_crossing_defect_contacts(const json &contacts,const EcoTarget &defect,
                                      const json &policy,const EcoAuxiliaryGrants &grants,
                                      const std::set<std::string> &relinquish,
                                      double maximum_span,double &first,double &last);

std::map<std::string,std::string> preserve_down_identities(const json &baseline,json &candidate,const std::set<std::string> &relinquish);

std::optional<EcoCone> legality_cone(const DesignSpec &design,const json &current,const json &candidate,double first,double last,
                                    const json &before_policy,const EcoAuxiliaryGrants &grants,
                                    const std::set<std::string> &relinquish);

PnrWindowScope pnr_window_scope(const json &layout,const json &policy,const EcoAuxiliaryGrants &grants,
    double first,double last,const std::set<std::string> &relinquish);
std::optional<std::pair<json,double>> split_crossing_index(const json &,const EcoTarget &,double first,double last);

std::optional<double> next_idle_join(const judgment::Source &s,const json &layout,double last,double limit);

json advance_required_entry(const judgment::Source &s,const json &plan,const EcoTarget &defect);

void advance_ground_down_to_arc(const judgment::Source &s,const judgment::Object &arc,
                                const json &layout,const EcoTarget &defect,double first,double last,const ProposalSink &accept);

bool visit_open_arc_window(const judgment::Source &,const judgment::Object &,const json &,double,double,const ProposalSink &);
bool avoid_terminal_acquisition(const judgment::Source &,const json &,const judgment::Object &,const ProposalSink &);
bool claim_arc_before_short_down(const judgment::Source &,const json &,const judgment::Object &,
                                 double maximum_span,const ProposalSink &);
bool carry_sky_down_into_arc(const judgment::Source &,const json &,const judgment::Object &,
                             double maximum_span,const ProposalSink &);
bool reconnect_certified_arc_owner(const judgment::Source &,const json &,double maximum_span,const ProposalSink &);
bool extend_arc_after_hold(const judgment::Source &,const json &,const judgment::Object &,
                           double maximum_span,const ProposalSink &);
bool carry_dye_past_discrete_downs(const judgment::Source &,const json &,const judgment::Object &,
                                  double maximum_span,const ProposalSink &);
void reset_opposite_dye_before_arc(const judgment::Source &source,const judgment::Object &arc,
                                  const json &layout,double first,double last,double maximum_span,const SpanSink &accept,bool portfolio=false);

bool avoid_hold_acquisition(const judgment::Source &source,const json &layout,const EcoTarget &target,double first,double last,const ProposalSink &accept);

bool bridge_same_finger_release(const judgment::Source &source,const json &layout,double first,double last,const ProposalSink &accept);

void prevent_causal_tail_acquisition(const judgment::Source &source,const json &layout,
                                      const EcoTarget &target,double first,double last,double limit,
                                      const ProposalSink &accept,const EndSink &accept_pair,bool portfolio=false);

void transfer_arc_acquisition(const judgment::Source &s,const json &layout,const EcoTarget &target,
                              double first,double last,const ProposalSink &accept);
bool carry_ground_down_into_cooled_arc(const judgment::Source &,const json &,
                                      double maximum_span,const ProposalSink &);

void bridge_causal_dye_release(const judgment::Source &source,const DrcOracle &oracle,
                               const json &layout,const EcoTarget &target,double first,double last,double limit,const EndSink &accept);

void continue_thumb_pair(const judgment::Source &,const json &,const EcoTarget &,
                         double maximum_span,const ProposalSink &);

void avoid_dye_on_idle_span(const judgment::Source &source,const json &layout,const EcoTarget &target,
                            double first,double last,const ProposalSink &accept);

void ambiguity_placements(const judgment::Source &source,const json &plan,const EcoTarget &defect,
                          double write_limit,const EndSink &accept,bool sustained_only=false);

json offload_rolled_down(const json &plan,const EcoTarget &defect);
bool reassign_rolled_pulse(const judgment::Source &,const json &,const EcoTarget &,
                           double first,double last,const ProposalSink &);
bool auxiliary_down_available(const judgment::Source &,const Necessity &,const judgment::Object &,
    const json &contacts,std::string_view finger,double begin,double end);
bool reassign_high_thumb_down(const judgment::Source &,const Necessity &,const json &,const ProposalSink &);
bool fit_scoped_sky_thumb(const judgment::Source &,const judgment::Object &,const json &,const ProposalSink &);
bool hand_over_aux_arc_at_index_down(const judgment::Source &,const json &,double first,double last,const ProposalSink &);
bool separate_hold_and_arc(const judgment::Source &,const json &,const json &motion,const ProposalSink &);
bool retime_discrete_run(const judgment::Source &,const json &,const json &motion,const ProposalSink &);
bool reroute_crossed_pulse_run(const judgment::Source &,const json &contacts,double first,double last,
                               const std::map<std::string,int> &thumb_grants,
                               std::chrono::steady_clock::time_point deadline,const ProposalSink &);

double last_observed_duty(const json &report,const json &contact);

json release_contact_prefix(const json &contact,double release);

bool free_index_for_down(const json &layout,const char *finger,double down,double up,
                         double first,double last,json &candidate,bool allow_reentry=false,
                         double *retained_suffix_end=nullptr);

void recover_discrete_down(const judgment::Source &source,const judgment::Object &object,
                           const json &layout,double first,double last,const ProposalSink &accept);

void fit_sky_down_at_thumb_span(const judgment::Source &,const judgment::Object &,
                                const json &layout,const json &proposal,const ProposalSink &);

void fit_down_with_same_hand_arc(const judgment::Source &source,const judgment::Object &object,
                                 const json &layout,const json &proposal,double first,double last,
                                 double span_limit,const ProposalSink &accept);

void recover_down_between_duties(const judgment::Source &s,const judgment::Object &o,const json &layout,
                                 double first,double last,const ProposalSink &accept,bool retain_suffix=false,
                                 std::string_view required_finger={});

std::optional<HoldVisitRoute> fit_continuous_visits(const judgment::Source &source,const judgment::Object *hold,
 const json &report,const json &base,const std::vector<HoldVisit> &visits,double first,double last,
 double speed,double quantum,bool keep_partial,const std::set<std::string> &missing_arcs={},bool elastic_holds=false);

void cover_activated_hold_gap(const judgment::Source &source,const judgment::Object &hold,
                              const json &layout,const EcoTarget &target,double first,double last,const ProposalSink &accept);

bool repair_hold_arc_visits(const judgment::Source &,const json &,double maximum_span,const ProposalSink &,const json *motion=nullptr);
void cover_missing_arc(const judgment::Source &source,const judgment::Object &arc,
                               const json &layout,double first,double last,const ProposalSink &accept);

void activate_hold_with_arc_continuation(const judgment::Source &source,const judgment::Object &hold,
                                        const json &layout,double first,double last,const ProposalSink &accept);

void activate_hold_from_idle_gap(const judgment::Source &source,const judgment::Object &hold,
                                 const json &layout,double first,double last,const ProposalSink &accept);

void redistribute_excess_downs(const json &layout,const EcoTarget &target,double first,double last,const ProposalSink &accept);

std::optional<json> restore_base_arc_roles(const DesignSpec &design,const json &layout,
    const EcoTarget &target,const EcoAuxiliaryGrants &grants,double first,double last,
    std::optional<double> split=std::nullopt,bool bridge_color_gap=false);

void offer_four_down_base_carriers(const DesignSpec &design,const json &layout,const EcoTarget &target,
                                  double first,double last,const ProposalSink &accept);

std::set<double> unauthorized_arc_tail_clocks(const judgment::Source &s,const json &layout,
                                               const json &policy,const EcoTarget &target);

void separate_auxiliary_down(const judgment::Source &s,const json &layout,const json &policy,
                             const EcoTarget &target,double first,double last,const ProposalSink &accept);

bool extend_witnessed_hold(const judgment::Source &,const judgment::Object &,const json &layout,
                           double first,double last,const ProposalSink &);
bool reassign_released_arc_carrier(const DesignSpec &,const json &layout,const EcoTarget &,
                                  double first,double last,const ProposalSink &);

void repair_scope_edge(const judgment::Source &,const json &layout,const json &policy,
                       const EcoTarget &,double first,double last,const ProposalSink &);
void transfer_unauthorized_hold(const judgment::Source &s,const json &layout,const json &policy,
                                const EcoTarget &target,double first,double last,const ProposalSink &accept);

void graft_unauthorized_arc(const judgment::Source &s,const json &layout,const EcoTarget &target,
                           double first,double last,const ProposalSink &accept);
}
