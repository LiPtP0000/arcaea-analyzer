#pragma once
#include "arcaea/judgment/source.hpp"
#include "arcaea/execution/policy.hpp"
#include <chrono>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace arcaea::schedule {

namespace stage2_util {
// Each closure spends a fixed proposal allowance before its emergency fuse.
struct ProposalLimitReached {};
inline thread_local int *proposal_allowance=nullptr;
struct ProposalBudget {
  int left;int *previous;
  explicit ProposalBudget(int count):left(count),previous(proposal_allowance){proposal_allowance=&left;}
  ~ProposalBudget(){proposal_allowance=previous;}
};
inline void spend_proposal(){if(proposal_allowance&&(*proposal_allowance)--<=0)throw ProposalLimitReached{};}

using judgment::Point;
constexpr double kEps = 1e-7;

bool is_index(const std::string &f);
std::string opp_index(const std::string &f);
Point path_at(const json &c, double t);
void push_knot(json &path, double t, Point p);
void normalize_path(json &c);
json clip_contact(const json &orig, double lo, double hi);
json overlay_fn(const json &orig, double a, double b,
                const std::function<Point(double)> &fn,
                double r = 1.0, bool protect_down = true);
json visit_box(const json &orig, double a, double b,
               const std::function<Point(double)> &fn,
               double r = 4.0, bool high_poly = false, bool protect_down = true);
std::size_t fuse_selected(json &plan, std::vector<std::size_t> idxs);
std::size_t fuse_by_ids(json &plan, const std::vector<std::string> &ids);

const judgment::Object *latest_active_arc(const judgment::Source &s, int color, double t);
Point color_chain_target(const judgment::Source &s, int color, double t, Point fallback);
Point exclusive_target(const judgment::Source &s, int color, double t, Point fallback, double dx = 0.18, double dy = 0.22);
json overlay_exclusive(const judgment::Source &s, const json &orig, double a, double b,
                       int color, double dx = 0.18, double dy = 0.22,
                       double r = 1.0, bool protect_down = true);
double next_contact_start(const json &cs, const std::string &finger, double after_t,
                          const std::set<std::string> &skip_ids = {});
std::vector<std::string> collect_finger_fragments(const json &cs, const std::string &finger, double lo, double hi);

bool certify_and_apply(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    const char *method,
    const std::function<std::optional<json>(double, double)> &builder,
    bool two_clocks = true);

bool certify_and_apply_down_phase(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    const char *method,
    const std::function<std::optional<json>(double, double)> &builder);



} // namespace stage2_util

json repair_acquisition_packets(const judgment::Source &, const json &);

void stage2_transactions_pass(
    const judgment::Source &s,
    json &best,
    json &history,
    json &audit,
    std::chrono::steady_clock::time_point outer_deadline);

// Selected unresolved plans only; the primary repair portfolio remains intact.
void stage2_residual_transactions_pass(
    const judgment::Source &, json &best, json &history, json &audit,
    std::chrono::steady_clock::time_point outer_deadline);

} // namespace arcaea::schedule
