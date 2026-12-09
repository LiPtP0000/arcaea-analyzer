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

namespace route_edits {
using judgment::Point;
constexpr double kEps = 1e-7;

bool is_index(const std::string &f);
Point path_at(const json &c, double t);
void push_knot(json &path, double t, Point p);
void normalize_path(json &c);
json clip_contact(const json &orig, double lo, double hi);
json overlay_fn(const json &orig, double a, double b,
                const std::function<Point(double)> &fn,
                double r = 1.0, bool protect_down = true);
std::size_t fuse_selected(json &plan, std::vector<std::size_t> idxs);
std::size_t fuse_by_ids(json &plan, const std::vector<std::string> &ids);

json overlay_exclusive(const judgment::Source &s, const json &orig, double a, double b,
                       int color, double dx = 0.18, double dy = 0.22,
                       double r = 1.0, bool protect_down = true);
bool certify_and_apply(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    const char *method,
    const std::function<std::optional<json>(double, double)> &builder,
    bool two_clocks = true);

} // namespace route_edits

json repair_acquisition_packets(const judgment::Source &, const json &);

} // namespace arcaea::schedule
