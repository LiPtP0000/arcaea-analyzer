#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace arcaea::schedule::stage2_util {
namespace {

std::optional<std::size_t> find_contact_idx(const json &cs, const std::string &id) {
  for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == id) return i;
  return std::nullopt;
}

std::optional<std::size_t> find_active_index_contact(const json &cs, const std::string &finger, double t,
                                                     const std::string &skip_id = "") {
  std::optional<std::size_t> best;
  double best_dist = 1e30;
  for (std::size_t i = 0; i < cs.size(); ++i) {
    if (cs[i].at("finger") != finger) continue;
    if (!skip_id.empty() && cs[i].at("id") == skip_id) continue;
    double s0 = cs[i].at("startMs"), e0 = cs[i].at("endMs");
    if (s0 <= t + kEps && t <= e0 + kEps) return i;
    double d = std::max({s0 - t, 0.0, t - e0});
    if (d < best_dist && d <= 40.0) { best_dist = d; best = i; }
  }
  return best;
}

double connected_chain_end(const judgment::Source &s, int color, double t0, double t1) {
  double ce = t1;
  bool ext = true;
  while (ext) {
    ext = false;
    for (auto ai : s.arc_objects) {
      const auto &o = s.objects[ai];
      if (o.auxiliary || int(o.arc.color) != color) continue;
      if (o.time >= t0 - 100.0 && o.time <= ce + 100.0 && o.end > ce + kEps) { ce = o.end; ext = true; }
    }
  }
  return ce;
}

// G1: Simultaneous-color-priority paired exclusive corridor (Vicious 6 ambiguities + any similar chart)
bool run_simultaneous_color_priority_pairs(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  for (int iter = 0; iter < 12; ++iter) {
    repair_checkpoint();
    const auto &ambs = best.at("report").at("timelineAudit").at("ambiguities");
    std::vector<double> times;
    for (const auto &a : ambs) {
      if (a.value("kind", "") == "simultaneous-color-priority") times.push_back(a.at("timeMs").get<double>());
    }
    if (times.empty()) break;

    bool step_improved = false;
    const auto &cs = best.at("contacts");
    for (double t : times) {
      if (step_improved) break;
      auto li = find_active_index_contact(cs, "L.index", t);
      auto ri = find_active_index_contact(cs, "R.index", t);
      if (!li || !ri) continue;

      struct Cfg { double pad; double dx; double dy; };
      std::vector<Cfg> cfgs = {
        {60.0, 0.08, 0.0},
        {60.0, 0.12, 0.10},
        {150.0, 0.08, 0.0},
        {60.0, 0.12, 0.0},
        {60.0, 0.18, 0.22},
      };
      for (const auto &cfg : cfgs) {
        if (step_improved) break;
        for (int l_col : {0, 1}) {
          if (step_improved) break;
          auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
            json cand = best;
            double lo_a = t - cfg.pad + shift_a, hi_a = t + cfg.pad + shift_b;
            cand["contacts"][*li] = overlay_exclusive(s, cand["contacts"][*li], lo_a, hi_a, l_col, cfg.dx, cfg.dy, 1.0, true);
            cand["contacts"][*ri] = overlay_exclusive(s, cand["contacts"][*ri], lo_a, hi_a, 1 - l_col, cfg.dx, cfg.dy, 1.0, true);
            return cand;
          };
          if (certify_and_apply(s, nec, best, history, audit, "Stage2SimultaneousColorPriorityPair", builder, true)) {
            step_improved = true; any_progress = true; break;
          }
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// G2: T003 Single/Paired Exclusive Corridor + Proximity-Release Safe Retreat (Vicious C15/C16, C161/C163, C314)
bool run_t003_retreat_and_exclusive(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 10; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    struct T003Item { const judgment::Object *arc; std::string cid; };
    std::vector<T003Item> t003s;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "T003" || e.at("sources").size() < 2) continue;
      auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (oit == obj_by_id.end() || oit->second->kind != "arc") continue;
      t003s.push_back({oit->second, e.at("sources")[1].get<std::string>()});
    }
    if (t003s.empty()) break;

    bool step_improved = false;
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");
    std::set<std::string> tried_cid;

    for (const auto &item : t003s) {
      if (step_improved) break;
      if (!tried_cid.insert(item.cid + ":" + std::to_string(int(item.arc->time))).second) continue;
      auto ci_opt = find_contact_idx(cs, item.cid);
      if (!ci_opt || !is_index(cs[*ci_opt].at("finger"))) continue;
      std::size_t ci = *ci_opt;
      int col = int(item.arc->arc.color);
      double a_lo = item.arc->time, a_hi = item.arc->end;
      double c_end = cs[ci].at("endMs");

      // Case 1: Contact ends shortly after a proximity-release near a_lo -> retreat to [0.5, -1] + route peer!
      bool near_prox = false;
      for (const auto &d : dye) {
        if (d.value("contact", "") == item.cid && d.value("kind", "") == "proximity-release" &&
            std::abs(d.at("timeMs").get<double>() - a_lo) <= 80.0) {
          near_prox = true; break;
        }
      }
      if (near_prox && c_end <= a_lo + 80.0) {
        std::string opp_f = opp_index(cs[ci].at("finger"));
        auto pi_opt = find_active_index_contact(cs, opp_f, a_lo + 20.0);
        if (pi_opt) {
          std::size_t pi = *pi_opt;
          std::vector<std::pair<double, double>> offs = {{0.12, 0.0}, {0.0, 0.0}, {0.18, 0.22}, {0.08, 0.0}};
          for (int pcol : {0, 1}) {
            if (step_improved) break;
            for (const auto &[dx, dy] : offs) {
              if (step_improved) break;
              auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
                json cand = best;
                double ret_lo = a_lo - 32.0 + shift_a;
                cand["contacts"][ci] = overlay_fn(cand["contacts"][ci], ret_lo, c_end,
                    [](double) { return Point{0.5, -1.0}; }, 1.0, true);
                double p_lo = a_lo - 65.0 + shift_a;
                double p_hi = a_hi + 65.0 + shift_b;
                cand["contacts"][pi] = overlay_exclusive(s, cand["contacts"][pi], p_lo, p_hi, pcol, dx, dy, 1.0, true);
                return cand;
              };
              if (certify_and_apply(s, nec, best, history, audit, "Stage2ProxReleaseRetreatAndPeer", builder, true)) {
                step_improved = true; any_progress = true; break;
              }
            }
          }
        }
        if (step_improved) break;
      }

      // Case 2: Direct exclusive corridor on item.cid (e.g. Vicious C314 at 75718)
      std::vector<std::pair<double, double>> offs = {{0.18, 0.22}, {0.12, 0.0}, {0.08, 0.0}, {0.0, 0.0}};
      for (const auto &[dx, dy] : offs) {
        if (step_improved) break;
        auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
          json cand = best;
          cand["contacts"][ci] = overlay_exclusive(s, cand["contacts"][ci], a_lo - 60.0 + shift_a, a_hi + 60.0 + shift_b,
              col, dx, dy, 1.0, true);
          return cand;
        };
        if (certify_and_apply(s, nec, best, history, audit, "Stage2T003ExclusiveCorridor", builder, true)) {
          step_improved = true; any_progress = true; break;
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// C1 + C1b + C2: Paired Owner Extension + Absorb No-Down / Crop-Migrate Blocker + Group-End Split
// Handles Vicious 79.4s (C326/C328/C329), 130.6s (C565/C567/C568), 134.6s (C599/C600/C601)
bool run_paired_owner_closure(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 8; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::vector<const judgment::Object *> e006_arcs;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it != obj_by_id.end() && it->second->kind == "arc") e006_arcs.push_back(it->second);
    }
    if (e006_arcs.empty()) break;
    std::sort(e006_arcs.begin(), e006_arcs.end(), [](auto a, auto b) { return a->time < b->time; });
    e006_arcs.erase(std::unique(e006_arcs.begin(), e006_arcs.end()), e006_arcs.end());

    bool step_improved = false;
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");
    std::set<std::string> tried;

    for (auto *arc : e006_arcs) {
      if (step_improved) break;
      int col = int(arc->arc.color);
      int opp_col = 1 - col;
      double chain_end = connected_chain_end(s, col, arc->time, arc->end);

      // Find most recent owner of `col` before arc->time that ended before chain_end
      std::string owner_id;
      for (const auto &d : dye) {
        if (d.at("timeMs").get<double>() > arc->time + 50.0) break;
        if (d.value("color", -1) == col && (d.value("kind", "") == "cooldown-start" || d.value("kind", "") == "protected-up")) {
          if (!d.value("contact", "").empty()) owner_id = d.value("contact", "");
        }
      }
      if (owner_id.empty()) continue;
      auto oi_opt = find_contact_idx(cs, owner_id);
      if (!oi_opt || !is_index(cs[*oi_opt].at("finger"))) continue;
      std::size_t oi = *oi_opt;
      if (!tried.insert(owner_id + ":" + std::to_string(col)).second) continue;

      std::string finger = cs[oi].at("finger");
      std::string opp_f = opp_index(finger);
      double o_start = cs[oi].at("startMs"), o_end = cs[oi].at("endMs");
      if (o_end >= chain_end - 10.0) continue;

      // Check what blocks `finger` inside (o_end - 5, chain_end + 40)
      std::vector<std::size_t> nodown_blockers, real_blockers;
      double next_after_chain = 1e30;
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (j == oi || cs[j].at("finger") != finger) continue;
        double sj = cs[j].at("startMs");
        if (sj < o_end - 5.0) continue;
        if (sj <= chain_end + 35.0) {
          if (cs[j].at("pressSource").is_null()) nodown_blockers.push_back(j);
          else real_blockers.push_back(j);
        } else {
          next_after_chain = std::min(next_after_chain, sj);
        }
      }

      // Case 1 (C1b): Extend owner up to before first real down (when that already covers arc->end),
      // paired exclusive with peer, plus optional exclusive on successor real down (Vicious C599/C600/C601)
      if (nodown_blockers.empty()) {
        double first_real = next_after_chain;
        std::optional<std::size_t> succ_opt;
        for (std::size_t j = 0; j < cs.size(); ++j) {
          if (j != oi && cs[j].at("finger") == finger && !cs[j].at("pressSource").is_null() &&
              cs[j].at("startMs").get<double>() > o_end - 5.0) {
            double sj = cs[j].at("startMs");
            if (sj < first_real) { first_real = sj; succ_opt = j; }
          }
        }
        double new_end = std::min(chain_end, first_real - 48.0);
        auto pi_opt = find_active_index_contact(cs, opp_f, 0.5 * (o_end + new_end));
        if (new_end > o_end + 20.0 && new_end >= arc->end - 10.0 && pi_opt) {
          std::size_t pi = *pi_opt;
          if (succ_opt && cs[*succ_opt].at("startMs").get<double>() > chain_end + 150.0) succ_opt = std::nullopt;
          auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
            json cand = best;
            double end_a = std::min(new_end + shift_a, first_real - 28.0);
            if (end_a <= o_end + 10.0) return std::nullopt;
            cand["contacts"][oi] = clip_contact(cand["contacts"][oi], o_start, end_a);
            cand["contacts"][oi] = overlay_exclusive(s, cand["contacts"][oi], o_end - 8.0 + shift_b, end_a, col, 0.18, 0.22, 1.0, false);
            double p_end = cand["contacts"][pi].at("endMs");
            cand["contacts"][pi] = overlay_exclusive(s, cand["contacts"][pi], o_end - 8.0 + shift_b, p_end, opp_col, 0.18, 0.22, 1.0, false);
            if (succ_opt) {
              double ss = cand["contacts"][*succ_opt].at("startMs"), se = cand["contacts"][*succ_opt].at("endMs");
              cand["contacts"][*succ_opt] = overlay_exclusive(s, cand["contacts"][*succ_opt], ss + 28.0, se, col, 0.18, 0.22, 1.0, true);
            }
            return cand;
          };
          if (certify_and_apply(s, nec, best, history, audit, "Stage2PairedOwnerExtension", builder, true)) {
            step_improved = true; any_progress = true; break;
          }
        }
      }

      // Case 2 (C1): Only no-down blockers + peer continues past group-end -> absorb no-down + paired E + split peer at group-end (Vicious C326/C328/C329)
      if (!nodown_blockers.empty() && real_blockers.size() <= 1) {
        double hard_cap = next_after_chain;
        if (real_blockers.size() == 1) hard_cap = cs[real_blockers[0]].at("startMs");
        double ext_end = std::min(chain_end, hard_cap - 28.0);
        auto pi_opt = find_active_index_contact(cs, opp_f, 0.5 * (o_end + ext_end));
        if (ext_end > o_end + 20.0 && pi_opt) {
          std::size_t pi = *pi_opt;
          double p_end = cs[pi].at("endMs");
          double opp_chain_end = connected_chain_end(s, opp_col, o_end, ext_end);
          bool split_peer = (p_end > opp_chain_end + 120.0);
          auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
            json cand = best;
            double end_a = std::min(ext_end + shift_a, hard_cap - 8.0);
            if (end_a <= o_end + 10.0) return std::nullopt;
            cand["contacts"][oi] = clip_contact(cand["contacts"][oi], o_start, end_a);
            cand["contacts"][oi] = overlay_exclusive(s, cand["contacts"][oi], o_end - 80.0, end_a, col, 0.18, 0.22, 1.0, false);
            double pe_hi = std::min(std::max(end_a, opp_chain_end), p_end);
            cand["contacts"][pi] = overlay_exclusive(s, cand["contacts"][pi], o_end - 80.0, pe_hi, opp_col, 0.18, 0.22, 1.0, false);
            if (split_peer) {
              double cut = opp_chain_end + 30.0 + shift_b;
              if (cut > o_end + 40.0 && cut + 20.0 < p_end) {
                json orig_p = cand["contacts"][pi];
                cand["contacts"][pi] = clip_contact(orig_p, orig_p.at("startMs"), cut);
                json tail = clip_contact(orig_p, cut + 1.0, p_end);
                tail["id"] = orig_p.at("id").get<std::string>() + "/stage2-ge-tail";
                tail["pressSource"] = nullptr;
                cand["contacts"].push_back(std::move(tail));
              }
            }
            // Erase absorbed no-down blockers
            std::set<std::string> drop_ids;
            for (auto bi : nodown_blockers) drop_ids.insert(best["contacts"][bi].at("id"));
            json ncs = json::array();
            for (auto &c : cand["contacts"]) if (!drop_ids.count(c.at("id"))) ncs.push_back(std::move(c));
            cand["contacts"] = std::move(ncs);
            return cand;
          };
          if (certify_and_apply(s, nec, best, history, audit, "Stage2OwnerAbsorbAndGroupEndSplit", builder, split_peer)) {
            step_improved = true; any_progress = true; break;
          }
        }
      }

      // Case 3 (C2): Single real-down blocker on `finger` while `opp_f` is free at blocker.startMs ->
      // crop blocker to 8ms on `opp_f`, extend owner across chain_end, paired E with peer! (Vicious C565/C567/C568)
      if (real_blockers.size() == 1 && nodown_blockers.empty()) {
        std::size_t bi = real_blockers[0];
        double b_s = cs[bi].at("startMs");
        // Check `opp_f` is free around [b_s - 20, b_s + 20]
        bool opp_free = true;
        for (const auto &c : cs) {
          if (c.at("finger") == opp_f && c.at("endMs").get<double>() >= b_s - 20.0 && c.at("startMs").get<double>() <= b_s + 20.0) {
            opp_free = false; break;
          }
        }
        if (opp_free) {
          double ext_end = std::min(chain_end + 21.0, next_after_chain - 40.0);
          auto pi_opt = find_active_index_contact(cs, opp_f, arc->time + 30.0);
          if (ext_end > chain_end - 5.0) {
            auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
              json cand = best;
              double end_a = std::min(ext_end + shift_a, next_after_chain - 28.0);
              // Crop blocker to 8ms press on opp_f
              json blk = cand["contacts"][bi];
              Point bp = path_at(blk, b_s);
              blk["finger"] = opp_f;
              blk["startMs"] = b_s + shift_d;
              blk["endMs"] = b_s + 8.0 + shift_d;
              blk["path"] = json::array({{{"timeMs", b_s + shift_d}, {"point", bp}}, {{"timeMs", b_s + 8.0 + shift_d}, {"point", bp}}});
              cand["contacts"][bi] = std::move(blk);
              // Extend owner and run E
              cand["contacts"][oi] = clip_contact(cand["contacts"][oi], o_start, end_a);
              cand["contacts"][oi] = overlay_exclusive(s, cand["contacts"][oi], o_end - 160.0, end_a - 1.0, col, 0.18, 0.22, 1.0, false);
              if (pi_opt) {
                double ps = cand["contacts"][*pi_opt].at("startMs"), pe = cand["contacts"][*pi_opt].at("endMs");
                cand["contacts"][*pi_opt] = overlay_exclusive(s, cand["contacts"][*pi_opt], ps + 28.0, pe - 1.0, opp_col, 0.18, 0.22, 1.0, true);
              }
              return cand;
            };
            if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2OwnerExtendBlockerCropMigrate", builder)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// C3: Asymmetric Route Handoff + Suffix L/R Permutation + Residual Arc Closure (Badtek FTR)
bool run_asymmetric_route_handoff_and_suffix_swap(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  const auto &rep = best.at("report");
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  // Find earliest E006 Arc
  const judgment::Object *first_arc = nullptr;
  for (const auto &e : rep.at("issues")) {
    if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
    auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
    if (it != obj_by_id.end() && it->second->kind == "arc") {
      if (!first_arc || it->second->time < first_arc->time) first_arc = it->second;
    }
  }
  if (!first_arc) return false;

  const auto &cs = best.at("contacts");
  const auto &dye = rep.at("timelineAudit").at("dye");
  int col = int(first_arc->arc.color);
  int opp_col = 1 - col;

  // Find owner `ca` of `col` that ended before first_arc->time (protected-up or cooldown-start)
  std::string ca_id;
  for (const auto &d : dye) {
    if (d.at("timeMs").get<double>() > first_arc->time + kEps) break;
    if (d.value("color", -1) == col && (d.value("kind", "") == "protected-up" || d.value("kind", "") == "cooldown-start")) {
      if (!d.value("contact", "").empty()) ca_id = d.value("contact", "");
    }
  }
  if (ca_id.empty()) return false;
  auto cai_opt = find_contact_idx(cs, ca_id);
  if (!cai_opt || !is_index(cs[*cai_opt].at("finger"))) return false;
  std::size_t cai = *cai_opt;
  double ca_end = cs[cai].at("endMs");
  if (first_arc->time - ca_end > 300.0 || ca_end > first_arc->time + 20.0) return false;

  std::string opp_f = opp_index(cs[cai].at("finger"));
  auto cbi_opt = find_active_index_contact(cs, opp_f, ca_end - 50.0);
  if (!cbi_opt) return false;
  std::size_t cbi = *cbi_opt;
  double cb_end = cs[cbi].at("endMs");
  if (cb_end < first_arc->end + 400.0) return false;

  double handoff_t = ca_end - 158.0;
  double cb_new_end = ca_end + 81.0;
  double ca_new_end = cb_end + 40.0;
  double swap_after = first_arc->time;

  auto build_swapped = [&](double shift_a, double shift_b) -> std::optional<json> {
    json cand = best;
    json orig_a = cand["contacts"][cai];
    json orig_b = cand["contacts"][cbi];

    // 1. Exchange absolute routes from handoff_t with independent endpoints
    double end_a = ca_new_end + shift_a;
    double end_b = cb_new_end + shift_a;
    json new_a = clip_contact(orig_a, orig_a.at("startMs"), end_a);
    new_a = overlay_fn(new_a, handoff_t, end_a, [&](double t) { return path_at(orig_b, t); }, 1.0, true);

    json new_b = clip_contact(orig_b, orig_b.at("startMs"), end_b);
    new_b = overlay_fn(new_b, handoff_t, end_b, [&](double t) { return path_at(orig_a, t); }, 1.0, true);
    new_b = overlay_fn(new_b, handoff_t + 29.0, end_b, [&](double t) {
      return color_chain_target(s, opp_col, t, path_at(new_b, t));
    }, 1.0, true);

    cand["contacts"][cai] = std::move(new_a);
    cand["contacts"][cbi] = std::move(new_b);

    // 2. Swap L.index <-> R.index on all subsequent index contacts starting >= swap_after
    for (std::size_t i = 0; i < cand["contacts"].size(); ++i) {
      if (i == cai || i == cbi) continue;
      auto &c = cand["contacts"][i];
      if (!is_index(c.at("finger"))) continue;
      if (c.at("startMs").get<double>() >= swap_after - 5.0) {
        std::string cid = c.at("id");
        c["finger"] = opp_index(c.at("finger"));
        // Shift trailing idle-window right after end_a so it doesn't collide with extended `ca`
        if (cid.rfind("idle-window-", 0) == 0 && c.at("startMs").get<double>() >= cb_end - 10.0 &&
            c.at("startMs").get<double>() <= ca_new_end + 80.0) {
          c = clip_contact(c, ca_new_end + 53.5, ca_new_end + 113.5);
        }
      }
    }

    // 3. Ensure `ca` smoothly tracks any `col` Arc starting at a swapped real-down onset inside [swap_after, end_a - 30]
    //    (prevents T003/T002 like Badtek O510 at C374 onset 75472)
    for (const auto &c : cand["contacts"]) {
      if (c.at("pressSource").is_null() || !is_index(c.at("finger"))) continue;
      double cs_t = c.at("startMs");
      if (cs_t < swap_after || cs_t > end_a - 40.0) continue;
      for (auto ai : s.arc_objects) {
        const auto &o = s.objects[ai];
        if (o.auxiliary || int(o.arc.color) != col) continue;
        if (std::abs(o.time - cs_t) <= 10.0 && o.end <= end_a - 20.0) {
          cand["contacts"][cai] = overlay_fn(cand["contacts"][cai], o.time - 42.0, o.end + 40.0,
              [&](double t) { return s.target(o, std::clamp(t, o.time, o.end)); }, 1.0, true);
        }
      }
    }

    // 4. Close any residual Arcs along the swapped suffix by iterative replay (up to 6 quick passes)
    for (int sub = 0; sub < 6; ++sub) {
      repair_checkpoint();
      auto r = check(s, cand);
      if (r.at("issues").empty() && r.at("timelineAudit").at("ambiguities").empty()) break;
      bool sub_mod = false;
      const auto &r_dye = r.at("timelineAudit").at("dye");
      for (const auto &e : r.at("issues")) {
        if ((e.at("rule") != "E001" && e.at("rule") != "E006" && e.at("rule") != "T003") || e.at("sources").empty()) continue;
        auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
        if (oit == obj_by_id.end()) continue;
        // Handle residual E001 Hold created when a swapped contact was cropped (e.g. Badtek O559)
        if (oit->second->kind == "hold" && e.at("rule") == "E001") {
          const auto *ho = oit->second;
          if (ho->time < swap_after - 100.0) continue;
          double h_lo = ho->time + std::min(120.0, 0.4 * (ho->end - ho->time));
          double h_hi = ho->end;
          bool placed = false;
          for (const char *hf : {"R.index", "L.index"}) {
            bool free_f = true;
            for (const auto &x : cand["contacts"]) {
              if (x.at("finger") == hf && x.at("endMs").get<double>() >= h_lo - 20.0 &&
                  x.at("startMs").get<double>() <= h_hi + 20.0) { free_f = false; break; }
            }
            if (free_f) {
              cand["contacts"].push_back({
                {"id", "stage2-suffix-hold-" + ho->id},
                {"finger", hf},
                {"pressSource", nullptr},
                {"startMs", h_lo},
                {"endMs", h_hi},
                {"sources", json::array({ho->id})},
                {"path", json::array({{{"timeMs", h_lo}, {"point", ho->point}}, {{"timeMs", h_hi}, {"point", ho->point}}})}
              });
              placed = true; sub_mod = true; break;
            }
          }
          if (placed) break;
          continue;
        }
        if (oit->second->kind != "arc") continue;
        const auto *ao = oit->second;
        int acol = int(ao->arc.color);
        if (ao->time < swap_after - 100.0) continue;

        // Find active owner of acol covering ao (or most recent owner of acol to extend)
        std::string own;
        if (e.at("rule") == "T003" && e.at("sources").size() >= 2) own = e.at("sources")[1].get<std::string>();
        if (own.empty()) {
          for (const auto &d : r_dye) {
            if (d.at("timeMs").get<double>() > ao->end + kEps) break;
            if (d.value("color", -1) == acol && d.value("kind", "") == "acquire") own = d.value("contact", "");
          }
        }
        auto oi2 = own.empty() ? std::nullopt : find_contact_idx(cand["contacts"], own);
        // If the acquired owner is a short no-down fragment with a preceding real-down contact on the same finger
        // within 250ms (e.g. Badtek C386 after C385), extend the preceding real-down contact instead!
        if (oi2 && cand["contacts"][*oi2].at("pressSource").is_null()) {
          std::string f2 = cand["contacts"][*oi2].at("finger");
          double s2 = cand["contacts"][*oi2].at("startMs");
          double best_e = -1e30;
          std::optional<std::size_t> pred;
          for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
            if (j != *oi2 && cand["contacts"][j].at("finger") == f2 && !cand["contacts"][j].at("pressSource").is_null()) {
              double ej = cand["contacts"][j].at("endMs");
              if (ej <= s2 + 5.0 && ej >= s2 - 250.0 && ej > best_e) { best_e = ej; pred = j; }
            }
          }
          if (pred) oi2 = pred;
        }
        if (oi2) {
          double cs0 = cand["contacts"][*oi2].at("startMs"), ce0 = cand["contacts"][*oi2].at("endMs");
          if (ce0 >= ao->end - 25.0 && e.at("rule") != "T003") {
            // Keep visit strictly inside [ao->time + 29, ao->end - 58] when wide enough so co-occurring Holds (e.g. O542) keep full margin
            double v_lo = std::max(cs0 + 8.0, ao->time + 29.0);
            double v_hi = std::min(ce0, ao->end - 58.0);
            if (v_hi < v_lo + 20.0) { v_lo = std::max(cs0 + 8.0, ao->time + 15.0); v_hi = std::min(ce0, ao->end - 15.0 + shift_b); }
            if (v_hi < v_lo + 10.0) { v_lo = std::max(cs0 + 8.0, ao->time); v_hi = std::min(ce0, ao->end); }
            if (v_lo < v_hi - 5.0) {
              cand["contacts"][*oi2] = overlay_fn(cand["contacts"][*oi2], v_lo, v_hi,
                  [&](double t) { return s.target(*ao, std::clamp(t, ao->time, ao->end)); }, 1.0, true);
              sub_mod = true;
              continue;
            }
          }
          if (e.at("rule") == "T003" && ce0 >= ao->end - 25.0) {
            double v_lo = std::max(cs0 + 8.0, ao->time - 35.0);
            double v_hi = std::min(ce0, ao->end + 35.0);
            if (v_lo < v_hi - 5.0) {
              cand["contacts"][*oi2] = overlay_fn(cand["contacts"][*oi2], v_lo, v_hi,
                  [&](double t) { return color_chain_target(s, acol, t, path_at(cand["contacts"][*oi2], t)); }, 1.0, true);
              sub_mod = true;
              continue;
            }
          }
          // Otherwise extend owner across connected chain, moving/removing trailing no-down fragments
          double c_end = connected_chain_end(s, acol, ao->time, ao->end);
          std::string of = cand["contacts"][*oi2].at("finger");
          double next_real = 1e30;
          std::optional<std::size_t> blk_opt;
          for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
            if (j != *oi2 && cand["contacts"][j].at("finger") == of && !cand["contacts"][j].at("pressSource").is_null() &&
                cand["contacts"][j].at("startMs").get<double>() > cs0 + kEps) {
              double sj = cand["contacts"][j].at("startMs");
              if (sj < next_real) { next_real = sj; blk_opt = j; }
            }
          }
          // If a real-down blocker sits inside (ce0, c_end) while an overlapping peer on opp_f starts earlier,
          // crop the peer to an 8ms press, migrate the blocker to opp_f (taking over peer's tail), freeing `of`!
          if (blk_opt && next_real < c_end + 10.0) {
            std::string opp2 = opp_index(of);
            auto peer_opt = find_active_index_contact(cand["contacts"], opp2, next_real);
            if (peer_opt && !cand["contacts"][*peer_opt].at("pressSource").is_null() &&
                cand["contacts"][*peer_opt].at("startMs").get<double>() < next_real - 28.0) {
              json orig_peer = cand["contacts"][*peer_opt];
              double ps0 = orig_peer.at("startMs");
              Point pp = path_at(orig_peer, ps0);
              cand["contacts"][*peer_opt]["endMs"] = ps0 + 8.0;
              cand["contacts"][*peer_opt]["path"] = json::array({{{"timeMs", ps0}, {"point", pp}}, {{"timeMs", ps0 + 8.0}, {"point", pp}}});
              cand["contacts"][*blk_opt]["finger"] = opp2;
              // Recompute next_real on `of`
              next_real = 1e30;
              for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
                if (j != *oi2 && cand["contacts"][j].at("finger") == of && !cand["contacts"][j].at("pressSource").is_null() &&
                    cand["contacts"][j].at("startMs").get<double>() > cs0 + kEps) {
                  next_real = std::min(next_real, cand["contacts"][j].at("startMs").get<double>());
                }
              }
            }
          }
          // End cleanly at c_end (+ shift_b clamped to [c_end - 20, next_real - 28]) so group-protection fires at c_end!
          double new_e = std::min(c_end + std::min(0.0, shift_b), next_real - 28.0);
          if (new_e <= ce0 + 10.0) new_e = std::min(c_end + 80.0 + shift_b, next_real - 28.0);
          if (new_e > ce0 + 10.0) {
            cand["contacts"][*oi2] = clip_contact(cand["contacts"][*oi2], cs0, new_e);
            double ov_lo = (e.at("rule") == "T003" || ao->time < ce0 + 80.0)
                ? std::max(cs0 + 8.0, std::min(ce0 - 160.0, ao->time - 35.0))
                : std::max(cs0 + 8.0, ce0);
            cand["contacts"][*oi2] = overlay_fn(cand["contacts"][*oi2], ov_lo, new_e,
                [&](double t) { return color_chain_target(s, acol, t, path_at(cand["contacts"][*oi2], t)); }, 1.0, true);
            // Conflicting no-down contacts on `of` inside (ce0, new_e]:
            // - if they hold the OTHER color (1 - acol), move to opp2;
            // - if they hold `acol` (now covered by extended `oi2`), delete them!
            std::string of_id = cand["contacts"][*oi2].at("id");
            const json snap_cs = cand["contacts"];
            json ncs = json::array();
            for (auto &c : cand["contacts"]) {
              if (c.at("id") != of_id && c.at("finger") == of && c.at("pressSource").is_null() &&
                  c.at("startMs").get<double>() >= ce0 - 5.0 && c.at("startMs").get<double>() <= new_e + 5.0) {
                bool has_other_duty = false;
                for (const auto &h : r.at("judgmentHits")) {
                  if (h.value("contact", "") == c.at("id").get<std::string>()) {
                    auto hit_o = obj_by_id.find(h.value("source", ""));
                    if (hit_o != obj_by_id.end() &&
                        (hit_o->second->kind == "hold" ||
                         (hit_o->second->kind == "arc" && int(hit_o->second->arc.color) != acol))) {
                      has_other_duty = true; break;
                    }
                  }
                }
                if (has_other_duty) {
                  std::string opp2 = opp_index(of);
                  bool free2 = true;
                  for (const auto &x : snap_cs) {
                    if (x.at("finger") == opp2 && x.at("endMs").get<double>() >= c.at("startMs").get<double>() - 10.0 &&
                        x.at("startMs").get<double>() <= c.at("endMs").get<double>() + 10.0) { free2 = false; break; }
                  }
                  if (free2) { c["finger"] = opp2; ncs.push_back(std::move(c)); }
                }
                continue;
              }
              ncs.push_back(std::move(c));
            }
            cand["contacts"] = std::move(ncs);
            sub_mod = true;
            break;
          }
        }
      }
      if (!sub_mod) break;
    }
    return cand;
  };

  return certify_and_apply(s, nec, best, history, audit, "Stage2AsymmetricRouteHandoffAndSuffixSwap", build_swapped, true);
}

// C4: Migrate Real-Down to Hold Finger + Advance No-Down Successor (Qualia 100s/101s O512/O520)
bool run_migrate_down_and_advance_successor(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 6; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::vector<const judgment::Object *> miss_arcs;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E001" || e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it != obj_by_id.end() && it->second->kind == "arc") miss_arcs.push_back(it->second);
    }
    if (miss_arcs.empty()) break;

    bool step_improved = false;
    const auto &cs = best.at("contacts");
    for (auto *arc : miss_arcs) {
      if (step_improved) break;
      // Find a no-down index contact `c_next` starting shortly after arc->end (within 80ms)
      for (std::size_t ni = 0; ni < cs.size() && !step_improved; ++ni) {
        if (!is_index(cs[ni].at("finger")) || !cs[ni].at("pressSource").is_null()) continue;
        double n_start = cs[ni].at("startMs");
        if (n_start < arc->end - 10.0 || n_start > arc->end + 80.0) continue;
        std::string f = cs[ni].at("finger");
        std::string opp_f = opp_index(f);

        // Find real-down blocker `c_blk` on `f` overlapping arc
        std::optional<std::size_t> bi_opt;
        for (std::size_t j = 0; j < cs.size(); ++j) {
          if (cs[j].at("finger") == f && !cs[j].at("pressSource").is_null() &&
              cs[j].at("startMs").get<double>() < arc->time && cs[j].at("endMs").get<double>() >= arc->time - 20.0) {
            bi_opt = j; break;
          }
        }
        if (!bi_opt) continue;
        std::size_t bi = *bi_opt;
        double b_start = cs[bi].at("startMs");

        // Find Hold contact `c_hold` on `opp_f` spanning across [b_start, arc->end]
        auto hi_opt = find_active_index_contact(cs, opp_f, b_start);
        if (!hi_opt) continue;
        std::size_t hi = *hi_opt;
        double h_end = cs[hi].at("endMs");
        if (h_end < arc->end + 20.0) continue;

        // Find the ground Hold hit by `c_hold`
        const judgment::Object *hold_obj = nullptr;
        for (const auto &h : rep.at("judgmentHits")) {
          if (h.value("contact", "") == cs[hi].at("id").get<std::string>()) {
            auto oit = obj_by_id.find(h.value("source", ""));
            if (oit != obj_by_id.end() && oit->second->kind == "hold") { hold_obj = oit->second; break; }
          }
        }
        if (!hold_obj) continue;

        auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
          json cand = best;
          // 1. Trim c_hold to b_start - 40
          double h_cut = b_start - 40.0;
          if (h_cut <= cand["contacts"][hi].at("startMs").get<double>() + 20.0) return std::nullopt;
          cand["contacts"][hi] = clip_contact(cand["contacts"][hi], cand["contacts"][hi].at("startMs"), h_cut);

          // 2. Migrate c_blk to opp_f, extend to h_end, add two 45ms ground Hold visits
          json blk = clip_contact(cand["contacts"][bi], b_start, h_end);
          blk["finger"] = opp_f;
          if (std::abs(shift_d) > kEps) {
            // Shift down prefix
            double ns = b_start + shift_d;
            blk["startMs"] = ns;
            json np = json::array({{{"timeMs", ns}, {"point", path_at(cand["contacts"][bi], b_start)}},
                                   {{"timeMs", ns + 8.0}, {"point", path_at(cand["contacts"][bi], b_start)}}});
            for (const auto &k : blk.at("path")) if (k.at("timeMs").get<double>() > ns + 12.0) np.push_back(k);
            blk["path"] = std::move(np);
            normalize_path(blk);
          }
          double v1 = b_start + 80.0 + shift_a, v2 = b_start + 280.0 + shift_a;
          blk = visit_box(blk, v1, v1 + 45.0, [&](double) { return hold_obj->point; }, 4.0, false);
          blk = visit_box(blk, v2, v2 + 45.0, [&](double) { return hold_obj->point; }, 4.0, false);
          cand["contacts"][bi] = std::move(blk);

          // 3. Advance c_next backward to arc->time - 23 and follow arc
          json nxt = cand["contacts"][ni];
          double new_ns = arc->time - 23.0;
          Point p0 = s.target(*arc, arc->time);
          json np = json::array({{{"timeMs", new_ns}, {"point", p0}}, {{"timeMs", new_ns + 8.0}, {"point", p0}}});
          for (const auto &k : nxt.at("path")) if (k.at("timeMs").get<double>() > new_ns + 12.0) np.push_back(k);
          nxt["startMs"] = new_ns;
          nxt["path"] = std::move(np);
          normalize_path(nxt);
          nxt = overlay_fn(nxt, new_ns + 8.0 + shift_a, arc->end + 20.0 + shift_a,
              [&](double t) { return s.target(*arc, std::clamp(t, arc->time, arc->end)); }, 4.0, false);
          cand["contacts"][ni] = std::move(nxt);
          return cand;
        };
        if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2MigrateDownAndAdvanceSuccessor", builder)) {
          step_improved = true; any_progress = true; break;
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// G3 + C5: Qualia-style Ground-Hold Anti-Dye Isolation & Dual-Calendar Branch Transfer
// Handles Qualia 33s (C68/C70/C71/C72-74), 83s (C165/C166/C167/C168), 86s (C173/C174/C175/C176-178)
bool run_ground_antidye_and_branch_transfer(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 8; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");

    bool step_improved = false;

    // Part A: Ground-Hold accidental dye isolation + extend next same-finger contact + swap blocked downs (Qualia 33s)
    for (const auto &e : rep.at("issues")) {
      if (step_improved) break;
      if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
      auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (oit == obj_by_id.end() || oit->second->kind != "arc") continue;
      const auto *arc = oit->second;
      int col = int(arc->arc.color);

      // Find earlier cooldown-start of `col` within 1000ms on a ground-Hold contact `c_bad`
      std::string bad_id;
      double acq_t = -1.0;
      for (const auto &d : dye) {
        double dt = d.at("timeMs");
        if (dt > arc->time) break;
        if (dt >= arc->time - 1000.0 && d.value("color", -1) == col && d.value("kind", "") == "cooldown-start") {
          bad_id = d.value("contact", "");
        }
      }
      if (bad_id.empty()) continue;
      for (const auto &d : dye) {
        if (d.value("contact", "") == bad_id && d.value("color", -1) == col && d.value("kind", "") == "acquire") {
          acq_t = d.at("timeMs"); break;
        }
      }
      auto badi_opt = find_contact_idx(cs, bad_id);
      if (!badi_opt || acq_t < 0 || !is_index(cs[*badi_opt].at("finger"))) continue;
      std::size_t badi = *badi_opt;
      // Verify c_bad hits a ground Hold
      const judgment::Object *bad_hold = nullptr;
      for (const auto &h : rep.at("judgmentHits")) {
        if (h.value("contact", "") == bad_id) {
          auto hoit = obj_by_id.find(h.value("source", ""));
          if (hoit != obj_by_id.end() && hoit->second->kind == "hold") { bad_hold = hoit->second; break; }
        }
      }
      if (!bad_hold) continue;

      std::string f = cs[badi].at("finger");
      std::string opp_f = opp_index(f);
      // Find next contact `c_owner` on `f` covering arc->time
      auto own_opt = find_active_index_contact(cs, f, arc->time);
      if (!own_opt) continue;
      std::size_t oi = *own_opt;
      // Tightly connected same-color chain (gap <= 15ms so we don't jump into the next measure's arc!)
      double chain_end = arc->end;
      bool ext_c = true;
      while (ext_c) {
        ext_c = false;
        for (auto ai : s.arc_objects) {
          const auto &o = s.objects[ai];
          if (o.auxiliary || int(o.arc.color) != col) continue;
          if (o.time >= arc->time && o.time <= chain_end + 15.0 && o.end > chain_end + kEps) {
            chain_end = o.end; ext_c = true;
          }
        }
      }
      // Find peer contact `c_peer` on `opp_f` overlapping arc->time
      auto pi_opt = find_active_index_contact(cs, opp_f, arc->time + 30.0);
      const judgment::Object *peer_hold = nullptr;
      if (pi_opt) {
        for (const auto &h : rep.at("judgmentHits")) {
          if (h.value("contact", "") == cs[*pi_opt].at("id").get<std::string>()) {
            auto hoit = obj_by_id.find(h.value("source", ""));
            if (hoit != obj_by_id.end() && hoit->second->kind == "hold") { peer_hold = hoit->second; break; }
          }
        }
      }

      // Collect conflicting real-down contacts inside (cs[oi].endMs, chain_end + 650) sorted by startMs
      std::vector<std::size_t> swap_idxs;
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (!is_index(cs[j].at("finger")) || cs[j].at("pressSource").is_null()) continue;
        double sj = cs[j].at("startMs");
        if (sj > cs[oi].at("endMs").get<double>() && sj <= chain_end + 650.0) swap_idxs.push_back(j);
      }
      std::sort(swap_idxs.begin(), swap_idxs.end(), [&](std::size_t a, std::size_t b) {
        return cs[a].at("startMs").get<double>() < cs[b].at("startMs").get<double>();
      });

      auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
        json cand = best;
        // 1. Pull c_bad down to {bad_hold.x, -0.2} from acq_t - 28 to end - 4
        double b_end = cand["contacts"][badi].at("endMs");
        cand["contacts"][badi] = overlay_fn(cand["contacts"][badi], acq_t - 28.0 + shift_a, b_end - 4.0,
            [&](double) { return Point{bad_hold->point[0], -0.2}; }, 4.0, true);
        // 2. Extend c_owner to min(chain_end + 30, next_on_f_after_swap - 46) and follow col chain
        double next_on_f = 1e30;
        for (auto j : swap_idxs) {
          if (cand["contacts"][j].at("finger") == opp_f) {
            next_on_f = std::min(next_on_f, cand["contacts"][j].at("startMs").get<double>());
          }
        }
        double ext_e = std::min(chain_end + 30.0, next_on_f - 46.0);
        if (ext_e <= cand["contacts"][oi].at("startMs").get<double>() + 20.0) return std::nullopt;
        cand["contacts"][oi] = clip_contact(cand["contacts"][oi], cand["contacts"][oi].at("startMs"), ext_e);
        cand["contacts"][oi] = overlay_fn(cand["contacts"][oi], arc->time - 24.0 + shift_a, ext_e - 4.0,
            [&](double t) { return color_chain_target(s, col, t, path_at(cand["contacts"][oi], t)); }, 4.0, true);
        // 3. Crop peer before first swapped down & keep peer_hold visit
        if (pi_opt && !swap_idxs.empty()) {
          double first_sw = cand["contacts"][swap_idxs[0]].at("startMs");
          double p_cut = first_sw - 39.0;
          if (p_cut > cand["contacts"][*pi_opt].at("startMs").get<double>() + 20.0 && p_cut < cand["contacts"][*pi_opt].at("endMs").get<double>()) {
            cand["contacts"][*pi_opt] = clip_contact(cand["contacts"][*pi_opt], cand["contacts"][*pi_opt].at("startMs"), p_cut);
            if (peer_hold) {
              cand["contacts"][*pi_opt] = overlay_fn(cand["contacts"][*pi_opt], p_cut - 90.0 + shift_a, p_cut - 20.0 + shift_a,
                  [&](double) { return peer_hold->point; }, 4.0, true);
            }
          }
        }
        // 4. Swap L<->R on conflicting downstream real downs (with down phase shift)
        for (auto j : swap_idxs) {
          cand["contacts"][j]["finger"] = opp_index(cand["contacts"][j].at("finger"));
          if (std::abs(shift_d) > kEps) {
            double sj = cand["contacts"][j].at("startMs"), ej = cand["contacts"][j].at("endMs");
            if (ej - sj <= 10.0) {
              cand["contacts"][j]["startMs"] = sj + shift_d;
              cand["contacts"][j]["endMs"] = ej + shift_d;
              for (auto &k : cand["contacts"][j]["path"]) k["timeMs"] = k.at("timeMs").get<double>() + shift_d;
            } else {
              Point p0 = path_at(cand["contacts"][j], sj);
              cand["contacts"][j]["startMs"] = sj + shift_d;
              json np = json::array({{{"timeMs", sj + shift_d}, {"point", p0}}, {{"timeMs", sj + 8.0 + shift_d}, {"point", p0}}});
              for (const auto &k : cand["contacts"][j].at("path")) if (k.at("timeMs").get<double>() > sj + 12.0) np.push_back(k);
              cand["contacts"][j]["path"] = std::move(np);
              normalize_path(cand["contacts"][j]);
            }
          }
        }
        return cand;
      };
      if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2GroundHoldAntiDyeAndSwap", builder)) {
        step_improved = true; any_progress = true; break;
      }
    }
    if (step_improved) continue;

    // Part B: Dual-Calendar Branch Transfer at T003 bifurcation (Qualia 86s: C173/C174/C175/C176-178)
    for (const auto &e : rep.at("issues")) {
      if (step_improved) break;
      if (e.at("rule") != "T003" || e.at("sources").size() < 2) continue;
      auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (oit == obj_by_id.end() || oit->second->kind != "arc") continue;
      const auto *arc = oit->second;
      int col = int(arc->arc.color);
      int opp_col = 1 - col;
      auto main_opt = find_contact_idx(cs, e.at("sources")[1].get<std::string>());
      if (!main_opt || !is_index(cs[*main_opt].at("finger"))) continue;
      std::size_t mi = *main_opt;
      std::string mf = cs[mi].at("finger");
      std::string of = opp_index(mf);
      auto opp_opt = find_active_index_contact(cs, of, arc->time);
      if (!opp_opt) continue;
      std::size_t oi = *opp_opt;

      // Look for a no-down successor `c_del` right after cs[mi].endMs on `mf`
      std::optional<std::size_t> del_opt;
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (cs[j].at("finger") == mf && cs[j].at("pressSource").is_null() &&
            std::abs(cs[j].at("startMs").get<double>() - cs[mi].at("endMs").get<double>()) <= 15.0) {
          del_opt = j; break;
        }
      }
      if (!del_opt) continue;
      double opp_target_end = cs[*del_opt].at("endMs").get<double>() + 17.0;
      double main_target_end = arc->end + 40.0;

      // Find real downs on `of` inside (cs[oi].endMs, opp_target_end - 50) to migrate to `mf`
      std::vector<std::size_t> mig_idxs;
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (cs[j].at("finger") == of && !cs[j].at("pressSource").is_null() &&
            cs[j].at("startMs").get<double>() > cs[oi].at("endMs").get<double>() &&
            cs[j].at("startMs").get<double>() <= opp_target_end - 50.0) {
          mig_idxs.push_back(j);
        }
      }
      std::sort(mig_idxs.begin(), mig_idxs.end(), [&](std::size_t a, std::size_t b) {
        return cs[a].at("startMs").get<double>() < cs[b].at("startMs").get<double>();
      });
      // Optional trailing no-down on `mf` right after opp_target_end (e.g. C178)
      std::optional<std::size_t> trail_opt;
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (j != *del_opt && cs[j].at("finger") == mf && cs[j].at("pressSource").is_null() &&
            cs[j].at("startMs").get<double>() >= opp_target_end - 30.0 &&
            cs[j].at("startMs").get<double>() <= opp_target_end + 80.0) {
          trail_opt = j; break;
        }
      }
      // Check for any E001 Arc inside [main_target_end, opp_target_end]
      const judgment::Object *extra_arc = nullptr;
      for (const auto &e2 : rep.at("issues")) {
        if (e2.at("rule") == "E001" && !e2.at("sources").empty()) {
          auto it2 = obj_by_id.find(e2.at("sources")[0].get<std::string>());
          if (it2 != obj_by_id.end() && it2->second->kind == "arc" &&
              it2->second->time >= main_target_end && it2->second->end <= opp_target_end + 50.0) {
            extra_arc = it2->second; break;
          }
        }
      }

      auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
        json cand = best;
        // 1. Main contact finishes `arc` (col)
        cand["contacts"][mi] = clip_contact(cand["contacts"][mi], cand["contacts"][mi].at("startMs"), main_target_end);
        cand["contacts"][mi] = overlay_fn(cand["contacts"][mi], arc->time - 40.0 + shift_a, main_target_end - 4.0,
            [&](double t) { return s.target(*arc, std::clamp(t, arc->time, arc->end)); }, 4.0, true);
        // 2. Opp contact extends to opp_target_end following opp_col
        cand["contacts"][oi] = clip_contact(cand["contacts"][oi], cand["contacts"][oi].at("startMs"), opp_target_end);
        cand["contacts"][oi] = overlay_fn(cand["contacts"][oi], arc->time - 40.0 + shift_a, opp_target_end - 4.0,
            [&](double t) { return color_chain_target(s, opp_col, t, path_at(cand["contacts"][oi], t)); }, 4.0, true);
        // 3. Migrate real downs from `of` to `mf`
        for (auto j : mig_idxs) {
          cand["contacts"][j]["finger"] = mf;
          if (std::abs(shift_d) > kEps) {
            double sj = cand["contacts"][j].at("startMs");
            Point p0 = path_at(cand["contacts"][j], sj);
            cand["contacts"][j]["startMs"] = sj + shift_d;
            json np = json::array({{{"timeMs", sj + shift_d}, {"point", p0}}, {{"timeMs", sj + 8.0 + shift_d}, {"point", p0}}});
            for (const auto &k : cand["contacts"][j].at("path")) if (k.at("timeMs").get<double>() > sj + 12.0) np.push_back(k);
            cand["contacts"][j]["path"] = std::move(np);
            normalize_path(cand["contacts"][j]);
          }
        }
        // 4. Last migrated contact absorbs trailing no-down (C178) and visits extra_arc (O385)
        if (!mig_idxs.empty()) {
          std::size_t last_m = mig_idxs.back();
          if (trail_opt) {
            json tr = best["contacts"][*trail_opt];
            double tr_end = tr.at("endMs");
            cand["contacts"][last_m] = clip_contact(cand["contacts"][last_m], cand["contacts"][last_m].at("startMs"), tr_end);
            cand["contacts"][last_m] = overlay_fn(cand["contacts"][last_m], opp_target_end, tr_end,
                [&](double t) { return path_at(tr, t); }, 1.0, true);
          }
          if (extra_arc) {
            cand["contacts"][last_m] = overlay_fn(cand["contacts"][last_m], extra_arc->time - 24.0 + shift_a, extra_arc->end + 12.0 + shift_a,
                [&](double t) { return s.target(*extra_arc, std::clamp(t, extra_arc->time, extra_arc->end)); }, 4.0, true);
          }
        }
        // Delete absorbed no-down contacts
        std::set<std::string> drop_ids = {best["contacts"][*del_opt].at("id")};
        if (trail_opt && !mig_idxs.empty()) drop_ids.insert(best["contacts"][*trail_opt].at("id"));
        json ncs = json::array();
        for (auto &c : cand["contacts"]) if (!drop_ids.count(c.at("id"))) ncs.push_back(std::move(c));
        cand["contacts"] = std::move(ncs);
        return cand;
      };
      if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2DualCalendarBranchTransfer", builder)) {
        step_improved = true; any_progress = true; break;
      }
    }
    if (step_improved) continue;

    // Part C: Peer Extension + Sky-Down Transfer Taking Saved Tail + Ground Anti-Dye (Qualia 83s: C165/C166/C167/C168)
    for (const auto &e : rep.at("issues")) {
      if (step_improved) break;
      if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
      auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (oit == obj_by_id.end() || oit->second->kind != "arc") continue;
      const auto *arc = oit->second;
      int col = int(arc->arc.color);
      int opp_col = 1 - col;
      double chain_end = connected_chain_end(s, col, arc->time, arc->end);

      // Find contact `c_ext` ending right inside/before chain_end whose finger has a real-down `c_mig` right after
      std::optional<std::size_t> ext_opt, mig_opt, peer_opt;
      for (std::size_t i = 0; i < cs.size(); ++i) {
        if (!is_index(cs[i].at("finger"))) continue;
        double si = cs[i].at("startMs"), ei = cs[i].at("endMs");
        if (si < arc->time && ei >= arc->time - 50.0 && ei < chain_end - 20.0) {
          ext_opt = i; break;
        }
      }
      if (!ext_opt) continue;
      std::string ef = cs[*ext_opt].at("finger");
      std::string pf = opp_index(ef);
      double e_end = cs[*ext_opt].at("endMs");
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (cs[j].at("finger") == ef && !cs[j].at("pressSource").is_null() &&
            cs[j].at("startMs").get<double>() > e_end && cs[j].at("startMs").get<double>() <= chain_end + 20.0) {
          mig_opt = j; break;
        }
      }
      peer_opt = find_active_index_contact(cs, pf, arc->time);
      if (!mig_opt || !peer_opt) continue;
      if (cs[*peer_opt].at("endMs").get<double>() < chain_end + 200.0) continue;

      // Optional ground-Tap/Hold contact `c_guard` on `ef` right after chain_end (e.g. C168)
      std::optional<std::size_t> guard_opt;
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (cs[j].at("finger") == ef && !cs[j].at("pressSource").is_null() &&
            cs[j].at("startMs").get<double>() >= chain_end + 30.0 &&
            cs[j].at("startMs").get<double>() <= cs[*peer_opt].at("endMs").get<double>() - 50.0) {
          guard_opt = j; break;
        }
      }
      // Find ground Hold active during [cs[*mig_opt].startMs, chain_end + 40]
      const judgment::Object *mid_hold = nullptr;
      for (const auto &o : s.objects) {
        if (o.kind == "hold" && o.time <= cs[*mig_opt].at("startMs").get<double>() + 80.0 && o.end >= chain_end) {
          mid_hold = &o; break;
        }
      }
      // Find opp_col arcs inside [chain_end, cs[*peer_opt].endMs]
      std::vector<const judgment::Object *> tail_arcs;
      for (auto ai : s.arc_objects) {
        const auto &o = s.objects[ai];
        if (o.auxiliary || int(o.arc.color) != opp_col) continue;
        if (o.time >= chain_end && o.end <= cs[*peer_opt].at("endMs").get<double>() + 20.0) tail_arcs.push_back(&o);
      }

      auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
        json cand = best;
        json orig_peer = cand["contacts"][*peer_opt];
        double peer_orig_end = orig_peer.at("endMs");
        double ext_target = chain_end + 35.0;
        // 1. Trim peer to e_end
        cand["contacts"][*peer_opt] = clip_contact(orig_peer, orig_peer.at("startMs"), e_end);
        // 2. Extend c_ext to ext_target following `col`
        cand["contacts"][*ext_opt] = clip_contact(cand["contacts"][*ext_opt], cand["contacts"][*ext_opt].at("startMs"), ext_target);
        cand["contacts"][*ext_opt] = overlay_fn(cand["contacts"][*ext_opt], arc->time - 24.0 + shift_a, ext_target - 4.0,
            [&](double t) { return color_chain_target(s, col, t, path_at(cand["contacts"][*ext_opt], t)); }, 4.0, true);
        // 3. Migrate c_mig to `pf`, extend to peer_orig_end, reconnect saved orig_peer path at ext_target + 5
        json mig = clip_contact(cand["contacts"][*mig_opt], cand["contacts"][*mig_opt].at("startMs"), peer_orig_end);
        mig["finger"] = pf;
        if (std::abs(shift_d) > kEps) {
          double sm = mig.at("startMs");
          Point p0 = path_at(cand["contacts"][*mig_opt], sm);
          mig["startMs"] = sm + shift_d;
          json np = json::array({{{"timeMs", sm + shift_d}, {"point", p0}}, {{"timeMs", sm + 8.0 + shift_d}, {"point", p0}}});
          for (const auto &k : mig.at("path")) if (k.at("timeMs").get<double>() > sm + 12.0) np.push_back(k);
          mig["path"] = std::move(np);
          normalize_path(mig);
        }
        mig = overlay_fn(mig, ext_target + 5.0, peer_orig_end, [&](double t) { return path_at(orig_peer, t); }, 1.0, true);
        if (mid_hold) {
          double m_lo = cand["contacts"][*mig_opt].at("startMs").get<double>() + 56.0 + shift_a;
          mig = overlay_fn(mig, m_lo, m_lo + 115.0, [&](double) { return mid_hold->point; }, 4.0, true);
        }
        for (auto *ta : tail_arcs) {
          double mid = 0.5 * (ta->time + ta->end) + shift_a;
          mig = overlay_fn(mig, std::max(ext_target + 20.0, mid - 30.0), std::min(peer_orig_end - 8.0, mid + 30.0),
              [&](double t) { return s.target(*ta, std::clamp(t, ta->time, ta->end)); }, 4.0, true);
        }
        cand["contacts"][*mig_opt] = std::move(mig);
        // 4. Keep c_guard strictly on ground y=-0.2 after its 8ms tap prefix so it never steals opp_col
        if (guard_opt) {
          json g = cand["contacts"][*guard_opt];
          double gs = g.at("startMs"), ge = g.at("endMs");
          Point gp = path_at(g, gs);
          g["path"] = json::array({
            {{"timeMs", gs}, {"point", gp}},
            {{"timeMs", gs + 8.0}, {"point", gp}},
            {{"timeMs", gs + 12.0}, {"point", Point{gp[0], -0.2}}},
            {{"timeMs", ge}, {"point", Point{gp[0], -0.2}}},
          });
          normalize_path(g);
          cand["contacts"][*guard_opt] = std::move(g);
        }
        return cand;
      };
      if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2PeerExtensionAndSkyTailTransfer", builder)) {
        step_improved = true; any_progress = true; break;
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

} // namespace

void stage2_wave3_pass(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    std::chrono::steady_clock::time_point outer_deadline);

void stage2_wave2_pass(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    std::chrono::steady_clock::time_point outer_deadline) {
  auto is_clean = [](const json &p) {
    return p.at("report").at("status") == "valid" &&
           p.at("report").at("timelineAudit").at("ambiguities").empty();
  };
  auto run_slice = [&](int ms, auto fn) {
    if (is_clean(best)) return;
    repair_deadline = std::min(outer_deadline, std::chrono::steady_clock::now() + std::chrono::milliseconds(ms));
    try { fn(); } catch (const RepairDeadlineReached &) {}
  };

  const int cur_peak = best.at("report").at("physicalContactPeak").get<int>();
  const bool has_t003_or_amb = !best.at("report").at("timelineAudit").at("ambiguities").empty() || [&]() {
    for (const auto &e : best.at("report").at("issues")) if (e.at("rule") == "T003") return true;
    return false;
  }();
  run_slice(1500, [&] { run_simultaneous_color_priority_pairs(s, nec, best, history, audit); });
  run_slice(1200, [&] { run_t003_retreat_and_exclusive(s, nec, best, history, audit); });
  if ((has_t003_or_amb && best.at("report").at("issues").size() <= 35) || cur_peak <= 2) {
    run_slice(1400, [&] { run_paired_owner_closure(s, nec, best, history, audit); });
  }
  if (cur_peak <= 2) {
    run_slice(3500, [&] { run_asymmetric_route_handoff_and_suffix_swap(s, nec, best, history, audit); });
    run_slice(1200, [&] { run_migrate_down_and_advance_successor(s, nec, best, history, audit); });
    run_slice(1800, [&] { run_ground_antidye_and_branch_transfer(s, nec, best, history, audit); });
  }
  if (!is_clean(best)) {
    stage2_wave3_pass(s, nec, best, history, audit, outer_deadline);
  }
  repair_deadline = outer_deadline;
}

} // namespace arcaea::schedule::stage2_util
