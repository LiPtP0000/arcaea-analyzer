#include "arcaea/execution/stage2_historical_integration.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/schedule.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace arcaea::schedule::stage2_util {
namespace {

using Builder = std::function<std::optional<json>(double, double)>;

std::optional<std::size_t> contact_index(const json &cs, const std::string &id) {
  for (std::size_t i = 0; i < cs.size(); ++i)
    if (cs[i].at("id") == id) return i;
  return std::nullopt;
}

std::string unused_id(const json &cs, const std::string &prefix) {
  std::string id = prefix;
  for (std::size_t n = 0; contact_index(cs, id); ++n)
    id = prefix + "/" + std::to_string(n);
  return id;
}

// Extend using actual Source geometry rather than source annotations in the
// plan. Existing path knots, including discrete input excursions, stay intact.
json follow_tail(const judgment::Source &s, const json &orig,
                 const judgment::Object &o, double stop) {
  json c = orig;
  const double end = c.at("endMs");
  if (stop <= end) return c;
  for (double t = end + 4.0; t < stop; t += 4.0) {
    repair_checkpoint();
    const Point fallback = s.target(o, t);
    push_knot(c["path"], t, o.kind == "arc"
        ? color_chain_target(s, static_cast<int>(o.arc.color), t, fallback) : fallback);
  }
  push_knot(c["path"], stop, s.target(o, stop));
  c["endMs"] = stop;
  return c;
}

bool protected_split(const judgment::Source &s, json &cand,
                     const json &orig, std::size_t index,
                     double up, double down, int color) {
  const double start = orig.at("startMs"), end = orig.at("endMs");
  if (up <= start + 8.0 || down >= end || down <= up) return false;
  cand["contacts"][index] = clip_contact(orig, start, up);
  json tail = clip_contact(orig, down, end);
  tail["id"] = unused_id(cand.at("contacts"),
      orig.at("id").get<std::string>() + "/historical-refresh");
  tail["pressSource"] = nullptr;
  cand["contacts"].insert(cand["contacts"].begin() + index + 1, std::move(tail));
  // A declared protection token is insufficient: require the actual replay
  // to consume it on this exact owner. Every phase reconstructs from time zero.
  const auto replay = check(s, cand);
  for (const auto &d : replay.at("timelineAudit").at("dye"))
    if (d.value("kind", "") == "protected-up" &&
        d.value("contact", "") == orig.at("id").get<std::string>() &&
        d.value("color", -1) == color &&
        std::abs(d.at("timeMs").get<double>() - up) < kEps) return true;
  return false;
}

bool refresh_owner(const judgment::Source &s, const Necessity &nec,
                   json &best, json &history, json &audit,
                   const judgment::Object &o, double time, double phase) {
  const json snapshot = best;
  const auto &cs = snapshot.at("contacts");
  const auto &dye = snapshot.at("report").at("timelineAudit").at("dye");
  const int color = static_cast<int>(o.arc.color);
  // Infer the blocking owner from actual acquisitions, including those before
  // the failing object. The global token can have been earned by another group.
  std::string owner;
  for (const auto &d : dye) {
    if (d.at("timeMs").get<double>() > time) break;
    if (d.value("color", -1) != color) continue;
    const std::string kind = d.value("kind", "");
    if (kind == "acquire") owner = d.value("contact", "");
    if (kind == "protected-up" || kind == "cooldown-start" ||
        kind == "proximity-release") owner.clear();
  }
  auto index = contact_index(cs, owner);
  if (!index || !is_index(cs[*index].at("finger"))) return false;
  const json original = cs[*index];
  for (double lead : {3.0, 4.0, 6.0}) {
    repair_checkpoint();
    Builder build = [&](double a, double b) -> std::optional<json> {
      json cand = snapshot;
      const double up = time - lead * phase + a;
      const double down = time - phase + b;
      if (!protected_split(s, cand, original, *index, up, down, color))
        return std::nullopt;
      auto &tail = cand["contacts"][*index + 1];
      tail = overlay_exclusive(s, tail, down, time + 4.0 * phase,
                               color, .18, .22, 1.0, false);
      return cand;
    };
    if (certify_and_apply(s, nec, best, history, audit,
                         "HistoricalProtectedOwnerRefresh", build)) return true;
  }
  return false;
}

bool pair_reentry(const judgment::Source &s, const Necessity &nec,
                  json &best, json &history, json &audit,
                  double time, double phase) {
  const json snapshot = best;
  const auto &cs = snapshot.at("contacts");
  const auto &dye = snapshot.at("report").at("timelineAudit").at("dye");
  std::set<std::string> seen;
  for (auto it = dye.rbegin(); it != dye.rend(); ++it) {
    repair_checkpoint();
    if (it->value("kind", "") != "acquire") continue;
    const double acquired = it->at("timeMs");
    if (acquired > time || time - acquired > 3500.0) continue;
    auto index = contact_index(cs, it->value("contact", ""));
    if (!index || !is_index(cs[*index].at("finger"))) continue;
    const auto i = *index;
    for (std::size_t j = 0; j < cs.size(); ++j) {
      if (i == j || !is_index(cs[j].at("finger")) ||
          cs[i].at("finger") == cs[j].at("finger") ||
          cs[j].at("startMs").get<double>() > acquired ||
          cs[j].at("endMs").get<double>() <= acquired) continue;
      const std::string key = json::array({std::min(i, j), std::max(i, j), acquired}).dump();
      if (!seen.insert(key).second) continue;
      // Color numbers are inferred from the Source, never assumed binary.
      std::set<int> colors;
      for (auto ai : s.arc_objects) {
        const auto &arc = s.objects[ai];
        if (!arc.auxiliary && s.present(arc, acquired))
          colors.insert(static_cast<int>(arc.arc.color));
      }
      if (colors.size() != 2) continue;
      for (int first : colors) for (double duration : {4.0, 6.0}) {
        const int second = *std::find_if(colors.begin(), colors.end(),
            [&](int c) { return c != first; });
        Builder build = [&](double a, double b) -> std::optional<json> {
          json cand = snapshot;
          cand["contacts"][i] = overlay_exclusive(s, cs[i], acquired - phase + a,
              acquired + duration * phase + b, first);
          cand["contacts"][j] = overlay_exclusive(s, cs[j], acquired - phase + a,
              acquired + duration * phase + b, second);
          return cand;
        };
        if (certify_and_apply(s, nec, best, history, audit,
                             "HistoricalExclusivePairReentry", build)) return true;
      }
    }
  }
  return false;
}

bool carry_calendar(const judgment::Source &s, const Necessity &nec,
                    json &best, json &history, json &audit,
                    const judgment::Object &o, double time, double phase) {
  const json snapshot = best;
  const auto &cs = snapshot.at("contacts");
  const auto &rep = snapshot.at("report");
  const int color = static_cast<int>(o.arc.color);
  const double cooldown = judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  for (const auto &d : rep.at("timelineAudit").at("dye")) {
    repair_checkpoint();
    if (d.value("kind", "") != "cooldown-start" || d.value("color", -1) != color ||
        d.at("timeMs").get<double>() > time || time - d.at("timeMs").get<double>() > cooldown) continue;
    auto index = contact_index(cs, d.value("contact", ""));
    if (!index || !is_index(cs[*index].at("finger"))) continue;
    const auto i = *index;
    const double end = cs[i].at("endMs");
    const std::string finger = cs[i].at("finger");
    for (std::size_t j = 0; j < cs.size(); ++j) {
      if (i == j || !is_index(cs[j].at("finger")) || !cs[j].at("pressSource").is_null()) continue;
      const double seam = cs[j].at("startMs");
      if (seam < end || seam > end + 2.0 * cooldown || cs[j].at("endMs").get<double>() <= time) continue;
      bool owns = false;
      for (const auto &h : rep.at("judgmentHits")) {
        if (h.at("contact") != cs[j].at("id")) continue;
        for (auto ai : s.arc_objects)
          if (s.objects[ai].id == h.at("source") && static_cast<int>(s.objects[ai].arc.color) == color) owns = true;
      }
      if (!owns) continue;
      for (double lead : {1.5, 4.0, 2.0}) {
        Builder build = [&](double a, double b) -> std::optional<json> {
          json cand = snapshot;
          const bool swap = cs[j].at("finger") != finger;
          for (std::size_t k = 0; k < cs.size(); ++k) {
            if (k == i || k == j || !is_index(cs[k].at("finger"))) continue;
            const double start = cs[k].at("startMs"), stop = cs[k].at("endMs");
            if (swap && start >= end) {
              cand["contacts"][k]["finger"] = opp_index(cs[k].at("finger"));
            } else if (cs[k].at("finger") != finger && start < end && stop > end) {
              const double cut = end - lead * phase + a;
              if (cut <= start + 8.0) return std::nullopt;
              cand["contacts"][k] = clip_contact(cs[k], start, cut);
            } else if (!swap && cs[k].at("finger") == finger && start >= end && start < seam) {
              if (cs[k].at("pressSource").is_null()) return std::nullopt;
              cand["contacts"][k]["finger"] = opp_index(finger);
            }
          }
          json joined = clip_contact(cs[i], cs[i].at("startMs"), end + a);
          const double join = std::max(end + a, seam + b);
          push_knot(joined["path"], join, path_at(cs[j], join));
          for (const auto &k : cs[j].at("path"))
            if (k.at("timeMs").get<double>() > join) joined["path"].push_back(k);
          joined["endMs"] = std::max(join, cs[j].at("endMs").get<double>());
          normalize_path(joined);
          // Recover duties clipped from the yielding peer at the seam.
          for (const auto &h : rep.at("judgmentHits")) {
            const double hit = h.at("timeMs");
            if (hit < end - phase || hit > join + phase) continue;
            auto k = contact_index(cs, h.at("contact"));
            if (!k || cand["contacts"][*k].at("endMs").get<double>() >= hit) continue;
            for (const auto &duty : s.objects)
              if (duty.id == h.at("source") && (duty.kind == "hold" || duty.kind == "arc"))
                joined = overlay_fn(joined, hit - 3.0 * phase, hit + 3.0 * phase,
                    [&](double t) { return s.target(duty, t); }, 4.0);
          }
          joined = overlay_exclusive(s, joined, o.end - 2.0 * phase,
                                     o.end + 3.0 * phase, color);
          cand["contacts"][i] = std::move(joined);
          cand["contacts"].erase(cand["contacts"].begin() + j);
          return cand;
        };
        if (certify_and_apply(s, nec, best, history, audit,
                             "HistoricalOwnerCalendarSplice", build)) return true;
      }
    }
  }
  return false;
}

bool continuous_visit(const judgment::Source &s, const Necessity &nec,
                      json &best, json &history, json &audit,
                      const judgment::Object &o, double lo, double hi, double phase) {
  const json snapshot = best;
  const auto &cs = snapshot.at("contacts");
  for (std::size_t i = 0; i < cs.size(); ++i) {
    repair_checkpoint();
    if (!is_index(cs[i].at("finger")) || cs[i].at("startMs").get<double>() > hi + 500.0 ||
        cs[i].at("endMs").get<double>() < lo - 500.0) continue;
    for (double fraction : {.5, .3, .7}) for (int mode : {0, 1, 2, 3}) {
      if (mode == 3 && !cs[i].at("pressSource").is_null()) continue;
      const double visit = lo + fraction * (hi - lo);
      Builder build = [&](double a, double b) -> std::optional<json> {
        json cand = snapshot;
        const double stop = std::max(cs[i].at("endMs").get<double>(), visit + 3.0 * phase + b);
        // Full replay handles neighboring calendars; avoid predictable overlap.
        const double next = next_contact_start(cs, cs[i].at("finger"), cs[i].at("startMs"));
        if (stop >= next) return std::nullopt;
        json original = cs[i];
        if (mode == 3) {
          const double start = std::min(original.at("startMs").get<double>(), visit - 3.0 * phase + a);
          for (std::size_t j = 0; j < cs.size(); ++j)
            if (j != i && cs[j].at("finger") == original.at("finger") &&
                cs[j].at("startMs").get<double>() < original.at("startMs").get<double>() &&
                cs[j].at("endMs").get<double>() >= start) return std::nullopt;
          original = clip_contact(original, start, original.at("endMs"));
        }
        json c = follow_tail(s, original, o, stop);
        if (mode == 1 && o.kind == "arc") {
          c = overlay_exclusive(s, c, visit - 2.0 * phase + a,
              visit + 2.0 * phase + b, static_cast<int>(o.arc.color));
        } else if (mode == 2) {
          c = visit_box(c, visit - 2.0 * phase + a, visit + 2.0 * phase + b,
              [&](double t) { return s.target(o, t); }, 4.0, true);
        } else {
          c = overlay_fn(c, visit - 2.0 * phase + a, visit + 2.0 * phase + b,
              [&](double t) { return s.target(o, t); });
        }
        cand["contacts"][i] = std::move(c);
        return cand;
      };
      if (certify_and_apply(s, nec, best, history, audit,
                           "HistoricalContinuousTailVisit", build)) return true;
    }
  }
  // A free index can recover an unowned window without a physical down.
  // Also clamp into the actual free gap when a preceding contact ends inside [lo, hi].
  for (const std::string finger : {"L.index", "R.index"}) {
    double prev_end = -1e9, next_start = 1e9;
    for (const auto &c : cs) {
      if (c.at("finger") != finger) continue;
      const double cs_s = c.at("startMs"), cs_e = c.at("endMs");
      if (cs_e < hi - phase) prev_end = std::max(prev_end, cs_e);
      if (cs_s > lo + phase) next_start = std::min(next_start, cs_s);
    }
    std::vector<std::pair<double, double>> windows;
    for (double fraction : {.15, .35, .55}) {
      windows.push_back({lo + fraction * (hi - lo), hi + 3.0 * phase + 4.0});
    }
    if (prev_end > lo - 2.0 * phase && prev_end < hi - 2.0 * phase) {
      const double g_lo = prev_end + phase + 4.0;
      const double g_hi = std::min(next_start - phase - 4.0, std::max(hi, o.end) + 2.0 * phase);
      if (g_hi > g_lo + 40.0) windows.push_back({g_lo, g_hi});
      // Also try lifting before o.end so an idle visit does not consume a
      // group-protection token earned at o.end needed by a downstream Arc.
      const double pre_end_hi = std::min(next_start - phase - 4.0, o.end - 1.5 * phase);
      if (pre_end_hi > g_lo + 40.0) windows.push_back({g_lo, pre_end_hi});
    }
    for (const auto &window : windows) {
      const auto &w_lo = window.first;const auto &w_hi = window.second;
      Builder build = [&](double a, double b) -> std::optional<json> {
        json cand = snapshot;
        const double start = w_lo + a, stop = w_hi + b;
        if (start >= stop - 8.0) return std::nullopt;
        for (const auto &c : cs)
          if (c.at("finger") == finger && c.at("startMs").get<double>() <= stop + 1.0 &&
              c.at("endMs").get<double>() >= start - 1.0) return std::nullopt;
        json path = json::array();
        for (double t = start; t < stop; t += 4.0) {
          repair_checkpoint();
          push_knot(path, t, s.target(o, t));
        }
        push_knot(path, stop, s.target(o, stop));
        cand["contacts"].push_back({
            {"id", unused_id(cs, "historical-idle/" + o.id + "/" + finger)},
            {"finger", finger}, {"startMs", start}, {"endMs", stop},
            {"path", path}, {"pressSource", nullptr},
            {"sources", json::array({o.id})}});
        return cand;
      };
      if (certify_and_apply(s, nec, best, history, audit,
                           "HistoricalIdleWindowVisit", build)) return true;
    }
  }
  return false;
}

bool cooldown_hold_through_offload(const judgment::Source &s, const Necessity &nec,
                                   json &best, json &history, json &audit,
                                   const judgment::Object &o, double time, double phase) {
  if (o.kind != "arc") return false;
  const json snapshot = best;
  const auto &cs = snapshot.at("contacts");
  const auto &dye = snapshot.at("report").at("timelineAudit").at("dye");
  const int color = static_cast<int>(o.arc.color);
  // Find the exact cooldown-start event blocking this E006 Arc.
  std::string blocker_owner;
  double up_t = -1e9;
  for (const auto &d : dye) {
    const double dt = d.at("timeMs").get<double>();
    if (dt > time + kEps) break;
    if (d.value("color", -1) != color) continue;
    const std::string kind = d.value("kind", "");
    if (kind == "cooldown-start" && dt >= time - 1050.0) {
      blocker_owner = d.value("contact", "");
      up_t = dt;
    } else if (kind == "group-cooldown-clear" || kind == "proximity-release") {
      blocker_owner.clear();
    }
  }
  auto owner_idx = contact_index(cs, blocker_owner);
  if (!owner_idx || !is_index(cs[*owner_idx].at("finger"))) return false;
  const std::string owner_finger = cs[*owner_idx].at("finger");
  const std::string opp = opp_index(owner_finger);
  // Extend through all consecutive E006 issues of this color starting from o.
  double chain_end = o.end;
  for (const auto &e : snapshot.at("report").at("issues")) {
    if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
    for (auto ai : s.arc_objects) {
      const auto &ao = s.objects[ai];
      if (ao.id == e.at("sources")[0] && static_cast<int>(ao.arc.color) == color &&
          ao.time >= o.time - kEps && ao.time <= chain_end + 400.0) {
        chain_end = std::max(chain_end, ao.end);
      }
    }
  }
  // Collect all contacts on owner_finger intersecting (up_t, chain_end + 4*phase + 60].
  std::vector<std::size_t> blockers;
  double absorbed_end = chain_end;
  for (std::size_t i = 0; i < cs.size(); ++i) {
    if (i == *owner_idx || cs[i].at("finger") != owner_finger) continue;
    const double s_i = cs[i].at("startMs"), e_i = cs[i].at("endMs");
    if (s_i >= up_t - 1.0 && s_i <= chain_end + 2.0 * phase) {
      blockers.push_back(i);
    } else if (cs[i].at("pressSource").is_null() && s_i > chain_end + 2.0 * phase &&
               s_i <= chain_end + 4.0 * phase + 60.0) {
      blockers.push_back(i);
      absorbed_end = std::max(absorbed_end, e_i);
    }
  }
  if (blockers.empty() || blockers.size() > 8) return false;
  // Every blocker must be a short discrete press (or offloadable to opposite index / certified thumb).
  for (bool try_thumb : {false, true}) {
    for (bool keep_blocker_dur : {false, true}) {
      if (try_thumb && keep_blocker_dur) continue;
      for (double extra_tail : {2.0 * phase, 3.0 * phase, 0.5 * phase}) {
        repair_checkpoint();
        Builder build = [&](double a, double b) -> std::optional<json> {
          json cand = snapshot;
          const double stop = std::max(absorbed_end, chain_end + extra_tail) + b;
          // Extend owner_idx continuously across [up_t, stop] following color chain.
          json ext = follow_tail(s, cs[*owner_idx], o, stop);
          cand["contacts"][*owner_idx] = std::move(ext);
          std::vector<std::size_t> to_erase;
          bool swapped_after = false;
          double swap_time = 1e18;
          for (std::size_t bi : blockers) {
            const auto &bc = cs[bi];
            if (bc.at("pressSource").is_null()) {
              to_erase.push_back(bi);
              continue;
            }
            const double b_s = bc.at("startMs"), b_e = bc.at("endMs");
            double b_end = keep_blocker_dur ? b_e : std::min(b_e, b_s + 8.0);
            std::string target_finger = opp;
            bool fused_into_opp = false;
            if (try_thumb) {
              const double px = bc.at("path")[0].at("point")[0];
              std::array<std::string, 2> thumbs = px < 0.5
                  ? std::array<std::string, 2>{"L.thumb", "R.thumb"}
                  : std::array<std::string, 2>{"R.thumb", "L.thumb"};
              target_finger.clear();
              for (const auto &tf : thumbs) {
                bool busy = false;
                for (const auto &c : cand.at("contacts"))
                  if (c.at("finger") == tf && c.at("startMs").get<double>() <= b_end + phase &&
                      c.at("endMs").get<double>() >= b_s - phase) { busy = true; break; }
                if (!busy) { target_finger = tf; break; }
              }
              if (target_finger.empty()) return std::nullopt;
            } else {
              // Carve [b_s - 2*phase + a, b_end + phase] out of overlapping opp contacts that
              // started BEFORE b_s; if an opp contact starts at or near b_end, exchange future roles.
              const std::size_t cur_n = cand["contacts"].size();
              for (std::size_t oi = 0; oi < cur_n; ++oi) {
                if (oi == bi || cand["contacts"][oi].at("finger") != opp) continue;
                const double os = cand["contacts"][oi].at("startMs"), oe = cand["contacts"][oi].at("endMs");
                if (os >= b_s - kEps && os <= b_end + phase) {
                  swapped_after = true;
                  swap_time = std::min(swap_time, os);
                  continue;
                }
                if (os < b_s - kEps && oe >= b_s - phase) {
                  const double cut = b_s - 2.0 * phase + a;
                  const double ret = b_end + phase;
                  if (cut <= os + 8.0) return std::nullopt;
                  json orig_opp = cand["contacts"][oi];
                  cand["contacts"][oi] = clip_contact(orig_opp, os, cut);
                  if (ret < oe - 8.0) {
                    if (blockers.size() == 1 && keep_blocker_dur) {
                      // Fuse the single offloaded blocker directly into opp's suffix
                      // after its 8ms discrete down (e.g. protected-up tap+Arc continuation).
                      json fused = orig_opp;
                      fused["id"] = bc.at("id");
                      fused["finger"] = target_finger;
                      fused["startMs"] = b_s;
                      fused["pressSource"] = bc.at("pressSource");
                      json fpath = json::array();
                      Point bp = bc.at("path")[0].at("point").get<Point>();
                      push_knot(fpath, b_s, bp);
                      push_knot(fpath, b_s + 8.0, bp);
                      push_knot(fpath, b_s + 28.0, path_at(orig_opp, b_s + 28.0));
                      for (const auto &k : orig_opp.at("path"))
                        if (k.at("timeMs").get<double>() > b_s + 28.0) fpath.push_back(k);
                      fused["path"] = std::move(fpath);
                      cand["contacts"][bi] = std::move(fused);
                      fused_into_opp = true;
                    } else {
                      json suf = clip_contact(orig_opp, ret, oe);
                      suf["id"] = unused_id(cand["contacts"], orig_opp.at("id").get<std::string>() + "/ht-suf");
                      suf["pressSource"] = nullptr;
                      cand["contacts"].push_back(std::move(suf));
                    }
                  }
                }
              }
            }
            if (!fused_into_opp) {
              cand["contacts"][bi] = keep_blocker_dur ? bc : clip_contact(bc, b_s, b_end);
              cand["contacts"][bi]["finger"] = target_finger;
            }
          }
          if (swapped_after) {
            for (std::size_t k = 0; k < cand["contacts"].size(); ++k) {
              if (cand["contacts"][k].at("startMs").get<double>() >= swap_time - kEps &&
                  is_index(cand["contacts"][k].at("finger"))) {
                cand["contacts"][k]["finger"] = opp_index(cand["contacts"][k].at("finger"));
              }
            }
          }
          std::sort(to_erase.rbegin(), to_erase.rend());
          for (std::size_t idx : to_erase) cand["contacts"].erase(cand["contacts"].begin() + idx);
          return cand;
        };
        if (certify_and_apply(s, nec, best, history, audit,
                             try_thumb ? "HistoricalCooldownHoldThroughThumbOffload"
                                       : "HistoricalCooldownHoldThroughOppOffload",
                             build)) return true;
      }
    }
  }
  return false;
}

bool discrete_split(const judgment::Source &s, const Necessity &nec,
                    json &best, json &history, json &audit,
                    const judgment::Object &o, double phase) {
  const json snapshot = best;
  const auto &cs = snapshot.at("contacts");
  for (std::size_t i = 0; i < cs.size(); ++i) {
    repair_checkpoint();
    if (!is_index(cs[i].at("finger")) || cs[i].at("startMs").get<double>() >= o.time - 2.0 * phase ||
        cs[i].at("endMs").get<double>() <= o.time + 28.0) continue;
    for (double gap : {2.0, 3.0, 4.0}) {
      Builder build = [&](double a, double down_shift) -> std::optional<json> {
        const double cut = o.time - gap * phase + a, down = o.time + down_shift;
        if (cut <= cs[i].at("startMs").get<double>() + 8.0 || cut >= down) return std::nullopt;
        json cand = snapshot;
        cand["contacts"][i] = clip_contact(cs[i], cs[i].at("startMs"), cut);
        json tail = clip_contact(cs[i], down, cs[i].at("endMs"));
        tail["id"] = unused_id(cs, cs[i].at("id").get<std::string>() + "/historical-down");
        tail["pressSource"] = o.id;
        Point point = o.point;
        if (o.kind == "tap") point[1] = -.2;
        json path = json::array();
        push_knot(path, down, point);
        push_knot(path, down + 8.0, point);
        push_knot(path, down + 28.0, path_at(cs[i], down + 28.0));
        for (const auto &k : cs[i].at("path"))
          if (k.at("timeMs").get<double>() > down + 28.0) path.push_back(k);
        tail["path"] = std::move(path);
        cand["contacts"].insert(cand["contacts"].begin() + i + 1, std::move(tail));
        return cand;
      };
      if (certify_and_apply_down_phase(s, nec, best, history, audit,
                                     "HistoricalMissingDownSplit", build)) return true;
      // Also try a pure 8ms discrete tap split when the existing contact's suffix
      // is already covered by the opposite index (or only needs a later re-entry).
      Builder build_tap_only = [&](double a, double down_shift) -> std::optional<json> {
        const double cut = o.time - gap * phase + a, down = o.time + down_shift;
        if (cut <= cs[i].at("startMs").get<double>() + 8.0 || cut >= down) return std::nullopt;
        json cand = snapshot;
        cand["contacts"][i] = clip_contact(cs[i], cs[i].at("startMs"), cut);
        Point point = o.point;
        if (o.kind == "tap") point[1] = -.2;
        json tap = {
            {"id", unused_id(cs, cs[i].at("id").get<std::string>() + "/historical-tap")},
            {"finger", cs[i].at("finger")},
            {"startMs", down},
            {"endMs", down + 8.0},
            {"pressSource", o.id},
            {"sources", json::array({o.id})},
            {"path", json::array({{{"timeMs", down}, {"point", point}}, {{"timeMs", down + 8.0}, {"point", point}}})}};
        cand["contacts"].insert(cand["contacts"].begin() + i + 1, std::move(tap));
        return cand;
      };
      if (certify_and_apply_down_phase(s, nec, best, history, audit,
                                     "HistoricalMissingDownPureTapSplit", build_tap_only)) return true;
      // Also try swapping suffixes with an opposite-index contact starting at o.time
      // (so the co-timed opposite press takes over the old continuous carrier's color
      // while the split contact presses the missing discrete note and follows the peer's suffix).
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (j == i || cs[j].at("finger") != opp_index(cs[i].at("finger"))) continue;
        if (std::abs(cs[j].at("startMs").get<double>() - o.time) > 2.0) continue;
        if (cs[j].at("endMs").get<double>() <= o.time + 28.0) continue;
        Builder build_swap = [&](double a, double down_shift) -> std::optional<json> {
          const double cut = o.time - gap * phase + a, down = o.time + down_shift;
          if (cut <= cs[i].at("startMs").get<double>() + 8.0 || cut >= down) return std::nullopt;
          json cand = snapshot;
          cand["contacts"][i] = clip_contact(cs[i], cs[i].at("startMs"), cut);
          // Peer j keeps its opening press and takes over cs[i]'s suffix after o.time + 28.
          json peer_new = cs[j];
          peer_new["endMs"] = cs[i].at("endMs");
          json ppath = json::array();
          for (const auto &k : cs[j].at("path"))
            if (k.at("timeMs").get<double>() <= cs[j].at("startMs").get<double>() + 8.0 + kEps) ppath.push_back(k);
          push_knot(ppath, o.time + 28.0, path_at(cs[i], o.time + 28.0));
          for (const auto &k : cs[i].at("path"))
            if (k.at("timeMs").get<double>() > o.time + 28.0) ppath.push_back(k);
          peer_new["path"] = std::move(ppath);
          cand["contacts"][j] = std::move(peer_new);
          // Split tail on cs[i]'s finger presses o and takes over cs[j]'s suffix after down + 28.
          json tail = clip_contact(cs[j], down, cs[j].at("endMs"));
          tail["id"] = unused_id(cs, cs[i].at("id").get<std::string>() + "/historical-swap-down");
          tail["finger"] = cs[i].at("finger");
          tail["pressSource"] = o.id;
          Point point = o.point;
          if (o.kind == "tap") point[1] = 0.0;
          json tpath = json::array();
          push_knot(tpath, down, point);
          push_knot(tpath, down + 8.0, point);
          push_knot(tpath, down + 28.0, path_at(cs[j], down + 28.0));
          for (const auto &k : cs[j].at("path"))
            if (k.at("timeMs").get<double>() > down + 28.0) tpath.push_back(k);
          tail["path"] = std::move(tpath);
          cand["contacts"].push_back(std::move(tail));
          // Exchange future base-index roles after min(cs[i].endMs, cs[j].endMs) to keep calendar consistent.
          const double swap_after = std::min(cs[i].at("endMs").get<double>(), cs[j].at("endMs").get<double>());
          for (std::size_t k = 0; k < cs.size(); ++k) {
            if (k == i || k == j) continue;
            if (cand["contacts"][k].at("startMs").get<double>() > swap_after - kEps &&
                is_index(cand["contacts"][k].at("finger"))) {
              cand["contacts"][k]["finger"] = opp_index(cand["contacts"][k].at("finger"));
            }
          }
          return cand;
        };
        if (certify_and_apply_down_phase(s, nec, best, history, audit,
                                       "HistoricalMissingDownSuffixSwap", build_swap)) return true;
      }
    }
  }
  return false;
}

} // namespace

void run_unified_historical_e006_e001_closure(
    const judgment::Source &s, const Necessity &nec, json &best,
    json &history, json &audit) {
  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  std::map<std::string, const judgment::Object *> objects;
  for (const auto &o : s.objects) objects.emplace(o.id, &o);
  // Every commit strictly reduces the unresolved ledger. The shared repair
  // deadline bounds failed searches; snapshots prevent invalidated references.
  for (unsigned round = 0; round < 3; ++round) {
    repair_checkpoint();
    const json issues = best.at("report").at("issues");
    bool progress = false;
    for (const auto &e : issues) {
      repair_checkpoint();
      const std::string rule = e.at("rule");
      if ((rule != "E006" && rule != "E001") || e.at("sources").empty()) continue;
      const auto found = objects.find(e.at("sources")[0].get<std::string>());
      if (found == objects.end()) continue;
      const auto &o = *found->second;
      const double time = e.at("startMs"), end = e.at("endMs");
      if (o.kind == "tap" || o.kind == "sky") {
        progress = discrete_split(s, nec, best, history, audit, o, phase);
      } else if (o.kind == "arc" || o.kind == "hold") {
        if (rule == "E006" && o.kind == "arc") {
          progress = carry_calendar(s, nec, best, history, audit, o, time, phase);
          if (!progress) progress = cooldown_hold_through_offload(s, nec, best, history, audit, o, time, phase);
          if (!progress) progress = refresh_owner(s, nec, best, history, audit, o, time, phase);
          if (!progress) progress = pair_reentry(s, nec, best, history, audit, time, phase);
        }
        if (!progress) progress = continuous_visit(s, nec, best, history, audit, o, time, end, phase);
      }
      if (progress) break;
    }
    if (!progress) break;
  }
}

} // namespace arcaea::schedule::stage2_util
