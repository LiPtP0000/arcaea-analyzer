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

std::optional<std::size_t> find_cid(const json &cs, const std::string &id) {
  for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == id) return i;
  return std::nullopt;
}

bool finger_is_free(const json &cs, const std::string &finger, double lo, double hi, const std::set<std::string> &skip = {}) {
  for (const auto &c : cs) {
    if (c.at("finger") != finger) continue;
    if (skip.count(c.at("id").get<std::string>())) continue;
    if (c.at("endMs").get<double>() >= lo && c.at("startMs").get<double>() <= hi) return false;
  }
  return true;
}

double chain_end_tight(const judgment::Source &s, int color, double t0, double t1, double gap = 80.0) {
  double ce = t1;
  bool ext = true;
  while (ext) {
    ext = false;
    for (auto ai : s.arc_objects) {
      const auto &o = s.objects[ai];
      if (o.auxiliary || int(o.arc.color) != color) continue;
      if (o.time >= t0 - 20.0 && o.time <= ce + gap && o.end > ce + kEps) { ce = o.end; ext = true; }
    }
  }
  return ce;
}

Point discrete_press_point(const judgment::Object &o) {
  if (o.kind == "tap") return {o.point[0], -0.2};
  return o.point;
}

// Helper: create a fresh 8ms discrete contact
json make_short_press(const std::string &id, const std::string &finger, const judgment::Object &o, double shift_d = 0.0) {
  double t = o.time + shift_d;
  Point pt = discrete_press_point(o);
  return {
    {"id", id},
    {"finger", finger},
    {"pressSource", o.id},
    {"startMs", t},
    {"endMs", t + 8.0},
    {"sources", json::array({o.id})},
    {"path", json::array({{{"timeMs", t}, {"point", pt}}, {{"timeMs", t + 8.0}, {"point", pt}}})}
  };
}

// Helper: apply index split-repress D(o, finger, gap=60, delay=28) on `cand`
bool apply_index_split_repress(json &cand, const judgment::Object &o, const std::string &finger,
                               double gap, double delay, double shift_a, double shift_d, int uid) {
  double t = o.time;
  Point pt = discrete_press_point(o);
  // Check if finger is already free around [t - 20, t + 28]
  if (finger_is_free(cand["contacts"], finger, t - 20.0, t + 28.0)) {
    cand["contacts"].push_back(make_short_press("s2-fresh-" + o.id + "-" + std::to_string(uid), finger, o, shift_d));
    return true;
  }
  // Otherwise find overlapping contact `c` on `finger`
  for (std::size_t i = 0; i < cand["contacts"].size(); ++i) {
    auto &c = cand["contacts"][i];
    if (c.at("finger") != finger) continue;
    double cs = c.at("startMs"), ce = c.at("endMs");
    if (cs < t - 10.0 && ce > t - gap) {
      json orig = c;
      double cut = t - gap + shift_a;
      if (cut <= cs + 12.0) return false;
      c = clip_contact(orig, cs, cut);
      if (ce > t + delay + 2.0) {
        json tail = orig;
        tail["id"] = orig.at("id").get<std::string>() + "/s2-D-" + o.id + "-" + std::to_string(uid);
        tail["pressSource"] = o.id;
        tail["startMs"] = t + shift_d;
        tail["endMs"] = ce;
        json np = json::array({
          {{"timeMs", t + shift_d}, {"point", pt}},
          {{"timeMs", t + 8.0 + shift_d}, {"point", pt}},
          {{"timeMs", t + delay}, {"point", path_at(orig, t + delay)}},
        });
        for (const auto &k : orig.at("path")) if (k.at("timeMs").get<double>() > t + delay + kEps) np.push_back(k);
        tail["path"] = std::move(np);
        normalize_path(tail);
        cand["contacts"].push_back(std::move(tail));
      } else {
        cand["contacts"].push_back(make_short_press("s2-D-" + o.id + "-" + std::to_string(uid), finger, o, shift_d));
      }
      return true;
    }
  }
  return false;
}

// Fast 3-variant down-only certification (d in {-5, 0, +5}) when no separate release clock `shift_a` exists!
bool certify_down_only(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    const char *method,
    const std::function<std::optional<json>(double)> &builder) {
  auto wrap = [&](double a, double) -> std::optional<json> {
    // Map phaseMs (-20, 0, +20) -> down probe (-5, 0, +5) via sign!
    double d = (a < -1.0) ? -5.0 : (a > 1.0 ? 5.0 : 0.0);
    return builder(d);
  };
  return certify_and_apply(s, nec, best, history, audit, method, wrap, false);
}

// Helper: resolve any J007 simultaneous-start input-theft conflict caused by contact-array reordering
// (e.g. Testify C1098/C1099 at 169886 where both start at t and no-down C1098 steals O1707 from C1099).
void resolve_simultaneous_j007_thefts(const judgment::Source &s, json &cand) {
  auto r0 = check(s, cand);
  for (const auto &e : r0.at("issues")) {
    if (e.at("rule") != "J007" || e.at("sources").size() < 2) continue;
    std::string obj_id = e.at("sources")[0];
    std::string thief_id = e.at("sources")[1];
    auto thief_opt = find_cid(cand["contacts"], thief_id);
    if (!thief_opt || !is_index(cand["contacts"][*thief_opt].at("finger"))) continue;
    if (!cand["contacts"][*thief_opt].at("pressSource").is_null()) continue;
    double ts = cand["contacts"][*thief_opt].at("startMs");
    // Find the original planned contact whose pressSource == obj_id and starts at ~ts
    std::optional<std::size_t> plan_opt;
    for (std::size_t i = 0; i < cand["contacts"].size(); ++i) {
      if (!cand["contacts"][i].at("pressSource").is_null() &&
          cand["contacts"][i].at("pressSource") == obj_id &&
          std::abs(cand["contacts"][i].at("startMs").get<double>() - ts) <= 5.0) {
        plan_opt = i; break;
      }
    }
    if (!plan_opt) continue;
    cand["contacts"][*thief_opt]["pressSource"] = obj_id;
    cand["contacts"][*plan_opt]["pressSource"] = nullptr;
    double ps = cand["contacts"][*plan_opt].at("startMs");
    double pe = cand["contacts"][*plan_opt].at("endMs");
    if (pe > ps + 12.0) cand["contacts"][*plan_opt] = clip_contact(cand["contacts"][*plan_opt], ps + 8.0, pe);

    // If `thief` now has a bifurcated sky-head T003 at its onset (e.g. Testify C1098 taking O1707),
    // immediately apply the sky-head entry offset (t0 + 5, sky_pt.x + 0.17*dir, ret t0 + 20)!
    double t0 = cand["contacts"][*thief_opt].at("startMs");
    double te = cand["contacts"][*thief_opt].at("endMs");
    if (te > t0 + 25.0) {
      Point sp = path_at(cand["contacts"][*thief_opt], t0);
      Point np_pt = path_at(cand["contacts"][*thief_opt], t0 + 16.0);
      if (std::abs(np_pt[0] - sp[0]) > 0.05) {
        double dir = (np_pt[0] >= sp[0]) ? 1.0 : -1.0;
        json orig_t = cand["contacts"][*thief_opt];
        double s_new = t0 + 5.0, ret_t = t0 + 20.0;
        Point p0{sp[0] + 0.17 * dir, 0.97};
        json np = json::array({
          {{"timeMs", s_new}, {"point", p0}},
          {{"timeMs", ret_t}, {"point", path_at(orig_t, ret_t)}},
        });
        for (const auto &k : orig_t.at("path")) if (k.at("timeMs").get<double>() > ret_t + kEps) np.push_back(k);
        cand["contacts"][*thief_opt]["startMs"] = s_new;
        cand["contacts"][*thief_opt]["path"] = std::move(np);
        normalize_path(cand["contacts"][*thief_opt]);
      }
    }
  }
}

// P1: Certified Missing Discrete Downs (Batched Free Certified Thumb Short Press + J007 Ownership Transfer + Index Split-Repress)
bool run_certified_missing_downs(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;
  int uid = 0;

  // Step 0: Fast batch pass — try adding ALL free certified thumb short presses (+ automatic J007 theft resolution)
  // in ONE single 3-check transaction! Try natural side + right-bias / left-bias fallback for single-note packets.
  {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::set<std::string> consumed;
    for (const auto &p : rep.at("timelineAudit").at("physicalInputConsumptions")) {
      consumed.insert(p.at("source").get<std::string>());
    }
    std::vector<const judgment::Object *> miss_disc;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E001" || e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it != obj_by_id.end() && (it->second->kind == "tap" || it->second->kind == "sky") && !consumed.count(it->first)) {
        miss_disc.push_back(it->second);
      }
    }
    std::sort(miss_disc.begin(), miss_disc.end(), [](auto a, auto b) { return a->time < b->time; });
    miss_disc.erase(std::unique(miss_disc.begin(), miss_disc.end()), miss_disc.end());

    if (miss_disc.size() >= 2) {
      std::vector<std::vector<const judgment::Object *>> pkts;
      for (auto *o : miss_disc) {
        if (pkts.empty() || o->time > pkts.back().front()->time + 5.0) pkts.push_back({o});
        else pkts.back().push_back(o);
      }
      std::set<std::string> batch_skip;
      for (int attempt = 0; attempt < 2; ++attempt) {
        bool batch_ok = false;
        for (int mode : {0, 1, 2}) {
          int cur_uid = ++uid;
          auto batch_builder = [&](double shift_d) -> std::optional<json> {
            json cand = best;
            int added = 0;
            for (const auto &pkt : pkts) {
              bool skip_pkt = false;
              for (auto *o : pkt) if (batch_skip.count(o->id)) { skip_pkt = true; break; }
              if (skip_pkt) continue;
              double t = pkt.front()->time;
              if (pkt.size() == 1) {
                std::string pref = (mode == 0) ? (pkt[0]->point[0] < 0.5 ? "L.thumb" : "R.thumb")
                                 : (mode == 1 ? "R.thumb" : "L.thumb");
                std::string alt = pref == "L.thumb" ? "R.thumb" : "L.thumb";
                std::string chosen;
                if (finger_is_free(cand["contacts"], pref, t - 20.0, t + 28.0)) chosen = pref;
                else if (finger_is_free(cand["contacts"], alt, t - 20.0, t + 28.0)) chosen = alt;
                if (!chosen.empty()) {
                  cand["contacts"].push_back(make_short_press("s2-bthumb-" + pkt[0]->id + "-" + std::to_string(cur_uid), chosen, *pkt[0], shift_d));
                  ++added;
                }
              } else if (pkt.size() == 2 || pkt.size() == 3) {
                std::vector<const judgment::Object *> sp = pkt;
                std::sort(sp.begin(), sp.end(), [](auto a, auto b) { return a->point[0] < b->point[0]; });
                const auto *o0 = sp.front();
                const auto *o1 = sp.back();
                if (finger_is_free(cand["contacts"], "L.thumb", t - 20.0, t + 28.0) &&
                    finger_is_free(cand["contacts"], "R.thumb", t - 20.0, t + 28.0)) {
                  cand["contacts"].push_back(make_short_press("s2-bthumb-" + o0->id + "-" + std::to_string(cur_uid), "L.thumb", *o0, shift_d));
                  cand["contacts"].push_back(make_short_press("s2-bthumb-" + o1->id + "-" + std::to_string(cur_uid), "R.thumb", *o1, shift_d));
                  added += 2;
                }
              }
            }
            if (added == 0) return std::nullopt;
            resolve_simultaneous_j007_thefts(s, cand);
            return cand;
          };
          if (certify_down_only(s, nec, best, history, audit, "Stage2BatchedCertifiedThumbPresses", batch_builder)) {
            any_progress = true;
            batch_ok = true;
            break;
          }
          // On first attempt failure, inspect finger_policy to skip uncertified thumb presses and retry the certified subset!
          if (attempt == 0 && mode == 0) {
            if (auto nom = batch_builder(0.0)) {
              (*nom)["report"] = check(s, *nom);
              auto fp = finger_policy(s, *nom, nec);
              for (const auto &ep : fp.value("extraEpisodes", json::array())) {
                if (ep.value("status", "") != "necessary-chord-certified") {
                  for (const auto &u : ep.value("uncoveredSources", json::array())) batch_skip.insert(u.get<std::string>());
                  std::string cid = ep.value("contact", "");
                  if (auto ci = find_cid((*nom)["contacts"], cid)) {
                    if (!(*nom)["contacts"][*ci].at("pressSource").is_null())
                      batch_skip.insert((*nom)["contacts"][*ci].at("pressSource").get<std::string>());
                  }
                }
              }
            }
          }
        }
        if (batch_ok || batch_skip.empty()) break;
      }
    }
  }

  for (int iter = 0; iter < 16; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::set<std::string> consumed;
    for (const auto &p : rep.at("timelineAudit").at("physicalInputConsumptions")) {
      consumed.insert(p.at("source").get<std::string>());
    }
    std::vector<const judgment::Object *> miss_disc;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E001" || e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it == obj_by_id.end()) continue;
      if ((it->second->kind == "tap" || it->second->kind == "sky") && !consumed.count(it->first)) {
        miss_disc.push_back(it->second);
      }
    }
    if (miss_disc.empty()) break;
    std::sort(miss_disc.begin(), miss_disc.end(), [](auto a, auto b) { return a->time < b->time; });
    miss_disc.erase(std::unique(miss_disc.begin(), miss_disc.end()), miss_disc.end());

    // Group simultaneous missing discrete notes (within 5ms)
    std::vector<std::vector<const judgment::Object *>> packets;
    for (auto *o : miss_disc) {
      if (packets.empty() || o->time > packets.back().front()->time + 5.0) packets.push_back({o});
      else packets.back().push_back(o);
    }

    bool step_improved = false;
    for (const auto &pkt : packets) {
      if (step_improved) break;
      double t = pkt.front()->time;
      // Skip packets that already have a simultaneous middle/ring contact at `t` (handled by Stage2AtomicFourDownPacket!)
      bool has_mid_ring = false;
      for (const auto &c : best.at("contacts")) {
        std::string f = c.at("finger");
        if ((f == "L.middle" || f == "R.middle" || f == "L.ring" || f == "R.ring") &&
            std::abs(c.at("startMs").get<double>() - t) <= 5.0) {
          has_mid_ring = true; break;
        }
      }
      if (has_mid_ring) continue;

      auto try_pkt_thumbs = [&]() -> bool {
        struct Choice { std::vector<const judgment::Object *> objs; std::vector<std::string> fingers; };
        std::vector<Choice> choices;
        if (pkt.size() == 1) {
          std::string pref = pkt[0]->point[0] < 0.5 ? "L.thumb" : "R.thumb";
          std::string alt = pref == "L.thumb" ? "R.thumb" : "L.thumb";
          choices.push_back({{pkt[0]}, {pref}});
          choices.push_back({{pkt[0]}, {alt}});
        } else if (pkt.size() == 2) {
          choices.push_back({{pkt[0], pkt[1]}, {"L.thumb", "R.thumb"}});
          choices.push_back({{pkt[0], pkt[1]}, {"R.thumb", "L.thumb"}});
        } else if (pkt.size() == 3) {
          for (std::size_t a = 0; a < 3; ++a) {
            for (std::size_t b = a + 1; b < 3; ++b) {
              const auto *oa = pkt[a]->point[0] <= pkt[b]->point[0] ? pkt[a] : pkt[b];
              const auto *ob = pkt[a]->point[0] <= pkt[b]->point[0] ? pkt[b] : pkt[a];
              choices.push_back({{oa, ob}, {"L.thumb", "R.thumb"}});
            }
          }
        } else {
          return false;
        }
        for (const auto &ch : choices) {
          bool all_free = true;
          for (std::size_t k = 0; k < ch.objs.size(); ++k) {
            if (!finger_is_free(best.at("contacts"), ch.fingers[k], t - 20.0, t + 28.0)) { all_free = false; break; }
          }
          if (!all_free) continue;
          int cur_uid = ++uid;
          auto builder = [&](double shift_d) -> std::optional<json> {
            json cand = best;
            for (std::size_t k = 0; k < ch.objs.size(); ++k) {
              cand["contacts"].push_back(make_short_press("s2-thumb-" + ch.objs[k]->id + "-" + std::to_string(cur_uid),
                  ch.fingers[k], *ch.objs[k], shift_d));
            }
            resolve_simultaneous_j007_thefts(s, cand);
            return cand;
          };
          if (certify_down_only(s, nec, best, history, audit, "Stage2CertifiedThumbShortPress", builder)) {
            return true;
          }
        }
        return false;
      };

      if (try_pkt_thumbs()) {
        step_improved = true; any_progress = true; break;
      }

      // Also handle 2-sky/tap packet blocked by a `group-end-down` contact on one index finger (Cataclysm 88333 & 104333):
      // Extend the preceding owner over the group-end-down (migrating it to L.thumb as 8ms), freeing that index for one note,
      // and split-repress D(60, 28) the other index for the other note!
      if (pkt.size() == 2) {
        const auto &cs = best.at("contacts");
        const auto &dye = rep.at("timelineAudit").at("dye");
        for (std::size_t gi = 0; gi < cs.size() && !step_improved; ++gi) {
          std::string gid = cs[gi].at("id");
          if (gid.find("/group-end-down/") == std::string::npos) continue;
          if (cs[gi].at("startMs").get<double>() >= t || cs[gi].at("endMs").get<double>() <= t - 5.0) continue;
          std::string gf = cs[gi].at("finger");
          std::string opp_f = opp_index(gf);
          double g_start = cs[gi].at("startMs");
          // Find the actual preceding contact on `gf` whose endMs is closest to (and <=) g_start
          // (works even when the original contact was earlier split into an s2-return-... continuation!)
          std::optional<std::size_t> own_opt;
          double best_end = -1e30;
          for (std::size_t j = 0; j < cs.size(); ++j) {
            if (j == gi || cs[j].at("finger") != gf) continue;
            double ej = cs[j].at("endMs");
            if (ej <= g_start + 5.0 && ej >= g_start - 120.0 && ej > best_end) {
              best_end = ej; own_opt = j;
            }
          }
          if (!own_opt) continue;
          std::string own_id = cs[*own_opt].at("id");
          // Find color held by owner (either acquired directly by own_id or active on `gf` right before g_start)
          int own_col = -1;
          for (const auto &d : dye) {
            if (d.at("timeMs").get<double>() > g_start + 10.0) break;
            if (d.value("contact", "") == own_id && d.value("kind", "") == "acquire") own_col = d.value("color", -1);
          }
          if (own_col < 0) {
            // Fallback: check which color was held by any arc hit by own_id
            for (const auto &h : rep.at("judgmentHits")) {
              if (h.value("contact", "") == own_id) {
                auto oit = obj_by_id.find(h.value("source", ""));
                if (oit != obj_by_id.end() && oit->second->kind == "arc") { own_col = int(oit->second->arc.color); break; }
              }
            }
          }
          if (own_col < 0) continue;
          for (int swap_o : {0, 1}) {
            if (step_improved) break;
            const auto *o_free = pkt[swap_o];
            const auto *o_split = pkt[1 - swap_o];
            int cur_uid = ++uid;
            auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
              json cand = best;
              double ext_b = t - 33.0 + shift_a;
              double o_s = cand["contacts"][*own_opt].at("startMs");
              double o_e = cand["contacts"][*own_opt].at("endMs");
              if (ext_b <= o_e + 10.0) return std::nullopt;
              // 1. CropClosure: extend owner to ext_b, migrate group-end-down to L.thumb as 8ms press
              cand["contacts"][*own_opt] = clip_contact(cand["contacts"][*own_opt], o_s, ext_b);
              cand["contacts"][*own_opt] = overlay_exclusive(s, cand["contacts"][*own_opt], std::max(o_s + 8.0, o_e - 60.0), ext_b, own_col, 0.0, 0.0, 1.0, true);
              Point gp = path_at(cand["contacts"][gi], g_start);
              cand["contacts"][gi]["finger"] = "L.thumb";
              cand["contacts"][gi]["startMs"] = g_start + shift_d;
              cand["contacts"][gi]["endMs"] = g_start + 8.0 + shift_d;
              cand["contacts"][gi]["path"] = json::array({{{"timeMs", g_start + shift_d}, {"point", gp}}, {{"timeMs", g_start + 8.0 + shift_d}, {"point", gp}}});
              // 2. Fresh 8ms index press on freed `gf` for o_free
              cand["contacts"].push_back(make_short_press("s2-ge-free-" + o_free->id + "-" + std::to_string(cur_uid), gf, *o_free, shift_d));
              // 3. Split-repress D(60, 28) on `opp_f` for o_split
              if (!apply_index_split_repress(cand, *o_split, opp_f, 60.0, 28.0, shift_a, shift_d, cur_uid + 1000)) return std::nullopt;
              return cand;
            };
            if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2GroupEndDownCropClosureAndDualPress", builder)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
        if (step_improved) break;
      }

      // Try single-note index split-repress D(o, finger, gap=60, delay=28) or free index press
      // (skip notes inside a 4-note simultaneous discrete packet where 3 peers are already pressed — handled by PreserveOwnerReuseIndex!)
      if (pkt.size() == 1) {
        const auto *o = pkt[0];
        int sim_disc = 0;
        for (const auto &ao : s.objects) {
          if ((ao.kind == "tap" || ao.kind == "sky") && std::abs(ao.time - o->time) <= 3.0) ++sim_disc;
        }
        if (sim_disc >= 4) continue;
        std::string pref = o->point[0] < 0.5 ? "L.index" : "R.index";
        std::string alt = opp_index(pref);
        for (const std::string &f : {pref, alt}) {
          int cur_uid = ++uid;
          auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
            json cand = best;
            if (!apply_index_split_repress(cand, *o, f, 60.0, 28.0, shift_a, shift_d, cur_uid)) return std::nullopt;
            return cand;
          };
          if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2IndexSplitRepress", builder)) {
            step_improved = true; any_progress = true; break;
          }
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// P2a: Bifurcated Sky-Head Entry (Testify C1086/C1092/C1098 — with dx=0.25 passing FULL +/-5ms down phase!)
bool run_bifurcated_sky_head_entry(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 6; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::vector<std::pair<const judgment::Object *, std::string>> t003s;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "T003" || e.at("sources").size() < 2) continue;
      auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (oit == obj_by_id.end() || oit->second->kind != "arc") continue;
      t003s.push_back({oit->second, e.at("sources")[1].get<std::string>()});
    }
    if (t003s.empty()) break;

    bool step_improved = false;
    const auto &cs = best.at("contacts");
    for (const auto &[arc, cid] : t003s) {
      if (step_improved) break;
      auto ci_opt = find_cid(cs, cid);
      if (!ci_opt || !is_index(cs[*ci_opt].at("finger"))) continue;
      std::size_t ci = *ci_opt;
      if (cs[ci].at("pressSource").is_null()) continue;
      double t0 = cs[ci].at("startMs");
      if (std::abs(arc->time - t0) > 15.0) continue; // bifurcated sky-head onset!
      Point sky_pt = path_at(cs[ci], t0);
      Point next_pt = path_at(cs[ci], std::min(t0 + 16.0, cs[ci].at("endMs").get<double>()));
      double dir = (next_pt[0] >= sky_pt[0]) ? 1.0 : -1.0;

      for (double dx : {0.17 * dir, -0.17 * dir, 0.25 * dir}) {
        if (step_improved) break;
        auto builder = [&](double shift_ret) -> std::optional<json> {
          json cand = best;
          json orig = cand["contacts"][ci];
          double s_new = t0 + 5.0;
          double ret_t = t0 + 20.0 + shift_ret;
          if (s_new >= ret_t - 1.0 || ret_t >= orig.at("endMs").get<double>()) return std::nullopt;
          Point p0{sky_pt[0] + dx, 0.97};
          json np = json::array({
            {{"timeMs", s_new}, {"point", p0}},
            {{"timeMs", ret_t}, {"point", path_at(orig, ret_t)}},
          });
          for (const auto &k : orig.at("path")) if (k.at("timeMs").get<double>() > ret_t + kEps) np.push_back(k);
          cand["contacts"][ci]["startMs"] = s_new;
          cand["contacts"][ci]["path"] = std::move(np);
          normalize_path(cand["contacts"][ci]);
          return cand;
        };
        if (certify_down_only(s, nec, best, history, audit, "Stage2BifurcatedSkyHeadEntry", builder)) {
          step_improved = true; any_progress = true; break;
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// P2b: Protected-Refresh Dual-Color Corridor Closure (Testify 83.4s O759 + C436-protected-refresh)
bool run_protected_refresh_corridor_closure(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  const auto &rep = best.at("report");
  const auto &cs = best.at("contacts");
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  // Look for a `*-protected-refresh` contact near an E006 Arc
  for (const auto &e : rep.at("issues")) {
    if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
    auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
    if (oit == obj_by_id.end() || oit->second->kind != "arc") continue;
    const auto *arc = oit->second;

    std::optional<std::size_t> ref_opt;
    for (std::size_t i = 0; i < cs.size(); ++i) {
      std::string id = cs[i].at("id");
      if (id.find("-protected-refresh") != std::string::npos &&
          cs[i].at("startMs").get<double>() >= arc->time &&
          cs[i].at("startMs").get<double>() <= arc->end + 900.0) {
        ref_opt = i; break;
      }
    }
    if (!ref_opt) continue;
    std::string ref_id = cs[*ref_opt].at("id");
    std::string base_id = ref_id.substr(0, ref_id.find("-protected-refresh"));
    auto bi_opt = find_cid(cs, base_id);
    if (!bi_opt) continue;
    std::size_t bi = *bi_opt, ri = *ref_opt;

    double win_lo = arc->time - 335.0;
    double win_hi = cs[ri].at("startMs").get<double>() + 80.0;
    double b_end = cs[bi].at("endMs");
    double r_start = cs[ri].at("startMs");
    std::string b_finger = cs[bi].at("finger");

    for (int l_col : {1, 0}) {
      auto builder = [&](double shift_a, double) -> std::optional<json> {
        json cand = best;
        // 1. Exclusive route on all index contacts intersecting [win_lo, win_hi]
        for (std::size_t i = 0; i < cand["contacts"].size(); ++i) {
          if (!is_index(cand["contacts"][i].at("finger"))) continue;
          double s0 = cand["contacts"][i].at("startMs"), e0 = cand["contacts"][i].at("endMs");
          if (e0 < win_lo || s0 > win_hi) continue;
          int c_col = (cand["contacts"][i].at("finger") == "L.index") ? l_col : (1 - l_col);
          cand["contacts"][i] = overlay_exclusive(s, cand["contacts"][i], win_lo, win_hi, c_col, 0.18, 0.22, 1.0, true);
        }
        // 2. Extend base contact by +40ms (+shift_a), shift protected-refresh start by +40ms (+shift_a),
        //    and track active same-color Arcs on base contact & peer contact!
        double new_b_end = b_end + 40.0 + shift_a;
        double new_r_start = r_start + 40.0 + shift_a;
        if (new_r_start >= cand["contacts"][ri].at("endMs").get<double>() - 10.0) return std::nullopt;
        int b_col = (b_finger == "L.index") ? l_col : (1 - l_col);
        cand["contacts"][bi] = clip_contact(cand["contacts"][bi], cand["contacts"][bi].at("startMs"), new_b_end);
        cand["contacts"][bi] = overlay_fn(cand["contacts"][bi], new_b_end - 100.0, new_b_end - 4.0,
            [&](double t) { return color_chain_target(s, b_col, t, path_at(cand["contacts"][bi], t)); }, 1.0, true);
        cand["contacts"][ri] = clip_contact(cand["contacts"][ri], new_r_start, cand["contacts"][ri].at("endMs"));
        // Also ensure peer contact overlapping new_b_end follows (1 - b_col) cleanly across [new_b_end - 20, end]
        std::string opp_f = opp_index(b_finger);
        for (std::size_t i = 0; i < cand["contacts"].size(); ++i) {
          if (cand["contacts"][i].at("finger") == opp_f &&
              cand["contacts"][i].at("startMs").get<double>() <= new_b_end &&
              cand["contacts"][i].at("endMs").get<double>() >= new_b_end) {
            cand["contacts"][i] = overlay_fn(cand["contacts"][i], new_b_end - 20.0, cand["contacts"][i].at("endMs"),
                [&](double t) { return color_chain_target(s, 1 - b_col, t, path_at(cand["contacts"][i], t)); }, 1.0, true);
          }
          // Preserve predecessor contact on opp_f near arc->time (e.g. C435 O758)
          if (cand["contacts"][i].at("finger") == opp_f &&
              cand["contacts"][i].at("startMs").get<double>() < arc->time &&
              cand["contacts"][i].at("endMs").get<double>() >= arc->time + 80.0) {
            cand["contacts"][i] = overlay_fn(cand["contacts"][i], arc->time - 40.0, arc->time + 105.0,
                [&](double t) { return color_chain_target(s, 1 - b_col, t, path_at(cand["contacts"][i], t)); }, 1.0, true);
          }
        }
        return cand;
      };
      if (certify_and_apply(s, nec, best, history, audit, "Stage2ProtectedRefreshCorridorClosure", builder, false)) {
        return true;
      }
    }
  }
  return false;
}

// V2: Dual-Arc Fragment Fusion with Hold Visits (Cataclysm 7.0s-8.8s O33/O34/O37/O38)
bool run_dual_arc_cluster_fusion(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  const auto &rep = best.at("report");
  const auto &cs = best.at("contacts");
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  std::vector<const judgment::Object *> miss_arcs;
  for (const auto &e : rep.at("issues")) {
    if ((e.at("rule") != "E001" && e.at("rule") != "T003") || e.at("sources").empty()) continue;
    auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
    if (it != obj_by_id.end() && it->second->kind == "arc" && (it->second->end - it->second->time) >= 400.0) {
      miss_arcs.push_back(it->second);
    }
  }
  if (miss_arcs.size() < 2) return false;
  std::sort(miss_arcs.begin(), miss_arcs.end(), [](auto a, auto b) { return a->time < b->time; });
  miss_arcs.erase(std::unique(miss_arcs.begin(), miss_arcs.end()), miss_arcs.end());

  // Cluster overlapping/adjacent long missing arcs
  double cl_lo = miss_arcs[0]->time, cl_hi = miss_arcs[0]->end;
  std::set<int> cols = {int(miss_arcs[0]->arc.color)};
  for (std::size_t k = 1; k < miss_arcs.size(); ++k) {
    if (miss_arcs[k]->time <= cl_hi + 100.0) {
      cl_hi = std::max(cl_hi, miss_arcs[k]->end);
      cols.insert(int(miss_arcs[k]->arc.color));
    }
  }
  if (cols.size() != 2) return false;

  // Find the latest preceding index carrier ending <= cl_lo (within 600ms) on each index finger (e.g. C11/C12),
  // plus any subsequent no-down fragments inside [prev_start, cl_hi + 100] (e.g. C13..C16).
  auto find_chain_ids = [&](const std::string &finger) -> std::vector<std::string> {
    std::optional<std::size_t> prev_opt;
    double best_end = -1e30;
    for (std::size_t i = 0; i < cs.size(); ++i) {
      if (cs[i].at("finger") != finger) continue;
      double ce = cs[i].at("endMs");
      if (ce <= cl_lo + 5.0 && ce >= cl_lo - 600.0 && ce > best_end) {
        best_end = ce; prev_opt = i;
      }
    }
    std::vector<std::string> ids;
    double win_lo = cl_lo - 150.0;
    if (prev_opt) {
      ids.push_back(cs[*prev_opt].at("id"));
      win_lo = cs[*prev_opt].at("endMs").get<double>() + 0.1;
    }
    auto rest = collect_finger_fragments(cs, finger, win_lo, cl_hi + 100.0);
    for (auto &id : rest) if (ids.empty() || id != ids[0]) ids.push_back(id);
    return ids;
  };
  auto l_ids = find_chain_ids("L.index");
  auto r_ids = find_chain_ids("R.index");
  if (l_ids.empty() || r_ids.empty()) return false;

  auto li0_opt = find_cid(cs, l_ids[0]);
  auto ri0_opt = find_cid(cs, r_ids[0]);
  if (!li0_opt || !ri0_opt) return false;
  double s_lo_all = std::min(cs[*li0_opt].at("startMs").get<double>(), cs[*ri0_opt].at("startMs").get<double>());

  // Find concurrent ground Holds inside [s_lo_all - 50, cl_hi + 50] whose hits came from the edited contacts (or missed)
  std::set<std::string> touched_ids(l_ids.begin(), l_ids.end());
  touched_ids.insert(r_ids.begin(), r_ids.end());
  std::set<std::string> untouched_hold_hits;
  for (const auto &h : rep.at("judgmentHits")) {
    if (!touched_ids.count(h.value("contact", ""))) untouched_hold_hits.insert(h.value("source", ""));
  }
  std::vector<const judgment::Object *> holds;
  for (const auto &o : s.objects) {
    if (o.kind == "hold" && o.end >= s_lo_all - 50.0 && o.time <= cl_hi + 50.0) {
      if (!untouched_hold_hits.count(o.id)) holds.push_back(&o);
    }
  }

  // Find any short preceding arcs ending right at cl_lo (for midpoint platform separation before diverging arcs)
  std::map<int, const judgment::Object *> pre_short_arc;
  for (auto ai : s.arc_objects) {
    const auto &ao = s.objects[ai];
    if (!ao.auxiliary && std::abs(ao.end - cl_lo) <= 5.0 && (ao.end - ao.time) <= 150.0) {
      pre_short_arc[int(ao.arc.color)] = &ao;
    }
  }

  // Compute safe end caps (next contact AFTER the cluster)
  std::set<std::string> l_set(l_ids.begin(), l_ids.end()), r_set(r_ids.begin(), r_ids.end());
  double l_next = next_contact_start(cs, "L.index", cl_lo, l_set);
  double r_next = next_contact_start(cs, "R.index", cl_lo, r_set);

  int uid_h = 0;
  for (int l_col : {0, 1}) {
    for (double end_pad : {-44.0, 0.0}) {
      int cur_uid = ++uid_h;
      auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
        json cand = best;
        // Keep l_ids[0] and r_ids[0], remove any subsequent no-down fragments in l_ids / r_ids
        std::set<std::string> drop_ids;
        for (std::size_t k = 1; k < l_ids.size(); ++k) {
          if (auto ci = find_cid(cand["contacts"], l_ids[k]); ci && cand["contacts"][*ci].at("pressSource").is_null())
            drop_ids.insert(l_ids[k]);
        }
        for (std::size_t k = 1; k < r_ids.size(); ++k) {
          if (auto ci = find_cid(cand["contacts"], r_ids[k]); ci && cand["contacts"][*ci].at("pressSource").is_null())
            drop_ids.insert(r_ids[k]);
        }
        if (!drop_ids.empty()) {
          json ncs = json::array();
          for (auto &c : cand["contacts"]) if (!drop_ids.count(c.at("id").get<std::string>())) ncs.push_back(std::move(c));
          cand["contacts"] = std::move(ncs);
        }
        auto li_opt = find_cid(cand["contacts"], l_ids[0]);
        auto ri_opt = find_cid(cand["contacts"], r_ids[0]);
        if (!li_opt || !ri_opt) return std::nullopt;

        double e_cap = std::min({cl_hi + end_pad + shift_a, l_next - 35.0, r_next - 35.0});
        if (e_cap <= cl_lo + 40.0) return std::nullopt;

        auto setup_side = [&](std::size_t ci, int col, double x_off) {
          json c = cand["contacts"][ci];
          double s0 = c.at("startMs");
          bool prot_s = !c.at("pressSource").is_null();
          c = clip_contact(c, s0, e_cap);
          double ov_lo = std::max(s0, s0 + shift_a);
          // Track latest active same-color non-auxiliary Arc with lateral offset x_off
          c = overlay_fn(c, ov_lo, e_cap, [&](double t) -> Point {
            if (!latest_active_arc(s, col, t)) return path_at(c, t);
            Point pt = color_chain_target(s, col, t, path_at(c, t));
            return {pt[0] + x_off, pt[1]};
          }, 4.0, prot_s);
          // Midpoint platform across preceding short arc [ao.time + a, ao.end + b] to prevent T002
          if (auto pit = pre_short_arc.find(col); pit != pre_short_arc.end()) {
            const auto *pa = pit->second;
            Point mid_pt = color_chain_target(s, col, 0.5 * (pa->time + pa->end), path_at(c, pa->time));
            c = overlay_fn(c, pa->time + shift_a, pa->end + shift_b, [&](double) { return mid_pt; }, 4.0, prot_s);
          }
          cand["contacts"][ci] = std::move(c);
        };
        setup_side(*li_opt, l_col, -0.18);
        setup_side(*ri_opt, 1 - l_col, +0.18);

        // Add certified no-down thumb Hold contacts for every concurrent Hold in [s_lo_all - 50, e_cap]
        for (auto *h : holds) {
          if (h->time > e_cap) continue;
          std::string tf = (h->point[0] < 0.5) ? "L.thumb" : "R.thumb";
          double hs = h->time + shift_a, he = h->end + shift_b;
          if (he <= hs + 4.0) continue;
          if (!finger_is_free(cand["contacts"], tf, hs - 5.0, he + 5.0)) continue;
          cand["contacts"].push_back({
            {"id", "s2-hold-" + h->id + "-" + std::to_string(cur_uid)},
            {"finger", tf},
            {"pressSource", nullptr},
            {"startMs", hs},
            {"endMs", he},
            {"sources", json::array({h->id})},
            {"path", json::array({{{"timeMs", hs}, {"point", h->point}}, {{"timeMs", he}, {"point", h->point}}})}
          });
        }
        return cand;
      };
      if (certify_and_apply(s, nec, best, history, audit, "Stage2DualArcClusterFusion", builder, true)) {
        return true;
      }
    }
  }
  return false;
}

// C6: Certified Owner CropClosure & SplitClosure with Safe Return Tail (plus 2-finger opposite-index calendar slot)
// Handles Cataclysm (8 mid/late E006 clusters) and Pragmatism (O448, O746, O767, O782)!
bool run_certified_owner_crop_and_split_closure(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;
  int uid = 0;

  for (int iter = 0; iter < 16; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");

    std::vector<const judgment::Object *> e006_arcs;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it != obj_by_id.end() && it->second->kind == "arc") e006_arcs.push_back(it->second);
    }
    if (e006_arcs.empty()) break;
    std::sort(e006_arcs.begin(), e006_arcs.end(), [](auto a, auto b) { return a->time < b->time; });
    e006_arcs.erase(std::unique(e006_arcs.begin(), e006_arcs.end()), e006_arcs.end());

    // Precompute latest judgmentHit time per contact so we know which opposite-index contacts can be safely cropped to start+8
    std::map<std::string, double> last_hit_t;
    for (const auto &h : rep.at("judgmentHits")) {
      std::string cid = h.value("contact", "");
      double ht = h.value("timeMs", -1e30);
      if (!cid.empty() && (!last_hit_t.count(cid) || ht > last_hit_t[cid])) last_hit_t[cid] = ht;
    }

    bool step_improved = false;
    std::set<std::string> tried;
    int consec_fails = 0;

    for (auto *arc : e006_arcs) {
      if (step_improved || consec_fails >= 4) break;
      int col = int(arc->arc.color);
      double chain_end = chain_end_tight(s, col, arc->time, arc->end, 120.0);
      double chain_end_wide = chain_end_tight(s, col, arc->time, arc->end, 400.0);

      // Find most recent owner of `col` whose cooldown-start / protected-up occurred before arc->end
      // (searching up to arc->end - 5 catches owners that acquired at arc->time and lifted mid-arc, e.g. Pragmatism O448 / C298!)
      std::string owner_id;
      for (const auto &d : dye) {
        if (d.at("timeMs").get<double>() > arc->end - 5.0) break;
        if (d.value("color", -1) == col && (d.value("kind", "") == "cooldown-start" || d.value("kind", "") == "protected-up")) {
          if (!d.value("contact", "").empty()) owner_id = d.value("contact", "");
        }
      }
      if (owner_id.empty()) {
        for (const auto &d : dye) {
          if (d.at("timeMs").get<double>() > arc->end + kEps) break;
          if (d.value("color", -1) == col && d.value("kind", "") == "acquire") {
            if (!d.value("contact", "").empty()) owner_id = d.value("contact", "");
          }
        }
      }
      if (owner_id.empty()) continue;
      auto oi_opt = find_cid(cs, owner_id);
      if (!oi_opt || !is_index(cs[*oi_opt].at("finger"))) continue;
      std::size_t oi = *oi_opt;
      if (!tried.insert(owner_id + ":" + std::to_string(col)).second) continue;

      double o_start = cs[oi].at("startMs"), o_end = cs[oi].at("endMs");
      std::string of = cs[oi].at("finger");
      if (o_end >= chain_end_wide - 10.0) continue;

      // Compact, high-signal candidate extension endpoints (>= arc->end - 36):
      // Prefer stopping cleanly right before `next_rd_of` when chain_end+33 would collide with it (e.g. Pragmatism O782 -> 98934!),
      // then chain_end+33 (exact Cataclysm clusters), then chain_end_wide+33 (Pragmatism O746 -> 94860), then arc->end-30 (O448 -> 55142).
      double next_rd_of = 1e30;
      for (const auto &c : cs) {
        if (c.at("finger") == of && !c.at("pressSource").is_null()) {
          double st = c.at("startMs").get<double>();
          if (st > arc->end - 10.0 && st <= chain_end_wide + 400.0) next_rd_of = std::min(next_rd_of, st);
        }
      }
      std::vector<double> raw_b;
      if (next_rd_of < 1e20 && chain_end + 33.0 >= next_rd_of - 5.0) {
        raw_b.push_back(next_rd_of - 31.0);
      }
      raw_b.push_back(chain_end + 33.0);
      if (chain_end_wide > chain_end + 30.0) raw_b.push_back(chain_end_wide + 33.0);
      if (next_rd_of < 1e20) {
        raw_b.push_back(next_rd_of - 31.0);
        raw_b.push_back(next_rd_of - 60.0);
      }
      raw_b.push_back(arc->end - 30.0);

      std::vector<double> b_cands;
      for (double b : raw_b) {
        if (b <= o_end + 15.0 || b < arc->end - 36.0) continue;
        bool dup = false;
        for (double prev : b_cands) if (std::abs(prev - b) < 15.0) { dup = true; break; }
        if (!dup) b_cands.push_back(b);
      }

      // First try 2-finger opposite-index migration when blockers are short discrete downs (zero extra fingers, e.g. Pragmatism O448!)
      std::string opp_f = opp_index(of);
      for (double b_nom : b_cands) {
        if (step_improved) break;
        auto builder_2f = [&](double shift_a, double shift_d) -> std::optional<json> {
          json cand = best;
          double b = b_nom + shift_a;
          double a = std::max(o_start + 8.0, o_end - 60.0 + shift_a);
          if (b <= o_end + 10.0) return std::nullopt;
          std::vector<std::size_t> blockers;
          for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
            if (j == oi || cand["contacts"][j].at("finger") != of) continue;
            double sj = cand["contacts"][j].at("startMs"), ej = cand["contacts"][j].at("endMs");
            if (sj < b + 12.0 && ej > o_end - 1.0) blockers.push_back(j);
          }
          if (blockers.size() != 1) return std::nullopt;
          std::size_t bi = blockers[0];
          if (cand["contacts"][bi].at("pressSource").is_null()) return std::nullopt;
          double bs = cand["contacts"][bi].at("startMs"), be = cand["contacts"][bi].at("endMs");
          if (be - bs > 20.0) return std::nullopt;
          // Crop any overlapping contact on opp_f that has no hits after startMs + 10
          for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
            if (cand["contacts"][j].at("finger") != opp_f) continue;
            double sj = cand["contacts"][j].at("startMs"), ej = cand["contacts"][j].at("endMs");
            if (ej >= bs - 15.0 && sj <= be + 15.0) {
              std::string cid = cand["contacts"][j].at("id");
              if (sj < bs - 40.0 && (!last_hit_t.count(cid) || last_hit_t[cid] <= sj + 10.0)) {
                cand["contacts"][j] = clip_contact(cand["contacts"][j], sj, sj + 8.0);
              } else {
                return std::nullopt;
              }
            }
          }
          cand["contacts"][oi] = clip_contact(cand["contacts"][oi], o_start, b);
          cand["contacts"][oi] = overlay_exclusive(s, cand["contacts"][oi], a, b, col, 0.0, 0.0, 1.0, true);
          Point bp = path_at(cand["contacts"][bi], bs);
          cand["contacts"][bi]["finger"] = opp_f;
          cand["contacts"][bi]["startMs"] = bs + shift_d;
          cand["contacts"][bi]["endMs"] = bs + 8.0 + shift_d;
          cand["contacts"][bi]["path"] = json::array({
            {{"timeMs", bs + shift_d}, {"point", bp}},
            {{"timeMs", bs + 8.0 + shift_d}, {"point", bp}},
          });
          return cand;
        };
        if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2TwoFingerOwnerClosure", builder_2f)) {
          step_improved = true; any_progress = true; break;
        }
      }
      if (step_improved) break;

      for (double b_nom : b_cands) {
        if (step_improved) break;
        for (const char *thumb_f : {"L.thumb", "R.thumb"}) {
          if (step_improved) break;
          int cur_uid = ++uid;
          auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
            json cand = best;
            double b = b_nom + shift_a;
            double a = std::max(o_start + 8.0, o_end - 60.0 + shift_a);
            if (b <= o_end + 10.0) return std::nullopt;

            // Collect all conflicting contacts on `of` with startMs < b and endMs > o_end
            // (also allow 0 blockers for pure no-down owner extension, e.g. Lamentrain C405 -> O718!)
            std::vector<std::size_t> blockers;
            for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
              if (j == oi || cand["contacts"][j].at("finger") != of) continue;
              double sj = cand["contacts"][j].at("startMs"), ej = cand["contacts"][j].at("endMs");
              if (sj < b + 12.0 && ej > o_end - 1.0) blockers.push_back(j);
            }
            if (blockers.empty() && !cand["contacts"][oi].at("pressSource").is_null()) return std::nullopt;

            // Extend owner to b and follow `col` with dx=0, dy=0
            cand["contacts"][oi] = clip_contact(cand["contacts"][oi], o_start, b);
            cand["contacts"][oi] = overlay_exclusive(s, cand["contacts"][oi], a, b, col, 0.0, 0.0, 1.0, true);

            // Migrate blockers to thumb_f as 8ms real downs; if any blocker had endMs > b + 13, spawn SplitClosure safe return tail!
            std::vector<json> tails;
            std::set<std::size_t> drop_no_down;
            for (auto bi : blockers) {
              json orig = cand["contacts"][bi];
              double bs = orig.at("startMs"), be = orig.at("endMs");
              if (orig.at("pressSource").is_null()) {
                drop_no_down.insert(bi);
              } else {
                // Verify thumb_f won't collide with existing thumb contacts
                if (!finger_is_free(cand["contacts"], thumb_f, bs - 15.0, bs + 23.0)) return std::nullopt;
                Point bp = path_at(orig, bs);
                cand["contacts"][bi]["finger"] = thumb_f;
                cand["contacts"][bi]["startMs"] = bs + shift_d;
                cand["contacts"][bi]["endMs"] = bs + 8.0 + shift_d;
                cand["contacts"][bi]["path"] = json::array({
                  {{"timeMs", bs + shift_d}, {"point", bp}},
                  {{"timeMs", bs + 8.0 + shift_d}, {"point", bp}},
                });
              }
              if (be > b + 15.0) {
                json tail = orig;
                tail["id"] = "s2-return-" + orig.at("id").get<std::string>() + "-" + std::to_string(cur_uid);
                tail["finger"] = of;
                tail["pressSource"] = nullptr;
                double ts = b + 1.0;
                tail["startMs"] = ts;
                tail["endMs"] = be;
                json np = json::array({
                  {{"timeMs", ts}, {"point", Point{0.5, -1.0}}},
                  {{"timeMs", ts + 8.0}, {"point", Point{0.5, -1.0}}},
                  {{"timeMs", ts + 12.0}, {"point", path_at(orig, ts + 12.0)}},
                });
                for (const auto &k : orig.at("path")) if (k.at("timeMs").get<double>() > ts + 12.0 + kEps) np.push_back(k);
                tail["path"] = std::move(np);
                normalize_path(tail);
                tails.push_back(std::move(tail));
              }
            }
            if (!drop_no_down.empty()) {
              json ncs = json::array();
              for (std::size_t j = 0; j < cand["contacts"].size(); ++j)
                if (!drop_no_down.count(j)) ncs.push_back(std::move(cand["contacts"][j]));
              cand["contacts"] = std::move(ncs);
            }
            for (auto &t : tails) cand["contacts"].push_back(std::move(t));
            return cand;
          };
          if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2CertifiedOwnerSplitClosure", builder)) {
            step_improved = true; any_progress = true; break;
          }
        }
      }
      if (!step_improved) ++consec_fails;
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// P3: Same-Hand Dual-Arc Offload (Pragmatism 81.3s..86.5s: L.index + L.thumb hold both Arcs when |x0-x1|<=1.0, freeing R.index!)
bool run_same_hand_dual_arc_offload(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  const auto &cs = best.at("contacts");
  // Find any L.middle / R.middle / L.ring / R.ring contact paired with two simultaneous long index contacts
  for (std::size_t ei = 0; ei < cs.size(); ++ei) {
    std::string ef = cs[ei].at("finger");
    if (ef != "L.middle" && ef != "R.middle" && ef != "L.ring" && ef != "R.ring") continue;
    double t0 = cs[ei].at("startMs");
    std::optional<std::size_t> li, ri;
    for (std::size_t j = 0; j < cs.size(); ++j) {
      if (cs[j].at("finger") == "L.index" && std::abs(cs[j].at("startMs").get<double>() - t0) <= 10.0 &&
          cs[j].at("endMs").get<double>() > t0 + 1000.0) li = j;
      if (cs[j].at("finger") == "R.index" && std::abs(cs[j].at("startMs").get<double>() - t0) <= 10.0 &&
          cs[j].at("endMs").get<double>() > t0 + 1000.0) ri = j;
    }
    if (!li || !ri) continue;
    double span_end = std::min(cs[*li].at("endMs").get<double>(), cs[*ri].at("endMs").get<double>());
    // Verify horizontal span |x_L(t) - x_R(t)| <= 1.0 over entire overlap!
    double max_dx = 0.0;
    for (double t = t0; t <= span_end; t += 20.0) {
      max_dx = std::max(max_dx, std::abs(path_at(cs[*li], t)[0] - path_at(cs[*ri], t)[0]));
    }
    if (max_dx > 1.0 + 1e-6) continue;

    // Try moving R.index carrier -> L.thumb, all short <=8.01ms presses in [t0, span_end) -> R.index, extra -> R.thumb (and mirror)
    for (bool left_carries : {true, false}) {
      auto builder = [&](double, double) -> std::optional<json> {
        json cand = best;
        std::string dual_thumb = left_carries ? "L.thumb" : "R.thumb";
        std::string free_idx = left_carries ? "R.index" : "L.index";
        std::string free_thumb = left_carries ? "R.thumb" : "L.thumb";
        std::size_t move_ci = left_carries ? *ri : *li;
        cand["contacts"][move_ci]["finger"] = dual_thumb;
        for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
          if (j == ei || j == *li || j == *ri) continue;
          double sj = cand["contacts"][j].at("startMs"), ej = cand["contacts"][j].at("endMs");
          if (sj >= t0 - 1.0 && sj < span_end - 15.0 && (ej - sj) <= 8.05) {
            cand["contacts"][j]["finger"] = free_idx;
          }
        }
        cand["contacts"][ei]["finger"] = free_thumb;
        return cand;
      };
      // Check if this improves or preserves ledger with cleaner extra finger profile
      repair_checkpoint();
      auto nom_opt = builder(0.0, 0.0);
      if (!nom_opt) continue;
      json cand = std::move(*nom_opt);
      cand["report"] = check(s, cand);
      auto fp = finger_policy(s, cand, nec);
      if (fp.at("fingerScopeSupported").get<bool>() &&
          cand.at("report").at("issues").size() <= best.at("report").at("issues").size() &&
          cand.at("report").at("physicalContactPeak").get<int>() <= best.at("report").at("physicalContactPeak").get<int>()) {
        // Verify full H/I/T002 preservation
        auto base_h = best.at("report").at("judgmentHits").size();
        auto cand_h = cand.at("report").at("judgmentHits").size();
        if (cand_h >= base_h) {
          best = std::move(cand);
          history.push_back({{"method", "Stage2SameHandDualArcOffload"}, {"maxDx", max_dx}});
          audit.push_back({{"method", "Stage2SameHandDualArcOffload"}, {"status", "replay-admissible"}, {"maxDx", max_dx}});
          return true;
        }
      }
    }
  }
  return false;
}

// P4: Atomic 4-Down Packet Reassignment + Deferred Acquisition Guard + Cross-Color Closure (Pragmatism 5 packets)
bool run_atomic_four_down_packets(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;
  int uid = 0;

  for (int iter = 0; iter < 8; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::set<std::string> miss_ids;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") == "E001" && !e.at("sources").empty()) {
        auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
        if (it != obj_by_id.end() && (it->second->kind == "tap" || it->second->kind == "sky")) miss_ids.insert(it->first);
      }
    }
    if (miss_ids.empty()) break;

    // Collect all 4-note simultaneous discrete packets in the chart that have >= 1 missing note
    std::vector<const judgment::Object *> all_disc;
    for (const auto &o : s.objects) if (o.kind == "tap" || o.kind == "sky") all_disc.push_back(&o);
    std::sort(all_disc.begin(), all_disc.end(), [](auto a, auto b) { return a->time < b->time; });

    std::vector<std::vector<const judgment::Object *>> four_pkts;
    for (std::size_t i = 0; i < all_disc.size(); ) {
      std::size_t j = i + 1;
      while (j < all_disc.size() && all_disc[j]->time - all_disc[i]->time <= 3.0) ++j;
      if (j - i == 4) {
        int miss_cnt = 0;
        bool has_tap = false, has_sky = false;
        std::set<std::string> pk_check;
        for (std::size_t k = i; k < j; ++k) {
          pk_check.insert(all_disc[k]->id);
          if (miss_ids.count(all_disc[k]->id)) ++miss_cnt;
          if (all_disc[k]->kind == "tap") has_tap = true;
          if (all_disc[k]->kind == "sky") has_sky = true;
        }
        bool has_existing_extra = false;
        for (const auto &c : best.at("contacts")) {
          if (!c.at("pressSource").is_null() && pk_check.count(c.at("pressSource").get<std::string>())) {
            std::string f = c.at("finger");
            if (f == "L.middle" || f == "R.middle" || f == "L.ring" || f == "R.ring") { has_existing_extra = true; break; }
          }
        }
        if (miss_cnt >= 1 && miss_cnt <= 2 && has_tap && has_sky && has_existing_extra) {
          std::vector<const judgment::Object *> pk(all_disc.begin() + i, all_disc.begin() + j);
          std::sort(pk.begin(), pk.end(), [](auto a, auto b) {
            if (a->kind != b->kind) return a->kind > b->kind; // tap before sky
            return a->point[0] < b->point[0];
          });
          four_pkts.push_back(std::move(pk));
        }
      }
      i = j;
    }
    if (four_pkts.empty()) break;

    bool step_improved = false;
    for (const auto &pk : four_pkts) {
      if (step_improved) break;
      double t = pk[0]->time;
      // Skip packets blocked by a `group-end-down` contact (handled by Stage2GroupEndDownCropClosureAndDualPress!)
      bool has_ged = false;
      for (const auto &c : best.at("contacts")) {
        if (c.at("id").get<std::string>().find("/group-end-down/") != std::string::npos &&
            c.at("startMs").get<double>() < t && c.at("endMs").get<double>() > t - 10.0) {
          has_ged = true; break;
        }
      }
      if (has_ged) continue;
      std::set<std::string> pk_ids;
      for (auto *o : pk) pk_ids.insert(o->id);

      std::vector<std::vector<std::string>> perms = {
        {"L.thumb", "R.thumb", "R.index", "L.index"},
        {"L.thumb", "R.thumb", "L.index", "R.index"},
        {"L.index", "R.index", "L.thumb", "R.thumb"},
        {"R.index", "L.index", "L.thumb", "R.thumb"},
      };

      for (const auto &perm : perms) {
        if (step_improved) break;
        for (bool with_defer_guard : {false, true}) {
          if (step_improved) break;
          int cur_uid = ++uid;
          auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
            json cand = best;
            const double gap = 60.0, delay = 28.0;
            std::map<std::string, json> saved_tails;

            // Optional Deferred Acquisition Guard: if a no-down return contact sits right before `t`,
            // keep it at [0.5, -1.0] until `t - gap` so it doesn't acquire color and trigger cooldown!
            if (with_defer_guard) {
              for (auto &c : cand["contacts"]) {
                if (c.at("pressSource").is_null() && is_index(c.at("finger")) &&
                    c.at("startMs").get<double>() < t - 80.0 && c.at("endMs").get<double>() >= t - gap - 10.0 &&
                    c.at("startMs").get<double>() >= t - 700.0) {
                  c = overlay_fn(c, c.at("startMs").get<double>(), t - gap + shift_a,
                      [](double) { return Point{0.5, -1.0}; }, 1.0, false);
                }
              }
            }

            // 1. Delete old contacts whose pressSource is in pk_ids (saving tails > t + delay by finger!)
            json kept = json::array();
            for (auto &c : cand["contacts"]) {
              if (!c.at("pressSource").is_null() && pk_ids.count(c.at("pressSource").get<std::string>())) {
                if (c.at("endMs").get<double>() > t + delay + 1.0) saved_tails[c.at("finger").get<std::string>()] = c;
                continue;
              }
              kept.push_back(std::move(c));
            }
            cand["contacts"] = std::move(kept);

            // 2. Crop overlapping contacts on the 4 fingers (saving tails > t + delay!)
            for (auto &c : cand["contacts"]) {
              std::string f = c.at("finger");
              if (std::find(perm.begin(), perm.end(), f) == perm.end()) continue;
              double cs0 = c.at("startMs"), ce0 = c.at("endMs");
              if (cs0 < t && ce0 > t - gap + shift_a) {
                if (ce0 > t + delay + 1.0 && !saved_tails.count(f)) saved_tails[f] = c;
                double cut = t - gap + shift_a;
                if (cut <= cs0 + 8.0) return std::nullopt;
                c = clip_contact(c, cs0, cut);
              }
            }

            // 3. Create 4 Fresh contacts, reconnecting any saved tail at t + delay!
            for (std::size_t k = 0; k < 4; ++k) {
              const auto *o = pk[k];
              const std::string &f = perm[k];
              Point pt = discrete_press_point(*o);
              json nc = make_short_press("s2-pkt-" + o->id + "-" + std::to_string(cur_uid), f, *o, shift_d);
              if (auto tit = saved_tails.find(f); tit != saved_tails.end()) {
                const json &old = tit->second;
                double old_e = old.at("endMs");
                nc["endMs"] = old_e;
                json np = json::array({
                  {{"timeMs", t + shift_d}, {"point", pt}},
                  {{"timeMs", t + 8.0 + shift_d}, {"point", pt}},
                  {{"timeMs", t + delay}, {"point", path_at(old, t + delay)}},
                });
                for (const auto &kn : old.at("path")) if (kn.at("timeMs").get<double>() > t + delay + kEps) np.push_back(kn);
                nc["path"] = std::move(np);
                normalize_path(nc);
              }
              cand["contacts"].push_back(std::move(nc));
            }

            // 4. Close any cross-color E006/E001 Arc debt created by this packet (e.g. Pragmatism 787->O795 or 674->J824/825)
            auto r_mid = check(s, cand);
            std::set<std::string> old_arc_iss;
            for (const auto &e : best.at("report").at("issues"))
              if (e.at("rule") == "E006" || e.at("rule") == "E001") old_arc_iss.insert(e.at("sources").dump());
            for (const auto &e : r_mid.at("issues")) {
              if ((e.at("rule") != "E006" && e.at("rule") != "E001") || old_arc_iss.count(e.at("sources").dump()) || e.at("sources").empty()) continue;
              auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
              if (oit == obj_by_id.end() || oit->second->kind != "arc") continue;
              int dcol = int(oit->second->arc.color);
              double ce = chain_end_tight(s, dcol, oit->second->time, oit->second->end, 120.0);
              std::string own_id;
              for (const auto &d : r_mid.at("timelineAudit").at("dye")) {
                if (d.at("timeMs").get<double>() > oit->second->time + 20.0) break;
                if (d.value("color", -1) == dcol && (d.value("kind", "") == "cooldown-start" || d.value("kind", "") == "protected-up")) {
                  if (!d.value("contact", "").empty()) own_id = d.value("contact", "");
                }
              }
              auto oi2 = own_id.empty() ? std::nullopt : find_cid(cand["contacts"], own_id);
              if (oi2 && is_index(cand["contacts"][*oi2].at("finger"))) {
                std::string of = cand["contacts"][*oi2].at("finger");
                double os = cand["contacts"][*oi2].at("startMs"), oe = cand["contacts"][*oi2].at("endMs");
                // Stop safely before the next real down on `of` after oit->second->end (e.g. 100140 before C497@100171, 94700 before C482@94827)
                double next_rd = 1e30;
                for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
                  if (j != *oi2 && cand["contacts"][j].at("finger") == of && !cand["contacts"][j].at("pressSource").is_null()) {
                    double sj = cand["contacts"][j].at("startMs");
                    if (sj > oit->second->end - 10.0) next_rd = std::min(next_rd, sj);
                  }
                }
                double ext_b_nom = std::min(ce + 25.0, next_rd - 31.0);
                if (ext_b_nom < oit->second->end - 15.0) ext_b_nom = next_rd < 1e20 ? (next_rd - 31.0) : (ce + 25.0);
                double ext_b = ext_b_nom + shift_a;
                if (ext_b > oe + 10.0) {
                  cand["contacts"][*oi2] = clip_contact(cand["contacts"][*oi2], os, ext_b);
                  cand["contacts"][*oi2] = overlay_exclusive(s, cand["contacts"][*oi2], std::max(os + 8.0, oe - 50.0), ext_b, dcol, 0.0, 0.0, 1.0, true);
                  for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
                    if (j != *oi2 && cand["contacts"][j].at("finger") == of &&
                        cand["contacts"][j].at("startMs").get<double>() < ext_b &&
                        cand["contacts"][j].at("endMs").get<double>() > oe - 1.0 &&
                        !cand["contacts"][j].at("pressSource").is_null()) {
                      double bs = cand["contacts"][j].at("startMs");
                      Point bp = path_at(cand["contacts"][j], bs);
                      cand["contacts"][j]["finger"] = "L.thumb";
                      cand["contacts"][j]["startMs"] = bs + shift_d;
                      cand["contacts"][j]["endMs"] = bs + 8.0 + shift_d;
                      cand["contacts"][j]["path"] = json::array({{{"timeMs", bs + shift_d}, {"point", bp}}, {{"timeMs", bs + 8.0 + shift_d}, {"point", bp}}});
                    }
                  }
                }
              }
              break;
            }
            return cand;
          };
          if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2AtomicFourDownPacket", builder)) {
            step_improved = true; any_progress = true; break;
          }
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// P5a: LocalHoldVisit (pad=70) + Ambiguity Resolution (SimultaneousTouchPriority & SimultaneousColorPriorityWithReturn)
bool run_local_hold_visits_and_ambs(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  // 1. LocalHoldVisit: batch missing Hold / Arc-Hold ticks onto their active index contact with [t - 70 + a, t + 70 + b]
  {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::map<std::string, std::vector<double>> miss_hold_ticks;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E001" || e.at("sources").size() < 2) continue;
      auto oit = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (oit == obj_by_id.end() || (oit->second->kind != "hold" && oit->second->kind != "arc")) continue;
      std::string jid = e.at("sources")[1];
      for (auto ti : oit->second->ticks) {
        if (s.ticks[ti].id == jid) {
          miss_hold_ticks[oit->first].push_back(s.ticks[ti].time);
          break;
        }
      }
    }
    // First try joint dual-color visit when 2 missing Arc/Hold objects of opposite colors overlap (e.g. Lamentrain O1340 + O1343!)
    if (miss_hold_ticks.size() == 2) {
      auto it0 = miss_hold_ticks.begin();
      auto it1 = std::next(it0);
      const auto *h0 = obj_by_id[it0->first];
      const auto *h1 = obj_by_id[it1->first];
      double t_lo = std::min(*std::min_element(it0->second.begin(), it0->second.end()),
                             *std::min_element(it1->second.begin(), it1->second.end()));
      double t_hi = std::max(*std::max_element(it0->second.begin(), it0->second.end()),
                             *std::max_element(it1->second.begin(), it1->second.end()));
      const json cs = best.at("contacts");
      std::optional<std::size_t> li, ri;
      for (std::size_t i = 0; i < cs.size(); ++i) {
        if (cs[i].at("finger") == "L.index" && cs[i].at("startMs").get<double>() <= t_lo + 40.0 && cs[i].at("endMs").get<double>() >= t_hi - 40.0) li = i;
        if (cs[i].at("finger") == "R.index" && cs[i].at("startMs").get<double>() <= t_lo + 40.0 && cs[i].at("endMs").get<double>() >= t_hi - 40.0) ri = i;
      }
      if (li && ri) {
        bool joint_ok = false;
        int pref_swap = (h0->point[0] <= h1->point[0]) ? 0 : 1;
        for (int swap : {pref_swap, 1 - pref_swap}) {
          if (joint_ok) break;
          for (double off : {80.0, 100.0}) {
            if (joint_ok) break;
            std::size_t c0 = swap ? *ri : *li;
            std::size_t c1 = swap ? *li : *ri;
            auto builder_joint = [&](double shift_a, double shift_b) -> std::optional<json> {
              json cand = best;
              for (double tm : it0->second) {
                double v = tm + off + shift_a;
                cand["contacts"][c0] = visit_box(cand["contacts"][c0], v - 25.0, v + 25.0,
                    [&](double t) { return s.target(*h0, std::clamp(t, h0->time, h0->end)); }, 4.0, true, true);
              }
              for (double tm : it1->second) {
                double v = tm + off + shift_b;
                cand["contacts"][c1] = visit_box(cand["contacts"][c1], v - 25.0, v + 25.0,
                    [&](double t) { return s.target(*h1, std::clamp(t, h1->time, h1->end)); }, 4.0, true, true);
              }
              return cand;
            };
            if (certify_and_apply(s, nec, best, history, audit, "Stage2LocalHoldVisit", builder_joint, true)) {
              any_progress = true; joint_ok = true; miss_hold_ticks.clear(); break;
            }
          }
        }
      }
    }
    for (const auto &[hid, times] : miss_hold_ticks) {
      if (times.size() < 2) continue;
      const auto *ho = obj_by_id[hid];
      double t_lo = *std::min_element(times.begin(), times.end());
      double t_hi = *std::max_element(times.begin(), times.end());
      const json cs = best.at("contacts");
      // Try both index fingers (preferring the contact covering the full span [t_lo, t_hi])
      std::vector<std::size_t> cands_ci;
      for (std::size_t i = 0; i < cs.size(); ++i) {
        if (!is_index(cs[i].at("finger"))) continue;
        if (cs[i].at("startMs").get<double>() <= t_lo + 40.0 && cs[i].at("endMs").get<double>() >= t_hi - 40.0) {
          cands_ci.push_back(i);
        }
      }
      for (std::size_t ci : cands_ci) {
        // Try both shifted post-tick boxes [tm + off - 25 + a, tm + off + 25 + a] (off=80,100: 9/9 phase-safe for Arc-Holds!)
        // and centered box [tm - 70 + a, tm + 70 + b] (for ground Holds).
        bool ok_ci = false;
        for (double off : {80.0, 100.0}) {
          auto builder_post = [&](double shift_a, double) -> std::optional<json> {
            json cand = best;
            for (double tm : times) {
              double v = tm + off + shift_a;
              cand["contacts"][ci] = visit_box(cand["contacts"][ci], v - 25.0, v + 25.0,
                  [&](double t) { return s.target(*ho, std::clamp(t, ho->time, ho->end)); }, 4.0, true, true);
            }
            return cand;
          };
          if (certify_and_apply(s, nec, best, history, audit, "Stage2LocalHoldVisit", builder_post, false)) {
            any_progress = true; ok_ci = true; break;
          }
        }
        if (ok_ci) break;
        auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
          json cand = best;
          for (double tm : times) {
            cand["contacts"][ci] = overlay_fn(cand["contacts"][ci], tm - 70.0 + shift_a, tm + 70.0 + shift_b,
                [&](double t) { return s.target(*ho, std::clamp(t, ho->time, ho->end)); }, 4.0, true);
          }
          return cand;
        };
        if (certify_and_apply(s, nec, best, history, audit, "Stage2LocalHoldVisit", builder, true)) {
          any_progress = true; break;
        }
      }
    }
  }

  // 2. Remaining Ambiguities: simultaneous-touch-priority (71399) & simultaneous-color-priority with return / chain (12031, 99633)
  for (int iter = 0; iter < 6; ++iter) {
    repair_checkpoint();
    const json ambs = best.at("report").at("timelineAudit").at("ambiguities");
    if (ambs.empty()) break;
    const json cs = best.at("contacts");
    bool step_improved = false;

    for (const auto &a : ambs) {
      if (step_improved) break;
      std::string kind = a.at("kind");
      double ta = a.at("timeMs");

      if (kind == "simultaneous-touch-priority" && a.contains("contacts") && a.at("contacts").size() >= 2) {
        int amb_col = a.value("color", 0);
        int opp_col = 1 - amb_col;
        for (const auto &cid_j : a.at("contacts")) {
          if (step_improved) break;
          auto ci_opt = find_cid(cs, cid_j.get<std::string>());
          if (!ci_opt) continue;
          for (int target_col : {opp_col, amb_col}) {
            auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
              json cand = best;
              double lo = std::max(cand["contacts"][*ci_opt].at("startMs").get<double>() + 8.0, ta - 80.0 + shift_a);
              double hi = std::min(cand["contacts"][*ci_opt].at("endMs").get<double>(), ta + 100.0 + shift_b);
              if (hi <= lo + 4.0) return std::nullopt;
              cand["contacts"][*ci_opt] = overlay_exclusive(s, cand["contacts"][*ci_opt], lo, hi, target_col, 0.08, 0.0, 4.0, true);
              return cand;
            };
            if (certify_and_apply(s, nec, best, history, audit, "Stage2TouchPriorityExclusive", builder, true)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
      } else if (kind == "simultaneous-color-priority" && a.contains("contact")) {
        std::string cid = a.at("contact");
        auto ci_opt = find_cid(cs, cid);
        if (!ci_opt || !is_index(cs[*ci_opt].at("finger"))) continue;
        std::string f = cs[*ci_opt].at("finger");
        std::string opp_f = opp_index(f);
        // Find overlapping peer contact on opp_f near `ta`
        std::optional<std::size_t> peer_opt;
        for (std::size_t j = 0; j < cs.size(); ++j) {
          if (cs[j].at("finger") == opp_f && cs[j].at("startMs").get<double>() <= ta + 20.0 && cs[j].at("endMs").get<double>() >= ta - 20.0) {
            peer_opt = j; break;
          }
        }
        // Variant A: Wide pair dx=0.25 + Target Return [ta + 44, ta + 159] (Lamentrain 12031 C4/C3 + O58/J111!)
        if (peer_opt) {
          for (int c_col : {0, 1}) {
            if (step_improved) break;
            auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
              json cand = best;
              cand["contacts"][*ci_opt] = overlay_exclusive(s, cand["contacts"][*ci_opt], ta - 91.0 + shift_a, ta + 109.0 + shift_b, c_col, 0.25, 0.0, 4.0, true);
              cand["contacts"][*peer_opt] = overlay_exclusive(s, cand["contacts"][*peer_opt], ta - 91.0 + shift_a, ta + 109.0 + shift_b, 1 - c_col, 0.25, 0.0, 4.0, true);
              cand["contacts"][*ci_opt] = overlay_exclusive(s, cand["contacts"][*ci_opt], ta + 44.0 + shift_a, ta + 159.0 + shift_b, c_col, 0.0, 0.0, 4.0, true);
              return cand;
            };
            if (certify_and_apply(s, nec, best, history, audit, "Stage2WidePairWithTargetReturn", builder, true)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
        // Variant B: Long carrier chain routing + local peer exclusive (Lamentrain 99633 C474 + C479!)
        if (!step_improved) {
          for (int c_col : {0, 1}) {
            if (step_improved) break;
            double ce = chain_end_tight(s, c_col, ta, ta + 200.0, 400.0);
            for (int p_col : {c_col, 1 - c_col}) {
              if (step_improved) break;
              auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
                json cand = best;
                double lo = std::max(cand["contacts"][*ci_opt].at("startMs").get<double>() + 8.0, ta - 193.0 + shift_a);
                double hi = std::min(cand["contacts"][*ci_opt].at("endMs").get<double>(), ce + 30.0 + shift_b);
                if (hi > lo + 20.0) {
                  cand["contacts"][*ci_opt] = overlay_exclusive(s, cand["contacts"][*ci_opt], lo, hi, c_col, 0.18, 0.22, 4.0, true);
                }
                if (peer_opt) {
                  double plo = std::max(cand["contacts"][*peer_opt].at("startMs").get<double>() + 8.0, ta - 80.0 + shift_a);
                  double phi = std::min(cand["contacts"][*peer_opt].at("endMs").get<double>(), ta + 100.0 + shift_b);
                  if (phi > plo + 4.0) {
                    cand["contacts"][*peer_opt] = overlay_exclusive(s, cand["contacts"][*peer_opt], plo, phi, p_col, 0.08, 0.0, 4.0, true);
                  }
                }
                return cand;
              };
              if (certify_and_apply(s, nec, best, history, audit, "Stage2ChainRouteAndPeerExclusive", builder, true)) {
                step_improved = true; any_progress = true; break;
              }
            }
          }
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// P5b: RouteBothColorsBeforeOffloading (61s, 122s, 125s, 128s — pure 2-index routing with anti-dye retreat!)
bool run_route_both_colors_before_offload(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 8; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    const auto &cs = best.at("contacts");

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
    std::set<std::string> tried;

    for (auto *arc : e006_arcs) {
      if (step_improved) break;
      int col = int(arc->arc.color);
      int opp_col = 1 - col;
      // Find two index contacts active during [arc->time - 200, arc->end + 30]
      std::optional<std::size_t> li, ri;
      for (std::size_t i = 0; i < cs.size(); ++i) {
        if (cs[i].at("finger") == "L.index" && cs[i].at("endMs").get<double>() >= arc->time + 30.0 &&
            cs[i].at("startMs").get<double>() <= arc->end + 30.0) li = i;
        if (cs[i].at("finger") == "R.index" && cs[i].at("endMs").get<double>() >= arc->time + 30.0 &&
            cs[i].at("startMs").get<double>() <= arc->end + 30.0) ri = i;
      }
      if (!li || !ri) continue;
      std::string key = cs[*li].at("id").get<std::string>() + ":" + cs[*ri].at("id").get<std::string>() + ":" + std::to_string(col);
      if (!tried.insert(key).second) continue;

      // Check if one of (li, ri) wrongly acquired `opp_col` before `arc->time` -> retreat it to [0.5, -1] before its true color chain starts!
      for (int assign_l_col : {col, opp_col}) {
        if (step_improved) break;
        std::size_t ci_col = (assign_l_col == col) ? *li : *ri;
        std::size_t ci_opp = (assign_l_col == col) ? *ri : *li;
        double cs_col = cs[ci_col].at("startMs"), ce_col = cs[ci_col].at("endMs");
        double cs_opp = cs[ci_opp].at("startMs"), ce_opp = cs[ci_opp].at("endMs");
        std::string f_opp = cs[ci_opp].at("finger");
        double chain_col_end = std::min(chain_end_tight(s, col, arc->time, arc->end, 200.0), ce_col);

        // Find earliest `col` arc starting AFTER cs_col + 20 (for anti-dye switch time `sw_t`, e.g. 122620 / 126000)
        double first_col_after = arc->time;
        for (auto ai : s.arc_objects) {
          const auto &ao = s.objects[ai];
          if (!ao.auxiliary && int(ao.arc.color) == col && ao.time >= cs_col + 50.0 && ao.time <= arc->time + 1.0) {
            first_col_after = std::min(first_col_after, ao.time);
          }
        }
        // Optional follow-up contact on `f_opp` overlapping the end of `ci_col` (e.g. C655@126300 after C653@126075!)
        std::optional<std::size_t> next_opp_opt;
        for (std::size_t j = 0; j < cs.size(); ++j) {
          if (j != ci_opp && cs[j].at("finger") == f_opp &&
              cs[j].at("startMs").get<double>() > ce_opp + 10.0 &&
              cs[j].at("startMs").get<double>() < ce_col - 20.0 &&
              cs[j].at("endMs").get<double>() > ce_col + 20.0) {
            next_opp_opt = j; break;
          }
        }

        for (bool retreat_prefix : {true, false}) {
          if (step_improved) break;
          std::vector<double> sw_cands;
          if (retreat_prefix) {
            sw_cands.push_back(first_col_after - 1.0);
            if (std::abs(arc->time - 20.0 - (first_col_after - 1.0)) > 20.0) sw_cands.push_back(arc->time - 20.0);
            double mid_sw = std::max(cs_col + 100.0, cs_opp + 90.0);
            if (mid_sw < ce_col - 80.0) sw_cands.push_back(mid_sw);
          } else {
            sw_cands.push_back(std::max(cs_col, cs_opp) + 120.0);
          }
          for (double sw_nom : sw_cands) {
            if (step_improved) break;
            auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
              json cand = best;
              double sw_t = sw_nom + shift_b;
              if (retreat_prefix && cs_col + 15.0 < sw_t) {
                double ret_lo = std::max(cs_col + 8.0, cs_col + 8.0 + shift_a);
                if (ret_lo < sw_t - 5.0) {
                  cand["contacts"][ci_col] = overlay_fn(cand["contacts"][ci_col], ret_lo, sw_t,
                      [](double) { return Point{0.5, -1.0}; }, 4.0, true);
                }
                double col_hi = next_opp_opt ? std::min(ce_col, ce_col - 30.0 + shift_b)
                                             : std::min(ce_col, std::max(chain_col_end + 15.0, ce_col - 60.0));
                if (col_hi < ce_col - 5.0 && !next_opp_opt) col_hi = std::min(ce_col, col_hi + shift_b);
                cand["contacts"][ci_col] = overlay_exclusive(s, cand["contacts"][ci_col],
                    sw_t + 1.0, col_hi, col, 0.0, 0.0, 4.0, true);
              } else {
                double lo = std::max(cs_col + 8.0, sw_nom + shift_a);
                double col_hi = std::min(ce_col, std::min(ce_col - 60.0, chain_col_end + 15.0) + shift_b);
                if (col_hi <= lo + 20.0) col_hi = std::min(ce_col, ce_col - 60.0 + shift_b);
                cand["contacts"][ci_col] = overlay_exclusive(s, cand["contacts"][ci_col],
                    lo, col_hi, col, 0.0, 0.0, 4.0, true);
              }
              double opp_lo = cand["contacts"][ci_opp].at("pressSource").is_null()
                  ? cs_opp
                  : std::max(cs_opp + 8.0, (retreat_prefix ? cs_opp + 8.0 : sw_nom) + shift_a);
              cand["contacts"][ci_opp] = overlay_exclusive(s, cand["contacts"][ci_opp],
                  opp_lo, retreat_prefix ? ce_opp : std::min(ce_opp, ce_opp + shift_b), opp_col, 0.0, 0.0, 4.0, true);

              if (next_opp_opt && retreat_prefix) {
                std::size_t ni = *next_opp_opt;
                double ns = cand["contacts"][ni].at("startMs"), ne = cand["contacts"][ni].at("endMs");
                double n_sw = ce_col - 20.0 + shift_b;
                if (ns + 12.0 < n_sw && n_sw < ne - 20.0) {
                  cand["contacts"][ni] = overlay_fn(cand["contacts"][ni], ns + 8.0 + shift_a, n_sw,
                      [](double) { return Point{0.5, -1.0}; }, 4.0, true);
                  cand["contacts"][ni] = overlay_exclusive(s, cand["contacts"][ni], n_sw + 1.0, ne, opp_col, 0.0, 0.0, 4.0, true);
                }
              }
              return cand;
            };
            if (certify_and_apply(s, nec, best, history, audit, "Stage2RouteBothColorsBeforeOffload", builder, true)) {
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

// P5c: SeparateRealDownFromCertifiedCarrier + ReturnCrossingResponsibilityToIndex (C348, C375, C391+C405)
bool run_separate_down_from_certified_carrier(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;
  int uid = 0;

  for (int iter = 0; iter < 6; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");

    std::vector<const judgment::Object *> bad_arcs;
    for (const auto &e : rep.at("issues")) {
      if ((e.at("rule") != "E006" && e.at("rule") != "E001") || e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it != obj_by_id.end() && it->second->kind == "arc") bad_arcs.push_back(it->second);
    }
    if (bad_arcs.empty()) break;
    std::sort(bad_arcs.begin(), bad_arcs.end(), [](auto a, auto b) { return a->time < b->time; });
    bad_arcs.erase(std::unique(bad_arcs.begin(), bad_arcs.end()), bad_arcs.end());

    bool step_improved = false;
    std::set<std::string> tried;
    for (auto *arc : bad_arcs) {
      if (step_improved) break;
      int col = int(arc->arc.color);
      // Find earlier owner of `col` whose contact has a real pressSource AND overlaps a Track-1/necessary certificate
      std::string own_id;
      for (const auto &d : dye) {
        if (d.at("timeMs").get<double>() > arc->end + kEps) break;
        if (d.value("color", -1) == col && (d.value("kind", "") == "cooldown-start" || d.value("kind", "") == "protected-up" || d.value("kind", "") == "acquire")) {
          if (!d.value("contact", "").empty()) own_id = d.value("contact", "");
        }
      }
      if (own_id.empty()) continue;
      auto oi_opt = find_cid(cs, own_id);
      if (!oi_opt || !is_index(cs[*oi_opt].at("finger")) || cs[*oi_opt].at("pressSource").is_null()) continue;
      std::size_t oi = *oi_opt;
      if (!tried.insert(own_id + ":" + std::to_string(col)).second) continue;

      std::string ps_id = cs[oi].at("pressSource");
      auto ps_it = obj_by_id.find(ps_id);
      if (ps_it == obj_by_id.end()) continue;
      const auto *ps_obj = ps_it->second;
      double c_start = cs[oi].at("startMs");
      double chain_end = chain_end_tight(s, col, c_start, arc->end, 120.0);
      // Expand up to any further E006/E001 arc of the same color within 2400ms (120ms gap: bridges 101ms C391->O706 without jumping 150ms C348->O621!)
      for (auto *ba : bad_arcs) {
        if (int(ba->arc.color) == col && ba->time >= c_start && ba->end <= c_start + 2400.0) {
          chain_end = std::max(chain_end, chain_end_tight(s, col, ba->time, ba->end, 120.0));
        }
      }
      std::string orig_f = cs[oi].at("finger");

      for (const char *thumb_f : {"L.thumb", "R.thumb"}) {
        if (step_improved) break;
        std::string opp_thumb = (std::string(thumb_f) == "R.thumb") ? "L.thumb" : "R.thumb";
        // Find contacts on `thumb_f` inside [c_start + 35, chain_end + 100]:
        // allow swappable 8ms short thumb presses if `opp_thumb` is free there;
        // clamp `cont_end` cleanly before the next non-swappable contact on `thumb_f` (e.g. 69550 before 69600!).
        std::vector<std::size_t> swap_thumbs;
        double cap_end = chain_end + 100.0;
        bool blocked = false;
        for (std::size_t j = 0; j < cs.size(); ++j) {
          if (cs[j].at("finger") != thumb_f) continue;
          double sj = cs[j].at("startMs"), ej = cs[j].at("endMs");
          if (ej < c_start + 35.0 || sj > chain_end + 160.0) continue;
          if (sj >= chain_end - 10.0) { cap_end = std::min(cap_end, sj - 45.0); continue; }
          if ((ej - sj) <= 12.0 && finger_is_free(cs, opp_thumb, sj - 15.0, ej + 15.0)) {
            swap_thumbs.push_back(j);
          } else {
            blocked = true; break;
          }
        }
        if (blocked || cap_end <= c_start + 100.0) continue;

        // First check if a trailing no-down index contact `c_tail` (e.g. C405@76375) needs ReturnCrossingResponsibilityToIndex!
        std::optional<std::size_t> tail_opt;
        for (std::size_t j = 0; j < cs.size(); ++j) {
          if (cs[j].at("finger") == orig_f && cs[j].at("pressSource").is_null() &&
              cs[j].at("startMs").get<double>() > c_start + 800.0 &&
              cs[j].at("startMs").get<double>() < cap_end + 100.0) {
            tail_opt = j; break;
          }
        }
        if (tail_opt) {
          std::size_t ti = *tail_opt;
          double t_start = cs[ti].at("startMs"), t_end = cs[ti].at("endMs");
          double opp_end = chain_end_tight(s, 1 - col, t_end - 50.0, t_end + 300.0, 200.0);
          double ret_end = std::max(t_end, opp_end);
          std::set<std::string> skip_t = {cs[ti].at("id")};
          double nxt_on_f = next_contact_start(cs, orig_f, t_start, skip_t);
          ret_end = std::min(ret_end, nxt_on_f - 30.0);
          int cur_uid2 = ++uid;
          auto builder_cross = [&](double shift_a, double shift_d) -> std::optional<json> {
            json cand = best;
            for (auto si : swap_thumbs) cand["contacts"][si]["finger"] = opp_thumb;
            json orig = cand["contacts"][oi];
            double orig_e = orig.at("endMs");
            double cont_start = ps_obj->time + 40.0 + shift_a;
            double thumb_end = t_start - 45.0 + shift_a;
            if (thumb_end <= cont_start + 200.0) return std::nullopt;
            json thumb_c = clip_contact(orig, cont_start, thumb_end);
            thumb_c["finger"] = thumb_f;
            thumb_c["pressSource"] = nullptr;
            double ov_start = std::max(cont_start, orig_e - 40.0 + shift_a);
            thumb_c = overlay_exclusive(s, thumb_c, ov_start, thumb_end, col, 0.08, 0.0, 4.0, false);
            thumb_c = overlay_fn(thumb_c, thumb_end - 50.0, thumb_end,
                [&](double t) { return color_chain_target(s, col, t, path_at(thumb_c, t)); }, 4.0, false);
            cand["contacts"][oi] = std::move(thumb_c);

            cand["contacts"].push_back(make_short_press("s2-split-down-" + ps_id + "-" + std::to_string(cur_uid2),
                orig_f, *ps_obj, shift_d));
            for (auto &c : cand["contacts"]) {
              if (c.at("finger") == orig_f && c.at("startMs").get<double>() < ps_obj->time - 20.0 &&
                  c.at("endMs").get<double>() > ps_obj->time - 25.0) {
                c = clip_contact(c, c.at("startMs"), ps_obj->time - 25.0);
              }
            }

            json old_t = cand["contacts"][ti];
            double adv_s = t_start - 75.0 + shift_a;
            double hand_e = t_end + 40.0 + shift_a;
            json c_adv = old_t;
            c_adv["startMs"] = adv_s;
            c_adv["endMs"] = hand_e;
            json np = json::array({{{"timeMs", adv_s}, {"point", color_chain_target(s, col, adv_s, path_at(old_t, t_start))}}});
            for (const auto &k : old_t.at("path")) if (k.at("timeMs").get<double>() > adv_s + kEps && k.at("timeMs").get<double>() < hand_e) np.push_back(k);
            push_knot(np, hand_e, color_chain_target(s, col, hand_e, path_at(old_t, t_end)));
            c_adv["path"] = std::move(np);
            normalize_path(c_adv);
            c_adv = overlay_exclusive(s, c_adv, adv_s, hand_e, col, 0.0, 0.0, 4.0, false);
            cand["contacts"][ti] = std::move(c_adv);

            if (ret_end > hand_e + 120.0) {
              json rtail = old_t;
              rtail["id"] = "s2-cross-ret-" + old_t.at("id").get<std::string>() + "-" + std::to_string(cur_uid2);
              rtail["pressSource"] = nullptr;
              double rs = hand_e + 1.0;
              double safe_end = hand_e + 90.0;
              double ret_join = hand_e + 100.0;
              rtail["startMs"] = rs;
              rtail["endMs"] = ret_end;
              rtail["path"] = json::array({
                {{"timeMs", rs}, {"point", Point{0.5, -1.0}}},
                {{"timeMs", safe_end}, {"point", Point{0.5, -1.0}}},
                {{"timeMs", ret_join}, {"point", color_chain_target(s, 1 - col, ret_join, path_at(old_t, ret_join))}},
                {{"timeMs", ret_end}, {"point", color_chain_target(s, 1 - col, ret_end, path_at(old_t, ret_end))}},
              });
              normalize_path(rtail);
              rtail = overlay_exclusive(s, rtail, ret_join, ret_end, 1 - col, 0.0, 0.0, 4.0, false);
              cand["contacts"].push_back(std::move(rtail));
            }
            return cand;
          };
          if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2ReturnCrossingResponsibilityToIndex", builder_cross)) {
            step_improved = true; any_progress = true; break;
          }
        }

        for (double dx_try : {0.0, 0.08}) {
          if (step_improved) break;
          for (double ov_delta : {90.0, -40.0}) {
            if (step_improved) break;
            int cur_uid = ++uid;
            auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
              json cand = best;
              for (auto si : swap_thumbs) cand["contacts"][si]["finger"] = opp_thumb;
              json orig = cand["contacts"][oi];
              double orig_e = orig.at("endMs");
              double cont_start = ps_obj->time + 40.0 + shift_a;
              double cont_end = cap_end + shift_a;
              json thumb_c = clip_contact(orig, cont_start, cont_end);
              thumb_c["finger"] = thumb_f;
              thumb_c["pressSource"] = nullptr;
              double ov_start = std::max(cont_start, orig_e + ov_delta + shift_a);
              thumb_c = overlay_exclusive(s, thumb_c, ov_start, cont_end, col, dx_try, 0.0, 4.0, false);
              cand["contacts"][oi] = std::move(thumb_c);
              cand["contacts"].push_back(make_short_press("s2-split-down-" + ps_id + "-" + std::to_string(cur_uid),
                  orig_f, *ps_obj, shift_d));
              for (auto &c : cand["contacts"]) {
                if (c.at("finger") == orig_f && c.at("startMs").get<double>() < ps_obj->time - 20.0 &&
                    c.at("endMs").get<double>() > ps_obj->time - 25.0) {
                  c = clip_contact(c, c.at("startMs"), ps_obj->time - 25.0);
                }
              }
              return cand;
            };
            if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2SeparateDownFromCertifiedCarrier", builder)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
        // If this thumb was completely free and still failed all geometry variants, the opposite thumb won't help!
        if (!step_improved && swap_thumbs.empty()) break;
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// P5d: PreserveOwnerUntilGroupClearThenReuseIndex (72000ms 4-down packet reusing R.index with peak=4!)
//      + Short Ground-Tap Y-Offset for residual T003 (O708 / C403)
bool run_preserve_owner_and_short_tap_t003(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  int uid = 0;
  {
    repair_checkpoint();
    const auto &rep = best.at("report");
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");

    std::vector<const judgment::Object *> all_disc;
    for (const auto &o : s.objects) if (o.kind == "tap" || o.kind == "sky") all_disc.push_back(&o);
    std::sort(all_disc.begin(), all_disc.end(), [](auto a, auto b) { return a->time < b->time; });

    std::set<std::string> miss_ids;
    for (const auto &e : rep.at("issues")) if (e.at("rule") == "E001" && !e.at("sources").empty()) miss_ids.insert(e.at("sources")[0]);

    for (std::size_t i = 0; i < all_disc.size(); ) {
      std::size_t j = i + 1;
      while (j < all_disc.size() && all_disc[j]->time - all_disc[i]->time <= 3.0) ++j;
      if (j - i == 4) {
        const judgment::Object *miss_o = nullptr;
        for (std::size_t k = i; k < j; ++k) if (miss_ids.count(all_disc[k]->id)) { miss_o = all_disc[k]; break; }
        if (miss_o) {
          double t = miss_o->time;
          // Check if an index contact `c_cur` spans across `t` holding an Arc `arc_at_t` of color `col` starting at `t`
          for (std::size_t ci = 0; ci < cs.size(); ++ci) {
            if (!is_index(cs[ci].at("finger")) || cs[ci].at("pressSource").is_null()) continue;
            if (cs[ci].at("startMs").get<double>() >= t - 100.0 || cs[ci].at("endMs").get<double>() <= t + 20.0) continue;
            std::string f = cs[ci].at("finger");
            // Find which color `c_cur` holds at `t`
            int hold_col = -1;
            for (const auto &d : dye) {
              if (d.at("timeMs").get<double>() > t) break;
              if (d.value("contact", "") == cs[ci].at("id").get<std::string>() && d.value("kind", "") == "acquire")
                hold_col = d.value("color", -1);
            }
            if (hold_col < 0) continue;
            // Find the PREVIOUS owner `c_prev` of `hold_col` before `cs[ci].startMs`
            std::string prev_id;
            for (const auto &d : dye) {
              if (d.at("timeMs").get<double>() >= cs[ci].at("startMs").get<double>()) break;
              if (d.value("color", -1) == hold_col && d.value("kind", "") == "acquire" && !d.value("contact", "").empty())
                prev_id = d.value("contact", "");
            }
            auto pi_opt = prev_id.empty() ? std::nullopt : find_cid(cs, prev_id);
            if (!pi_opt) continue;
            // Find group-clear time of `hold_col` before `t` (last arc of hold_col ending before `t`)
            double prev_arc_end = -1e30;
            for (auto ai : s.arc_objects) {
              const auto &ao = s.objects[ai];
              if (!ao.auxiliary && int(ao.arc.color) == hold_col && ao.end <= t - 50.0 && ao.end > cs[ci].at("startMs").get<double>()) {
                prev_arc_end = std::max(prev_arc_end, ao.end);
              }
            }
            if (prev_arc_end < 0) continue;
            // Find the Arc of `hold_col` starting at `t` (e.g. O652) and which packet note `o_arc` shares its x!
            const judgment::Object *arc_at_t = nullptr;
            for (auto ai : s.arc_objects) {
              const auto &ao = s.objects[ai];
              if (!ao.auxiliary && int(ao.arc.color) == hold_col && std::abs(ao.time - t) <= 5.0) { arc_at_t = &ao; break; }
            }
            const judgment::Object *o_arc = miss_o;
            if (arc_at_t) {
              double best_dx = 1e30;
              Point ap = color_chain_target(s, hold_col, t, arc_at_t->point);
              for (std::size_t k = i; k < j; ++k) {
                if (all_disc[k]->kind == "tap" && std::abs(all_disc[k]->point[0] - ap[0]) < best_dx) {
                  best_dx = std::abs(all_disc[k]->point[0] - ap[0]); o_arc = all_disc[k];
                }
              }
            }
            std::string thumb_f = (f == "R.index") ? "R.thumb" : "L.thumb";
            double cur_start = cs[ci].at("startMs"), cur_end = cs[ci].at("endMs");
            if (!finger_is_free(cs, thumb_f, cur_start - 15.0, cur_start + 23.0)) continue;
            int cur_uid = ++uid;
            auto builder = [&](double shift_a, double shift_d) -> std::optional<json> {
              json cand = best;
              double prev_ext = prev_arc_end - 40.0 + shift_a;
              if (prev_ext <= cand["contacts"][*pi_opt].at("startMs").get<double>() + 20.0) return std::nullopt;
              // 1. Extend previous owner to prev_ext following hold_col
              cand["contacts"][*pi_opt] = clip_contact(cand["contacts"][*pi_opt], cand["contacts"][*pi_opt].at("startMs"), prev_ext);
              cand["contacts"][*pi_opt] = overlay_exclusive(s, cand["contacts"][*pi_opt],
                  std::max(cand["contacts"][*pi_opt].at("startMs").get<double>() + 8.0, cur_start - 15.0 + shift_a),
                  prev_ext, hold_col, 0.08, 0.0, 4.0, true);
              // 2. Crop c_cur to 8ms real down on thumb_f
              Point cp0 = path_at(cand["contacts"][ci], cur_start);
              cand["contacts"][ci]["finger"] = thumb_f;
              cand["contacts"][ci]["startMs"] = cur_start + shift_d;
              cand["contacts"][ci]["endMs"] = cur_start + 8.0 + shift_d;
              cand["contacts"][ci]["path"] = json::array({
                {{"timeMs", cur_start + shift_d}, {"point", cp0}},
                {{"timeMs", cur_start + 8.0 + shift_d}, {"point", cp0}},
              });
              // 2b. If o_arc != miss_o, move o_arc's existing thumb press to miss_o!
              if (o_arc != miss_o) {
                Point mpt = discrete_press_point(*miss_o);
                for (auto &c : cand["contacts"]) {
                  if (!c.at("pressSource").is_null() && c.at("pressSource") == o_arc->id) {
                    c["pressSource"] = miss_o->id;
                    c["sources"] = json::array({miss_o->id});
                    c["path"] = json::array({
                      {{"timeMs", c.at("startMs")}, {"point", mpt}},
                      {{"timeMs", c.at("endMs")}, {"point", mpt}},
                    });
                    break;
                  }
                }
              }
              // 3. Create new press on freed index `f` at `t` for `o_arc`, holding until `cur_end` to catch the concurrent Arc!
              Point mp = {o_arc->point[0], 0.0};
              cand["contacts"].push_back({
                {"id", "s2-reuse-" + o_arc->id + "-" + std::to_string(cur_uid)},
                {"finger", f},
                {"pressSource", o_arc->id},
                {"startMs", t + shift_d},
                {"endMs", cur_end + shift_a},
                {"sources", json::array({o_arc->id})},
                {"path", json::array({{{"timeMs", t + shift_d}, {"point", mp}}, {{"timeMs", cur_end + shift_a}, {"point", mp}}})}
              });
              // Shift the other 3 simultaneous packet downs by shift_d to preserve simultaneous clock!
              if (std::abs(shift_d) > kEps) {
                std::set<std::string> peers;
                for (std::size_t k = i; k < j; ++k) if (all_disc[k] != o_arc) peers.insert(all_disc[k]->id);
                for (auto &c : cand["contacts"]) {
                  if (!c.at("pressSource").is_null() && peers.count(c.at("pressSource").get<std::string>())) {
                    c["startMs"] = c.at("startMs").get<double>() + shift_d;
                    c["endMs"] = c.at("endMs").get<double>() + shift_d;
                    for (auto &kn : c["path"]) kn["timeMs"] = kn.at("timeMs").get<double>() + shift_d;
                  }
                }
              }
              return cand;
            };
            if (certify_and_apply_down_phase(s, nec, best, history, audit, "Stage2PreserveOwnerReuseIndexPacket", builder)) {
              any_progress = true;
              break;
            }
          }
        }
      }
      i = j;
    }
  }

  // (d) Short Ground-Tap Y-Offset for residual T003 on a low Arc (e.g. Lamentrain O708 / C403: 8ms ground tap at y=0 -> y=-0.18!)
  {
    repair_checkpoint();
    const json issues_snap = best.at("report").at("issues");
    const json cs_snap = best.at("contacts");
    for (const auto &e : issues_snap) {
      if (e.at("rule") != "T003" || e.at("sources").size() < 2) continue;
      std::string cid = e.at("sources")[1];
      auto ci_opt = find_cid(cs_snap, cid);
      if (!ci_opt) continue;
      double cs0 = cs_snap[*ci_opt].at("startMs"), ce0 = cs_snap[*ci_opt].at("endMs");
      if (ce0 - cs0 > 15.0) continue;
      if (path_at(cs_snap[*ci_opt], cs0)[1] > 0.08) continue;
      auto builder = [&](double, double) -> std::optional<json> {
        json cand = best;
        auto ci2 = find_cid(cand["contacts"], cid);
        if (!ci2) return std::nullopt;
        for (auto &k : cand["contacts"][*ci2]["path"]) {
          k["point"][1] = k["point"][1].get<double>() - 0.18;
        }
        return cand;
      };
      if (certify_and_apply(s, nec, best, history, audit, "Stage2ShortGroundTapYOffsetT003", builder, false)) {
        any_progress = true;
      }
    }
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

  const bool had_amb = !best.at("report").at("timelineAudit").at("ambiguities").empty();
  run_slice(1800, [&] { run_same_hand_dual_arc_offload(s, nec, best, history, audit); });
  run_slice(2200, [&] { run_dual_arc_cluster_fusion(s, nec, best, history, audit); });
  run_slice(2200, [&] { run_protected_refresh_corridor_closure(s, nec, best, history, audit); });
  run_slice(2200, [&] { run_bifurcated_sky_head_entry(s, nec, best, history, audit); });
  run_slice(2600, [&] { run_certified_missing_downs(s, nec, best, history, audit); });
  run_slice(2200, [&] { run_local_hold_visits_and_ambs(s, nec, best, history, audit); });
  run_slice(3400, [&] { run_atomic_four_down_packets(s, nec, best, history, audit); });
  if (had_amb) {
    run_slice(1200, [&] { run_preserve_owner_and_short_tap_t003(s, nec, best, history, audit); });
    run_slice(4200, [&] { run_separate_down_from_certified_carrier(s, nec, best, history, audit); });
    run_slice(5200, [&] { run_route_both_colors_before_offload(s, nec, best, history, audit); });
    run_slice(600, [&] { run_preserve_owner_and_short_tap_t003(s, nec, best, history, audit); });
    run_slice(1800, [&] { run_certified_owner_crop_and_split_closure(s, nec, best, history, audit); });
  } else {
    run_slice(5200, [&] { run_certified_owner_crop_and_split_closure(s, nec, best, history, audit); });
    run_slice(2400, [&] { run_certified_missing_downs(s, nec, best, history, audit); });
    run_slice(2200, [&] { run_certified_owner_crop_and_split_closure(s, nec, best, history, audit); });
    run_slice(1800, [&] { run_separate_down_from_certified_carrier(s, nec, best, history, audit); });
    run_slice(1800, [&] { run_route_both_colors_before_offload(s, nec, best, history, audit); });
    run_slice(800, [&] { run_preserve_owner_and_short_tap_t003(s, nec, best, history, audit); });
  }
  run_slice(1200, [&] { run_bifurcated_sky_head_entry(s, nec, best, history, audit); });
  repair_deadline = outer_deadline;
}

} // namespace arcaea::schedule::stage2_util
