#include "arcaea/execution/stage2_t003.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/stage2_transactions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace arcaea::schedule::stage2_util {
namespace {

using Object = judgment::Object;
// These are the same game-plane acceptance radii used by Source::accepts
// and schedule::check, including its spatial perturbations for Holds.
constexpr double arc_rx = 1.9 / 8.5;
constexpr double arc_ry = 2.5 / 8.5;
constexpr double sky_line = 5.5 / 8.5;
constexpr double ground_top = (1.0 + 4.5 * 0.4) / 8.5;
constexpr double down_guard = 8.0;
constexpr double sample_ms = 2.0;

bool continuous(const Object &o) { return o.kind == "arc" || o.kind == "hold"; }

// Keep the original down and all knots outside the proposed local interval.
// Unique, ordered knots avoid the duplicate-knot interpolation difference
// between the timeline and the margin checker.
json rewrite(const json &original, double lo, double hi,
             const std::function<Point(double)> &position) {
  const double start = original.at("startMs"), end = original.at("endMs");
  lo = std::max(start, lo);
  hi = std::min(end, hi);
  if (lo >= hi - kEps) return original;
  json c = original, path = json::array();
  const double ramp = judgment::definition("techniques").at("margin").at("phaseMs");
  for (const auto &k : original.at("path")) {
    if (k.at("timeMs").get<double>() < lo - ramp - kEps)
      push_knot(path, k.at("timeMs"), k.at("point").get<Point>());
  }
  if (lo - ramp >= start) push_knot(path, lo - ramp, path_at(original, lo - ramp));
  push_knot(path, lo, position(lo));
  for (double q = std::ceil((lo + 1e-6) / sample_ms) * sample_ms;
       q < hi - kEps; q += sample_ms) {
    repair_checkpoint();
    push_knot(path, q, position(q));
  }
  push_knot(path, hi, position(hi));
  if (hi + ramp <= end) push_knot(path, hi + ramp, path_at(original, hi + ramp));
  for (const auto &k : original.at("path")) {
    if (k.at("timeMs").get<double>() > hi + ramp + kEps)
      push_knot(path, k.at("timeMs"), k.at("point").get<Point>());
  }
  c["path"] = std::move(path);
  normalize_path(c);
  return c;
}

double safe_start(const json &c) {
  return c.at("startMs").get<double>() + (c.at("pressSource").is_null() ? 0.0 : down_guard);
}

struct Box {
  double lx = -std::numeric_limits<double>::infinity();
  double hx = std::numeric_limits<double>::infinity();
  double ly = -std::numeric_limits<double>::infinity();
  double hy = std::numeric_limits<double>::infinity();
  bool valid() const { return lx <= hx && ly <= hy; }
  Point center(Point fallback) const {
    return {std::isfinite(lx) && std::isfinite(hx) ? (lx + hx) / 2.0
                                                       : std::clamp(fallback[0], lx, hx),
            std::isfinite(ly) && std::isfinite(hy) ? (ly + hy) / 2.0
                                                       : std::clamp(fallback[1], ly, hy)};
  }
};

class Closure {
 public:
  Closure(const judgment::Source &source, const Necessity &necessity,
          json &plan, json &history, json &audit)
      : s_(source), nec_(necessity), best_(plan), history_(history), audit_(audit),
        phase_(judgment::definition("techniques").at("margin").at("phaseMs")),
        fraction_(judgment::definition("techniques").at("margin").at("spatialRadiusFraction")) {
    for (const auto &o : s_.objects) objects_.emplace(o.id, &o);
  }

  void run() {
    // Every accepted transaction strictly reduces issues + ambiguities. Always
    // restart on its new ledger; never retain references into a replaced plan.
    for (int round=0;round<3;++round) {
      repair_checkpoint();
      std::vector<json> issues;
      std::set<std::pair<std::string, std::string>> seen;
      for (const auto &e : best_.at("report").at("issues")) {
        if (e.at("rule") != "T003" || e.at("sources").size() != 2) continue;
        const std::string source = e.at("sources")[0], contact = e.at("sources")[1];
        if (seen.emplace(source, contact).second) issues.push_back(e);
      }
      bool progress = false;
      for (const auto &issue : issues) {
        repair_checkpoint();
        if (try_issue(issue)) { progress = true; break; }
      }
      if (!progress) return;
    }
  }

 private:
  const judgment::Source &s_;
  const Necessity &nec_;
  json &best_, &history_, &audit_;
  double phase_, fraction_;
  std::map<std::string, const Object *> objects_;

  bool admit(const char *method,
             const std::function<std::optional<json>(double, double)> &builder) {
    repair_checkpoint();
    // Both clocks always receive {-phase, 0, +phase}; never downgrade to a
    // three-replay certificate, including for purely geometric proposals.
    return certify_and_apply(s_, nec_, best_, history_, audit_, method, builder, true);
  }

  std::vector<const Object *> actual_sources(const std::string &id) const {
    std::vector<const Object *> result;
    std::set<std::string> seen;
    for (const auto &h : best_.at("report").at("judgmentHits")) {
      if (h.at("contact") != id) continue;
      const std::string source = h.at("source");
      const auto it = objects_.find(source);
      if (it != objects_.end() && seen.insert(source).second) result.push_back(it->second);
    }
    return result;
  }

  Box intersection(const std::vector<const Object *> &sources, double t) const {
    Box b;
    const double dx = arc_rx * fraction_ + 1e-5, dy = arc_ry * fraction_ + 1e-5;
    for (const auto *o : sources) {
      const auto p = s_.target(*o, t);
      const bool ground = o->kind == "hold" || o->kind == "tap";
      const double radius = ground ? 0.25 : arc_rx * (o->kind == "sky" ? o->width : 1.0);
      b.lx = std::max(b.lx, p[0] - radius + dx);
      b.hx = std::min(b.hx, p[0] + radius - dx);
      if (ground) b.hy = std::min(b.hy, ground_top - dy);
      else {
        b.ly = std::max(b.ly, p[1] - arc_ry + dy);
        // Source::accepts clamps the input y at the sky line for low targets;
        // their upper acceptance edge can therefore be unbounded.
        if (p[1] > sky_line || p[1] + arc_ry < sky_line)
          b.hy = std::min(b.hy, p[1] + arc_ry - dy);
      }
    }
    return b;
  }

  Point shared_point(const json &c, const Object &target, double t, int mode,
                     const std::vector<const Object *> &owned) const {
    const auto original = path_at(c, t);
    if (mode == 1) return s_.target(target, t);
    std::vector<const Object *> active;
    for (const auto *o : owned) {
      if (!continuous(*o) || !s_.present(*o, t) || !s_.accepts(*o, original, t)) continue;
      if (mode == 2 && o == &target) continue;
      active.push_back(o);
    }
    if (mode == 0 && s_.present(target, t) &&
        std::find(active.begin(), active.end(), &target) == active.end()) active.push_back(&target);
    if (active.empty()) return original;
    const auto box = intersection(active, t);
    if (!box.valid()) return original;
    Point center = box.center(original);
    const auto safe = [&](Point p) {
      for (const auto *o : active)
        for (const auto d : std::array<Point, 5>{{{0, 0}, {arc_rx * fraction_, 0},
               {-arc_rx * fraction_, 0}, {0, arc_ry * fraction_}, {0, -arc_ry * fraction_}}})
          if (!s_.accepts(*o, {p[0] + d[0], p[1] + d[1]}, t)) return false;
      return true;
    };
    if (!safe(center)) return original;
    if (mode != 2 || !s_.accepts(target, center, t)) return center;
    const std::array<Point, 5> probes{{center, {box.lx, center[1]}, {box.hx, center[1]},
                                    {center[0], box.ly}, {center[0], box.hy}}};
    double distance = std::numeric_limits<double>::infinity();
    for (const auto p : probes) {
      if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || s_.accepts(target, p, t) || !safe(p)) continue;
      const double d = std::pow(p[0] - original[0], 2) + std::pow(p[1] - original[1], 2);
      if (d < distance) { distance = d; center = p; }
    }
    return center;
  }

  bool free_interval(const json &contacts, const std::string &finger,
                     double lo, double hi) const {
    for (const auto &c : contacts) {
      if (c.at("finger") == finger && c.at("startMs").get<double>() < hi + phase_ &&
          c.at("endMs").get<double>() > lo - phase_) return false;
    }
    return true;
  }

  std::string new_id(const json &contacts, const std::string &prefix) const {
    std::set<std::string> ids;
    for (const auto &c : contacts) ids.insert(c.at("id").get<std::string>());
    std::string id = prefix;
    for (std::size_t i = 1; ids.count(id); ++i) id = prefix + "/" + std::to_string(i);
    return id;
  }

  json tracking_contact(const json &contacts, const std::string &id,
                        const std::string &finger, const Object &o,
                        double lo, double hi) const {
    json path = json::array();
    push_knot(path, lo, s_.target(o, lo));
    for (double q = std::ceil((lo + 1e-6) / 4.0) * 4.0; q < hi - kEps; q += 4.0) {
      repair_checkpoint();
      push_knot(path, q, s_.target(o, q));
    }
    push_knot(path, hi, s_.target(o, hi));
    return {{"id", new_id(contacts, id)}, {"finger", finger}, {"pressSource", nullptr},
            {"startMs", lo}, {"endMs", hi}, {"path", path}, {"sources", json::array({o.id})},
            {"judgmentHits", json::array()}, {"method", "source-centre"}};
  }

  Point color_point(int color, double t, double lead, Point fallback) const {
    const Object *latest = nullptr;
    for (auto oi : s_.arc_objects) {
      const auto &o = s_.objects[oi];
      if (int(o.arc.color) == color && s_.present(o, t) &&
          (!latest || o.time > latest->time)) latest = &o;
    }
    return latest ? s_.target(*latest, t + lead) : fallback;
  }

  bool try_issue(const json &issue) {
    const auto oit = objects_.find(issue.at("sources")[0].get<std::string>());
    if (oit == objects_.end() || !continuous(*oit->second)) return false;
    const auto &o = *oit->second;
    const std::string cid = issue.at("sources")[1];
    const auto &contacts = best_.at("contacts");
    std::size_t ci = contacts.size();
    for (std::size_t i = 0; i < contacts.size(); ++i) if (contacts[i].at("id") == cid) { ci = i; break; }
    if (ci == contacts.size() || !is_index(contacts[ci].at("finger"))) return false;
    const auto &c = contacts[ci];
    const double time = issue.at("startMs"), start = c.at("startMs"), end = c.at("endMs");
    const std::string finger = c.at("finger"), opposite = opp_index(finger);
    const auto owned = actual_sources(cid);

    // A short shared successor may have been released immediately after
    // its first hit. Retain its authored tail before trying unrelated prefix
    // rewrites; a partial two-millisecond visit has no phase margin.
    if(end<o.end&&time+phase_>=end){
      double next=std::numeric_limits<double>::infinity();
      for(const auto &peer:contacts)if(peer.at("id")!=cid&&peer.at("finger")==finger&&
          peer.at("startMs").get<double>()>=end-kEps)next=std::min(next,peer.at("startMs").get<double>());
      const auto builder=[&](double a,double b)->std::optional<json>{
        double finish=std::min(o.end+phase_+b,next-phase_);
        if(finish<=end||finish<=time+phase_)return std::nullopt;
        auto extended=c;extended["endMs"]=finish;
        push_knot(extended["path"],finish,s_.target(o,std::min(finish,o.end)));
        json candidate=best_;
        candidate["contacts"][ci]=rewrite(extended,std::max(safe_start(c),time-phase_+a),finish,
            [&](double q){return s_.target(o,std::clamp(q,o.time,o.end));});
        return candidate;
      };
      if(admit("T003SharedSuccessorTailMargin",builder))return true;
    }

    // Erode actual shared acceptance boxes by precisely check()'s spatial
    // perturbations. Mode 2 removes incidental grazing when another contact
    // already supplies the target's real hit; the ledger must prove that fact.
    for (double width : {2 * phase_, 4 * phase_, 8 * phase_, 16 * phase_, -1.0}) {
      for (int mode : {0, 1, 2}) {
        const double lo = width < 0 ? o.time - 3 * phase_ : time - width;
        const double hi = width < 0 ? o.end + 3 * phase_ : time + width;
        const auto builder = [&](double a, double b) -> std::optional<json> {
          json candidate = best_;
          candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), lo + a), hi + b,
              [&](double q) { return shared_point(c, o, q, mode, owned); });
          return candidate;
        };
        const char *method = mode == 0 ? "T003SharedIntersectionCenter" :
                             mode == 1 ? "T003LocalSourceFollowing" : "T003IncidentalGrazingExclusion";
        if (admit(method, builder)) return true;
      }
    }

    // A shared Arc->Hold excursion must give the Arc a real following prefix,
    // rather than touching it once at the same instant as its predecessor.
    for (double width : {3 * phase_ + 1, 4 * phase_ + 1, 5 * phase_ + 1,
                         6 * phase_ + 1, 8 * phase_ + 1}) {
      const auto builder = [&](double a, double b) -> std::optional<json> {
        json candidate = best_;
        candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), time - 3 * phase_ + a),
            time + width + b, [&](double q) { return s_.target(o, q); });
        return candidate;
      };
      if (admit("T003ContinuousPrefixMargin", builder)) return true;
    }

    // Move the interfering Hold to a genuinely idle opposite index. Replay
    // certifies its drag-start semantics and all downstream color protection.
    for (const auto *other : owned) {
      repair_checkpoint();
      if (other->kind != "hold" || other->time > o.end || other->end < o.time) continue;
      for (double pad : {2 * phase_, 3 * phase_}) {
        const auto builder = [&](double a, double b) -> std::optional<json> {
          const double lo = other->time - pad + a, hi = other->end + pad + b;
          if (lo >= hi || !free_interval(contacts, opposite, lo, hi)) return std::nullopt;
          json candidate = best_;
          candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), o.time - 2 * phase_ + a),
              o.end + 2 * phase_ + b, [&](double q) { return s_.target(o, q); });
          candidate["contacts"].push_back(tracking_contact(contacts, cid + "/t003-hold/" + other->id,
                                                         opposite, *other, lo, hi));
          return candidate;
        };
        if (admit("T003IdleIndexHoldOffload", builder)) return true;
      }
    }

    // Short simultaneous branches can separate faster than one phase. Keep
    // the first side outside the common acquisition box until it can follow
    // exclusively; acquire the other branch later with a separate index.
    for (const auto *first : owned) {
      if (first == &o || first->kind != "arc" || o.kind != "arc" ||
          std::abs(first->time - o.time) > kEps) continue;
      for (double delay : {2 * phase_, 3 * phase_, phase_}) {
        std::vector<std::size_t> peers{contacts.size()};
        for (std::size_t ni = 0; ni < contacts.size(); ++ni) {
          if (ni != ci && contacts[ni].at("finger") == opposite &&
              contacts[ni].at("startMs").get<double>() <= o.end + 5 * phase_ &&
              contacts[ni].at("endMs").get<double>() >= o.time - 5 * phase_) peers.push_back(ni);
        }
        for (auto ni : peers) {
          const auto builder = [&](double a, double b) -> std::optional<json> {
            const double arrival = o.time + delay + a, release = o.end + 2 * phase_ + b;
            if (arrival >= o.end - 1.0 || arrival >= release) return std::nullopt;
            if (ni == contacts.size() && !free_interval(contacts, opposite, arrival, release)) return std::nullopt;
            Point exclusive = s_.target(*first, first->time + 0.4 * (first->end - first->time));
            exclusive[1] = s_.target(*first, first->time)[1];
            const Point entry = s_.target(*first, first->time + phase_);
            const auto follow = [&](double q) -> Point {
              if (q <= first->time) return exclusive;
              if (q < first->time + phase_) {
                const double r = (q - first->time) / phase_;
                return {exclusive[0] + r * (entry[0] - exclusive[0]),
                        exclusive[1] + r * (entry[1] - exclusive[1])};
              }
              return s_.target(*first, q);
            };
            json candidate = best_;
            candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), first->time - 3 * phase_ + a),
                std::min(end, first->end + phase_), follow);
            if (ni == contacts.size())
              candidate["contacts"].push_back(tracking_contact(contacts, cid + "/t003-fork/" + o.id,
                                                             opposite, o, arrival, release));
            else candidate["contacts"][ni] = rewrite(contacts[ni], std::max(safe_start(contacts[ni]), arrival),
                release, [&](double q) { return s_.target(o, q); });
            return candidate;
          };
          if (admit("T003DelayedExclusiveBranchOffload", builder)) return true;
        }
      }
    }

    // Drop a redundant partial shared tail before the new branch appears.
    for (double lead : {phase_ + 1, 2 * phase_, 3 * phase_, 4 * phase_, 6 * phase_}) {
      const auto builder = [&](double a, double) -> std::optional<json> {
        const double finish = time - lead + a;
        if (finish <= start + down_guard || finish >= end) return std::nullopt;
        json candidate = best_;
        candidate["contacts"][ci] = clip_contact(c, start, finish);
        return candidate;
      };
      if (admit("T003EarlySharedTailRelease", builder)) return true;
    }

    // A continuation just after a fragile release can yield time to its old
    // episode. Move only null-down continuations, or offload a mandatory down
    // to the opposite index, never erase that physical input.
    std::vector<std::size_t> successors{contacts.size()};
    for (std::size_t ni = 0; ni < contacts.size(); ++ni) {
      if (ni != ci && contacts[ni].at("finger") == finger &&
          contacts[ni].at("startMs").get<double>() >= end &&
          contacts[ni].at("startMs").get<double>() < end + 5 * phase_) successors.push_back(ni);
    }
    for (double extra : {2 * phase_ + 1, 3 * phase_ + 1, 4 * phase_ + 1, 6 * phase_ + 1}) {
      for (auto ni : successors) {
        const auto builder = [&](double a, double b) -> std::optional<json> {
          json candidate = best_;
          const double finish = end + extra + a;
          auto extended = c;
          extended["endMs"] = finish;
          push_knot(extended["path"], finish, path_at(c, end));
          candidate["contacts"][ci] = std::move(extended);
          if (ni < contacts.size()) {
            const auto &next = contacts[ni];
            if (next.at("pressSource").is_null()) {
              const double resume = std::max(finish + 1.0, next.at("startMs").get<double>() + extra + b);
              if (resume >= next.at("endMs").get<double>() - kEps) return std::nullopt;
              candidate["contacts"][ni] = clip_contact(next, resume, next.at("endMs"));
            } else candidate["contacts"][ni]["finger"] = opposite;
          }
          return candidate;
        };
        if (admit("T003ReleaseMarginAndSuccessorOffload", builder)) return true;
      }
    }

    for (auto ni : successors) {
      if (ni == contacts.size() || !contacts[ni].at("pressSource").is_null()) continue;
      const auto &next = contacts[ni];
      for (double keep : {0.0, phase_, 2 * phase_, 3 * phase_, 4 * phase_}) {
        const auto builder = [&](double a, double b) -> std::optional<json> {
          const double seam = std::min(end - 1.0, time - keep + a);
          const double resume = std::max(seam + 1.0, next.at("startMs").get<double>() + keep + b);
          if (resume >= next.at("endMs").get<double>() || seam <= safe_start(c)) return std::nullopt;
          json candidate = best_, joined = clip_contact(c, start, seam);
          joined["endMs"] = next.at("endMs");
          push_knot(joined["path"], resume, path_at(next, resume));
          for (const auto &k : next.at("path")) if (k.at("timeMs").get<double>() > resume + kEps)
            push_knot(joined["path"], k.at("timeMs"), k.at("point").get<Point>());
          for (const auto &id : next.at("sources"))
            if (std::find(joined["sources"].begin(), joined["sources"].end(), id) == joined["sources"].end())
              joined["sources"].push_back(id);
          candidate["contacts"][ci] = std::move(joined);
          candidate["contacts"].erase(candidate["contacts"].begin() + ni);
          return candidate;
        };
        if (admit("T003ContinuousSuccessorMerge", builder)) return true;
      }
    }

    // If the oldest episode only grazes a new fork, let the surviving peer
    // cover its common prefix before following one branch. The old episode
    // lifts before the fork; a mandatory successor down remains untouched.
    // The source-clock prefix itself must survive check()'s +/-phase tests.
    if (o.kind == "arc") for (std::size_t ni = 0; ni < contacts.size(); ++ni) {
      const auto &peer = contacts[ni];
      if (ni == ci || peer.at("finger") != opposite ||
          peer.at("startMs").get<double>() > time - phase_ ||
          peer.at("endMs").get<double>() < time + 5 * phase_) continue;
      for (auto oi : s_.arc_objects) {
        const auto &other = s_.objects[oi];
        if (other.arc.color == o.arc.color || std::abs(other.time - o.time) > kEps) continue;
        const auto p = s_.target(o, o.time), q = s_.target(other, other.time);
        const Point center{(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0};
        for (const Object *tail : std::array<const Object *, 2>{{&o, &other}}) {
          for (double lead : {2 * phase_ + 1, 3 * phase_ + 1, 4 * phase_ + 1}) {
            for (double width : {3 * phase_ + 1, 4 * phase_ + 1, 6 * phase_ + 1}) {
              const auto builder = [&](double a, double b) -> std::optional<json> {
                const double finish = time - lead + a;
                if (finish <= start + down_guard || finish >= end) return std::nullopt;
                const auto follow = [&](double probe) -> Point {
                  if (probe <= time + phase_) return center;
                  if (probe < time + phase_ + 1.0) {
                    const double r = probe - time - phase_;
                    const auto entry = s_.target(*tail, time + phase_ + 1.0);
                    return {center[0] + r * (entry[0] - center[0]), center[1] + r * (entry[1] - center[1])};
                  }
                  return s_.target(*tail, probe);
                };
                json candidate = best_;
                candidate["contacts"][ci] = clip_contact(c, start, finish);
                candidate["contacts"][ni] = rewrite(peer, std::max(safe_start(peer), time - 3 * phase_ + a),
                    time + width + b, follow);
                return candidate;
              };
              if (admit("T003SharedPrefixPeerAndEarlyRelease", builder)) return true;
            }
          }
        }
      }
    }

    // Preserve a color corridor through source-unit boundaries. Advancing
    // within the selected segment (clamped by Source::target) supplies a tail
    // witness without deriving any timing or ownership from historical plans.
    std::set<int> colors;
    for (const auto *source : owned) if (source->kind == "arc") colors.insert(int(source->arc.color));
    for (int color : colors) {
      for (double lead : {phase_ / 2, phase_, 1.5 * phase_, 2 * phase_, -phase_ / 2, -phase_}) {
        for (double width : {4 * phase_, 8 * phase_, 16 * phase_, 32 * phase_}) {
          const auto builder = [&](double a, double b) -> std::optional<json> {
            json candidate = best_;
            candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), time - 3 * phase_ + a),
                time + width + b, [&](double q) { return color_point(color, q, lead, path_at(c, q)); });
            return candidate;
          };
          if (admit("T003ColorCorridorPhaseAlignment", builder)) return true;
        }
      }
    }

    std::set<int> palette;
    for (auto oi : s_.arc_objects) palette.insert(int(s_.objects[oi].arc.color));
    for (std::size_t ni = 0; ni < contacts.size(); ++ni) {
      const auto &peer = contacts[ni];
      if (ni == ci || peer.at("finger") != opposite || peer.at("endMs").get<double>() < time - 3 * phase_ ||
          peer.at("startMs").get<double>() > time + 3 * phase_) continue;
      std::vector<std::size_t> continuations{contacts.size()};
      for (std::size_t nj = 0; nj < contacts.size(); ++nj) {
        if (nj != ni && contacts[nj].at("finger") == opposite && contacts[nj].at("pressSource").is_null() &&
            contacts[nj].at("startMs").get<double>() >= peer.at("endMs").get<double>() &&
            contacts[nj].at("startMs").get<double>() < peer.at("endMs").get<double>() + 5 * phase_)
          continuations.push_back(nj);
      }
      for (auto nj : continuations) for (int color : palette) for (int peer_color : palette) {
        if (color == peer_color) continue;
        for (double lead : {0.0, phase_ / 2, phase_, 1.5 * phase_, 2 * phase_, -phase_ / 2, -phase_}) {
          for (double width : {4 * phase_, 8 * phase_, 16 * phase_, 32 * phase_}) {
            const auto builder = [&](double a, double b) -> std::optional<json> {
              json candidate = best_, joined = peer;
              if (nj < contacts.size()) {
                const auto &next = contacts[nj];
                joined["endMs"] = next.at("endMs");
                for (double q = std::ceil(peer.at("endMs").get<double>()) + sample_ms;
                     q < std::ceil(next.at("startMs").get<double>()); q += sample_ms) {
                  repair_checkpoint();
                  push_knot(joined["path"], q, color_point(peer_color, q, lead, path_at(peer, q)));
                }
                for (const auto &k : next.at("path"))
                  push_knot(joined["path"], k.at("timeMs"), k.at("point").get<Point>());
                for (const auto &id : next.at("sources"))
                  if (std::find(joined["sources"].begin(), joined["sources"].end(), id) == joined["sources"].end())
                    joined["sources"].push_back(id);
              }
              joined = rewrite(joined, std::max(safe_start(joined), time - 3 * phase_ + a), time + width + b,
                  [&](double q) { return color_point(peer_color, q, lead, path_at(joined, q)); });
              candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), time - 3 * phase_ + a), time + width + b,
                  [&](double q) { return color_point(color, q, lead, path_at(c, q)); });
              candidate["contacts"][ni] = std::move(joined);
              if (nj < contacts.size()) candidate["contacts"].erase(candidate["contacts"].begin() + nj);
              return candidate;
            };
            if (admit("T003JointColorCorridorAndContinuation", builder)) return true;
          }
        }
      }
    }

    // Two simultaneous index paths must sometimes move together: fixing only
    // one can make the other steal the newly exposed color. Outward offsets
    // and their opposite signs are geometric candidates, certified in replay.
    if (o.kind == "arc") for (std::size_t ni = 0; ni < contacts.size(); ++ni) {
      const auto &peer = contacts[ni];
      if (ni == ci || peer.at("finger") != opposite || peer.at("endMs").get<double>() < time - 3 * phase_ ||
          peer.at("startMs").get<double>() > time + 3 * phase_) continue;
      for (auto oi : s_.arc_objects) {
        const auto &other = s_.objects[oi];
        if (other.arc.color == o.arc.color || std::abs(other.time - o.time) > phase_ / 4) continue;
        for (double dx : {0.0, 0.08, 0.12, 0.18, 0.20, -0.08, -0.12, -0.18, -0.20}) {
          for (double width : {3 * phase_ + 1, 4 * phase_ + 1, 6 * phase_ + 1}) {
            const auto builder = [&](double a, double b) -> std::optional<json> {
              json candidate = best_;
              candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), time - 3 * phase_ + a),
                  time + width + b, [&](double q) { auto p = s_.target(o, q); p[0] += dx; return p; });
              auto extended = peer;
              if (peer.at("endMs").get<double>() < time + 2 * phase_) {
                const double finish = std::min(time + 2.7 * phase_ + b, time + width + b);
                if (finish <= peer.at("endMs").get<double>()) return std::nullopt;
                extended["endMs"] = finish;
                push_knot(extended["path"], finish, s_.target(other, finish));
              }
              candidate["contacts"][ni] = rewrite(extended, std::max(safe_start(extended), time - 3 * phase_ + a),
                  time + width + b, [&](double q) { auto p = s_.target(other, q); p[0] -= dx; return p; });
              return candidate;
            };
            if (admit("T003PairedExclusivePrefix", builder)) return true;
          }
        }
      }
    }

    // Independently route a missing margin witness to an idle or already
    // active opposite index. Its original owner follows remaining actual
    // obligations and avoids the shared grazing box where possible.
    for (double delay : {phase_, 2 * phase_, 3 * phase_, 4 * phase_}) {
      const double lo = o.time + delay, hi = o.end + 2 * phase_;
      std::vector<std::size_t> peers{contacts.size()};
      for (std::size_t ni = 0; ni < contacts.size(); ++ni) {
        if (ni != ci && contacts[ni].at("finger") == opposite &&
            contacts[ni].at("startMs").get<double>() <= hi + 3 * phase_ &&
            contacts[ni].at("endMs").get<double>() >= lo - 3 * phase_) peers.push_back(ni);
      }
      for (auto ni : peers) {
        const auto builder = [&](double a, double b) -> std::optional<json> {
          const double arrival = lo + a, release = hi + b;
          if (arrival >= release - kEps) return std::nullopt;
          if (ni == contacts.size() && !free_interval(contacts, opposite, arrival, release)) return std::nullopt;
          json candidate = best_;
          candidate["contacts"][ci] = rewrite(c, std::max(safe_start(c), o.time - 3 * phase_ + a),
              o.end + 3 * phase_ + b, [&](double q) { return shared_point(c, o, q, 2, owned); });
          if (ni == contacts.size())
            candidate["contacts"].push_back(tracking_contact(contacts, cid + "/t003-offload/" + o.id,
                                                           opposite, o, arrival, release));
          else candidate["contacts"][ni] = rewrite(contacts[ni], std::max(safe_start(contacts[ni]), arrival),
              release, [&](double q) { return s_.target(o, q); });
          return candidate;
        };
        if (admit("T003OppositeIndexContinuousOffload", builder)) return true;
      }
    }
    return false;
  }
};

} // namespace

void run_unified_t003_closure(const judgment::Source &s, const Necessity &nec,
                              json &best, json &history, json &audit) {
  repair_checkpoint();
  Closure(s, nec, best, history, audit).run();
}

} // namespace arcaea::schedule::stage2_util
