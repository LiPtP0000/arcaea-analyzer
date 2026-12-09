
#include "arcaea/demands/extract.hpp"
#include "arcaea/demands/aggregate.hpp"
#include "arcaea/model/predictor.hpp"
#include "arcaea/demands/math.hpp"
#include "arcaea/demands/mechanics.hpp"
#include "arcaea/demands/reading.hpp"
#include "arcaea/demands/rhythm.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/contact_demand.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <set>
#include <string_view>
#include <unordered_map>

namespace arcaea::features {
namespace {
constexpr double eps = 1e-7;
using Interval = std::array<double, 2>;
std::vector<Interval> merge(std::vector<Interval> items) {
  items.erase(std::remove_if(items.begin(), items.end(), [](auto r) { return r[1] <= r[0] + eps; }),
              items.end());
  std::stable_sort(items.begin(), items.end(), [](auto &a, auto &b) { return a[0] < b[0]; });
  std::vector<Interval> result;
  for (auto r : items)
    if (!result.empty() && r[0] <= result.back()[1] + eps)
      result.back()[1] = std::max(result.back()[1], r[1]);
    else
      result.push_back(r);
  return result;
}
double length(const std::vector<Interval> &items) {
  double sum = 0;
  for (auto r : items)
    sum += r[1] - r[0];
  return sum;
}
json hold_requests(const execution::Prepared &chart, const execution::Hold &h) {
  json out=json::array();
  for(const auto &o:chart.judgments->objects)if(o.kind=="hold"&&o.source==h.source)
    for(auto ti:o.ticks) {
      const auto &tick=chart.judgments->ticks[ti];
      for(auto w:chart.judgments->windows(tick))out.push_back({{"id",tick.id},{"start",w[0]},{"end",w[1]}});
    }
  return out;
}
} // namespace
json hold_coverage(const control::Context &ctx, const std::vector<execution::Hold> &holds) {
  json evidence = json::array();
  for (std::size_t index = 0; index < holds.size(); ++index) {
    auto &h = holds[index];
    double centre = .5 * h.lane - .75, lo = centre - .25, hi = centre + .25,
           max_y = (1 + 4.5 * .4) / 8.5;
    std::vector<Interval> intervals;
    for (auto &s : ctx.sessions)
      if (s.verified && s.finger >= 0)
        for (std::size_t i = 1; i < s.path.size(); ++i) {
          auto &a = s.path[i - 1];
          auto &b = s.path[i];
          double dt = b.time - a.time, dx = b.point[0] - a.point[0], p = 0, q = 1;
          if (dt <= 0)
            continue;
          if (std::abs(dx) < eps) {
            if (a.point[0] < lo - eps || a.point[0] > hi + eps)
              continue;
          } else {
            double u = (lo - a.point[0]) / dx, v = (hi - a.point[0]) / dx;
            p = std::max(0., std::min(u, v));
            q = std::min(1., std::max(u, v));
          }
          double dy = b.point[1] - a.point[1];
          if (std::abs(dy) < eps) {
            if (a.point[1] >= max_y - eps)
              continue;
          } else if (dy > 0)
            q = std::min(q, (max_y - a.point[1]) / dy);
          else
            p = std::max(p, (max_y - a.point[1]) / dy);
          if (q < p)
            continue;
          double start = std::max({h.time + 2, s.start, a.time + p * dt}),
                 end = std::min({h.end, s.end, a.time + q * dt});
          if (end > start + eps)
            intervals.push_back({start, end});
        }
    auto covered = merge(intervals);
    std::vector<Interval> occupation;
    double start = h.time;
    for (auto r : covered) {
      if (r[0] > start + eps)
        occupation.push_back({start, r[0]});
      start = std::max(start, r[1]);
    }
    if (start < h.end - eps)
      occupation.push_back({start, h.end});
    auto requests = hold_requests(ctx.chart, h);
    bool any = false;
    if (!requests.is_null())
      for (auto &r : requests) {
        const Interval *found = nullptr;
        for (auto &c : covered)
          if (std::max(c[0], r.at("start").get<double>()) <
              std::min(c[1], r.at("end").get<double>()) - eps) {
            found = &c;
            break;
          }
        r["supported"] = bool(found);
        if (found) {
          r["contactTime"] = std::max((*found)[0], r.at("start").get<double>());
          any = true;
        }
      }
    if (any) {
      occupation = {{h.time, std::min(h.end, h.time + 2)}};
      for (auto &r : requests)
        if (!r.at("supported").get<bool>())
          occupation.push_back({r.at("start"), r.at("end")});
      occupation = merge(occupation);
    }
    json row = {{"index", index},
                {"lane", h.lane},
                {"start", h.time},
                {"end", h.end},
                {"covered", covered},
                {"occupation", occupation},
                {"contactCoveredMs", length(covered)},
                {"sharedMs", h.end - h.time - length(occupation)}};
    if (!requests.is_null())
      row["requests"] = requests;
    evidence.push_back(row);
  }
  return evidence;
}
json summarize_handwork(const json &hw, const json &visual, double start, double end,
                        double active) {
  std::vector<json> events, aim;
  std::vector<double> note_times, note_speeds;
  for (auto &p : visual.at("perNote")) {
    note_times.push_back(p.at("time"));
    note_speeds.push_back(p.at("speed"));
  }
  auto speed_at = [&](double time) {
    auto first = std::lower_bound(note_times.begin(), note_times.end(), time - 250),
         last = std::upper_bound(note_times.begin(), note_times.end(), time + 250);
    if (first == last)
      return reading::speed_at(visual, time);
    double sum = 0;
    for (auto it = first; it != last; ++it)
      sum += note_speeds[it - note_times.begin()];
    return sum / double(last - first);
  };
  for (auto &e : hw.at("events"))
    if (e.at("time").get<double>() >= start && e.at("time").get<double>() <= end)
      events.push_back(e);
  for (const auto &source : hw.at("aim"))
    if (source.at("time").get<double>() >= start && source.at("time").get<double>() <= end) {
      json a = json::object();
      for (const auto *key :
           {"load", "time", "start", "dt", "finger", "distance", "bits", "arc", "hold"})
        a[key] = source.at(key);
      double slow = 1 + .2 * std::max(0., std::log(.75 / std::max(.05, speed_at(a.at("time")))));
      if (slow != 1) {
        a["load"] = a.at("load").get<double>() * slow;
        a["slowFactor"] = slow;
      }
      aim.push_back(std::move(a));
    }
  double sum = 0, peak = 0, width = std::min(4000., end - start), window_sum = 0;
  std::size_t j = 0;
  for (std::size_t i = 0; i < events.size(); ++i) {
    sum += events[i].at("weight").get<double>();
    if (width > 0) {
      while (j < events.size() &&
             events[j].at("time").get<double>() - events[i].at("time").get<double>() < width)
        window_sum += events[j++].at("weight").get<double>();
      peak = std::max(peak, window_sum * 1000 / width);
      window_sum -= events[i].at("weight").get<double>();
    }
  }
  auto sorted = aim;
  sorted.erase(std::remove_if(sorted.begin(), sorted.end(),
                              [](auto &a) { return a.at("dt").template get<double>() <= 0; }),
               sorted.end());
  std::stable_sort(sorted.begin(), sorted.end(), [](auto &a, auto &b) {
    return a.at("load").template get<double>() < b.at("load").template get<double>();
  });
  double time = 0;
  for (auto &a : sorted)
    time += a.at("dt").get<double>();
  double weighted_p95 = 0, used = 0;
  for (auto &a : sorted) {
    used += a.at("dt").get<double>();
    if (used >= .95 * time) {
      weighted_p95 = a.at("load");
      break;
    }
  }
  std::stable_sort(sorted.begin(), sorted.end(), [](auto &a, auto &b) {
    return a.at("load").template get<double>() > b.at("load").template get<double>();
  });
  double need = .1 * time, tail_sum = 0;
  used = 0;
  for (auto &a : sorted) {
    double take = std::min(a.at("dt").get<double>(), need - used);
    if (take <= 0)
      break;
    tail_sum += a.at("load").get<double>() * take;
    used += take;
  }
  double tail = used ? tail_sum / used : 0;
  std::vector<double> loads;
  for (auto &a : aim)
    loads.push_back(a.at("load"));
  int cross = 0, layers = 0;
  for (auto &e : events) {
    if (e.at("crossed").get<bool>())
      ++cross;
    if (e.at("layerSwitch").get<bool>())
      ++layers;
  }
  json aim_peak = {
      {"load", 0}, {"start", start}, {"end", start}, {"count", 0}, {"finger", nullptr}};
  std::vector<int> fingers;
  for (auto &a : aim) {
    int f = a.at("finger");
    if (std::find(fingers.begin(), fingers.end(), f) == fingers.end())
      fingers.push_back(f);
  }
  for (int f : fingers) {
    std::vector<const json *> rows;
    for (auto &a : aim)
      if (a.at("finger") == f && a.at("start").get<double>() >= start &&
          a.at("time").get<double>() <= end && a.at("distance").get<double>() > 1e-8)
        rows.push_back(&a);
    std::stable_sort(rows.begin(), rows.end(), [](auto a, auto b) {
      return a->at("time").template get<double>() < b->at("time").template get<double>();
    });
    for (std::size_t i = 0; i < rows.size(); ++i) {
      double bits = 0;
      for (std::size_t j = i; j < rows.size(); ++j) {
        auto &a = *rows[j];
        double span = a.at("time").get<double>() - rows[i]->at("start").get<double>();
        if (span > 1000)
          break;
        bool blocked = false;
        for (auto &r : hw.at("aimDiagnostics").at("barriers"))
          if (std::max(rows[i]->at("start").get<double>(), r.at("start").get<double>()) <
              std::min(a.at("time").get<double>(), r.at("end").get<double>()))
            blocked = true;
        if (blocked ||
            (j > i && a.at("start").get<double>() < rows[j - 1]->at("time").get<double>() - 1e-7))
          break;
        bits += a.at("bits").get<double>();
        if (j - i + 1 < 4 || span < 500)
          continue;
        double load = bits * 1000 / span;
        if (load > aim_peak.at("load").get<double>())
          aim_peak = {{"load", load},
                      {"start", rows[i]->at("start")},
                      {"end", a.at("time")},
                      {"count", j - i + 1},
                      {"finger", f}};
      }
    }
  }
  auto result = json{{"score", std::sqrt(sum / std::max(1., active) * peak)},
                     {"aimScore", tail},
                     {"aimTail", tail},
                     {"aimP95", weighted_p95},
                     {"aimInstantP95", loads::quantile(loads, .95)},
                     {"aimCount", aim.size()},
                     {"crossActions", cross},
                     {"layerSwitches", layers},
                     {"layerSwitchRate", layers / std::max(1., active)},
                     {"weightedCost", sum},
                     {"meanCost", sum / std::max(1., active)},
                     {"peakCost", peak}};
  result["aimPeak"] = aim_peak;
  for (auto key : {"crossAlternations", "fastCrossActions", "fastCrossAlternations",
                   "measuredSlowCrossActions", "unmeasuredCrossActions", "fastLayoutSwitches",
                   "layoutSwitches", "fastRepeats", "heightSeparatedReversals"})
    result[key] = 0;
  for (auto &e : events) {
    auto increment = [&](const char *k, bool yes) {
      if (yes)
        result[k] = result[k].get<int>() + 1;
    };
    bool crossed = e.at("crossed"), alternating = e.at("alternating"), fast = e.at("fastCross");
    increment("crossAlternations", crossed && alternating);
    increment("fastCrossActions", fast);
    increment("fastCrossAlternations", fast && alternating);
    increment("measuredSlowCrossActions", crossed && !e.at("crossBpm").is_null() && !fast);
    increment("unmeasuredCrossActions", crossed && e.at("crossBpm").is_null());
    increment("fastLayoutSwitches", e.at("fastLayoutSwitch"));
    increment("layoutSwitches", e.at("layoutSwitch"));
    increment("fastRepeats", e.at("fastRepeat"));
    increment("heightSeparatedReversals", e.at("horizontalReversal").get<bool>() && !crossed &&
                                              !e.at("heightGap").is_null() &&
                                              e.at("heightGap").get<double>() > .2);
  }
  result["aimUnresolved"] = 0;
  for (auto &u : hw.at("aimDiagnostics").at("unresolved"))
    if (u.at("time").get<double>() >= start && u.at("time").get<double>() <= end)
      result["aimUnresolved"] = result["aimUnresolved"].get<int>() + 1;
  result["aimArcTransfers"] = 0;
  result["aimHoldTransfers"] = 0;
  for (auto &a : aim) {
    if (a.at("arc").get<bool>())
      result["aimArcTransfers"] = result["aimArcTransfers"].get<int>() + 1;
    if (a.at("hold").get<bool>())
      result["aimHoldTransfers"] = result["aimHoldTransfers"].get<int>() + 1;
  }
  result["crossBpmThreshold"] = 150;
  return result;
}
json extract(execution::Prepared &chart, bool include_diagnostics, const json &plan_input) {
  auto last_tick = std::chrono::steady_clock::now();
  json timings = json::array();
  auto tick = [&](const char *stage) {
    auto now = std::chrono::steady_clock::now();
    timings.push_back(
        {{"stage", stage}, {"seconds", std::chrono::duration<double>(now - last_tick).count()}});
    last_tick = now;
  };
  auto original_holds=chart.holds;
  auto solved=plan_input.value("format","")=="execution-plan/2"?plan_input:schedule::solve(*chart.judgments);
  solved["report"]=schedule::check(*chart.judgments,solved);
  if(solved.at("report").at("status")!="valid")
    throw std::invalid_argument("Execution plan has unresolved source or contact constraints; inspect the execution report");
  solved["fingerPolicy"]=schedule::finger_policy(*chart.judgments,solved,schedule::finger_necessity(*chart.judgments));
  if(!solved.at("fingerPolicy").at("accepted").get<bool>())
    throw std::invalid_argument("Execution plan has no admitted two-index or necessary-extra finger witness; inspect fingerPolicy");
  if(!solved.at("report").at("timelineAudit").at("ambiguities").empty())
    throw std::invalid_argument("Execution plan has unresolved dye-acquisition order; inspect timelineAudit");
  const auto &source=*chart.judgments;
  std::unordered_map<std::string_view,const judgment::Object*> objects;
  objects.reserve(source.objects.size());
  for(const auto &object:source.objects)objects.emplace(object.id,&object);
  for(const auto &c:solved.at("contacts")) {
    chart.start=std::min(chart.start,c.at("startMs").get<double>());
    const auto &sources=c.at("sources");
    const bool sustained=std::any_of(sources.begin(),sources.end(),[&](const auto &id){
      const auto o=objects.find(id.template get_ref<const std::string &>());
      return o!=objects.end()&&(o->second->kind=="arc"||o->second->kind=="hold");
    });
    if(sustained)chart.end=std::max(chart.end,c.at("endMs").get<double>());
  }
  tick("joint-schedule");
  strategies::Chosen chosen;
  chosen.chosen.clicks=chart.clicks;
  const auto &contacts=solved.at("contacts");const auto &hits=solved.at("report").at("judgmentHits");
  std::unordered_map<std::string_view,const json*> contacts_by_id,first_hit_by_source;
  std::unordered_map<std::string_view,std::vector<double>> hit_times;
  contacts_by_id.reserve(contacts.size());
  for(const auto &c:contacts)contacts_by_id.emplace(c.at("id").get_ref<const std::string &>(),&c);
  for(const auto &h:hits){
    first_hit_by_source.emplace(h.at("source").get_ref<const std::string &>(),&h);
    hit_times[h.at("contact").get_ref<const std::string &>()].push_back(h.at("timeMs"));
  }
  auto owner=[](const json &c) {
    int identity=schedule::physical_finger_id(c.at("finger"));
    if(identity<0)throw std::logic_error("Unknown physical finger in the independently checked execution");
    return identity;
  };
  auto point_at=[](const json &c,double time) {
    std::vector<geometry::Knot> path;
    for(const auto &k:c.at("path"))path.push_back({k.at("timeMs"),k.at("point").get<geometry::Point>()});
    return geometry::path_position(path,time);
  };
  std::vector<bool> matched(source.objects.size());
  for(auto &click:chosen.chosen.clicks) {
    std::size_t index=source.objects.size();
    const auto first=std::lower_bound(source.discrete_order.begin(),source.discrete_order.end(),click.time-2e-6,
      [&](auto i,double clock){return source.objects[i].time<clock;});
    for(auto it=first;it!=source.discrete_order.end();++it){
      const auto i=*it;
      const auto &o=source.objects[i];
      if(o.time>click.time+2e-6)break;
      if(matched[i]||std::abs(o.time-click.time)>1e-6||
         std::abs(o.point[0]-click.x)>1e-6||std::abs(o.point[1]-click.y)>1e-6)continue;
      index=std::min(index,i);
    }
    if(index==source.objects.size())throw std::logic_error("Source click is missing from the judgment set");
    matched[index]=true;
    const auto hit=first_hit_by_source.find(source.objects[index].id);
    if(hit==first_hit_by_source.end())throw std::logic_error("Scheduled discrete input has no replayed hit");
    const auto &row=*hit->second;
    const auto &c=*contacts_by_id.at(row.at("contact").get_ref<const std::string &>());
    click.time=row.at("timeMs");auto point=point_at(c,click.time);
    click.x=point[0];click.y=point[1];click.finger=owner(c);click.forced=false;
    execution::Unit u;u.id="tap-"+std::to_string(click.index);u.kind=execution::Kind::tap;
    u.time=u.end=click.time;u.point=u.end_point=point;u.clicks={click.index};
    chosen.chosen.routes.push_back({u,click.finger,"",false});
  }
  std::map<std::string,std::vector<int>> members;
  std::unordered_map<std::size_t,std::vector<int>> chains_by_source;
  for(std::size_t i=0;i<chart.chains.size();++i)for(const auto *arc:chart.chains[i].segments)
    chains_by_source[arc->source].push_back(int(i));
  std::unordered_map<std::size_t,std::size_t> holds_by_source;
  for(std::size_t i=0;i<chart.holds.size();++i)holds_by_source.emplace(chart.holds[i].source,i);
  std::unordered_map<std::string_view,std::size_t> holds_by_contact;
  for(const auto &h:hits) {
    const auto found=objects.find(h.at("source").get_ref<const std::string &>());
    if(found==objects.end())continue;
    const auto &o=*found->second;
    const auto &id=h.at("contact").get_ref<const std::string &>();
    if(o.kind=="arc"){
      const auto chain=chains_by_source.find(o.source);
      if(chain==chains_by_source.end())continue;
      auto &v=members[id];
      for(int i:chain->second)if(std::find(v.begin(),v.end(),i)==v.end())v.push_back(i);
    }else if(o.kind=="hold"){
      const auto hold=holds_by_source.find(o.source);
      if(hold==holds_by_source.end())continue;
      auto [entry,inserted]=holds_by_contact.emplace(id,hold->second);
      if(!inserted)entry->second=std::min(entry->second,hold->second);
    }
  }
  std::vector<int> first_chain_owner(chart.chains.size(), -1);
  std::vector<bool> chain_assigned(chart.chains.size(), false);
  for (const auto &contact : contacts) {
    const auto chains = members.find(contact.at("id").get_ref<const std::string &>());
    if (chains == members.end()) continue;
    const int finger = owner(contact);
    for (const int chain : chains->second) {
      if (chain_assigned[chain]) continue;
      first_chain_owner[chain] = finger;
      chain_assigned[chain] = true;
    }
  }
  for(std::size_t i=0;i<chart.chains.size();++i) {
    auto &chain=chart.chains[i];execution::Unit u;u.id=chain.id;u.kind=execution::Kind::arc;u.time=chain.time;u.end=chain.end;
    u.color=chain.color;u.point=chain.point;u.end_point=chain.end_point;u.chain=i;chosen.chosen.routes.push_back({u,first_chain_owner[i],"",false});
  }
  for(const auto &c:contacts) {
    const auto &id=c.at("id").get_ref<const std::string &>();
    if(members.count(id))continue;
    const auto held=holds_by_contact.find(id);
    if(held==holds_by_contact.end())continue;
    execution::Unit u;u.id="hold-"+std::to_string(held->second);u.kind=execution::Kind::hold;
    u.time=c.at("startMs");u.end=c.at("endMs");u.point=point_at(c,u.time);u.end_point=point_at(c,u.end);
    chosen.chosen.routes.push_back({u,owner(c),"",false});
  }
  chosen.conventional=chosen.chosen;
  auto ctx=std::make_unique<control::Context>(chart,chosen);
  ctx->sessions.clear();json session_rows=json::array();
  for(const auto &c:contacts) {
    auto found=members.find(c.at("id").get<std::string>());if(found==members.end())continue;
    control::PathPlan path;path.id=c.at("id");path.start=c.at("startMs");path.end=c.at("endMs");
    path.finger=owner(c);path.members=found->second;path.follow_centre=true;path.strict_endpoints=true;
    path.entry_window=std::array<double,2>{path.start,path.start};path.verified=true;
    path.method=c.value("method", "recorded-contact");
    for(const auto &k:c.at("path"))path.path.push_back({k.at("timeMs"),k.at("point").get<geometry::Point>()});
    if(const auto times=hit_times.find(path.id);times!=hit_times.end())path.contact_times=times->second;
    path.requests=path.satisfied=path.contact_times.size();path.motion=geometry::path_motion(path.path);
    for(const auto &m:path.motion)path.distance+=m.distance;
    auto row=control::serialize(path);row.update({{"kind","arc"},{"time",path.start},{"end",path.end},{"point",path.path.front().point},
      {"endPoint",path.path.back().point},{"finger",path.finger},{"hand",path.finger%2==0?"L":"R"},{"members",json::array()}});
    for(int i:path.members)row["members"].push_back(chart.chains[i].id);
    session_rows.push_back(row);ctx->sessions.push_back(std::move(path));
  }
  ctx->routing={{"version","joint-schedule"},{"sessions",session_rows},{"plans",json::array()},
                {"shared",json::array()},{"coincident",json::array()},{"reassigned",json::array()}};
  control::analyze_tracking(*ctx);
  auto e=physical::classify(*ctx);e["executionSemantics"]=schedule::version;e["jointPlan"]=solved;
  physical::complete_handoffs(*ctx,e);
  json refinement={{"method","joint-source-schedule"},{"report",solved.at("report")}};
  json hold_evidence={{"version","source-judgments"},{"sharedHolds",0},{"sharedMs",0},{"holds",hold_coverage(*ctx,original_holds)}};
  std::vector<execution::Hold> occupation;
  tick("execution-adapter");
  auto multi = mechanics::multi(*ctx,e);
  auto multi_geometry = mechanics::ContactDemand(*ctx,e).ergonomic_geometry();
  mechanics::apply_multi_regions(*ctx,e,multi);
  auto hw = physical::handwork(*ctx, e);
  tick("handwork");
  auto reading = reading::analyze(chart);
  tick("reading");
  auto rh = rhythm::analyze(chart);
  tick("rhythm");
  std::vector<Interval> active_ranges, excluded;
  for (auto &c : e.at("clicks"))
    if (!c.at("special").get<bool>()) {
      double t = c.at("time");
      active_ranges.push_back({std::max(chart.start, t - 500), std::min(chart.end, t + 500)});
    }
  for (auto &r : e.at("regions"))
    excluded.push_back({r.at("start"), r.at("end")});
  double active = length(merge(active_ranges)) / 1000;
  auto h = summarize_handwork(hw, reading.at("visual"), chart.start, chart.end, active);
  tick("handwork-summary");
  auto coord = physical::coordination(*ctx, e, hw, active);
  tick("coordination");
  auto burst = mechanics::burst(e, hw.at("aim"));
  tick("mechanics");
  if (!occupation.empty())
    chart.holds = occupation;
  auto endurance = physical::endurance(*ctx, e, hw);
  tick("endurance");
  chart.holds = original_holds;
  double units = 0;
  for (auto &requests : ctx->requests)
    for (auto &r : requests)
      if (r.rule == "full-unit" || (r.rule=="source-judgment" && r.arc->end-r.arc->time<2*r.interval))
        units += 1;
      else if (r.head_strict || r.rule == "long-window-reference" || r.rule=="source-judgment")
        units += .05;
  double movement = ctx->tracking.at("movementScore"), raw_turn = ctx->tracking.at("turnScore"),
         effective_turn = 2 * std::log1p(raw_turn / 2),
         volume = 1 + .15 * (1 - std::exp(-units / 100)), support = 1 - std::exp(-units / 100),
         arc_scale = volume * support, arc = (movement + .35 * effective_turn) * arc_scale;
  double coord_reference = h.at("score").get<double>() +
                           .2 * h.at("layerSwitchRate").get<double>() +
                           ctx->tracking.at("coordinationScore").get<double>() +
                           .2 * std::log1p(h.at("crossActions").get<double>());
  json features = {{"burst", burst.at("score")},
                   {"endurance", endurance.at("score")},
                   {"aim", h.at("aimScore")},
                   {"arc", arc},
                   {"rhythm", rh.at("metrical").at("score")},
                   {"coordination", coord.at("score")},
                   {"multi", multi.at("score")},
                   {"multi_geometry",multi_geometry.at("score")},
                   {"reading", reading.at("pressure").at("score")},
                   {"coordinationReference", coord_reference}};
  json components = {{"endurance.tau12", endurance.at("byTau").at("12")},
                     {"endurance.tau30", endurance.at("byTau").at("30")},
                     {"endurance.tau60", endurance.at("byTau").at("60")},
                     {"aim.p95", h.at("aimP95")},
                     {"arc.movement", movement * arc_scale},
                     {"arc.turn", .35 * effective_turn * arc_scale},
                     {"rhythm.pattern", rh.at("metrical").at("patternScore")},
                     {"rhythm.metrical", rh.at("metrical").at("metrical")},
                     {"multi.onsets", multi.at("extraStartPeak").at("nps")},
                     {"multi.holding", multi.at("heldScore")},
                     {"multi.motion", multi.at("motionScore")},
                     {"multi.anchored", multi.at("anchoredScore")}};
  for (auto it = coord.at("contributions").begin(); it != coord.at("contributions").end(); ++it)
    components["coordination." + it.key()] = it.value();
  for (auto it = reading.at("pressure").at("pressures").begin();
       it != reading.at("pressure").at("pressures").end(); ++it)
    components["reading." + it.key()] =
        it.value().get<double>() * reading.at("pressure").at("diversityBonus").get<double>();
  auto local_record = local::measure(*ctx, e, hw, reading, multi, endurance, rh);
  auto risk_record = risk::measure(*ctx, e, hw, reading, multi, endurance, rh);
  features = local_record.at("features");
  features["coordinationReference"] = features.at("coordination");
  if (!include_diagnostics) {
    json result = {
        {"format", "arcaea-native-aff-features/1"},
        {"featureVersion", "demands/2"}, {"judgmentSemantics",judgment::version}, {"executionSemantics",schedule::version}, {"executionPlan",solved}, {"local", local_record}, {"risk",risk_record},
        {"features", std::move(features)},
        {"components", std::move(components)},
        {"coverage", 1 - length(merge(excluded)) / std::max(1., chart.end - chart.start)}};
    tick("compact-record");
    if (std::getenv("ARCAEA_PROFILE"))
      result["_timings"] = timings;
    return result;
  }
  json arc_evidence = {{"score", arc},
                       {"movement", movement},
                       {"rawTurn", raw_turn},
                       {"effectiveTurn", effective_turn},
                       {"volumeMultiplier", volume},
                       {"support", support},
                       {"units", units}};
  json window_counts = {{"fullUnit", 0}, {"strictHeads", 0}, {"approximateLong", 0}};
  json eligible = json::array(), plans = json::array();
  for (std::size_t i = 0; i < ctx->requests.size(); ++i) {
    for (auto &r : ctx->requests[i]) {
      if (r.rule == "full-unit" || (r.rule=="source-judgment" && r.arc->end-r.arc->time<2*r.interval))
        window_counts["fullUnit"] = window_counts["fullUnit"].get<int>() + 1;
      if (r.head_strict)
        window_counts["strictHeads"] = window_counts["strictHeads"].get<int>() + 1;
      if (r.rule == "long-window-reference")
        window_counts["approximateLong"] = window_counts["approximateLong"].get<int>() + 1;
    }
    plans.push_back(control::serialize(ctx->plans[i]));
    if (ctx->eligible[i])
      eligible.push_back(chart.chains[i].id);
  }
  json arc_control = {{"tracking", ctx->tracking},
                      {"score", ctx->tracking.at("controlScore")},
                      {"activeSeconds", ctx->active_seconds},
                      {"windowCounts", window_counts},
                      {"plans", plans},
                      {"routing", ctx->routing},
                      {"motion", ctx->tracking.at("motion")},
                      {"simplification",
                       {{"eligibleChains", eligible},
                        {"evidence", ctx->evidence},
                        {"rejected", ctx->rejected},
                        {"ordinaryChains", chart.chains.size() - eligible.size()}}}};
  arc_control["handoffs"] = {{"count", 0}, {"distance", 0.0}};
  for (auto &m : ctx->tracking.at("motion"))
    if (m.value("kind", std::string()) == "arc-handoff-residual") {
      arc_control["handoffs"]["count"] = arc_control["handoffs"]["count"].get<int>() + 1;
      arc_control["handoffs"]["distance"] =
          arc_control["handoffs"]["distance"].get<double>() + m.at("distance").get<double>();
    }
  json result = {
      {"format", "arcaea-native-aff-features/1"},
      {"featureVersion", "demands/2"}, {"judgmentSemantics",judgment::version}, {"executionSemantics",schedule::version}, {"executionPlan",solved}, {"local", local_record}, {"risk",risk_record},
      {"features", features},
      {"components", components},
      {"coverage", 1 - length(merge(excluded)) / std::max(1., chart.end - chart.start)},
      {"evidence",
       {{"burst", burst},
        {"multi", multi},
        {"multi_geometry",multi_geometry},
        {"arc", arc_evidence},
        {"coordination", coord},
        {"reading", reading.at("pressure")},
        {"endurance", endurance},
        {"execution", refinement},
        {"holdSharing", hold_evidence},
        {"aim", h}}},
      {"diagnostics",
       {{"execution", e},
        {"handwork", hw},
        {"tracking", ctx->tracking},
        {"arcControl", arc_control},
        {"reading", reading},
        {"rhythm", rh}}}};
  tick("record-and-diagnostics");
  if (std::getenv("ARCAEA_PROFILE"))
    result["_timings"] = timings;
  return result;
}
namespace {
// Mirror of an AFF chart about the playfield centre: lane l -> 5 - l,
// x -> 1 - x, and Arc colours 0 <-> 1 (the hand convention). Coordinates are
// snapped to a 1e-9 grid so mirroring twice reproduces AFF text values.
double snap(double v) {
  return std::round(v * 1e9) / 1e9;
}
json mirrored(const json &parsed) {
  json out = parsed;
  for (auto &e : out.at("events")) {
    const auto kind = e.value("kind", std::string());
    if (kind == "tap" || kind == "hold")
      e["lane"] = 5 - e.at("lane").get<int>();
    else if (kind == "arc") {
      e["x0"] = snap(1 - e.at("x0").get<double>());
      e["x1"] = snap(1 - e.at("x1").get<double>());
      const double color = e.at("color");
      if (color == 0 || color == 1)
        e["color"] = 1 - color;
    }
  }
  return out;
}
// 6k charts (widened lanes or lane 0/5 notes) are not claimed mirror-neutral.
bool mirror_neutral(const json &parsed) {
  for (auto &e : parsed.at("events")) {
    if (e.value("noinput", false))
      continue;
    const auto kind = e.value("kind", std::string());
    if (kind == "scenecontrol" && e.value("command", std::string()) == "enwidenlanes")
      return false;
    if ((kind == "tap" || kind == "hold") &&
        (e.at("lane").get<int>() == 0 || e.at("lane").get<int>() == 5))
      return false;
  }
  return true;
}
} // namespace
json measure(const json &parsed, bool include_diagnostics, execution::Prepared *keep,const json &plan_input) {
  if(!plan_input.empty()&&plan_input.value("format","")!="execution-plan/2")throw std::invalid_argument("Expected execution-plan/2");
  if (!include_diagnostics && std::none_of(parsed.at("events").begin(),parsed.at("events").end(),[](const json &e){
    return !e.value("noinput",false) && (e.at("kind")=="tap" || e.at("kind")=="hold" || e.at("kind")=="arc");
  })) {
    if(!plan_input.empty()&&!plan_input.at("contacts").empty())throw std::invalid_argument("Execution plan has no playable source contacts");
    json f=json::object();for(auto &axis:axes)f[axis]=0.;f["coordinationReference"]=0.;
    return {{"format","arcaea-native-aff-features/1"},{"featureVersion","demands/2"},{"judgmentSemantics",judgment::version},{"executionSemantics",schedule::version},{"features",f},
            {"risk",{{"version",risk::facts_version},{"rows",json::array()},{"requiresMultiFinger",false}}},
            {"components",{{"endurance.tau12",0.},{"endurance.tau30",0.},{"endurance.tau60",0.}}},
            {"local",{{"version",local::version},{"stepMs",250},{"rows",json::array()},{"features",f}}},
            {"coverage",1.},{"extractionSemantics","invariant"},{"timeOriginMs",0.},
            {"symmetry",{{"method","mirror-mean"},{"evidenceOrientation","authored"}}}};
  }
  auto chart = execution::prepare(parsed);
  auto relative_plan=plan_input;
  auto record = extract(chart, include_diagnostics,relative_plan);
  const bool symmetric = plan_input.empty()&&mirror_neutral(parsed);
  if (symmetric) {
    auto other_chart = execution::prepare(mirrored(parsed));
    auto other = extract(other_chart, false,json::object());
    for (auto key : {"features", "components"})
      for (auto it = record.at(key).begin(); it != record.at(key).end(); ++it)
        *it = (it->get<double>() + other.at(key).at(it.key()).get<double>()) / 2;
    record["local"]["mirrorRows"] = other.at("local").at("rows");
    record["risk"]["mirrorRows"] = other.at("risk").at("rows");
    record["risk"]["mirrorLedger"] = other.at("risk").at("ledger");
    // Spatial prediction entropy is invariant under a horizontal label mirror.
    record["risk"]["mirrorLedger"]["readingSpatial"] = record.at("risk").at("ledger").at("readingSpatial");
    record["coverage"] =
        (record.at("coverage").get<double>() + other.at("coverage").get<double>()) / 2;
  }
  record["extractionSemantics"] = "invariant";
  record["timeOriginMs"] = chart.time_origin;
  if(!plan_input.empty())record["executionPlanInput"]=plan_input;
  record["symmetry"] = {{"method", symmetric ? "mirror-mean" : "authored-orientation"},
                         {"evidenceOrientation", "authored"}};
  if (keep)
    *keep = std::move(chart);
  return record;
}
json mechanism_evidence(const json &parsed) {
  // Research facts only. Existing measurements and scoring paths are unchanged.
  json branches=json::array(); double origin=0;
  auto append=[&](const json &source) {
    auto chart=execution::prepare(source);auto r=extract(chart,true);origin=chart.time_origin;
    json input=json::array();
    for(auto &s:r.at("evidence").at("endurance").at("series")) {
      std::array<double,2> contacts{};double end=s.at("end");
      for(auto &a:r.at("diagnostics").at("execution").at("contactActions"))
        if(!a.at("hand").is_null() && a.at("time").get<double>()>=end-2000 && a.at("time").get<double>()<end)
          contacts[a.at("hand")=="L"?0:1]+=.5;
      input.push_back({{"time",s.at("time")},{"end",s.at("end")},{"active",s.at("active")},
                      {"contact",contacts},{"ordinaryContact",s.at("actionRate")},
                      {"work",s.at("load")},{"occupied",s.at("occupiedFingers")}});
    }
    json aim=json::array();
    for(auto &a:r.at("diagnostics").at("handwork").at("aim"))
      aim.push_back({{"time",a.at("time")},{"dt",a.at("dt")},{"bits",a.at("bits")}});
    const auto &rhythm=r.at("diagnostics").at("rhythm");
    branches.push_back({{"input",input},{"aim",aim},
       {"notes",r.at("diagnostics").at("reading").at("visual").at("perNote")},
       {"tempo",rhythm.at("pattern").at("tempo")}});
  };
  append(parsed);if(mirror_neutral(parsed))append(mirrored(parsed));
  return {{"format","density-separation-evidence/2"},{"timeOriginMs",origin},
          {"events",parsed.at("events")},{"branches",branches}};
}
json analysis_record(const json &parsed, execution::Prepared &chart) {
  auto scored = measure(parsed, false);
  chart = execution::prepare(parsed, false);
  auto record = extract(chart, true);
  for (auto key : {"features", "components", "coverage", "featureVersion", "extractionSemantics",
                   "timeOriginMs", "symmetry", "local", "risk"})
    record[key] = scored.at(key);
  record["evidenceTimeBase"] = "aff";
  return record;
}
} // namespace arcaea::features
