#include "arcaea/model/predict.hpp"
#include "arcaea/model/score.hpp"
#include "arcaea/model/predictor.hpp"
#include <algorithm>
#include <cmath>

namespace arcaea::scoring {
namespace {
const std::array<double, 8> default_demand_references = {
    3.0119268652930717, 45.4611083523596,  10.145572352949571, 4.983680964608325,
    2.8042287110733297, 4.013512942650559, 18.20525683224928,  3.190067505410274};
double reference(const json &bundle, std::size_t i) {
  return bundle.value("demandReferences", json::object()).value(axes[i], default_demand_references[i]);
}
}
double demand_index(const json &features, const json &bundle) {
  double sum = 0, physical_peak = 0;
  for (std::size_t i = 0; i < axes.size(); ++i) {
    auto &k = axes[i];
    double value = k == "coordination"
                       ? features.value("coordinationReference", features.at(k).get<double>())
                       : features.at(k).get<double>(),
           normalized = std::log1p(value) / std::log1p(reference(bundle, i));
    sum += normalized * normalized;
    if (k != "reading" && k != "rhythm")
      physical_peak = std::max(physical_peak, normalized);
  }
  return std::max(100 * std::sqrt(sum / 8), 85 * physical_peak);
}
json sensitivity(const json &record, const json &bundle, double step) {
  if (!std::isfinite(step) || step <= 0 || step > .01)
    throw std::invalid_argument("Invalid sensitivity step");
  if(bundle.at("predictor").value("method","")=="calibrated-risk") {
    auto base=risk::score(record,bundle);const auto &f=base.at("features");
    json slopes=json::object(),shares=nullptr;double sum=0;
    for(std::size_t k=0;k<8;++k) {
      double value=f.at(axes[k]),derivative=0;
      if(value>0) {
        double unit=bundle.at("demandReferences").at(axes[k]);
        derivative=base.at("axisScaleDerivative").at(axes[k]).get<double>()*std::log1p(unit)*(1+value)/value;
      }
      if(derivative< -1e-6)throw std::runtime_error("Non-monotone risk sensitivity");
      slopes[axes[k]]=std::max(0.,derivative);sum+=std::max(0.,derivative);
    }
    if(sum>1e-9){shares=json::object();for(const auto &axis:axes)shares[axis]=slopes.at(axis).get<double>()/sum;}
    return {{"demandIndex",demand_index(f,bundle)},{"estimate",base.at("estimate")},
      {"baseEstimate",base.at("estimate")},{"branch","direct"},{"slopes",slopes},{"shares",shares},
      {"method","analytic-fixed-state-axis-scale/1"}};
  }
  json slopes = json::object();
  auto base = model_record(record, bundle, false);
  auto &f = base.at("features");
  double total = 0;
  for (std::size_t i = 0; i < axes.size(); ++i) {
    auto &k = axes[i];
    double scale = std::log1p(reference(bundle, i)), value = f.at(k), z = std::log1p(value) / scale,
           lo = std::max(0., z - step), hi = z + step;
    auto changed = [&](double next) {
      auto r = base;
      r["features"][k] = next;
      if(r.contains("local"))
        for(auto key:{"rows","mirrorRows"}) if(r["local"].contains(key))
          for(auto &row:r["local"][key]) {
            double ratio=value>0?next/value:1.;
            row["loads"][i]=row["loads"][i].get<double>()*ratio;
            if(k=="endurance")for(auto &pair:row["fatigue"].items())for(auto &v:pair.value())v=v.get<double>()*ratio;
          }
      for (auto it = r["components"].begin(); it != r["components"].end(); ++it)
        if (it.key().rfind(k + ".", 0) == 0)
          it.value() = value > 0 ? it.value().get<double>() * next / value : 0;
      return score_record(r, bundle).at("estimate").get<double>();
    };
    double derivative =
        (changed(std::expm1(hi * scale)) - changed(std::expm1(lo * scale))) / (hi - lo);
    if (derivative < -1e-6)
      throw std::runtime_error("Non-monotone model sensitivity");
    slopes[k] = std::max(0., derivative);
    total += slopes.at(k).get<double>();
  }
  json shares = nullptr;
  if (total > 1e-9) {
    shares = json::object();
    for (auto &k : axes)
      shares[k] = slopes.at(k).get<double>() / total;
  }
  return {{"demandIndex", demand_index(f, bundle)},
          {"estimate", score_record(record, bundle).at("estimate")},
          {"baseEstimate", score_record(record, bundle).at("baseEstimate")},
          {"branch", "direct"},
          {"slopes", slopes},
          {"shares", shares},
          {"method", "normalized-load-component-scaled-difference/3"}};
}
json profile(const json &features, const json &bundle) {
  json scores = json::object(), maximums = json::object(), percentiles = json::object(),
       grades = json::object(), clipped = json::array();
  for (auto &k : axes) {
    auto &values = bundle.at("display").at("distributions").at(k);
    double value = features.at(k), maximum = 0;
    int le = 0, below = 0, equal = 0, positive = 0;
    for (auto &v : values) {
      double n = v;
      maximum = std::max(maximum, n);
      if (n <= value)
        ++le;
      if (n > 0) {
        ++positive;
        if (n < value)
          ++below;
        else if (n == value)
          ++equal;
      }
    }
    const bool local_model=bundle.at("predictor").at("method")=="local-counterfactual";
    if(local_model)maximum=bundle.at("demandReferences").at(k);
    maximums[k] = maximum>0 ? json(maximum) : json(nullptr);
    scores[k] =
        maximum == 0
            ? json(nullptr)
            : json(value <= 0 ? 0 : std::min(10., 10 * std::log1p(value) / std::log1p(maximum)));
    if (value > maximum)
      clipped.push_back(k);
    percentiles[k] =
        values.empty() ? json(nullptr) : json(value <= 0 ? 0 : 100. * le / values.size());
    if (positive == 0)
      grades[k] = {{"grade", nullptr}, {"percentile", nullptr}};
    else {
      double p = value <= 0 ? 0 : 100. * (below + equal / 2.) / positive;
      std::string grade = p >= 95   ? "S"
                          : p >= 80 ? "A"
                          : p >= 60 ? "B"
                          : p >= 40 ? "C"
                          : p >= 20 ? "D"
                                    : "F";
      grades[k] = {{"grade", grade}, {"percentile", p}};
    }
  }
  return {{"method", "reference-log-maximum/2"},
          {"range", json::array({0, 10})},
          {"referenceCount", bundle.at("display").at("sampleCount")},
          {"referenceGeneratedAt", nullptr},
          {"referenceMax", maximums},
          {"scores", scores},
          {"clipped", clipped},
          {"percentiles", percentiles},
          {"grades", grades}};
}
json score(const json &record, const json &bundle) {
  if(bundle.at("predictor").value("method","")=="calibrated-risk") return risk::present(record,bundle);
  auto raw = score_record(record, bundle);
  auto effective = model_record(record, bundle);
  auto &f = effective.at("features");
  auto &low = bundle.at("predictor").at("lowModel");
  auto &e = record.at("evidence");
  auto &d = record.at("diagnostics");
  json components = json::object();
  for (auto &k : low.at("components"))
    components[k.get<std::string>()] = effective.at("components").at(k.get<std::string>());
  double estimate = raw.at("estimate"), demand = demand_index(raw.at("baseFeatures"), bundle);
  json direct = {{"method", bundle.at("predictor").at("method")},
                 {"components", low.at("components")},
                 {"policy", nullptr},
                 {"demandIndex", demand},
                 {"estimate", estimate},
                 {"baseEstimate", raw.at("baseEstimate")},
                 {"raw", raw.at("raw")},
                 {"intercept", raw.at("intercept")},
                 {"contributions", raw.at("contributions")},
                 {"segments", raw.at("segments")},
                 {"z", raw.at("z")},
                 {"lowerAnchor", low.value("lowerAnchor", json(nullptr))},
                 {"scaleAdjustment", raw.at("scaleAdjustment")},
                 {"bonus", 0},
                 {"bonusCoefficient", 0},
                 {"specialization", nullptr}};
  json flags = json::array();
  auto &base = d.at("reading").at("baseRule");
  if (base.at("uncertain").get<bool>())
    flags.push_back({{"code", "base-bpm-uncertain"}, {"detail", "Base BPM inferred from AFF"}});
  auto unresolved = d.at("handwork").at("aimDiagnostics").at("unresolved").size();
  int unknown = e.at("endurance").at("unknownContacts");
  if (unresolved)
    flags.push_back({{"code", "unresolved-transfers"}, {"count", unresolved}});
  if (unknown)
    flags.push_back({{"code", "unknown-contact-owner"}, {"count", unknown}});
  if (!d.at("execution").at("unresolved").empty())
    flags.push_back(
        {{"code", "unresolved-hand-order"}, {"count", d.at("execution").at("unresolved").size()}});
  if (e.at("burst").at("unknownEdges").get<int>())
    flags.push_back(
        {{"code", "burst-movement-uncertain"}, {"count", e.at("burst").at("unknownEdges")}});
  bool extrapolated = false;
  for (int high : {0, 1})
    for (auto &k : axes) {
      double maximum = high
                           ? bundle.at("predictor").at("highModel").at("maxima").at(k).get<double>()
                           : bundle.at("range").at("features").at(k).at("max").get<double>();
      if (f.at(k).get<double>() > maximum * (1 + 1e-9)) {
        extrapolated = true;
        flags.push_back({{"code", "beyond-training-range"},
                         {"axis", high ? "high:" + k : k},
                         {"value", f.at(k)},
                         {"trainingMax", maximum}});
      }
    }
  extrapolated =
      extrapolated || estimate > bundle.at("range").at("score").at("max").get<double>() + 1e-9;
  std::string status = flags.empty() ? "ok" : "review";
  json interval = nullptr;
  const json *band = nullptr;
  if(bundle.contains("interval")&&!bundle.at("interval").is_null()) {
    for (auto &b : bundle.at("interval").at("bands"))
      if (b.at("status") == status) {
        band = &b;
        break;
      }
    if (!band)
      for (auto &b : bundle.at("interval").at("bands"))
        if (b.at("status") == "all") {band=&b;break;}
  }
  if (!extrapolated && raw.at("readingFactor") == 1 && band && band->at("count").get<int>() > 0)
    interval = {{"level", bundle.at("interval").at("level")},
                {"low", estimate + band->at("low").get<double>()},
                {"high", estimate + band->at("high").get<double>()},
                {"method", bundle.at("interval").at("method")}};
  json evidence = e;
  evidence["rhythm"] = d.at("rhythm").at("metrical");
  evidence["endurance"]["selectedTauSeconds"] = bundle.value("endurance", json::object()).value("tauSeconds", 30);
  evidence["endurance"]["score"] = f.at("endurance");
  evidence["aim"] = {{"score", f.at("aim")},
                     {"p95", record.at("components").at("aim.p95")},
                     {"count", e.at("aim").at("aimCount")},
                     {"unresolved", unresolved}};
  json reliability = {{"baseBpm", base},
                      {"unresolvedTransfers", unresolved},
                      {"unknownContacts", unknown},
                      {"unresolvedRegions", d.at("execution").at("unresolved").size()},
                      {"contactOwnership", e.at("endurance").at("ownershipCoverage")},
                      {"flags", flags}};
  json hotspots=raw.value("hotspots",json::array());
  if(record.value("evidenceTimeBase",std::string())=="aff")
    for(auto &spot:hotspots)for(auto key:{"start","end"})spot[key]=spot[key].get<double>()+record.value("timeOriginMs",0.);
  return {{"format", "arcaea-analyzer-score/1"},
          {"modelVersion", bundle.at("modelVersion")},
          {"featureVersion", bundle.at("featureVersion")},
          {"estimate", estimate},
          {"baseEstimate", raw.at("baseEstimate")},
          {"backgroundAdjustment", raw.at("backgroundAdjustment")},
          {"readingFactor", raw.at("readingFactor")},
          {"visualContext", raw.at("visualContext")},
          {"environmentEvidence", raw.at("environmentEvidence")},
          {"interval", interval},
          {"status", status},
          {"flags", flags},
          {"score", estimate},
          {"displayScore", std::min(10., estimate)},
          {"linearEstimate", estimate},
          {"contributions", raw.at("contributions")},
          {"extrapolated", extrapolated},
          {"calculation",
           {{"directLayer", direct}, {"specializationBonus", 0}, {"estimate", estimate}}},
          {"features", f},
          {"componentLoads", components},
          {"highFeatures", f},
          {"highEvidence", evidence},
          {"appliedFeatureVersion", record.at("featureVersion")},
          {"coverage", record.at("coverage")},
          {"reliability", reliability},
          {"hotspots", hotspots},
          {"freshEstimate",raw.value("freshEstimate",raw.at("estimate"))},
          {"fatigueIncrement",raw.value("fatigueIncrement",json(0.))},
          {"estimateIncrement",raw.value("estimateIncrement",json(0.))},
          {"profile", profile(f, bundle)},
          {"sensitivity", sensitivity(record, bundle)}};
}
} // namespace arcaea::scoring
