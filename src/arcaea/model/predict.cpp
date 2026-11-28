#include "arcaea/common/io.hpp"
#include "arcaea/model/predict.hpp"
#include "arcaea/common/types.hpp"
#include "arcaea/demands/aggregate.hpp"
#include "arcaea/model/predictor.hpp"
#include "arcaea/aff/view.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <openssl/evp.h>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace arcaea {
static double finite_nonnegative(const json &x, const std::string &key) {
  if (!x.contains(key) || !x[key].is_number())
    throw std::invalid_argument("Missing measurement: " + key);
  double v = x[key];
  if (!std::isfinite(v) || v < 0)
    throw std::invalid_argument("Invalid measurement: " + key);
  return v;
}
json model_record(const json &record, const json &bundle, bool environment) {
  if((record.contains("judgmentSemantics")||record.value("featureVersion","")=="demands/2")&&
     (bundle.value("judgmentSemantics",std::string())!=record.value("judgmentSemantics",std::string())||
      bundle.value("executionSemantics",std::string())!=record.value("executionSemantics",std::string())))
    throw std::invalid_argument("Model input semantics require recalibration for the selected judgment and execution versions");
  if(bundle.at("predictor").value("method","")=="calibrated-risk") {
    auto out=record;auto measured=risk::score(record,bundle);
    out["features"]=measured.at("features");out["featureVersion"]=bundle.at("featureVersion");
    out["visualContext"]=visual::resolve(record.value("visualContext",json::object()));
    return out;
  }
  if (bundle.contains("featureVersion") && record.contains("featureVersion") &&
      bundle.at("featureVersion") != record.at("featureVersion"))
    throw std::invalid_argument("Feature semantics do not match the selected model; re-extract AFF");
  json out = record;
  if (bundle.contains("endurance")) {
    int tau = bundle.at("endurance").at("tauSeconds");
    if (tau != 12 && tau != 30 && tau != 60)
      throw std::invalid_argument("Unsupported endurance time constant");
    const auto key = "endurance.tau" + std::to_string(tau);
    out["features"]["endurance"] = finite_nonnegative(record.at("components"), key);
  }
  auto context = visual::resolve(record.value("visualContext", json::object()));
  out["visualContext"] = context;
  double multiplier = environment ? visual::factor(context, bundle) : 1.;
  out["features"]["reading"] = finite_nonnegative(record.at("features"), "reading") * multiplier;
  if (out.contains("local"))
    for (auto key : {"rows", "mirrorRows"})
      if (out["local"].contains(key))
        for (auto &r : out["local"][key]) r["loads"][7] = r["loads"][7].get<double>() * multiplier;
  if (out.contains("components"))
    for (auto it = out["components"].begin(); it != out["components"].end(); ++it)
      if (it.key().rfind("reading.", 0) == 0)
        it.value() = finite_nonnegative(record.at("components"), it.key()) * multiplier;
  return out;
}
static json score_values(const json &record, const json &bundle) {
  const auto &predictor = bundle.at("predictor");
  if (predictor.value("method", "") == "calibrated-risk") return risk::score(record,bundle);
  if (predictor.value("method", "") == "local-counterfactual") return local::score(record,bundle);
  if (predictor.value("method", "") != "simple-additive")
    throw std::invalid_argument("Native scorer currently supports only simple-additive");
  const auto &low = predictor.at("lowModel");
  const auto &f = record.at("features");
  auto components = record.value("components", record.value("componentLoads", json::object()));
  const auto &pars = low.at("parameters");
  const auto &def = low.at("definition");
  if (pars.size() != def.size() + 1)
    throw std::invalid_argument("Invalid parameter count");
  json z = json::object(), contributions = json::object(), segments = json::array();
  for (auto &axis : axes)
    contributions[axis] = 0.;
  auto norm = [&](const std::string &k, const json &input) {
    auto ref = finite_nonnegative(low.at("reference"), k);
    if (ref <= 0)
      throw std::invalid_argument("Invalid reference " + k);
    return std::log1p(finite_nonnegative(input, k)) / std::log1p(ref);
  };
  for (auto &axis : axes)
    z[axis] = norm(axis, f);
  for (auto &name : low.at("components")) {
    const auto k = name.get<std::string>();
    z[k] = norm(k, components);
  }
  for (std::size_t i = 0; i < def.size(); ++i) {
    const auto &d = def[i];
    auto axis = axes.at(d.at("axis").get<unsigned>());
    auto k = d.at("feature").get<std::string>();
    double start = d.at("start"), value = std::max(0., z.at(k).get<double>() - start),
           used =
               d.at("end").is_null() ? value : std::min(value, d.at("end").get<double>() - start),
           slope = pars[i + 1];
    if (!std::isfinite(slope) || slope < 0)
      throw std::invalid_argument("Invalid nonnegative slope");
    double c = used * slope;
    contributions[axis] = contributions[axis].get<double>() + c;
    auto segment = d;
    segment["axis"] = axis;
    segment["load"] = z[k];
    segment["used"] = used;
    segment["slope"] = slope;
    segment["contribution"] = c;
    segments.push_back(segment);
  }
  double total = 0;
  for (auto &axis : axes)
    total += contributions[axis].get<double>();
  double intercept = pars[0], raw = intercept + total, estimate = std::max(7., raw),
         scale = raw >= 7 ? 1 : 0;
  if (low.contains("lowerAnchor") && !low["lowerAnchor"].is_null()) {
    auto a = low["lowerAnchor"];
    double release = a.at("release"), input = a.at("input"), output = a.at("output");
    if (!(release > input))
      throw std::invalid_argument("Invalid lower anchor");
    if (raw < release) {
      if (raw <= input) {
        estimate = output;
        scale = 0;
      } else {
        scale = (release - output) / (release - input);
        estimate = output + (raw - input) * scale;
      }
    }
  }
  return {{"format", "arcaea-native-record-score/1"},
          {"modelVersion", bundle.at("modelVersion")},
          {"estimate", estimate},
          {"score", estimate},
          {"displayScore", std::min(10., estimate)},
          {"raw", raw},
          {"intercept", intercept},
          {"contributions", contributions},
          {"scoreOffset", estimate - total},
          {"scaleAdjustment", estimate - raw},
          {"scale", scale},
          {"segments", segments},
          {"z", z}};
}
json score_record(const json &record, const json &bundle) {
  if((record.contains("judgmentSemantics")||record.value("featureVersion","")=="demands/2")&&
     (bundle.value("judgmentSemantics",std::string())!=record.value("judgmentSemantics",std::string())||
      bundle.value("executionSemantics",std::string())!=record.value("executionSemantics",std::string())))
    throw std::invalid_argument("Model input semantics require recalibration for the selected judgment and execution versions");
  if(bundle.at("predictor").value("method","")=="calibrated-risk") {
    auto out=risk::score(record,bundle);
    out["baseEstimate"]=out.at("estimate");out["backgroundAdjustment"]=0;out["readingFactor"]=1;
    out["visualContext"]=visual::resolve(record.value("visualContext",json::object()));
    out["effectiveFeatures"]=out["baseFeatures"]=out.at("features");
    out["environmentEvidence"]="Recognition lead and arrival prediction under the frozen display policy";
    return out;
  }
  auto base_record = model_record(record, bundle, false);
  auto base = score_values(base_record, bundle);
  auto effective = model_record(record, bundle);
  auto out = score_values(effective, bundle);
  out["baseEstimate"] = base.at("estimate");
  out["backgroundAdjustment"] = out.at("estimate").get<double>() - base.at("estimate").get<double>();
  out["visualContext"] = effective.at("visualContext");
  out["readingFactor"] = visual::factor(effective.at("visualContext"), bundle);
  out["effectiveFeatures"] = effective.at("features");
  out["baseFeatures"] = base_record.at("features");
  out["environmentEvidence"] = "Unvalidated configurable reading-environment heuristic; official-label metrics use baseEstimate";
  return out;
}
std::string active_model(const fs::path &root) {
  const auto version = read_json(root / "models/active.json").at("modelVersion").get<std::string>();
  if (version.empty() || version.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-") != std::string::npos)
    throw std::invalid_argument("Invalid model identifier");
  return version;
}
fs::path model_path(const fs::path &root,const std::string &version) {
  if(version.empty()||version.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-")!=std::string::npos)
    throw std::invalid_argument("Invalid model identifier");
  return root/"models"/version/"model.json";
}

} // namespace arcaea
