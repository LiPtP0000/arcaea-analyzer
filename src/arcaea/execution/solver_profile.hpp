#pragma once
#include "arcaea/judgment/source.hpp"
#include <stdexcept>
#include <algorithm>

namespace arcaea::schedule {
// Opt-in physical W calibration. The absent/legacy profile returns the original
// operands directly, preserving legacy floating-point operation order.
inline const json &solver_profile() {
  static const json profile = [] {
    auto p = judgment::definition("execution").value("solverProfile", json{{"name", "b0_legacy"}});
    const auto name = p.at("name").get<std::string>();
    if (name != "b0_legacy" && name != "b1_recalibrated")
      throw std::invalid_argument("Unknown execution solverProfile");
    if (name == "b1_recalibrated") {
      double a = p.at("repeatMultiplier"), b = p.at("movingRepeatMultiplier");
      if (!(a >= 1. && a <= 4. && b >= .6 && b <= 1.))
        throw std::invalid_argument("Physical calibration outside declared scan bounds");
      if (p.contains("fastCurve") &&
          (p.at("fastCurve") != "quad" || !p.contains("tauOff") ||
           !(p.value("tauOn",.09) > 0. && p.at("tauOff").get<double>() > p.value("tauOn",.09) && p.at("tauOff").get<double>() <= .18)))
        throw std::invalid_argument("Invalid quadratic fast-repeat profile");
    }
    return p;
  }();
  return profile;
}
inline double profile_repeat(double raw, double dt) {
  const auto &p = solver_profile();
  if(p.at("name") == "b0_legacy") return raw;
  if(!p.contains("fastCurve")) return raw * p.at("repeatMultiplier").get<double>();
  const double off=p.at("tauOff"),on=p.value("tauOn",.09);
  if(dt>=off) return raw;
  double u=std::max(0.,std::min(1.,(off-dt)/(off-on)));
  double shape=u*u;
  return raw*(1+(p.at("repeatMultiplier").get<double>()-1)*shape);
}
inline double profile_moving_repeat(double raw) {
  const auto &p = solver_profile();
  return p.at("name") == "b0_legacy" ? raw : raw * p.at("movingRepeatMultiplier").get<double>();
}
}
