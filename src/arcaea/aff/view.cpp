
#include "arcaea/aff/view.hpp"
#include <algorithm>
#include <cmath>
#include <set>

namespace arcaea::visual {
json resolve(const json &input) {
  if (!input.is_object())
    throw std::invalid_argument("visualContext must be an object");
  json out = input;
  std::string id = input.value("background", std::string()), inferred = "unknown";
  if (id.size() > 200)
    throw std::invalid_argument("Background identifier is too long");
  std::transform(id.begin(), id.end(), id.begin(), [](unsigned char c) { return std::tolower(c); });
  if (id == "darklephon" || id.find("conflict") != std::string::npos)
    inferred = "dark";
  else if (id == "lephon" || id == "testify" || id == "epilogue" ||
           id.find("light") != std::string::npos)
    inferred = "light";
  std::string side_class = "unknown";
  if (input.contains("side") && !input.at("side").is_null()) {
    if (!input.at("side").is_number_integer())
      throw std::invalid_argument("Game side must be an integer");
    int side = input.at("side");
    if (side == 0 || side == 2 || side == 3)
      side_class = "light";
    else if (side == 1 || side == 4)
      side_class = "dark";
  }
  bool conflict = inferred != "unknown" && side_class != "unknown" && inferred != side_class;
  if (inferred == "unknown")
    inferred = side_class;
  if (conflict)
    inferred = "unknown";
  if (input.contains("readingClass")) {
    const auto value = input.at("readingClass").get<std::string>();
    if (!std::set<std::string>{"light", "dark", "unknown"}.count(value))
      throw std::invalid_argument("readingClass must be light, dark or unknown");
    inferred = value;
  }
  out["readingClass"] = inferred;
  out["source"] = input.value("source", input.contains("readingClass") ? "explicit" :
                                         input.empty() ? "unknown" : "metadata");
  out["conflict"] = conflict;
  return out;
}
json imported(const json &song, const json &difficulty) {
  json out = {{"background", difficulty.value("bg", song.value("bg", std::string()))},
              {"side", difficulty.value("side", song.value("side", json(nullptr)))},
              {"source", difficulty.contains("bg") || difficulty.contains("side")
                             ? "difficulty-metadata" : "song-metadata"}};
  return resolve(out);
}
double factor(const json &context, const json &bundle) {
  auto resolved = resolve(context);
  double light = context.value("lightFactor", bundle.value("readingEnvironment", json::object()).value("lightFactor", 1.10));
  if (!std::isfinite(light) || light < 1 || light > 2)
    throw std::invalid_argument("lightFactor must be finite and between 1 and 2");
  return resolved.at("readingClass") == "light" ? light : 1.;
}
}
