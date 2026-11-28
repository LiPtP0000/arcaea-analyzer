#pragma once
#include "arcaea/common/math.hpp"
#include "json.hpp"
#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace arcaea {
using json = nlohmann::json;
namespace fs = std::filesystem;
inline const std::array<std::string, 8> axes = {"burst",  "endurance",    "aim",   "arc",
                                                "rhythm", "coordination", "multi", "reading"};
} // namespace arcaea
