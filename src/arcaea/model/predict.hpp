#pragma once
#include "arcaea/common/types.hpp"
namespace arcaea {
json score_record(const json &,const json &);
json model_record(const json &,const json &,bool environment=true);
std::string active_model(const fs::path &);
fs::path model_path(const fs::path &,const std::string &);
}
