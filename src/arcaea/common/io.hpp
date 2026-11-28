#pragma once
#include "arcaea/common/types.hpp"
namespace arcaea {
std::string sha256(const std::string &);
std::string read_text(const fs::path &,std::size_t limit=64*1024*1024);
void atomic_write(const fs::path &,const std::string &);
json read_json(const fs::path &);
std::string core_fingerprint(const fs::path &);
}
