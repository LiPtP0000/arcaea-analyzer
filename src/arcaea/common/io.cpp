#include "arcaea/common/io.hpp"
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
std::string sha256(const std::string &data) {
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned length = 0;
  if (!EVP_Digest(data.data(), data.size(), digest, &length, EVP_sha256(), nullptr))
    throw std::runtime_error("SHA256 failed");
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (unsigned i = 0; i < length; ++i)
    out << std::setw(2) << unsigned(digest[i]);
  return out.str();
}
std::string read_text(const fs::path &path, std::size_t limit) {
  if (!fs::is_regular_file(path))
    throw std::runtime_error("File not found: " + path.string());
  if (fs::file_size(path) > limit)
    throw std::runtime_error("File exceeds bounded read limit: " + path.string());
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::runtime_error("Cannot read " + path.string());
  return {std::istreambuf_iterator<char>(in), {}};
}
void atomic_write(const fs::path &path, const std::string &contents) {
  if (!path.parent_path().empty())
    fs::create_directories(path.parent_path());
  static std::atomic<unsigned long long> sequence{0};
  const auto temp =
      path.string() + "." + std::to_string(getpid()) + "." + std::to_string(++sequence) + ".tmp";
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << contents;
  }
  fs::rename(temp, path);
}
json read_json(const fs::path &p) {
  return json::parse(read_text(p));
}
// Cache namespace is explicit and independent of source or executable bytes.
std::string core_fingerprint(const fs::path &) {
  return "judgment/2;execution/2;demands/2";
}

} // namespace arcaea
