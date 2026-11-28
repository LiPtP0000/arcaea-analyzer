#pragma once
#include "arcaea/common/types.hpp"
#include <functional>
#include <mutex>
struct sqlite3;
namespace arcaea {
struct ReviewConflict : std::runtime_error { using std::runtime_error::runtime_error; };
class Store {
  sqlite3 *db_ = nullptr;
  std::recursive_mutex mutex_;
  void exec(const std::string &);

public:
  explicit Store(const fs::path &);
  ~Store();
  Store(const Store &) = delete;
  Store &operator=(const Store &) = delete;
  json query(const std::string &, const json &args = json::array());
  void execute(const std::string &, const json &args = json::array());
  void transaction(const std::function<void()> &);
  json put_chart(const json &);
  json charts(bool include_deleted = false);
  json chart(const std::string &);
  void remove_chart(const std::string &);
  json create_job(const std::string &, const json &);
  json job(const std::string &);
  void update_job(const std::string &, const std::string &, const json &);
  json annotate(const json &);
  json annotations();
  json save_draft(const std::string &, const json &);
  json get_draft(const std::string &);
  void import_review(const json &, const std::string &manifest_sha);
  json review(const std::string &action, const json &args = json::object());
  std::size_t import_library(const fs::path &, const fs::path &);
  void import_state(const fs::path &);
};
} // namespace arcaea
