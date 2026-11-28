#pragma once
#include "arcaea/app/store.hpp"
#include <mutex>
namespace arcaea {
struct ApiError : std::runtime_error {
  int status;
  std::string receipt;
  ApiError(std::string message, int code = 400)
      : std::runtime_error(std::move(message)), status(code) {};
};
class Calibration {
  Store &store_;
  fs::path root_;
  std::recursive_mutex mutex_;
  json read();
  void write(const json &);
  std::pair<std::string, json> published();
  json next_round(json &, const std::string &, const json &);
  json feedback(const json &);

public:
  Calibration(Store &, fs::path);
  json state();
  json questions(const json &round = nullptr);
  json draft(const json &round, const std::string &client);
  json save_draft(const json &);
  json submit(const json &);
  json ask(const json &);
  json create_round();
  json complete(const json &);
};
} // namespace arcaea
