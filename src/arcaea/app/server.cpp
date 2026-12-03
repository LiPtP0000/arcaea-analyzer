#include "arcaea/aff/parse.hpp"
#include "arcaea/common/io.hpp"
#include "arcaea/model/predict.hpp"
#include "arcaea/execution/control.hpp"
#include "arcaea/model/calibration.hpp"
#include "arcaea/common/types.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/demands/extract.hpp"
#include "arcaea/judgment/geometry.hpp"
#include "arcaea/execution/physical.hpp"
#include "arcaea/app/presentation.hpp"
#include "arcaea/demands/reading.hpp"
#include "arcaea/demands/rhythm.hpp"
#include "arcaea/model/predictor.hpp"
#include "arcaea/model/score.hpp"
#include "arcaea/aff/view.hpp"
#include "arcaea/app/store.hpp"
#include "arcaea/execution/techniques.hpp"
#include "httplib.h"
#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <fstream>
#include <functional>
#include <iostream>
#include <mutex>
#include <set>
#include <sstream>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/statvfs.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
using namespace arcaea;
using clock_type = std::chrono::steady_clock;
static std::atomic<bool> stopping{false};
static void signal_stop(int) {
  stopping = true;
}
static json config;
static fs::path root, state;
static std::string process_start(pid_t pid) {
  try {
    auto text = read_text("/proc/" + std::to_string(pid) + "/stat");
    std::istringstream fields(text.substr(text.rfind(')') + 2));
    std::string token;
    for (int i = 0; i < 20; ++i)
      if (!(fields >> token))
        return "";
    return token;
  } catch (...) {
    return "";
  }
}
static json infer(const json &payload) {
  int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0)
    throw std::runtime_error("Cannot create inference socket");
  struct Guard {
    int fd;
    ~Guard() {
      close(fd);
    }
  } guard{fd};
  timeval timeout{30, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  auto name = (state / "inference.sock").string();
  if (name.size() >= sizeof(address.sun_path))
    throw std::runtime_error("Inference socket path too long");
  std::copy(name.begin(), name.end(), address.sun_path);
  if (connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)))
    throw std::runtime_error("Persistent Python inference process is unavailable");
  auto data = payload.dump();
  if (data.size() > 65536)
    throw std::invalid_argument("Inference request too large");
  std::uint32_t length = htonl(data.size());
  auto send_all = [&](const char *p, std::size_t n) {
    while (n) {
      auto sent = send(fd, p, n, MSG_NOSIGNAL);
      if (sent <= 0)
        throw std::runtime_error("Inference send failed");
      p += sent;
      n -= sent;
    }
  };
  auto receive = [&](char *p, std::size_t n) {
    while (n) {
      auto got = recv(fd, p, n, 0);
      if (got <= 0)
        throw std::runtime_error("Inference response truncated or timed out");
      p += got;
      n -= got;
    }
  };
  send_all(reinterpret_cast<char *>(&length), 4);
  send_all(data.data(), data.size());
  receive(reinterpret_cast<char *>(&length), 4);
  auto size = ntohl(length);
  if (!size || size > 1024 * 1024)
    throw std::runtime_error("Invalid inference response size");
  std::string response(size, '\0');
  receive(response.data(), size);
  return json::parse(response);
}
static std::string option(int argc, char **argv, const std::string &name,
                          const std::string &fallback = "") {
  for (int i = 1; i + 1 < argc; ++i)
    if (argv[i] == name)
      return argv[i + 1];
  return fallback;
}
static json input_json(const std::string &path) {
  if (!path.empty())
    return read_json(path);
  std::string text, line;
  while (std::getline(std::cin, line)) {
    text += line + '\n';
    if (text.size() > 64 * 1024 * 1024)
      throw std::invalid_argument("Input exceeds 64 MiB");
  }
  return json::parse(text);
}
static void resources_ready() {
  std::ifstream in("/proc/meminfo");
  std::string key, unit;
  long long value, available = 0, total = 0, swap_total = 0, swap_free = 0;
  while (in >> key >> value >> unit) {
    if (key == "MemAvailable:")
      available = value * 1024;
    if (key == "MemTotal:")
      total = value * 1024;
    if (key == "SwapTotal:")
      swap_total = value * 1024;
    if (key == "SwapFree:")
      swap_free = value * 1024;
  }
  fs::path group = "/sys/fs/cgroup";
  std::ifstream cg("/proc/self/cgroup");
  std::string line;
  while (std::getline(cg, line))
    if (line.rfind("0::", 0) == 0)
      group /= line.substr(4);
  while (true) {
    auto lim = group / "memory.max", cur = group / "memory.current";
    if (fs::exists(lim) && fs::exists(cur)) {
      auto v = read_text(lim);
      if (v.find("max") == std::string::npos) {
        long long cap = std::stoll(v), used = std::stoll(read_text(cur));
        total = std::min(total, cap);
        available = std::min(available, cap - used);
      }
    }
    if (group == "/sys/fs/cgroup" || group == group.parent_path() ||
        group.string().size() < std::string("/sys/fs/cgroup").size())
      break;
    group = group.parent_path();
  }
  if (available < std::max(2LL * 1024 * 1024 * 1024, total * 15 / 100) ||
      (swap_total && swap_total - swap_free >= swap_total * 9 / 10))
    throw std::runtime_error("Resource guard: insufficient memory or swap pressure");
  struct statvfs disk {};
  if (statvfs(state.c_str(), &disk) ||
      static_cast<unsigned long long>(disk.f_bavail) * disk.f_frsize < 512ULL * 1024 * 1024 ||
      disk.f_favail < 1000)
    throw std::runtime_error("Resource guard: insufficient disk/inodes");
}
static fs::path artifact_path(const std::string &key) {
  if (key.size() != 64 || key.find_first_not_of("0123456789abcdef") != std::string::npos)
    throw std::invalid_argument("Invalid artifact key");
  return state / "artifacts" / key.substr(0, 2) / (key + ".json");
}
static json extract_one(Store &store, const json &chart) {
  auto text = read_text(chart.at("path").get<std::string>(), config.at("maxUploadBytes"));
  auto input_sha = sha256(text), dependency = core_fingerprint(root),
       key = sha256(input_sha + dependency + "native-event-measurements/2:100");
  auto path = artifact_path(key);
  auto hit = store.query("SELECT * FROM artifacts WHERE key=?", {key});
  if (!hit.empty() && fs::is_regular_file(path))
    return {{"id", chart.at("id")},
            {"key", key},
            {"path", path.string()},
            {"sha", input_sha},
            {"cached", true}};
  auto measured = measure_events(parse_aff(text));
  measured["affSha256"] = input_sha;
  measured["coreHash"] = dependency;
  atomic_write(path, measured.dump());
  store.execute("INSERT OR REPLACE INTO artifacts VALUES(?,?,?,?,?,strftime('%s','now'))",
                {key, "event-measurements", input_sha, dependency, path.string()});
  return {{"id", chart.at("id")},
          {"key", key},
          {"path", path.string()},
          {"sha", input_sha},
          {"cached", false}};
}
static json recompute_library(Store &store, const json &bundle, bool fresh,
                              const std::function<bool(std::size_t, std::size_t)> &progress = {}) {
  auto charts = store.charts();
  json rows = json::array(), failures = json::array();
  std::size_t hits = 0;
  const auto dependency = core_fingerprint(root);
  auto started = clock_type::now();
  for (std::size_t i = 0; i < charts.size(); ++i) {
    if (progress && !progress(i, charts.size()))
      return {{"status", "canceled"}, {"done", i}, {"total", charts.size()}};
    resources_ready();
    auto &chart = charts[i];
    try {
      auto text =
          read_text(chart.at("path").template get<std::string>(), config.at("maxUploadBytes"));
      auto input_sha = sha256(text), key = sha256(input_sha + dependency + bundle.at("featureVersion").get<std::string>() + "physical-features");
      auto path = artifact_path(key);
      json record;
      auto found = store.query("SELECT path FROM artifacts WHERE key=?", {key});
      bool cached=!fresh&&!found.empty()&&fs::is_regular_file(path);
      if(cached) {
        record = read_json(path);
        if(bundle.at("predictor").value("method","")=="calibrated-risk"&&!risk::has_measurements(record,bundle))cached=false;
      }
      if(cached)++hits;
      else {
        record = features::measure(parse_aff(text), false);
        record["affSha256"] = input_sha;
        record["coreHash"] = dependency;
        atomic_write(path, record.dump());
        store.execute("INSERT OR REPLACE INTO artifacts VALUES(?,?,?,?,?,strftime('%s','now'))",
                      {key, "physical-features", input_sha, dependency, path.string()});
      }
      record["visualContext"] = chart.value("visualContext", json::object());
      auto scored = score_record(record, bundle);
      scored["id"] = chart.at("id");
      scored["features"] = scored.value("effectiveFeatures",record.at("features"));
      scored["components"] = record.at("components");
      scored["affSha256"] = input_sha;
      rows.push_back(std::move(scored));
    } catch (const std::exception &e) {
      failures.push_back({{"id", chart.at("id")}, {"error", e.what()}});
    }
  }
  return {{"format", "arcaea-native-library-scores/1"},
          {"status", failures.empty() ? "completed" : "partial"},
          {"charts", charts.size()},
          {"cacheHits", hits},
          {"coreHash", dependency},
          {"modelVersion", bundle.at("modelVersion")},
          {"seconds", std::chrono::duration<double>(clock_type::now() - started).count()},
          {"failures", failures},
          {"rows", rows}};
}
static json run_python(Store &store, const std::string &id, const std::string &command,
                       const json &request) {
  const std::string python = std::getenv("ANALYZER_PYTHON")
                                 ? std::getenv("ANALYZER_PYTHON")
                                 : config.at("python").get<std::string>();
  if (!fs::is_regular_file(python))
    throw std::runtime_error("Configured minerU interpreter is missing");
  auto dir = state / "jobs" / id;
  fs::create_directories(dir);
  auto manifest = dir / "request.json";
  atomic_write(manifest, request.dump());
  int fds[2];
  if (pipe(fds))
    throw std::runtime_error("Cannot create worker pipe");
  pid_t pid = fork();
  if (pid < 0) {
    close(fds[0]);
    close(fds[1]);
    throw std::runtime_error("Cannot fork Python worker");
  }
  if (pid == 0) {
    setpgid(0, 0);
    close(fds[0]);
    dup2(fds[1], STDOUT_FILENO);
    dup2(fds[1], STDERR_FILENO);
    close(fds[1]);
    unsetenv("PYTHONPATH");
    unsetenv("LD_LIBRARY_PATH");
    setenv("PYTHONNOUSERSITE", "1", 1);
    setenv("PYTHONDONTWRITEBYTECODE", "1", 1);
    setenv("OMP_NUM_THREADS", "1", 1);
    setenv("OPENBLAS_NUM_THREADS", "1", 1);
    setenv("MKL_NUM_THREADS", "1", 1);
    struct rlimit size {
      64 * 1024 * 1024, 64 * 1024 * 1024
    };
    setrlimit(RLIMIT_FSIZE, &size);
    if (chdir(root.c_str()))
      _exit(126);
    auto script = (root / "src/arcaea/app/training.py").string(), req = manifest.string(), output = dir.string();
    execl(python.c_str(), python.c_str(), "-s", "-B", script.c_str(), command.c_str(), "--request",
          req.c_str(), "--output", output.c_str(), nullptr);
    _exit(127);
  }
  close(fds[1]);
  setpgid(pid, pid);
  fcntl(fds[0], F_SETFL, O_NONBLOCK);
  store.update_job(
      id, "running",
      {{"pid", pid}, {"pgid", pid}, {"processStart", process_start(pid)}, {"command", command}});
  std::string log;
  auto start = clock_type::now();
  int status = 0;
  bool canceled = false, timed_out = false;
  char chunk[4096];
  while (true) {
    ssize_t n;
    while ((n = read(fds[0], chunk, sizeof(chunk))) > 0) {
      if (log.size() + unsigned(n) > 262144) {
        log.erase(0, std::min(log.size(), std::size_t(n)));
      }
      log.append(chunk, n);
    }
    auto got = waitpid(pid, &status, WNOHANG);
    if (got == pid)
      break;
    canceled = stopping || store.job(id).at("cancel_requested").get<int>() != 0;
    timed_out =
        config.value("jobTimeoutSeconds",0)>0 &&
        clock_type::now() - start > std::chrono::seconds(config.at("jobTimeoutSeconds").get<int>());
    if (canceled || timed_out) {
      kill(-pid, SIGTERM);
      for (int i = 0; i < 20 && waitpid(pid, &status, WNOHANG) == 0; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      kill(-pid, SIGKILL);
      while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {
      }
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  // A child may have spawned descendants; no task group survives completion.
  kill(-pid, SIGTERM);
  while (true) {
    auto n = read(fds[0], chunk, sizeof(chunk));
    if (n <= 0)
      break;
    if (log.size() < 262144)
      log.append(chunk, std::min<std::size_t>(n, 262144 - log.size()));
  }
  close(fds[0]);
  atomic_write(dir / "worker.log", log);
  if (canceled)
    throw std::runtime_error("Job canceled");
  if (timed_out)
    throw std::runtime_error("Python job timed out");
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
    throw std::runtime_error("Python worker failed; see " + (dir / "worker.log").string());
  return read_json(dir / "result.json");
}
static void job_loop(Store &store) {
  while (!stopping) {
    auto next = store.query("SELECT id FROM jobs WHERE status='queued' ORDER BY created LIMIT 1");
    if (next.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(150));
      continue;
    }
    auto id = next[0]["id"].get<std::string>();
    json progress;
    try {
      auto job = store.job(id);
      if (job["cancel_requested"].get<int>()) {
        store.update_job(id, "canceled", {});
        continue;
      }
      resources_ready();
      store.update_job(id, "running", {});
      auto kind = job["kind"].get<std::string>();
      auto request = job["request"];
      if (kind == "recompute") {
        auto bundle = read_json(arcaea::model_path(root, active_model(root)));
        auto report = recompute_library(
            store, bundle, request.value("fresh", false), [&](std::size_t done, std::size_t total) {
              store.update_job(id, "running", {{"done", done}, {"total", total}});
              return !stopping && !store.job(id).at("cancel_requested").template get<int>();
            });
        auto path = state / "jobs" / id / "library-scores.json";
        atomic_write(path, report.dump());
        auto summary = report;
        summary.erase("rows");
        summary["output"] = path.string();
        store.update_job(id, report.at("status"), summary);
      } else if (kind == "extract") {
        auto charts = store.charts();
        json artifacts = json::array(), failures = json::array();
        bool canceled = false;
        for (std::size_t i = 0; i < charts.size(); ++i) {
          if (stopping || store.job(id)["cancel_requested"].get<int>()) {
            canceled = true;
            break;
          }
          resources_ready();
          try {
            artifacts.push_back(extract_one(store, charts[i]));
          } catch (const std::exception &e) {
            failures.push_back({{"id", charts[i]["id"]}, {"error", e.what()}});
          }
          progress = {{"done", i + 1}, {"total", charts.size()}, {"failures", failures.size()}};
          store.update_job(id, "running", progress);
        }
        progress["artifacts"] = artifacts;
        progress["errors"] = failures;
        store.update_job(id,
                         canceled           ? "canceled"
                         : failures.empty() ? "completed"
                                            : "partial",
                         progress);
      } else {
        request["root"] = root.string();
        request["state"] = state.string();
        request["coreHash"] = core_fingerprint(root);
        request["charts"] = store.charts();
        request["annotations"] = store.annotations();
        request["tasks"] = store.query("SELECT * FROM annotation_tasks ORDER BY id");
        auto result = run_python(store, id, kind, request);
        if (kind == "pilot")
          for (auto &task : result.at("tasks"))
            store.execute(
                "INSERT OR IGNORE INTO annotation_tasks VALUES(?,?,?,?,strftime('%s','now'))",
                {task.at("id"), task.at("axis"), task.at("definitionVersion"), task.dump()});
        if (kind == "train" && result.contains("manifest")) {
          auto path = fs::canonical(result.at("manifest").get<std::string>());
          auto rel = path.lexically_relative(state / "jobs" / id);
          if (rel.empty() || *rel.begin() == "..")
            throw std::runtime_error("Candidate manifest escaped job directory");
          auto contents = read_text(path), digest = sha256(contents),
               version = "candidate-" + digest.substr(0, 16);
          store.execute("INSERT OR IGNORE INTO models VALUES(?,?,?,?,?)",
                        {version, digest, path.string(), "candidate", contents});
          result["modelVersion"] = version;
        }
        store.update_job(id, "completed", result);
      }
    } catch (const std::exception &e) {
      bool canceled = stopping;
      try {
        canceled = canceled || store.job(id)["cancel_requested"].get<int>();
      } catch (...) {
      }
      progress["error"] = e.what();
      store.update_job(id, canceled ? "canceled" : "failed", progress);
    }
  }
}
static bool local_mutation(const httplib::Request &req, httplib::Response &res) {
  auto origin = req.get_header_value("Origin");
  auto host = req.get_header_value("Host");
  if (!origin.empty() && origin != "http://" + host && origin != "https://" + host) {
    res.status = 403;
    res.set_content("{\"error\":\"Cross-origin mutation rejected\"}", "application/json");
    return false;
  }
  auto type = req.get_header_value("Content-Type");
  if (type.rfind("application/json", 0) != 0) {
    res.status = 415;
    res.set_content("{\"error\":\"application/json required\"}", "application/json");
    return false;
  }
  return true;
}
static void respond(httplib::Response &res, const json &value, int status = 200) {
  res.status = status;
  res.set_header("Cache-Control", "no-store");
  res.set_content(value.dump(), "application/json; charset=utf-8");
}
static int serve(Store &store, int port) {
  Calibration calibration(store, root);
  struct AnalysisCache {
    std::string id, version;
    execution::Prepared chart;
    json record;
  };
  std::mutex analysis_mutex;
  std::vector<std::unique_ptr<AnalysisCache>> analysis_cache;
  auto find_analysis = [&](const std::string &id) -> AnalysisCache & {
    for (auto &entry : analysis_cache)
      if (entry->id == id)
        return *entry;
    throw std::out_of_range("Analysis expired; reload the chart");
  };
  auto model_bundle = [&](const std::string &version) {
    if (version != active_model(root))
      throw std::invalid_argument("Model " + version + " is not active");
    return read_json(arcaea::model_path(root, version));
  };
  httplib::Server server;
  server.new_task_queue = [] { return new httplib::ThreadPool(2); };
  // With bounded workers, idle browser keep-alive sockets must not occupy
  // both handlers while other asset/API connections wait in the queue.
  server.set_keep_alive_max_count(1);
  server.set_payload_max_length(config.at("maxUploadBytes").get<std::size_t>() + 65536);
  server.set_read_timeout(30, 0);
  server.set_write_timeout(30, 0);
  server.set_pre_routing_handler([port](const httplib::Request &req, httplib::Response &res) {
    const auto host = req.get_header_value("Host");
    const auto suffix = ":" + std::to_string(port);
    if (host != "localhost" + suffix && host != "127.0.0.1" + suffix && host != "[::1]" + suffix) {
      respond(res, {{"error", "Local Host header required"}}, 403);
      return httplib::Server::HandlerResponse::Handled;
    }
    return httplib::Server::HandlerResponse::Unhandled;
  });
  server.set_exception_handler(
      [](const httplib::Request &, httplib::Response &res, std::exception_ptr ep) {
        try {
          std::rethrow_exception(ep);
        } catch (const ApiError &e) {
          json body = {{"error", e.what()}};
          if (!e.receipt.empty())
            body["receiptId"] = e.receipt;
          respond(res, body, e.status);
        } catch (const ReviewConflict &e) {
          respond(res, {{"error", e.what()}}, 409);
        } catch (const std::out_of_range &e) {
          respond(res, {{"error", e.what()}}, 404);
        } catch (const std::invalid_argument &e) {
          respond(res, {{"error", e.what()}}, 400);
        } catch (const json::exception &e) {
          respond(res, {{"error", e.what()}}, 400);
        } catch (const std::exception &e) {
          respond(res, {{"error", e.what()}}, 500);
        }
      });
  server.Get("/api/v1/health", [&](auto &, auto &res) {
    respond(res, {{"status", "ok"},
                  {"backend", "cpp17"},
                  {"modelVersion", active_model(root)},
                  {"schema", 1},
                  {"python", config.at("python")}});
  });
  server.Get("/api/calibration", [&](auto &, auto &res) { respond(res, calibration.state()); });
  server.Get("/api/calibration/questions", [&](auto &req, auto &res) {
    json round = nullptr;
    if (req.has_param("round"))
      round = std::stoi(req.get_param_value("round"));
    respond(res, calibration.questions(round));
  });
  server.Get("/api/calibration/drafts", [&](auto &req, auto &res) {
    respond(res, calibration.draft(std::stoi(req.get_param_value("round")),
                                   req.get_param_value("clientId")));
  });
  for (const std::string action : {"feedback", "drafts", "questions", "rounds", "complete"})
    server.Post("/api/calibration/" + action, [&, action](auto &req, auto &res) {
      if (!local_mutation(req, res))
        return;
      if (req.body.size() > 262144)
        throw ApiError("请求体超限", 413);
      auto body = json::parse(req.body);
      respond(res, action == "feedback"    ? calibration.submit(body)
                   : action == "drafts"    ? calibration.save_draft(body)
                   : action == "questions" ? calibration.ask(body)
                   : action == "rounds"    ? calibration.create_round()
                                           : calibration.complete(body));
    });
  server.Get("/api/v1/charts",
             [&](auto &, auto &res) { respond(res, {{"charts", store.charts()}}); });
  server.Post("/api/v1/charts", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto item = json::parse(req.body);
    if (item.contains("aff")) {
      auto text = item.at("aff").template get<std::string>();
      parse_aff(text);
      auto digest = sha256(text);
      auto path = state / "uploads" / (digest + ".aff");
      atomic_write(path, text);
      item.erase("aff");
      item["path"] = path.string();
      item["id"] = item.value("id", "upload:" + digest.substr(0, 16));
    }
    respond(res, store.put_chart(item), 201);
  });
  server.Put(R"(/api/v1/charts/(.+))", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto old = store.chart(req.matches[1]);
    auto data = old["metadata"];
    data.merge_patch(json::parse(req.body));
    data["id"] = old["id"];
    respond(res, store.put_chart(data));
  });
  server.Delete(R"(/api/v1/charts/(.+))", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    store.remove_chart(req.matches[1]);
    respond(res, {{"removed", true}});
  });
  server.Post("/api/v1/import", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    store.import_state(root);
    auto count = store.import_library(root / config.at("corpus").template get<std::string>(),
                                      root / config.at("catalog").template get<std::string>());
    respond(res, {{"charts", count}});
  });
  server.Post("/api/v1/measurements", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto body = json::parse(req.body);
    std::string text;
    if (body.contains("chartId"))
      text = read_text(store.chart(body.at("chartId"))["path"].template get<std::string>());
    else
      text = body.at("aff");
    auto parsed = parse_aff(text), measured = measure_events(parsed);
    respond(res, {{"format", "arcaea-native-analysis/1"},
                  {"parsed", parsed},
                  {"measurements", measured},
                  {"score", nullptr}});
  });
  server.Post("/api/v1/analyses", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto body = json::parse(req.body);
    std::string text = body.at("aff");
    auto version =
        body.contains("modelVersion") && !body.at("modelVersion").is_null()
            ? body.at("modelVersion").template get<std::string>()
            : read_json(root / "models/active.json").at("modelVersion").template get<std::string>();
    auto bundle = model_bundle(version);
    auto context = visual::resolve(body.value("visualContext", json::object()));
    auto id = sha256(text + version + context.dump());
    std::lock_guard<std::mutex> lock(analysis_mutex);
    AnalysisCache *found = nullptr;
    for (auto &entry : analysis_cache)
      if (entry->id == id)
        found = entry.get();
    if(found) {
      auto position=std::find_if(analysis_cache.begin(),analysis_cache.end(),[&](const auto &entry){return entry.get()==found;});
      auto recent=std::move(*position);analysis_cache.erase(position);analysis_cache.push_back(std::move(recent));
    }
    if (!found) {
      resources_ready();
      auto entry = std::make_unique<AnalysisCache>();
      entry->id = id;
      entry->version = version;
      entry->record = features::analysis_record(parse_aff(text), entry->chart);
      entry->record["visualContext"] = context;
      if (analysis_cache.size() >= 2)
        analysis_cache.erase(analysis_cache.begin());
      found = entry.get();
      analysis_cache.push_back(std::move(entry));
    }
    auto result = presentation::analyze(found->chart, found->record, bundle,
                                        body.value("options", json::object()));
    result["analysisId"] = id;
    result["backend"] = "cpp17";
    result["releaseStatus"] = !bundle.value("research", json::object()).value("publicationEligible", true) ? "candidate" : "active";
    respond(res, result);
  });
  server.Post("/api/v1/summaries", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto body = json::parse(req.body);
    std::lock_guard<std::mutex> lock(analysis_mutex);
    auto &entry = find_analysis(body.at("analysisId"));
    auto result =
        presentation::analyze(entry.chart, entry.record, model_bundle(entry.version),
                              body.value("options", json::object()));
    respond(res, {{"summary", presentation::summarize(result.at("result"), body.at("start"),
                                                      body.at("end"))}});
  });
  server.Post("/api/v1/scenes", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto body = json::parse(req.body);
    std::lock_guard<std::mutex> lock(analysis_mutex);
    auto &entry = find_analysis(body.at("analysisId"));
    auto base = entry.record.at("diagnostics")
                    .at("reading")
                    .at("visual")
                    .at("baseBpm")
                    .template get<double>();
    double now=body.at("time"),begin=-std::numeric_limits<double>::infinity(),end=std::numeric_limits<double>::infinity();
    bool bounded=body.contains("start")||body.contains("end");
    if(bounded) {
      if(!body.contains("start")||!body.contains("end"))throw std::invalid_argument("Provide both segment bounds");
      begin=body.at("start");end=body.at("end");
      if(!std::isfinite(begin)||!std::isfinite(end)||end<=begin||end-begin>30000||!std::isfinite(now)||now<begin||now>end)
        throw std::invalid_argument("Invalid comparison segment or time");
    }
    json result={{"items",reading::scene(entry.chart,base,now,begin,end,body.value("quarterLines",false))}};
    if(bounded)result["range"]={{"start",begin},{"end",end}};
    respond(res,result);
  });
  server.Post("/api/v1/score-record", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto body = json::parse(req.body);
    auto version = body.value(
        "modelVersion",
        read_json(root / "models/active.json").at("modelVersion").template get<std::string>());
    auto rows = store.query("SELECT path FROM models WHERE version=?", {version});
    if (rows.empty())
      throw std::out_of_range("Model not imported");
    respond(res, score_record(body.at("record"),
                              read_json(rows[0]["path"].template get<std::string>())));
  });
  server.Post("/api/v1/inference", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto body = json::parse(req.body);
    auto model = store.query("SELECT path FROM models WHERE version=? AND status='candidate'",
                             {body.at("modelVersion")});
    if (model.empty())
      throw std::out_of_range("Candidate not found");
    auto keys = body.at("keys");
    if (!keys.is_array() || keys.empty() || keys.size() > 8)
      throw std::invalid_argument("Expected 1..8 artifact keys");
    json paths = json::array();
    for (auto &key : keys) {
      auto path = artifact_path(key.template get<std::string>());
      if (!fs::exists(path))
        throw std::out_of_range("Artifact not found");
      paths.push_back(path.string());
    }
    respond(res, infer({{"manifest", model[0]["path"]}, {"artifacts", paths}}));
  });
  server.Get("/api/v1/jobs", [&](auto &, auto &res) {
    respond(res, {{"jobs", store.query("SELECT id,kind,status,progress,created,updated FROM jobs "
                                       "ORDER BY created DESC LIMIT 100")}});
  });
  server.Get(R"(/api/v1/jobs/([a-f0-9]+))",
             [&](auto &req, auto &res) { respond(res, store.job(req.matches[1])); });
  server.Post("/api/v1/jobs", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    auto body = json::parse(req.body);
    const std::set<std::string> allowed = {"extract", "recompute", "environment", "pilot",
                                           "train",   "compare",   "export"};
    auto kind = body.at("kind").template get<std::string>();
    if (!allowed.count(kind))
      throw std::invalid_argument("Unsupported job kind");
    respond(res, store.create_job(kind, body.value("request", json::object())), 202);
  });
  server.Post(R"(/api/v1/jobs/([a-f0-9]+)/cancel)", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    store.job(req.matches[1]);
    store.execute("UPDATE jobs SET cancel_requested=1 WHERE id=?", {req.matches[1].str()});
    respond(res, {{"requested", true}});
  });

  // Independent task rendering: no score, official label, model hand assignment,
  // or private sampling identity is returned by these routes.
  auto study_task = [&](const std::string &id) {
    auto rows=store.query("SELECT t.*,s.opened,s.frozen,s.sealed FROM aspect_tasks t JOIN aspect_studies s ON s.id=t.study_id WHERE t.id=?",{id});
    if(rows.empty())throw std::out_of_range("Unknown aspect task");
    auto t=rows[0];
    auto current=store.query("SELECT id FROM aspect_studies ORDER BY rowid DESC LIMIT 1");
    if(current.empty()||current[0].at("id")!=t.at("study_id"))throw ReviewConflict("Question set updated; reload the page");
    if(t.at("position").get<int>()>=t.at("opened").get<int>())throw ReviewConflict("Task is locked until its study phase opens");
    return t;
  };
  server.Get("/api/v1/aspect-study",[&](auto &,auto &res){
    auto studies=store.query("SELECT id,opened,frozen,sealed FROM aspect_studies ORDER BY rowid DESC LIMIT 1");
    if(studies.empty()){respond(res,{{"tasks",json::array()},{"answers",json::array()},{"opened",0}});return;}
    auto study=studies[0];json tasks=json::array(),answers=json::array();
    for(auto &t:store.query("SELECT payload FROM aspect_tasks WHERE study_id=? AND position<? ORDER BY position",{study.at("id"),study.at("opened")})) {
      auto p=json::parse(t.at("payload").template get<std::string>());
      json safe={{"id",p.at("id")},{"axis",p.at("axis")},{"kind",p.at("kind")},{"left",p.at("left")}};
      if(p.contains("right"))safe["right"]=p.at("right");
      if(p.contains("anchorLevel"))safe["anchorLevel"]=p.at("anchorLevel");
      tasks.push_back(safe);
    }
    for(auto &a:store.query("SELECT a.task_id,a.payload,a.revision FROM aspect_answers a JOIN aspect_tasks t ON t.id=a.task_id WHERE t.study_id=? AND t.position<? AND a.revision=(SELECT MAX(b.revision) FROM aspect_answers b WHERE b.task_id=a.task_id)",{study.at("id"),study.at("opened")}))answers.push_back(a);
    auto total=store.query("SELECT COUNT(*) AS n FROM aspect_tasks WHERE study_id=?",{study.at("id")})[0].at("n");
    respond(res,{{"tasks",tasks},{"answers",answers},{"opened",study.at("opened")},{"total",total},{"validationReady",study.at("frozen")==1},{"frozen",study.at("frozen")},{"sealed",study.at("sealed")}});
  });
  server.Post("/api/v1/aspect-study/open",[&](auto &req,auto &res){
    if(!local_mutation(req,res))return;
    auto rows=store.query("SELECT * FROM aspect_studies ORDER BY rowid DESC LIMIT 1");if(rows.empty())throw ReviewConflict("No study installed");auto s=rows[0];int opened=s.at("opened");
    auto n=store.query("SELECT COUNT(DISTINCT a.task_id) AS n FROM aspect_answers a JOIN aspect_tasks t ON a.task_id=t.id WHERE t.study_id=? AND t.position<?",{s.at("id"),opened})[0].at("n").template get<int>();
    if(n<opened)throw ReviewConflict("Complete the open tasks first");
    if(s.at("frozen").template get<int>()!=1)throw ReviewConflict("Validation remains locked until the machine comparison passes");
    int next=store.query("SELECT COUNT(*) AS n FROM aspect_tasks WHERE study_id=?",{s.at("id")})[0].at("n");store.execute("UPDATE aspect_studies SET opened=? WHERE id=?",{next,s.at("id")});respond(res,{{"opened",next}});
  });
  server.Post("/api/v1/aspect-study/answer",[&](auto &req,auto &res){
    if(!local_mutation(req,res))return;
    auto b=json::parse(req.body);auto t=study_task(b.at("taskId"));
    if(t.at("sealed").template get<int>())throw ReviewConflict("Study is sealed");
    auto p=json::parse(t.at("payload").template get<std::string>());
    const std::set<std::string> fields={"taskId","submissionId","answer","rating","notes"};
    for(auto &item:b.items())if(!fields.count(item.key()))throw std::invalid_argument("Unknown answer field");
    if(p.at("kind")=="anchor") {
      if(!b.contains("rating")||!b.at("rating").is_number_integer()||b.at("rating").template get<int>()<1||b.at("rating").template get<int>()>5||b.contains("answer"))throw std::invalid_argument("Choose a suitability rating from 1 to 5");
    }else {
      if(!b.contains("answer")||!std::set<std::string>{"left","right","tie","unsure"}.count(b.at("answer").template get<std::string>())||b.contains("rating"))throw std::invalid_argument("Invalid comparison answer");
    }
    auto submission=b.at("submissionId").template get<std::string>();
    if(submission.empty()||submission.size()>128||!b.value("notes",json("")).is_string()||b.value("notes",std::string()).size()>16000)throw std::invalid_argument("Invalid submission or notes");
    int revision=0;store.transaction([&]{
      auto old=store.query("SELECT payload,revision FROM aspect_answers WHERE submission_id=?",{submission});
      if(!old.empty()){if(json::parse(old[0].at("payload").template get<std::string>())!=b)throw ReviewConflict("Submission ID reused for a different answer");revision=old[0].at("revision");return;}
      revision=store.query("SELECT COALESCE(MAX(revision),0)+1 AS n FROM aspect_answers WHERE task_id=?",{b.at("taskId")})[0].at("n");
      store.execute("INSERT INTO aspect_answers VALUES(?,?,?,?,strftime('%s','now'))",{b.at("taskId"),revision,submission,b.dump()});
    });respond(res,{{"saved",true},{"revision",revision},{"submissionId",submission}},201);
  });
  std::mutex preview_mutex;
  struct BlindPreview {std::string key;execution::Prepared chart;double base=120;};
  std::vector<BlindPreview> blind_previews;
  server.Post("/api/v1/aspect-study/scene",[&](auto &req,auto &res){
    if(!local_mutation(req,res))return;
    auto b=json::parse(req.body);auto t=study_task(b.at("taskId"));
    auto p=json::parse(t.at("payload").template get<std::string>()),priv=json::parse(t.at("private_payload").template get<std::string>());
    auto side=b.value("side",std::string("left"));if(side!="left"&&side!="right")throw std::invalid_argument("Invalid side");
    int index=side=="left"?0:1;if(index==1&&!p.contains("right"))throw std::invalid_argument("No right side");
    double time=b.at("time");auto ref=p.at(side);double begin=ref.at("startMs"),end=ref.value("focusEndMs",ref.at("endMs").template get<double>());
    if(!std::isfinite(time)||time<begin||time>end)throw std::invalid_argument("Time outside comparison segment");
    std::lock_guard<std::mutex> lock(preview_mutex);std::string key=b.at("taskId").template get<std::string>()+side;
    auto it=std::find_if(blind_previews.begin(),blind_previews.end(),[&](auto &v){return v.key==key;});
    if(it==blind_previews.end()){
      resources_ready();auto source=priv.at("sources").at(index);std::string aff=source.contains("aff")?source.at("aff").template get<std::string>():read_text(source.at("path").template get<std::string>());
      auto parsed=parse_aff(aff);BlindPreview entry;entry.key=key;if(std::none_of(parsed.at("events").begin(),parsed.at("events").end(),[](const json &event){return event.at("kind")=="tap"||event.at("kind")=="hold"||event.at("kind")=="arc";}))entry.chart.parsed=parsed;
      else {entry.chart=execution::prepare(parsed,false);auto rd=reading::analyze(entry.chart);entry.base=rd.at("visual").at("baseBpm");}
      if(blind_previews.size()>=2)blind_previews.erase(blind_previews.begin());
      blind_previews.push_back(std::move(entry));it=std::prev(blind_previews.end());
    }
    auto items=reading::scene(it->chart,it->base,time,begin,end,true);
    // Occlusion highlighting reveals the disputed mechanism and is omitted.
    for(auto &item:items)item.erase("covered");
    json unsupported=json::array();for(auto &event:it->chart.parsed.at("events"))if(event.at("kind")=="camera"||event.at("kind")=="scenecontrol")unsupported.push_back(event.at("kind"));
    respond(res,{{"items",items},{"baseBpm",it->base},{"unsupportedDisplay",!unsupported.empty()}});
  });
  server.Get("/api/v1/annotations/tasks", [&](auto &, auto &res) {
    auto tasks = store.query("SELECT payload FROM annotation_tasks ORDER BY id");
    json output = json::array();
    for (auto &t : tasks)
      output.push_back(json::parse(t["payload"].template get<std::string>()));
    respond(res, {{"tasks", output}, {"answers", store.annotations()}});
  });
  server.Post("/api/v1/annotations", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    respond(res, store.annotate(json::parse(req.body)), 201);
  });
  server.Get("/api/v1/annotations/export", [&](auto &, auto &res) {
    respond(res, {{"format", "arcaea-annotations/1"}, {"annotations", store.annotations()}});
  });
  server.Get("/api/v1/reviews", [&](auto &, auto &res) { respond(res, store.review("list")); });
  server.Get(R"(/api/v1/reviews/([a-zA-Z0-9_-]+)/(tasks|export))", [&](auto &req, auto &res) {
    respond(res, store.review(req.matches[2], {{"batch", req.matches[1].str()}}));
  });
  server.Post(R"(/api/v1/reviews/([a-zA-Z0-9_-]+)/(open|seal))", [&](auto &req, auto &res) {
    if (!local_mutation(req, res)) return;
    auto args = json::parse(req.body); args["batch"] = req.matches[1].str();
    respond(res, store.review(req.matches[2], args));
  });
  server.Post(R"(/api/v1/reviews/([a-zA-Z0-9_-]+)/answers/([a-zA-Z0-9_-]+))", [&](auto &req, auto &res) {
    if (!local_mutation(req, res)) return;
    respond(res, store.review("answer", {{"batch", req.matches[1].str()}, {"task", req.matches[2].str()}, {"payload", json::parse(req.body)}}), 201);
  });
  server.Get(R"(/api/v1/reviews/([a-zA-Z0-9_-]+)/drafts/([a-zA-Z0-9_-]+)/([a-zA-Z0-9_-]+))", [&](auto &req, auto &res) {
    respond(res, store.review("draft-get", {{"batch", req.matches[1].str()}, {"task", req.matches[2].str()}, {"client", req.matches[3].str()}}));
  });
  server.Put(R"(/api/v1/reviews/([a-zA-Z0-9_-]+)/drafts/([a-zA-Z0-9_-]+)/([a-zA-Z0-9_-]+))", [&](auto &req, auto &res) {
    if (!local_mutation(req, res)) return;
    respond(res, store.review("draft-put", {{"batch", req.matches[1].str()}, {"task", req.matches[2].str()}, {"client", req.matches[3].str()}, {"payload", json::parse(req.body)}}));
  });
  server.Get(R"(/api/v1/drafts/([a-zA-Z0-9_-]+))",
             [&](auto &req, auto &res) { respond(res, store.get_draft(req.matches[1])); });
  server.Put(R"(/api/v1/drafts/([a-zA-Z0-9_-]+))", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    respond(res, store.save_draft(req.matches[1], json::parse(req.body)));
  });
  server.Get("/api/v1/models", [&](auto &, auto &res) {
    respond(res, {{"models", store.query("SELECT version,status FROM models ORDER BY version")},
                  {"modelVersion", active_model(root)}});
  });
  auto rankings_export = [&](const httplib::Request &req, httplib::Response &res) {
    auto ranking = read_json(root / "data/reference/feature-rankings.json");
    std::ostringstream out;
    const bool csv = req.path == "/api/v1/rankings.csv";
    auto cell = [](std::string value) {
      std::string out = "\"";
      for (char c : value) {
        out += c;
        if (c == '\"')
          out += '\"';
      }
      return out + '\"';
    };
    if (csv) {
      out << "song_id,title,difficulty,official,estimate";
      for (auto &axis : axes)
        out << ',' << axis;
      out << '\n';
    } else
      out << "| 曲名 | 难度 | 官方 | 估计 |\n| --- | --- | --- | --- |\n";
    for (auto &r : ranking.at("charts")) {
      if (csv) {
        out << cell(r.at("song_id")) << ',' << cell(r.at("title")) << ','
            << cell(r.at("difficulty")) << ',' << r.at("constant").dump() << ','
            << r.at("estimate").dump();
        for (auto &axis : axes)
          out << ',' << r.at("features").at(axis).dump();
        out << '\n';
      } else
        out << "| " << r.at("title").template get<std::string>() << " | "
            << r.at("difficulty").template get<std::string>() << " | " << r.at("constant").dump()
            << " | " << r.at("estimate").dump() << " |\n";
    }
    res.set_content(out.str(), csv ? "text/csv; charset=utf-8" : "text/plain; charset=utf-8");
  };
  server.Get("/api/v1/rankings.csv", rankings_export);
  server.Get("/api/v1/rankings.md", rankings_export);
  server.Post(R"(/api/v1/models/([a-zA-Z0-9._-]+)/activate)", [&](auto &req, auto &res) {
    if (!local_mutation(req, res))
      return;
    const std::string requested = req.matches[1];
    auto bundle = read_json(arcaea::model_path(root, requested));
    if (bundle.at("predictor").value("method", "") != "simple-additive" && bundle.at("predictor").value("method", "") != "local-counterfactual" && bundle.at("predictor").value("method", "") != "calibrated-risk")
      throw std::invalid_argument("Unsupported predictor method");
    atomic_write(root / "models/active.json", json({{"modelVersion", requested}}).dump(2));
    respond(res, {{"activated", requested}});
  });
  auto static_file = [&](const httplib::Request &req, httplib::Response &res) {
    auto name = req.path == "/" ? std::string("index.html") : req.path.substr(1);
    const auto requested = fs::path(name);
    for (const auto &component : requested)
      if (component == "." || component == "..") {
        res.status = 404;
        return;
      }
    const bool web_file =
        requested.parent_path().empty() && fs::is_regular_file(root / "web" / requested);
    auto path = fs::weakly_canonical(web_file ? root / "web" / name : root / name);
    if (!fs::is_regular_file(path)) {
      res.status = 404;
      return;
    }
    // Canonicalization must not move a whitelisted asset through a symlink
    // into the database, configuration, source tree, or another asset subtree.
    const auto allowed_root = web_file                             ? root / "web"
                              : requested.begin()->string() == "vendor" ? root / "vendor/katex"
                              : requested.begin()->string() == "data"   ? root / "data/reference"
                              : requested.begin()->string() == "docs"   ? root / "docs"
                                                                        : root;
    const auto asset_rel = path.lexically_relative(fs::weakly_canonical(allowed_root));
    if (asset_rel.empty() || *asset_rel.begin() == ".." ||
        (allowed_root == root && path.parent_path() != root)) {
      res.status = 404;
      return;
    }
    const auto extension = path.extension().string();
    std::string mime = extension == ".html"    ? "text/html"
                       : extension == ".css"   ? "text/css"
                       : extension == ".mjs"   ? "text/javascript"
                       : extension == ".json"  ? "application/json"
                       : extension == ".woff2" ? "font/woff2"
                       : extension == ".woff"  ? "font/woff"
                       : extension == ".ttf"   ? "font/ttf"
                                               : "application/octet-stream";
    res.set_content(read_text(path), mime + "; charset=utf-8");
  };
  server.Get(R"(/(?:[A-Za-z0-9_-]+\.(?:html|css|mjs))?)", static_file);
  server.Get(R"(/vendor/katex/[A-Za-z0-9_./-]+)", static_file);
  server.Get("/docs/calibration-api.md", static_file);
  server.Get(
      R"(/data/reference/(?:feature-rankings\.json|(?:model-explanations|model-rankings)/[A-Za-z0-9._-]+\.json))",
      static_file);
  // Read-only compatibility endpoints retain the established web URLs.
  server.Get("/api/charts", [&](auto &, auto &res) {
    auto rows = store.charts();
    json charts = json::array();
    for (auto &c : rows) {
      auto r = c;
      std::map<std::string, std::pair<int, std::string>> types = {{"future", {2, "FTR"}},
                                                                  {"beyond", {3, "BYD"}},
                                                                  {"eternal", {4, "ETR"}},
                                                                  {"inscribed", {3, "INS"}}};
      auto it = types.find(c["difficulty"]);
      if (it == types.end())
        continue;
      r["key"] = c["song_id"].template get<std::string>() + ":" + std::to_string(it->second.first);
      r["difficulty"] = it->second.second;
      r["constant"] = c["official"];
      charts.push_back(r);
    }
    respond(res,
            {{"charts", charts}, {"available", !charts.empty()}, {"source", "local native index"}});
  });
  server.Get("/api/chart", [&](auto &req, auto &res) {
    auto key = req.get_param_value("key");
    auto pos = key.rfind(':');
    if (pos == key.npos)
      throw std::invalid_argument("Invalid key");
    auto rows =
        store.query("SELECT path FROM charts WHERE song_id=? AND deleted=0 AND difficulty IN "
                    "(SELECT CASE ? WHEN '2' THEN 'future' WHEN '4' THEN 'eternal' ELSE 'beyond' "
                    "END UNION SELECT CASE WHEN ?='3' THEN 'inscribed' ELSE '' END) LIMIT 1",
                    {key.substr(0, pos), key.substr(pos + 1), key.substr(pos + 1)});
    if (rows.empty())
      throw std::out_of_range("Chart not found");
    res.set_content(read_text(rows[0]["path"].template get<std::string>()),
                    "text/plain; charset=utf-8");
  });
  server.Get("/api/model-status", [&](auto &, auto &res) {
    auto m = read_json(root / "models/active.json");
    respond(res, {{"modelVersion", m["modelVersion"]}, {"fallback", nullptr}});
  });
  server.Get("/api/model", [&](auto &req, auto &res) {
    auto v =
        req.has_param("model")
            ? req.get_param_value("model")
            : read_json(root / "models/active.json").at("modelVersion").template get<std::string>();
    auto models = store.query("SELECT path FROM models WHERE version=?", {v});
    if (models.empty())
      throw std::out_of_range("Model not found");
    auto m = read_json(models[0]["path"].template get<std::string>());
    m["releaseStatus"] =
        v == read_json(root / "models/active.json").at("modelVersion") && m.value("research",json::object()).value("publicationEligible",true) ? "released" : "candidate";
    respond(res, m);
  });
  for (auto &row : store.query("SELECT id,progress FROM jobs WHERE status='running'")) {
    auto p = json::parse(row["progress"].template get<std::string>());
    int pid = p.value("pid", 0);
    if (pid > 1 && p.value("pgid", 0) == pid && !p.value("processStart", "").empty() &&
        process_start(pid) == p.value("processStart", "")) {
      kill(-pid, SIGTERM);
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      if (process_start(pid) == p.value("processStart", ""))
        kill(-pid, SIGKILL);
    }
  }
  store.execute("UPDATE jobs SET status='interrupted' WHERE status='running'");
  std::thread worker([&] { job_loop(store); });
  std::thread watcher([&] {
    while (!stopping)
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    server.stop();
  });
  std::cout << "Arcaea C++ backend http://127.0.0.1:" << port << "/manage.html\n" << std::flush;
  bool ok = server.listen("127.0.0.1", port);
  stopping = true;
  watcher.join();
  worker.join();
  return ok ? 0 : 1;
}
int main(int argc, char **argv) {
  try {
    root = fs::canonical(option(argc, argv, "--root", fs::current_path().string()));
    config = read_json(root / "config/app.json");
    state = root / config.at("state").get<std::string>();
    auto override = option(argc, argv, "--state");
    if (!override.empty())
      state = fs::absolute(override);
    fs::create_directories(state);
    std::string command = argc > 1 ? argv[1] : "help";
    if (command == "import-review") {
      Store store(state / "analyzer.sqlite3");
      auto text = read_text(option(argc, argv, "--input"));
      store.import_review(json::parse(text), sha256(text));
      std::cout << store.review("list").dump() << '\n';
      return 0;
    }
    if (command == "reading" || command == "rhythm") {
      auto chart = execution::prepare(
          parse_aff(read_text(option(argc, argv, "--file"), config.at("maxUploadBytes"))));
      std::cout << (command == "reading" ? reading::analyze(chart) : rhythm::analyze(chart)).dump()
                << '\n';
      return 0;
    }
    if (command == "mechanism-evidence") {
      std::cout << features::mechanism_evidence(parse_aff(read_text(option(argc, argv, "--file"), config.at("maxUploadBytes")))).dump() << '\n';
      return 0;
    }
    if (command == "features") {
      auto plan_path=option(argc,argv,"--execution-plan");
      auto plan_input=plan_path.empty()?json::object():read_json(plan_path);
      bool execution_diagnostics=!option(argc,argv,"--execution-diagnostics").empty();
      auto result = features::measure(
          parse_aff(read_text(option(argc, argv, "--file"), config.at("maxUploadBytes"))),
          option(argc, argv, "--compact").empty()||execution_diagnostics,nullptr,plan_input);
      if(execution_diagnostics){
        const auto &d=result.at("diagnostics");
        result["executionDiagnostics"]={{"execution",d.at("execution")},
          {"unresolvedTransfers",d.at("handwork").at("aimDiagnostics").at("unresolved")},
          {"arcPlans",d.at("arcControl").at("plans")},
          {"arcSessions",d.at("arcControl").at("routing").at("sessions")},
          {"holdSharing",result.at("evidence").at("holdSharing")}};
      }
      if (!option(argc, argv, "--compact").empty()||execution_diagnostics) {
        result.erase("diagnostics");
        result.erase("evidence");
      }
      auto environment = option(argc, argv, "--reading-background");
      if (!environment.empty())
        result["visualContext"] = visual::resolve({{"readingClass", environment}, {"source", "explicit"}});
      std::cout << result.dump() << '\n';
      return 0;
    }
    if (command == "identity") {
      std::cout << json({{"modelVersion", active_model(root)}, {"coreHash", core_fingerprint(root)},
                         {"compiler", __VERSION__}, {"standard", "C++17"}}).dump() << '\n';
      return 0;
    }
    if (command == "model-evidence") {
      auto input = input_json(option(argc, argv, "--input"));
      auto model = option(argc, argv, "--model");
      if (model.empty())
        model = (arcaea::model_path(root, active_model(root))).string();
      auto bundle = read_json(model);
      json output = json::object();
      for (auto &r : input.at("rows"))
        output[r.at("id").template get<std::string>()] = scoring::sensitivity(r, bundle);
      std::cout << output.dump() << '\n';
      return 0;
    }
    if (command == "parse" || command == "measure" || command == "arc-geometry") {
      auto file = option(argc, argv, "--file");
      std::string source = file.empty() ? input_json("").at("aff").get<std::string>()
                                        : read_text(file, config.at("maxUploadBytes"));
      auto parsed = parse_aff(source);
      std::cout << (command == "parse"          ? parsed
                    : command == "arc-geometry" ? geometry::inspect(parsed)
                                                : measure_events(parsed))
                       .dump()
                << '\n';
      return 0;
    }
    if (command == "score-record") {
      auto model_path = option(argc, argv, "--model");
      if (model_path.empty())
        model_path =
            arcaea::model_path(root, active_model(root))
                .string();
      auto bundle = read_json(model_path), input = input_json(option(argc, argv, "--input"));
      if (input.contains("rows")) {
        json scores = json::object();
        for (auto &row : input["rows"])
          scores[row.at("id").get<std::string>()] = score_record(row, bundle);
        std::cout << scores.dump() << '\n';
      } else
        std::cout << score_record(input, bundle).dump() << '\n';
      return 0;
    }
    Store store(state / "analyzer.sqlite3");
    if (command == "recompute") {
      auto bundle = read_json(
          option(argc, argv, "--model", (arcaea::model_path(root, active_model(root))).string()));
      auto result = recompute_library(store, bundle, !option(argc, argv, "--fresh").empty());
      auto output = option(argc, argv, "--output");
      if (!output.empty()) {
        atomic_write(output, result.dump());
        result.erase("rows");
        result["output"] = fs::absolute(output).string();
      }
      std::cout << result.dump() << '\n';
      return result.at("status") == "completed" ? 0 : 1;
    }
    if (command == "import") {
      store.import_state(root);
      auto n = store.import_library(root / config["corpus"].get<std::string>(),
                                    root / config["catalog"].get<std::string>());
      std::cout << json({{"charts", n}}).dump() << '\n';
      return 0;
    }
    if (command == "serve") {
      store.import_state(root);
      std::signal(SIGTERM, signal_stop);
      std::signal(SIGINT, signal_stop);
      return serve(store, std::stoi(option(argc, argv, "--port",
                                           std::to_string(config.at("port").get<int>()))));
    }
    std::cout << "arcaea-native parse|measure --file chart.aff\nscore-record --input records.json "
                 "[--model bundle.json]\nfeatures --file chart.aff [--compact yes]\nrecompute "
                 "[--fresh yes] [--output file.json]\nimport | serve [--port N] | identity\nOptions: --root "
                 "directory --state directory\n";
    return command == "help" ? 0 : 1;
  } catch (const std::exception &e) {
    std::cerr << json({{"error", e.what()}}).dump() << '\n';
    return 1;
  }
}
