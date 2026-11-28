#include "arcaea/common/io.hpp"
#include "arcaea/model/predict.hpp"
#include "arcaea/model/calibration.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <set>
#include <sstream>
#include <unistd.h>

namespace arcaea {
namespace {
std::string now() {
  auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
  gmtime_r(&t, &tm);
  std::ostringstream out;
  out << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  return out.str();
}
std::string receipt() {
  static std::atomic<unsigned long long> counter{0};
  return sha256(std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ":" +
                std::to_string(getpid()) + ":" + std::to_string(++counter))
      .substr(0, 32);
}
bool integer(const json &v) {
  return v.is_number_integer();
}
void text(const json &v, const std::string &name, bool required = false) {
  if (!v.is_string())
    throw ApiError(name + "必须是文本");
  const auto &s = v.get_ref<const std::string &>();
  std::size_t characters = 0;
  for (unsigned char c : s)
    if ((c & 0xc0) != 0x80)
      ++characters;
  if (characters > 4000 || (required && s.empty()))
    throw ApiError(name + "必须是4000字以内文本");
}
std::string trimmed(std::string s) {
  auto a = s.find_first_not_of(" \t\r\n");
  if (a == s.npos)
    return {};
  return s.substr(a, s.find_last_not_of(" \t\r\n") - a + 1);
}
const std::set<std::string> judgments = {"official", "model", "specialization",
                                         "weights",  "skip",  "comment"};
std::string chart_id(const json &r) {
  static const std::map<std::string, std::string> labels = {
      {"FTR", "future"}, {"ETR", "eternal"}, {"BYD", "beyond"}, {"INS", "inscribed"}};
  return r.at("song_id").get<std::string>() + ":" + labels.at(r.at("difficulty"));
}
} // namespace
Calibration::Calibration(Store &s, fs::path root) : store_(s), root_(std::move(root)) {
  store_.execute("CREATE TABLE IF NOT EXISTS calibration_history(revision INTEGER PRIMARY KEY "
                 "AUTOINCREMENT,payload TEXT NOT NULL,created TEXT NOT NULL)");
  store_.execute("CREATE TABLE IF NOT EXISTS calibration_receipts(id TEXT PRIMARY KEY,payload TEXT "
                 "NOT NULL,created TEXT NOT NULL)");
  if (store_.query("SELECT key FROM settings WHERE key='calibrationState'").empty()) {
    auto initial =
        fs::exists(root_ / "data/reference/calibration-feedback.json")
            ? read_json(root_ / "data/reference/calibration-feedback.json")
            : json{{"goal", {{"maeMax", .2}, {"absoluteErrorMax", .75}, {"status", "active"}}},
                   {"rounds", json::array()},
                   {"questions", json::array()}};
    store_.execute("INSERT INTO settings VALUES('calibrationState',?)", {initial.dump()});
  }
  auto drafts = root_ / "data/calibration-drafts.json";
  if (fs::exists(drafts)) {
    auto legacy_drafts = read_json(drafts);
    for (auto &[key, value] : legacy_drafts.items())
      if (store_.get_draft("calibration:" + key).is_null())
        store_.save_draft("calibration:" + key, value);
  }
}
json Calibration::read() {
  return json::parse(store_.query("SELECT value FROM settings WHERE key='calibrationState'")
                         .at(0)
                         .at("value")
                         .get<std::string>());
}
void Calibration::write(const json &state) {
  store_.transaction([&] {
    store_.execute("UPDATE settings SET value=? WHERE key='calibrationState'", {state.dump()});
    store_.execute("INSERT INTO calibration_history(payload,created) VALUES(?,?)",
                   {state.dump(), now()});
  });
}
json Calibration::state() {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto state = read();
  auto model = read_json(root_ / "models/active.json").at("modelVersion");
  state["modelVersion"] = model;
  state["metrics"] = nullptr;
  auto ranking_path = root_ / "data/reference/feature-rankings.json";
  if (fs::exists(ranking_path)) {
    auto ranking = read_json(ranking_path);
    if (ranking.at("modelVersion") == model) {
      double sum = 0, max = 0;
      int count = 0, large = 0;
      for (auto &r : ranking.at("features").at(0).at("rows"))
        if (!r.at("constant").is_null() && r.at("constant").get<double>() >= 8) {
          double error = std::abs(r.at("raw").get<double>() - r.at("constant").get<double>());
          sum += error;
          max = std::max(max, error);
          ++count;
          if (error > .75)
            ++large;
        }
      auto bundle = read_json(model_path(root_,model.get<std::string>()));
      auto held = bundle.at("validation").at("ranking").at("reference8Plus");
      state["metrics"] = {{"fit",
                           {{"n", count},
                            {"mae", count ? json(sum / count) : json(nullptr)},
                            {"largeErrors", large},
                            {"maxAbsoluteError", max}}},
                          {"heldOut", held}};
    }
  }
  state["recentSubmissions"] = json::array();
  for (auto &r :
       store_.query("SELECT payload FROM calibration_receipts ORDER BY rowid DESC LIMIT 20"))
    state["recentSubmissions"].push_back(json::parse(r.at("payload").get<std::string>()));
  return state;
}
json Calibration::questions(const json &number) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto state = read();
  auto &rounds = state.at("rounds");
  if (rounds.empty())
    return {{"round", nullptr}, {"status", "no-round"}, {"cases", json::array()}};
  if (number.is_null())
    return rounds.back();
  for (auto &r : rounds)
    if (r.at("round") == number)
      return r;
  throw ApiError("校准轮次不存在", 404);
}
json Calibration::draft(const json &round, const std::string &client) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto saved = store_.get_draft("calibration:" + round.dump() + ":" + client);
  return {{"draft", saved.is_null() || saved.value("cleared", false) ? json(nullptr) : saved},
          {"revision", saved.is_null() ? 0 : saved.value("revision", 0)}};
}
json Calibration::save_draft(const json &p) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!p.contains("round") || !integer(p.at("round")) || !p.contains("revision") ||
      !integer(p.at("revision")) || p.at("revision").get<long long>() < 0 ||
      !p.contains("clientId") || !p.at("clientId").is_string() ||
      p.at("clientId").get<std::string>().empty() ||
      p.at("clientId").get<std::string>().size() > 100)
    throw ApiError("草稿需要round、clientId和非负整数revision");
  if (!p.contains("answers") || !p.at("answers").is_array() || p.at("answers").size() > 5)
    throw ApiError("草稿内容格式不正确");
  text(p.value("question", json("")), "question");
  auto round = questions(p.at("round"));
  if (p.value("modelVersion", json(nullptr)) != round.at("modelVersion"))
    throw ApiError("草稿模型与轮次不一致");
  std::set<std::string> ids;
  for (auto &c : round.at("cases"))
    ids.insert(c.at("id").get<std::string>());
  for (auto &a : p.at("answers")) {
    if (!a.is_object() || !ids.count(a.value("chartId", std::string())))
      throw ApiError("草稿包含不属于本轮的谱面");
    for (auto k : {"judgment", "specializationsText", "notes"})
      text(a.value(k, json("")), k);
  }
  auto key = "calibration:" + p.at("round").dump() + ":" + p.at("clientId").get<std::string>();
  auto previous = store_.get_draft(key);
  auto revision = p.at("revision").get<long long>();
  if (!previous.is_null() &&
      (previous.at("revision").get<long long>() > revision ||
       (previous.value("cleared", false) && previous.at("revision").get<long long>() >= revision)))
    return {{"saved", false}, {"staleRevision", true}, {"revision", previous.at("revision")}};
  auto value = p;
  value["updatedAt"] = now();
  store_.execute("INSERT INTO drafts VALUES(?,?,?) ON CONFLICT(client_id) DO UPDATE SET "
                 "revision=excluded.revision,payload=excluded.payload WHERE "
                 "excluded.revision>=drafts.revision",
                 {key, revision, value.dump()});
  return {{"saved", true}, {"revision", revision}, {"round", p.at("round")}};
}
json Calibration::feedback(const json &p) {
  if (!p.contains("round") || !integer(p.at("round")) || !p.contains("answers") ||
      !p.at("answers").is_array() || p.at("answers").size() > 5)
    throw ApiError("需要整数round和至多5项answers");
  auto question = p.value("question", json(""));
  text(question, "question");
  auto q = trimmed(question.get<std::string>());
  if (p.at("answers").empty() && (q.empty() || q == "无"))
    throw ApiError("请至少填写一条谱面反馈或补充问题");
  auto state = read();
  json *round = nullptr;
  for (auto &r : state["rounds"])
    if (r.at("round") == p.at("round")) {
      round = &r;
      break;
    }
  if (!round)
    throw ApiError("校准轮次不存在", 404);
  if (round->at("status") == "calibrated")
    throw ApiError("本轮反馈已用于校准，请在新一轮或补充问题中说明修改", 409);
  if (p.contains("modelVersion") && p.at("modelVersion") != round->at("modelVersion"))
    throw ApiError("模型与校准轮次不一致", 409);
  std::map<std::string, json *> cases;
  for (auto &c : (*round)["cases"])
    cases[c.at("id")] = &c;
  std::set<std::string> seen;
  for (auto &a : p.at("answers")) {
    if (!a.is_object())
      throw ApiError("每项答案必须是对象");
    auto id = a.value("chartId", std::string()), judgment = a.value("judgment", std::string());
    if (!cases.count(id) || !seen.insert(id).second || !judgments.count(judgment))
      throw ApiError("chartId必须属于本轮且不重复，judgment必须是支持的判断");
    auto special = a.value("specializations", json::array());
    if (!special.is_array())
      throw ApiError("specializations必须是数组");
    for (auto &axis : special)
      if (!axis.is_string() ||
          std::find(axes.begin(), axes.end(), axis.get<std::string>()) == axes.end())
        throw ApiError("specializations包含未知要素");
    text(a.value("notes", json("")), "notes");
    text(a.value("specializationNotes", json("")), "specializationNotes");
  }
  json ids = json::array();
  for (auto &a : p.at("answers")) {
    auto &c = *cases.at(a.at("chartId"));
    if (c.contains("feedback") && !c.at("feedback").is_null()) {
      if (!c.contains("feedbackHistory"))
        c["feedbackHistory"] = json::array();
      c["feedbackHistory"].push_back(c.at("feedback"));
    }
    c["feedback"] = {{"judgment", a.at("judgment")},
                     {"specializations", a.value("specializations", json::array())},
                     {"specializationNotes", a.value("specializationNotes", json(""))},
                     {"notes", a.value("notes", json(""))},
                     {"submittedAt", now()},
                     {"source", "calibration-api"}};
    ids.push_back(a.at("chartId"));
  }
  json question_id = nullptr;
  if (!q.empty() && q != "无") {
    question_id = state["questions"].size() + 1;
    state["questions"].push_back({{"id", question_id},
                                  {"question", q},
                                  {"status", "received"},
                                  {"round", p.at("round")},
                                  {"createdAt", now()}});
  }
  bool all = true;
  for (auto &c : round->at("cases"))
    if (!c.contains("feedback") || c.at("feedback").is_null())
      all = false;
  (*round)["status"] = all ? "awaiting-calibration" : "awaiting-user-feedback";
  auto result = json{{"saved", p.at("answers").size()},
                     {"acceptedChartIds", ids},
                     {"round", p.at("round")},
                     {"modelVersion", round->at("modelVersion")},
                     {"questionId", question_id},
                     {"status", round->at("status")},
                     {"message", "反馈已保存，等待校准处理；提交不会自动改动模型或官方定数"}};
  write(state);
  return result;
}
json Calibration::submit(const json &p) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto id = receipt();
  json record = {{"receiptId", id}, {"createdAt", now()}, {"status", "received"}, {"payload", p}};
  store_.execute("INSERT INTO calibration_receipts VALUES(?,?,?)", {id, record.dump(), now()});
  try {
    auto result = feedback(p);
    record["status"] = "accepted";
    record["result"] = result;
    store_.execute("UPDATE calibration_receipts SET payload=? WHERE id=?", {record.dump(), id});
    if (p.contains("clientId") && p.at("clientId").is_string() && p.contains("draftRevision") &&
        integer(p.at("draftRevision"))) {
      auto key = "calibration:" + p.at("round").dump() + ":" + p.at("clientId").get<std::string>();
      auto previous = store_.get_draft(key);
      if (!previous.is_null() &&
          previous.at("revision").get<long long>() <= p.at("draftRevision").get<long long>()) {
        json cleared = {{"round", p.at("round")},
                        {"clientId", p.at("clientId")},
                        {"revision", p.at("draftRevision")},
                        {"cleared", true},
                        {"updatedAt", now()}};
        store_.execute("UPDATE drafts SET revision=?,payload=? WHERE client_id=? AND revision<=?",
                       {p.at("draftRevision"), cleared.dump(), key, p.at("draftRevision")});
      }
    }
    result["receiptId"] = id;
    return result;
  } catch (const std::exception &e) {
    record["status"] = "rejected";
    record["error"] = e.what();
    store_.execute("UPDATE calibration_receipts SET payload=? WHERE id=?", {record.dump(), id});
    auto api = dynamic_cast<const ApiError *>(&e);
    ApiError error(e.what(), api ? api->status : 400);
    error.receipt = id;
    throw error;
  }
}
json Calibration::ask(const json &p) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto question = p.value("question", json(nullptr));
  text(question, "question", true);
  auto q = trimmed(question.get<std::string>());
  if (q.empty())
    throw ApiError("question不能为空");
  auto state = read();
  json item = {{"id", state["questions"].size() + 1},
               {"question", q},
               {"status", "received"},
               {"createdAt", now()}};
  state["questions"].push_back(item);
  write(state);
  item["message"] = "问题已记录，等待后续校准处理";
  return item;
}
std::pair<std::string, json> Calibration::published() {
  auto active = read_json(root_ / "models/active.json").at("modelVersion").get<std::string>();
  auto report = read_json(root_ / "data/reference/feature-rankings.json");
  if (report.at("modelVersion") != active ||
      report.at("features").at(0).at("rows").size() != report.at("cohort").get<std::size_t>())
    throw ApiError("当前模型全库榜单尚未重算完整", 409);
  return {active, report};
}
json Calibration::next_round(json &state, const std::string &active, const json &report) {
  auto &previous = state["rounds"];
  if (!previous.empty()) {
    auto &last = previous.back();
    if (last.at("status") != "calibrated")
      throw ApiError("当前轮尚未完成反馈或校准", 409);
    if (last.value("calibratedModelVersion", std::string()) != active)
      throw ApiError("当前模型尚未记录本轮校准结果", 409);
    if (last.at("modelVersion") == active)
      throw ApiError("模型尚未更新，不能重复生成同一模型的问题", 409);
  }
  std::set<std::string> asked;
  int number = 0;
  for (auto &r : previous) {
    number = std::max(number, r.at("round").get<int>());
    for (auto &c : r.at("cases"))
      asked.insert(c.at("id").get<std::string>());
  }
  std::vector<json> rows;
  for (auto &r : report.at("features").at(0).at("rows"))
    if (!r.at("constant").is_null() && r.at("constant").get<double>() >= 8 &&
        !asked.count(chart_id(r)))
      rows.push_back(r);
  std::stable_sort(rows.begin(), rows.end(), [](auto &a, auto &b) {
    return std::abs(a.at("raw").template get<double>() - a.at("constant").template get<double>()) >
           std::abs(b.at("raw").template get<double>() - b.at("constant").template get<double>());
  });
  if (rows.empty())
    throw ApiError("可用谱面均已提问，请处理已有反馈后安排复核", 409);
  json cases = json::array();
  for (std::size_t i = 0; i < std::min(std::size_t(5), rows.size()); ++i) {
    auto &r = rows[i];
    cases.push_back({{"id", chart_id(r)},
                     {"title", r.at("title")},
                     {"difficulty", r.at("difficulty")},
                     {"official", r.at("constant")},
                     {"estimate", r.at("raw")},
                     {"error", r.at("raw").get<double>() - r.at("constant").get<double>()},
                     {"feedback", nullptr}});
  }
  json item = {{"round", number + 1},
               {"modelVersion", active},
               {"rankingGeneratedAt", report.value("generatedAt", json(nullptr))},
               {"status", "awaiting-user-feedback"},
               {"selection", "five largest absolute current-fit disagreements among not-yet-asked "
                             "charts; metrics still cover the full library"},
               {"cases", cases},
               {"createdAt", now()}};
  previous.push_back(item);
  return item;
}
json Calibration::create_round() {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto state = read();
  auto [active, report] = published();
  auto item = next_round(state, active, report);
  write(state);
  return item;
}
json Calibration::complete(const json &p) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto state = read();
  auto [active, report] = published();
  if (p.value("modelVersion", std::string()) != active || !p.contains("round") ||
      !integer(p.at("round")))
    throw ApiError("需要当前已发布modelVersion及整数round");
  json *round = nullptr;
  for (auto &r : state["rounds"])
    if (r.at("round") == p.at("round"))
      round = &r;
  if (!round)
    throw ApiError("校准轮次不存在", 404);
  if (round->at("status") == "calibrated")
    for (auto &r : state.at("rounds"))
      if (r.at("round").get<int>() == round->at("round").get<int>() + 1 &&
          r.at("modelVersion") == active)
        return {{"completedRound", p.at("round")}, {"nextRound", r}, {"alreadyCompleted", true}};
  if (round->at("status") != "awaiting-calibration")
    throw ApiError("本轮尚未收齐反馈，或状态不允许完成", 409);
  for (auto &c : round->at("cases"))
    if (!c.contains("feedback") || c.at("feedback").is_null())
      throw ApiError("本轮尚未收齐反馈", 409);
  if (round->at("modelVersion") == active)
    throw ApiError("模型尚未修正，不能把旧题标记为完成", 409);
  std::map<std::string, const json *> rows;
  for (auto &r : report.at("features").at(0).at("rows"))
    rows[chart_id(r)] = &r;
  json after = json::array();
  for (auto &c : round->at("cases")) {
    auto it = rows.find(c.at("id"));
    if (it == rows.end() || it->second->at("constant") != c.at("official"))
      throw ApiError("旧题缺失或官方定数发生变化，不能完成校准", 409);
    auto &r = *it->second;
    after.push_back({{"id", c.at("id")},
                     {"before", c.at("estimate")},
                     {"after", r.at("raw")},
                     {"official", c.at("official")},
                     {"errorBefore", c.at("error")},
                     {"errorAfter", r.at("raw").get<double>() - r.at("constant").get<double>()}});
  }
  (*round)["status"] = "calibrated";
  (*round)["calibratedModelVersion"] = active;
  (*round)["calibratedAt"] = now();
  (*round)["afterCalibration"] = after;
  auto item = next_round(state, active, report);
  write(state);
  return {{"completedRound", p.at("round")}, {"nextRound", item}};
}
} // namespace arcaea
