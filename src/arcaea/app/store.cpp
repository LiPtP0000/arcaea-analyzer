#include "arcaea/aff/parse.hpp"
#include "arcaea/common/io.hpp"
#include "arcaea/app/store.hpp"
#include "arcaea/aff/view.hpp"
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <sqlite3.h>
#include <stdexcept>
namespace arcaea {
static long long now() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}
void Store::exec(const std::string &sql) {
  char *error = nullptr;
  if (sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &error) != SQLITE_OK) {
    std::string msg = error ? error : "SQLite error";
    sqlite3_free(error);
    throw std::runtime_error(msg);
  }
}
Store::Store(const fs::path &path) {
  if (!path.parent_path().empty())
    fs::create_directories(path.parent_path());
  if (sqlite3_open_v2(path.c_str(), &db_,
                      SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX,
                      nullptr) != SQLITE_OK)
    throw std::runtime_error("Cannot open SQLite database");
  sqlite3_busy_timeout(db_, 5000);
  exec("PRAGMA foreign_keys=ON; PRAGMA journal_mode=WAL; PRAGMA synchronous=FULL;");
  auto version = query("PRAGMA user_version")[0]["user_version"].get<int>();
  if (version > 1)
    throw std::runtime_error("Database schema is newer than this executable");
  exec(R"SQL(BEGIN IMMEDIATE;
CREATE TABLE IF NOT EXISTS charts(id TEXT PRIMARY KEY,song_id TEXT NOT NULL,difficulty TEXT NOT NULL,title TEXT NOT NULL,path TEXT NOT NULL,sha TEXT NOT NULL,official REAL,deleted INTEGER NOT NULL DEFAULT 0,metadata TEXT NOT NULL,updated INTEGER NOT NULL);
CREATE TABLE IF NOT EXISTS chart_revisions(chart_id TEXT NOT NULL REFERENCES charts(id),sha TEXT NOT NULL,path TEXT NOT NULL,created INTEGER NOT NULL,PRIMARY KEY(chart_id,sha));
CREATE TABLE IF NOT EXISTS models(version TEXT PRIMARY KEY,sha TEXT NOT NULL,path TEXT NOT NULL,status TEXT NOT NULL,manifest TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS settings(key TEXT PRIMARY KEY,value TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS artifacts(key TEXT PRIMARY KEY,stage TEXT NOT NULL,input_sha TEXT NOT NULL,dependency_sha TEXT NOT NULL,path TEXT NOT NULL,created INTEGER NOT NULL);
CREATE TABLE IF NOT EXISTS jobs(id TEXT PRIMARY KEY,kind TEXT NOT NULL,status TEXT NOT NULL,request TEXT NOT NULL,progress TEXT NOT NULL,created INTEGER NOT NULL,updated INTEGER NOT NULL,cancel_requested INTEGER NOT NULL DEFAULT 0);
CREATE TABLE IF NOT EXISTS annotation_tasks(id TEXT PRIMARY KEY,axis TEXT NOT NULL,definition_version TEXT NOT NULL,payload TEXT NOT NULL,created INTEGER NOT NULL);
CREATE TABLE IF NOT EXISTS annotations(id INTEGER PRIMARY KEY AUTOINCREMENT,task_id TEXT NOT NULL REFERENCES annotation_tasks(id),revision INTEGER NOT NULL,payload TEXT NOT NULL,created INTEGER NOT NULL,UNIQUE(task_id,revision));
CREATE TABLE IF NOT EXISTS drafts(client_id TEXT PRIMARY KEY,revision INTEGER NOT NULL,payload TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS imported_files(path TEXT NOT NULL,sha TEXT NOT NULL,payload TEXT NOT NULL,PRIMARY KEY(path,sha));
CREATE TABLE IF NOT EXISTS review_batches(id TEXT PRIMARY KEY,manifest_sha TEXT NOT NULL,definition TEXT NOT NULL,total INTEGER NOT NULL,opened INTEGER NOT NULL,sealed INTEGER NOT NULL DEFAULT 0,created INTEGER NOT NULL);
CREATE TABLE IF NOT EXISTS review_tasks(id TEXT PRIMARY KEY,batch_id TEXT NOT NULL REFERENCES review_batches(id),position INTEGER NOT NULL,public_payload TEXT NOT NULL,private_payload TEXT NOT NULL,UNIQUE(batch_id,position));
CREATE TABLE IF NOT EXISTS review_answers(task_id TEXT NOT NULL REFERENCES review_tasks(id),revision INTEGER NOT NULL,submission_id TEXT NOT NULL UNIQUE,payload TEXT NOT NULL,created INTEGER NOT NULL,PRIMARY KEY(task_id,revision));
CREATE TABLE IF NOT EXISTS review_drafts(task_id TEXT NOT NULL REFERENCES review_tasks(id),client_id TEXT NOT NULL,revision INTEGER NOT NULL,payload TEXT NOT NULL,PRIMARY KEY(task_id,client_id));
CREATE TABLE IF NOT EXISTS aspect_studies(id TEXT PRIMARY KEY,manifest TEXT NOT NULL,opened INTEGER NOT NULL DEFAULT 24,frozen INTEGER NOT NULL DEFAULT 0,sealed INTEGER NOT NULL DEFAULT 0);
CREATE TABLE IF NOT EXISTS aspect_tasks(id TEXT PRIMARY KEY,study_id TEXT NOT NULL REFERENCES aspect_studies(id),position INTEGER NOT NULL,role TEXT NOT NULL,payload TEXT NOT NULL,private_payload TEXT NOT NULL,UNIQUE(study_id,position));
CREATE TABLE IF NOT EXISTS aspect_answers(task_id TEXT NOT NULL REFERENCES aspect_tasks(id),revision INTEGER NOT NULL,submission_id TEXT NOT NULL UNIQUE,payload TEXT NOT NULL,created INTEGER NOT NULL,PRIMARY KEY(task_id,revision));
PRAGMA user_version=1;
COMMIT;)SQL");
}
Store::~Store() {
  if (db_)
    sqlite3_close_v2(db_);
}
json Store::query(const std::string &sql, const json &args) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  sqlite3_stmt *raw = nullptr;
  if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &raw, nullptr) != SQLITE_OK)
    throw std::runtime_error(sqlite3_errmsg(db_));
  std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)> statement(raw, sqlite3_finalize);
  json wrapped;
  const json *pointer = &args;
  if (!args.is_array()) {
    wrapped = json::array();
    wrapped.push_back(args);
    pointer = &wrapped;
  }
  const auto &parameters = *pointer;
  if (sqlite3_bind_parameter_count(raw) != int(parameters.size()))
    throw std::invalid_argument("SQL parameter mismatch: " + sql);
  for (std::size_t i = 0; i < parameters.size(); ++i) {
    const auto &v = parameters[i];
    int rc;
    if (v.is_null())
      rc = sqlite3_bind_null(raw, int(i + 1));
    else if (v.is_boolean())
      rc = sqlite3_bind_int(raw, int(i + 1), v.get<bool>());
    else if (v.is_number_integer())
      rc = sqlite3_bind_int64(raw, int(i + 1), v.get<long long>());
    else if (v.is_number())
      rc = sqlite3_bind_double(raw, int(i + 1), v.get<double>());
    else {
      auto s = v.is_string() ? v.get<std::string>() : v.dump();
      rc = sqlite3_bind_text(raw, int(i + 1), s.c_str(), int(s.size()), SQLITE_TRANSIENT);
    }
    if (rc != SQLITE_OK)
      throw std::runtime_error(sqlite3_errmsg(db_));
  }
  json rows = json::array();
  int rc;
  while ((rc = sqlite3_step(raw)) == SQLITE_ROW) {
    json row = json::object();
    for (int i = 0; i < sqlite3_column_count(raw); ++i) {
      auto k = sqlite3_column_name(raw, i);
      switch (sqlite3_column_type(raw, i)) {
      case SQLITE_NULL:
        row[k] = nullptr;
        break;
      case SQLITE_INTEGER:
        row[k] = sqlite3_column_int64(raw, i);
        break;
      case SQLITE_FLOAT:
        row[k] = sqlite3_column_double(raw, i);
        break;
      default:
        row[k] = std::string(reinterpret_cast<const char *>(sqlite3_column_text(raw, i)),
                             sqlite3_column_bytes(raw, i));
      }
    }
    rows.push_back(row);
  }
  if (rc != SQLITE_DONE)
    throw std::runtime_error(sqlite3_errmsg(db_));
  return rows;
}
void Store::execute(const std::string &sql, const json &args) {
  query(sql, args);
}
void Store::transaction(const std::function<void()> &apply) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  exec("BEGIN IMMEDIATE");
  try {
    apply();
    exec("COMMIT");
  } catch (...) {
    exec("ROLLBACK");
    throw;
  }
}
json Store::put_chart(const json &item) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  const auto id = item.at("id").get<std::string>();
  if (id.empty() || id.size() > 200)
    throw std::invalid_argument("Invalid chart ID");
  auto path = fs::canonical(item.at("path").get<std::string>());
  auto text = read_text(path, 4 * 1024 * 1024);
  parse_aff(text);
  auto digest = sha256(text);
  auto song = item.value("song_id", id.substr(0, id.find(':'))),
       difficulty = item.value("difficulty", "custom"), title = item.value("title", song);
  if (item.contains("official") && !item["official"].is_null() &&
      (!item["official"].is_number() || !std::isfinite(item["official"].get<double>())))
    throw std::invalid_argument("Invalid official label");
  auto official = item.value("official", json(nullptr));
  auto metadata = item;
  if (metadata.contains("visualContext"))
    metadata["visualContext"] = visual::resolve(metadata.at("visualContext"));
  metadata["path"] = path.string();
  metadata["sha"] = digest;
  exec("BEGIN IMMEDIATE");
  try {
    execute("INSERT INTO charts(id,song_id,difficulty,title,path,sha,official,metadata,updated) "
            "VALUES(?,?,?,?,?,?,?,?,?) ON CONFLICT(id) DO UPDATE SET "
            "song_id=excluded.song_id,difficulty=excluded.difficulty,title=excluded.title,path="
            "excluded.path,sha=excluded.sha,official=excluded.official,metadata=excluded.metadata,"
            "deleted=0,updated=excluded.updated",
            {id, song, difficulty, title, path.string(), digest, official, metadata.dump(), now()});
    execute("INSERT OR IGNORE INTO chart_revisions VALUES(?,?,?,?)",
            {id, digest, path.string(), now()});
    exec("COMMIT");
  } catch (...) {
    exec("ROLLBACK");
    throw;
  }
  return chart(id);
}
json Store::charts(bool all) {
  auto rows = query(
      "SELECT id,song_id,difficulty,title,path,sha,official,deleted,updated,metadata FROM charts " +
      std::string(all ? "" : "WHERE deleted=0 ") + "ORDER BY id");
  for (auto &row : rows) {
    auto metadata = json::parse(row.at("metadata").get<std::string>());
    for (const char *k : {"artist", "level", "bpmBase", "durationMs", "visualContext"})
      if (metadata.contains(k))
        row[k] = metadata.at(k);
    row.erase("metadata");
  }
  return rows;
}
json Store::chart(const std::string &id) {
  auto rows = query("SELECT * FROM charts WHERE id=? AND deleted=0", {id});
  if (rows.empty())
    throw std::out_of_range("Chart not found");
  auto row = rows[0];
  row["metadata"] = json::parse(row["metadata"].get<std::string>());
  return row;
}
void Store::remove_chart(const std::string &id) {
  chart(id);
  execute("UPDATE charts SET deleted=1,updated=? WHERE id=?", {now(), id});
}
json Store::create_job(const std::string &kind, const json &request) {
  auto id = sha256(kind + request.dump() + std::to_string(now()) +
                   std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))
                .substr(0, 24);
  execute("INSERT INTO jobs VALUES(?,?,?,?,?,?,?,0)",
          {id, kind, "queued", request.dump(), "{}", now(), now()});
  return job(id);
}
json Store::job(const std::string &id) {
  auto rows = query("SELECT * FROM jobs WHERE id=?", {id});
  if (rows.empty())
    throw std::out_of_range("Job not found");
  auto row = rows[0];
  for (auto key : {"request", "progress"})
    row[key] = json::parse(row[key].get<std::string>());
  return row;
}
void Store::update_job(const std::string &id, const std::string &status, const json &progress) {
  execute("UPDATE jobs SET status=?,progress=?,updated=? WHERE id=?",
          {status, progress.dump(), now(), id});
}
json Store::annotate(const json &item) {
  auto task_id = item.at("taskId").get<std::string>();
  auto task = query("SELECT * FROM annotation_tasks WHERE id=?", {task_id});
  if (task.empty())
    throw std::out_of_range("Annotation task not found");
  const std::set<std::string> answers = {"left", "right", "tie", "unsure"};
  if (!answers.count(item.at("answer").get<std::string>()))
    throw std::invalid_argument("Invalid answer");
  if (item.at("definitionVersion") != task[0]["definition_version"])
    throw std::invalid_argument("Stale definition version");
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  exec("BEGIN IMMEDIATE");
  try {
    auto revision =
        query("SELECT COALESCE(MAX(revision),0)+1 AS revision FROM annotations WHERE task_id=?",
              {task_id})[0]["revision"];
    execute("INSERT INTO annotations(task_id,revision,payload,created) VALUES(?,?,?,?)",
            {task_id, revision, item.dump(), now()});
    exec("COMMIT");
    return {{"taskId", task_id}, {"revision", revision}, {"saved", true}};
  } catch (...) {
    exec("ROLLBACK");
    throw;
  }
}
json Store::annotations() {
  auto rows = query("SELECT a.* FROM annotations a WHERE a.revision=(SELECT MAX(b.revision) FROM "
                    "annotations b WHERE b.task_id=a.task_id) ORDER BY a.id");
  for (auto &row : rows)
    row["payload"] = json::parse(row["payload"].get<std::string>());
  return rows;
}
json Store::save_draft(const std::string &client, const json &payload) {
  if (client.empty() || client.size() > 200)
    throw std::invalid_argument("Invalid client ID");
  auto revision = payload.at("revision").get<long long>();
  if (revision < 0)
    throw std::invalid_argument("Invalid revision");
  execute(
      "INSERT INTO drafts VALUES(?,?,?) ON CONFLICT(client_id) DO UPDATE SET "
      "revision=excluded.revision,payload=excluded.payload WHERE excluded.revision>drafts.revision",
      {client, revision, payload.dump()});
  return get_draft(client);
}
json Store::get_draft(const std::string &client) {
  auto rows = query("SELECT payload FROM drafts WHERE client_id=?", {client});
  return rows.empty() ? json(nullptr) : json::parse(rows[0]["payload"].get<std::string>());
}
void Store::import_review(const json &batch, const std::string &manifest_sha) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  const auto id = batch.at("id").get<std::string>();
  const auto definition = batch.at("definitionVersion").get<std::string>();
  if (id.empty() || id.size() > 100 || definition != "expert-total-review/1" ||
      batch.at("tasks").size() != 74)
    throw std::invalid_argument("Invalid frozen expert review batch");
  auto existing = query("SELECT manifest_sha FROM review_batches WHERE id=?", {id});
  if (!existing.empty()) {
    return;
  }
  transaction([&] {
    execute("INSERT INTO review_batches VALUES(?,?,?,?,?,0,?)",
            {id, manifest_sha, definition, 74, 20, now()});
    int position = 0;
    for (const auto &task : batch.at("tasks")) {
      const auto &p = task.at("public");
      // Explicit whitelist: never send the source manifest to a browser.
      json safe = {{"title", p.at("title")}, {"difficulty", p.at("difficulty")},
                   {"chartSha", p.at("chartSha")}};
      if (!safe["title"].is_string() || !safe["difficulty"].is_string() ||
          !safe["chartSha"].is_string() || safe["chartSha"].get<std::string>().size() != 64)
        throw std::invalid_argument("Invalid review task binding");
      execute("INSERT INTO review_tasks VALUES(?,?,?,?,?)",
              {task.at("id"), id, position++, safe.dump(), task.at("private").dump()});
    }
  });
}
json Store::review(const std::string &action, const json &args) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  auto status = [&](const json &batch) {
    auto count = query("SELECT COUNT(DISTINCT a.task_id) AS n FROM review_answers a JOIN "
                       "review_tasks t ON t.id=a.task_id WHERE t.batch_id=?", {batch["id"]})[0]["n"];
    return json{{"id", batch["id"]}, {"manifestSha", batch["manifest_sha"]},
                {"definitionVersion", batch["definition"]}, {"total", batch["total"]},
                {"opened", batch["opened"]}, {"submitted", count},
                {"sealed", batch["sealed"].get<int>() != 0}};
  };
  if (action == "list") {
    json out = json::array();
    for (auto &b : query("SELECT * FROM review_batches ORDER BY created,id"))
      out.push_back(status(b));
    return {{"batches", out}};
  }
  auto batches = query("SELECT * FROM review_batches WHERE id=?", {args.at("batch")});
  if (batches.empty())
    throw std::out_of_range("Review batch not found");
  auto batch = batches[0];
  const bool sealed = batch["sealed"].get<int>() != 0;
  if (action == "tasks" || action == "export") {
    json out = json::array();
    for (const auto &t : query("SELECT * FROM review_tasks WHERE batch_id=? AND position<? "
                              "ORDER BY position", {batch["id"], batch["opened"]})) {
      auto p = json::parse(t["public_payload"].get<std::string>());
      p["id"] = t["id"]; p["definitionVersion"] = batch["definition"];
      p["number"] = t["position"].get<int>() + 1;
      auto answers = query("SELECT revision,payload FROM review_answers WHERE task_id=? "
                           "ORDER BY revision DESC LIMIT 1", {t["id"]});
      p["answer"] = answers.empty() ? json(nullptr) : json::parse(answers[0]["payload"].get<std::string>());
      p["answerRevision"] = answers.empty() ? json(0) : answers[0]["revision"];
      if (action == "export" && sealed)
        p["evidence"] = json::parse(t["private_payload"].get<std::string>());
      out.push_back(p);
    }
    return {{"format", "arcaea-expert-review/1"}, {"batch", status(batch)}, {"tasks", out}};
  }
  if (action == "open" || action == "seal") {
    if (sealed) {
      if (action == "seal") return status(batch);
      throw ReviewConflict("Review batch is sealed");
    }
    if (args.at("expectedOpen") != batch["opened"])
      throw ReviewConflict("Batch progress changed; reload before continuing");
    if (status(batch)["submitted"] != batch["opened"])
      throw ReviewConflict("Submit every opened review first; uncertainty is allowed");
    if (action == "seal" && batch["opened"] != batch["total"])
      throw ReviewConflict("All 74 tasks must be opened and submitted before sealing");
    if (action == "open") {
      int opened = std::min(batch["total"].get<int>(), batch["opened"].get<int>() + 20);
      execute("UPDATE review_batches SET opened=? WHERE id=?", {opened, batch["id"]});
      batch["opened"] = opened;
    } else {
      execute("UPDATE review_batches SET sealed=1 WHERE id=?", {batch["id"]});
      batch["sealed"] = 1;
    }
    return status(batch);
  }
  auto tasks = query("SELECT * FROM review_tasks WHERE id=? AND batch_id=? AND position<?",
                     {args.at("task"), batch["id"], batch["opened"]});
  if (tasks.empty()) throw std::out_of_range("Review task is not open");
  const auto task = tasks[0];
  const auto item = args.value("payload", json::object());
  const auto client = args.value("client", std::string());
  if (action == "draft-get") {
    auto drafts = query("SELECT payload FROM review_drafts WHERE task_id=? AND client_id=?", {task["id"], client});
    return drafts.empty() ? json(nullptr) : json::parse(drafts[0]["payload"].get<std::string>());
  }
  // A retry after a successful, then sealed submission still gets its receipt.
  if (action == "answer") {
    auto previous = query("SELECT * FROM review_answers WHERE submission_id=?", {item.at("submissionId")});
    if (!previous.empty()) {
      if (previous[0]["task_id"] != task["id"] || previous[0]["payload"] != item.dump())
        throw ReviewConflict("Submission ID reused with different content");
      return {{"saved", true}, {"taskId", task["id"]}, {"revision", previous[0]["revision"]},
              {"submissionId", item["submissionId"]}};
    }
  }
  if (sealed) throw ReviewConflict("Review batch is sealed; original answers are immutable");
  if (item.at("taskId") != task["id"] || item.at("definitionVersion") != batch["definition"])
    throw ReviewConflict("Stale review definition or task binding");
  const std::set<std::string> fields = {"taskId", "definitionVersion", "revision", "baseRevision", "submissionId",
      "estimate", "confidence", "familiarity", "remembersOfficial", "basis", "source", "tags", "notes", "window"};
  for (auto it = item.begin(); it != item.end(); ++it)
    if (!fields.count(it.key())) throw std::invalid_argument("Unknown review field");
  if (item.dump().size() > 32768) throw std::invalid_argument("Review payload too large");
  if (action == "draft-put") {
    if (client.empty() || client.size() > 100 || !item.at("revision").is_number_integer() || item.at("revision").get<long long>() < 0)
      throw std::invalid_argument("Invalid draft revision or client");
    auto previous = query("SELECT revision,payload FROM review_drafts WHERE task_id=? AND client_id=?", {task["id"], client});
    if (!previous.empty() && (previous[0]["revision"].get<long long>() > item["revision"].get<long long>() ||
        (previous[0]["revision"] == item["revision"] && previous[0]["payload"] != item.dump())))
      throw ReviewConflict("A newer draft is already saved; local content is retained");
    execute("INSERT INTO review_drafts VALUES(?,?,?,?) ON CONFLICT(task_id,client_id) DO UPDATE "
            "SET revision=excluded.revision,payload=excluded.payload", {task["id"], client, item["revision"], item.dump()});
    return item;
  }
  if (action != "answer") throw std::invalid_argument("Unknown review action");
  auto choice = [&](const char *name, const std::set<std::string> &allowed) {
    if (!item.at(name).is_string() || !allowed.count(item.at(name).get<std::string>()))
      throw std::invalid_argument(std::string("Choose ") + name + " (uncertainty is allowed)");
  };
  choice("confidence", {"high", "medium", "low", "unsure"});
  choice("familiarity", {"played", "seen", "unfamiliar"});
  choice("remembersOfficial", {"yes", "no", "unsure"});
  choice("basis", {"game", "video", "memory", "unsure"});
  if (!item.at("estimate").is_null()) {
    if (!item["estimate"].is_number()) throw std::invalid_argument("Estimate must be a number or null");
    double value = item["estimate"].get<double>();
    if (!std::isfinite(value) || value < 0 || value > 20 || std::abs(value * 10 - std::round(value * 10)) > 1e-7)
      throw std::invalid_argument("Use a finite estimate in 0.1 increments, or uncertainty");
  }
  if (!item.at("tags").is_array() || item["tags"].empty() || item["tags"].size() > 6)
    throw std::invalid_argument("Choose at least one mechanism tag, including unsure");
  for (const auto &tag : item["tags"])
    if (!tag.is_string() || !std::set<std::string>{"display", "reading", "pattern", "extraction", "other", "unsure"}.count(tag.get<std::string>()))
      throw std::invalid_argument("Invalid review mechanism tag");
  for (const char *field : {"source", "notes", "window"})
    if (!item.at(field).is_string() || item[field].get<std::string>().size() > 8192)
      throw std::invalid_argument("Invalid review text");
  if (!item.at("submissionId").is_string() || item["submissionId"].get<std::string>().empty() || item["submissionId"].get<std::string>().size() > 100)
    throw std::invalid_argument("Invalid submission ID");
  json receipt;
  transaction([&] {
    int old = query("SELECT COALESCE(MAX(revision),0) AS n FROM review_answers WHERE task_id=?", {task["id"]})[0]["n"];
    if (item.at("baseRevision") != old) throw ReviewConflict("Answer was changed elsewhere; reload before resubmitting");
    execute("INSERT INTO review_answers VALUES(?,?,?,?,?)", {task["id"], old + 1, item["submissionId"], item.dump(), now()});
    receipt = {{"saved", true}, {"taskId", task["id"]}, {"revision", old + 1}, {"submissionId", item["submissionId"]}};
  });
  return receipt;
}
std::size_t Store::import_library(const fs::path &corpus, const fs::path &catalog) {
  auto constants = read_json(catalog);
  std::map<std::pair<std::string, int>, json> metadata;
  auto songlist_path = corpus / "songlist/songlist";
  if (fs::exists(songlist_path)) {
    auto songlist = read_json(songlist_path);
    for (auto &s : songlist.at("songs"))
      if (!s.value("deleted", false))
        for (auto &d : s.at("difficulties")) {
          int slot = d.at("ratingClass");
          auto title = d.value("title_localized", s.at("title_localized"));
          std::string name = title.contains("en") ? title.at("en").get<std::string>()
                                                  : title.begin().value().get<std::string>();
          std::string level =
              d.contains("rating") ? std::to_string(d.at("rating").get<int>()) : "?";
          if (d.value("ratingPlus", false))
            level += "+";
          metadata[{s.at("id").get<std::string>(), slot}] = {
              {"title", name},
              {"artist", s.value("artist", std::string())},
              {"level", level},
              {"bpmBase", s.value("bpm_base", json(nullptr))},
              {"visualContext", visual::imported(s, d)}};
        }
  }
  std::map<std::pair<std::string, int>, fs::path> paths;
  for (auto &folder : fs::directory_iterator(corpus / "songs"))
    if (folder.is_directory()) {
      auto song = folder.path().filename().string();
      if (song.rfind("dl_", 0) == 0)
        song.erase(0, 3);
      for (auto &file : fs::directory_iterator(folder.path()))
        if (file.is_regular_file() && file.path().extension() == ".aff") {
          auto stem = file.path().stem().string();
          if (stem.find("_old_") != std::string::npos)
            continue;
          auto p = stem.find_last_of('_');
          auto tail = stem.substr(p == std::string::npos ? 0 : p + 1);
          if (tail.size() == 1 && tail[0] >= '0' && tail[0] <= '4')
            paths[{song, tail[0] - '0'}] = file.path();
        }
    }
  const std::map<std::string, int> slots = {
      {"future", 2}, {"eternal", 4}, {"beyond", 3}, {"inscribed", 3}};
  std::size_t count = 0;
  for (auto &c : constants) {
    auto difficulty = c.value("difficulty", "");
    auto slot = slots.find(difficulty);
    if (slot == slots.end())
      continue;
    auto song = c.at("song_id").get<std::string>();
    auto path = paths.find({song, slot->second});
    if (path == paths.end())
      continue;
    auto item =
        json{{"id", song + ":" + difficulty}, {"song_id", song},
             {"difficulty", difficulty},      {"title", c.value("song_name", song)},
             {"path", path->second.string()}, {"official", c.value("constant", json(nullptr))}};
    auto info = metadata.find({song, slot->second});
    if (info != metadata.end())
      item.update(info->second);
    auto previous = query("SELECT metadata FROM charts WHERE id=?", {item.at("id")});
    if (!previous.empty()) {
      auto old = json::parse(previous[0].at("metadata").get<std::string>());
      if (old.contains("visualContext") && old.at("visualContext").value("source", "") == "manual")
        item["visualContext"] = old.at("visualContext");
    }
    put_chart(item);
    ++count;
  }
  return count;
}
void Store::import_state(const fs::path &root) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  exec("BEGIN IMMEDIATE");
  try {
    for (auto &entry : fs::recursive_directory_iterator(root / "models"))
      if (entry.is_regular_file() && entry.path().filename() == "model.json") {
        auto contents = read_text(entry.path());
        auto m = json::parse(contents);
        if (!m.contains("modelVersion"))
          continue;
        auto version = m.at("modelVersion");
        auto digest = sha256(contents);
        execute("INSERT OR REPLACE INTO models VALUES(?,?,?,?,?)",
                {version, digest, fs::absolute(entry.path()).string(), "legacy", m.dump()});
      }
    if (fs::exists(root / "models/active.json")) {
      auto contents = read_text(root / "models/active.json");
      execute("INSERT OR IGNORE INTO settings VALUES('legacyActiveModel',?)", {contents});
    }
    for (auto p : {root / "data/reference/calibration-feedback.json",
                   root / "data/reference/confirmed-scroll-rule.json", root / "data/reference/consensus-pairs.json"})
      if (fs::exists(p)) {
        auto contents = read_text(p), digest = sha256(contents);
        execute("INSERT OR IGNORE INTO imported_files VALUES(?,?,?)",
                {p.filename().string(), digest, contents});
      }
    exec("COMMIT");
  } catch (...) {
    exec("ROLLBACK");
    throw;
  }
}
} // namespace arcaea
