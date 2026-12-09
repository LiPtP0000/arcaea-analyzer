#include "arcaea/execution/eda/live_telemetry.hpp"

#include "arcaea/execution/work_budget.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <unistd.h>
#include <vector>

namespace arcaea::schedule::eda {
namespace {

thread_local LiveTelemetryState *current_telemetry = nullptr;

std::string fmt_sec(double ms) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(2) << (ms / 1000.0) << "s";
  return out.str();
}

std::string fmt_ms_delta(double delta) {
  std::ostringstream out;
  if (delta >= 0) out << "+";
  out << std::fixed << std::setprecision(0) << delta << "ms";
  return out.str();
}

std::string fmt_num2(double v) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(2) << v;
  return out.str();
}

std::string short_contact_id(const std::string &id) {
  std::string out = id;
  if (out.rfind("contact-", 0) == 0) out = "C" + out.substr(8);
  else if (out.rfind("eco-pnr-", 0) == 0) out = "E-" + out.substr(8);
  const auto replace_all = [&](std::string_view from, std::string_view to) {
    std::size_t pos = 0;
    while ((pos = out.find(from, pos)) != std::string::npos) {
      out.replace(pos, from.size(), to);
      pos += to.size();
    }
  };
  replace_all("/authorized-down", "/授权");
  replace_all("/alternate", "/备选");
  if (out.size() > 20) out = out.substr(0, 17) + "...";
  return out;
}

double path_max_shift(const json &before_path, const json &after_path) {
  if (!before_path.is_array() || !after_path.is_array() || before_path.empty() || after_path.empty())
    return 0.0;
  double max_d = 0.0;
  const std::size_t n = std::min(before_path.size(), after_path.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto &p0 = before_path[i].at("point");
    const auto &p1 = after_path[i].at("point");
    const double dx = p1[0].get<double>() - p0[0].get<double>();
    const double dy = p1[1].get<double>() - p0[1].get<double>();
    max_d = std::max(max_d, std::hypot(dx, dy));
  }
  const auto &b_last = before_path.back().at("point");
  const auto &a_last = after_path.back().at("point");
  max_d = std::max(max_d, std::hypot(a_last[0].get<double>() - b_last[0].get<double>(),
                                     a_last[1].get<double>() - b_last[1].get<double>()));
  return max_d;
}

void write_state(LiveTelemetryState &st, bool force) {
  const auto now = std::chrono::steady_clock::now();
  if (!force && st.seq > 0) {
    const auto since_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - st.last_flush).count();
    if (since_ms < 150) return;
  }
  st.last_flush = now;
  ++st.seq;
  const double elapsed = std::chrono::duration<double>(now - st.started).count();

  json recent = json::array();
  for (const auto &item : st.recent_ops) {
    recent.push_back({
        {"t", std::round(item.elapsed_sec * 10.0) / 10.0},
        {"stage", item.stage},
        {"op", item.op},
        {"accepted", item.accepted},
    });
  }

  json payload = {
      {"format", "live-solver-status/1"},
      {"pid", static_cast<long>(::getpid())},
      {"seq", st.seq},
      {"elapsedSec", std::round(elapsed * 10.0) / 10.0},
      {"profile", st.profile},
      {"profileLabel", st.profile_label},
      {"attemptIndex", st.attempt_index},
      {"attemptTotal", st.attempt_total},
      {"strategy", st.strategy},
      {"strategyLabel", st.strategy_label},
      {"stage", st.stage},
      {"stageLabel", st.stage_label},
      {"substage", st.substage},
      {"candidate", st.candidate},
      {"action", st.action},
      {"phrase", st.phrase},
      {"totalPhrases", st.total_phrases},
      {"noteIndex", st.note_index},
      {"totalNotes", st.total_notes},
      {"defects", st.defects},
      {"yellowRegions", st.yellow_regions},
      {"committed", st.committed},
      {"replayChecks", work_usage.replayChecks},
      {"maxReplayChecks", work_limits.replayChecks},
      {"probeChecks", work_usage.probeChecks},
      {"recentOps", std::move(recent)},
  };
  if (st.window_ms) {
    payload["windowMs"] = {st.window_ms->first, st.window_ms->second};
  }

  const std::string tmp = st.path + ".tmp";
  try {
    std::ofstream stream(tmp, std::ios::out | std::ios::trunc);
    if (!stream) return;
    stream << payload.dump();
    stream.flush();
    stream.close();
    if (stream) std::rename(tmp.c_str(), st.path.c_str());
  } catch (...) {
    // Telemetry is strictly best-effort and must never fail a solve.
  }
}

} // namespace

LiveTelemetryScope::LiveTelemetryScope(std::string path) : previous_(current_telemetry) {
  if (!path.empty()) {
    owned_.emplace();
    owned_->path = std::move(path);
    owned_->started = std::chrono::steady_clock::now();
    current_telemetry = &*owned_;
    write_state(*owned_, true);
  }
}

LiveTelemetryScope::~LiveTelemetryScope() {
  current_telemetry = previous_;
}

bool live_telemetry_enabled() {
  return current_telemetry != nullptr;
}

std::string live_profile_label(std::string_view profile) {
  if (profile == "mapped-release") return "蛇简化";
  if (profile == "source-end") return "蛇保持";
  if (profile == "incumbent-causal-repair") return "修复 I";
  if (profile == "local-portfolio") return "多策略重搜I";
  if (profile == "portfolio-causal-repair") return "修复II";
  if (profile == "alternate-release-portfolio") return "多策略重搜II";
  if (profile == "alternate-causal-repair") return "修复III";
  if (profile == "local-residual-repair") return "残留缺陷修复";
  if (profile == "local-residual-polish") return "残留运动精修";
  if (profile == "without-low-carrier") return "不启用可选低位拇指承载";
  return std::string(profile);
}

std::string live_strategy_label(std::string_view strategy) {
  if (strategy == "two-index") return "双指";
  if (strategy == "aff-required-segmented") return "AFF多指分区";
  if (strategy == "phrase-scoped-capacity") return "乐句多指配额";
  if (strategy == "tool-scoped") return "工具授权多指";
  return std::string(strategy);
}

std::string live_operation_label(std::string_view op) {
  if (op == "native-duty-window-fit") return "职责时窗拟合";
  if (op == "macro-hold-tail-release-to-base") return "长条尾部移交主指";
  if (op == "macro-crossing-arc-native-band") return "交叉蛇原生带重排";
  if (op == "native-region-trajectory-simplification") return "区域轨迹简化";
  if (op == "native-base-speed-repair") return "主指超速修补";
  if (op == "native-discrete-air-transfer") return "离散空中移指优化";
  if (op == "native-motion-jump-smooth") return "接触内跳变平滑";
  if (op == "native-free-transfer-swap-or-trim") return "自由移指换手/截短";
  if (op == "native-hold-air-entry") return "长条空中入指调整";
  if (op == "native-speed-repair-idle-approach") return "借用空闲段缓速逼近";
  if (op == "native-motion-gap-split") return "运动断口切分";
  if (op == "live-alternate-window") return "跨候选窗口移植";
  if (op == "trajectory-refinement") return "轨迹精修";
  if (op == "motion-idle-tail") return "空闲尾段裁剪";
  if (op == "motion-discrete-retiming") return "离散打击重定时";
  if (op == "retime-redundant-arc-visit") return "提前离指并延后弧接触";
  if (op == "free-transfer-duty-reassignment") return "自由移指职责重配";
  if (op == "motion-free-transfer-endpoint") return "自由移指端点微调";
  if (op == "motion-local-chord") return "局部双押运动重排";
  if (op == "hold-position-within-same-hand-span") return "同手跨度长条挪位";
  if (op == "hold-and-arc-visits") return "长条与蛇访问重排";
  if (op == "arc-visit-and-color-reentry") return "蛇访问与染色重入";
  if (op == "native-causal-repair") return "原生因果缺陷修补";
  if (op == "continuous-thumb-pair") return "双拇指连续接管";
  if (op == "constrained-motion-contraction") return "约束运动收缩";
  if (op == "window-pnr") return "局部窗口重排(PnR)";
  if (op == "macro-paired-responsibility-fit") return "成对职责拟合";
  if (op == "macro-responsibility-split-and-fit") return "职责切分拟合";
  if (op == "macro-discrete-retime") return "离散节拍微调";
  if (op == "macro-knot-retime") return "拐点重定时";
  if (op == "macro-tail-release") return "尾部提前释放";
  if (op == "round-native-reversals") return "急折返拐点圆滑";
  return std::string(op);
}

std::string live_defect_label(std::string_view defect) {
  if (defect == "E001") return "E001漏判";
  if (defect == "E005") return "E005同指重叠";
  if (defect == "E006") return "E006红弧/错色";
  if (defect == "E007") return "E007换手违规";
  if (defect == "finger-authorization") return "辅指越权(Scope)";
  if (defect == "dye-ambiguity") return "染色歧义";
  if (defect == "dye-cascade") return "染色连锁";
  if (defect == "missing-down") return "缺按下事件";
  if (defect == "motion-yellow") return "运动黄区";
  if (defect == "macro-red") return "红线集群";
  return std::string(defect);
}

std::string live_note_kind_label(std::string_view kind) {
  if (kind == "tap") return "地键";
  if (kind == "sky") return "天键";
  if (kind == "hold") return "长条";
  if (kind == "arc") return "音弧";
  return std::string(kind);
}

std::string live_finger_label(std::string_view finger) {
  if (finger == "L.index") return "左食指";
  if (finger == "R.index") return "右食指";
  if (finger == "L.middle") return "左中指";
  if (finger == "R.middle") return "右中指";
  if (finger == "L.thumb") return "左拇指";
  if (finger == "R.thumb") return "右拇指";
  if (finger == "L.ring") return "左无名指";
  if (finger == "R.ring") return "右无名指";
  return std::string(finger);
}

std::string describe_layout_delta(const json &before, const json &after) {
  if (!before.contains("contacts") || !after.contains("contacts") ||
      !before.at("contacts").is_array() || !after.at("contacts").is_array()) {
    return "调整局部布局";
  }
  std::map<std::string, const json *> old_map, new_map;
  for (const auto &c : before.at("contacts")) old_map[c.at("id").get<std::string>()] = &c;
  for (const auto &c : after.at("contacts")) new_map[c.at("id").get<std::string>()] = &c;

  std::vector<std::string> pieces;
  std::size_t total_changed = 0;

  // 1. Removed contacts
  for (const auto &[id, old_c] : old_map) {
    if (new_map.count(id)) continue;
    ++total_changed;
    if (pieces.size() < 2) {
      pieces.push_back("移除" + short_contact_id(id) + "[" +
                       live_finger_label(old_c->at("finger").get<std::string>()) + "@" +
                       fmt_sec(old_c->at("startMs").get<double>()) + "]");
    }
  }
  // 2. Added contacts
  for (const auto &[id, new_c] : new_map) {
    if (old_map.count(id)) continue;
    ++total_changed;
    if (pieces.size() < 2) {
      pieces.push_back("新增" + short_contact_id(id) + "[" +
                       live_finger_label(new_c->at("finger").get<std::string>()) + "@" +
                       fmt_sec(new_c->at("startMs").get<double>()) + "]");
    }
  }
  // 3. Modified contacts
  for (const auto &[id, new_c] : new_map) {
    const auto it = old_map.find(id);
    if (it == old_map.end()) continue;
    const auto &old_c = *it->second;
    if (old_c == *new_c) continue;
    ++total_changed;
    if (pieces.size() >= 2) continue;

    const std::string f0 = old_c.at("finger").get<std::string>();
    const std::string f1 = new_c->at("finger").get<std::string>();
    const double s0 = old_c.at("startMs").get<double>();
    const double e0 = old_c.at("endMs").get<double>();
    const double s1 = new_c->at("startMs").get<double>();
    const double e1 = new_c->at("endMs").get<double>();
    const double ds = s1 - s0;
    const double de = e1 - e0;
    const auto &p0 = old_c.at("path");
    const auto &p1 = new_c->at("path");
    const double shift = path_max_shift(p0, p1);

    std::string detail;
    if (f0 != f1) {
      detail = "换指" + short_contact_id(id) + "(" + live_finger_label(f0) + "→" +
               live_finger_label(f1) + "@" + fmt_sec(s1) + ")";
    } else {
      std::vector<std::string> mods;
      if (std::abs(ds) >= 0.5) mods.push_back("起" + fmt_ms_delta(ds));
      if (std::abs(de) >= 0.5) mods.push_back("止" + fmt_ms_delta(de));
      if (shift >= 0.005) mods.push_back("位移Δ" + fmt_num2(shift));
      else if (p0.size() != p1.size())
        mods.push_back("拐点" + std::to_string(p0.size()) + "→" + std::to_string(p1.size()));
      else if (p0 != p1)
        mods.push_back("路径微调");
      if (mods.empty()) mods.push_back("职责更新");
      std::string joined;
      for (std::size_t i = 0; i < mods.size(); ++i) {
        if (i) joined += ",";
        joined += mods[i];
      }
      detail = "移动" + short_contact_id(id) + "[" + live_finger_label(f1) + "@" +
               fmt_sec(s1) + "](" + joined + ")";
    }
    pieces.push_back(std::move(detail));
  }

  if (total_changed == 0) return "未改动物件";
  std::string out;
  for (std::size_t i = 0; i < pieces.size(); ++i) {
    if (i) out += "; ";
    out += pieces[i];
  }
  if (total_changed > pieces.size()) {
    out += " 等" + std::to_string(total_changed) + "个接触部件";
  }
  return out;
}

void live_set_profile(std::string_view profile, int attempt_index, int attempt_total) {
  auto *st = current_telemetry;
  if (!st) return;
  st->profile = std::string(profile);
  st->profile_label = live_profile_label(profile);
  st->attempt_index = attempt_index;
  st->attempt_total = attempt_total;
  st->phrase = 0;
  st->total_phrases = 0;
  st->note_index = 0;
  st->total_notes = 0;
  st->defects = -1;
  st->yellow_regions = -1;
  st->window_ms.reset();
  st->candidate = st->profile_label;
  st->action = "启动" + st->profile_label + " (" + std::to_string(attempt_index) + "/" +
               std::to_string(attempt_total) + ")";
  write_state(*st, true);
}

void live_set_strategy(std::string_view strategy) {
  auto *st = current_telemetry;
  if (!st) return;
  st->strategy = std::string(strategy);
  st->strategy_label = live_strategy_label(strategy);
  write_state(*st, true);
}

void live_set_stage(std::string_view stage, std::string_view stage_label,
                    std::string_view substage, std::string_view action) {
  auto *st = current_telemetry;
  if (!st) return;
  st->stage = std::string(stage);
  st->stage_label = std::string(stage_label);
  if (!substage.empty()) st->substage = std::string(substage);
  else st->substage.clear();
  if (!action.empty()) st->action = std::string(action);
  write_state(*st, true);
}

void live_set_phrase(std::size_t phrase_index_1based, std::size_t total_phrases,
                     std::size_t notes, double begin_ms, double end_ms,
                     std::string_view substage, std::string_view action) {
  auto *st = current_telemetry;
  if (!st) return;
  st->phrase = phrase_index_1based;
  st->total_phrases = total_phrases;
  st->note_index = 0;
  st->total_notes = notes;
  st->window_ms = std::make_pair(begin_ms, end_ms);
  st->substage = std::string(substage);
  st->action = std::string(action);
  write_state(*st, false);
}

void live_set_note_progress(std::size_t note_index_1based, std::size_t total_notes,
                            std::string_view object_id, std::string_view kind,
                            double time_ms, std::size_t beam_size) {
  auto *st = current_telemetry;
  if (!st) return;
  // Fast throttle before formatting strings!
  const auto now = std::chrono::steady_clock::now();
  if (st->seq > 0) {
    const auto since_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - st->last_flush).count();
    if (since_ms < 180) return;
  }
  st->note_index = note_index_1based;
  st->total_notes = total_notes;
  std::ostringstream oss;
  oss << "放置" << live_note_kind_label(kind) << " " << object_id << " @" << fmt_sec(time_ms)
      << " (" << note_index_1based << "/" << total_notes << ", 束状态=" << beam_size << ")";
  st->action = oss.str();
  write_state(*st, true);
}

void live_report_move(std::string_view substage, std::string_view candidate,
                      std::string_view action, bool force,
                      std::optional<std::pair<double, double>> window_ms,
                      int defects, int yellow_regions,
                      std::optional<bool> record_accepted) {
  auto *st = current_telemetry;
  if (!st) return;
  if (!substage.empty()) st->substage = std::string(substage);
  if (!candidate.empty()) st->candidate = std::string(candidate);
  if (!action.empty()) st->action = std::string(action);
  if (window_ms) st->window_ms = window_ms;
  if (defects >= 0) st->defects = defects;
  if (yellow_regions >= 0) st->yellow_regions = yellow_regions;
  if (record_accepted) {
    if (*record_accepted) ++st->committed;
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - st->started).count();
    st->recent_ops.push_back({elapsed, st->stage_label, st->action, *record_accepted});
    while (st->recent_ops.size() > 5) st->recent_ops.pop_front();
  }
  write_state(*st, force || (record_accepted && *record_accepted));
}

void live_update_counts(int defects, int yellow_regions) {
  auto *st = current_telemetry;
  if (!st) return;
  if (defects >= 0) st->defects = defects;
  if (yellow_regions >= 0) st->yellow_regions = yellow_regions;
  write_state(*st, false);
}

void live_flush(bool force) {
  auto *st = current_telemetry;
  if (!st) return;
  write_state(*st, force);
}

} // namespace arcaea::schedule::eda
