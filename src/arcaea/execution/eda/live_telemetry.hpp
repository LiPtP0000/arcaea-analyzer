#pragma once

#include "arcaea/common/types.hpp"

#include <chrono>
#include <cstddef>
#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace arcaea::schedule::eda {

struct LiveTelemetryState {
  std::string path;
  std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point last_flush{};
  std::size_t seq = 0;

  std::string profile = "mapped-release";
  std::string profile_label = "蛇简化";
  int attempt_index = 1;
  int attempt_total = 1;

  std::string strategy;
  std::string strategy_label;

  std::string stage = "prepare";
  std::string stage_label = "准备中";
  std::string substage;
  std::string candidate;
  std::string action;

  std::optional<std::pair<double, double>> window_ms;
  std::size_t phrase = 0;
  std::size_t total_phrases = 0;
  std::size_t note_index = 0;
  std::size_t total_notes = 0;
  int defects = -1;
  int yellow_regions = -1;
  std::size_t committed = 0;

  struct RecentOp {
    double elapsed_sec = 0.0;
    std::string stage;
    std::string op;
    bool accepted = false;
  };
  std::deque<RecentOp> recent_ops;
};

class LiveTelemetryScope {
public:
  explicit LiveTelemetryScope(std::string path);
  ~LiveTelemetryScope();
  LiveTelemetryScope(const LiveTelemetryScope &) = delete;
  LiveTelemetryScope &operator=(const LiveTelemetryScope &) = delete;

private:
  LiveTelemetryState *previous_ = nullptr;
  std::optional<LiveTelemetryState> owned_;
};

bool live_telemetry_enabled();

std::string live_profile_label(std::string_view profile);
std::string live_strategy_label(std::string_view strategy);
std::string live_operation_label(std::string_view operation);
std::string live_defect_label(std::string_view defect);
std::string live_note_kind_label(std::string_view kind);
std::string live_finger_label(std::string_view finger);

// Summarize concrete physical contact/component mutations between two layouts.
std::string describe_layout_delta(const json &before, const json &after);

void live_set_profile(std::string_view profile, int attempt_index, int attempt_total);
void live_set_strategy(std::string_view strategy);
void live_set_stage(std::string_view stage, std::string_view stage_label,
                    std::string_view substage = "", std::string_view action = "");
void live_set_phrase(std::size_t phrase_index_1based, std::size_t total_phrases,
                     std::size_t notes, double begin_ms, double end_ms,
                     std::string_view substage, std::string_view action);
void live_set_note_progress(std::size_t note_index_1based, std::size_t total_notes,
                            std::string_view object_id, std::string_view kind,
                            double time_ms, std::size_t beam_size);
void live_report_move(std::string_view substage, std::string_view candidate,
                      std::string_view action, bool force = false,
                      std::optional<std::pair<double, double>> window_ms = std::nullopt,
                      int defects = -1, int yellow_regions = -1,
                      std::optional<bool> record_accepted = std::nullopt);
void live_update_counts(int defects, int yellow_regions);
void live_flush(bool force = true);

} // namespace arcaea::schedule::eda
