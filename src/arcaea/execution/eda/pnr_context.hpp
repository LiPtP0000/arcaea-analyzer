#pragma once
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/timeline.hpp"
#include <array>

namespace arcaea::schedule::eda::global_detail {
using judgment::Source;
using judgment::Object;
using judgment::Tick;
using judgment::Point;
using judgment::Interval;

inline constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
inline bool discrete(const Object &o){return o.kind=="tap"||o.kind=="sky";}

enum class CongestionReason : std::size_t { proximity, cooldown, hold, grant, tool, count };
class CongestionIndex {
  std::array<std::vector<Interval>,static_cast<std::size_t>(CongestionReason::count)> bands;
public:
  CongestionIndex()=default;
  CongestionIndex(const DesignSpec &,const TimelineContext &,
      const std::vector<std::vector<std::size_t>> &,
      const std::map<double,std::vector<double>> &,
      const std::vector<const judgment::ColorGroup*> &);
  unsigned risks(double begin,double end) const;
};

struct MappedPlacement {
  Point point{};
  bool dwell=false;
  std::size_t macro=std::numeric_limits<std::size_t>::max();
  std::optional<double> release;
  MappedPlacement()=default;
  MappedPlacement(Point p):point(p){}
  operator Point() const{return point;}
};
struct ArcPresenceChange {double time;std::size_t object;int delta;};
struct AuthoredArcSpan {std::size_t object;double start,latest_end;};
struct PnrContext {
  struct ToolInvocation {double begin,end;json certificate;};
  struct ToolBinding {std::size_t invocation,side;std::string finger;};
  struct DownQuota {double begin,end;std::size_t limit;bool thumb_only;};
  std::shared_ptr<const DesignSpec> design;
  std::shared_ptr<const PhraseActionGraph> graph;
  TimelineContext timeline;
  const bool mirror;
  std::vector<std::vector<MappedPlacement>> dwell;
  std::vector<std::size_t> primary_actions,mapped_order;
  std::vector<double> topology_events;
  std::vector<int> arc_color_slots;
  std::size_t arc_color_count=0;
  std::vector<nlohmann::json> source_keys;
  std::map<std::string,std::size_t> source_lookup;
  std::vector<int> source_locks;
  std::vector<int> tool_fingers;
  std::vector<std::size_t> tool_arcs;
  std::vector<ToolInvocation> tool_invocations;
  std::vector<std::vector<ToolBinding>> tool_bindings;
  std::vector<std::vector<DownQuota>> down_quotas;
  std::vector<std::vector<DownQuota>> continuous_quotas;
  std::vector<std::array<std::vector<Interval>,2>> ring_windows;
  std::vector<std::vector<std::size_t>> input_arcs, point_lock_arcs;
  std::vector<double> controller_entry_distance;
  std::vector<ArcPresenceChange> arc_presence;
  std::vector<AuthoredArcSpan> authored_arc_spans;
  std::vector<std::vector<std::size_t>> intersecting_arcs;
  std::vector<std::vector<double>> group_endings;
  std::vector<const judgment::ColorGroup*> groups_by_end;
  std::map<double,std::vector<double>> arc_starts_by_color;
  CongestionIndex congestion;
  PnrContext(std::shared_ptr<const DesignSpec>,std::shared_ptr<const PhraseActionGraph>,bool index_congestion);
  std::vector<bool> witnessed_tools(const TimelinePrefixFacts &,const std::vector<TimelineContact> &) const;
  json witnessed_certificates(const std::vector<bool> &) const;
  bool tool_exempts(const TimelineArcObservation &,const std::vector<bool> &) const;
};
bool required_multifinger(const json &proof);
std::vector<Interval> coarse_windows(const Source &,const Necessity &,
    const std::map<std::string,std::size_t> &,const std::vector<std::vector<std::size_t>> &);
}
