#pragma once
#include "arcaea/execution/eda/pnr_proposals.hpp"
#include "arcaea/execution/eda/pnr_cost.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include <algorithm>
#include <cstdint>
#include <exception>
#include <tuple>

namespace arcaea::schedule::eda::global_detail {
using namespace eda::layout_detail;
inline constexpr std::size_t maximum_schedule_probes=4*1024*1024;
struct ScheduleProbeLimit:std::exception {
  bool deadline;
  explicit ScheduleProbeLimit(bool exhausted):deadline(exhausted){}
  const char *what() const noexcept override{return "PnR optional probe budget exhausted";}
};
const std::vector<int> &generation_order();
// One physical down/up episode and its assigned obligations. Clock and
// placement variants share this key but keep their own causal replay state.
using EpisodeTopology=std::tuple<int,std::optional<std::size_t>,bool,
                                 std::array<std::size_t,3>,std::vector<std::size_t>,
                                 std::vector<std::size_t>>;
struct Trace {
  Contact contact;
  std::shared_ptr<const Trace> previous;
  // Only the native representation of this finalized episode is memoized.
  // Its ordinal ID is chosen separately for each chronological replay.
  mutable std::unique_ptr<const TimelineContact> replay_contact;
  double max_end=0;
  double latest_auxiliary_up=-std::numeric_limits<double>::infinity();
  std::size_t causal_id=0,topology_id=0,duty_exchanges=0;
  std::array<int,3> extra_counts{};
};
enum class BeamPool { Shared, Conservative, Exchange };
struct Finalized {double start,end;Point point;};
struct HiddenHoldCover {
  std::size_t hold=0;
  std::vector<std::size_t> hidden_ticks;
  double verify_horizon=0;
  std::size_t next_tick=0;
  bool failed=false;
  bool verified=false;
};
struct HoldTail {
  std::size_t hold=0;
  std::vector<std::size_t> ticks;
  double earliest=0,end=0;
  Point point{};
};
struct State {
  std::array<std::optional<Contact>,finger_count> active;
  std::shared_ptr<const Trace> trace;
  std::array<double,finger_count> last_press=initial_clocks();
  std::array<double,finger_count> nominal_press=initial_clocks();
  std::array<std::optional<Finalized>,finger_count> finalized;
  double closed_work=0,physical_work=0;
  double closed_speed_excess=0,speed_excess=0;
  double closed_posture=0,posture=0;
  mutable std::optional<double> index_thumb_order;
  double cost=0;int unsafe_lifts=0;int unresolved=0;std::vector<std::size_t> missing;
  std::size_t prefix_errors=0;
  std::size_t fixed_prefix_errors=0;
  std::size_t prefix_retained_judgments_missing=0;
  std::size_t prefix_hand_events=0;
  bool prefix_tail_judged=false;
  std::size_t wrong_hand_touches=0,closed_wrong_hand_touches=0;
  std::size_t closed_endpoint_down_risks=0;
  double future_risk=0,acquisition_risk=0;
  std::size_t replay_identity_class=0;
  std::shared_ptr<const TimelineReplayState> replay_checkpoint,entry_checkpoint;
  std::vector<HiddenHoldCover> hidden_holds;
  std::vector<HoldTail> hold_tails;
  json adopted_templates=json::array();
  std::size_t dye_history=0;
  bool used_dwell=false;
  BeamPool pool=BeamPool::Shared;
  // Source indices are dense. Store exact press history in packed words so
  // branching an episode does not allocate a tree node for every prior down.
  std::vector<std::uint64_t> covered_press;
  bool covered(std::size_t source) const {
    const auto word=source/64;
    return word<covered_press.size()&&(covered_press[word]&(std::uint64_t{1}<<(source%64)));
  }
  void record_press(std::size_t source){
    const auto word=source/64;
    if(word>=covered_press.size())covered_press.resize(word+1);
    covered_press[word]|=std::uint64_t{1}<<(source%64);
  }
  std::map<std::size_t,double> started_hold_times;
};
struct NotesContinuation final:PhraseContinuation {
  State state;
  std::shared_ptr<const DesignSpec> owner;
  std::shared_ptr<const PhraseActionGraph> graph;
  std::size_t phrase=0;
  std::shared_ptr<const TimelineReplayState> template_entry_checkpoint;
  json motion=json::object();
  std::set<std::string> missed_duties;
  std::multiset<std::string> defects;
};
struct WorkMetric {double work=0,speed_excess=0;};
using WorkKey=std::tuple<int,double,double,bool,Point,Point,std::vector<std::size_t>,std::vector<std::size_t>,std::optional<std::size_t>,double,
                         bool,double,double,Point,std::shared_ptr<const TimelineContact>,double>;
struct WorkCache {
  struct FrozenGeometry {std::shared_ptr<const TimelineContact> canonical;std::size_t id;};
  struct ShapeLess {
    bool operator()(const std::pair<std::shared_ptr<const TimelineContact>,double> &a,
                    const std::pair<std::shared_ptr<const TimelineContact>,double> &b) const {
      const auto first=std::tie(a.first->start,a.first->end,a.second),second=std::tie(b.first->start,b.first->end,b.second);
      if(first!=second)return first<second;
      const auto &x=a.first->path,&y=b.first->path;
      return std::lexicographical_compare(x.begin(),x.end(),y.begin(),y.end(),
        [](const auto &u,const auto &v){return std::tie(u.time,u.point)<std::tie(v.time,v.point);});
    }
  };
  using FrozenShape=std::pair<std::shared_ptr<const TimelineContact>,double>;
  std::map<FrozenShape,FrozenGeometry> frozen_geometry;
  std::map<FrozenShape,FrozenGeometry,ShapeLess> frozen_shapes;
  std::size_t next_frozen_shape=1;
  std::map<std::tuple<WorkKey,double,std::size_t>,std::vector<Contact>> continuations;
  std::map<WorkKey,WorkMetric> entries;
  std::map<WorkKey,std::size_t> hand_touches;
  std::map<WorkKey,std::size_t> endpoint_down_risks;
  std::map<std::pair<std::size_t,WorkKey>,std::size_t> causal_states;
  std::map<std::pair<std::size_t,EpisodeTopology>,std::size_t> topologies;
  std::size_t next_causal_id=1,next_topology_id=1;
  bool state_aware=false,joint=false,diverse_beam=false;
  bool rank_posture=false;
  std::vector<bool> low_under_sky;
  std::vector<std::vector<std::size_t>> coupled_peers;
  bool mirror;
  const PnrContext &preparation;
  std::vector<int> fingers;
  std::array<std::size_t,finger_count> finger_preference{};
  std::vector<unsigned char> seen_arc_colors;
  explicit WorkCache(const PnrContext &p):mirror(p.mirror),preparation(p),fingers(generation_order()),
      seen_arc_colors(p.arc_color_count){
    for(std::size_t i=0;i<fingers.size();++i){
      auto &f=fingers[i];
      if(mirror)f^=1;
      finger_preference[f]=i;
    }
  }
  const FrozenGeometry &geometry(const Contact &c){
    auto key=std::make_pair(c.frozen_route,c.frozen_through);
    auto found=frozen_geometry.find(key);if(found!=frozen_geometry.end())return found->second;
    if(frozen_geometry.size()>=512){frozen_geometry.clear();frozen_shapes.clear();}
    auto [interned,inserted]=frozen_shapes.emplace(key,FrozenGeometry{c.frozen_route,next_frozen_shape});
    if(inserted)++next_frozen_shape;
    return frozen_geometry.emplace(std::move(key),interned->second).first->second;
  }
  std::array<std::size_t,3> episode_phase(const Contact &c) const {
    if(!diverse_beam)return {};
    const auto &topology_events=preparation.topology_events;
    auto clock=[&](double time){
      auto it=std::lower_bound(topology_events.begin(),topology_events.end(),time-eps);
      return 2*std::size_t(it-topology_events.begin())+(it!=topology_events.end()&&*it<=time+eps);
    };
    return {clock(c.start),clock(c.end),clock(c.entry_return)};
  }
};
struct NoteDomain {
  const PnrContext *preparation;
  const PhraseMacro *phrase;
  std::vector<std::shared_ptr<const NotesContinuation>> entries;
  std::vector<PhraseAlternative> rows;
  std::vector<State> prepared;
  bool skip_notes=false,templated=false;
  std::optional<std::set<int>> window_fingers;
  std::vector<std::size_t> retained_judgments;
};

extern thread_local PnrBudget *mapped_budget;
extern thread_local NoteDomain *note_domain;
void rank(const Source &,WorkCache &,State &);
void append(const Source &,WorkCache &,State &,Contact);
std::vector<Contact> contacts(const State &,bool mirror);
void search_with_proposals(const Source &,const json &,int mode,const Necessity &);
}
