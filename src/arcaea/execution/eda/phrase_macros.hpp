#pragma once
#include "arcaea/execution/eda/global_pnr.hpp"
#include <map>
#include <optional>

namespace arcaea::schedule::eda {
enum class PhraseTransform { Identity, Mirror };
inline const char *phrase_transform_name(PhraseTransform transform){
  return transform==PhraseTransform::Mirror?"mirror":"identity";
}
struct PhraseAssociation {
  std::size_t source=0;
  PhraseTransform transform=PhraseTransform::Identity;
  double shift=0;
  std::map<std::size_t,std::size_t> notes;
};
// Musical Macro above the four RegionMacro action primitives. A Note has
// exactly one owner; a crossing Arc/Hold is a state reference in later blocks.
struct PhraseMacro {
  std::size_t id=0;
  double begin=0,end=0,start_bar=0;
  int bars=4;
  std::vector<std::size_t> notes,ticks,incoming_carry,outgoing_carry;
  std::optional<std::size_t> mirror_of;
  std::map<std::size_t,std::size_t> mirror_notes;
  double mirror_clock_shift=0;
  std::optional<PhraseAssociation> reuse;
};
struct PhrasePartitionOptions {
  int target_bars=4,maximum_bars=16;
  std::size_t partition_beam=8,preferred_note_limit=160;
};
struct PhrasePartition {
  std::shared_ptr<const DesignSpec> design;
  std::vector<PhraseMacro> macros;
  json musical_grid,selection;
  json describe() const;
};
PhrasePartition partition_phrases(const DesignSpec &,const PhrasePartitionOptions &options={});
// Whole-Note choices keep the original action IDs. A shared Dwell may also
// supply a proposal for the subset of its Sources owned by one Macro.
struct PhraseActionGraph {
  std::shared_ptr<const MacroGraph> whole_note_actions;
};
std::shared_ptr<const PhraseActionGraph> project_phrase_actions(
    const PhrasePartition &,const MacroGraph &);
// AFF bijection supplies a physical candidate only. Boundary/context and
// native admission remain the receiver's responsibility.
std::optional<json> mirror_phrase_candidate(const PhrasePartition &,
    const PhraseMacro &target,const json &original_prefix);
std::optional<json> transform_phrase_candidate(const PhrasePartition &,
    const PhraseMacro &target,const json &original_prefix);
struct PhraseContinuation { virtual ~PhraseContinuation()=default; };
struct PhraseAlternative {
  LayoutSeed layout;
  std::shared_ptr<const PhraseContinuation> continuation;
  json boundary;
  std::size_t missed=0,errors=0;
  bool complete=false;
};
using PhraseFrontier=std::vector<PhraseAlternative>;
struct PhraseTemplate {
  std::size_t source;
  json contacts;
};
using PhraseCarryover=std::map<std::size_t,PhraseTemplate>;
struct PhraseSearchContext;
struct PreparedGlobalPnr {
  PhrasePartition partition;
  std::shared_ptr<const PhraseSearchContext> context;
};
PreparedGlobalPnr prepare_global_pnr(const DesignSpec &,const json &settings,bool for_eco=true);
json run_global_pnr(const PreparedGlobalPnr &,const json &,int mode,json *draft,
    std::chrono::steady_clock::time_point *draft_ready=nullptr,const PhraseCarryover *carryover=nullptr);
std::shared_ptr<const PhraseSearchContext> prepare_phrase_search(
    std::shared_ptr<const DesignSpec>,std::shared_ptr<const PhraseActionGraph>,bool congestion=false);
PhraseFrontier advance_phrase_frontier(const PhraseSearchContext &,const PhraseMacro &,
    const PhraseFrontier &,PnrBudget &,const json &settings);
PhraseFrontier replay_phrase_template(const PhraseSearchContext &,const PhrasePartition &,
    const PhraseMacro &,const PhraseTemplate &,const PhraseFrontier &,PnrBudget &,const json &settings);
LayoutSeed search_phrase_layout(const DesignSpec &,const PhrasePartition &,
    std::shared_ptr<const PhraseActionGraph>,PnrBudget &,
    const json &settings=json::object(),std::chrono::steady_clock::time_point *draft_ready=nullptr,
    std::shared_ptr<const PhraseSearchContext> *shared_search=nullptr);
LayoutSeed search_phrase_layout(const PreparedGlobalPnr &,PnrBudget &,const json &settings,
    std::chrono::steady_clock::time_point *draft_ready,const PhraseCarryover *carryover);
}
