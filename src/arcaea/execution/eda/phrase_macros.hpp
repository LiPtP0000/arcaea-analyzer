#pragma once
#include "arcaea/execution/eda/global_pnr.hpp"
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
// Global action IDs remain stable across independently owned worker Sources.
// An action's scoring/input footprint belongs to one execution domain; crossing
// authored Notes are references to the original owner, never duplicated Notes.
struct PhraseActionGraph {
  MacroGraph graph;
  std::shared_ptr<const MacroGraph> whole_note_actions;
  std::vector<std::vector<std::size_t>> actions;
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
std::vector<PhraseAlternative> search_phrase(const DesignSpec &,
    std::shared_ptr<const PhraseActionGraph>,const PhraseMacro &,
    std::shared_ptr<const PhraseContinuation> entry,PnrBudget &,
    const json &settings=json::object());
std::vector<PhraseAlternative> search_phrase_notes(const DesignSpec &,
    std::shared_ptr<const PhraseActionGraph>,const PhraseMacro &,
    std::shared_ptr<const PhraseContinuation> entry,PnrBudget &,
    const json &settings=json::object());
struct PhraseJob {
  PhraseMacro phrase;
  std::shared_ptr<const PhraseContinuation> entry;
  using Interiors=std::vector<PhraseAlternative>;
  std::shared_ptr<const Interiors> precomputed;
  std::shared_ptr<const PhrasePartition> reuse_partition;
  std::shared_ptr<const Interiors> reuse_from;
  PhraseJob(PhraseMacro p,std::shared_ptr<const PhraseContinuation> e={},std::shared_ptr<const Interiors> cached={}):
    phrase(std::move(p)),entry(std::move(e)),precomputed(std::move(cached)){}
};
std::vector<PhraseAlternative> derive_phrase_template(const DesignSpec &,
    std::shared_ptr<const PhraseActionGraph>,const PhraseJob &,PnrBudget &,
    const json &settings=json::object());
std::vector<PhraseAlternative> reuse_phrase_notes(const DesignSpec &,
    std::shared_ptr<const PhraseActionGraph>,const PhraseJob &,PnrBudget &,
    const json &settings=json::object());
struct PhraseBatch {
  std::vector<std::vector<PhraseAlternative>> results;
  json execution;
};
// This is the sole level of native worker parallelism. The caller batches
// either different musical Macros or different entry rows of one Macro;
// inner search never starts a nested pool.
PhraseBatch search_phrase_jobs(const DesignSpec &,
    std::shared_ptr<const PhraseActionGraph>,const std::vector<PhraseJob> &,
    PnrBudget &,const json &settings=json::object());
LayoutSeed search_phrase_layout(const DesignSpec &,const PhrasePartition &,
    std::shared_ptr<const PhraseActionGraph>,PnrBudget &,
    const json &settings=json::object());
}
