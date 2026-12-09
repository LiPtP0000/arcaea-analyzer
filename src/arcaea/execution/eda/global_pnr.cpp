#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/pnr_beam.hpp"
#include "arcaea/execution/eda/pnr_cost.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/planning_budget.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/route_edits.hpp"
#include "arcaea/execution/work_budget.hpp"
#include <algorithm>
#include <cmath>

namespace arcaea::schedule::eda::global_detail {
using namespace eda::layout_detail;
std::size_t constraint_errors(const json &report){
  return report.at("issues").size()+report.at("sourceIssues").size()+
         report.at("timelineAudit").at("ambiguities").size();
}
static json first_unmet_certificate(const Necessity &necessity,const json &report) {
  std::set<std::string> consumed;
  for(const auto &down:report.at("timelineAudit").at("physicalInputConsumptions"))
    consumed.insert(down.at("source"));
  json first=nullptr;
  for(const auto &proof:necessity.certificates){
    if(!required_multifinger(proof)||(first.is_object()&&first.at("startMs")<=proof.at("startMs")))continue;
    json missing=json::array(),issues=json::array();
    for(const auto &id:proof.at("downSources"))if(!consumed.count(id))missing.push_back(id);
    for(const auto &issue:report.at("issues")){
      if(issue.at("endMs")<proof.at("startMs")||issue.at("startMs")>proof.at("endMs"))continue;
      const auto &sources=proof.at("sources");
      for(const auto &id:issue.at("sources"))if(std::find(sources.begin(),sources.end(),id)!=sources.end()){
        issues.push_back(issue);break;
      }
    }
    if(!missing.empty()||!issues.empty())
      first={{"certificate",proof.at("id")},{"startMs",proof.at("startMs")},{"endMs",proof.at("endMs")},
        {"sources",proof.at("sources")},{"missingDownSources",missing},{"issues",issues}};
  }
  return first;
}

// Merge overlapping obligations before adding preparation space. A window
// changes lookahead and beam policy; contact admission still uses Necessity.
static json coarse_drc_assessment(const Source &s,const json &raw,const json &r,bool assigned){
    const auto e007=arc_hand_violations(s,raw,r).size(),events=actual_arc_hand_event_count(s,raw,r);
    bool declared=true;
    for(const auto &c:raw.at("contacts"))for(const auto &id:c.at("sources"))for(auto oi:s.arc_objects){
      const auto &o=s.objects[oi];if(o.kind!="arc"||o.id!=id)continue;
      bool observed=false;for(const auto &h:r.at("judgmentHits"))if(h.at("source")==o.id&&h.at("contact")==c.at("id")){
        observed=true;if(!arc_hand_allowed_at(o,c.at("finger"),h.value("nativeColorReleased",false))){
          bool witnessed=false;if(r.contains("arcHandExemptions"))for(const auto &e:r.at("arcHandExemptions").at("exemptedEvents"))
            if(e.at("evidence")=="actual-arc-judgment"&&e.at("contact")==h.at("contact")&&e.at("source")==h.at("source")&&
                e.value("judgment",json(nullptr))==h.at("judgment")&&e.at("timeMs")==h.at("timeMs"))witnessed=true;
          if(!witnessed)declared=false;
        }
      }
      if(!observed&&!schedule_hand_allowed(s,o,c.at("finger"),std::clamp(o.time,c.at("startMs").get<double>(),c.at("endMs").get<double>())))declared=false;
    }
    bool overlap=false;for(const auto &e:r.at("issues"))if(e.at("rule")=="E005")overlap=true;
    return {{"pendingActualE007",e007},{"pendingActualWrongHandEvents",events},
      {"beamRawE007",e007},{"beamRawWrongHandEvents",events},{"afterCoarseGateE007",e007},{"afterCoarseGateWrongHandEvents",events},
      {"e007Clear",e007==0&&events==0},{"coarseGateApplied",false},{"declaredHandCompliant",declared},
      {"allObjectsAssigned",assigned},{"noSameFingerOverlap",!overlap},{"passed",declared&&assigned&&!overlap&&e007==0&&events==0}};
}

}

namespace arcaea::schedule::eda {
struct PhraseSearchContext {
  global_detail::PnrContext preparation;
  PhraseSearchContext(std::shared_ptr<const DesignSpec> design,std::shared_ptr<const PhraseActionGraph> graph,bool congestion)
      :preparation(std::move(design),std::move(graph),congestion){}
};

std::shared_ptr<const PhraseSearchContext> prepare_phrase_search(
    std::shared_ptr<const DesignSpec> design,std::shared_ptr<const PhraseActionGraph> graph,bool congestion){
  if(!graph||!graph->whole_note_actions||&graph->whole_note_actions->design->source()!=&design->source())
    throw std::invalid_argument("Note-kernel action graph belongs to another Source");
  return std::make_shared<const PhraseSearchContext>(std::move(design),std::move(graph),congestion);
}

namespace {
using namespace global_detail;
struct DomainScope {
  NoteDomain *previous_domain=note_domain;
  PnrBudget *previous_budget=mapped_budget;
  DomainScope(NoteDomain &domain,PnrBudget &budget){note_domain=&domain;mapped_budget=&budget;}
  ~DomainScope(){note_domain=previous_domain;mapped_budget=previous_budget;}
};

int generation_mode(const DesignSpec &design,const json &settings){
  const bool partitioned=!design.tools().empty()||!design.finger_grants().eligible_extra_sources.empty()||
    std::any_of(design.finger_grants().certificates.begin(),design.finger_grants().certificates.end(),required_multifinger);
  return settings.value("_phraseGenerationMode",partitioned?1:0);
}

std::vector<std::shared_ptr<const NotesContinuation>> native_entries(const PnrContext &preparation,
    const PhraseMacro &phrase,const PhraseFrontier &frontier){
  std::vector<std::shared_ptr<const NotesContinuation>> entries;
  entries.reserve(frontier.size());
  for(const auto &row:frontier){
    auto entry=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
    if(!entry||entry->graph!=preparation.graph||entry->phrase+1!=phrase.id||
       &entry->owner->source()!=&preparation.timeline.source)
      throw std::invalid_argument("Note-kernel entry belongs to another Source or musical boundary");
    entries.push_back(std::move(entry));
  }
  return entries;
}

void run_domain(NoteDomain &domain,PnrBudget &budget,const json &settings,int mode){
  DomainScope scope(domain,budget);
  const auto &design=*domain.preparation->design;
  try{search_with_proposals(design.source(),settings,mode,design.finger_grants());}
  catch(const ScheduleProbeLimit &){}
}

Contact fixed_contact(const PnrContext &preparation,const json &record){
  const auto &s=preparation.timeline.source;
  Contact c;
  c.owner=finger(record.at("finger"));
  c.start=record.at("startMs");c.end=record.at("endMs");
  c.point=record.at("path").front().at("point");c.stationary=true;
  c.frozen_route=std::make_shared<const TimelineContact>(timeline_contact_from_json(record));c.frozen_through=c.end;
  for(const auto &k:record.at("path"))c.stationary&=distance(k.at("point"),c.point)<=eps;
  for(const auto &id:record.value("sources",json::array())){
    const auto found=preparation.source_lookup.find(id);
    if(found==preparation.source_lookup.end())continue;
    const auto oi=found->second;
    c.objects.push_back(oi);
    for(auto ti:s.objects[oi].ticks)for(auto window:s.windows(s.ticks[ti]))
      if(window[1]>=c.start&&window[0]<=c.end){c.ticks.push_back(ti);break;}
  }
  std::sort(c.ticks.begin(),c.ticks.end());
  c.ticks.erase(std::unique(c.ticks.begin(),c.ticks.end()),c.ticks.end());
  const auto press=record.value("pressSource",json(nullptr));
  if(!press.is_null()){
    const auto found=preparation.source_lookup.find(press);
    if(found!=preparation.source_lookup.end())c.press=found->second;
  }
  return c;
}

void add_fixed(const Source &s,WorkCache &cache,State &state,Contact contact){
  const auto f=contact.owner;
  if(state.active[f])append(s,cache,state,*state.active[f]);
  if(contact.press){
    state.record_press(*contact.press);
    state.last_press[f]=contact.start;
    state.nominal_press[f]=s.objects[*contact.press].time;
  }
  state.used_dwell|=contact.stationary&&std::any_of(contact.objects.begin(),contact.objects.end(),
    [&](auto oi){return s.objects[oi].kind=="arc";});
  state.active[f]=std::move(contact);
}

bool template_admitted(const PhraseAlternative &row,const NotesContinuation &entry){
  const auto continuation=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
  if(!continuation||
     !std::includes(entry.missed_duties.begin(),entry.missed_duties.end(),
       continuation->missed_duties.begin(),continuation->missed_duties.end())||
     !std::includes(entry.defects.begin(),entry.defects.end(),
       continuation->defects.begin(),continuation->defects.end()))return false;
  const auto &motion=row.boundary.at("motion");
  if(motion.at("invalidRouteConditions")!=0||motion.at("route").at("untimedDisplacements")!=0)return false;
  if(motion.at("yellowLineClear").get<bool>())return true;
  const auto cut=replay_clock(entry.state.replay_checkpoint);
  if(!cut)return false;
  auto witness=[](json event){event.erase("contacts");return event;};
  const auto prior=entry.motion.value("yellowEvents",json::array());
  for(const auto &event:motion.at("yellowEvents")){
    if(event.at("endMs").get<double>()>*cut||
       std::none_of(prior.begin(),prior.end(),[&](const auto &old){return witness(event)==witness(old);}))return false;
  }
  return true;
}
}

PhraseFrontier replay_phrase_template(const PhraseSearchContext &context,const PhrasePartition &partition,
    const PhraseMacro &phrase,const PhraseTemplate &cached,const PhraseFrontier &frontier,
    PnrBudget &budget,const json &settings){
  const auto &preparation=context.preparation;
  const auto &s=preparation.timeline.source;
  const bool carryover=cached.source==phrase.id;
  json records;
  if(carryover){
    if(frontier.empty()&&phrase.id!=0)return {};
    records=cached.contacts;
  }else{
    if(frontier.empty()||!phrase.reuse||cached.source!=phrase.reuse->source)return {};
    auto transformed=transform_phrase_candidate(partition,phrase,{{"contacts",cached.contacts}});
    if(!transformed)return {};
    records=std::move(transformed->at("contacts"));
  }
  std::stable_sort(records.begin(),records.end(),[](const auto &a,const auto &b){return a.at("startMs")<b.at("startMs");});
  std::vector<Contact> local_contacts;
  std::array<double,finger_count> earliest;
  earliest.fill(INFINITY);
  for(const auto &record:records){
    auto c=fixed_contact(preparation,record);
    earliest[c.owner]=std::min(earliest[c.owner],c.start);
    local_contacts.push_back(std::move(c));
  }
  auto receiving=phrase;
  if(carryover)receiving.reuse.reset();
  NoteDomain domain{&preparation,&receiving,native_entries(preparation,phrase,frontier)};
  if(domain.entries.empty())domain.entries.push_back(std::make_shared<NotesContinuation>());
  domain.skip_notes=true;domain.templated=true;
  WorkCache assembly(preparation);
  for(const auto &entry:domain.entries){
    const auto &past=entry->state;
    bool separated=true;
    for(std::size_t f=0;f<finger_count;++f){
      if(past.active[f]&&past.active[f]->end>earliest[f])separated=false;
      if(past.finalized[f]&&past.finalized[f]->end>earliest[f])separated=false;
    }
    if(!separated)continue;
    auto state=past;
    state.replay_identity_class=0;
    for(const auto &c:local_contacts)add_fixed(s,assembly,state,c);
    rank(s,assembly,state);
    domain.prepared.push_back(std::move(state));
  }
  if(domain.prepared.empty())return {};
  auto local=settings;local["prefixCheckpoints"]=0;
  run_domain(domain,budget,local,generation_mode(*preparation.design,settings));
  PhraseFrontier admitted;
  for(auto &row:domain.rows){
    const auto origin=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
    if(!origin)continue;
    const auto it=std::find_if(domain.entries.begin(),domain.entries.end(),[&](const auto &entry){
      return entry->state.replay_checkpoint==origin->template_entry_checkpoint;
    });
    if(it==domain.entries.end()||!template_admitted(row,**it))continue;
    auto &audit=row.layout.physical_layout["search"];
    audit["templateRevalidatedOnActualEntry"]=true;
    audit["ownedNotesVisited"]=phrase.notes.size();
    admitted.push_back(std::move(row));
  }
  return admitted;
}

namespace {
PhraseFrontier search_notes_pipeline(NoteDomain &domain,PnrBudget &budget,const json &settings,bool recovery){
  const auto &design=*domain.preparation->design;
  const auto &phrase=*domain.phrase;
  auto local=settings;
  local["prefixCheckpoints"]=settings.value("phrasePrefixCheckpoints",1);
  const auto mode=generation_mode(design,settings);
  auto run=[&](int profile){
    local["_nativeHoldProfile"]=profile;domain.rows.clear();
    run_domain(domain,budget,local,mode);
    auto rows=std::move(domain.rows);
    for(auto &row:rows)row.layout.physical_layout["search"]["holdPlacementProfile"]=profile?"native-box-window":"center-calendar";
    return rows;
  };
  const auto before_baseline=budget.states;
  auto baseline=run(!recovery&&mode==1?1:0);
  const auto baseline_probes=budget.states>=before_baseline?budget.states-before_baseline:0;
  if(settings.value("_localPortfolio",!settings.value("preservePassingRoutes",false))){
    // Compare independent beams from the same entry and keep the incumbent
    // on ties. A closed deficit inherited from the last phrase cannot be
    // fixed by repeating every clean phrase that follows.
    const auto rank=[](const PhraseAlternative &row){
      const auto &search=row.layout.physical_layout.at("search");
      return std::tuple{!search.value("generationCompleted",false),
        search.value("retainedJudgmentsMissedAtExit",std::size_t(0)),row.missed,row.errors};
    };
    const auto entry=domain.entries.empty()?nullptr:domain.entries.front();
    bool retry=baseline.empty();
    if(!retry){
      const auto &best=baseline.front();
      const auto history=std::dynamic_pointer_cast<const NotesContinuation>(best.continuation);
      retry=!best.layout.physical_layout.at("search").value("generationCompleted",false)||
        (history&&(!entry||!std::includes(entry->missed_duties.begin(),entry->missed_duties.end(),
          history->missed_duties.begin(),history->missed_duties.end())||
          !std::includes(entry->defects.begin(),entry->defects.end(),history->defects.begin(),history->defects.end()))&&
          (best.missed||best.errors));
    }
    if(retry)for(int variant:{0,1,2}){
      if(variant>0&&baseline_probes>600000)break;
      if(optional_work_exhausted()||budget.states>=budget.maximum_states/2)break;
      local["_arcDwellUsesSourceEnd"]=variant==1?settings.value("_arcDwellUsesSourceEnd",false):
        !settings.value("_arcDwellUsesSourceEnd",false);
      local["_replayContinuousQuota"]=mode==1&&variant==1;
      local["_multiMotionFirst"]=mode==1&&variant==2;
      const auto saved_max=budget.maximum_states;
      const auto variant_cap=std::min<std::size_t>(600000,std::max<std::size_t>(150000,baseline_probes));
      budget.maximum_states=std::min(saved_max,budget.states+variant_cap);
      auto other=run(!recovery&&mode==1?1:0);
      budget.maximum_states=saved_max;
      if(other.empty())continue;
      if(baseline.empty())baseline=std::move(other);
      else {
        // Carry both physical exits across the seam. Two equal prefix
        // scores can have different occupied fingers or protection tokens.
        const auto capacity=std::max(baseline.size(),other.size());
        PhraseFrontier merged;
        for(std::size_t i=0;i<capacity;++i){
          for(auto *pool:{&baseline,&other})if(i<pool->size())merged.push_back(std::move(pool->at(i)));
        }
        std::stable_sort(merged.begin(),merged.end(),[&](const auto &a,const auto &b){return rank(a)<rank(b);});
        baseline.clear();
        for(auto &row:merged){
          if(std::none_of(baseline.begin(),baseline.end(),[&](const auto &prior){
            return prior.layout.physical_layout.at("contacts")==row.layout.physical_layout.at("contacts");
          }))baseline.push_back(std::move(row));
          if(baseline.size()>=capacity)break;
        }
      }
      if(baseline.front().complete&&!baseline.front().errors&&!baseline.front().missed)break;
    }
    local=settings;
    local["prefixCheckpoints"]=settings.value("phrasePrefixCheckpoints",1);
  }
  if(!recovery)return baseline;
  const auto entry=domain.entries.empty()?std::shared_ptr<const NotesContinuation>{}:domain.entries.front();
  const auto native_ready=[](const auto &row){return row.errors==0&&row.boundary.value("closedMissingObligations",0)==0;};
  if(!baseline.empty()&&std::none_of(baseline.begin(),baseline.end(),native_ready)&&
     !optional_work_exhausted()){
    const auto &source=design.source();const auto &plan=baseline.front().layout.physical_layout;
    const auto &report=baseline.front().layout.drc_assessment;
    auto events=report.at("causalEvents");
    std::stable_sort(events.begin(),events.end(),[](const auto &a,const auto &b){return a.at("timeMs").template get<double>()<b.at("timeMs").template get<double>();});
    const std::set<std::size_t> owned(phrase.notes.begin(),phrase.notes.end());
    std::set<std::size_t> causes;std::set<double> clocks;
    const auto native_entry=entry?replay_state_view(entry->state.replay_checkpoint):json::object();
    const double frozen_through=native_entry.value("timeMs",phrase.begin);
    std::optional<double> risk_clock;
    std::optional<std::size_t> acquisition_continuation;
    const auto closed=baseline.front().boundary.find("earliestClosedSource");
    const double closed_clock=baseline.front().boundary.value("earliestClosedSourceMs",std::numeric_limits<double>::infinity());
    auto record_closed=[&]{
      if(closed!=baseline.front().boundary.end()){
        const auto oi=closed->get<std::size_t>();
        if(owned.count(oi)&&clocks.insert(closed_clock).second)causes.insert(oi);
      }
    };
    for(const auto &event:events){
      const double clock=event.at("timeMs");
      // The musical split can follow the exact native cut. The receiver's
      // new down or extension can cause an acquisition in that mutable strip.
      if((clock<phrase.begin&&clock<=frozen_through)||clock>=phrase.end||clocks.size()>=2)continue;
      if(clocks.empty()&&closed_clock<clock)record_closed();
      if(clocks.empty()&&event.value("kind",std::string())=="simultaneous-color-priority"){
        for(const auto &id:event.value("sources",json::array())){
          auto found=std::find_if(phrase.notes.begin(),phrase.notes.end(),[&](auto oi){return source.objects[oi].id==id;});
          if(found!=phrase.notes.end())causes.insert(*found);
        }
        if(!causes.empty()){risk_clock=clock;clocks.insert(clock);break;}
      }
      if(!event.contains("contact"))continue;
      auto contact=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const auto &c){return c.at("id")==event.at("contact");});
      if(clocks.empty()&&event.value("evidence",std::string())=="actual-dye-acquisition"){
        std::set<std::size_t> witnessed;
        auto add_owned=[&](const json &id){
          auto found=std::find_if(phrase.notes.begin(),phrase.notes.end(),[&](auto oi){return source.objects[oi].id==id;});
          if(found!=phrase.notes.end())witnessed.insert(*found);
        };
        add_owned(event.at("source"));
        // The same physical down may also have consumed a discrete input.
        // Redirect that duty alongside the acquired Arc, using the replay
        // ledger rather than the generator's claimed press assignment.
        if(!witnessed.empty()){
          for(const auto &down:report.at("causalInputs"))
            if(down.at("contact")==event.at("contact")&&down.at("timeMs").get<double>()<=clock)
              add_owned(down.at("source"));
          causes=std::move(witnessed);
          clocks.insert(clock);
          risk_clock=clock;
          // A later Arc continuation can change the geometry of an already
          // down contact before this acquisition. Replay again after the
          // earliest such continuation is offered, within the same slots.
          if(contact!=plan.at("contacts").end())for(auto oi:phrase.notes){
            const auto &arc=source.objects[oi];
            if(arc.kind!="arc"||arc.time<=clock||
               std::find(contact->at("sources").begin(),contact->at("sources").end(),arc.id)==contact->at("sources").end())continue;
            if(!acquisition_continuation||arc.time<source.objects[*acquisition_continuation].time)
              acquisition_continuation=oi;
          }
          break;
        }
      }
      if(contact==plan.at("contacts").end())continue;
      std::optional<std::size_t> current,future;
      for(const auto &id:contact->at("sources")){
        auto found=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==id;});
        if(found==source.objects.end())continue;const auto oi=std::size_t(found-source.objects.begin());
        if(!owned.count(oi)||found->kind!="arc")continue;
        if(found->time<=clock&&found->end>=clock&&(!current||source.objects[*current].time<found->time))current=oi;
        if(found->time>clock&&(!future||source.objects[*future].time>found->time))future=oi;
      }
      const auto cause=current?current:future;if(cause&&clocks.insert(source.objects[*cause].time).second)causes.insert(*cause);
    }
    if(causes.empty())record_closed();
    if(!causes.empty()){
      // Re-search only this owning Macro at the exact same native entry.
      // Actual acquisition feedback relocates the same two checkpoint slots;
      // both attempts spend the caller's existing shared work allowance.
      local["_nativeAcquisitionSources"]=causes;
      if(risk_clock)local["_nativeRiskFeedbackMs"]=*risk_clock;
      if(acquisition_continuation)local["_nativeAcquisitionContinuation"]=*acquisition_continuation;
      if(closed!=baseline.front().boundary.end()){
        const auto oi=closed->get<std::size_t>();
        const auto &arc=source.objects[oi];
        const auto &issues=report.at("causalIssues");
        const auto dye_miss=std::find_if(issues.begin(),issues.end(),[&](const auto &issue){
            return issue.at("rule")=="E006"&&issue.at("sources").front()==arc.id;
          });
        if(arc.kind=="arc"&&owned.count(oi)&&dye_miss!=issues.end()){
          const int color=arc.arc.color;
          const auto &judgment=dye_miss->at("sources")[1];
          const auto tick=std::find_if(arc.ticks.begin(),arc.ticks.end(),[&](auto ti){return source.ticks[ti].id==judgment;});
          const double maximum_cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
          double cool_until=-INFINITY;
          const auto cooldowns=native_entry.value("cooldowns",json::array());
          for(const auto &cooldown:cooldowns)if(cooldown.at("color")==color)cool_until=cooldown.at("expiresAtMs");
          for(const auto &event:report.at("causalDye"))if(tick!=arc.ticks.end()&&event.at("color")==color){
            const double clock=event.at("timeMs");
            if(clock<=frozen_through)continue;
            if(event.at("kind")=="cooldown-start")cool_until=clock+maximum_cooldown;
            if(event.at("kind")!="group-cooldown-clear")continue;
            if(cool_until>clock&&inside(source.windows(source.ticks[*tick]),clock)){
              local["_nativeClosedArcTail"]={{"source",oi},{"clock",clock},{"judgment",judgment}};
              break;
            }
            cool_until=-INFINITY;
          }
        }
      }
      const auto tail_recovery=local.value("_nativeClosedArcTail",json());
      auto retry=run(0);
      local.erase("_nativeAcquisitionSources");
      local.erase("_nativeRiskFeedbackMs");
      local.erase("_nativeAcquisitionContinuation");
      local.erase("_nativeClosedArcTail");
      const auto missed=baseline.front().missed,errors=baseline.front().errors;
      const auto retained_missing=[](const PhraseAlternative &row){
        return row.layout.physical_layout.at("search").value("retainedJudgmentsMissedAtExit",std::size_t(0));
      };
      const auto retained_before=retained_missing(baseline.front());
      const auto incumbent=std::dynamic_pointer_cast<const NotesContinuation>(baseline.front().continuation);
      auto improves=[&](const auto &row){
        const auto observed=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
        if(retained_missing(row)!=retained_before)return retained_missing(row)<retained_before;
        return observed&&incumbent&&row.errors<=errors&&row.missed<=missed&&(row.errors<errors||row.missed<missed)&&
          std::includes(incumbent->missed_duties.begin(),incumbent->missed_duties.end(),
            observed->missed_duties.begin(),observed->missed_duties.end());
      };
      std::size_t improved=0;
      for(auto &row:retry)if(improves(row)){baseline.push_back(std::move(row));++improved;}
      for(auto &row:baseline)row.layout.physical_layout["search"]["nativeAcquisitionFeedback"]={{"attempts",2},
        {"causalSources",causes},{"defectClocksMs",clocks},{"nativeEntryCutMs",frozen_through},{"beforeMissing",missed},
        {"beforeErrors",errors},{"improvedExits",improved},{"riskCheckpointSchedule",bool(risk_clock)},
        {"sameNativeEntry",true},{"sharedWorkBudget",true},{"wholeChartRetry",false}};
      if(!tail_recovery.is_null())for(auto &row:baseline)
        row.layout.physical_layout["search"]["nativeAcquisitionFeedback"]["closedArcTail"]=tail_recovery;
      if(acquisition_continuation)for(auto &row:baseline)
        row.layout.physical_layout["search"]["nativeAcquisitionFeedback"]["continuationSource"]=*acquisition_continuation;
    }
  }
  if(baseline.empty()||mode!=1||optional_work_exhausted()||
     !std::any_of(phrase.notes.begin(),phrase.notes.end(),[&](auto oi){return design.source().objects[oi].kind=="hold";}))return baseline;
  auto observed=std::dynamic_pointer_cast<const NotesContinuation>(baseline.front().continuation);
  bool novel=false;
  if(observed){
    for(const auto &key:observed->missed_duties)novel|=!entry||!entry->missed_duties.count(key);
    for(const auto &key:observed->defects)novel|=!entry||!entry->defects.count(key);
  }
  if(!novel)return baseline;
  // Compare complete independent beams at the owning Macro's actual entry.
  // Never let new point/time samples evict center histories mid-search, and
  // never retry an unchanged inherited whole-chart defect in later Macros.
  auto native=run(1);
  const bool use_native=!native.empty()&&std::tie(native.front().missed,native.front().errors)<std::tie(baseline.front().missed,baseline.front().errors);
  auto &chosen=use_native?native:baseline;
  for(auto &row:chosen)row.layout.physical_layout["search"]["holdProfileComparison"]={{"profiles",2},{"centerMissed",baseline.front().missed},{"centerErrors",baseline.front().errors},{"nativeMissed",native.empty()?json(nullptr):json(native.front().missed)},{"nativeErrors",native.empty()?json(nullptr):json(native.front().errors)},{"selected",use_native?"native-box-window":"center-calendar"},{"wholeChartRetry",false},{"signoffIssued",false}};
  return std::move(chosen);
}
}
PhraseFrontier advance_phrase_frontier(const PhraseSearchContext &context,const PhraseMacro &phrase,
    const PhraseFrontier &frontier,PnrBudget &budget,const json &settings){
  const auto &preparation=context.preparation;
  NoteDomain domain{&preparation,&phrase,native_entries(preparation,phrase,frontier)};
  return search_notes_pipeline(domain,budget,settings,false);
}

const DesignSpec &window_search_design(const PhraseSearchContext &context){
  return *context.preparation.design;
}

const MacroGraph &window_search_macros(const PhraseSearchContext &context){
  return *context.preparation.graph->whole_note_actions;
}

std::shared_ptr<const PhraseSearchContext> prepare_pnr_window_search(std::shared_ptr<const DesignSpec> design){
  SolveToolScope tools(design->source(),explicit_tool_request(design->tools()));
  auto graph=std::make_shared<PhraseActionGraph>();
  graph->whole_note_actions=std::make_shared<const MacroGraph>(synthesize_macros(*design));
  return prepare_phrase_search(std::move(design),std::move(graph),true);
}

double close_pnr_window_right(const judgment::Source &source,double begin,double end,double limit){
  std::vector<judgment::Interval> spans;
  for(const auto &o:source.objects)if(!o.auxiliary&&!o.ticks.empty()&&
      (o.kind=="arc"||o.kind=="hold")&&o.time>=begin&&o.time<limit&&o.end>o.time)
    spans.push_back({o.time,o.end});
  std::sort(spans.begin(),spans.end());
  for(const auto &span:spans){
    if(span[0]>=end)break;
    // A duty over the locality cap stays in the frozen suffix.
    if(span[1]<=limit)end=std::max(end,span[1]);
  }
  return end;
}

namespace {
bool compatible_suffix_state(const DesignSpec &design,const json &old_state,const json &new_state,
                             const json &baseline,const json &candidate,double clock){
  if(!old_state.value("observed",false)||!new_state.value("observed",false)||
     old_state.at("cooldowns")!=new_state.at("cooldowns")||
     old_state.at("protectionTokens")!=new_state.at("protectionTokens"))return false;
  const auto &s=design.source();
  for(auto oi:s.hold_objects){
    const auto &hold=s.objects[oi];
    if(hold.time<clock&&hold.end>=clock&&old_state.at("holdStarted").at(oi)!=new_state.at("holdStarted").at(oi))return false;
  }
  // An active contact is shared with the frozen suffix. Match its identity
  // as well as its position, color and planned up clock, preserving priority.
  auto active=[](const json &state){
    std::map<std::string,json> by_finger;
    for(const auto &row:state.at("activeContacts"))by_finger.emplace(row.at("finger"),row);
    return by_finger;
  };
  const auto active_fingers=active(old_state);
  if(active_fingers!=active(new_state))return false;
  auto suffix_downs=std::map<std::string,const json *>{};
  for(const auto &contact:baseline.at("contacts")){
    const std::string finger=contact.at("finger");
    if(active_fingers.count(finger)||contact.at("startMs").get<double>()<clock)continue;
    auto [it,inserted]=suffix_downs.emplace(finger,&contact);
    if(!inserted&&contact.at("startMs")<it->second->at("startMs"))it->second=&contact;
  }
  auto recent_ups=std::map<std::string,const json *>{};
  for(const auto &contact:candidate.at("contacts")){
    const std::string finger=contact.at("finger");
    if(!suffix_downs.count(finger)||contact.at("endMs").get<double>()>clock)continue;
    auto [it,inserted]=recent_ups.emplace(finger,&contact);
    if(!inserted&&contact.at("endMs")>it->second->at("endMs"))it->second=&contact;
  }
  for(const auto &[finger,prior]:recent_ups){
    const auto &next=*suffix_downs.at(finger);
    const double from=prior->at("endMs"),to=next.at("startMs");
    if(assess_air_transfer(design,{finger,layout_detail::path_at(*prior,from),
                                  layout_detail::path_at(next,to),from,to}).yellow)return false;
  }
  return true;
}

struct GroundCarryEvidence {std::size_t packets=0,carries=0,thumb_carries=0;};
GroundCarryEvidence replayed_ground_carriers(const judgment::Source &source,
    const json &contacts,const json &report,double begin,double end){
  std::map<std::string,const judgment::Object *> discrete;
  for(auto index:source.discrete_order)discrete.emplace(source.objects[index].id,&source.objects[index]);
  std::map<double,std::set<std::string>> packets,ground;
  for(const auto &down:report.at("timelineAudit").at("physicalInputConsumptions")){
    const auto found=discrete.find(down.at("source"));
    if(found==discrete.end())continue;
    const auto &object=*found->second;
    if(object.time<begin||object.time>=end)continue;
    packets[object.time].insert(down.at("contact"));
    if(object.kind=="tap")ground[object.time].insert(down.at("contact"));
  }
  std::set<std::string> controllers;
  for(const auto &hit:report.at("judgmentHits"))if(hit.contains("nativeColorReleased"))controllers.insert(hit.at("contact"));
  std::set<std::string> thumbs;
  for(const auto &c:contacts)if(c.at("finger")=="L.thumb"||c.at("finger")=="R.thumb")thumbs.insert(c.at("id"));
  GroundCarryEvidence evidence;
  for(const auto &[clock,downs]:packets)if(downs.size()>=4){
    ++evidence.packets;
    for(const auto &id:ground[clock])if(controllers.count(id)){
      ++evidence.carries;
      evidence.thumb_carries+=thumbs.count(id);
    }
  }
  return evidence;
}
}

std::vector<json> replan_pnr_window(const PhraseSearchContext &context,const json &plan,double begin,double end,
    const json &settings,const PnrWindowScope *scope,json *evidence,EcoCommitCache *cache){
  using namespace global_detail;
  auto stop=[&](const char *reason)->std::vector<json>{
    if(evidence)(*evidence)["outcome"]=reason;
    return {};
  };
  const bool motion_mode=scope&&scope->target_kind=="motion-yellow";
  const bool macro_red=scope&&scope->target_kind=="macro-red";
  const bool macro_mode=motion_mode||macro_red;
  auto checkpoint=[&]{
    if(macro_mode&&std::chrono::steady_clock::now()>=repair_deadline)throw RepairDeadlineReached{};
  };
  checkpoint();
  if(evidence)*evidence=json::object();
  if(!(begin<end)||!std::isfinite(begin)||!std::isfinite(end))return stop("invalid-window");
  if(optional_work_exhausted())return stop("work-budget-exhausted");
  const auto &preparation=context.preparation;
  const auto &design=preparation.design;
  const auto &s=design->source();
  SolveToolScope tools(s,explicit_tool_request(design->tools()));
  MotionFrame frame(s);
  NominalAcceptanceScope acceptance;
  std::set<int> window_fingers{0,1};
  if(scope)for(const auto &name:scope->auxiliary_fingers){
    const auto known=std::find(owners.begin(),owners.end(),name);
    if(known!=owners.end())window_fingers.insert(int(known-owners.begin()));
  }
  PhraseMacro window;
  window.id=1;window.begin=begin;window.end=end;
  std::set<std::string> beyond_window;
  for(std::size_t oi=0;oi<s.objects.size();++oi){
    const auto &o=s.objects[oi];
    if(o.auxiliary||o.ticks.empty())continue;
    if(o.time>=begin&&o.time<end){
      if(o.end<=end)window.notes.push_back(oi);
      else beyond_window.insert(o.id);
    }else if(o.time<begin&&o.end>=begin)window.incoming_carry.push_back(oi);
  }
  if(evidence){
    (*evidence)["ownedSources"]=window.notes.size();
    (*evidence)["rightBoundaryFrozenSources"]=beyond_window;
  }
  if(window.notes.empty())return stop(beyond_window.empty()?"no-owned-sources":"right-boundary-limit");
  const auto configured=settings.value("maximumPnrWindowStates",std::size_t(1048576));
  const auto wall_probe_limit=[&]{
    if(!macro_mode||repair_deadline==std::chrono::steady_clock::time_point::max())return std::numeric_limits<std::size_t>::max();
    const double remaining=std::chrono::duration<double>(repair_deadline-std::chrono::steady_clock::now()).count();
    return std::size_t(std::clamp(remaining*180000.,0.,double(maximum_schedule_probes)));
  };
  PnrBudget budget;
  budget.maximum_states=std::min({configured,work_limits.probeChecks-work_usage.probeChecks,wall_probe_limit()});
  if(!budget.maximum_states)return stop("no-local-probe-budget");
  auto inside_window=[&](const json &c){
    return c.at("startMs").get<double>()>=begin&&c.at("endMs").get<double>()<=end;
  };
  auto editable=[&](const json &c){
    if(!beyond_window.empty()&&c.contains("sources"))
      for(const auto &id:c.at("sources"))if(beyond_window.count(id.get<std::string>()))return false;
    return inside_window(c)&&(scope?scope->editable_contact_ids.count(c.at("id").get<std::string>())>0:
      finger(c.at("finger"))<2);
  };
  json frozen=json::array();
  std::vector<const json *> prefix;
  std::set<std::string> occupied_ids;
  std::size_t frozen_suffix_auxiliary=0;
  for(const auto &contact:plan.at("contacts")){
    occupied_ids.insert(contact.at("id"));
    if(editable(contact))continue;
    frozen.push_back(contact);
    const double down=contact.at("startMs");
    const bool auxiliary=finger(contact.at("finger"))>=2;
    // A future auxiliary episode belongs to the frozen suffix. Loading it
    // into the entry can finalize an authorized finger *after* this entire
    // repair window and wrongly rule out all its local candidates.
    if(down>=end){frozen_suffix_auxiliary+=auxiliary;continue;}
    // A frozen base episode can begin inside a continuation and cross its
    // join. Reserve it just like a frozen auxiliary episode so the beam
    // does not route through its real occupancy or ignore its dye.
    if(down<begin||auxiliary||scope)prefix.push_back(&contact);
  }
  if(evidence){
    (*evidence)["entryContacts"]=prefix.size();
    (*evidence)["frozenSuffixAuxiliaryContacts"]=frozen_suffix_auxiliary;
  }
  std::stable_sort(prefix.begin(),prefix.end(),[](const auto *a,const auto *b){return a->at("startMs")<b->at("startMs");});
  auto entry=std::make_shared<NotesContinuation>();
  entry->owner=design;entry->graph=preparation.graph;entry->phrase=0;
  WorkCache assembly(preparation);
  for(const auto *record:prefix){
    auto c=fixed_contact(preparation,*record);
    c.frozen_at=c.end;
    add_fixed(s,assembly,entry->state,std::move(c));
  }
  rank(s,assembly,entry->state);
  std::vector<TimelineContact> actual;
  for(const auto *record:prefix)actual.push_back(timeline_contact_from_json(*record));
  auto prefix_replay=replay_timeline_checkpoint(preparation.timeline,actual,
    begin-std::max(judgment_parameter("bigPureMs"),judgment_parameter("earlyLostMs"))-margin_ms());
  entry->state.replay_checkpoint=prefix_replay.checkpoint;
  // Reconstructed press labels are proposal state only. Include every real
  // consumption and Hold activation observed before the repair boundary.
  if(const auto &checkpoint=entry->state.replay_checkpoint){
    for(const auto &down:replay_ledger(*checkpoint).downs)entry->state.record_press(down.source);
    const auto clock=*replay_clock(checkpoint);
    for(auto oi:s.hold_objects)if(replay_hold_started(checkpoint,oi))
      entry->state.started_hold_times.emplace(oi,clock);
  }
  NoteDomain domain{&preparation,&window,{entry}};
  WholePlanningBudget planning;
  domain.window_fingers=window_fingers;
  DrcOracle oracle(s);
  const auto &reference=scope&&scope->admission_layout?*scope->admission_layout:plan;
  const double reference_begin=scope?scope->admission_begin.value_or(begin):begin;
  auto assess=[&](const json &layout){return cache?cache->assess(*design,layout):oracle.assess(layout);};
  const auto before=reference.contains("report")?reference.at("report"):assess(reference);
  std::set<std::string> retained;
  for(const auto &hit:before.at("judgmentHits"))
    if(hit.at("timeMs")>=begin&&hit.at("timeMs")<=end)retained.insert(hit.at("judgment"));
  for(std::size_t i=0;i<s.ticks.size();++i)if(retained.count(s.ticks[i].id))
    domain.retained_judgments.push_back(i);
  auto local=settings;
  const bool congestion=settings.value("congestion",true);
  local["congestion"]=congestion;
  auto rows=search_notes_pipeline(domain,budget,local,true);
  checkpoint();
  const auto notes_visited=[](const PhraseFrontier &exits){
    std::size_t count=0;
    for(const auto &row:exits)
      count=std::max(count,row.layout.physical_layout.at("search").value("ownedNotesVisited",std::size_t(0)));
    return count;
  };
  const auto visited=notes_visited(rows);
  if(!settings.contains("maximumPnrWindowStates")&&(visited>0||macro_mode)&&visited<window.notes.size()&&
     budget.states>=budget.maximum_states&&!repair_work_exhausted()){
    // Project the cost from this window's actual progress and retry its
    // entire chronological search with the ordinary per-kernel ceiling.
    const auto projected=visited?std::size_t(std::ceil(double(budget.states)*window.notes.size()/visited)):2*budget.states;
    PnrBudget finishing;
    finishing.maximum_states=std::min({projected,maximum_schedule_probes,wall_probe_limit(),
      work_limits.probeChecks-work_usage.probeChecks});
    if(finishing.maximum_states>budget.maximum_states){
      checkpoint();
      auto finish_settings=local;
      if(macro_red){
        // When a causal window truncates, prefer a complete chronological
        // route over more alternatives at the same upstream branch.
        finish_settings["beamWidth"]=std::clamp(local.value("beamWidth",24)/2,8,12);
        if(evidence)(*evidence)["completionRetryBeamWidth"]=finish_settings.at("beamWidth");
      }
      auto retry=search_notes_pipeline(domain,finishing,finish_settings,true);
      checkpoint();
      if(notes_visited(retry)>visited)rows=std::move(retry);
      budget.states+=finishing.states;
      budget.maximum_states+=finishing.maximum_states;
      if(evidence)(*evidence)["completionRetryAfterSources"]=visited;
    }
  }
  if(evidence){
    (*evidence)["beamExits"]=rows.size();
    (*evidence)["ownedSources"]=window.notes.size();
    (*evidence)["probes"]=budget.states;
    (*evidence)["maximumProbes"]=budget.maximum_states;
    (*evidence)["visitedSources"]=notes_visited(rows);
  }
  if(rows.empty())return stop("no-native-beam-exit");
  std::map<std::string,std::size_t> rejected;
  GroundCarryEvidence carries;
  struct WindowCandidate {
    std::size_t defects;
    std::size_t yellow_regions,yellow_events;
    double peak_speed;
    json layout;
  };
  std::vector<WindowCandidate> candidates;
  const auto before_policy=assess_finger_scope(s,reference,design->finger_grants(),before,
    arc_hand_violations(s,reference,before));
  const auto before_motion=review_route_motion(reference);
  const auto &before_audit=before.at("timelineAudit");
  auto identities=[](const json &rows,const char *field){
    std::set<std::string> ids;
    for(const auto &row:rows)ids.insert(row.at(field));
    return ids;
  };
  const auto old_hits=identities(before.at("judgmentHits"),"judgment");
  const auto prior_defects=constraint_errors(before)+s.ticks.size()-old_hits.size();
  const auto old_inputs=identities(before_audit.at("physicalInputConsumptions"),"source");
  const auto old_holds=before_audit.value("holdStartedSources",std::set<std::string>{});
  const auto old_issues=stable_rule_events(before);
  const auto old_ambiguities=stable_event_rows(before_audit.at("ambiguities"));
  auto includes_all=[](const auto &superset,const auto &subset){
    return std::includes(superset.begin(),superset.end(),subset.begin(),subset.end());
  };
  const auto sync_state=[&](const json &layout,double clock){
    std::vector<TimelineContact> prefix;
    for(const auto &c:layout.at("contacts"))if(c.at("startMs")<clock)
      prefix.push_back(timeline_contact_from_json(c));
    ++work_usage.replayChecks;
    auto state=replay_timeline_checkpoint(preparation.timeline,prefix,clock);
    return replay_state_view(state.checkpoint);
  };
  std::optional<json> protected_holds;
  struct RestitchSeed {
    std::size_t defects;
    double last_missing_witness;
    json layout;
  };
  std::vector<RestitchSeed> restitch_seeds;
  std::map<std::string,std::size_t> lost_sources;
  struct LocalExit {
    std::size_t defects;
    unsigned dye_mismatches;
    json layout;
    std::set<std::string> auxiliary;
  };
  std::vector<LocalExit> local_exits;
  auto replay_local=[&](const json &layout,double horizon){
    std::vector<TimelineContact> contacts;
    for(const auto &c:layout.at("contacts"))
      contacts.push_back(timeline_contact_from_json(c));
    // Match the native oracle's down ordering, including equal-clock packets.
    std::sort(contacts.begin(),contacts.end(),[](const auto &a,const auto &b){return a.start<b.start;});
    return replay_timeline_checkpoint(preparation.timeline,contacts,horizon,prefix_replay.checkpoint);
  };
  const double horizon=end+margin_ms();
  const auto baseline_local=replay_local(reference,horizon);
  const bool compare_seam=macro_red&&settings.value("_localPortfolio",false);
  const auto expected_seam=compare_seam?replay_state_view(baseline_local.checkpoint):json();
  auto count_local_defects=[&](const TimelineReplayResult &replay){
    const auto facts=replay_prefix_facts(preparation.timeline,replay,reference_begin,horizon);
    auto defects=facts.errors-facts.fixed_errors;
    if(!replay.checkpoint)return defects;
    const auto witnessed=preparation.witnessed_tools(facts,replay_ledger(*replay.checkpoint).contacts);
    std::set<std::pair<int,int>> wrong;
    for(const auto &event:facts.arc_judgments){
      const int color=int(s.objects[event.object].arc.color);
      const auto hand=required_arc_hand(color);
      if(event.time>=reference_begin&&!event.color_released&&!hand.empty()&&event.finger.substr(0,1)!=hand&&
         !preparation.tool_exempts(event,witnessed))wrong.emplace(event.contact,color);
    }
    return defects+wrong.size();
  };
  const auto baseline_defects=count_local_defects(baseline_local);
  auto prescreen=[&](auto &&retry,json candidate,std::set<std::string> auxiliary,bool restore_duties)->void{
    auto replay=replay_local(candidate,horizon);
    if(baseline_local.checkpoint&&replay.checkpoint){
      const auto old=replay_ledger(*baseline_local.checkpoint),next=replay_ledger(*replay.checkpoint);
      std::set<std::string> lost_contacts;
      std::vector<const TimelineHit *> lost_hits;
      for(const auto &hit:old.hits){
        const auto &tick=s.ticks[hit.tick];
        if(hit.time>=reference_begin&&hit.time<=end&&tick.end<horizon&&!next.completed[hit.tick]&&
           old_hits.count(tick.id)){
          lost_hits.push_back(&hit);
          lost_contacts.insert(old.contacts[hit.contact].id);
        }
      }
      if(!lost_contacts.empty()){
        ++rejected["lost-judgments"];
        if(restore_duties&&scope&&scope->target_interval&&!repair_work_exhausted()){
          auto &contacts=candidate.at("contacts");
          bool restored=false;
          const auto &target=*scope->target_interval;
          const auto outside_target=[&](const json &episode){
            return episode.at("endMs")<target[0]||episode.at("startMs")>target[1];
          };
          for(const auto &original:reference.at("contacts")){
            if(!lost_contacts.count(original.at("id"))||finger(original.at("finger"))>=2||
               !inside_window(original)||!outside_target(original)||!editable(original))continue;
            if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==original.at("id");}))continue;
            const auto overlaps=[&](const json &episode){
              return episode.at("finger")==original.at("finger")&&episode.at("endMs")>original.at("startMs")&&
                episode.at("startMs")<original.at("endMs");
            };
            if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &episode){
              return overlaps(episode)&&(occupied_ids.count(episode.at("id"))||
                (!settings.value("_localPortfolio",false)&&!outside_target(episode)));
            }))continue;
            json pieces=json::array();
            for(const auto &episode:contacts)if(overlaps(episode)&&!outside_target(episode)){
              const double down=episode.at("startMs"),up=episode.at("endMs");
              const double lo=original.at("startMs"),hi=original.at("endMs");
              if(down<lo)pieces.push_back(route_edits::clip_contact(episode,down,lo));
              if(up>hi){
                auto suffix=route_edits::clip_contact(episode,hi,up);
                suffix["pressSource"]=nullptr;
                suffix["id"]=episode.at("id").get<std::string>()+"/after/"+original.at("id").get<std::string>();
                pieces.push_back(std::move(suffix));
              }
            }
            contacts.erase(std::remove_if(contacts.begin(),contacts.end(),overlaps),contacts.end());
            contacts.push_back(original);
            for(auto &piece:pieces)contacts.push_back(std::move(piece));
            restored=true;
          }
          if(restored){
            std::stable_sort(contacts.begin(),contacts.end(),[](const auto &a,const auto &b){return a.at("startMs")<b.at("startMs");});
            if(evidence)(*evidence)["retainedDutyRetries"]=evidence->value("retainedDutyRetries",0)+1;
            ++work_usage.replayChecks;
            retry(retry,std::move(candidate),std::move(auxiliary),false);
            return;
          }
        }
        for(const auto *hit:lost_hits){
          const auto &tick=s.ticks[hit->tick];
          const auto &source=s.objects[tick.object].id;
          ++lost_sources[source];
          if(evidence&&!evidence->contains("firstLostJudgment"))
            (*evidence)["firstLostJudgment"]={{"judgment",tick.id},{"source",source},
              {"timeMs",hit->time},{"contact",old.contacts[hit->contact].id}};
        }
        return;
      }
      const auto missing=[&](const auto &rows,const auto &required,const auto &seen){
        return std::any_of(rows.begin(),rows.end(),[&](const auto &row){
          const auto &object=s.objects[row.source];
          const double close=object.kind=="hold"?object.end:s.ticks[object.ticks.front()].end;
          return row.time>=reference_begin&&row.time<=end&&close<horizon&&required.count(object.id)&&!seen(row.source);
        });
      };
      if(missing(old.downs,old_inputs,[&](std::size_t source){return next.consumed[source];})||
         missing(old.hold_activations,old_holds,[&](std::size_t source){return replay_hold_started(replay.checkpoint,source);})){
        ++rejected["lost-down-or-hold-activation"];return;
      }
    }
    const auto defects=count_local_defects(replay);
    // Scope and wrong-hand changes require full DRC. A dye continuation
    // can also improve only after its first window joins the suffix.
    const bool needs_full=scope&&(scope->dye_progress||scope->target_kind=="finger-authorization"||
      scope->target_kind=="missing-down"||scope->target_kind=="missing-hold-activation"||motion_mode);
    if(motion_mode&&defects>baseline_defects){++rejected["motion-mode-red-regression"];return;}
    if(!motion_mode&&defects>=baseline_defects&&!needs_full){++rejected["no-local-defect-progress"];return;}
    if(std::any_of(local_exits.begin(),local_exits.end(),[&](const auto &exit){
      return exit.layout.at("contacts")==candidate.at("contacts");
    }))return;
    unsigned dye_mismatches=0;
    if(compare_seam&&baseline_local.checkpoint&&replay.checkpoint){
      const auto seam=replay_state_view(replay.checkpoint);
      const auto holders=[](const json &state){
        std::map<int,std::string> result;
        for(const auto &row:state.at("activeContacts"))if(row.at("color").get<int>()>=0)
          result.emplace(row.at("color"),row.at("finger"));
        return result;
      };
      dye_mismatches+=holders(expected_seam)!=holders(seam);
      for(const auto &cool:seam.at("cooldowns")){
        const auto &old=expected_seam.at("cooldowns");
        dye_mismatches+=std::none_of(old.begin(),old.end(),[&](const auto &row){
          return row.at("color")==cool.at("color")&&row.at("expiresAtMs")>=cool.at("expiresAtMs");
        });
      }
      for(const auto &token:expected_seam.at("protectionTokens")){
        const auto &tokens=seam.at("protectionTokens");
        dye_mismatches+=std::find(tokens.begin(),tokens.end(),token)==tokens.end();
      }
    }
    local_exits.push_back({defects,dye_mismatches,std::move(candidate),std::move(auxiliary)});
  };
  std::map<std::pair<double,std::string>,std::size_t> packet_order;
  if(settings.value("_localPortfolio",false))for(const auto &contact:reference.at("contacts"))
    packet_order.emplace(std::make_pair(contact.at("startMs").get<double>(),contact.at("finger").get<std::string>()),packet_order.size());
  auto before_down=[&](const json &a,const json &b){
    if(a.at("startMs")!=b.at("startMs")||packet_order.empty())return a.at("startMs")<b.at("startMs");
    const auto priority=[&](const json &c){
      auto found=packet_order.find({c.at("startMs"),c.at("finger")});
      return found==packet_order.end()?packet_order.size():found->second;
    };
    return priority(a)<priority(b);
  };
  auto evaluate=[&](json candidate,double write_end,const std::set<std::string> &proposed_auxiliary,bool restitched){
    auto &contacts=candidate["contacts"];
    std::stable_sort(contacts.begin(),contacts.end(),before_down);
    auto report=assess(candidate);
    const auto &audit=report.at("timelineAudit");
    if(evidence){
      const auto actual=replayed_ground_carriers(s,contacts,report,begin,write_end);
      carries.packets+=actual.packets;
      carries.carries+=actual.carries;
      carries.thumb_carries+=actual.thumb_carries;
    }
    const auto new_hits=identities(report.at("judgmentHits"),"judgment");
    auto offer_suffix=[&]{
      if(restitched||!scope||!scope->suffix_join)return;
      double last_missing_witness=end;
      const auto missing_witnesses_fit=[&](const json &old_rows,const auto &ids,const char *identity){
        for(const auto &old:old_rows){
          if(ids.count(old.at(identity)))continue;
          const double time=old.at("timeMs");
          if(time<end||time>scope->suffix_limit)return false;
          last_missing_witness=std::max(last_missing_witness,time);
        }
        return true;
      };
      const auto new_inputs=identities(audit.at("physicalInputConsumptions"),"source");
      if(!missing_witnesses_fit(before_audit.at("physicalInputConsumptions"),new_inputs,"source")||
         !missing_witnesses_fit(before.at("judgmentHits"),new_hits,"judgment"))return;
      const auto new_holds=audit.value("holdStartedSources",std::set<std::string>{});
      if(!includes_all(new_holds,old_holds)){
        if(!protected_holds){
          auto observed=sync_state(reference,end);
          if(!observed.value("observed",false))return;
          protected_holds=std::move(observed.at("holdStarted"));
        }
        for(std::size_t oi=0;oi<protected_holds->size();++oi)
          if(protected_holds->at(oi).get<bool>()&&!new_holds.count(s.objects[oi].id))return;
      }
      candidate["report"]=report;
      restitch_seeds.push_back({constraint_errors(report),last_missing_witness,std::move(candidate)});
    };
    if(!includes_all(new_hits,old_hits)){
      for(const auto &hit:before.at("judgmentHits"))
        if(!new_hits.count(hit.at("judgment")))++lost_sources[hit.at("source").get<std::string>()];
      if(evidence&&!evidence->contains("firstLostJudgment")){
        const auto &hits=before.at("judgmentHits");
        const auto lost=std::find_if(hits.begin(),hits.end(),[&](const auto &hit){
          return !new_hits.count(hit.at("judgment"));
        });
        if(lost!=hits.end())(*evidence)["firstLostJudgment"]=*lost;
      }
      ++rejected["lost-judgments"];offer_suffix();return;
    }
    if(!includes_all(identities(audit.at("physicalInputConsumptions"),"source"),old_inputs)||
       !includes_all(audit.value("holdStartedSources",std::set<std::string>{}),old_holds)){
      ++rejected["lost-down-or-hold-activation"];offer_suffix();return;
    }
    const bool changed_dye_or_rules=!includes_all(old_issues,stable_rule_events(report))||
       !includes_all(old_ambiguities,stable_event_rows(audit.at("ambiguities")));
    const bool zipper=scope&&scope->dye_progress&&
      eco_detail::zipper_dye_progress(before,report,reference_begin,write_end);
    const auto defects=constraint_errors(report)+s.ticks.size()-report.at("judgmentHits").size();
    const bool macro_progress=macro_red&&defects<prior_defects;
    if(macro_red&&!macro_progress){++rejected["no-full-defect-progress"];return;}
    if(changed_dye_or_rules&&!zipper&&!macro_progress){
      ++rejected["new-rule-or-dye-defect"];offer_suffix();return;
    }
    const auto policy=assess_finger_scope(s,candidate,design->finger_grants(),report,arc_hand_violations(s,candidate,report));
    if((before_policy.value("fingerScopeSupported",false)&&!policy.value("fingerScopeSupported",false))||
       (before_policy.value("sameHandGeometryCompliant",false)&&!policy.value("sameHandGeometryCompliant",false))){
      ++rejected["finger-policy-regression"];return;
    }
    if(!proposed_auxiliary.empty()){
      auto unresolved=proposed_auxiliary;
      for(const auto &episode:policy.at("extraEpisodes"))
        if(episode.at("status")!="two-index-search-unresolved")unresolved.erase(episode.at("contact"));
      if(!unresolved.empty()||!policy.value("sameHandGeometryCompliant",false)){
        ++rejected["new-auxiliary-without-native-witness"];return;
      }
    }
    const auto motion=review_route_motion(candidate);
    if(motion.at("invalidRouteConditions")>before_motion.at("invalidRouteConditions")||
       ((!scope||scope->target_kind.empty())&&motion.at("yellowRegionCount")>before_motion.at("yellowRegionCount"))||
       motion.at("route").at("untimedDisplacements")>before_motion.at("route").at("untimedDisplacements")){
      ++rejected["motion-regression"];return;
    }
    candidate["report"]=std::move(report);
    candidate["windowPnR"]={{"beginMs",begin},{"endMs",write_end},{"probes",budget.states},
      {"suffixReplayed",true},{"congestionPolicy",congestion?"risk-packets":"full-search"},{"zipperProgress",zipper},
      {"nativeSuffixRestitched",restitched}};
    const auto &peak=motion.at("route").at("peakSpeed");
    candidates.push_back({defects,motion.at("yellowRegionCount").get<std::size_t>(),
      motion.at("yellowEvents").size(),peak.is_number()?peak.get<double>():std::numeric_limits<double>::infinity(),
      std::move(candidate)});
  };
  for(const auto &row:rows){
    checkpoint();
    if(!row.layout.physical_layout.at("search").value("generationCompleted",false)){
      ++rejected["incomplete-window"];continue;
    }
    auto candidate=plan;
    auto &contacts=candidate["contacts"];
    contacts=frozen;
    std::size_t id=0,new_contacts=0;
    std::set<std::string> new_auxiliary;
    for(auto c:row.layout.physical_layout.at("contacts")){
      const auto f=finger(c.at("finger"));
      if(!window_fingers.count(f))continue;
      const auto untouched=std::any_of(prefix.begin(),prefix.end(),[&](const auto *old){
        return old->at("finger")==c.at("finger")&&old->at("startMs")==c.at("startMs")&&old->at("endMs")==c.at("endMs");
      });
      if(untouched)continue;
      // The kernel can grow a base prefix through the repair window. Keep
      // its real down and exterior geometry instead of discarding the
      // continuation because the episode started before the left seam.
      if(f<2&&c.at("startMs")<begin&&c.at("endMs")>begin){
        const auto fixed=std::find_if(prefix.begin(),prefix.end(),[&](const auto *old){
          return old->at("finger")==c.at("finger")&&old->at("startMs")==c.at("startMs")&&old->at("endMs")==begin;
        });
        if(fixed!=prefix.end()&&distance(path_at(c,begin),path_at(**fixed,begin))<=eps){
          const double stop=std::min(end,c.at("endMs").get<double>());
          const auto extension=route_edits::clip_contact(c,begin,stop);
          const auto old=std::find_if(contacts.begin(),contacts.end(),[&](const auto &episode){
            return episode.at("id")==(*fixed)->at("id");
          });
          auto &path=old->at("path");
          for(const auto &k:extension.at("path"))if(k.at("timeMs")>begin)path.push_back(k);
          (*old)["endMs"]=stop;
          auto &sources=old->at("sources");
          for(const auto &id:c.at("sources"))
            if(std::find(sources.begin(),sources.end(),id)==sources.end())sources.push_back(id);
          ++new_contacts;
          continue;
        }
      }
      if(!inside_window(c)){
        const double start=std::max(begin,c.at("startMs").get<double>());
        const double stop=std::min(end,c.at("endMs").get<double>());
        // A generated base episode can spend its placement shoulder beyond
        // the write window. Try its in-window part if none of its authored
        // duties extends across the cut. The original prefix stays frozen.
        if(f>=2||start>=stop||std::any_of(c.at("sources").begin(),c.at("sources").end(),[&](const auto &id){
          const auto found=preparation.source_lookup.find(id);
          return found==preparation.source_lookup.end()||
            s.objects[found->second].time<begin||s.objects[found->second].end>end;
        }))continue;
        c=route_edits::clip_contact(c,start,stop);
      }
      do{c["id"]="eco-pnr-"+std::to_string(id++);}while(occupied_ids.count(c.at("id")));
      if(f>=2)new_auxiliary.insert(c.at("id"));
      contacts.push_back(std::move(c));
      ++new_contacts;
    }
    if(!new_contacts&&frozen.size()==plan.at("contacts").size()&&
       (!scope||!scope->admission_layout||contacts==reference.at("contacts"))){
      ++rejected["no-editable-contact"];continue;
    }
    std::stable_sort(contacts.begin(),contacts.end(),before_down);
    prescreen(prescreen,std::move(candidate),std::move(new_auxiliary),true);
  }
  if(motion_mode){
    std::vector<std::tuple<std::size_t,std::size_t,std::size_t,double,std::size_t>> order;
    order.reserve(local_exits.size());
    for(std::size_t i=0;i<local_exits.size();++i){
      const auto m=review_route_motion(local_exits[i].layout);
      const auto &p=m.at("route").at("peakSpeed");
      const double peak=p.is_number()?p.get<double>():std::numeric_limits<double>::infinity();
      order.emplace_back(local_exits[i].defects,m.at("yellowRegionCount").get<std::size_t>(),m.at("yellowEvents").size(),peak,i);
    }
    std::stable_sort(order.begin(),order.end());
    std::vector<LocalExit> sorted;sorted.reserve(local_exits.size());
    for(const auto &row:order)sorted.push_back(std::move(local_exits[std::get<4>(row)]));
    local_exits=std::move(sorted);
  }else{
    std::stable_sort(local_exits.begin(),local_exits.end(),[](const auto &a,const auto &b){return std::tie(a.defects,a.dye_mismatches)<std::tie(b.defects,b.dye_mismatches);});
  }
  const std::size_t max_full_checks=macro_red?local_exits.size():motion_mode?8u:3u;
  std::size_t full_checks=0;
  for(auto &exit:local_exits){
    if(full_checks==max_full_checks||repair_work_exhausted())break;
    checkpoint();
    ++full_checks;
    evaluate(std::move(exit.layout),end,exit.auxiliary,false);
  }
  if(candidates.empty()&&!restitch_seeds.empty()&&!repair_work_exhausted()&&budget.states<budget.maximum_states){
    std::stable_sort(restitch_seeds.begin(),restitch_seeds.end(),[](const auto &a,const auto &b){return a.defects<b.defects;});
    const std::set<double> joins{*scope->suffix_join,scope->suffix_limit};
    std::size_t attempts_left=0;
    for(const double join:joins)for(const auto &seed:restitch_seeds)
      attempts_left+=seed.last_missing_witness<=join;
    for(const double join:joins){
      if(repair_work_exhausted()||!candidates.empty())break;
      const auto baseline_sync=sync_state(plan,join);
      for(const auto &seed:restitch_seeds){
        if(repair_work_exhausted()||budget.states>=budget.maximum_states)break;
        // A join before a known lost witness cannot own its recovery.
        // Reserve search budget for eligible later joins.
        if(seed.last_missing_witness>join)continue;
        auto suffix_settings=settings;
        const auto remaining=budget.maximum_states-budget.states;
        suffix_settings["maximumPnrWindowStates"]=std::max(std::size_t(1),remaining/attempts_left--);
        PnrWindowScope suffix_scope;
        suffix_scope.admission_layout=&reference;
        suffix_scope.admission_begin=reference_begin;
        suffix_scope.dye_progress=scope->dye_progress;
        suffix_scope.target_kind=scope->target_kind;
        suffix_scope.target_interval=scope->target_interval;
        for(const auto &contact:seed.layout.at("contacts")){
          if(finger(contact.at("finger"))<2&&contact.at("startMs")>=end&&contact.at("endMs")<=join)
            suffix_scope.editable_contact_ids.insert(contact.at("id"));
        }
        json suffix_evidence;
        suffix_scope.target_kind=scope->target_kind;
        auto suffixes=replan_pnr_window(context,seed.layout,end,join,suffix_settings,&suffix_scope,&suffix_evidence,cache);
        budget.states+=suffix_evidence.value("probes",std::size_t(0));
        for(auto &joined:suffixes){
          const auto new_sync=sync_state(joined,join);
          if(!compatible_suffix_state(*design,baseline_sync,new_sync,plan,joined,join)){
            ++rejected["non-isomorphic-suffix-state"];
            continue;
          }
          std::set<std::string> extras;
          for(const auto &c:joined.at("contacts"))if(finger(c.at("finger"))>=2&&!occupied_ids.count(c.at("id")))extras.insert(c.at("id"));
          evaluate(std::move(joined),join,extras,true);
        }
        if(evidence)(*evidence)["suffixContinuation"].push_back({{"joinMs",join},{"search",std::move(suffix_evidence)}});
      }
    }
  }
  if(evidence){
    (*evidence)["outcome"]=candidates.empty()?"no-native-suffix-admission":"candidates-ready";
    (*evidence)["admissibleExits"]=candidates.size();
    (*evidence)["suffixSeeds"]=restitch_seeds.size();
    for(const auto *field:{"zipperProgress","nativeSuffixRestitched"})
      (*evidence)[field]=std::count_if(candidates.begin(),candidates.end(),[&](const auto &row){
        return row.layout.at("windowPnR").value(field,false);
      });
    (*evidence)["rejectedExits"]=rejected;
    (*evidence)["lostJudgmentSources"]=lost_sources;
    (*evidence)["locallyAdmissibleExits"]=local_exits.size();
    (*evidence)["fullCandidateChecks"]=full_checks;
    (*evidence)["nativeFourDownPackets"]=carries.packets;
    (*evidence)["nativeGroundDownArcCarries"]=carries.carries;
    (*evidence)["nativeThumbGroundDownArcCarries"]=carries.thumb_carries;
  }
  std::stable_sort(candidates.begin(),candidates.end(),[&](const auto &left,const auto &right){
    if(!macro_mode)return left.defects<right.defects;
    return std::tie(left.defects,left.yellow_regions,left.yellow_events,left.peak_speed)<
           std::tie(right.defects,right.yellow_regions,right.yellow_events,right.peak_speed);
  });
  std::vector<json> proposals;
  proposals.reserve(candidates.size());
  for(auto &candidate:candidates)proposals.push_back(std::move(candidate.layout));
  return proposals;
}

std::vector<std::string> default_generation_fingers(){
  std::vector<std::string> out;
  for(int f:global_detail::generation_order())out.push_back(layout_detail::owners[f]);
  return out;
}
PreparedGlobalPnr prepare_global_pnr(const DesignSpec &design,const json &settings,bool for_eco){
  SolveToolScope tools(design.source(),explicit_tool_request(design.tools()));
  MotionFrame frame(design.source());
  auto graph=synthesize_macros(design);
  PhrasePartitionOptions options;
  options.target_bars=settings.value("phraseTargetBars",4);
  options.maximum_bars=settings.value("phraseMaximumBars",16);
  auto partition=partition_phrases(design,options);
  auto context=prepare_phrase_search(partition.design,project_phrase_actions(partition,graph),
    settings.value("congestion",for_eco));
  return {std::move(partition),std::move(context)};
}

namespace {
json solve_pnr(const PreparedGlobalPnr &prepared,const json &settings,int mode,const Necessity &grants,json *draft,
    std::chrono::steady_clock::time_point started,std::chrono::steady_clock::time_point *draft_ready,
    const PhraseCarryover *carryover){
  const auto &design=*prepared.partition.design;
  const auto &s=design.source();
  SolveToolScope tools(s,explicit_tool_request(design.tools()));
  auto config=settings;config["_phraseGenerationMode"]=mode;
  PnrBudget budget;
  budget.maximum_states=work_usage.probeChecks<work_limits.probeChecks?work_limits.probeChecks-work_usage.probeChecks:0;
  auto seed=search_phrase_layout(prepared,budget,config,draft_ready,carryover);
  auto plan=std::move(seed.physical_layout);
  const auto ground=replayed_ground_carriers(s,plan.at("contacts"),plan.at("report"),-INFINITY,INFINITY);
  plan["search"]["nativeFourDownPackets"]=ground.packets;
  plan["search"]["nativeGroundDownArcCarries"]=ground.carries;
  plan["search"]["nativeThumbGroundDownArcCarries"]=ground.thumb_carries;
  auto policy=assess_finger_scope(s,plan,grants,plan.at("report"),arc_hand_violations(s,plan,plan.at("report")));
  plan["fingerPolicy"]=policy;
  auto gate=global_detail::coarse_drc_assessment(s,plan,plan.at("report"),plan.at("search").value("generationCompleted",false));
  gate["passed"]=gate.at("passed").get<bool>()&&plan.at("report").at("coverage")==1.&&plan.at("report").at("issues").empty();
  plan["search"]["coarseDrcSignoff"]=gate;
  if(draft)*draft={{"format","native-initial-draft/1"},{"stage","before-internal-repair"},{"coarseDrcSignoff",gate},{"search",plan.at("search")},
    {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},
    {"missedJudgments",design.source().ticks.size()-plan.at("report").at("judgmentHits").size()},
    {"actualWrongHandEvents",actual_arc_hand_event_count(s,plan,plan.at("report"))},
    {"redLineClear",plan.at("report").at("issues").empty()&&plan.at("report").at("timelineAudit").at("ambiguities").empty()&&policy.value("accepted",false)},
    {"motion",review_route_motion(plan)}};
  if(draft){(*draft)["shapeWitnesses"]=json::array();for(const auto &c:plan.at("contacts"))
    if(c.contains("upstreamShapeWitness"))(*draft)["shapeWitnesses"].push_back(c);}
  if(draft&&settings.value("captureInitialLayout",false))(*draft)["physicalLayout"]={{"format",plan.at("format")},{"contacts",plan.at("contacts")}};
  return plan;
}
}

json run_global_pnr(const PreparedGlobalPnr &prepared,const json &settings,int mode,json *draft,
    std::chrono::steady_clock::time_point *draft_ready,const PhraseCarryover *carryover){
  return solve_pnr(prepared,settings,mode,prepared.partition.design->finger_grants(),draft,
    std::chrono::steady_clock::now(),draft_ready,carryover);
}

json run_global_pnr(const DesignSpec &design,const json &settings,int mode,json *draft,
    std::chrono::steady_clock::time_point *draft_ready,std::shared_ptr<const PhraseSearchContext> *shared_search){
  const auto started=std::chrono::steady_clock::now();
  auto prepared=prepare_global_pnr(design,settings,shared_search!=nullptr);
  if(shared_search)*shared_search=prepared.context;
  return solve_pnr(prepared,settings,mode,design.finger_grants(),draft,started,draft_ready,nullptr);
}

json run_global_pnr(const judgment::Source &s,const json &settings,int mode,const Necessity &grants,json *draft,double *seconds,
    std::chrono::steady_clock::time_point *draft_ready){
  const auto started=std::chrono::steady_clock::now();
  const auto design=elaborate(s,explicit_tool_request(solve_tool_invocations()));
  if(seconds)*seconds=0.;
  return solve_pnr(prepare_global_pnr(design,settings,false),settings,mode,grants,draft,started,draft_ready,nullptr);
}


namespace {
class ContinuousGlobalPnR final:public GlobalPnRStrategy {
public:
  LayoutSeed place_and_route(const DesignSpec &design,const MacroGraph &graph,const DrcOracle &oracle,PnrBudget &budget) const override {
    if(&oracle.design().source()!=&design.source()||&graph.design->source()!=&design.source())
      throw std::invalid_argument("PnR design/Oracle/graph ownership mismatch");
    SolveToolScope tools(design.source(),explicit_tool_request(design.tools()));
    const auto partition=partition_phrases(design);
    return search_phrase_layout(design,partition,project_phrase_actions(partition,graph),budget);
  }
};
}
const GlobalPnRStrategy &global_pnr_strategy(){static const ContinuousGlobalPnR strategy;return strategy;}
}

namespace arcaea::schedule::eda {
json first_unmet_layout_certificate(const Necessity &n,const json &r){return global_detail::first_unmet_certificate(n,r);}
std::size_t layout_constraint_errors(const json &r){return global_detail::constraint_errors(r);}
}

