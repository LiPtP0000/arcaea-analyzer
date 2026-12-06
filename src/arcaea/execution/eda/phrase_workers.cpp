#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/work_budget.hpp"
#include "arcaea/execution/planning_budget.hpp"
#include "arcaea/execution/robustness.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <thread>
#include <cstdlib>

namespace arcaea::schedule::eda {
PhraseBatch search_phrase_jobs(const DesignSpec &prototype,
    std::shared_ptr<const PhraseActionGraph> graph,const std::vector<PhraseJob> &jobs,
    PnrBudget &budget,const json &settings){
  PhraseBatch batch;batch.results.resize(jobs.size());
  int environment_limit=8;
  if(const auto *value=std::getenv("ARCAEA_NATIVE_THREADS")){
    char *end=nullptr;const long parsed=std::strtol(value,&end,10);
    if(end!=value&&*end=='\0'&&parsed>0)environment_limit=int(std::min(parsed,8L));
  }
  const int requested=std::clamp(settings.value("phraseThreads",std::min(2,environment_limit)),1,8);
  const auto count=std::min<std::size_t>(jobs.size(),std::min(requested,environment_limit));
  batch.execution={{"threads",count},{"nestedPools",false},{"workerLocalSourceCaches",true},{"sharedImmutableInteriors",true},
    {"deterministicJobOrder",true},{"jobs",jobs.size()},{"signoffIssued",false}};
  if(jobs.empty())return batch;
  if(!graph||graph->graph.design->source().input()!=prototype.source().input())
    throw std::invalid_argument("Parallel phrase jobs belong to another AFF");
  if(!graph->whole_note_actions)
    throw std::invalid_argument("Phrase jobs require the immutable whole-Note action graph");
  // Divide the caller's remaining optional work, instead of silently giving
  // every thread a new whole-chart budget. Mandatory final replay may finish
  // after a share expires, exactly as in the serial native path.
  auto share=[&](std::size_t total,std::size_t used){return (total>used?total-used:0)/jobs.size();};
  WorkLimits caps;
  caps.replayChecks=share(work_limits.replayChecks,work_usage.replayChecks);
  caps.probeChecks=share(work_limits.probeChecks,work_usage.probeChecks);
  caps.checkpoints=share(work_limits.checkpoints,work_usage.checkpoints);
  caps.stageReplayChecks=std::min(caps.replayChecks,work_limits.stageReplayChecks);
  const auto probes=share(budget.maximum_states,budget.states);
  std::vector<WorkUsage> usage(jobs.size());std::vector<std::size_t> spent(jobs.size());
  std::vector<json> template_work(jobs.size());
  std::vector<std::exception_ptr> errors(jobs.size());std::vector<std::exception_ptr> startup(count);
  std::atomic<std::size_t> next{0},running{0},maximum_running{0};
  auto work=[&](std::size_t worker){
    try{
      // AFF-derived facts and projection are immutable values with stable
      // native indices. Only Source's lazy caches need a distinct owner.
      DesignSpec design(std::make_shared<const judgment::Source>(prototype.source().input()),
        prototype.input_duties(),prototype.responsibility_facts(),prototype.finger_grants(),
        prototype.tools(),prototype.profile(),prototype.projection());
      SolveToolScope tools(design.source(),explicit_tool_request(design.tools()));
      NominalAcceptanceScope acceptance;
      for(;;){auto index=next.fetch_add(1);if(index>=jobs.size())break;
        const auto active=running.fetch_add(1)+1;auto observed=maximum_running.load();
        while(observed<active&&!maximum_running.compare_exchange_weak(observed,active)){}
        WorkOperation operation(caps);WholePlanningBudget planning;PnrBudget local;local.maximum_states=probes;
        try{
          if(settings.value("phraseInnerKernel",std::string("notes"))=="notes")
          {
            const auto &job=jobs[index];
            const auto started=std::chrono::steady_clock::now();
            const bool deriving=bool(job.reuse_partition);
            const bool replaying=job.precomputed&&!job.precomputed->empty()&&job.precomputed->front().boundary.contains("templateFromPhrase");
            batch.results[index]=derive_phrase_template(design,graph,job,local,settings);
            if(batch.results[index].empty())batch.results[index]=reuse_phrase_notes(design,graph,job,local,settings);
            if(deriving||replaying)template_work[index]={{"phrase",job.phrase.id},
              {"transform",phrase_transform_name(job.phrase.reuse->transform)},
              {"stage",deriving?"derive":"actual-entry-replay"},{"candidateRows",batch.results[index].size()},
              {"fallback",batch.results[index].empty()},
              {"outcome",batch.results[index].empty()?(deriving?"no-valid-isolated-template":"entry-incompatible"):"admitted"},
              {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
            if(batch.results[index].empty())batch.results[index]=search_phrase_notes(design,graph,jobs[index].phrase,jobs[index].entry,local,settings);
          }
          else batch.results[index]=search_phrase(design,graph,jobs[index].phrase,jobs[index].entry,local,settings);
        }
        catch(...){errors[index]=std::current_exception();}
        usage[index]=work_usage;spent[index]=local.states;running.fetch_sub(1);
      }
    }catch(...){startup[worker]=std::current_exception();}
  };
  std::vector<std::thread> threads;
  try{for(std::size_t i=1;i<count;++i)threads.emplace_back(work,i);work(0);}
  catch(...){for(auto &thread:threads)if(thread.joinable())thread.join();throw;}
  for(auto &thread:threads)thread.join();
  for(std::size_t i=0;i<jobs.size();++i){
    work_usage.replayChecks+=usage[i].replayChecks;work_usage.probeChecks+=usage[i].probeChecks;
    work_usage.checkpoints+=usage[i].checkpoints;budget.states+=spent[i];
  }
  batch.execution["maximumConcurrentJobs"]=maximum_running.load();
  batch.execution["optionalReplayShare"]=caps.replayChecks;
  batch.execution["optionalProbeShare"]=caps.probeChecks;
  batch.execution["expansionShare"]=probes;
  batch.execution["phraseTemplateWork"]=json::array();
  for(const auto &record:template_work)if(!record.is_null())batch.execution["phraseTemplateWork"].push_back(record);
  for(const auto &error:startup)if(error)std::rethrow_exception(error);
  for(const auto &error:errors)if(error)std::rethrow_exception(error);
  return batch;
}
}
