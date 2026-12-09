#include "arcaea/execution/eda/eco_operator_audit.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/eda/sky_hand_polish.hpp"
#include <array>
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/route_edits.hpp"
#include <chrono>
#include <limits>
#include <string_view>
#include "arcaea/execution/eda/eco_pnr_detail.hpp"

namespace arcaea::schedule::eda {
using namespace eco_pnr_detail;

bool layout_red_clear(const judgment::Source &s,const json &plan){
 const auto &report=plan.at("report");
 const auto &policy=plan.at("fingerPolicy");
 return refinement_nominal_clean(report)&&policy.value("accepted",false)&&
   policy.value("fingerScopeSupported",false)&&legality_defects(s,report).empty();
}

json legalize_layout_seed(const judgment::Source &s,const json &input,const json &settings,
                          const PhraseSearchContext *shared_window_search){
 EcoOperatorAudit operator_audit(settings.value("auditDirectedRepairs",settings.value("diagnosticTimings",false)));
 NominalAcceptanceScope acceptance;
 const auto started=std::chrono::steady_clock::now();
 const auto replay_begin=work_usage.replayChecks;
 auto result=input;
 std::shared_ptr<const DesignSpec> owned_design;
 if(!shared_window_search)owned_design=std::make_shared<const DesignSpec>(elaborate(s,explicit_tool_request(validated_technique_invocations(s,input))));
 const auto &design=shared_window_search?window_search_design(*shared_window_search):*owned_design;
 std::shared_ptr<const PhraseSearchContext> window_search;
 DrcOracle oracle(design.source());
 {
  struct MandatoryReplay {
   std::chrono::steady_clock::time_point previous=repair_deadline;
   MandatoryReplay(){repair_deadline=std::chrono::steady_clock::time_point::max();}
   ~MandatoryReplay(){repair_deadline=previous;}
  } mandatory;
  result["report"]=oracle.assess(result);
 }
 auto policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
   arc_hand_violations(design.source(),result,result.at("report")));
 auto clean_empty_auxiliary=[&]{
  if(std::none_of(policy.at("extraEpisodes").begin(),policy.at("extraEpisodes").end(),[](const auto &episode){
   return episode.at("admissionSources").empty()&&episode.at("incidentalContinuousSources").empty()&&
     episode.at("holdActivationSources").empty()&&episode.at("carrierAcquisitionSources").empty();
  }))return;
  result=remove_unused_auxiliary(design.source(),result);
  policy=result.at("fingerPolicy");
 };
 const auto maximum_span=std::clamp(settings.value("maximumLegalityWindowMs",5000.),480.,12000.);
 auto targets=[&]{
   auto queue=legality_defects(design.source(),result.at("report"));
   enqueue_scope_targets(s,queue,result,policy,maximum_span);
   return queue;
 };
 const auto initial=targets().size();
 const auto maximum_windows=std::clamp(settings.value("maximumLegalityWindows",32),0,256);
 const auto maximum_seconds=settings.contains("maximumLegalitySeconds")?
  std::clamp(settings.at("maximumLegalitySeconds").get<double>(),0.,120.):std::numeric_limits<double>::infinity();
 json audit=json::array();
 EcoCommitCache ledger(design);
 std::size_t committed=0;
 bool exhausted=false;
 const char *stop_reason="no-admitted-local-route";
 try{
  RepairBudget budget(0.);
  if(!repair_work_exhausted())clean_empty_auxiliary();
  const bool portfolio=settings.value("_localPortfolio",false);
  const auto base_replays=repair_work_end;
  const auto stage_cap=std::min({budget.previous_work_end,work_limits.replayChecks,
    base_replays+std::min(std::size_t(1024),work_limits.stageReplayChecks)});
  auto best_remaining=initial;
  int windows=0,directed_windows=0;
  const auto target_key=[](const EcoTarget &target){
   return std::tuple{target.kind!="finger-authorization",target.begin,target.end,target.kind,target.source,target.related_source};
  };
  using TargetKey=decltype(target_key(EcoTarget{}));
  std::array<std::array<std::optional<TargetKey>,3>,2> cursor;
  using AttemptKey=std::tuple<TargetKey,std::vector<std::string>,bool,int,double,double>;
  std::map<AttemptKey,double> failed_windows;
  while(windows<maximum_windows&&s.issues.empty()){
   auto defects=targets();
   if(defects.empty())break;
   std::stable_sort(defects.begin(),defects.end(),[&](const auto &a,const auto &b){return target_key(a)<target_key(b);});
   bool changed=false;
   std::set<std::tuple<double,double,std::set<std::string>,std::set<std::string>,std::string>> attempted_windows;
   std::map<TargetKey,std::map<std::string,std::size_t>> missing_sources;
   // Finish the directed candidates before any one cause spends the common
   // replay allowance enumerating full PnR exits. Rebuild after each commit
   // and resume the round after its target, so early failures cannot starve
   // unchanged later targets by repeatedly using the same window allowance.
   for(const bool window_search_pass:{false,true}){
   auto &attempted=window_search_pass?windows:directed_windows;
   for(int expansion=0;expansion<3&&attempted<maximum_windows;++expansion){
    auto &previous=cursor[window_search_pass][expansion];
    const auto resume=previous?std::upper_bound(defects.begin(),defects.end(),*previous,
     [&](const auto &key,const auto &defect){return key<target_key(defect);}):defects.begin();
    const auto offset=std::size_t(resume-defects.begin());
    for(std::size_t visited=0;visited<defects.size();++visited){
     const auto &defect=defects[(offset+visited)%defects.size()];
     previous=target_key(defect);
     EcoLegalityTarget target{defect.begin,defect.end,defect.kind,defect.source};
     target.dye_release=defect.dye_release;
     if(defect.kind=="finger-authorization")target.unauthorized_episodes.insert(defect.contacts.begin(),defect.contacts.end());
     const auto grants=legality_auxiliary_grants(design,defect.begin,defect.end,defect.kind=="finger-authorization");
     const auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==defect.source;});
     repair_checkpoint();
     if(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>=maximum_seconds){
      stop_reason="wall-clock-watchdog";
      throw RepairDeadlineReached{};
     }
     const double padding=120.*(1<<expansion);
     double first=defect.begin-padding,last=defect.end+padding;
     for(const auto &contact:result.at("contacts"))if((base_finger(contact)||
       !admitted_eco_grants(policy,contact.at("id"),grants).empty())&&
       std::find(defect.contacts.begin(),defect.contacts.end(),contact.at("id").get<std::string>())!=defect.contacts.end()){
      const double left=std::min(first,contact.at("startMs").get<double>()),right=std::max(last,contact.at("endMs").get<double>());
      if(right-left<=maximum_span){first=left;last=right;}
     }
     if(expansion>0&&!defect.source.empty()){
      if(object!=s.objects.end()&&object->end-object->time+2*padding<=maximum_span){
       first=std::min(first,object->time-padding);
       last=std::max(last,object->end+padding);
      }
      // A reported E006 may be downstream of an actual premature release.
      // Its causal acquisition must be writable before a replan can move it.
      if(defect.kind=="E006"&&object!=s.objects.end()&&object->kind=="arc"){
       const auto color=int(object->arc.color);
       const double cooldown=design.techfile().judgment_rules().at("dye").at("maximumCooldownMs");
       const auto &dye=result.at("report").at("timelineAudit").at("dye");
       for(auto it=dye.rbegin();it!=dye.rend();++it)if(it->at("kind")=="cooldown-start"&&it->at("color")==color&&
         it->at("timeMs").get<double>()<=defect.begin&&it->at("timeMs").get<double>()+cooldown>=defect.begin){
        for(const auto &contact:result.at("contacts"))if(contact.at("id")==it->at("contact")&&base_finger(contact)){
         const double origin=contact.at("startMs").get<double>()-padding;
         if(last-origin<=maximum_span)first=std::min(first,origin);
         break;
        }
        break;
       }
      }
     }
     if(expansion==2)include_crossing_defect_contacts(result.at("contacts"),defect,policy,grants,
       target.unauthorized_episodes,maximum_span,first,last);
     if(window_search_pass)if(const auto found=missing_sources.find(target_key(defect));found!=missing_sources.end()){
      std::vector<std::pair<std::size_t,std::string>> ranked;
      for(const auto &[source,count]:found->second)ranked.emplace_back(count,source);
      std::sort(ranked.rbegin(),ranked.rend());
      for(const auto &entry:ranked){
       const auto &source=entry.second;
       const auto note=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==source;});
       if(note==s.objects.end())continue;
       const auto &parameters=design.techfile().judgment_rules().at("parameters");
       const double shoulder=std::max(parameters.at("bigPureMs").get<double>(),parameters.at("earlyLostMs").get<double>())+
         layout_detail::margin_ms();
       const double left=std::min(first,note->time-shoulder),right=std::max(last,note->end+layout_detail::margin_ms());
       if(right-left<=maximum_span){first=left;last=right;}
      }
     }
     const AttemptKey attempt_key{target_key(defect),defect.contacts,window_search_pass,expansion,first,last};
     if(portfolio&&failed_windows.count(attempt_key))continue;
     if(!window_search_pass)++attempted;
     auto local_settings=settings;
     const auto &search=judgment::definition("execution").at("search");
     const int normal_width=settings.value("beamWidth",search.at("beamWidth").get<int>());
     const int narrow_width=4<<expansion;
     const bool coupled=!grants.empty()||defect.kind=="dye-ambiguity"||defect.kind=="dye-cascade";
     local_settings["beamWidth"]=std::clamp(coupled?std::max(narrow_width,normal_width):narrow_width,
       1,search.at("maximumBeamWidth").get<int>());
     json event={{"defect",defect.kind},{"source",defect.source},{"startMs",first},{"endMs",last},
       {"beamWidth",local_settings.at("beamWidth")},{"mechanism",window_search_pass?"window-pnr":"directed"},
       {"accepted",false}};
     if(live_telemetry_enabled()){
      const std::string sub=window_search_pass?"窗口重排(扩窗"+std::to_string(expansion)+")":"定向修补(扩窗"+std::to_string(expansion)+")";
      const std::string cand=live_defect_label(defect.kind)+(defect.source.empty()?"":" "+defect.source);
      live_report_move(sub,cand,"正在排查"+cand+" (束宽="+std::to_string(local_settings.at("beamWidth").get<int>())+")",
        false,std::make_pair(first,last),int(defects.size()),-1);
     }
     struct DeferredRepair {
      EcoCommitResult transaction;
      json event;
      int yellow;
      std::string_view operation;
     };
     std::optional<DeferredRepair> deferred;
     auto apply_transaction=[&](EcoCommitResult transaction,std::string_view operation){
      const std::string delta=live_telemetry_enabled()?describe_layout_delta(result,transaction.layout):std::string();
      result=std::move(transaction.layout);
      policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
        arc_hand_violations(design.source(),result,result.at("report")));
      committed+=transaction.committed;
      operator_audit.commit(operation);
      event["accepted"]=changed=true;
      event["suffixVerifiedByFreshReplay"]=true;
      event.erase("reason");
      if(live_telemetry_enabled()){
       const std::string cand=live_defect_label(defect.kind)+(defect.source.empty()?"":" "+defect.source);
       live_report_move(window_search_pass?"窗口重排":"定向修补",cand,
         "✓ "+delta,true,std::make_pair(first,last),int(targets().size()),-1,true);
      }
      if(!repair_work_exhausted())clean_empty_auxiliary();
     };
     auto apply_deferred=[&]{
      if(changed||!deferred)return;
      if(event.contains("windowSearch"))deferred->event["windowSearch"]=std::move(event["windowSearch"]);
      event=std::move(deferred->event);
      apply_transaction(std::move(deferred->transaction),deferred->operation);
     };
     auto try_transaction=[&](json proposal,bool preserve_route_peak=false,std::string_view explicit_operator={}){
      if(proposal.is_null()){event["reason"]="no-window-route";return;}
      const auto operation=explicit_operator.empty()?
        EcoOperatorScope::name(window_search_pass?"window-pnr":"unattributed-directed"):explicit_operator;
      operator_audit.proposal(operation);
      auto expected=target;
      expected.preserve_route_peak=preserve_route_peak;
      if(window_search_pass&&proposal.contains("windowPnR")){
       const auto &route=proposal.at("windowPnR");
       if(route.value("zipperProgress",false))expected.zipper_window=judgment::Interval{
         route.at("beginMs"),route.value("searchEndMs",route.at("endMs").get<double>())};
       expected.preserved_down_contacts=preserve_down_identities(result,proposal,target.unauthorized_episodes);
       event["preservedDownIdentities"]=expected.preserved_down_contacts.size();
      }
      auto cone=legality_cone(design,result,proposal,first,last,policy,grants,target.unauthorized_episodes);
      if(!cone){event["reason"]="unchanged-or-unauthorized-window-route";return;}
      event.erase("reason");
      if(live_telemetry_enabled()){
       const std::string delta=describe_layout_delta(result,proposal);
       const std::string cand=live_defect_label(defect.kind)+(defect.source.empty()?"":" "+defect.source);
       live_report_move(window_search_pass?"窗口重排":"定向修补",cand,"尝试: "+delta,false,std::make_pair(first,last));
      }
      auto transaction=commit_eco_components(design,result,proposal,*cone,&ledger,&expected);
      event["components"]=std::move(transaction.components);
      if(!transaction.committed)return;
      // Keep an admitted timed yellow route available while looking for
      // another red repair that leaves the yellow count unchanged.
      const auto evidence=std::find_if(event.at("components").rbegin(),event.at("components").rend(),
        [](const auto &component){return component.value("accepted",false);});
      const auto record_route=[&](json &audit){
       if(expected.zipper_window)audit["zipperProgress"]=true;
       if(window_search_pass&&proposal.at("windowPnR").value("nativeSuffixRestitched",false))
        audit["nativeSuffixRestitched"]=true;
      };
      if(evidence!=event.at("components").rend()&&evidence->at("afterYellowCount")>evidence->at("beforeYellowCount")){
       const int yellow=evidence->at("afterYellowCount");
       if(!deferred||yellow<deferred->yellow){
        auto audit=event;
        record_route(audit);
        audit["startMs"]=first;
        audit["endMs"]=last;
        audit["yellowDeferred"]=true;
        deferred=DeferredRepair{std::move(transaction),std::move(audit),yellow,operation};
       }
       return;
      }
      record_route(event);
      apply_transaction(std::move(transaction),operation);
     };
     const auto stage_end=repair_work_end;
     try{
     struct TargetBudget {
      std::size_t previous=repair_work_end;
      ~TargetBudget(){repair_work_end=previous;}
     } target_budget;
     if(portfolio)repair_work_end=std::min(stage_end,work_usage.replayChecks+
       std::size_t(window_search_pass?192:64)*(1+expansion));
     if(!window_search_pass){
     std::optional<double> same_hand_span;
     auto try_down_transaction=[&](json proposal){
      repair_checkpoint();
      try_transaction(proposal);
      if(changed||object==s.objects.end()||!policy.value("fingerScopeSupported",false)||
         policy.at("extraEpisodes").empty())return changed;
      if(!same_hand_span){
       const auto geometry=eco_detail::gate_same_hand_geometry(result);
       same_hand_span=geometry.is_null()?0.:geometry.at("peakSpanCoordinates").get<double>();
      }
      if(*same_hand_span>0.)fit_down_with_same_hand_arc(s,*object,result,proposal,first,last,*same_hand_span,[&](json candidate){
       repair_checkpoint();
       try_transaction(std::move(candidate));
       event["coupledDownArcCandidates"]=event.value("coupledDownArcCandidates",0)+1;
       return changed;
      });
      return changed;
     };
     if(portfolio&&defect.kind=="finger-authorization")
      repair_scope_edge(s,result,policy,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&expansion<=1&&defect.kind=="finger-authorization")
      offer_four_down_base_carriers(design,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       proposal["report"]=ledger.assess(design,proposal);
       try_transaction(std::move(proposal));
       event["fourDownBaseCarriers"]=event.value("fourDownBaseCarriers",0)+1;
       return changed;
      });
     if(!changed&&expansion<=1&&defect.kind=="finger-authorization"&&!defect.related_source.empty())
      transfer_unauthorized_hold(design.source(),result,policy,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       event["holdAuthorizationTransfers"]=event.value("holdAuthorizationTransfers",0)+1;
       return changed;
      });
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last))
       try_transaction(std::move(*route),false,"restore_base_arc_roles");
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      for(const double cut:unauthorized_arc_tail_clocks(design.source(),result,policy,defect)){
       repair_checkpoint();
       if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last,cut,true))try_transaction(std::move(*route),false,"restore_base_arc_roles");
       if(changed)break;
       if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last,cut))try_transaction(std::move(*route),false,"restore_base_arc_roles");
       if(changed)break;
      }
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      separate_auxiliary_down(design.source(),result,policy,defect,first,last,[&](json proposal){
       repair_checkpoint();
       proposal["report"]=ledger.assess(design,proposal);
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      graft_unauthorized_arc(design.source(),result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&expansion==0&&defect.kind=="finger-authorization"){
      const double original_end=last;
      // A licensed packet can free a base index by splitting its idle span.
      // Include its retained re-entry tail in the same bounded transaction.
      for(const auto &contact:result.at("contacts"))
       if(base_finger(contact)&&contact.at("startMs").get<double>()<defect.end&&
          contact.at("endMs").get<double>()>defect.begin&&contact.at("endMs").get<double>()-first<=maximum_span)
        last=std::max(last,contact.at("endMs").get<double>());
      redistribute_excess_downs(result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
      if(changed)event["endMs"]=last;
      else last=original_end;
     }
     if(defect.kind=="missing-down"&&object!=s.objects.end())
      recover_discrete_down(design.source(),*object,result,first,last,try_down_transaction);
     if(!changed&&expansion==0&&object!=s.objects.end()&&
         defect.kind=="missing-down"){
      const double original_end=last;
      for(const auto &c:result.at("contacts"))if(base_finger(c)&&
          c.at("startMs").get<double>()<defect.end+padding&&c.at("endMs").get<double>()>defect.begin-padding&&
          c.at("endMs").get<double>()-first<=maximum_span)last=std::max(last,c.at("endMs").get<double>());
      recover_down_between_duties(s,*object,result,first,last,try_down_transaction);
      if(changed)event["endMs"]=last;else last=original_end;
     }
     if(!changed&&defect.kind=="E007"&&object!=s.objects.end())
      advance_ground_down_to_arc(s,*object,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&defect.kind=="E007")try_transaction(advance_required_entry(design.source(),result,defect),false,"advance_required_entry");
     if(!changed&&expansion==0&&defect.kind=="E006"&&object!=s.objects.end())
      reset_opposite_dye_before_arc(design.source(),*object,result,first,last,maximum_span,[&](json proposal,double begin,double end){
       repair_checkpoint();
       const double original_begin=first,original_end=last;
       first=begin;last=end;
       try_transaction(std::move(proposal));
       event["oppositeDyeReentries"]=event.value("oppositeDyeReentries",0)+1;
       if(changed){event["startMs"]=first;event["endMs"]=last;}
       else{first=original_begin;last=original_end;}
       return changed;
      },portfolio);
     if(defect.kind=="T001")try_transaction(offload_rolled_down(result,defect),false,"offload_rolled_down");
     if(!changed&&expansion<=1&&defect.kind=="E001"&&object!=s.objects.end())
      cover_activated_hold_gap(design.source(),*object,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       event["activatedHoldGapCandidates"]=event.value("activatedHoldGapCandidates",0)+1;
       return changed;
      });
     if(!changed&&portfolio&&expansion<=1&&defect.kind=="E001"&&object!=s.objects.end())
      visit_open_arc_window(s,*object,result,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&expansion<=1&&defect.kind=="E001"&&object!=s.objects.end())
      cover_missing_arc(s,*object,result,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       event["arcVisitCandidates"]=event.value("arcVisitCandidates",0)+1;
       return changed;
      });
     if(!changed&&expansion==0&&defect.kind=="E001"&&object!=s.objects.end()&&object->kind=="arc"){
      const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
      for(const auto &proof:design.finger_grants().certificates){
       const auto grant=grants.find(proof.at("id"));
       if(grant==grants.end()||proof.at("minimumDistinctFingers")!=5)continue;
       const auto &controls=proof.at("continuousSources");
       if(std::find(controls.begin(),controls.end(),object->id)==controls.end())continue;
       const double begin=std::max(object->time,proof.at("startMs").get<double>());
       const double end=std::min(object->end,proof.at("endMs").get<double>());
       if(begin<first||end>last||begin>=end)continue;
       const auto name=required_arc_hand(int(object->arc.color))+".ring";
       if(!grant->second.count(name))continue;
       const auto &contacts=result.at("contacts");
       if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
        return c.at("finger")==name&&c.at("startMs").template get<double>()<end&&c.at("endMs").template get<double>()>begin;
       }))continue;
       json path=json::array();
       for(double time=begin;time<end;time+=step)route_edits::push_knot(path,time,s.target(*object,time));
       route_edits::push_knot(path,end,s.target(*object,end));
       auto proposal=result;
       proposal["contacts"].push_back({{"id","necessary-arc/"+object->id+"/"+name},{"finger",name},
        {"startMs",begin},{"endMs",end},{"pressSource",nullptr},{"sources",{object->id}},
        {"method","five-finger-arc-control"},{"path",std::move(path)}});
       proposal["report"]=ledger.assess(design,proposal);
       try_transaction(std::move(proposal));
       if(changed)break;
      }
     }
     if(!changed&&expansion<=1&&object!=s.objects.end()){
      const auto holds=result.at("report").at("timelineAudit").value("holdStartedSources",std::set<std::string>{});
      if(object->kind=="hold"&&!holds.count(object->id)){
       const double original_begin=first,original_end=last;
       for(const auto &contact:result.at("contacts"))if(base_finger(contact)&&
          contact.at("startMs").get<double>()<object->end&&contact.at("endMs").get<double>()>object->time){
        const double observed=last_observed_duty(result.at("report"),contact);
        const double begin=observed<object->time?std::min(first,observed):first;
        const double end=std::max(last,contact.at("endMs").get<double>());
        if(end-begin<=maximum_span){first=begin;last=end;}
       }
       activate_hold_with_arc_continuation(design.source(),*object,result,first,last,[&](json proposal){
        repair_checkpoint();
        try_transaction(std::move(proposal));
        event["holdArcContinuations"]=event.value("holdArcContinuations",0)+1;
        return changed;
       });
       if(!changed)activate_hold_from_idle_gap(design.source(),*object,result,first,last,[&](json proposal){
        repair_checkpoint();
        try_down_transaction(std::move(proposal));
        event["idleHoldPlacements"]=event.value("idleHoldPlacements",0)+1;
        return changed;
       });
       if(changed){event["startMs"]=first;event["endMs"]=last;}
       else {first=original_begin;last=original_end;}
       if(!changed){
        auto candidate=recover_hold_activations(design.source(),result,design.finger_grants(),object->id);
        event["holdActivation"]=candidate.value("holdActivationRecoveryAudit",json::array());
        try_transaction(std::move(candidate));
       }
      }
      if(!changed&&!grants.empty()&&(object->kind=="tap"||object->kind=="sky")){
       auto candidate=complete_necessary_packets(design.source(),result,design.finger_grants(),object->id);
       event["necessaryPacket"]=candidate.value("packetCompletion",json::object());
       try_transaction(std::move(candidate));
      }
     }
     if(!changed&&expansion<=1&&(defect.kind=="E007"||defect.kind=="E006"||defect.kind=="dye-cascade"||defect.kind=="dye-ambiguity")){
      int proposals=0;
      json placement=json::array();
      const EcoOperatorScope operator_scope("propose_acquisition_eco");
      if(auto route=propose_acquisition_eco(design.source(),result,placement,proposals,std::pair{first,last}))
       try_transaction(std::move(*route));
      event["acquisitionPlacement"]=std::move(placement);
     }
     if(!changed&&expansion==0&&defect.kind=="dye-ambiguity"){
      const double saved_first=first,saved_last=last;
      first=defect.begin-150.;
      last=defect.end+150.;
      const auto offer=[&](json placement,double end){
       repair_checkpoint();
       const double original_end=last;
       last=std::max(last,end);
       try_transaction(std::move(placement),true);
       event["directedAmbiguityPlacements"]=event.value("directedAmbiguityPlacements",0)+1;
       if(changed){event["startMs"]=first;event["endMs"]=last;}
       else last=original_end;
       return changed;
      };
      ambiguity_placements(design.source(),result,defect,first+maximum_span,offer);
      if(!changed)ambiguity_placements(design.source(),result,defect,first+maximum_span,offer,true);
      first=saved_first;
      last=saved_last;
     }
     if(!changed&&(defect.kind=="E006"||defect.kind=="E007"||defect.kind=="dye-ambiguity"||defect.kind=="dye-cascade"))
      avoid_dye_on_idle_span(design.source(),result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&(defect.kind=="E006"||defect.kind=="E007"||defect.kind=="dye-cascade"))
      transfer_arc_acquisition(s,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     auto release_target=defect;
     if(defect.dye_release)release_target.begin=*defect.dye_release;
     if(portfolio&&!changed&&(defect.kind=="E006"||defect.kind=="dye-cascade"))
      avoid_hold_acquisition(s,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&(defect.kind=="E006"||defect.kind=="dye-cascade"))
      prevent_causal_tail_acquisition(s,result,release_target,first,last,first+maximum_span,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      },[&](json proposal,double end){
       repair_checkpoint();
       const double original_end=last;
       last=end;
       try_transaction(std::move(proposal));
       if(changed){event["endMs"]=last;event["pairedTailHandoff"]=true;}
       else last=original_end;
       return changed;
      },portfolio);
     if(!changed&&(defect.kind=="E006"||defect.kind=="dye-cascade"))
      bridge_causal_dye_release(design.source(),oracle,result,release_target,first,last,std::max(last,first+maximum_span),[&](json proposal,double end){
       repair_checkpoint();
       const double original_end=last;
       last=end;
       try_transaction(std::move(proposal));
       if(changed)event["endMs"]=last;
       else last=original_end;
       return changed;
      });
     }else{
     auto window_routes=[&]{
      const bool dye=defect.kind=="E006"||defect.kind=="E007"||defect.kind=="dye-cascade"||defect.kind=="dye-ambiguity";
      auto in_scope=[&](const json &c){
       const auto id=c.at("id").get<std::string>();
       return base_finger(c)||target.unauthorized_episodes.count(id)||!admitted_eco_grants(policy,id,grants).empty();
      };
      bool known_cause=false,writable_cause=false;
      for(const auto &c:result.at("contacts")){
       const auto id=c.at("id").get<std::string>();
       if(std::find(defect.contacts.begin(),defect.contacts.end(),id)==defect.contacts.end())continue;
       known_cause=true;
       if(!in_scope(c))continue;
       const double start=std::min(first,c.at("startMs").get<double>());
       const double stop=std::max(last,c.at("endMs").get<double>());
       if(stop-start>std::max(maximum_span,last-first))continue;
       first=start;
       last=stop;
       writable_cause=true;
      }
      const double requested_exit=last;
      last=close_pnr_window_right(design.source(),first,last,std::max(last,first+maximum_span));
      const auto split=dye?split_crossing_index(result,defect,first,last):std::nullopt;
      if(known_cause&&!writable_cause&&!split){
       event["windowSearch"].push_back({{"outcome","frozen-defect-contact"},{"startMs",first},{"endMs",last}});
       return false;
      }
      event["endMs"]=last;
      auto scope=pnr_window_scope(result,policy,grants,first,last,target.unauthorized_episodes);
      scope.dye_progress=dye;
      scope.target_kind=defect.kind;
      scope.target_interval=judgment::Interval{defect.begin,defect.end};
      if(!attempted_windows.emplace(first,last,scope.editable_contact_ids,scope.auxiliary_fingers,defect.kind).second){
       event["windowSearch"].push_back({{"outcome","already-failed-window"},{"startMs",first},{"endMs",last}});
       return false;
      }
      ++windows;
      if(!shared_window_search){
       window_search=prepare_pnr_window_search(owned_design);
       shared_window_search=window_search.get();
      }
      if(dye){
       const double limit=std::min(last+1000.,first+maximum_span);
       double next=limit;
       const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
       for(const auto &note:s.objects)
        if(!note.auxiliary&&!note.ticks.empty()&&last<=note.time&&note.time<limit)
         next=std::min(next,std::max(note.time+step,note.end));
       if(next>last){
        scope.suffix_join=close_pnr_window_right(s,last,next,limit);
        scope.suffix_limit=limit;
       }
      }
      json window_evidence;
      if(split)scope.admission_layout=&result;
      const auto &seed=split?split->first:result;
      auto proposals=replan_pnr_window(*shared_window_search,seed,first,last,local_settings,&scope,&window_evidence,&ledger);
      if(split){
       window_evidence["crossingIndexSplit"]=true;
       for(auto &proposal:proposals){
        auto &route=proposal["windowPnR"];
        const double search_end=route.at("endMs");
        route["searchEndMs"]=search_end;
        route["endMs"]=std::max(split->second,search_end);
       }
      }
      if(window_evidence.contains("lostJudgmentSources"))
       for(auto it=window_evidence.at("lostJudgmentSources").begin();it!=window_evidence.at("lostJudgmentSources").end();++it)
        missing_sources[target_key(defect)][it.key()]+=it->get<std::size_t>();
      window_evidence["startMs"]=first;
      window_evidence["requestedEndMs"]=requested_exit;
      window_evidence["endMs"]=last;
      event["windowSearch"].push_back(std::move(window_evidence));
      if(proposals.empty())event["reason"]="no-window-route";
      if(!scope.auxiliary_fingers.empty())event["scopedAuxiliaryFingers"]=scope.auxiliary_fingers;
      for(auto &proposal:proposals){
       repair_checkpoint();
       event.erase("components");
       const double primary_exit=last;
       last=proposal.at("windowPnR").at("endMs");
       try_transaction(std::move(proposal));
       if(changed)event["endMs"]=last;
       else last=primary_exit;
       event["windowRoutesChecked"]=event.value("windowRoutesChecked",0)+1;
       if(changed)break;
      }
      return true;
     };
     const bool routed=window_routes();
     if(routed&&!changed&&expansion>0&&windows<maximum_windows&&(defect.kind=="E006"||defect.kind=="E007"||defect.kind=="dye-cascade")){
      if(auto join=next_idle_join(design.source(),result,last,first+maximum_span)){
       const double initial_exit=last;
       last=*join;
       event["suffixRestitch"]={{"initialExitMs",initial_exit},{"naturalJoinMs",last},{"combinedWindow",true}};
       event["endMs"]=last;
       window_routes();
      }
     }
     }
     }catch(const RepairDeadlineReached &){
      if(!portfolio||repair_work_exhausted()||std::string_view(stop_reason)=="wall-clock-watchdog"){
       apply_deferred();
       audit.push_back(std::move(event));
       throw;
      }
      event["targetReplayBudgetReached"]=true;
     }
     apply_deferred();
     if(portfolio&&!changed)failed_windows.emplace(attempt_key,last);
     if(portfolio&&changed){
      // An edit can affect downstream dye even across idle intervals. Retain
      // only failures entirely upstream of the written dependency cone.
      for(auto it=failed_windows.begin();it!=failed_windows.end();){
       if(it->second>=first)it=failed_windows.erase(it);
       else ++it;
      }
     }
     if(portfolio&&changed){
      const auto remaining=targets().size();
      if(remaining<best_remaining){
       const auto credit=std::min<std::size_t>(4,best_remaining-remaining)*64;
       repair_work_end=std::min(stage_cap,repair_work_end+credit);
       best_remaining=remaining;
      }
     }
     audit.push_back(std::move(event));
     if(changed||attempted>=maximum_windows)break;
    }
    if(changed)break;
   }
   if(changed)break;
   }
   if(!changed)break;
  }
  exhausted=windows>=maximum_windows;
  if(exhausted)stop_reason="window-budget";
 }catch(const RepairDeadlineReached &){
  exhausted=true;
  if(std::string_view(stop_reason)!="wall-clock-watchdog")stop_reason="replay-or-probe-budget";
 }
 policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
   arc_hand_violations(design.source(),result,result.at("report")));
 const auto remaining=targets().size();
 result["fingerPolicy"]=std::move(policy);
 const auto &scope=result.at("fingerPolicy");
 const bool clean=remaining==0&&refinement_nominal_clean(result.at("report"))&&scope.value("accepted",false)&&scope.value("fingerScopeSupported",false);
 result["legalityEco"]={{"method","drc-window-pnr/1"},{"status",clean?"clear":exhausted?"budget-exhausted":"unresolved"},
   {"redLineClear",clean},{"initialDefectCount",initial},{"remainingDefectCount",remaining},{"committedWindows",committed},
   {"stopReason",clean?"red-clear":stop_reason},{"attempts",std::move(audit)},
   {"replayChecks",work_usage.replayChecks-replay_begin},{"signoffIssued",false}};
 if(operator_audit.enabled())result["legalityEco"]["operatorStats"]=operator_audit.report();
 return result;
}

json macro_replace_layout(const judgment::Source &s,const json &input,const json &settings,
                          const PhraseSearchContext *shared_window_search,const json *alternate_contacts,
                          const RedClearObserver &observe_red_clear){
 EcoOperatorAudit operator_audit(settings.value("auditDirectedRepairs",settings.value("diagnosticTimings",false)));
 NominalAcceptanceScope acceptance;
 const auto started=std::chrono::steady_clock::now();
 const double maximum_seconds=std::clamp(settings.value("maximumMacroSeconds",90.),.01,180.);
 auto deadline=started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(
   std::chrono::duration<double>(maximum_seconds));
 const auto replay_begin=work_usage.replayChecks;
 const bool directed_motion=settings.value("_directedMotionFirst",false);
 // Earlier stage audits can be much larger than the physical layout. Keep
 // them out of trial layouts and restore the newest committed audit on exit.
 const std::array<std::string_view,4> audit_fields={
   "trajectoryRefinement","edaEco","directedMotionRepair","draftAcquisitionRepair"};
 const auto is_prior_audit=[&](std::string_view key){
   return std::find(audit_fields.begin(),audit_fields.end(),key)!=audit_fields.end();
 };
 json result=json::object(),committed_audits=json::object();
 for(const auto &[key,value]:input.items())if(!is_prior_audit(key)&&key!="macroReplacement")result[key]=value;
 const auto restore_audits=[&]{
  for(const auto key:audit_fields){
   const std::string name(key);
   if(committed_audits.contains(name))result[name]=std::move(committed_audits.at(name));
   else if(input.contains(name))result[name]=input.at(name);
  }
 };
 std::shared_ptr<const DesignSpec> owned_design;
 if(!shared_window_search)owned_design=std::make_shared<const DesignSpec>(elaborate(s,explicit_tool_request(validated_technique_invocations(s,input))));
 const auto &design=shared_window_search?window_search_design(*shared_window_search):*owned_design;
 MotionFrame frame(design.source());
 std::shared_ptr<const PhraseSearchContext> owned_window_search;
 DrcOracle oracle(design.source());
 auto evaluate=[&](json &plan){
  struct MandatoryReplay {
   std::chrono::steady_clock::time_point previous=repair_deadline;
   MandatoryReplay(){repair_deadline=std::chrono::steady_clock::time_point::max();}
   ~MandatoryReplay(){repair_deadline=previous;}
  } mandatory;
  plan["report"]=oracle.assess(plan);
  plan["fingerPolicy"]=assess_finger_scope(design.source(),plan,design.finger_grants(),plan.at("report"),
    arc_hand_violations(design.source(),plan,plan.at("report")));
 };
 evaluate(result);
 auto motion=review_route_motion(result);
 bool red_clear=layout_red_clear(s,result);
 const bool started_red=!red_clear;
 bool yellow_clear=motion.at("yellowLineClear").get<bool>();
 if(red_clear&&yellow_clear){
  if(settings.value("preferUncrossedSkyEntries",false)){
   result["signoff"]=signoff(s,result,settings);
   polish_crossed_sky_entries(s,result,settings);
  }
  result["macroReplacement"]={{"method","post-eco-macro-pnr/1"},{"status","already-clear"},
    {"committedMacros",0},{"attempts",json::array()},{"replayChecks",0}};
  restore_audits();
  return result;
 }
 // Independent bounded work pool for post-ECO macro replacement so earlier
 // ECO stages cannot starve this fallback pass.
 struct ScopedMacroBudget {
  WorkLimits prev_limits=work_limits;
  std::size_t prev_repair_end=repair_work_end;
  ScopedMacroBudget(bool isolate,bool directed){
   if(directed){
    work_limits.replayChecks=work_usage.replayChecks+64;
    work_limits.probeChecks=work_usage.probeChecks+8*1024*1024;
    work_limits.checkpoints=work_usage.checkpoints+8*1024*1024;
    repair_work_end=work_limits.replayChecks;
    return;
   }
   if(!isolate)return;
   work_limits.replayChecks=std::max(work_limits.replayChecks,work_usage.replayChecks+2048);
   work_limits.probeChecks=std::max(work_limits.probeChecks,work_usage.probeChecks+std::size_t(32)*1024*1024);
   work_limits.checkpoints=std::max(work_limits.checkpoints,work_usage.checkpoints+std::size_t(8)*1024*1024);
   repair_work_end=work_limits.replayChecks;
  }
  ~ScopedMacroBudget(){
   work_limits=prev_limits;
   repair_work_end=prev_repair_end;
  }
 } macro_budget(work_limits.probeChecks>=1024&&work_limits.replayChecks>=64,directed_motion);
 const double maximum_span=std::clamp(settings.value("maximumMacroSpanMs",10000.),1000.,15000.);
 const int maximum_macros=std::clamp(settings.value("maximumMacroReplacements",settings.value("_localPortfolio",false)?32:8),0,32);
 const int scale=std::clamp(settings.value("workScale",1),1,16);
 EcoCommitCache ledger(design);
 json attempts=json::array();
 std::size_t committed=0;
 bool exhausted=false;
 const char *stop_reason="no-improving-macro-route";
 auto defect_count=[&](const json &plan){
  auto queue=legality_defects(design.source(),plan.at("report"));
  enqueue_scope_targets(s,queue,plan,plan.at("fingerPolicy"),maximum_span);
  const auto &policy=plan.at("fingerPolicy");
  const auto geometry=policy.at("sameHandGeometryDefects").size()+
    std::size_t(!policy.at("sameHandTechniqueGeometryCompliant").get<bool>());
  if(settings.value("_localPortfolio",false)){
   const auto &episodes=policy.at("extraEpisodes");
   const auto failures=std::count_if(episodes.begin(),episodes.end(),[](const auto &ep){
    return ep.at("status")=="two-index-search-unresolved";
   });
   const auto red=layout_constraint_errors(plan.at("report"))+s.ticks.size()-plan.at("report").at("judgmentHits").size();
   return std::max(queue.size(),red+std::size_t(failures))+geometry;
  }
  return std::max(queue.size(),layout_constraint_errors(plan.at("report")))+geometry;
 };
 const auto fit_hold_span=[&](const json &seed,const ProposalSink &accept){
  const auto &contacts=seed.at("contacts");
  const auto &geometry_defects=seed.at("fingerPolicy").at("sameHandGeometryDefects");
  for(const auto &activation:seed.at("report").at("timelineAudit").at("holdActivations")){
   const auto c=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==activation.at("contact");});
   if(c==contacts.end())continue;
   const bool index=base_finger(*c);
   if(index&&(motion.at("yellowLineClear")==false||seed.at("report").at("coverage")!=1.||
    std::none_of(geometry_defects.begin(),geometry_defects.end(),[&](const auto &pair){
    return pair[0]!=pair[1]&&(pair[0]==c->at("id")||pair[1]==c->at("id"));
   })))continue;
   const auto pose=c->at("path").front().at("point").get<judgment::Point>();
   if(std::any_of(c->at("path").begin(),c->at("path").end(),[&](const auto &k){return k.at("point")!=pose;}))continue;
   const auto hold=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==activation.at("source");});
   pnr_detail::WindowNode box;
   if(hold==s.objects.end()||!pnr_detail::source_box(s,*hold,activation.at("timeMs"),0.,box,false))continue;
   if(index){
    // A stationary index Hold can sit higher inside its real box, leaving
    // room for the same-hand thumb to follow the moving Arc underneath
    // its permitted inversion limit. Replay checks every affected duty.
    const double top=std::nextafter(box.high[1],box.low[1]);
    for(double y:{pose[1]+.85*(top-pose[1]),top}){
     if(y<=pose[1])continue;
     auto proposal=seed;
     for(auto &k:proposal["contacts"][c-contacts.begin()]["path"])k["point"][1]=y;
     if(accept(std::move(proposal)))return true;
    }
    continue;
   }
   for(double x:{box.low[0],box.high[0],hold->point[0]}){
    if(x==pose[0])continue;
    auto proposal=seed;
    for(auto &k:proposal["contacts"][c-contacts.begin()]["path"])k["point"][0]=x;
    if(grant_detail::same_hand_geometry(proposal,&s)&&accept(std::move(proposal)))return true;
   }
  }
  return false;
 };
 auto motion_quality=[](const json &m){
  const auto &p=m.at("route").at("peakSpeed");
  double excess=0.;
  for(const auto &event:m.at("yellowEvents"))excess+=event.at("ratio").get<double>()-1.;
  return std::tuple{m.at("yellowRegionCount").get<std::size_t>(),m.at("yellowEvents").size(),excess,
    p.is_number()?p.get<double>():std::numeric_limits<double>::infinity()};
 };
 auto checkpoint=[&]{
  if(std::chrono::steady_clock::now()>=deadline)throw RepairDeadlineReached{};
  repair_checkpoint();
 };
 // Both nominal views must preserve their existing duties and legality.
 const auto retains=[](const json &before,const json &after,const char *field){
  std::set<std::string> seen;
  for(const auto &row:after)seen.insert(row.at(field));
  return std::all_of(before.begin(),before.end(),[&](const auto &row){return seen.count(row.at(field));});
 };
 auto red_quality=[](const json &scenario){
  const auto &native=scenario.at("native");
  const auto &scope=scenario.at("scope");
  const auto &inputs=scenario.at("physicalInputs");
  return std::tuple{scope.value("accepted",false),scope.value("fingerScopeSupported",false),
    native.at("coverage").get<double>(),inputs.at("consumedDiscrete").get<std::size_t>(),
    inputs.at("missingHoldActivations").size(),
    native.at("issues").size()+native.at("timelineAudit").at("ambiguities").size()+
      scenario.at("responsibility").at("violations").size()};
 };
 json nominal;
 auto admit=[&](const json &candidate,bool clean,bool improving_motion){
  checkpoint();
  auto checked=signoff(s,candidate);
  checkpoint();
  if(!nominal.value("complete",false)||!checked.value("complete",false))return false;
  for(std::size_t i=0;i<2;++i){
   const auto &view=checked.at("scenarios").at(i);
   const auto &prior=nominal.at("scenarios").at(i);
   auto [scope,fingers,coverage,downs,holds,defects]=red_quality(view);
   auto [old_scope,old_fingers,old_coverage,old_downs,old_holds,old_defects]=red_quality(prior);
   if(prior.at("scope").at("sameHandGeometryCompliant")==true&&
      view.at("scope").at("sameHandGeometryCompliant")==false)return false;
   const auto &old_geometry=prior.at("scope").at("sameHandGeometryDefects");
   const auto &new_geometry=view.at("scope").at("sameHandGeometryDefects");
   if(!std::includes(old_geometry.begin(),old_geometry.end(),new_geometry.begin(),new_geometry.end()))return false;
   if((old_scope&&!scope)||(old_fingers&&!fingers)||coverage<old_coverage||downs<old_downs||
      holds>old_holds||defects>old_defects) return false;
   const auto &old_native=prior.at("native"),&native=view.at("native");
   const auto &old_audit=old_native.at("timelineAudit"),&audit=native.at("timelineAudit");
   if(!retains(old_native.at("judgmentHits"),native.at("judgmentHits"),"judgment")||
      !retains(old_audit.at("physicalInputConsumptions"),audit.at("physicalInputConsumptions"),"source")||
      !retains(old_audit.at("holdActivations"),audit.at("holdActivations"),"source"))return false;
   if(settings.value("_localPortfolio",false)){
    const auto &old_issues=prior.at("native").at("issues");
    for(const auto &issue:view.at("native").at("issues")){
     if(issue.at("rule")=="T001"&&std::none_of(old_issues.begin(),old_issues.end(),[&](const auto &old){
      return old.at("rule")=="T001"&&old.at("sources")==issue.at("sources");
     }))return false;
    }
   }
   for(const auto &episode:view.at("scope").at("extraEpisodes")){
    if(episode.at("status")!="two-index-search-unresolved")continue;
    const auto &old_episodes=prior.at("scope").at("extraEpisodes");
    if(std::none_of(old_episodes.begin(),old_episodes.end(),[&](const auto &old){
     return old.at("contact")==episode.at("contact")&&old.at("status")==episode.at("status");
    }))return false;
   }
   const auto &m=view.at("motion");
   const auto &old_motion=prior.at("motion");
   if(m.at("invalidRouteConditions")>old_motion.at("invalidRouteConditions")||
      m.at("route").at("untimedDisplacements")>old_motion.at("route").at("untimedDisplacements"))return false;
   if(clean&&(!scope||!fingers||coverage!=1.||holds||defects||
      m.at("invalidRouteConditions")!=0||m.at("route").at("untimedDisplacements")!=0))return false;
   if(improving_motion&&m.at("yellowRegionCount")>prior.at("motion").at("yellowRegionCount"))return false;
  }
  if(clean&&checked.at("scenarios").front().at("motion").at("yellowLineClear")==true&&
    !checked.value("passed",false))return false;
  nominal=std::move(checked);
  return true;
 };
 struct Cluster {
  double begin,end;
  judgment::Interval target;
  std::string mode;
  std::set<std::string> contacts,unauthorized;
 };
 auto collect_clusters=[&](){
  std::vector<Cluster> raw;
  if(!red_clear){
   auto queue=legality_defects(design.source(),result.at("report"));
   enqueue_scope_targets(s,queue,result,result.at("fingerPolicy"),maximum_span);
   for(const auto &d:queue){
    Cluster c{d.begin,d.end,{d.begin,d.end},"red",{},{}};
    c.contacts.insert(d.contacts.begin(),d.contacts.end());
    // legality_defects already follows the dye ledger to the causal actor.
    // Include the entire actor episode before clustering and padding.
    for(const auto &contact:result.at("contacts"))if(c.contacts.count(contact.at("id"))){
     const auto begin=std::min(c.begin,contact.at("startMs").get<double>());
     const auto end=std::max(c.end,contact.at("endMs").get<double>());
     if(end-begin<=maximum_span){c.begin=begin;c.end=end;}
    }
    if(d.kind=="finger-authorization")c.unauthorized.insert(d.contacts.begin(),d.contacts.end());
    raw.push_back(std::move(c));
   }
  }else if(!yellow_clear){
   for(const auto &r:motion.at("yellowRegions")){
    const double begin=r.at("startMs"),end=r.at("endMs");
    Cluster c{begin,end,{begin,end},"yellow",{},{}};
    for(const auto &id:r.value("contacts",json::array()))c.contacts.insert(id.get<std::string>());
    raw.push_back(std::move(c));
   }
  }
  std::sort(raw.begin(),raw.end(),[](const auto &a,const auto &b){return std::tie(a.begin,a.end)<std::tie(b.begin,b.end);});
  std::vector<Cluster> merged;
  for(auto &c:raw){
   if(!merged.empty()&&c.begin<=merged.back().end+800.&&std::max(merged.back().end,c.end)-merged.back().begin<=maximum_span*0.6){
    merged.back().end=std::max(merged.back().end,c.end);
    merged.back().target[0]=std::min(merged.back().target[0],c.target[0]);
    merged.back().target[1]=std::max(merged.back().target[1],c.target[1]);
    merged.back().contacts.insert(c.contacts.begin(),c.contacts.end());
    merged.back().unauthorized.insert(c.unauthorized.begin(),c.unauthorized.end());
   }else merged.push_back(std::move(c));
  }
  return merged;
 };
 try{
  RepairBudget budget(maximum_seconds);
  repair_deadline=std::min(repair_deadline,deadline);
  checkpoint();
  const auto replay_started=std::chrono::steady_clock::now();
  nominal=signoff(s,result);
  if(red_clear&&observe_red_clear)observe_red_clear(result,nominal);
  // Leave time for the caller's final independent signoff and serialization.
  const auto replay_duration=std::chrono::steady_clock::now()-replay_started;
  deadline-=replay_duration*2+std::chrono::milliseconds(2500);
  repair_deadline=std::min(repair_deadline,deadline);
  checkpoint();
  std::size_t marginal_chords=0;
  bool defer_to_motion_refinement=false;
  auto commit=[&](json proposal,const char *operation,json *window=nullptr){
   const auto generator=EcoOperatorScope::name(operation);
   operator_audit.proposal(generator);
   checkpoint();
   auto pm=review_route_motion(proposal);
   if(red_clear&&motion_quality(pm)>=motion_quality(motion))return false;
   const bool marginal_chord=started_red&&red_clear&&std::string_view(operation)=="motion-local-chord"&&
     pm.at("yellowRegionCount")==motion.at("yellowRegionCount")&&pm.at("yellowEvents").size()==motion.at("yellowEvents").size();
   if(marginal_chord&&marginal_chords>=1)return false;
   if(pm.at("invalidRouteConditions")>motion.at("invalidRouteConditions")||
      pm.at("route").at("untimedDisplacements")>motion.at("route").at("untimedDisplacements"))return false;
   if(live_telemetry_enabled()){
    const std::string op_label=live_operation_label(operation);
    live_report_move(op_label,op_label,
      "验证候选: "+describe_layout_delta(result,proposal),false,std::nullopt,
      int(defect_count(result)),int(motion.at("yellowRegionCount").get<std::size_t>()));
   }
   evaluate(proposal);
   const bool clean=layout_red_clear(s,proposal);
   if(red_clear?!clean:defect_count(proposal)>=defect_count(result))return false;
   if(!admit(proposal,clean,red_clear))return false;
   const std::string delta=live_telemetry_enabled()?describe_layout_delta(result,proposal):std::string();
   const int prev_yellow=int(motion.at("yellowRegionCount").get<std::size_t>());
   for(const auto key:audit_fields){
    const auto audit=proposal.find(std::string(key));
    if(audit==proposal.end())continue;
    committed_audits[audit.key()]=std::move(audit.value());
    proposal.erase(audit);
   }
   result=std::move(proposal);
   motion=std::move(pm);
   red_clear=clean;
   if(red_clear&&observe_red_clear){
    observe_red_clear(result,nominal);
    if(std::string_view(operation)=="sky-down-at-active-thumb-span")defer_to_motion_refinement=true;
   }
   yellow_clear=motion.at("yellowLineClear").get<bool>();
   ++committed;
   operator_audit.commit(generator);
   marginal_chords=marginal_chord?marginal_chords+1:0;
   if(live_telemetry_enabled()){
    const int next_yellow=int(motion.at("yellowRegionCount").get<std::size_t>());
    const int next_defects=int(defect_count(result));
    const std::string op_label=live_operation_label(operation);
    live_report_move(op_label,op_label,
      "✓ "+delta+" (黄区 "+std::to_string(prev_yellow)+"→"+std::to_string(next_yellow)+
      ", 缺陷="+std::to_string(next_defects)+")",true,std::nullopt,next_defects,next_yellow,true);
   }
   json record={{"operation",operation},{"accepted",true},{"redLineClear",red_clear},
    {"yellowLineClear",yellow_clear},{"yellowRegionCount",motion.at("yellowRegionCount")},
    {"remainingDefects",defect_count(result)}};
   if(window)window->update(record);
   else attempts.push_back(std::move(record));
   return true;
  };
  // A pair of live AFF searches can solve disjoint regions. Only exchange
  // whole physical episodes between common idle cuts. Both views replay
  // through the complete suffix before accepting the transplant.
  auto try_alternate_cluster=[&]{
   if(!alternate_contacts)return false;
   const auto &contacts=result.at("contacts");
   for(const auto &cluster:collect_clusters()){
    double lo=cluster.begin-1.,hi=cluster.end+1.;
    bool expanded=true;
    while(expanded&&hi-lo<=maximum_span){
     expanded=false;
     for(const json *layout:{&contacts,alternate_contacts})for(const auto &c:*layout){
      const double down=c.at("startMs"),up=c.at("endMs");
      if(up<=lo||down>=hi)continue;
      expanded|=down<lo||up>hi;
      lo=std::min(lo,down);hi=std::max(hi,up);
     }
    }
    if(hi-lo>maximum_span)continue;
    auto inside=[&](const json &c){return c.at("startMs")>=lo&&c.at("endMs")<=hi;};
    json old=json::array(),replacement=json::array();
    for(const auto &c:contacts)if(inside(c))old.push_back(c);
    for(const auto &c:*alternate_contacts)if(inside(c))replacement.push_back(c);
    if(old==replacement||replacement.empty())continue;
    auto proposal=result;
    auto &rows=proposal.at("contacts");
    rows.erase(std::remove_if(rows.begin(),rows.end(),inside),rows.end());
    std::set<std::string> ids;
    for(const auto &c:rows)ids.insert(c.at("id"));
    for(auto &c:replacement){
     auto id=c.at("id").get<std::string>();
     while(!ids.insert(id).second)id+="/alternate";
     c["id"]=id;
     rows.push_back(std::move(c));
    }
    std::stable_sort(rows.begin(),rows.end(),[](const auto &a,const auto &b){return a.at("startMs")<b.at("startMs");});
    if(commit(std::move(proposal),"live-alternate-window"))return true;
   }
   return false;
  };
  auto polish=[&]{
   if(directed_motion)return false;
   checkpoint();
   const double remaining=std::chrono::duration<double>(deadline-std::chrono::steady_clock::now()).count();
   if(remaining<3.)return false;
   const int replay_limit=std::clamp(int(remaining*2.),4,48);
   auto polished=refine_trajectory(s,result,{{"workScale",scale},{"strength","deep"},{"maximumReplayChecks",replay_limit}});
   return commit(std::move(polished),"trajectory-refinement");
  };
  auto retime_motion_duty=[&]{
   const auto &contacts=result.at("contacts");
   const auto &report=result.at("report");
   const auto &downs=report.at("timelineAudit").at("physicalInputConsumptions");
   std::set<std::string> tried_contacts;
   for(const auto &region:motion.at("yellowRegions"))for(const auto &id:region.at("contacts")){
    checkpoint();
    if(!tried_contacts.insert(id).second)continue;
    const auto pos=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    if(pos==contacts.end()||!base_finger(*pos))continue;
    const auto index=std::size_t(pos-contacts.begin());
    const auto &path=pos->at("path");
    const double start=pos->at("startMs"),end=pos->at("endMs");
    const double duty=last_observed_duty(report,*pos);
    if(duty>=start&&duty+1.<end){
     auto candidate=result;
     candidate.at("contacts")[index]=release_contact_prefix(*pos,std::max(start+1.,duty+1.));
     if(commit(std::move(candidate),"motion-idle-tail"))return true;
    }
    const auto down=std::find_if(downs.begin(),downs.end(),[&](const auto &row){return row.at("contact")==id;});
    if(down==downs.end()||!std::all_of(path.begin(),path.end(),[&](const auto &k){return k.at("point")==path.front().at("point");}))continue;
    const auto source=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==down->at("source");});
    if(source==s.objects.end()||(source->kind!="tap"&&source->kind!="sky"))continue;
    if(std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
      return hit.at("contact")==id&&hit.at("source")!=source->id;
    }))continue;
    const std::string other=pos->at("finger")=="L.index"?"R.index":"L.index";
    for(const bool swap:{true,false})for(const double delta:{0.,-12.,12.,-24.,24.}){
     if(!swap&&delta==0.)continue;
     const double lo=source->time+delta,hi=lo+std::min(end-start,8.);
     const json finger=swap?json(other):pos->at("finger");
     if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &row){
       return row.at("id")!=id&&row.at("finger")==finger&&row.at("startMs")<=hi&&row.at("endMs")>=lo;
     }))continue;
     auto candidate=result;
     auto &contact=candidate.at("contacts")[index];
     contact["finger"]=finger;
     contact["startMs"]=lo;contact["endMs"]=hi;
     contact["path"]=json::array({{{"timeMs",lo},{"point",path.front().at("point")}},
                                  {{"timeMs",hi},{"point",path.front().at("point")}}});
     if(commit(std::move(candidate),"motion-discrete-retiming"))return true;
    }
   }
   return false;
  };
  auto transfer_motion_duty=[&]{
   const auto &contacts=result.at("contacts"),&audit=result.at("report").at("timelineAudit");
   std::set<std::string> tried;
   for(const auto &event:motion.at("yellowEvents")){
    if(!event.at("freeTransferLowerBound").get<bool>())continue;
    for(const auto &cid:event.at("contacts")){
     if(!tried.insert(cid).second)continue;
     const auto c=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==cid;});
     if(c==contacts.end()||!base_finger(*c))continue;
     bool granted=false;
     for(const auto *duties:{&audit.at("holdActivations"),&audit.at("physicalInputConsumptions")})
      for(const auto &d:*duties)if(d.at("contact")==cid){
       const auto &objects=design.source().objects;
       const auto o=std::find_if(objects.begin(),objects.end(),[&](const auto &object){return object.id==d.at("source");});
       granted|=o!=objects.end()&&design.finger_grants().eligible_extra_sources.count(std::size_t(o-objects.begin()));
      }
     for(const char *finger:{"L.index","R.index","L.thumb","R.thumb"}){
      if(c->at("finger")==finger||(!granted&&std::string_view(finger).substr(2)=="thumb"))continue;
      if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &other){
       return other.at("finger")==finger&&other.at("startMs")<c->at("endMs")&&other.at("endMs")>c->at("startMs");
      }))continue;
      checkpoint();
      auto proposal=result;
      proposal["contacts"][c-contacts.begin()]["finger"]=finger;
      if(commit(std::move(proposal),"free-transfer-duty-reassignment"))return true;
     }
    }
   }
   return false;
  };
  auto relocate_discrete_landing=[&]{
   const auto &contacts=result.at("contacts");
   const auto &source=design.source();
   std::set<std::string> tried;
   for(const auto &event:motion.at("yellowEvents")){
    if(event.at("kind")!="peak-speed"||!event.at("freeTransferLowerBound").get<bool>()||
       event.at("contacts").size()!=2)continue;
    for(const auto &id:event.at("contacts")){
     if(!tried.insert(id).second)continue;
     const auto landing=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
     if(landing==contacts.end()||!base_finger(*landing)||!landing->at("pressSource").is_string()||
        landing->at("sources").size()!=1||
        landing->at("endMs").get<double>()-landing->at("startMs").get<double>()>24.)continue;
     const auto note=std::find_if(source.discrete_order.begin(),source.discrete_order.end(),[&](auto i){
      return source.objects[i].id==landing->at("pressSource");
     });
     if(note==source.discrete_order.end())continue;
     const auto &object=source.objects[*note];
     const char *other=landing->at("finger")=="L.index"?"R.index":"L.index";
     auto seed=result;
     auto &episodes=seed.at("contacts");
     episodes.erase(episodes.begin()+(landing-contacts.begin()));
     bool applied=false;
     recover_down_between_duties(source,object,seed,object.time-maximum_span/2.,object.time+maximum_span/2.,
      [&](json candidate){return applied=commit(std::move(candidate),"motion-discrete-continuation");},true,other);
     if(applied)return true;
    }
   }
   return false;
  };
  auto separate_sky_and_hold=[&]{
   const auto &contacts=result.at("contacts"),&report=result.at("report");
   const auto &source=design.source();
   std::set<std::string> tried;
   for(const auto &event:motion.at("yellowEvents")){
    const auto &ids=event.at("contacts");
    if(event.at("kind")!="peak-speed"||event.at("freeTransferLowerBound")==true||ids.size()!=1||
       !tried.insert(ids.front()).second)continue;
    const auto c=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==ids.front();});
    if(c==contacts.end()||!base_finger(*c)||!c->at("pressSource").is_string())continue;
    const auto sky=std::find_if(source.discrete_order.begin(),source.discrete_order.end(),[&](auto i){
     return source.objects[i].kind=="sky"&&source.objects[i].id==c->at("pressSource");
    });
    if(sky==source.discrete_order.end()||!design.finger_grants().eligible_extra_sources.count(*sky))continue;
    const auto &note=source.objects[*sky];
    double first_hold=c->at("endMs");
    bool other_duty=false;
    for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c->at("id")&&h.at("source")!=note.id){
     const auto hold=std::find_if(source.hold_objects.begin(),source.hold_objects.end(),[&](auto i){
      return source.objects[i].id==h.at("source");
     });
     if(hold==source.hold_objects.end())other_duty=true;
     else first_hold=std::min(first_hold,h.at("timeMs").get<double>());
    }
    if(other_duty||first_hold<=c->at("startMs").get<double>()||first_hold>=c->at("endMs").get<double>())continue;
    const auto &audit=report.at("timelineAudit");
    if(std::any_of(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),[&](const auto &h){
     return h.at("contact")==c->at("id")&&h.at("timeMs")<first_hold;
    }))continue;
    auto seed=result;
    auto &tail=seed["contacts"][c-contacts.begin()];
    tail=route_edits::clip_contact(*c,first_hold,c->at("endMs"));
    tail["pressSource"]=nullptr;
    auto &sources=tail["sources"];
    sources.erase(std::remove(sources.begin(),sources.end(),json(note.id)),sources.end());
    if(fit_scoped_sky_thumb(source,note,seed,[&](json candidate){
     return commit(std::move(candidate),"separate-sky-down-and-hold-tail");
    }))return true;
   }
   return false;
  };
  auto separate_held_control=[&]{
   const auto seed=result;
   return separate_hold_and_arc(s,seed,motion,[&](json candidate){
    return commit(std::move(candidate),"separate-hold-and-arc-controls");
   });
  };
  auto retime_redundant_arc_visit=[&]{
   const auto &contacts=result.at("contacts"),&report=result.at("report");
   const auto &hits=report.at("judgmentHits"),&timeline=report.at("timelineAudit");
   const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
   for(const auto &event:motion.at("yellowEvents")){
    checkpoint();
    const auto &ids=event.at("contacts");
    if(!event.at("freeTransferLowerBound").get<bool>()||ids.size()!=2)continue;
    const auto find=[&](const json &id){
     return std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    };
    auto from=find(ids[0]),to=find(ids[1]);
    if(from==contacts.end()||to==contacts.end())continue;
    if(from->at("startMs")>to->at("startMs"))std::swap(from,to);
    if(!base_finger(*from)||from->at("finger")!=to->at("finger")||
       from->at("endMs")>=to->at("startMs")||!to->at("pressSource").is_null()||
       to->at("sources").size()!=1)continue;
    const auto arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){
     return o.id==to->at("sources").front()&&o.kind=="arc"&&!o.auxiliary;
    });
    if(arc==s.objects.end()||arc->ticks.size()!=1||
       std::any_of(timeline.at("physicalInputConsumptions").begin(),timeline.at("physicalInputConsumptions").end(),
         [&](const auto &down){return down.at("contact")==to->at("id");}))continue;
    const auto &tick=s.ticks[arc->ticks.front()];
    const auto credited=std::find_if(hits.begin(),hits.end(),[&](const auto &hit){
     return hit.at("contact")==from->at("id")&&hit.at("judgment")==tick.id;
    });
    if(credited==hits.end())continue;
    auto last_duty=from->at("startMs").get<double>();
    for(const auto &hit:hits)if(hit.at("contact")==from->at("id")&&hit.at("judgment")!=tick.id)
     last_duty=std::max(last_duty,hit.at("timeMs").get<double>());
    for(const auto *ledger:{&timeline.at("physicalInputConsumptions"),&timeline.at("holdActivations")})
     for(const auto &duty:*ledger)if(duty.at("contact")==from->at("id"))
      last_duty=std::max(last_duty,duty.at("timeMs").get<double>());
    const double release=last_duty+step;
    if(last_duty<=from->at("startMs").get<double>()||release>credited->at("timeMs").get<double>())continue;
    const auto exit_pose=route_edits::path_at(*from,last_duty);
    for(const auto &[lo,hi]:s.windows(tick)){
     const double begin=std::max(lo,to->at("startMs").get<double>());
     const double end=std::min(hi,to->at("endMs").get<double>())-step;
     if(begin>=end)continue;
     for(const double fraction:{.5,.75,1.}){
      const double land=begin+(end-begin)*fraction;
      const auto landing=route_edits::path_at(*to,land);
      if(screen_speed_excess(exit_pose,release,landing,land,route_peak_speed_trigger())>route_edits::kEps)continue;
      auto proposal=result;
      auto &prefix=proposal["contacts"][from-contacts.begin()];
      prefix=release_contact_prefix(*from,last_duty);
      prefix["endMs"]=release;
      route_edits::push_knot(prefix["path"],release,exit_pose);
      proposal["contacts"][to-contacts.begin()]=route_edits::clip_contact(*to,land,to->at("endMs"));
      // The departing digit had already picked up this Arc during the rapid
      // tail. Replay the transfer of its credit to the later existing visit.
      if(commit(std::move(proposal),"retime-redundant-arc-visit"))return true;
     }
    }
   }
   return false;
  };
  auto shorten_free_transfer=[&]{
   const auto &contacts=result.at("contacts");
   for(const auto &event:motion.at("yellowEvents")){
    checkpoint();
    const auto &ids=event.at("contacts");
    if(event.at("kind")!="peak-speed"||!event.at("freeTransferLowerBound").get<bool>()||ids.size()!=2)continue;
    auto find=[&](const json &id){
     return std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    };
    auto from=find(ids[0]),to=find(ids[1]);
    if(from==contacts.end()||to==contacts.end()||!base_finger(*from))continue;
    if(from->at("startMs")>to->at("startMs"))std::swap(from,to);
    if(from->at("finger")!=to->at("finger")||from->at("endMs")>=to->at("startMs"))continue;
    const double from_clock=from->at("endMs"),to_clock=to->at("startMs");
    const auto a=route_edits::path_at(*from,from_clock),b=route_edits::path_at(*to,to_clock);
    // The motion witness describes a sampled interval surrounding the gap.
    // The named contacts supply its actual release and landing clocks.
    if(to->at("pressSource").is_string()&&to->at("sources").size()==1&&
       to->at("endMs").get<double>()-to_clock<=24.){
     const auto &report=result.at("report");
     const auto &source=design.source();
     const auto o=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &note){
      return note.id==to->at("pressSource")&&(note.kind=="tap"||note.kind=="sky");
     });
     const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
     const double release=last_observed_duty(report,*from)+step;
     if(o!=source.objects.end()&&release>from->at("startMs").get<double>()&&release<from_clock){
      const auto tail=route_edits::path_at(*from,release);
      const double duration=std::min(8.,to->at("endMs").get<double>()-to_clock);
      for(const auto &window:source.windows(source.ticks[o->ticks.front()])){
       double down=window[1];
       for(const auto &next:contacts)if(&next!=&*to&&next.at("finger")==to->at("finger")&&next.at("startMs")>to_clock)
        down=std::min(down,next.at("startMs").get<double>()-duration-step);
       if(down<window[0]||down<to_clock||down<=release)continue;
       const auto box=source.region(*o,down);
       auto point=b;
       point[0]=std::clamp(tail[0],box.center[0]-box.radius_x+.002,box.center[0]+box.radius_x-.002);
       if(o->kind=="sky")point[1]=std::max(box.center[1]-box.radius_y+.002,std::min(b[1],tail[1]));
       if(!box.contains(point)||screen_speed_excess(tail,release,point,down,route_peak_speed_trigger())>route_edits::kEps)continue;
       auto candidate=result;
       candidate["contacts"][from-contacts.begin()]=release_contact_prefix(*from,release);
       auto &landing=candidate["contacts"][to-contacts.begin()];
       landing["startMs"]=down;landing["endMs"]=down+duration;
       landing["path"]={json{{"timeMs",down},{"point",point}},json{{"timeMs",down+duration},{"point",point}}};
       if(commit(std::move(candidate),"motion-release-and-land"))return true;
      }
     }
    }
    for(const double ratio:{.15,.30,.45})for(const bool entry:{true,false}){
     const auto pos=entry?to:from;
     const auto origin=entry?b:a,target=entry?a:b;
     const judgment::Point point{origin[0]+ratio*(target[0]-origin[0]),origin[1]+ratio*(target[1]-origin[1])};
     auto candidate=result;
     auto &path=candidate.at("contacts")[std::size_t(pos-contacts.begin())].at("path");
     const double clock=entry?to_clock:from_clock;
     const double start=pos->at("startMs"),end=pos->at("endMs");
     const double phase=motion.at("phaseMs");
     const bool short_stationary=end-start<=2.*phase&&std::all_of(path.begin(),path.end(),[&](const auto &k){
      return k.at("point")==path.front().at("point");
     });
     if(short_stationary){
      for(auto &k:path)k["point"]=point;
     }else{
      const double anchor=std::clamp(clock+(entry?phase:-phase),start,end);
      if(anchor==clock)continue;
      const auto pose=route_edits::path_at(*pos,anchor);
      if(entry){
       while(!path.empty()&&path.front().at("timeMs")<=anchor)path.erase(path.begin());
       path.insert(path.begin(),json{{"timeMs",anchor},{"point",pose}});
       path.insert(path.begin(),json{{"timeMs",clock},{"point",point}});
      }else{
       while(!path.empty()&&path.back().at("timeMs")>=anchor)path.erase(std::prev(path.end()));
       route_edits::push_knot(path,anchor,pose);
       route_edits::push_knot(path,clock,point);
      }
     }
     if(commit(std::move(candidate),"motion-free-transfer-endpoint"))return true;
    }
   }
   return false;
  };
  auto retime_repeated_motion_peaks=[&]{
   const auto &regions=motion.at("yellowRegions");
   if(regions.size()<2||regions.front().at("contacts").size()!=1)return false;
   const auto &id=regions.front().at("contacts").front();
   if(!std::all_of(regions.begin(),regions.end(),[&](const auto &region){
     return region.at("contacts").size()==1&&region.at("contacts").front()==id;
   }))return false;
   const auto &contacts=result.at("contacts");
   const auto current=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
   if(current==contacts.end()||!base_finger(*current))return false;
   const auto &path=current->at("path");
   const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
   std::map<std::size_t,double> clocks;
   for(const auto &event:motion.at("yellowEvents")){
    if(event.at("kind")!="peak-speed"||event.at("freeTransferLowerBound")==true)continue;
    const double start=event.at("witnessStartMs"),end=event.at("witnessEndMs");
    const auto previous=std::find_if(path.begin(),path.end(),[&](const auto &knot){
      return std::abs(knot.at("timeMs").template get<double>()-start)<route_edits::kEps;
    });
    if(previous==path.end()||std::distance(previous,path.end())<3)continue;
    const auto landing=std::next(previous);
    if(std::abs(landing->at("timeMs").get<double>()-end)>=route_edits::kEps)continue;
    const double new_clock=start+(end-start)*event.at("ratio").get<double>()+step;
    if(new_clock>=std::next(landing)->at("timeMs").get<double>()-step)continue;
    clocks.emplace(std::size_t(landing-path.begin()),new_clock);
   }
   if(clocks.size()<2)return false;
   auto candidate=result;
   auto &updated=candidate.at("contacts")[current-contacts.begin()].at("path");
   for(const auto &[index,clock]:clocks)updated[index]["timeMs"]=clock;
   return commit(std::move(candidate),"motion-retime-repeated-contact-peaks");
  };
  auto smooth_motion_knot=[&]{
   const auto &contacts=result.at("contacts");
   for(const auto &event:motion.at("yellowEvents")){
    checkpoint();
    if(event.at("freeTransferLowerBound")||event.at("contacts").size()!=1||
       event.at("kind")=="window-displacement")continue;
    const auto &id=event.at("contacts").front();
    const auto pos=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    if(pos==contacts.end()||!base_finger(*pos))continue;
    const auto index=std::size_t(pos-contacts.begin());
    const double start=pos->at("startMs"),end=pos->at("endMs");
    const double witness_start=event.at("witnessStartMs"),witness_end=event.at("witnessEndMs");
    const double phase=motion.at("phaseMs");
    for(const double shoulder:{phase/2.,phase,2.*phase,4.*phase}){
     const double first=std::max(start,witness_start-shoulder),last=std::min(end,witness_end+shoulder);
     if(first>=last)continue;
     auto candidate=result;
     auto &path=candidate.at("contacts")[index].at("path");
     const auto &old=pos->at("path");
     path=json::array();
     for(const auto &k:old)if(k.at("timeMs")<first)path.push_back(k);
     route_edits::push_knot(path,first,route_edits::path_at(*pos,first));
     route_edits::push_knot(path,last,route_edits::path_at(*pos,last));
     for(const auto &k:old)if(k.at("timeMs")>last)path.push_back(k);
     if(commit(std::move(candidate),"motion-local-chord"))return true;
    }
   }
   return false;
  };
  auto continue_dye_owner=[&](const json &seed,const EcoTarget &target,double first,double limit,
                             const ProposalSink &submit){
   if(!target.dye_release)return false;
   const auto &contacts=seed.at("contacts");
   const auto &audit=seed.at("report").at("timelineAudit");
   const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
   const auto release=std::find_if(audit.at("dye").begin(),audit.at("dye").end(),[&](const auto &event){
    return event.at("kind")=="cooldown-start"&&event.at("timeMs")==*target.dye_release&&
      std::find(target.contacts.begin(),target.contacts.end(),event.at("contact"))!=target.contacts.end();
   });
   if(release==audit.at("dye").end())return false;
   const auto owner=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==release->at("contact");});
   if(owner==contacts.end()||!base_finger(*owner)||owner->at("startMs")<first)return false;
   const auto finger=owner->at("finger");
   const auto &downs=audit.at("physicalInputConsumptions");
   std::vector<std::size_t> next;
   for(std::size_t i=0;i<contacts.size();++i){
    const auto &c=contacts[i];
    if(c.at("id")!=owner->at("id")&&c.at("finger")==finger&&c.at("startMs")>=owner->at("endMs")&&
       c.at("startMs")<=target.end&&c.at("endMs")<=limit)next.push_back(i);
   }
   std::stable_sort(next.begin(),next.end(),[&](auto a,auto b){return contacts[a].at("startMs")<contacts[b].at("startMs");});
   std::vector<std::size_t> fuse{std::size_t(owner-contacts.begin())};
   std::set<std::string> duties=owner->at("sources").get<std::set<std::string>>();
   double up=owner->at("endMs");
   for(auto i:next){
    const auto &c=contacts[i];
    const double down=c.at("startMs");
    if(down-up>=cooldown||!c.at("pressSource").is_null()||std::any_of(downs.begin(),downs.end(),[&](const auto &d){
     return d.at("contact")==c.at("id");
    }))break;
    auto candidate=seed;
    fuse.push_back(i);
    for(const auto &duty:c.at("sources"))duties.insert(duty);
    const auto joined=route_edits::fuse_selected(candidate,fuse);
    candidate.at("contacts").at(joined)["sources"]=duties;
    if(submit(std::move(candidate)))return true;
    up=c.at("endMs");
    if(fuse.size()==4)break;
   }
   return false;
  };
  auto extend_protected_owner=[&](const json &seed,const EcoTarget &target,const judgment::Object &arc,
                                  double first,double limit,const ProposalSink &submit){
   if(arc.kind!="arc")return false;
   const auto &contacts=seed.at("contacts");
   const auto &dye=seed.at("report").at("timelineAudit").at("dye");
   const auto color=int(arc.arc.color);
   const std::string proper=required_arc_hand(color)+".index";
   const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
   const double phase=motion.at("phaseMs");
   for(auto capture=dye.begin();capture!=dye.end();++capture){
    if(capture->at("kind")!="acquire"||capture->at("color")!=color||
       capture->at("timeMs")!=target.begin)continue;
    const auto &id=capture->at("contact");
    if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
    const auto wrong=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    if(wrong==contacts.end()||arc_hand_allowed(arc,wrong->at("finger")))continue;
    auto release=capture;
    while(release!=dye.begin()){
     --release;
     const auto &kind=release->at("kind");
     if(release->at("color")==color&&(kind=="protected-up"||kind=="acquire"||
        kind=="cooldown-start"||kind=="proximity-release"))break;
    }
    if(release==capture||release->at("color")!=color||release->at("kind")!="protected-up")continue;
    const double up=release->at("timeMs");
    if(up<first||target.begin-up>8.*phase)continue;
    const auto owner=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
     return c.at("id")==release->at("contact")&&c.at("finger")==proper&&c.at("endMs")==up;
    });
    if(owner==contacts.end())continue;
    double stop=std::min({limit,arc.end,target.end+phase});
    for(const auto &c:contacts)if(c.at("finger")==proper&&c.at("startMs")>=up)
     stop=std::min(stop,c.at("startMs").get<double>()-step);
    const double entry=std::max(up+step,arc.time);
    if(stop<=entry||stop<=target.begin)continue;
    auto candidate=seed;
    auto &receiver=candidate.at("contacts")[std::size_t(owner-contacts.begin())];
    receiver["endMs"]=stop;
    auto &path=receiver.at("path");
    for(double time=entry;time<stop;time+=phase/2.)
     route_edits::push_knot(path,time,design.source().target(arc,time));
    route_edits::push_knot(path,stop,design.source().target(arc,stop));
    auto &duties=receiver.at("sources");
    if(std::find(duties.begin(),duties.end(),arc.id)==duties.end())duties.push_back(arc.id);
    if(submit(std::move(candidate)))return true;
   }
   return false;
  };
  auto repair_cause=[&]{
   auto queue=legality_defects(design.source(),result.at("report"));
   const bool portfolio=settings.value("_localPortfolio",false);
   if(!settings.value("_draftAcquisitionOnly",false)&&
      !result.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>()){
    const auto seed=result;
    if(reassign_high_thumb_down(s,design.finger_grants(),seed,[&](json candidate){
     return commit(std::move(candidate),"high-sky-down-finger-reassignment");
    }))return true;
    const auto &contacts=seed.at("contacts");
    for(const auto &defect:seed.at("fingerPolicy").at("sameHandGeometryDefects")){
     const auto track=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==defect[0];});
     if(track==contacts.end())continue;
     if(defect[0]!=defect[1]){
      const auto peer=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==defect[1];});
      if(peer==contacts.end()||base_finger(*track)==base_finger(*peer))continue;
      const auto index=base_finger(*track)?track:peer;
      const auto thumb=base_finger(*track)?peer:track;
      const auto &digit=thumb->at("finger").get_ref<const std::string &>();
      if(digit.substr(2)!="thumb"||thumb->at("pressSource").is_null())continue;
      const double down=thumb->at("startMs"),up=thumb->at("endMs");
      if(up-down>judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>()||
         !std::any_of(seed.at("report").at("timelineAudit").at("physicalInputConsumptions").begin(),
          seed.at("report").at("timelineAudit").at("physicalInputConsumptions").end(),[&](const auto &row){
           return row.at("contact")==thumb->at("id")&&row.at("source")==thumb->at("pressSource");
          }))continue;
      const auto note=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==thumb->at("pressSource")&&o.kind=="sky";});
      if(note==s.objects.end())continue;
      const auto box=s.region(*note,down);
      auto point=route_edits::path_at(*thumb,down);
      point[1]=box.center[1]-box.radius_y+4*route_edits::kEps;
      if(point[1]>=thumb_contact_height_limit()||!box.contains(point)||auxiliary_far_cross(digit.front(),point))continue;
      const double phase=motion.at("phaseMs");
      const auto &index_name=index->at("finger").get_ref<const std::string &>();
      for(double offset:{0.,phase,2*phase}){
       auto candidate=seed;
       for(auto &k:candidate["contacts"][thumb-contacts.begin()]["path"])k["point"]=point;
       if(offset>0){
        if(index->at("startMs").get<double>()>down-offset||index->at("endMs").get<double>()<up+offset)continue;
        const auto adjust=[&](double clock){
         auto pose=route_edits::path_at(*index,clock);
         if(!same_hand_pair_geometry_compliant(digit,point,index_name,pose,true,false))
          pose[1]=std::max(pose[1],point[1]);
         return pose;
        };
        candidate["contacts"][index-contacts.begin()]=route_edits::overlay_fn(*index,down,up,adjust,offset,true);
       }
       if(commit(std::move(candidate),"same-hand-sky-height-fit"))return true;
      }
      continue;
     }
     if(base_finger(*track))continue;
     const char hand=track->at("finger").get_ref<const std::string &>().front();
     auto candidate=seed;
     auto &path=candidate["contacts"][track-contacts.begin()]["path"];
     for(auto &k:path){
      auto point=k.at("point").get<judgment::Point>();
      if(auxiliary_far_cross(hand,point)){
       point[0]=hand=='L'?.75:.25;
       k["point"]=point;
      }
     }
     if(path!=track->at("path")&&commit(std::move(candidate),"auxiliary-reach-projection"))return true;
    }
   }
   if(!settings.value("_draftAcquisitionOnly",false)&&
      carry_ground_down_into_cooled_arc(s,result,maximum_span,[&](json candidate){
       return commit(std::move(candidate),"ground-down-arc-carry");
      }))return true;
   if(!settings.value("_draftAcquisitionOnly",false)){
    std::set<std::string> examined;
    const auto seed=result;
    for(const auto &issue:seed.at("report").at("issues")){
     if(issue.at("rule")!="E001"&&issue.at("rule")!="E006")continue;
     const std::string id=issue.at("sources").front();
     if(!examined.insert(id).second)continue;
     const auto arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
     if(arc==s.objects.end())continue;
     if(extend_arc_after_hold(s,seed,*arc,maximum_span,[&](json candidate){
      return commit(std::move(candidate),"continue-colored-hold-into-arc");
     }))return true;
     if(claim_arc_before_short_down(s,seed,*arc,maximum_span,[&](json candidate){
      return commit(std::move(candidate),"arc-entry-before-short-down");
     }))return true;
     if(carry_sky_down_into_arc(s,seed,*arc,maximum_span,[&](json candidate){
      return commit(std::move(candidate),"sky-down-continues-into-arc");
     }))return true;
     for(auto i:arc->predecessors)if(carry_sky_down_into_arc(s,seed,s.objects[i],maximum_span,[&](json candidate){
      return commit(std::move(candidate),"sky-down-continues-into-arc-chain");
     }))return true;
     if(carry_dye_past_discrete_downs(s,seed,*arc,maximum_span,[&](json candidate){
      return commit(std::move(candidate),"carry-arc-and-reassign-downs");
     }))return true;
    }
   }
   if(portfolio&&!settings.value("_draftAcquisitionOnly",false)){
    const auto seed=result;
    if(reconnect_certified_arc_owner(s,seed,maximum_span,[&](json candidate){
     return commit(std::move(candidate),"reconnect-certified-arc-owner");
    }))return true;
    if(!seed.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>()&&
       fit_hold_span(seed,[&](json candidate){return commit(std::move(candidate),"hold-position-within-same-hand-span");}))return true;
    if(repair_hold_arc_visits(s,seed,maximum_span,[&](json candidate){
     return commit(std::move(candidate),"hold-and-arc-visits");
    }))return true;
   }
   // A dye cascade groups several source judgments under a single earlier
   // owner. Use the individual failed Arc clocks for geometric proposals.
   if(portfolio&&settings.value("_directedOnly",false)&&!settings.value("_draftAcquisitionOnly",false)){
    std::set<std::string> examined;
    const auto seed=result;
    for(const auto &issue:seed.at("report").at("issues")){
     if(issue.at("rule")!="E006"&&issue.at("rule")!="E001")continue;
     const std::string id=issue.at("sources").front();
     if(!examined.insert(id).second)continue;
     const auto arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
     if(arc==s.objects.end()||arc->kind!="arc"||arc->auxiliary)continue;
     const auto submit=[&](json candidate){return commit(std::move(candidate),"arc-visit-and-color-reentry");};
     if(avoid_terminal_acquisition(s,seed,*arc,submit))return true;
     cover_missing_arc(s,*arc,seed,issue.at("startMs").get<double>()-400.,issue.at("endMs").get<double>()+400.,submit);
     if(committed&&result.at("contacts")!=seed.at("contacts"))return true;
    }
   }
   if(portfolio)enqueue_scope_targets(s,queue,result,result.at("fingerPolicy"),maximum_span);
   for(const auto &target:queue){
    checkpoint();
    double first=target.begin-400.,last=target.end+400.;
    for(const auto &contact:result.at("contacts")){
     if((!base_finger(contact)&&target.kind!="finger-authorization")||
        std::find(target.contacts.begin(),target.contacts.end(),contact.at("id"))==target.contacts.end())continue;
     const double lo=std::min(first,contact.at("startMs").get<double>()),hi=std::max(last,contact.at("endMs").get<double>());
     if(hi-lo<=maximum_span){first=lo;last=hi;}
    }
    const double limit=first+maximum_span;
    const auto &source=design.source();
    const auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==target.source;});
    // Generators read the incumbent throughout their enumeration.
    // Keep it stable until a candidate has passed both nominal replays.
    const auto seed=result;
    const auto submit=[&](json candidate){return !candidate.is_null()&&commit(std::move(candidate),"native-causal-repair");};
    if(settings.value("_draftAcquisitionOnly",false)){
     if((target.kind=="E006"||target.kind=="dye-cascade")&&
        avoid_hold_acquisition(source,seed,target,first,last,submit))return true;
     continue;
    }
    if(target.kind=="T001"&&reassign_rolled_pulse(source,seed,target,first,limit,submit))return true;
    if(portfolio&&target.kind=="finger-authorization"){
     if(reassign_released_arc_carrier(design,seed,target,first,last,[&](json proposal){
      return commit(std::move(proposal),"reassign-released-arc-and-sky-downs");
     }))return true;
     repair_scope_edge(source,seed,seed.at("fingerPolicy"),target,first,last,submit);
     if(result.at("contacts")!=seed.at("contacts"))return true;
    }
    if(portfolio&&target.kind=="E001"&&object!=source.objects.end()){
     if(extend_witnessed_hold(source,*object,seed,first,last,submit)||
        visit_open_arc_window(source,*object,seed,first,last,[&](json candidate){
         // A new index visit and the adjacent Hold pose must be replayed
         // together if the index crosses the stationary finger's span.
         if(seed.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>()&&
            !grant_detail::same_hand_geometry(candidate,&s)&&fit_hold_span(candidate,submit))return true;
         return submit(std::move(candidate));
        }))return true;
    }
    if(target.kind=="missing-down"&&object!=source.objects.end()&&object->kind=="sky"&&
       seed.at("fingerPolicy").value("fingerScopeSupported",false)&&
       seed.at("report").at("issues").size()==1){
     recover_discrete_down(source,*object,seed,first,last,[&](json proposal){
      bool accepted=false;
      fit_sky_down_at_thumb_span(source,*object,seed,proposal,[&](json candidate){
       accepted=commit(std::move(candidate),"sky-down-at-active-thumb-span");
       return accepted;
      });
      return accepted;
     });
     if(result.at("contacts")!=seed.at("contacts"))return true;
    }
    if(portfolio&&object!=source.objects.end()&&(target.kind=="missing-down"||target.kind=="missing-hold-activation")){
     if(object->kind=="hold")activate_hold_from_idle_gap(source,*object,seed,first,last,submit);
     if(object->kind=="tap"||object->kind=="sky"){
      recover_discrete_down(source,*object,seed,first,last,submit);
      if(result.at("contacts")==seed.at("contacts"))recover_down_between_duties(source,*object,seed,first,last,submit,true);
      if(result.at("contacts")!=seed.at("contacts"))return true;
      const auto oi=std::size_t(object-source.objects.begin());
      if(design.finger_grants().eligible_extra_sources.count(oi)){
       if(fit_scoped_sky_thumb(s,*object,seed,[&](json candidate){
        if(commit(candidate,"fit-low-sky-thumb-with-active-arc"))return true;
        return hand_over_aux_arc_at_index_down(s,candidate,object->time-1500.,object->time,
         [&](json handover){return commit(std::move(handover),"fit-sky-thumb-and-transfer-arc-owner");});
       }))return true;
       const double q=judgment::definition("judgment").at("dye").at("replayStepMs");
       const auto &digits=judgment::definition("execution").at("profile").at("extraFingers");
       for(const auto &name:digits)for(const auto &window:source.windows(source.ticks[object->ticks.front()])){
        const auto &finger=name.get_ref<const std::string &>();
        const bool thumb=finger=="L.thumb"||finger=="R.thumb";
        if(!thumb&&object->kind!="sky")continue;
        for(double down:{object->time,window[0]+q,window[1]-q}){
         if(down<first||down+q>last||std::any_of(seed.at("contacts").begin(),seed.at("contacts").end(),[&](const auto &c){
          return c.at("finger")==finger&&c.at("startMs")<down+q&&c.at("endMs")>down;
         })||!auxiliary_down_available(source,design.finger_grants(),*object,seed.at("contacts"),finger,down,down+q))continue;
         const auto id="scoped-down/"+object->id;
         if(std::any_of(seed.at("contacts").begin(),seed.at("contacts").end(),[&](const auto &c){return c.at("id")==id;}))continue;
         auto pose=source.target(*object,down);
         const auto box=source.region(*object,down);
         if(thumb&&object->kind=="sky"){
          pose[1]=std::max(box.center[1]-box.radius_y+.01,std::min(pose[1],.38));
          if(pose[1]>=thumb_contact_height_limit())continue;
         }
         auto reached=pose;
         reached[0]=std::clamp(finger.front()=='L'?.25:.75,
           box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
         for(const auto &point:{reached,pose}){
          if(!box.contains(point)||auxiliary_far_cross(finger.front(),point))continue;
          auto proposal=seed;
          proposal["contacts"].push_back({{"finger",finger},{"id",id},{"startMs",down},{"endMs",down+q},
           {"pressSource",object->id},{"sources",{object->id}},{"method","scope-witnessed-down"},
           {"path",json::array({json{{"timeMs",down},{"point",point}},json{{"timeMs",down+q},{"point",point}}})}});
          if(submit(std::move(proposal)))return true;
          if(reached==pose)break;
         }
        }
       }
      }
     }
     if(result.at("contacts")!=seed.at("contacts"))return true;
    }
    if(target.kind=="dye-ambiguity"){
     ambiguity_placements(source,seed,target,limit,[&](json candidate,double){return submit(std::move(candidate));});
     if(result.at("contacts")!=seed.at("contacts"))return true;
    }else if(target.kind=="E006"||target.kind=="dye-cascade"){
     if(portfolio&&avoid_hold_acquisition(source,seed,target,first,last,submit))return true;
     continue_thumb_pair(source,seed,target,maximum_span,[&](json candidate){
      return commit(std::move(candidate),"continuous-thumb-pair");
     });
     if(result.at("contacts")!=seed.at("contacts"))return true;
     if(portfolio&&bridge_same_finger_release(source,seed,first,target.dye_release?limit:last,submit))return true;
     EcoTarget causal=target;
     if(target.dye_release)causal.begin=*target.dye_release;
     const auto with_end=[&](json candidate,double){return submit(std::move(candidate));};
     if(continue_dye_owner(seed,target,first,limit,submit))return true;
     bridge_causal_dye_release(source,oracle,seed,causal,first,last,limit,with_end);
     if(result.at("contacts")!=seed.at("contacts"))return true;
     prevent_causal_tail_acquisition(source,seed,causal,first,last,limit,submit,with_end,settings.value("_localPortfolio",false));
     if(result.at("contacts")!=seed.at("contacts"))return true;
     transfer_arc_acquisition(source,seed,causal,first,last,submit);
     if(result.at("contacts")!=seed.at("contacts"))return true;
     avoid_dye_on_idle_span(source,seed,causal,first,last,submit);
     if(result.at("contacts")!=seed.at("contacts"))return true;
     if(object!=source.objects.end()){
      if(extend_protected_owner(seed,causal,*object,first,limit,submit))return true;
      cover_missing_arc(source,*object,seed,first,last,submit);
      if(result.at("contacts")!=seed.at("contacts"))return true;
      reset_opposite_dye_before_arc(source,*object,seed,first,last,maximum_span,
        [&](json candidate,double,double){return submit(std::move(candidate));},settings.value("_localPortfolio",false));
     }
    }else if(target.kind=="E007"){
     transfer_arc_acquisition(source,seed,target,first,last,submit);
    }else if(target.kind=="E001"&&object!=source.objects.end()&&object->kind=="hold"){
     cover_activated_hold_gap(source,*object,seed,target,first,last,submit);
    }else if(target.kind=="E001"&&object!=source.objects.end()&&object->kind=="arc"){
     cover_missing_arc(source,*object,seed,first,last,submit);
    }
    if(result.at("contacts")!=seed.at("contacts"))return true;
   }
   return false;
  };
  int tried=0;
  double longest_window_seconds=0.;
  bool polished_incumbent=false;
  while(committed<std::size_t(maximum_macros)&&s.issues.empty()&&!(red_clear&&yellow_clear)){
   if(red_clear&&retime_redundant_arc_visit())continue;
   if(red_clear&&settings.value("_redClearPolish",false)&&retime_repeated_motion_peaks())continue;
   if(try_alternate_cluster())continue;
   if(!red_clear&&repair_cause()){
    if(defer_to_motion_refinement){
     stop_reason="red-clear-to-motion-refinement";
     break;
    }
    // The normal flow refines a legal layout before window search. Do the
    // same when directed repair first establishes legality inside this pass.
    if(red_clear&&!yellow_clear&&!settings.value("_draftAcquisitionOnly",false)&&committed<std::size_t(maximum_macros))
     polished_incumbent=polish();
    continue;
   }
   if(settings.value("_draftAcquisitionOnly",false))break;
   const auto &events=motion.at("yellowEvents");
   const auto transfers=std::count_if(events.begin(),events.end(),[](const auto &event){
    return event.at("freeTransferLowerBound")==true;
   });
   const bool multiple_transfers=motion.at("yellowRegionCount").get<std::size_t>()>1&&
     std::size_t(transfers)>events.size()/2;
   if(red_clear&&(directed_motion||tried>0||multiple_transfers)&&
      (separate_sky_and_hold()||separate_held_control()||retime_motion_duty()||
       smooth_motion_knot()||shorten_free_transfer()))continue;
   if(red_clear&&multiple_transfers&&!polished_incumbent){
    polished_incumbent=true;
    if(polish())continue;
   }
   if(tried>=maximum_macros){
    if(red_clear&&!polished_incumbent&&polish()){polished_incumbent=true;continue;}
    break;
   }
   if(red_clear&&settings.value("_localPortfolio",false)&&
      (relocate_discrete_landing()||transfer_motion_duty()))continue;
   if(red_clear&&settings.value("_localPortfolio",false)&&
      contract_motion_witness(s,result,motion,[&](json p){return commit(std::move(p),"constrained-motion-contraction");}))continue;
   if(settings.value("_directedOnly",false))break;
   std::set<std::tuple<double,double,std::string>> seen_windows;
   auto clusters=collect_clusters();
   if(clusters.empty())break;
   if(!red_clear&&settings.value("_localPortfolio",false))
    std::stable_sort(clusters.begin(),clusters.end(),[](const auto &a,const auto &b){
     return a.end-a.begin<b.end-b.begin;
    });
   bool improved_round=false;
   // Give each fault cluster a narrow search before spending the remaining
   // replay budget on wider windows around the first one.
   for(const auto &[padding,align]:{std::pair{400.,false},{400.,true},{1000.,true},{1800.,true}}){
    if(tried>=maximum_macros||(red_clear&&yellow_clear))break;
    for(const auto &cluster:clusters){
     if(tried>=maximum_macros)break;
     checkpoint();
     const auto &policy=result.at("fingerPolicy");
     const auto grants=legality_auxiliary_grants(design,cluster.target[0],cluster.target[1],!cluster.unauthorized.empty());
     double first=cluster.begin,last=cluster.end;
     if(last-first>maximum_span)continue;
     const auto extend=[&](double begin,double end){
      const double lo=std::min(first,begin),hi=std::max(last,end);
      if(hi-lo>maximum_span)return false;
      const bool changed=first!=lo||last!=hi;
      first=lo;last=hi;
      return changed;
     };
     const auto writable=[&](const json &contact){
      const auto id=contact.at("id").get<std::string>();
      return base_finger(contact)||cluster.unauthorized.count(id)||!admitted_eco_grants(policy,id,grants).empty();
     };
     if(!align){
      first-=padding;last+=padding;
      for(const auto &contact:result.at("contacts")){
       const double cs=contact.at("startMs"),ce=contact.at("endMs");
       if(writable(contact)&&(cluster.contacts.count(contact.at("id"))||
          (cs<=cluster.end+50.&&ce>=cluster.begin-50.)))extend(cs-40.,ce+40.);
      }
      last=close_pnr_window_right(design.source(),first,last,first+maximum_span);
     }else{
      for(const auto &contact:result.at("contacts"))
       if(cluster.contacts.count(contact.at("id"))&&writable(contact))
        extend(contact.at("startMs").get<double>()-1.,contact.at("endMs").get<double>()+1.);
      const double shoulder=std::max(0.,std::min(padding,(maximum_span-(last-first))/2.));
      first-=shoulder;last+=shoulder;
      bool grew=true;
      while(grew){
       grew=false;
       for(const auto &contact:result.at("contacts")){
        const double cs=contact.at("startMs"),ce=contact.at("endMs");
        if(cs>=last||ce<=first||(cs>=first&&ce<=last)||!writable(contact))continue;
        grew|=extend(cs-1.,ce+1.);
       }
       for(const auto &note:design.source().objects){
        if(note.auxiliary||note.ticks.empty()||note.time>=last||note.end<=first||
           (note.time>=first&&note.end<=last))continue;
        grew|=extend(note.time-1.,note.end+1.);
       }
      }
      if(const auto join=next_idle_join(design.source(),result,last,std::min(last+120.,first+maximum_span)))
       last=*join;
     }
     if(!seen_windows.emplace(std::round(first),std::round(last),cluster.mode).second)continue;
     ++tried;
     if(!shared_window_search){
      owned_window_search=prepare_pnr_window_search(owned_design);
      shared_window_search=owned_window_search.get();
     }
     auto scope=pnr_window_scope(result,policy,grants,first,last,cluster.unauthorized);
     scope.dye_progress=(cluster.mode=="red");
     scope.target_kind=cluster.mode=="yellow"?"motion-yellow":"macro-red";
     scope.target_interval=cluster.target;
     if(cluster.mode=="red"){
      // Let the retention retry restore duties before the first actual
      // fault, even when the causal acquisition pulled the search upstream.
      double first_fault=std::numeric_limits<double>::infinity();
      for(const auto &issue:result.at("report").at("issues")){
       const double time=issue.at("startMs");
       if(time>=cluster.target[0]&&time<=cluster.target[1])first_fault=std::min(first_fault,time);
      }
      if(std::isfinite(first_fault))(*scope.target_interval)[0]=first_fault;
      const double limit=std::min(first+maximum_span,last+1000.);
      scope.suffix_join=next_idle_join(design.source(),result,last,limit);
      scope.suffix_limit=limit;
     }
     json macro_settings=settings;
     macro_settings["congestion"]=(cluster.mode=="red"&&!align&&!settings.value("_localPortfolio",false));
     macro_settings["beamWidth"]=macro_settings["congestion"].get<bool>()?8:
       std::max(settings.value("beamWidth",12),cluster.mode=="yellow"&&align?32:24);
     const double remaining=std::chrono::duration<double>(deadline-std::chrono::steady_clock::now()).count();
     if(remaining<std::max(3.,longest_window_seconds*1.5))break;
     // If the span cap leaves the target crossing a seam, use the native
     // idle-cut proposal and replay the splice against the uncut incumbent.
     std::optional<std::pair<json,double>> split;
     if(padding==1800.&&std::none_of(cluster.contacts.begin(),cluster.contacts.end(),[&](const auto &id){
       return scope.editable_contact_ids.count(id);
     })){
      EcoTarget crossing{cluster.begin,cluster.end,scope.target_kind,"",
       std::vector<std::string>(cluster.contacts.begin(),cluster.contacts.end())};
      split=split_crossing_index(result,crossing,first,last);
      if(split&&split->second<=first+maximum_span)scope.admission_layout=&result;
      else split.reset();
     }
     json window_evidence;
     const auto window_started=std::chrono::steady_clock::now();
     if(live_telemetry_enabled()){
      live_report_move(cluster.mode=="red"?"红线宏窗PnR":"黄区宏窗PnR",
        "局部窗口重排(束宽="+std::to_string(macro_settings.at("beamWidth").get<int>())+")",
        "重搜"+live_defect_label(scope.target_kind)+"窗口 ("+std::to_string(scope.editable_contact_ids.size())+"个可写部件)",
        false,std::make_pair(first,last),int(defect_count(result)),int(motion.at("yellowRegionCount").get<std::size_t>()));
     }
     auto proposals=replan_pnr_window(*shared_window_search,split?split->first:result,first,last,macro_settings,
       &scope,&window_evidence,&ledger);
     const auto window_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-window_started).count();
     longest_window_seconds=std::max(longest_window_seconds,window_seconds);
     window_evidence["idleSeamSplit"]=split.has_value();
     window_evidence["elapsedSeconds"]=window_seconds;
     checkpoint();
     json ev={{"windowSearch",std::move(window_evidence)},{"mode",cluster.mode},{"startMs",first},{"endMs",last},{"paddingMs",padding},{"boundaryAligned",align},
              {"proposals",proposals.size()},{"accepted",false}};
     bool accepted=false;
     for(auto &proposal:proposals){
      if(!commit(std::move(proposal),"window-pnr",&ev))continue;
      accepted=true;
      improved_round=true;
      break;
     }
     attempts.push_back(std::move(ev));
     if(accepted)break;
    }
    if(improved_round)break;
   }
   if(red_clear&&!improved_round&&
      (separate_sky_and_hold()||separate_held_control()||retime_motion_duty()||
       smooth_motion_knot()||shorten_free_transfer()))continue;
   if(red_clear&&!yellow_clear&&committed<std::size_t(maximum_macros)&&
      (improved_round||!polished_incumbent)){
    improved_round=polish()||improved_round;
    polished_incumbent=true;
   }
   if(!improved_round)break;
  }
  exhausted=tried>=maximum_macros||committed>=std::size_t(maximum_macros);
  if(exhausted)stop_reason="macro-budget";
 }catch(const RepairDeadlineReached &){
  exhausted=true;
  stop_reason=std::chrono::steady_clock::now()>=deadline?"wall-clock-watchdog":"replay-or-probe-budget";
 }
 const bool both_clear=red_clear&&yellow_clear;
 result["macroReplacement"]={{"method","post-eco-macro-pnr/1"},
   {"status",both_clear?"clear":committed>0?"partial":exhausted?"budget-exhausted":"unresolved"},
   {"redLineClear",red_clear},{"yellowLineClear",yellow_clear},{"committedMacros",committed},
   {"stopReason",both_clear?"all-clear":stop_reason},{"attempts",std::move(attempts)},
   {"replayChecks",work_usage.replayChecks-replay_begin},
   {"elapsedSeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
 if(operator_audit.enabled())result["macroReplacement"]["operatorStats"]=operator_audit.report();
 restore_audits();
 return result;
}

}
