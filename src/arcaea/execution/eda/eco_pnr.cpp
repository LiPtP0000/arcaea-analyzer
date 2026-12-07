#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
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
  int windows=0,directed_windows=0;
  const auto target_key=[](const EcoTarget &target){
   return std::tuple{target.kind!="finger-authorization",target.begin,target.end,target.kind,target.source,target.related_source};
  };
  using TargetKey=decltype(target_key(EcoTarget{}));
  std::array<std::array<std::optional<TargetKey>,3>,2> cursor;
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
     struct DeferredRepair {
      EcoCommitResult transaction;
      json event;
      int yellow;
     };
     std::optional<DeferredRepair> deferred;
     auto apply_transaction=[&](EcoCommitResult transaction){
      result=std::move(transaction.layout);
      policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
        arc_hand_violations(design.source(),result,result.at("report")));
      committed+=transaction.committed;
      event["accepted"]=changed=true;
      event["suffixVerifiedByFreshReplay"]=true;
      event.erase("reason");
      if(!repair_work_exhausted())clean_empty_auxiliary();
     };
     auto apply_deferred=[&]{
      if(changed||!deferred)return;
      if(event.contains("windowSearch"))deferred->event["windowSearch"]=std::move(event["windowSearch"]);
      event=std::move(deferred->event);
      apply_transaction(std::move(deferred->transaction));
     };
     auto try_transaction=[&](json proposal,bool preserve_route_peak=false){
      if(proposal.is_null()){event["reason"]="no-window-route";return;}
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
        deferred=DeferredRepair{std::move(transaction),std::move(audit),yellow};
       }
       return;
      }
      record_route(event);
      apply_transaction(std::move(transaction));
     };
     try{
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
     if(expansion<=1&&defect.kind=="finger-authorization")
      offer_four_down_base_carriers(design,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       proposal["report"]=oracle.assess(proposal);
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
      if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last))try_transaction(std::move(*route));
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      for(const double cut:unauthorized_arc_tail_clocks(design.source(),result,policy,defect)){
       repair_checkpoint();
       if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last,cut,true))try_transaction(std::move(*route));
       if(changed)break;
       if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last,cut))try_transaction(std::move(*route));
       if(changed)break;
      }
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      separate_auxiliary_down(design.source(),result,policy,defect,first,last,[&](json proposal){
       repair_checkpoint();
       proposal["report"]=oracle.assess(proposal);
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
     if(!changed&&defect.kind=="E007")try_transaction(advance_required_entry(design.source(),result,defect));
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
      });
     if(defect.kind=="T001")try_transaction(offload_rolled_down(result,defect));
     if(!changed&&expansion<=1&&defect.kind=="E001"&&object!=s.objects.end())
      cover_activated_hold_gap(design.source(),*object,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       event["activatedHoldGapCandidates"]=event.value("activatedHoldGapCandidates",0)+1;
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
      });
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
      apply_deferred();
      audit.push_back(std::move(event));
      throw;
     }
     apply_deferred();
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
 return result;
}

}
