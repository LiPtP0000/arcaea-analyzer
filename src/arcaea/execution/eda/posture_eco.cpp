#include "arcaea/execution/eda/posture_eco.hpp"

#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/hand_posture.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/route_edits.hpp"
#include "arcaea/execution/work_budget.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda {
namespace {
using Clock=std::chrono::steady_clock;
using judgment::Source;

bool kinematic_pass(const json &scenario){
  return scenario.at("redLineClear")==true&&scenario.at("motion").at("kinematicYellowLineClear")==true;
}

json posture_rows(const json &scenario){
  json rows=json::array();
  for(const auto &event:scenario.at("motion").at("yellowEvents"))
    if(event.value("category","")=="hand-posture")rows.push_back(event);
  return rows;
}

bool bounded_improvement(const json &before,const json &after){
  // Preserve even unrelated existing findings. Each residual must lie inside
  // an old window on the same hand and exceed the rule by no larger amount.
  for(const auto &row:after){
    const bool contained=std::any_of(before.begin(),before.end(),[&](const auto &old){
      return row.at("finger")==old.at("finger")&&
        row.at("startMs").template get<double>()>=old.at("startMs").template get<double>()-1e-8&&
        row.at("endMs").template get<double>()<=old.at("endMs").template get<double>()+1e-8&&
        row.at("ratio").template get<double>()<=old.at("ratio").template get<double>()+1e-10;
    });
    if(!contained)return false;
  }
  const auto score=[](const json &rows){
    double duration=0.,severity=0.;
    for(const auto &r:rows){
      const double ms=r.at("endMs").get<double>()-r.at("startMs").get<double>();
      duration+=ms;severity+=ms*(r.at("ratio").get<double>()-1.);
    }
    return std::tuple(duration,severity,rows.size());
  };
  return score(after)<=score(before);
}

bool strictly_better(const json &before,const json &after){
  if(!bounded_improvement(before,after))return false;
  if(after.size()!=before.size())return after.size()<before.size();
  double before_ms=0.,after_ms=0.,before_peak=0.,after_peak=0.;
  for(const auto &r:before){
    before_ms+=r.at("endMs").get<double>()-r.at("startMs").get<double>();
    before_peak=std::max(before_peak,r.at("ratio").get<double>());
  }
  for(const auto &r:after){
    after_ms+=r.at("endMs").get<double>()-r.at("startMs").get<double>();
    after_peak=std::max(after_peak,r.at("ratio").get<double>());
  }
  return after_ms+1e-7<before_ms||after_peak+1e-10<before_peak;
}

struct Duty {
  double first=INFINITY,last=-INFINITY;
  std::set<std::string> sources;
};

std::map<std::string,Duty> physical_duties(const json &native){
  std::map<std::string,Duty> duties;
  const auto add=[&](const json &hit){
    auto &d=duties[hit.at("contact").get<std::string>()];
    const double t=hit.at("timeMs");
    d.first=std::min(d.first,t);d.last=std::max(d.last,t);
    d.sources.insert(hit.at("source").get<std::string>());
  };
  for(const auto &hit:native.at("judgmentHits"))add(hit);
  const auto &timeline=native.at("timelineAudit");
  for(const auto &down:timeline.at("physicalInputConsumptions"))add(down);
  return duties;
}

bool swap_digit(json &contact){
  const auto f=contact.at("finger").get<std::string>();
  if((f=="L.thumb"||f=="R.thumb"))contact["finger"]=f.substr(0,2)+"index";
  else if(route_edits::is_index(f))contact["finger"]=f.substr(0,2)+"thumb";
  else return false;
  return true;
}

bool overlap(const json &a,const json &b){
  return a.at("startMs")<b.at("endMs")&&b.at("startMs")<a.at("endMs");
}

std::set<std::size_t> swap_component(const json &contacts,std::set<std::size_t> group,double maximum_span){
  bool changed=true;
  while(changed){
    changed=false;
    for(std::size_t i=0;i<contacts.size();++i){
      if(group.count(i))continue;
      const auto &c=contacts[i];
      const auto f=c.at("finger").get<std::string>();
      if(!route_edits::is_index(f)&&!(f=="L.thumb"||f=="R.thumb"))continue;
      const bool collides=std::any_of(group.begin(),group.end(),[&](std::size_t j){
        const auto g=contacts[j].at("finger").get<std::string>();
        return f[0]==g[0]&&f!=g&&overlap(c,contacts[j]);
      });
      if(collides){group.insert(i);changed=true;}
    }
    double lo=INFINITY,hi=-INFINITY;
    for(auto i:group){
      lo=std::min(lo,contacts[i].at("startMs").get<double>());
      hi=std::max(hi,contacts[i].at("endMs").get<double>());
    }
    if(hi-lo>maximum_span||group.size()>12)return {};
  }
  return group;
}

void bind_observed_duties(json &plan,const json &native){
  std::map<std::string_view,const json*> downs;
  for(const auto &down:native.at("timelineAudit").at("physicalInputConsumptions"))
    downs[down.at("contact").get_ref<const std::string &>()]=&down.at("source");
  const auto duties=physical_duties(native);
  for(auto &contact:plan.at("contacts")){
    const auto &id=contact.at("id").get_ref<const std::string &>();
    auto it=downs.find(id);
    contact["pressSource"]=it==downs.end()?json(nullptr):*it->second;
    auto duty=duties.find(id);
    contact["sources"]=duty==duties.end()?json::array():json(duty->second.sources);
  }
}

void clip_tail(json &contact,double end){
  contact=route_edits::clip_contact(contact,contact.at("startMs").get<double>(),end);
}

bool source_hold_active(const Source &source,const json &contact,double lo,double hi){
  for(auto oi:source.hold_objects){
    const auto &hold=source.objects[oi];
    if(hold.auxiliary||hold.ticks.empty()||hold.time>=hi||hold.end<=lo)continue;
    if(std::find(contact.at("sources").begin(),contact.at("sources").end(),hold.id)!=contact.at("sources").end())
      return true;
  }
  return false;
}

bool short_joint_down(const json &index,const json &thumb,const std::map<std::string,double> &downs){
  const auto index_down=downs.find(index.at("id").get<std::string>());
  const auto thumb_down=downs.find(thumb.at("id").get<std::string>());
  if(index_down==downs.end()||thumb_down==downs.end())return false;
  const auto &techniques=judgment::definition("techniques");
  const double packet=techniques.at("taxonomy").at("packetMs");
  const double short_press=techniques.at("necessaryPress").at("maximumEpisodeMs");
  const double start=index.at("startMs"),release=thumb.at("endMs");
  return index_down->second==start&&thumb_down->second==thumb.at("startMs").get<double>()&&
    std::abs(index_down->second-thumb_down->second)<=packet&&release-thumb_down->second<=short_press&&
    release>start&&release<index.at("endMs").get<double>();
}

bool hold_index_pose_through_thumb_down(json &index,const json &thumb){
  const double release=thumb.at("endMs");
  auto &path=index.at("path");
  const auto point=path.front().at("point").get<judgment::Point>();
  const auto position=route_edits::path_at(index,release);
  if(position[1]>=point[1])return false;
  json updated=json::array({path.front(),{{"timeMs",release},{"point",point}}});
  for(const auto &knot:path)if(knot.at("timeMs").get<double>()>release)updated.push_back(knot);
  path=std::move(updated);
  return true;
}

double maximum_height(const json &contact,double begin,double end){
  double height=std::max(route_edits::path_at(contact,begin)[1],route_edits::path_at(contact,end)[1]);
  for(const auto &knot:contact.at("path"))
    if(knot.at("timeMs")>begin&&knot.at("timeMs")<end)
      height=std::max(height,knot.at("point")[1].get<double>());
  return height;
}

bool lower_stationary_hold(const Source &source,const Duty &duty,json &contact){
  const auto finger=contact.at("finger").get<std::string>();
  if(finger!="L.thumb"&&finger!="R.thumb")return false;
  auto &path=contact.at("path");
  const auto point=path.front().at("point").get<judgment::Point>();
  if(!std::all_of(path.begin(),path.end(),[&](const auto &k){return k.at("point")==point;}))return false;
  const double start=contact.at("startMs"),end=contact.at("endMs");
  for(auto oi:source.hold_objects){
    const auto &hold=source.objects[oi];
    if(!duty.sources.count(hold.id)||hold.time>=end||hold.end<=start||point[1]<=hold.point[1])continue;
    // Keep this stationary duty's horizontal pose, including a placement
    // shared by multiple inputs. Offer the ordinary ground height for its
    // new thumb role and replay every actual duty on the edited contact.
    for(auto &k:path)k["point"][1]=hold.point[1];
    return true;
  }
  return false;
}

}

void repair_thumb_index_posture(const Source &source,json &plan,const json &settings){
  const auto &initial=plan.at("signoff").at("scenarios");
  if(initial.size()!=2||!std::all_of(initial.begin(),initial.end(),kinematic_pass)||
     (posture_rows(initial[0]).empty()&&posture_rows(initial[1]).empty()))return;
  const auto &rules=judgment::definition("execution").at("handPostureYellow");
  const auto started=Clock::now();
  const double seconds=rules.at("repairSeconds");
  const auto deadline=started+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
  const int maximum=rules.at("maximumCandidates");
  const double max_span=rules.at("maximumSwapSpanMs");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double slice=judgment::definition("judgment").at("dye").at("replayStepMs");
  const auto &geo=judgment::definition("judgment").at("geometry");
  const double sky_height=(geo.at("affYOffset").get<double>()+geo.at("affYScale").get<double>())/
    geo.at("analyzerUnitScale").get<double>();
  json actions=json::array();
  int checks=0,mirrored_checks=0,refinements=0;
  const auto budget=[&]{return checks<maximum&&Clock::now()<deadline&&!optional_work_exhausted();};
  DrcOracle oracle(source);
  while(budget()){
    const auto &scenarios=plan.at("signoff").at("scenarios");
    const auto before=posture_rows(scenarios[0]),mirror_before=posture_rows(scenarios[1]);
    if(before.empty()&&mirror_before.empty())break;
    const auto &native=scenarios[0].at("native");
    const auto duties=physical_duties(native);
    std::map<std::string,double> downs;
    for(const auto &down:native.at("timelineAudit").at("physicalInputConsumptions"))
      downs.emplace(down.at("contact").get<std::string>(),down.at("timeMs").get<double>());
    const auto &contacts=plan.at("contacts");
    const auto &targets=before.empty()?mirror_before:before;
    bool committed=false;

    const auto try_candidate=[&](json proposal,const char *operation){
      if(!budget())return false;
      ++checks;
      auto actual=oracle.assess(proposal);
      if(actual.at("coverage")!=1.||!actual.at("sourceIssues").empty()||
         !actual.at("timelineAudit").at("ambiguities").empty()||
         std::any_of(actual.at("issues").begin(),actual.at("issues").end(),
           [](const auto &r){return r.at("rule")!="J007";}))return false;
      bind_observed_duties(proposal,actual);
      auto after=thumb_index_yellows(source,proposal,actual);
      if(!(before.empty()?after.empty():strictly_better(before,after)))return false;
      auto motion=review_route_motion(proposal);
      if(motion.at("yellowLineClear")!=true){
        if(motion.at("invalidRouteConditions")!=0||refinements>=4||!budget())return false;
        ++refinements;
        // Tightening a transfer can preserve the new finger assignment while
        // moving a down inside its actual Pure window.
        try{
          RepairBudget local(std::min(3.,std::chrono::duration<double>(deadline-Clock::now()).count()));
          auto refined=refine_layout_seed(source,proposal,{{"strength","deep"},{"maximumReplayChecks",28}});
          if(review_route_motion(refined).at("yellowLineClear")!=true)return false;
          proposal=std::move(refined);
        }catch(const RepairDeadlineReached &){return false;}
      }
      if(!budget())return false;
      ++mirrored_checks;
      auto signed_plan=signoff(source,proposal);
      const auto &views=signed_plan.at("scenarios");
      if(views.size()!=2||!std::all_of(views.begin(),views.end(),kinematic_pass))return false;
      const auto original_after=posture_rows(views[0]),mirror_after=posture_rows(views[1]);
      if(!bounded_improvement(before,original_after)||!bounded_improvement(mirror_before,mirror_after)||
         (!strictly_better(before,original_after)&&!strictly_better(mirror_before,mirror_after)))return false;
      bind_observed_duties(proposal,views[0].at("native"));
      plan["contacts"]=std::move(proposal["contacts"]);
      plan["report"]=views[0].at("native");
      plan["fingerPolicy"]=views[0].at("scope");
      plan["softwareAccepted"]=signed_plan.at("passed");
      plan["signoff"]=std::move(signed_plan);
      actions.push_back({{"operation",operation},{"originalRemaining",original_after.size()},
        {"mirrorRemaining",mirror_after.size()}});
      return true;
    };

    for(const auto &target:targets){
      std::set<std::size_t> pair;
      for(std::size_t i=0;i<contacts.size();++i)
        if(std::find(target.at("contacts").begin(),target.at("contacts").end(),contacts[i].at("id"))!=target.at("contacts").end())
          pair.insert(i);
      if(pair.size()!=2)continue;
      const auto component=swap_component(contacts,pair,max_span);
      const auto has_idle_duty=[&](const json &c){
        const auto id=c.at("id").get<std::string>();
        const double lo=c.at("startMs"),hi=c.at("endMs");
        return !duties.count(id)&&!source_hold_active(source,c,lo,hi);
      };
      const auto flip=[&](const auto &group){
        auto proposal=physical_layout(plan);
        for(auto i:group)swap_digit(proposal["contacts"][i]);
        return proposal;
      };
      for(auto i:pair){
        if(!has_idle_duty(contacts[i]))continue;
        auto proposal=physical_layout(plan);
        proposal["contacts"].erase(proposal["contacts"].begin()+i);
        if(try_candidate(std::move(proposal),"drop-idle-contact")){committed=true;break;}
      }
      if(committed||!budget())break;
      if(try_candidate(flip(pair),"exchange-pair")||
         (!component.empty()&&component!=pair&&try_candidate(flip(component),"exchange-component"))){
        committed=true;break;
      }
      const auto first=*pair.begin(),second=*pair.rbegin();
      const bool first_index=route_edits::is_index(contacts[first].at("finger"));
      const auto index=first_index?first:second;
      const auto thumb=first_index?second:first;
      const auto &supporting_index=contacts[index];
      const auto &short_thumb=contacts[thumb];
      const double allowed=target.at("threshold").get<double>()*sky_height;
      const auto &activations=native.at("timelineAudit").at("holdActivations");
      const double index_start=supporting_index.at("startMs"),index_end=supporting_index.at("endMs");
      const double overlap_begin=std::max(index_start,short_thumb.at("startMs").get<double>());
      const double overlap_end=std::min(index_end,short_thumb.at("endMs").get<double>());
      const auto &index_path=supporting_index.at("path");
      const auto activation=std::find_if(activations.begin(),activations.end(),[&](const auto &event){
        return event.at("contact")==supporting_index.at("id")&&event.at("timeMs")==index_start;
      });
      if(activation!=activations.end()&&index_end-index_start<=phase&&overlap_begin<overlap_end&&
         std::all_of(index_path.begin(),index_path.end(),[&](const auto &knot){
           return knot.at("point")==index_path.front().at("point");
         })){
        const auto hold=std::find_if(source.hold_objects.begin(),source.hold_objects.end(),[&](auto oi){
          return source.objects[oi].id==activation->at("source");
        });
        auto point=route_edits::path_at(supporting_index,index_start);
        const double raised=maximum_height(short_thumb,overlap_begin,overlap_end)-.875*allowed;
        if(hold!=source.hold_objects.end()&&raised>point[1]){
          point[1]=raised;
          if(source.accepts(source.objects[*hold],point,index_start)){
            auto candidate=physical_layout(plan);
            for(auto &knot:candidate["contacts"][index]["path"])knot["point"]=point;
            if(try_candidate(std::move(candidate),"raise-index-hold-activation")){
              committed=true;break;
            }
          }
        }
      }
      if(short_joint_down(supporting_index,short_thumb,downs)){
        auto stationary_entry=physical_layout(plan);
        if(hold_index_pose_through_thumb_down(stationary_entry["contacts"][index],short_thumb)&&
           try_candidate(std::move(stationary_entry),"hold-index-pose-through-thumb-down")){
          committed=true;break;
        }
        const auto &inputs=native.at("timelineAudit").at("physicalInputConsumptions");
        const auto down=std::find_if(inputs.begin(),inputs.end(),[&](const auto &hit){
          return hit.at("contact")==supporting_index.at("id");
        });
        const auto sky=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &object){
          return down!=inputs.end()&&object.kind=="sky"&&object.id==down->at("source");
        });
        if(sky!=source.objects.end()){
          const double start=supporting_index.at("startMs"),release=short_thumb.at("endMs");
          auto point=route_edits::path_at(supporting_index,start);
          const double raised=maximum_height(short_thumb,overlap_begin,release)-.875*allowed;
          if(raised>point[1]){
            point[1]=raised;
            if(source.accepts(*sky,point,start)){
              const auto &path=supporting_index.at("path");
              auto previous=path.end();
              for(const double duration:{4*phase,3*phase,5*phase,2*phase,6*phase}){
                const auto join=std::lower_bound(path.begin(),path.end(),release+duration,
                  [](const auto &knot,double time){return knot.at("timeMs")<time;});
                if(join==path.end()||join==previous)continue;
                previous=join;
                if(screen_speed_excess(point,release,join->at("point").get<judgment::Point>(),
                   join->at("timeMs"),route_peak_speed_trigger())>route_edits::kEps)continue;
                auto candidate=physical_layout(plan);
                auto &entry=candidate["contacts"][index]["path"];
                entry=json::array();
                route_edits::push_knot(entry,start,point);
                route_edits::push_knot(entry,release,point);
                for(auto knot=join;knot!=path.end();++knot)entry.push_back(*knot);
                if(try_candidate(std::move(candidate),"fit-index-sky-entry-before-descent")){
                  committed=true;break;
                }
              }
            }
          }
        }
      }
      if(committed||!budget())break;
      const auto arc_duties=duties.find(supporting_index.at("id").get<std::string>());
      const auto thumb_down=downs.find(short_thumb.at("id").get<std::string>());
      const double short_release=short_thumb.at("endMs");
      const double short_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
      if(arc_duties!=duties.end()&&thumb_down!=downs.end()&&short_release-thumb_down->second<=short_press){
        const double begin=std::max(thumb_down->second,supporting_index.at("startMs").get<double>());
        const double end=std::min(short_release,supporting_index.at("endMs").get<double>());
        const double height=route_edits::path_at(short_thumb,begin)[1];
        // A short real Sky down can share the posture with a low Arc by
        // moving the index inside that Arc's actual acceptance box.
        for(auto oi:source.arc_objects){
          const auto &arc=source.objects[oi];
          if(arc.auxiliary||!arc_duties->second.sources.count(arc.id)||
             begin>=end||arc.time>begin||arc.end<end)continue;
          const double raise=height-allowed/2.;
          if(raise<=route_edits::path_at(supporting_index,begin)[1])continue;
          auto pose=route_edits::path_at(supporting_index,(begin+end)/2.);
          pose[1]=raise;
          if(!source.accepts(arc,pose,(begin+end)/2.))continue;
          for(double shoulder:{2*phase,4*phase}){
            auto candidate=physical_layout(plan);
            candidate["contacts"][index]=route_edits::overlay_fn(supporting_index,begin,end,
              [&](double t){
                auto p=route_edits::path_at(supporting_index,t);
                p[1]=std::max(p[1],raise);
                return p;
              },shoulder,true);
            if(try_candidate(std::move(candidate),"raise-index-within-active-arc")){
              committed=true;break;
            }
          }
          if(committed)break;
        }
      }
      if(committed||!budget())break;
      auto swapped=flip(pair);
      for(const auto &group:{pair,component}){
        if(group.empty())continue;
        auto candidate=flip(group);
        bool lowered=false;
        for(auto i:group){
          const auto duty=duties.find(contacts[i].at("id").get<std::string>());
          if(duty!=duties.end())lowered|=lower_stationary_hold(source,duty->second,candidate["contacts"][i]);
        }
        if(lowered&&try_candidate(std::move(candidate),"exchange-with-lower-hold")){
          committed=true;break;
        }
      }
      if(committed||!budget())break;
      for(const auto &group:{pair,component}){
        if(group.empty())continue;
        auto proposal=flip(group);
        std::vector<std::size_t> dropped;
        for(std::size_t i=contacts.size();i-->0;){
          if(!has_idle_duty(contacts[i]))continue;
          const auto &idle=contacts[i];
          if(!group.count(i)&&std::none_of(group.begin(),group.end(),[&](auto j){
            return i!=j&&proposal["contacts"][j].at("finger")==idle.at("finger")&&overlap(idle,contacts[j]);
          }))continue;
          dropped.push_back(i);
        }
        for(auto i:dropped)proposal["contacts"].erase(proposal["contacts"].begin()+i);
        if(!dropped.empty()&&try_candidate(std::move(proposal),"exchange-and-drop-idle-blocker")){committed=true;break;}
      }
      if(committed||!budget())break;
      // A previous contact on the new digit can collide with the exchanged
      // start. Keep its last actual duty and offer short, stepped releases.
      for(auto i:pair){
        const auto &entry=swapped["contacts"][i];
        const double enter=entry.at("startMs");
        for(std::size_t j=0;j<contacts.size()&&budget()&&!committed;++j){
          if(pair.count(j)||contacts[j].at("finger")!=entry.at("finger")||
             contacts[j].at("startMs")>=enter||contacts[j].at("endMs").get<double>()<enter-4*phase)continue;
          const auto &old=contacts[j];
          const auto duty=duties.find(old.at("id").get<std::string>());
          if(duty==duties.end())continue;
          for(double shoulder:{2*slice,phase,2*phase,4*phase}){
            const double end=enter-shoulder;
            if(end<=duty->second.last||end>=old.at("endMs").get<double>())continue;
            auto candidate=swapped;
            clip_tail(candidate["contacts"][j],end);
            if(try_candidate(std::move(candidate),"exchange-with-early-release")){committed=true;break;}
          }
        }
        if(committed)break;
      }
      if(committed||!budget())break;
      for(const auto &group:{pair,component}){
        if(group.empty()||committed||!budget())continue;
        const auto exchange=flip(group);
        for(auto i:group){
          if(committed||!budget())break;
          const auto &old=contacts[i];
          const auto &entry=exchange["contacts"][i];
          const auto duty=duties.find(old.at("id").get<std::string>());
          if(duty==duties.end())continue;
          const double up=old.at("endMs"),down=old.at("startMs");
          for(std::size_t j=0;j<contacts.size()&&!committed&&budget();++j){
            const auto &next=exchange["contacts"][j];
            const double enter=next.at("startMs");
            if(i==j||next.at("finger")!=entry.at("finger")||enter<=down||std::abs(enter-up)>4*phase)continue;
            for(double shoulder:{2*slice,phase,2*phase,4*phase}){
              const double end=enter-shoulder;
              if(end<=duty->second.last||end>=up)continue;
              auto candidate=exchange;
              clip_tail(candidate["contacts"][i],end);
              if(try_candidate(std::move(candidate),"shorten-exchanged-tail")){committed=true;break;}
            }
          }
        }
      }
      if(committed||!budget())break;
      // Split at the nearby physical episode or registered Source seams.
      // Actual input, protected release and cooldown are checked by replay.
      std::set<double> seams,protected_seams;
      const double lo=target.at("startMs"),hi=target.at("endMs");
      for(auto i:pair){
        const double start=contacts[i].at("startMs");
        seams.insert(start);seams.insert(contacts[i].at("endMs").get<double>());
        // Leave a full two-phase shoulder for the new digit before its down.
        seams.insert(std::ceil((start-2*phase)/slice)*slice);
      }
      for(const auto &event:native.at("timelineAudit").at("dye"))
        if(event.value("kind","")=="protected-up"&&event.contains("contact")&&
           std::find(target.at("contacts").begin(),target.at("contacts").end(),event.at("contact"))!=target.at("contacts").end())
          protected_seams.insert(event.at("timeMs").get<double>());
      for(auto oi:source.arc_objects){
        const auto &arc=source.objects[oi];
        if(!arc.auxiliary&&arc.end>=lo-4*phase&&arc.end<=hi+4*phase)seams.insert(arc.end);
      }
      seams.insert(protected_seams.begin(),protected_seams.end());
      std::vector<double> ordered(seams.begin(),seams.end());
      const auto nearest_edge=[&](double t){return std::min(std::abs(t-lo),std::abs(t-hi));};
      std::stable_sort(ordered.begin(),ordered.end(),[&](double a,double b){return std::pair(!protected_seams.count(a),nearest_edge(a))<
        std::pair(!protected_seams.count(b),nearest_edge(b));});
      for(double seam:ordered){
        const double shoulder=protected_seams.count(seam)?20*phase:4*phase;
        if(seam<lo-shoulder||seam>hi+shoulder||!budget())continue;
        for(double gap:{1.6*phase,slice,.4*phase,.8*phase}){
          if(committed||!budget())break;
          const bool first_swap_after=std::abs(seam-lo)<std::abs(seam-hi);
          for(bool swap_after:{first_swap_after,!first_swap_after}){
            if(!budget())break;
            auto candidate=physical_layout(plan);
            std::vector<std::pair<std::size_t,std::size_t>> exchanged;
            for(auto i:pair){
              const auto &c=contacts[i];
              const double begin=c.at("startMs"),end=c.at("endMs");
              if(begin<seam&&end>seam+gap){
                auto head=route_edits::clip_contact(c,begin,seam);
                auto tail=route_edits::clip_contact(c,seam+gap,end);
                tail["id"]=c.at("id").get<std::string>()+"/posture-"+std::to_string(checks);
                tail["pressSource"]=nullptr;
                swap_digit(swap_after?tail:head);
                const auto index=swap_after?candidate["contacts"].size():i;
                exchanged.emplace_back(i,index);
                candidate["contacts"][i]=std::move(head);
                candidate["contacts"].push_back(std::move(tail));
              }else if((swap_after&&begin>=seam)||(!swap_after&&end<=seam)){
                swap_digit(candidate["contacts"][i]);exchanged.emplace_back(i,i);
              }
            }
            if(exchanged.empty())continue;
            if(try_candidate(candidate,"exchange-at-duty-seam")){committed=true;break;}
            bool lowered=false;
            for(const auto &[old,index]:exchanged){
              const auto duty=duties.find(contacts[old].at("id").get<std::string>());
              if(duty!=duties.end())lowered|=lower_stationary_hold(source,duty->second,candidate["contacts"][index]);
            }
            if(lowered&&try_candidate(std::move(candidate),"exchange-at-seam-with-lower-hold")){
              committed=true;break;
            }
          }
        }
        if(committed)break;
      }
      if(committed)break;
    }
    if(!committed)break;
  }
  if(!actions.empty()&&settings.value("includeRobustnessDiagnostics",false))
    plan["signoff"]=signoff(source,plan,settings);
  plan["handPostureEco"]={{"candidateChecks",checks},{"dualViewChecks",mirrored_checks},
    {"motionRefinements",refinements},{"committed",std::move(actions)},
    {"seconds",std::chrono::duration<double>(Clock::now()-started).count()}};
}
}
