#include "arcaea/execution/eda/sky_hand_polish.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/eco_pnr_detail.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/route_edits.hpp"
#include "arcaea/execution/work_budget.hpp"

#include <algorithm>
#include <array>
#include <tuple>

namespace arcaea::schedule::eda {
namespace {
using Clock=std::chrono::steady_clock;
using judgment::Source;
}

void polish_crossed_sky_entries(const Source &source,json &plan,const json &settings){
  if(plan.at("signoff").at("passed")!=true)return;
  const auto deadline=Clock::now()+std::chrono::seconds(25);
  std::map<std::string_view,const judgment::Object*> notes;
  std::map<std::string_view,const judgment::Object*> sky_notes;
  for(auto i:source.discrete_order){
    const auto &o=source.objects[i];
    notes.emplace(o.id,&o);
    if(o.kind=="sky")sky_notes.emplace(o.id,&o);
  }
  struct SkyCandidate {std::string id;bool zero_score;int full_screen_transfers;double lateral_speed;};
  struct TransferExposure {int full_screen_transfers=0;double maximum_speed=0;};
  std::vector<SkyCandidate> candidates;
  std::map<std::string_view,std::vector<const json*>> index_routes;
  for(const auto &c:plan.at("contacts")){
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    if(finger=="L.index"||finger=="R.index")index_routes[finger].push_back(&c);
  }
  std::map<std::string_view,TransferExposure> lateral_transfers;
  for(auto &[finger,route]:index_routes){
    std::stable_sort(route.begin(),route.end(),[](auto a,auto b){return a->at("startMs")<b->at("startMs");});
    for(std::size_t i=1;i<route.size();++i){
      const auto &a=*route[i-1],&b=*route[i];
      const double dx=std::abs(a.at("path").back().at("point")[0].get<double>()-
                                b.at("path").front().at("point")[0].get<double>());
      const double dt=b.at("startMs").get<double>()-a.at("endMs").get<double>();
      const double speed=dx/std::max(1.,dt);
      for(const auto *c:{&a,&b}){
        auto &transfers=lateral_transfers[c->at("id").get_ref<const std::string &>()];
        transfers.full_screen_transfers+=(dx>1.);
        transfers.maximum_speed=std::max(transfers.maximum_speed,speed);
      }
    }
  }
  for(const auto &c:plan.at("contacts")){
    if(!c.at("pressSource").is_string())continue;
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    const double x=c.at("path").front().at("point")[0];
    if(((finger=="L.index"&&x>1.)||(finger=="R.index"&&x<0.))&&
       sky_notes.count(c.at("pressSource").get_ref<const std::string &>())){
      const auto &transfers=lateral_transfers[c.at("id").get_ref<const std::string &>()];
      candidates.push_back({c.at("id").get<std::string>(),
        sky_notes.at(c.at("pressSource").get_ref<const std::string &>())->score==0.,
        transfers.full_screen_transfers,transfers.maximum_speed});
    }
  }
  std::stable_sort(candidates.begin(),candidates.end(),[](const auto &a,const auto &b){
    return std::tie(a.zero_score,a.full_screen_transfers,a.lateral_speed)>
      std::tie(b.zero_score,b.full_screen_transfers,b.lateral_speed);
  });
  lateral_transfers.clear();
  index_routes.clear();
  json accepted=json::array();
  unsigned checks=0;
  std::set<std::string> before_ids;
  for(const auto &hit:plan.at("signoff").at("scenarios").front().at("native").at("timelineAudit").at("physicalInputConsumptions"))
    before_ids.insert(hit.at("source"));
  const auto try_plan=[&](json &proposal,const json &edits){
    if(Clock::now()>=deadline||checks>=16||optional_work_exhausted()||
       review_route_motion(proposal).at("yellowLineClear")!=true)return false;
    ++checks;
    auto signed_plan=signoff(source,proposal);
    if(signed_plan.at("passed")!=true)return false;
    const auto &report=signed_plan.at("scenarios").front().at("native");
    std::map<std::string,std::string> present;
    for(const auto &hit:report.at("timelineAudit").at("physicalInputConsumptions"))
      present.emplace(hit.at("source"),hit.at("contact"));
    if(!std::all_of(before_ids.begin(),before_ids.end(),[&](const auto &id){return present.count(id);})||
       !std::all_of(edits.begin(),edits.end(),[&](const auto &edit){
         if(edit.at("source").is_null())return true;
         const auto hit=present.find(edit.at("source").template get<std::string>());
         return hit!=present.end()&&hit->second==edit.at("contact");
       }))return false;
    proposal["report"]=report;
    proposal["signoff"]=std::move(signed_plan);
    proposal["softwareAccepted"]=true;
    for(const auto &edit:edits)accepted.push_back(edit);
    plan=std::move(proposal);
    return true;
  };
  // Very wide crossed support can tie an otherwise legal packet or Arc
  // lane to the wrong hand. Move the nearby duties together so the proposal
  // has a natural approach and exit as well as an uncrossed down.
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  std::vector<judgment::Interval> far_routes;
  for(const auto &c:plan.at("contacts")){
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    if(finger=="L.index"||finger=="R.index")continue;
    if(std::any_of(c.at("path").begin(),c.at("path").end(),[&](const auto &k){
      const double x=k.at("point")[0];
      return finger.front()=='L'?x>1.5:x<-.5;
    }))far_routes.push_back({c.at("startMs"),c.at("endMs")});
  }
  struct DownPose {double time,end,x;char hand;};
  std::vector<DownPose> downs;
  std::map<std::string_view,const json*> by_id;
  for(const auto &c:plan.at("contacts"))by_id.emplace(c.at("id").get_ref<const std::string &>(),&c);
  for(const auto &down:plan.at("signoff").at("scenarios").front().at("native").at("timelineAudit").at("physicalInputConsumptions")){
    if(down.at("targetJudgmentHit")!=true)continue;
    const auto contact=by_id.find(down.at("contact").get_ref<const std::string &>());
    if(contact==by_id.end())continue;
    const auto &c=*contact->second;
    const double t=down.at("timeMs");
    downs.push_back({t,c.at("endMs"),route_edits::path_at(c,t)[0],
      c.at("finger").get_ref<const std::string &>().front()});
  }
  std::sort(downs.begin(),downs.end(),[](const auto &a,const auto &b){return a.time<b.time;});
  for(std::size_t i=0;i<downs.size();++i)for(std::size_t j=i+1;j<downs.size()&&downs[j].time-downs[i].time<=2.;++j){
    const auto &a=downs[i],&b=downs[j];
    if(a.hand==b.hand||a.end<=b.time)continue;
    const auto &left=a.hand=='L'?a:b;
    const auto &right=a.hand=='R'?a:b;
    if(left.x-right.x>1.5)far_routes.push_back({a.time,b.time+8.});
  }
  std::sort(far_routes.begin(),far_routes.end());
  std::vector<judgment::Interval> wide_spans;
  for(const auto &r:far_routes){
    if(!wide_spans.empty()&&r[0]<=wide_spans.back()[1]+8.*phase)
      wide_spans.back()[1]=std::max(wide_spans.back()[1],r[1]);
    else wide_spans.push_back(r);
  }
  for(const auto &span:wide_spans)for(double shoulder:{0.,4.*phase,8.*phase}){
    if(Clock::now()>=deadline||checks>=4||optional_work_exhausted())break;
    const auto &rows=plan.at("contacts");
    const auto &report=plan.at("report");
    auto proposal=plan;
    auto edits=json::array(),continuations=json::array();
    for(std::size_t i=0;i<rows.size();++i){
      const auto &c=rows[i];
      const double down=c.at("startMs"),up=c.at("endMs");
      if(down<span[0]-shoulder||down>span[1]+shoulder)continue;
      const auto &finger=c.at("finger").get_ref<const std::string &>();
      const auto other_side=[&](double x){return finger.front()=='L'?x>.5:x<.5;};
      const auto &path=c.at("path");
      if(!other_side(path.front().at("point")[0]))continue;
      auto &changed=proposal["contacts"][i];
      if(up>span[1]+shoulder||!std::all_of(path.begin(),path.end(),[&](const auto &k){
        return other_side(k.at("point")[0]);
      })){
        if(!c.at("pressSource").is_string()||up-down<=2.*phase)continue;
        double duty=up;
        for(const auto &hit:report.at("judgmentHits"))
          if(hit.at("contact")==c.at("id")&&hit.at("source")!=c.at("pressSource"))
            duty=std::min(duty,hit.at("timeMs").get<double>());
        if(duty>=up||duty-down<=2.*phase)continue;
        auto tail=route_edits::clip_contact(c,duty-quantum,up);
        tail["id"]=c.at("id").get<std::string>()+"/post-down-control";
        tail["pressSource"]=nullptr;
        auto &sources=tail.at("sources");
        sources.erase(std::remove(sources.begin(),sources.end(),c.at("pressSource")),sources.end());
        continuations.push_back(std::move(tail));
        changed=route_edits::clip_contact(c,down,down+8.);
        changed["sources"]=json::array({c.at("pressSource")});
      }
      auto near=finger;
      near.front()=finger.front()=='L'?'R':'L';
      changed["finger"]=near;
      edits.push_back({{"source",c.at("pressSource")},{"contact",c.at("id")},{"from",finger},{"to",near},{"downMs",down}});
    }
    if(edits.empty())continue;
    for(auto &tail:continuations)proposal["contacts"].push_back(std::move(tail));
    if(try_plan(proposal,edits))break;
    if(shoulder==0.||Clock::now()>=deadline||checks>=4)continue;
    const auto motion=review_route_motion(proposal);
    if(motion.at("yellowRegionCount")!=1)continue;
    const auto repair=macro_replace_layout(source,proposal,{{"_localPortfolio",true},{"_directedOnly",true},
      {"_directedMotionFirst",true},{"maximumMacroReplacements",4},{"maximumMacroSeconds",8.}});
    proposal["contacts"]=repair.at("contacts");
    if(try_plan(proposal,edits))break;
  }
  // When both auxiliary digits reach across the display in one chord, keep
  // the original downs and try the reciprocal assignment on the nearer side.
  const auto auxiliary_side=[](const json &c){
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    if(finger!="L.middle"&&finger!="R.middle"&&finger!="L.ring"&&finger!="R.ring")return 0;
    if(!c.at("pressSource").is_string()||c.at("sources").size()!=1||
       c.at("endMs").get<double>()-c.at("startMs").get<double>()>24.)return 0;
    const auto &path=c.at("path");
    const auto &point=path.front().at("point");
    if(!std::all_of(path.begin(),path.end(),[&](const auto &k){return k.at("point")==point;}))return 0;
    const double x=point[0];
    return finger.front()=='L'&&x>1.?1:finger.front()=='R'&&x<0.?-1:0;
  };
  std::map<double,std::array<std::optional<std::size_t>,2>> auxiliary_pairs;
  const auto &initial_contacts=plan.at("contacts");
  for(std::size_t i=0;i<initial_contacts.size();++i){
    const auto &c=initial_contacts[i];
    const auto side=auxiliary_side(c);
    if(side)auxiliary_pairs[c.at("startMs").get<double>()][side>0]=i;
  }
  for(const auto &[t,pair]:auxiliary_pairs){
    if(Clock::now()>=deadline||checks>=4||optional_work_exhausted())break;
    if(!pair[0]||!pair[1])continue;
    const auto &rows=plan.at("contacts");
    const auto &a=rows[*pair[0]],&b=rows[*pair[1]];
    if(auxiliary_side(a)!=-1||auxiliary_side(b)!=1)continue;
    auto proposal=plan;
    proposal["contacts"][*pair[0]]["finger"]=b.at("finger");
    proposal["contacts"][*pair[1]]["finger"]=a.at("finger");
    auto edits=json::array({
      {{"source",a.at("pressSource")},{"contact",a.at("id")},{"from",a.at("finger")},{"to",b.at("finger")},{"downMs",t}},
      {{"source",b.at("pressSource")},{"contact",b.at("id")},{"from",b.at("finger")},{"to",a.at("finger")},{"downMs",t}}
    });
    if(try_plan(proposal,edits))continue;
    // The chord can inherit reversed hands from nearby Arc or Hold duties.
    // Reassign complete surrounding episodes that stay on one side.
    for(std::size_t i=0;i<rows.size();++i){
      if(i==*pair[0]||i==*pair[1])continue;
      const auto &c=rows[i];
      const double begin=c.at("startMs"),end=c.at("endMs");
      if(begin<t-350.||begin>t+250.||end<t-25.||end>t+450.)continue;
      const auto &finger=c.at("finger").get_ref<const std::string &>();
      auto new_finger=finger;
      new_finger.front()=finger.front()=='L'?'R':'L';
      const bool crosses=std::all_of(c.at("path").begin(),c.at("path").end(),[&](const auto &k){
        const double x=k.at("point")[0];
        return finger.front()=='L'?x>.5:x<.5;
      });
      if(!crosses)continue;
      proposal["contacts"][i]["finger"]=new_finger;
      edits.push_back({{"source",c.at("pressSource")},{"contact",c.at("id")},{"from",finger},{"to",new_finger},{"downMs",begin}});
    }
    if(edits.size()>2)try_plan(proposal,edits);
  }
  const double pure=judgment::definition("judgment").at("parameters").at("bigPureMs");
  // Route the whole pulse run when changing isolated sky inputs would
  // leave fast return trips through the surrounding ground inputs.
  const auto reroute=[&](double first,double last,const std::map<std::string,int> &thumb_grants){
    const auto layout=plan.at("contacts");
    return eco_pnr_detail::reroute_crossed_pulse_run(source,layout,first,last,thumb_grants,deadline,[&](json rows){
      auto proposal=plan;
      auto edits=json::array();
      for(std::size_t i=0;i<rows.size();++i){
        const auto &c=rows[i],&old=layout[i];
        if(c==old)continue;
        edits.push_back({{"source",c.at("pressSource")},{"contact",c.at("id")},
                         {"from",old.at("finger")},{"to",c.at("finger")},{"downMs",c.at("startMs")}});
      }
      if(edits.empty())return false;
      proposal["contacts"]=std::move(rows);
      return try_plan(proposal,edits);
    });
  };
  const auto &scope=plan.at("signoff").at("scenarios").front().at("scope");
  std::vector<std::pair<judgment::Interval,std::map<std::string,int>>> anchored_runs;
  for(const auto &proof:scope.at("certificates")){
    if(proof.value("supportMethod",std::string())!="outer-chord-anchors-with-ground-bridges")continue;
    std::map<std::string,int> selected;
    for(const auto &id:proof.at("downSources")){
      const auto &key=id.get_ref<const std::string &>();
      if(const auto note=notes.find(key);note!=notes.end())selected.emplace(key,note->second->point[0]<.5?0:1);
    }
    if(!selected.empty())anchored_runs.emplace_back(
      judgment::Interval{proof.at("startMs").get<double>()-58.,proof.at("endMs").get<double>()+47.},
      std::move(selected));
  }
  for(const auto &[range,grants]:anchored_runs){
    if(Clock::now()>=deadline||optional_work_exhausted())break;
    reroute(range[0],range[1],grants);
  }
  std::vector<double> crossed_clocks;
  for(const auto &c:plan.at("contacts")){
    if(!c.at("pressSource").is_string()||c.at("sources").size()!=1)continue;
    const auto found=sky_notes.find(c.at("pressSource").get_ref<const std::string &>());
    if(found==sky_notes.end()||found->second->score!=0.)continue;
    const auto &o=*found->second;
    if((o.point[0]<0.&&c.at("finger")=="R.index")||(o.point[0]>1.&&c.at("finger")=="L.index"))
      crossed_clocks.push_back(o.time);
  }
  std::sort(crossed_clocks.begin(),crossed_clocks.end());
  std::size_t best_begin=0,best_end=0;
  for(std::size_t begin=0,end=0;begin<crossed_clocks.size();begin=end){
    end=begin+1;
    while(end<crossed_clocks.size()&&crossed_clocks[end]-crossed_clocks[end-1]<350.&&
          crossed_clocks[end]-crossed_clocks[begin]<2200.)++end;
    if(end-begin>best_end-best_begin){best_begin=begin;best_end=end;}
  }
  for(std::size_t begin=best_begin;begin<std::min(best_begin+3,best_end)&&best_end-begin>=3;++begin){
    if(Clock::now()>=deadline||optional_work_exhausted())break;
    if(reroute(crossed_clocks[begin]-66.,crossed_clocks[best_end-1]+55.,{}))break;
  }
  // A nearer-hand high down may be legal on its own but too close to a
  // neighbouring floor pulse. Retiming that pulse within its own Pure
  // window can make space without changing the surrounding continuous duty.
  const auto prepare_floor_neighbours=[&](json &rows,std::size_t index,json &edits){
    const auto &sky=rows.at(index);
    const auto &finger=sky.at("finger");
    const double start=sky.at("startMs"),end=sky.at("endMs");
    const double sky_x=sky.at("path").front().at("point")[0];
    std::optional<std::size_t> before,after;
    for(std::size_t i=0;i<rows.size();++i){
      const auto &c=rows[i];
      if(i==index||c.at("finger")!=finger)continue;
      if(c.at("endMs")<=start&&(!before||c.at("endMs")>rows[*before].at("endMs")))before=i;
      if(c.at("startMs")>=end&&(!after||c.at("startMs")<rows[*after].at("startMs")))after=i;
    }
    for(const auto &[peer,earlier]:{std::pair{before,true},std::pair{after,false}}){
      if(!peer)continue;
      auto &c=rows[*peer];
      const double down=c.at("startMs"),up=c.at("endMs"),duration=up-down;
      if(duration>24.||(earlier?start-up:down-end)>80.||
         c.at("sources").size()!=1||!c.at("pressSource").is_string()||
         c.at("sources").front()!=c.at("pressSource"))continue;
      const auto note=notes.find(c.at("pressSource").get_ref<const std::string &>());
      if(note==notes.end()||note->second->kind!="tap")continue;
      const auto &path=c.at("path");
      if(!std::all_of(path.begin(),path.end(),[&](const auto &k){return k.at("point")==path.front().at("point");}))continue;
      double target=note->second->time+(earlier?-pure:pure);
      for(const auto &neighbour:rows){
        if(&neighbour==&c||neighbour.at("finger")!=finger)continue;
        if(earlier&&neighbour.at("endMs")<=down)
          target=std::max(target,neighbour.at("endMs").get<double>());
        if(!earlier&&neighbour.at("startMs")>=up)
          target=std::min(target,neighbour.at("startMs").get<double>()-duration);
      }
      if((earlier&&target>=down)||(!earlier&&target<=down))continue;
      auto point=path.front().at("point").get<judgment::Point>();
      const auto box=source.region(*note->second,target);
      point[0]=std::clamp(sky_x,box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
      if(!source.accepts(*note->second,point,target))continue;
      c["startMs"]=target;c["endMs"]=target+duration;
      c["path"]={json{{"timeMs",target},{"point",point}},json{{"timeMs",target+duration},{"point",point}}};
      edits.push_back({{"source",note->first},{"contact",c.at("id")},{"from",finger},{"to",finger},{"downMs",target}});
    }
  };
  for(const auto &entry:candidates){
    if(Clock::now()>=deadline||checks>=8||optional_work_exhausted())break;
    const auto &id=entry.id;
    const auto &contacts=plan.at("contacts");
    const auto contact=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    if(contact==contacts.end())continue;
    const auto &o=*sky_notes.at(contact->at("pressSource").get_ref<const std::string &>());
    const std::string old_finger=contact->at("finger"),near=old_finger=="L.index"?"R.index":"L.index";
    const double start=contact->at("startMs"),end=contact->at("endMs"),cut=std::min(start+8,end);
    const auto origin=route_edits::path_at(*contact,start);
    if((old_finger!="L.index"||origin[0]<=1.)&&(old_finger!="R.index"||origin[0]>=0.))continue;
    std::optional<std::size_t> paired_floor;
    const judgment::Object *floor_note=nullptr;
    if(cut==end)for(std::size_t i=0;i<contacts.size();++i){
      const auto &c=contacts[i];
      if(c.at("finger")!=near||!c.at("pressSource").is_string()||
         c.at("sources").size()!=1||c.at("sources").front()!=c.at("pressSource")||
         c.at("endMs").get<double>()-c.at("startMs").get<double>()>24.)continue;
      const auto n=notes.find(c.at("pressSource").get_ref<const std::string &>());
      if(n==notes.end()||n->second->kind!="tap"||std::abs(n->second->time-o.time)>2.)continue;
      paired_floor=i;
      floor_note=n->second;
      break;
    }
    for(const auto &[shift,shorten_pose]:{std::pair{0.,false},std::pair{0.,true},
                                          std::pair{-20.,true},std::pair{20.,true},
                                          std::pair{pure,true}}){
      auto pose=origin;
      const double down=start+shift,up=down+(cut-start);
      if(shorten_pose){
        const auto box=source.region(o,down);
        if(box.radius_x<=0.)continue;
        const double inset=std::min(.01,box.radius_x*.25);
        pose[0]=std::clamp(old_finger=="R.index"?0.:1.,
                           box.center[0]-box.radius_x+inset,box.center[0]+box.radius_x-inset);
        double low=0.,high=origin[1];
        if(!source.accepts(o,{pose[0],high},down))continue;
        for(int i=0;i<8;++i){
          const double mid=(low+high)/2;
          if(source.accepts(o,{pose[0],mid},down))high=mid;
          else low=mid;
        }
        pose[1]=std::min(origin[1],high+.02);
      }
      if(!source.accepts(o,pose,down)||std::abs(down-o.time)>pure||
         std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
           return (!paired_floor||&c!=&contacts[*paired_floor])&&
             c.at("finger")==near&&c.at("startMs")<up&&c.at("endMs")>down;
         }))continue;
      auto proposal=plan;
      auto &rows=proposal.at("contacts");
      const auto index=std::size_t(contact-contacts.begin());
      auto &pulse=rows.at(index);
      pulse["finger"]=near;pulse["startMs"]=down;pulse["endMs"]=up;
      pulse["sources"]=json::array({o.id});pulse["path"]={json{{"timeMs",down},{"point",pose}},json{{"timeMs",up},{"point",pose}}};
      if(cut<end){
        auto suffix=route_edits::clip_contact(*contact,cut,end);
        suffix["id"]=id+"/arc-after-local-down";
        suffix["pressSource"]=nullptr;
        auto &duties=suffix.at("sources");
        duties.erase(std::remove(duties.begin(),duties.end(),json(o.id)),duties.end());
        rows.push_back(std::move(suffix));
      }
      auto edits=json::array({{{"source",o.id},{"contact",id},{"from",old_finger},{"to",near},{"downMs",down}}});
      if(paired_floor){
        // Retiming two members of a chord onto one index is still a roll.
        // Keep both independent downs by also exchanging the floor pulse.
        const auto &old=contacts[*paired_floor];
        const double old_down=old.at("startMs"),duration=old.at("endMs").get<double>()-old_down;
        bool applied=false;
        for(double t:{old_down,floor_note->time-pure+1.,floor_note->time+pure-1.}){
          if(std::any_of(rows.begin(),rows.end(),[&](const auto &c){
            return c.at("finger")==old_finger&&c.at("startMs")<t+duration&&c.at("endMs")>t;
          }))continue;
          const auto box=source.region(*floor_note,t);
          auto point=route_edits::path_at(old,old_down);
          point[0]=std::clamp(.5,box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
          if(!source.accepts(*floor_note,point,t))continue;
          auto &reassigned=rows[*paired_floor];
          reassigned["finger"]=old_finger;reassigned["startMs"]=t;reassigned["endMs"]=t+duration;
          reassigned["path"]={json{{"timeMs",t},{"point",point}},json{{"timeMs",t+duration},{"point",point}}};
          edits.push_back({{"source",floor_note->id},{"contact",old.at("id")},{"from",near},{"to",old_finger},{"downMs",t}});
          applied=try_plan(proposal,edits);
          if(applied)break;
          edits.erase(edits.size()-1);
          reassigned=old;
        }
        if(applied)break;
        continue;
      }
      if(try_plan(proposal,edits))break;
      if(shorten_pose&&cut==end){
        prepare_floor_neighbours(rows,index,edits);
        if(edits.size()>1&&try_plan(proposal,edits))break;
      }
    }
  }
  std::map<double,std::vector<std::size_t>> packets;
  const auto &rows=plan.at("contacts");
  for(std::size_t i=0;i<rows.size();++i){
    const auto &c=rows[i];
    if(!c.at("pressSource").is_string()||c.at("sources").size()!=1||
       (c.at("finger")!="L.index"&&c.at("finger")!="R.index")||
       c.at("endMs").get<double>()-c.at("startMs").get<double>()>24.)continue;
    const auto o=notes.find(c.at("pressSource").get_ref<const std::string &>());
    if(o!=notes.end())packets[o->second->time].push_back(i);
  }
  for(const auto &[clock,packet]:packets){
    if(Clock::now()>=deadline||checks>=12||optional_work_exhausted())break;
    if(packet.size()!=2)continue;
    const auto &current=plan.at("contacts");
    auto left=packet.front(),right=packet.back();
    if(current[left].at("finger")=="R.index")std::swap(left,right);
    const auto &a=current[left],&b=current[right];
    const double t=std::max(a.at("startMs").get<double>(),b.at("startMs").get<double>());
    if(a.at("finger")!="L.index"||b.at("finger")!="R.index"||
       t>=a.at("endMs")||t>=b.at("endMs")||
       route_edits::path_at(a,t)[0]<=route_edits::path_at(b,t)[0]+.15)continue;
    auto proposal=plan;
    proposal["contacts"][left]["finger"]="R.index";
    proposal["contacts"][right]["finger"]="L.index";
    try_plan(proposal,json::array({
      {{"source",a.at("pressSource")},{"contact",a.at("id")},{"from","L.index"},{"to","R.index"},{"downMs",a.at("startMs")}},
      {{"source",b.at("pressSource")},{"contact",b.at("id")},{"from","R.index"},{"to","L.index"},{"downMs",b.at("startMs")}}
    }));
  }
  if(!accepted.empty()){
    plan["fingerPolicy"]=finger_policy(source,plan,finger_necessity(source));
    if(settings.value("includeRobustnessDiagnostics",false))plan["signoff"]=signoff(source,plan,settings);
  }
  if(checks)plan["skyHandPolish"]={{"replayChecks",checks},{"accepted",std::move(accepted)}};
}

} // namespace arcaea::schedule::eda
