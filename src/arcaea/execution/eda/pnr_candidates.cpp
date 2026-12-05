#include "arcaea/execution/eda/pnr_constraints.hpp"
namespace arcaea::schedule::eda::pnr_detail {
bool in_region(const json &regions,const std::string &id,double t){
  for(const auto &r:regions)if(t>=r.at("startMs").get<double>()-eps&&t<=r.at("endMs").get<double>()+eps)for(const auto &member:r.at("contacts"))if(member==id)return true;
  return false;
}
RegionIndex region_index(const json &scope){RegionIndex out;for(const auto &r:scope)for(const auto &id:r.at("contacts"))out[id].push_back({r.at("startMs"),r.at("endMs")});return out;}
bool in_region(const RegionIndex &regions,const std::string &id,double t){auto it=regions.find(id);if(it==regions.end())return false;for(auto [a,b]:it->second)if(t>=a-eps&&t<=b+eps)return true;return false;}
bool freezes_normal_motion(const json &candidate,const json &baseline,const json &regions,const ContactIndex &index,const std::set<std::string> &moved){
  const auto indexed=region_index(regions);
  for(const auto &id:moved){
    const auto &old=baseline.at("contacts").at(index.at(id));
    const auto &next=candidate.at("contacts").at(index.at(id));if(next.at("finger")!=old.at("finger")||next.at("startMs")!=old.at("startMs"))return false;
    if(next.at("endMs")!=old.at("endMs")&&!in_region(indexed,old.at("id"),old.at("endMs")))return false;
    std::vector<double> times;for(const auto *p:{&old,&next})for(const auto &k:p->at("path"))times.push_back(k.at("timeMs"));
    for(double t:times)if(!in_region(indexed,old.at("id"),t)&&distance(at(old,t),at(next,t))>eps)return false;
  }return candidate.at("contacts").size()==baseline.at("contacts").size();
}
json finger_route(const json &plan,const std::string &finger){
  std::vector<const json*> cs;for(const auto &c:plan.at("contacts"))if(c.at("finger")==finger)cs.push_back(&c);
  std::sort(cs.begin(),cs.end(),[](const json *a,const json *b){return a->at("startMs").get<double>()<b->at("startMs").get<double>();});json path=json::array();
  for(auto c:cs)for(const auto &k:c->at("path")){if(!path.empty()&&path.back().at("timeMs")==k.at("timeMs")){if(distance(path.back().at("point"),k.at("point"))>eps)return nullptr;continue;}path.push_back(k);}
  return {{"path",path}};
}
json clipped_route(const json &route,const std::string &finger,double a,double b){json path={{{"timeMs",a},{"point",at(route,a)}}};const auto &raw=route.at("path");auto begin=std::upper_bound(raw.begin(),raw.end(),a,[](double t,const json &k){return t<k.at("timeMs").get<double>();});for(auto it=begin;it!=raw.end()&&it->at("timeMs").get<double>()<b;++it)path.push_back(*it);path.push_back({{"timeMs",b},{"point",at(route,b)}});return {{"contacts",{{{"id","physical-window"},{"finger",finger},{"startMs",a},{"endMs",b},{"path",path}}}}};}
bool local_physics_contract(const json &old,const json &next,const Recipe &recipe,const json &scope,json &evidence){
  const auto &target=scope.at(recipe.first-1);std::string finger=target.at("finger");if(old.is_null()||next.is_null())return false;
  double a=std::max(target.at("startMs").get<double>(),std::min(old.at("path").front().at("timeMs").get<double>(),next.at("path").front().at("timeMs").get<double>())),b=std::min(target.at("endMs").get<double>(),std::max(old.at("path").back().at("timeMs").get<double>(),next.at("path").back().at("timeMs").get<double>()));if(b<=a)return false;
  auto local=review_route_motion(clipped_route(next,finger,a,b));double before=measure_route_motion(clipped_route(old,finger,a,b)).at("motionDemand"),after=local.at("route").at("motionDemand");bool clear=local.at("yellowLineClear");
  evidence={{"targetYellowClear",clear},{"localMotionBefore",before},{"localMotionAfter",after}};return clear&&after<before-eps;
}
json apply_recipe(const json &p,const Recipe &r,const ContactIndex &index){
  if(!r.eco.is_null())return r.eco;
  auto out=bare(p);for(const auto &e:r.edits){auto &c=out["contacts"].at(index.at(e.id));std::map<double,Point> knots;
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<e.a||k.at("timeMs").get<double>()>e.b)knots[k.at("timeMs")]=k.at("point").get<Point>();
    for(const auto &k:e.path)splice_knot(knots,k.at("timeMs"),k.at("point").get<Point>());
    if(e.fixed_a)splice_knot(knots,e.a,at(c,e.a));if(e.fixed_b)splice_knot(knots,e.b,at(c,e.b));
    json path=json::array();for(const auto &[t,q]:knots)path.push_back({{"timeMs",t},{"point",q}});c["path"]=std::move(path);c["method"]="local-yellow-source-window-refinement";
  }return out;
}
std::optional<Recipe> retime_peak_edges(const json &p,const ContactIndex &indices,
    const json &events,const json &region,std::size_t target,double phase,bool late_phase){
  if(!region.contains("seedWindowMs"))return {};
  const double seed_a=region.at("seedWindowMs")[0],seed_b=region.at("seedWindowMs")[1];
  std::string id;
  for(const auto &e:events){
    if(e.at("finger")!=region.at("finger")||e.at("kind")!="peak-speed"||
       e.at("startMs").get<double>()>=seed_b||e.at("endMs").get<double>()<=seed_a)continue;
    if(e.value("freeTransferLowerBound",false)||e.at("contacts").size()!=1)return {};
    const auto owner=e.at("contacts")[0].get<std::string>();
    if(!id.empty()&&owner!=id)return {};
    id=owner;
  }
  if(id.empty())return {};
  const auto &c=p.at("contacts").at(indices.at(id));
  const double down=c.at("startMs"),up=c.at("endMs");
  const double a=std::max({down+(c.at("pressSource").is_null()?0.:8.),region.at("startMs").get<double>(),seed_a-phase});
  const double b=std::min({up,region.at("endMs").get<double>(),seed_b+phase});
  if(b<=a)return {};
  std::vector<double> time{a};std::vector<Point> points{at(c,a)};
  for(const auto &k:c.at("path")){
    const double t=k.at("timeMs");
    if(t>a&&t<b){time.push_back(t);points.push_back(k.at("point"));}
  }
  time.push_back(b);points.push_back(at(c,b));
  const double speed=route_peak_speed_trigger()*(1.-1e-4);bool fast=false;
  std::vector<double> minimum{a};
  for(std::size_t i=1;i<time.size();++i){
    const double dt=time[i]-time[i-1],travel=distance(points[i-1],points[i])*1000./speed;
    fast|=travel>dt+eps;
    minimum.push_back(minimum.back()+std::max(travel,std::min(dt,1e-5)));
  }
  if(!fast||minimum.back()>b)return {};
  struct Block {std::size_t count;double slack;};
  std::vector<Block> blocks;
  for(std::size_t i=1;i+1<time.size();++i){
    blocks.push_back({1,time[i]-minimum[i]});
    while(blocks.size()>1){
      auto &right=blocks.back(),&left=blocks[blocks.size()-2];
      if(left.slack<=right.slack)break;
      left.slack=(left.slack*left.count+right.slack*right.count)/(left.count+right.count);
      left.count+=right.count;blocks.pop_back();
    }
  }
  json path={{{"timeMs",a},{"point",points.front()}}};std::size_t i=1;bool crosses_phase=false;
  for(const auto &block:blocks){
    const double slack=std::clamp(block.slack,0.,b-minimum.back());
    for(std::size_t j=0;j<block.count;++j,++i){
      const double t=minimum[i]+slack;
      crosses_phase|=std::abs(t-time[i])>phase;
      path.push_back({{"timeMs",t},{"point",points[i]}});
    }
  }
  // Search larger phase shifts after the incumbent independent Source-clock fits.
  if(crosses_phase!=late_phase)return {};
  path.push_back({{"timeMs",b},{"point",points.back()}});
  Recipe r;r.family="speed-limited-knot-clocks";r.first=target;r.targets={target};r.id=id;
  r.time=a;r.end_time=b;r.edits.push_back({id,r.family,a,b,std::move(path),true,true});
  return r;
}
std::vector<Recipe> recipes(const Source &s,const json &p,const json &report,double phase,const json &scope,json &construction,RecipeMemo &memo,const std::set<std::size_t> &composition_excluded_targets,bool fallback,bool tightened,bool exclusive_phase){
  const WindowCredits credits(report);
  std::vector<std::vector<Recipe>> alternatives;std::vector<Recipe> independent_choices,tail_releases,terminal_extensions,gap_reentries,sky_exchanges,slow_recoveries;auto review=review_route_motion(p);std::size_t index=0;
  std::map<std::string,json> routes;for(const std::string finger:{"L.index","R.index"})routes[finger]=finger_route(p,finger);
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::map<std::string,std::pair<double,double>> source_clocks;
  std::map<std::string,std::pair<json,json>> contact_clocks;
  std::map<std::string,std::vector<const json*>> actual_by_contact;
  for(const auto &h:report.at("judgmentHits")){
    actual_by_contact[h.at("contact")].push_back(&h);
    const double t=h.at("timeMs");auto [it,fresh]=source_clocks.try_emplace(h.at("source"),std::make_pair(t,t));
    if(!fresh){it->second.first=std::min(it->second.first,t);it->second.second=std::max(it->second.second,t);}
    auto [ci,inserted]=contact_clocks.try_emplace(h.at("contact"),std::make_pair(h,h));
    if(!inserted){if(t<ci->second.first.at("timeMs").get<double>())ci->second.first=h;if(t>ci->second.second.at("timeMs").get<double>())ci->second.second=h;}
  }
  const auto indices=contact_index(p);
  std::vector<Recipe> clock_fits;
  for(const auto &region:scope){
    ++index;if(region.at("finger")!="L.index"&&region.at("finger")!="R.index")continue;double severity=0;
    for(const auto &e:review.at("yellowEvents"))if(e.at("finger")==region.at("finger")&&e.at("startMs").get<double>()<=region.at("endMs").get<double>()&&e.at("endMs").get<double>()>=region.at("startMs").get<double>())severity=std::max(severity,e.at("ratio").get<double>());
    if(!severity)continue;
    if((!fallback&&!tightened)||exclusive_phase){
      if(auto r=retime_peak_edges(p,indices,review.at("yellowEvents"),region,index,phase,exclusive_phase))
        clock_fits.push_back(std::move(*r));
    }
    // A discrete press followed by a single credited Hold tick has two independent
    // clocks. The press keeps its full dwell; the Hold can land later inside
    // its actual scoring window, with a complete coherent-clock shoulder.
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &event:review.at("yellowEvents")){
      if(event.at("finger")!=region.at("finger")||event.at("kind")!="peak-speed"||
         !event.value("freeTransferLowerBound",false)||event.at("contacts").size()!=2)continue;
      const double old_up=event.at("witnessStartMs"),old_down=event.at("witnessEndMs");
      if(old_up<region.at("startMs").get<double>()||old_down>region.at("endMs").get<double>()||old_down-old_up>phase)continue;
      const auto ci=contact_index(p);
      const auto &press=p.at("contacts").at(ci.at(event.at("contacts")[0]));
      const auto &hold=p.at("contacts").at(ci.at(event.at("contacts")[1]));
      const auto &press_hits=actual_by_contact[press.at("id")],&hold_hits=actual_by_contact[hold.at("id")];
      if(press.at("pressSource").is_null()||!hold.at("pressSource").is_null()||
         press_hits.size()!=1||hold_hits.size()!=1||press_hits.front()->at("source")!=press.at("pressSource")||
         press.at("endMs")!=old_up||hold.at("startMs")!=old_down)continue;
      const auto &button=*objects.at(press.at("pressSource")),&ground=*objects.at(hold_hits.front()->at("source"));
      if((button.kind!="sky"&&button.kind!="tap")||ground.kind!="hold")continue;
      const auto *tick=ticks.at(hold_hits.front()->at("judgment"));
      Point a=at(press,old_up),b=at(hold,old_down);
      bool stationary=true;for(const auto &[contact,point]:{std::make_pair(&press,a),std::make_pair(&hold,b)})
        for(const auto &k:contact->at("path"))stationary&=distance(point,k.at("point"))<eps;
      if(!stationary)continue;
      const double radius=judgment::definition("execution").at("motionReview").at("touchAreaStability").at("radiusFraction");
      const double ground_top=(1+4.5*.4)/8.5;
      const double guard=1e-4;
      for(bool inset:{false,true}){
        Point from=a,to=b;
        if(inset){
          const double hx=(button.kind=="sky"?1.9/8.5*button.width:.25)*(1-radius)-guard;
          const double hy=2.5/8.5*(1-radius)-guard,ground_x=.25*(1-radius)-guard,ceiling=ground_top-2.5/8.5*radius-guard;
          if(hx<=0||hy<=0||ground_x<=0)continue;
          const Point center=s.target(button,press.at("startMs")),target=s.target(ground,old_down);
          const Point middle{(center[0]+target[0])/2,(center[1]+target[1])/2};
          from={std::clamp(middle[0],center[0]-hx,center[0]+hx),button.kind=="sky"?std::clamp(middle[1],center[1]-hy,center[1]+hy):std::min(middle[1],ceiling)};
          to={std::clamp(middle[0],target[0]-ground_x,target[0]+ground_x),std::min(middle[1],ceiling)};
        }
        // Leave enough transfer time even with one changed boundary at either
        // coherent probe; retain a stable Hold dwell through the late probe.
        const double travel=distance(from,to)*1000/route_peak_speed_trigger();
        const double earliest=std::ceil(old_up+phase+std::max(8.,travel*(1+1e-4)));
        double down=INFINITY;
        for(const auto &window:s.windows(*tick)){
          const double t=std::max(earliest,window[0]+phase);
          if(t<=window[1]-phase)down=std::min(down,t);
        }
        const double up=std::max(hold.at("endMs").get<double>(),down+phase+8);
        if(!std::isfinite(down)||down<=old_down||up>region.at("endMs").get<double>())continue;
        bool free=true;for(const auto &c:p.at("contacts"))if(c.at("finger")==hold.at("finger")&&c.at("id")!=hold.at("id")&&
            c.at("startMs").get<double>()>=old_down&&c.at("startMs").get<double>()<up+8)free=false;
        if(!free)continue;
        auto candidate=bare(p);auto &moved=candidate["contacts"].at(ci.at(hold.at("id")));
        moved["startMs"]=down;moved["endMs"]=up;moved["path"]={{{"timeMs",down},{"point",to}},{{"timeMs",up},{"point",to}}};
        auto &press_path=candidate["contacts"].at(ci.at(press.at("id")))["path"];
        if(inset)for(auto &k:press_path)k["point"]=from;
        Recipe r;r.family="eco-task-replan";r.id=hold.at("id");r.first=index;r.targets={index};r.time=region.at("startMs");r.end_time=region.at("endMs");r.urgency=severity;r.eco=std::move(candidate);
        json changed={r.id};if(inset)changed.push_back(press.at("id"));
        for(const auto &id:changed)r.edits.push_back({id,"press-hold-return",r.time,r.end_time,json::array()});
        r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"holdReturnDownMs",down},{"insetPress",inset}};
        tail_releases.push_back(std::move(r));break;
      }
    }
    // A real unobserved tail can consume the following transfer's whole
    // clock shoulder. Try clipping the CURRENT credited path before a box
    // fit changes its scoring clocks or spends both reconstruction attempts.
    // Connected multi-transfer packets retain their existing joint portfolio.
    // This remains an ordinary ECO proposal under all cumulative budgets.
    if(region.at("contacts").size()==2)for(const auto &e:review.at("yellowEvents")){
      if(e.at("finger")!=region.at("finger")||!e.value("freeTransferLowerBound",false)||e.at("startMs").get<double>()<region.at("startMs").get<double>()||e.at("endMs").get<double>()>region.at("endMs").get<double>())continue;
      const json *tail=nullptr,*next=nullptr;
      for(const auto &c:p.at("contacts"))if(c.at("finger")==region.at("finger")){
        if(std::abs(c.at("endMs").get<double>()-e.at("witnessStartMs").get<double>())<=eps)tail=&c;
        if(std::abs(c.at("startMs").get<double>()-e.at("witnessEndMs").get<double>())<=eps)next=&c;
      }
      if(!tail||!next||!contact_clocks.count(tail->at("id")))continue;
      const auto &hit=contact_clocks.at(tail->at("id")).second;
      if(objects.at(hit.at("source"))->kind!="arc")continue;
      double edge=std::max(tail->at("startMs").get<double>()+8,hit.at("timeMs").get<double>()+phase+4);
      if(edge<region.at("startMs").get<double>()||edge>=tail->at("endMs").get<double>()-8||next->at("startMs").get<double>()-edge<=phase)continue;
      auto candidate=bare(p);auto &c=candidate["contacts"].at(contact_index(p).at(tail->at("id")));std::map<double,Point> knots;
      for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<edge)knots[k.at("timeMs")]=k.at("point").get<Point>();
      const double last=hit.at("timeMs");const auto from=at(*tail,edge),to=at(*next,next->at("startMs"));
      const double length=distance(from,to),allowed=(next->at("startMs").get<double>()-edge)*route_peak_speed_trigger()*(1-1e-6)/1000;
      const double fraction=length>eps?std::max(0.,1-allowed/length):0.;knots[edge]=from;
      // The scoring pose stays exact. Spend only the genuinely unobserved
      // tail on a small egress when clipping alone leaves a fast transfer.
      if(fraction>0&&edge>last){splice_knot(knots,last,at(*tail,last));for(auto &[t,q]:knots)if(t>last){double weight=(t-last)/(edge-last);for(int axis=0;axis<2;++axis)q[axis]+=fraction*weight*(to[axis]-from[axis]);}}
      c["path"]=json::array();for(const auto &[t,q]:knots)c["path"].push_back({{"timeMs",t},{"point",q}});c["endMs"]=edge;
      bool recovered=false,following_tail=false;double scope_end=region.at("endMs");
      auto &follow=candidate["contacts"].at(contact_index(p).at(next->at("id")));auto &recovery=follow["path"];
      if(!next->at("pressSource").is_null())for(std::size_t j=1;j+1<recovery.size();++j){
        const auto &a=recovery[j-1],&b=recovery[j],&rest=recovery[j+1];double start=a.at("timeMs"),stop=b.at("timeMs");
        if(start<next->at("startMs").get<double>()+8-eps||start<region.at("startMs").get<double>()||stop<=start)continue;
        double required=start+distance(a.at("point").get<Point>(),b.at("point").get<Point>())*1000/route_peak_speed_trigger()*(1+1e-6);
        if(required<=stop+eps||required>rest.at("timeMs").get<double>()||required>scope_end||distance(b.at("point"),rest.at("point"))>eps)continue;
        bool observed=false;for(const auto &h:report.at("judgmentHits"))observed|=h.at("contact")==next->at("id")&&h.at("timeMs").get<double>()>start+eps&&h.at("timeMs").get<double>()<=required+eps;
        if(observed)continue;recovery[j]["timeMs"]=required;recovered=true;break;
      }
      if(recovered&&contact_clocks.count(next->at("id"))){const auto &h=contact_clocks.at(next->at("id")).second;double up=h.at("timeMs").get<double>()+phase+4,old_up=next->at("endMs");
        const auto &heuristic=judgment::definition("execution").at("search").at("trajectoryRelaxation").at("windowHeuristic");
        if(objects.at(h.at("source"))->kind=="arc"&&h.contains("nativeColorReleased")&&!h.at("nativeColorReleased").get<bool>()&&up<old_up-8&&old_up<=scope_end+heuristic.at("minimumSpanMs").get<double>()&&old_up-region.at("startMs").get<double>()<=heuristic.at("maximumSpanMs").get<double>()){
          const auto q=at(follow,up);json clipped=json::array();for(const auto &k:follow.at("path"))if(k.at("timeMs").get<double>()<up)clipped.push_back(k);clipped.push_back({{"timeMs",up},{"point",q}});follow["endMs"]=up;follow["path"]=std::move(clipped);scope_end=std::max(scope_end,old_up);following_tail=true;
        }
      }
      Recipe r;r.family="eco-task-replan";r.id=tail->at("id");r.first=index;r.targets={index};r.urgency=severity;
      r.time=region.at("startMs");r.end_time=scope_end;r.eco=std::move(candidate);
      r.edits.push_back({r.id,"credited-idle-tail-release",r.time,r.end_time,json::array()});
      if(recovered)r.edits.push_back({next->at("id"),"unobserved-down-recovery",r.time,r.end_time,json::array()});
      json changed={r.id};if(recovered)changed.push_back(next->at("id"));
      r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"creditedIdleTailRelease",true},{"idleTailEgress",fraction>0},{"postPressRecoveryRetimed",recovered},{"followingTailReleased",following_tail},{"postScoreTailHeadroom",true},{"transferPhaseHeadroom",next->at("startMs").get<double>()-tail->at("endMs").get<double>()<=phase+eps}};
      // Prefer keeping a gray owner until near its original up when that
      // already provides movement room. Retain early release as a fallback.
      const double late=tail->at("endMs").get<double>()-phase-4,gap=next->at("startMs").get<double>()-late;
      if(hit.value("nativeColorReleased",false)&&late>edge+8&&gap>phase&&distance(at(*tail,late),to)*1000/gap<route_peak_speed_trigger()){
        auto late_recipe=r;auto &late_tail=late_recipe.eco["contacts"].at(contact_index(p).at(tail->at("id")));late_tail=*tail;json path=json::array();for(const auto &k:tail->at("path"))if(k.at("timeMs").get<double>()<late)path.push_back(k);path.push_back({{"timeMs",late},{"point",at(*tail,late)}});late_tail["path"]=std::move(path);late_tail["endMs"]=late;late_recipe.last=1;late_recipe.eco_window["lateGrayOwnerRelease"]=true;late_recipe.eco_window["idleTailEgress"]=false;tail_releases.push_back(std::move(late_recipe));
      }
      tail_releases.push_back(std::move(r));
      break;
    }
    // Cache a box solve only when its real contacts, adjacent free-transfer
    // endpoints and credited scoring clocks are unchanged. Unrelated region
    // commits then need neither reconstruction nor a repeated 96-pass fit.
    json context=json::array(),witnesses=json::array();std::set<std::string> members;
    const json *before=nullptr,*after=nullptr;const double lo=region.at("startMs"),hi=region.at("endMs");
    auto local_context=[&](const json &c){
      // A distant edit on the same long controller cannot change this solve.
      // Retain its clocks/identity, the exact clipped physical path, and the
      // first/last credited idle anchors used by the box constructor.
      json path=json::array();double a=std::max(lo,c.at("startMs").get<double>()),b=std::min(hi,c.at("endMs").get<double>());
      if(b>=a){path.push_back({{"timeMs",a},{"point",at(c,a)}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);if(b>a)path.push_back({{"timeMs",b},{"point",at(c,b)}});}
      json idle=json::array();if(auto it=contact_clocks.find(c.at("id"));it!=contact_clocks.end())for(const auto *h:{&it->second.first,&it->second.second})idle.push_back({*h,at(c,h->at("timeMs"))});
      return json{{"id",c.at("id")},{"finger",c.at("finger")},{"startMs",c.at("startMs")},{"endMs",c.at("endMs")},{"pressSource",c.at("pressSource")},{"sources",c.at("sources")},{"path",path},{"endpoints",{c.at("path").front(),c.at("path").back()}},{"idleAnchors",idle}};
    };
    for(const auto &c:p.at("contacts"))if(c.at("finger")==region.at("finger")){
      if(c.at("endMs").get<double>()<lo){if(!before||c.at("endMs")>before->at("endMs"))before=&c;}
      else if(c.at("startMs").get<double>()>hi){if(!after||c.at("startMs")<after->at("startMs"))after=&c;}
      else{context.push_back(local_context(c));members.insert(c.at("id"));}
    }
    if(before)context.push_back(local_context(*before));if(after)context.push_back(local_context(*after));
    // Only first/last credits near this window can change opposite-color
    // separation decisions. Preserve the outside classification explicitly.
    json clock_context=json::array();const double pad=4*phase+16;
    std::map<int,std::pair<double,double>> present_ranges;
    const double begin=lo-phase-5,end=hi+phase+5;
    for(auto oi:s.arc_objects){const auto &o=s.objects[oi];auto credit=source_clocks.find(o.id);if(credit==source_clocks.end())continue;
      auto found=present_ranges.find(o.group);
      if(found==present_ranges.end()){
        double low=s.primitive(o.group,begin),high=s.primitive(o.group,end);if(low>high)std::swap(low,high);
        auto timing=s.timings.find(o.group);if(timing==s.timings.end())timing=s.timings.find(0);
        if(timing!=s.timings.end())for(const auto &k:timing->second)if(k.time>begin&&k.time<end){double value=s.primitive(o.group,k.time);low=std::min(low,value);high=std::max(high,value);}
        found=present_ranges.emplace(o.group,std::make_pair(low,high)).first;
      }
      auto [low,high]=found->second;double guard=eps*std::max({1.,std::abs(low),std::abs(high),std::abs(o.scroll_min),std::abs(o.scroll_max)});
      if(!std::isfinite(low)||!std::isfinite(high)||(o.scroll_max+guard>=low&&o.scroll_min-guard<=high)){
        const auto &range=credit->second;clock_context.push_back({o.id,std::clamp(range.first,lo-pad,hi+pad),std::clamp(range.second,lo-pad,hi+pad)});
      }
    }
    for(const auto &h:report.at("judgmentHits"))if(members.count(h.at("contact"))&&h.at("timeMs").get<double>()>=lo&&h.at("timeMs").get<double>()<=hi)witnesses.push_back(h);
    const auto &route=routes.at(region.at("finger"));
    // Terminal singleton Arcs may first receive credit at a crossing while
    // their continuations diverge. Keep the two colors in the same replay
    // transaction and give each its own stationary approach to the tail.
    if(!fallback&&!tightened&&!exclusive_phase&&region.contains("seedWindowMs")&&
       region.at("seedWindowMs")[1]>=route.at("path").back().at("timeMs")){
      const auto last_knot=route.at("path").back().at("timeMs").get<double>();
      std::vector<const json*> terminal;
      for(const auto &c:p.at("contacts")){
        if(!base(c)||!c.at("pressSource").is_null()||c.at("sources").size()!=1||
           actual_by_contact[c.at("id")].size()!=1||std::abs(c.at("endMs").get<double>()-last_knot)>eps)continue;
        const auto &hit=*actual_by_contact.at(c.at("id")).front();const auto &o=*objects.at(hit.at("source"));
        const double down=c.at("startMs"),up=c.at("endMs");
        if(o.kind!="arc"||o.ticks.size()!=1||o.end<=o.time||o.id!=c.at("sources")[0]||
           std::abs(o.end-up)>eps||down<=o.time||std::abs(hit.at("timeMs").get<double>()-down)>eps||
           down<region.at("seedWindowMs")[0].get<double>()||up>region.at("seedWindowMs")[1].get<double>())continue;
        if(routes.at(c.at("finger")).at("path").back().at("timeMs")!=up)continue;
        terminal.push_back(&c);
      }
      if(terminal.size()==2&&terminal[0]->at("finger")!=terminal[1]->at("finger")){
        auto candidate=bare(p);json changed=json::array();
        for(auto c:terminal){
          const auto &o=*objects.at(c->at("sources")[0]);const double up=c->at("endMs");
          const double down=up-phase-4;bool room=false;
          for(auto w:s.windows(s.ticks[o.ticks.front()]))room|=down-phase>=w[0]&&up<=w[1]+eps;
          if(!room||down<=c->at("startMs").get<double>())continue;
          auto a=s.target(o,down),b=s.target(o,up);
          Point q{(a[0]+b[0])/2,(a[1]+b[1])/2};
          auto &tail=candidate["contacts"].at(indices.at(c->at("id")));
          tail["startMs"]=down;tail["path"]={{{"timeMs",down},{"point",q}},{{"timeMs",up},{"point",q}}};
          changed.push_back(c->at("id"));
        }
        if(changed.size()==2){
          Recipe r;r.family="eco-task-replan";r.id=changed[0];r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);
          for(const auto &id:changed)r.edits.push_back({id,"paired-singleton-tail-entry",lo,hi,json::array()});
          r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"pairedSingletonTailEntry",true}};
          terminal_extensions.push_back(std::move(r));
        }
      }
    }
    // A short Arc-only touch may already score at its real down, then race
    // toward its authored tail. Retain the scoring pose and complete path,
    // using the reconstructed real up shoulder to finish that recovery.
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id"))||!c.at("pressSource").is_null()||actual_by_contact[c.at("id")].size()!=1)continue;
      const auto &hit=*actual_by_contact.at(c.at("id")).front();const auto &o=*objects.at(hit.at("source"));
      const double down=c.at("startMs"),up=c.at("endMs"),clock=hit.at("timeMs"),end=clock+phase+4;
      if(o.kind!="arc"||!arc_hand_allowed_at(o,c.at("finger"),hit.value("nativeColorReleased",false))||std::abs(clock-down)>eps||up-down>=phase||end<=up+eps||down<lo||end>hi)continue;
      bool hot=false,free=true;for(const auto &e:review.at("yellowEvents"))if(!e.value("freeTransferLowerBound",false)&&e.at("finger")==c.at("finger"))for(const auto &id:e.at("contacts"))hot|=id==c.at("id");
      for(const auto &n:p.at("contacts"))if(n.at("id")!=c.at("id")&&n.at("finger")==c.at("finger")&&n.at("startMs").get<double>()>=up-eps&&n.at("startMs").get<double>()<end+8)free=false;
      if(!hot||!free||up<=down)continue;auto candidate=bare(p);auto &extended=candidate["contacts"].at(contact_index(p).at(c.at("id")));
      extended["endMs"]=end;for(auto &k:extended["path"])k["timeMs"]=down+(k.at("timeMs").get<double>()-down)*(end-down)/(up-down);extended.erase("judgmentHits");
      Recipe r;r.family="eco-task-replan";r.id=c.at("id");r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);
      r.edits.push_back({c.at("id"),"single-tick-arc-tail-shoulder",lo,hi,json::array()});
      r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",{c.at("id")}},{"singleTickArcTailShoulder",true},{"terminalArcPhaseExtension",true}};terminal_extensions.push_back(std::move(r));
    }
    // A short interior recovery can be only slightly too fast after an
    // acquisition margin. Borrow the smallest preceding interval within one
    // existing phase, keeping its old end pose/clock and all physical epochs.
    // This direct proposal does not multiply the box-fit portfolio.
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id")))continue;const auto &path=c.at("path");bool offered=false;
      for(std::size_t j=1;j<path.size();++j){const double a=path[j-1].at("timeMs"),b=path[j].at("timeMs"),dt=b-a;
        const auto q=path[j].at("point").get<Point>();const double limit=route_peak_speed_trigger()*(1.-1e-3),speed=distance(path[j-1].at("point"),q)*1000/std::max(eps,dt);
        if(dt<=eps||dt>2*phase+eps||speed<=route_peak_speed_trigger()+eps||speed>1.2*route_peak_speed_trigger()||a<lo||b>hi)continue;
        double left=std::max({lo,c.at("startMs").get<double>(),a-phase}),right=a;if(!c.at("pressSource").is_null())left=std::max(left,c.at("startMs").get<double>()+8);
        auto feasible=[&](double t){return distance(at(c,t),q)*1000<=limit*(b-t);};if(left>=right||!feasible(left))continue;
        for(int pass=0;pass<48;++pass){const double t=(left+right)/2;if(feasible(t))left=t;else right=t;}
        Recipe r;r.family="short-recovery-phase-headroom";r.id=c.at("id");r.first=index;r.targets={index};r.time=left;r.end_time=b;r.urgency=severity;
        r.edits.push_back({c.at("id"),r.family,left,b,json::array({{{"timeMs",left},{"point",at(c,left)}},{{"timeMs",b},{"point",q}}}),true,true});
        const auto candidate=apply_recipe(p,r,contact_index(p));json evidence;
        if(local_physics_contract(route,finger_route(candidate,c.at("finger")),r,scope,evidence)){r.gain=evidence.at("localMotionBefore").get<double>()-evidence.at("localMotionAfter").get<double>();slow_recoveries.push_back(std::move(r));offered=true;}
        if(offered)break;
      }
    }
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &solo:p.at("contacts")){
      if(!members.count(solo.at("id"))||solo.at("pressSource").is_null()||actual_by_contact[solo.at("id")].size()!=1)continue;
      const auto &sky_a=*objects.at(solo.at("pressSource"));if(sky_a.kind!="sky"||actual_by_contact.at(solo.at("id")).front()->at("source")!=sky_a.id)continue;
      const double down=solo.at("startMs"),dwell=solo.at("endMs");if(down<lo||dwell>hi)continue;
      for(const auto &donor:p.at("contacts")){
        if(!base(donor)||donor.at("finger")==solo.at("finger")||donor.at("pressSource").is_null()||std::abs(donor.at("startMs").get<double>()-down)>eps||donor.at("endMs").get<double>()>hi)continue;
        const auto &sky_b=*objects.at(donor.at("pressSource"));if(sky_b.kind!="sky"||std::abs(sky_a.time-sky_b.time)>eps)continue;
        const judgment::Object *body=nullptr;double first=1e30,last=-1e30;bool other=false,sky_hit=false;
        for(auto h:actual_by_contact[donor.at("id")]){if(h->at("source")==sky_b.id){sky_hit=true;continue;}const auto &o=*objects.at(h->at("source"));
          if(o.kind!="arc"||o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1||!arc_hand_color_preferred(o,donor.at("finger"))||(body&&body!=&o)){other=true;break;}
          body=&o;first=std::min(first,h->at("timeMs").get<double>());last=std::max(last,h->at("timeMs").get<double>());
        }
        if(other||!sky_hit||!body||first-phase-4<=dwell||last+phase+4>donor.at("endMs").get<double>())continue;
        const json *prefix=nullptr;for(const auto &c:p.at("contacts"))if(c.at("finger")==solo.at("finger")&&c.at("id")!=solo.at("id")&&c.at("endMs").get<double>()<=down&&(!prefix||c.at("endMs")>prefix->at("endMs")))prefix=&c;
        if(!prefix||!contact_clocks.count(prefix->at("id")))continue;const auto &hit=contact_clocks.at(prefix->at("id")).second;const auto &arc=*objects.at(hit.at("source"));
        if(arc.kind!="arc"||arc.arc.x0!=arc.arc.x1||arc.arc.y0!=arc.arc.y1||!arc_hand_color_preferred(arc,solo.at("finger")))continue;
        const double up=hit.at("timeMs").get<double>()+phase+4;if(up<lo||up>prefix->at("endMs").get<double>()||down-up<=phase)continue;
        const auto before=at(*prefix,up),a=s.target(sky_a,down),b=s.target(sky_b,down),target=s.target(*body,first);
        if(distance(before,b)>=distance(before,a)-eps||distance(target,a)>=distance(target,b)-eps)continue;
        const double core=std::max(0.,1-judgment::definition("execution").at("motionReview").at("touchAreaStability").at("radiusFraction").get<double>()-1e-6);
        Point entry{std::clamp(before[0],b[0]-1.9/8.5*sky_b.width*core,b[0]+1.9/8.5*sky_b.width*core),std::clamp(before[1],b[1]-2.5/8.5*core,b[1]+2.5/8.5*core)};
        if(distance(before,entry)*1000/(down-up)>=route_peak_speed_trigger()||distance(a,target)*1000/(first-phase-4-dwell)>=route_peak_speed_trigger())continue;
        auto candidate=bare(p);const auto ci=contact_index(p);auto &old_prefix=candidate["contacts"].at(ci.at(prefix->at("id")));json clipped=json::array();
        for(const auto &k:prefix->at("path"))if(k.at("timeMs").get<double>()<up)clipped.push_back(k);clipped.push_back({{"timeMs",up},{"point",before}});old_prefix["path"]=std::move(clipped);old_prefix["endMs"]=up;old_prefix.erase("judgmentHits");
        auto &new_body=candidate["contacts"].at(ci.at(solo.at("id")));new_body["finger"]=donor.at("finger");new_body["endMs"]=last+phase+4;new_body["sources"]={sky_a.id,body->id};new_body.erase("judgmentHits");
        new_body["path"]={{{"timeMs",down},{"point",a}},{{"timeMs",dwell},{"point",a}},{{"timeMs",first-phase-4},{"point",target}},{{"timeMs",last+phase+4},{"point",target}}};
        auto &new_sky=candidate["contacts"].at(ci.at(donor.at("id")));new_sky["finger"]=solo.at("finger");new_sky["endMs"]=dwell;new_sky["sources"]={sky_b.id};new_sky["path"]={{{"timeMs",down},{"point",entry}},{{"timeMs",dwell},{"point",entry}}};new_sky.erase("judgmentHits");
        Recipe r;r.family="eco-task-replan";r.id=solo.at("id");r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);json changed={prefix->at("id"),solo.at("id"),donor.at("id")};
        for(const auto &id:changed)r.edits.push_back({id,"paired-sky-arc-role-exchange",lo,hi,json::array()});
        r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"pairedSkyArcRoleExchange",true}};sky_exchanges.push_back(std::move(r));break;
      }
    }
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id")))continue;
      std::set<std::string> seen;std::vector<const judgment::Object*> own;
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")&&seen.insert(h.at("source")).second){const auto &o=*objects.at(h.at("source"));
        if(o.kind=="arc"&&(o.arc.color==0||o.arc.color==1)&&arc_hand_color_preferred(o,c.at("finger"))&&o.arc.x0==o.arc.x1&&o.arc.y0==o.arc.y1)own.push_back(&o);}
      std::sort(own.begin(),own.end(),[](auto a,auto b){return a->time<b->time;});
      for(std::size_t i=1;i<own.size();++i){const auto &a=*own[i-1],&b=*own[i];const auto center=s.target(b,b.time);
        if(b.time<=a.end+eps||b.time-a.end>phase||distance(s.target(a,a.end),center)>eps||c.at("pressSource")==b.id)continue;
        bool hot=false;for(const auto &e:review.at("yellowEvents"))if(e.at("finger")==c.at("finger")&&e.at("startMs").get<double>()<=b.time+phase&&e.at("endMs").get<double>()>=a.end-phase)for(const auto &id:e.at("contacts"))hot|=id==c.at("id");
        if(!hot)continue;const judgment::Object *foreign=nullptr;
        for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.arc.color==a.arc.color||(o.arc.color!=0&&o.arc.color!=1)||o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1)continue;
          if(o.time<=a.end&&o.end>a.end+eps&&o.end<b.time-eps&&distance(s.target(o,o.end),center)<=eps){foreign=&o;break;}}
        if(!foreign)continue;
        double last=-1e30;bool later_source=false;
        for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("source")!=b.id){const auto &o=*objects.at(h.at("source"));later_source|=o.time>=b.time;last=std::max(last,h.at("timeMs").get<double>());}
        const double up=last+phase+4,down=b.time+phase+4,end=c.at("endMs");
        if(later_source||up<lo||up+phase>=a.end||down+phase>=std::min(end,b.end)||end>hi)continue;
        const std::string id="motion-color-gap-"+c.at("id").get<std::string>()+"-"+b.id;const auto ci=contact_index(p);if(ci.count(id))continue;
        auto candidate=bare(p);auto &prefix=candidate["contacts"].at(ci.at(c.at("id")));json path=json::array(),sources=json::array();
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<up)path.push_back(k);path.push_back({{"timeMs",up},{"point",at(c,up)}});
        for(const auto &source:c.at("sources"))if(source!=b.id)sources.push_back(source);
        prefix["endMs"]=up;prefix["path"]=std::move(path);prefix["sources"]=std::move(sources);prefix.erase("judgmentHits");
        candidate["contacts"].push_back({{"id",id},{"finger",c.at("finger")},{"startMs",down},{"endMs",end},{"pressSource",nullptr},{"sources",{b.id}},{"path",{{{"timeMs",down},{"point",center}},{{"timeMs",end},{"point",center}}}}});
        Recipe r;r.family="eco-task-replan";r.id=c.at("id");r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);
        for(const auto &changed:{c.at("id").get<std::string>(),id})r.edits.push_back({changed,"color-gap-release-reentry",lo,hi,json::array()});
        r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",{c.at("id"),id}},{"colorGapReleaseReentry",true},{"foreignSource",foreign->id},{"prefixUpMs",up},{"suffixDownMs",down}};
        gap_reentries.push_back(std::move(r));break;
      }
    }
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id"))||!contact_clocks.count(c.at("id")))continue;
      const auto &hit=contact_clocks.at(c.at("id")).second;const auto &o=*objects.at(hit.at("source"));
      const double edge=hit.at("timeMs").get<double>()+phase+4,old_end=c.at("endMs");
      if(o.kind!="arc"||edge<=old_end+eps||edge>hi||old_end<lo)continue;
      const json *next=nullptr;for(const auto &n:p.at("contacts"))if(n.at("finger")==c.at("finger")&&n.at("id")!=c.at("id")&&n.at("startMs").get<double>()>=old_end-eps&&(!next||n.at("startMs")<next->at("startMs")))next=&n;
      if(!next||edge>next->at("startMs").get<double>()-8||next->at("startMs").get<double>()>hi)continue;
      auto calendar=bare(p);auto &extended=calendar["contacts"].at(contact_index(p).at(c.at("id")));extended["endMs"]=edge;extended["path"].push_back({{"timeMs",edge},{"point",at(c,old_end)}});
      construction.push_back({{"region",index},{"family","terminal-arc-phase-extension"},{"contact",c.at("id")},{"lastActualMs",hit.at("timeMs")},{"oldUpMs",old_end},{"candidateUpMs",edge}});
      const std::string family="safe-box-transit-amplitude-smoothing-eco-safety";const auto mode=ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox|Transit|EcoSafety,false,false};json detail;
      auto fit=window_recipe(s,calendar,report,region,index,family,mode,0,phase,route_peak_speed_trigger(),finger_route(calendar,region.at("finger")),objects,ticks,detail,nullptr,nullptr,false,&credits);
      if(!fit)fit=window_recipe(s,calendar,report,region,index,family,mode,0,phase,route_peak_speed_trigger(),finger_route(calendar,region.at("finger")),objects,ticks,detail,nullptr,nullptr,true,&credits);
      construction.back()["fit"]=std::move(detail);if(!fit)continue;
      auto r=*fit;r.family="eco-task-replan";r.urgency=severity;r.eco=apply_recipe(calendar,*fit,contact_index(calendar));r.edits.clear();json changed=json::array();
      const auto pi=contact_index(p);for(const auto &n:r.eco.at("contacts"))if(n!=p.at("contacts").at(pi.at(n.at("id")))){r.edits.push_back({n.at("id"),"terminal-arc-phase-extension",r.time,r.end_time,json::array()});changed.push_back(n.at("id"));}
      r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"terminalArcPhaseExtension",true}};
      terminal_extensions.push_back(std::move(r));break;
    }
    json extent={route.at("path").front().at("timeMs"),route.at("path").back().at("timeMs")};
    std::vector<Recipe> choices;std::map<std::string,json> seen_clocks;
    for(const auto &spec:exclusive_phase?std::vector<CandidateSpec>{{"safe-box-transit-ta-clock-independent-arc-clock-relaxation-original-exclusive",ConstraintMode{ClockPolicy::Independent,RouteShape::Smooth,SafeBox|Exclusive|Transit|TAClock,false,false}},{"safe-box-transit-ta-clock-interleaved-clock-relaxation-original-exclusive",ConstraintMode{ClockPolicy::Interleaved,RouteShape::Smooth,SafeBox|Exclusive|Transit|TAClock,false,false}},{"safe-box-transit-ta-clock-source-clock-relaxation-original-exclusive",ConstraintMode{ClockPolicy::Source,RouteShape::Smooth,SafeBox|Exclusive|Transit|TAClock,false,false}},{"safe-box-original-exclusive-zigzag-clock-relaxation",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|Exclusive,false,false}},{"safe-box-transit-original-exclusive-zigzag-clock-relaxation",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|Exclusive|Transit,false,false}},{"safe-box-original-exclusive-transition-widening",ConstraintMode{ClockPolicy::Aligned,RouteShape::Widen,SafeBox|Exclusive|Transit,false,false}},{"safe-box-transit-original-exclusive-amplitude-smoothing",ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox|Exclusive|Transit,false,false}}}:fallback?std::vector<CandidateSpec>{{"safe-box-transit-ta-clock-source-clock-relaxation-all-present",ConstraintMode{ClockPolicy::Source,RouteShape::Smooth,SafeBox|AllPresent|Transit|TAClock,false,false}},{"safe-box-transit-ta-clock-source-clock-relaxation",ConstraintMode{ClockPolicy::Source,RouteShape::Smooth,SafeBox|Transit|TAClock,false,false}},{"safe-box-amplitude-smoothing",ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox,false,false}},{"safe-box-transition-widening",ConstraintMode{ClockPolicy::Aligned,RouteShape::Widen,SafeBox|Transit,false,false}},{"zigzag-clock-relaxation",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,0,false,false}},{"safe-box-zigzag-clock-relaxation",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox,false,false}},{"safe-box-zigzag-clock-relaxation-release-window",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|Release,false,false}},{"safe-box-y-escape-zigzag-clock-relaxation-release-window",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|YEscape|Release,false,false}},{"safe-box-y-escape-zigzag-clock-relaxation",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|YEscape,false,false}},{"safe-box-transit-amplitude-smoothing",ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox|Transit,false,false}},{"safe-box-transit-zigzag-clock-relaxation",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|Transit,false,false}},{"safe-box-transit-zigzag-clock-relaxation-release-window",ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|Transit|Release,false,false}},{"safe-box-transit-ta-clock-interleaved-clock-relaxation-original-exclusive",ConstraintMode{ClockPolicy::Interleaved,RouteShape::Smooth,SafeBox|Exclusive|Transit|TAClock,false,false}},{"safe-box-transit-ta-clock-independent-arc-clock-relaxation-original-exclusive",ConstraintMode{ClockPolicy::Independent,RouteShape::Smooth,SafeBox|Exclusive|Transit|TAClock,false,false}}}:std::vector<CandidateSpec>{{"stationary-placement",ConstraintMode{ClockPolicy::Aligned,RouteShape::Stationary,0,false,false}},{"amplitude-smoothing",ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,0,false,false}},{"transition-widening",ConstraintMode{ClockPolicy::Aligned,RouteShape::Widen,Transit,false,false}},{"safe-box-transit-ta-clock-interleaved-clock-relaxation-original-exclusive",ConstraintMode{ClockPolicy::Interleaved,RouteShape::Smooth,SafeBox|Exclusive|Transit|TAClock,false,false}},{"safe-box-transit-ta-clock-independent-arc-clock-relaxation-original-exclusive",ConstraintMode{ClockPolicy::Independent,RouteShape::Smooth,SafeBox|Exclusive|Transit|TAClock,false,false}}})for(int clock:clock_variants(spec.mode)){
      const auto &family=spec.label;const auto &mode=spec.mode;
      if(mode.clock==ClockPolicy::Independent){
        std::size_t arcs=0;bool hold=false,blocked=false,incumbent=false;
        for(const auto &h:witnesses){const auto &o=*objects.at(h.at("source"));arcs+=o.kind=="arc";hold|=o.kind=="hold";}
        for(const auto &[key,d]:seen_clocks){const auto why=d.value("reason",std::string{});blocked|=why=="unreachable-selected-clock-boxes"||why=="source-window-candidate-boxes-conflict";}
        for(const auto &choice:choices)incumbent|=choice.mode.clock!=ClockPolicy::Independent;
        if(arcs<2||hold||(!exclusive_phase&&(incumbent||!blocked)))continue;
      }
      if(mode.clock==ClockPolicy::Interleaved){
        // A failed selected-clock rectangle system is constructive evidence
        // for separate Source phases. Preserve every incumbent valid fit.
        bool arc=false,hold=false,blocked=false,incumbent=false;
        for(const auto &h:witnesses){const auto &o=*objects.at(h.at("source"));arc|=o.kind=="arc";hold|=o.kind=="hold";}
        for(const auto &[key,d]:seen_clocks){const auto why=d.value("reason",std::string{});blocked|=why=="unreachable-selected-clock-boxes"||why=="source-window-candidate-boxes-conflict";}
        for(const auto &choice:choices)incumbent|=choice.mode.clock!=ClockPolicy::Interleaved;
        if(!arc||!hold||(!exclusive_phase&&(incumbent||!blocked)))continue;
      }
      if(mode.clock==ClockPolicy::Zigzag){
        std::set<std::string> acute_contacts;
        for(const auto &e:review.at("yellowEvents"))if(e.at("finger")==region.at("finger")&&e.value("kind",std::string{})=="acute-reversal"&&e.at("startMs").get<double>()<=hi&&e.at("endMs").get<double>()>=lo)for(const auto &id:e.at("contacts"))acute_contacts.insert(id);
        std::map<std::string,std::map<double,bool>> moving_ticks;
        for(const auto &h:witnesses){const auto &o=*objects.at(h.at("source"));bool moving=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1);
          auto [it,fresh]=moving_ticks[h.at("contact")].try_emplace(h.at("timeMs").get<double>(),moving);if(!fresh)it->second&=moving;}
        bool chain=false;for(const auto &id:acute_contacts){int consecutive=0;for(const auto &[t,moving]:moving_ticks[id]){consecutive=moving?consecutive+1:0;chain|=consecutive>=4;}}
        if(!chain)continue;
      }
      construction.push_back({{"region",index},{"finger",region.at("finger")},{"family",family},{"clockVariant",clock},{"tightenedFallback",tightened}});repair_checkpoint();
      json key={index,region,family,clock,extent,context,witnesses,clock_context,tightened};std::optional<Recipe> r;
      if(auto cached=memo.find(key);cached!=memo.end()){
        r=cached->second.recipe;construction.back()=cached->second.detail;construction.back()["cachedBoxSolve"]=true;construction.back()["seconds"]=0.;
        if(mode.shape!=RouteShape::Stationary&&construction.back().contains("nodeClocks")){
          const auto &system=cached->second.system_key;
          if(auto prior=seen_clocks.find(system);prior!=seen_clocks.end()){
            r.reset();construction.back()["duplicateSelectedClocks"]=true;construction.back()["status"]="rejected";
            const bool unreachable=prior->second.value("reason",std::string())=="unreachable-selected-clock-boxes";
            construction.back()["reason"]=unreachable?"unreachable-selected-clock-boxes":"duplicate-selected-clocks";
            if(unreachable)for(const char *name:{"minimumRequiredPeakSpeed","peakSpeedLimit","peakBoundWitness","infeasibilityScope"})construction.back()[name]=prior->second.at(name);
          }else seen_clocks.emplace(system,construction.back());
        }
      }
      else{
        std::string system_key;r=window_recipe(s,p,report,region,index,family,mode,clock,phase,review.at("peakSpeedThreshold"),route,objects,ticks,construction.back(),&seen_clocks,&system_key,tightened,&credits);
        if(mode.shape!=RouteShape::Stationary&&construction.back().contains("nodeClocks"))seen_clocks.emplace(system_key,construction.back());
        // Duplicate-clock pruning depends on the local sibling order. Keep
        // that cheap decision local instead of caching it as infeasibility.
        if(!construction.back().value("duplicateSelectedClocks",false))memo.emplace(std::move(key),CachedRecipe{r,construction.back(),system_key});
      }
      if(!r)continue;
      if(mode.has(Release)){
        auto candidate=apply_recipe(p,*r,contact_index(p));json changed=json::array();
        for(auto &c:candidate["contacts"])for(const auto &e:r->edits)if(c.at("id")==e.id&&c.at("startMs").get<double>()<r->end_time&&c.at("endMs").get<double>()<r->end_time){
          c["endMs"]=r->end_time;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<=r->end_time)path.push_back(k);c["path"]=std::move(path);changed.push_back(c.at("id"));
        }
        if(changed.empty())continue;
        r->eco=std::move(candidate);r->family="eco-task-replan";r->end_time=region.at("endMs");
        r->eco_window={{"startMs",r->time},{"endMs",r->end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed}};
      }
      r->urgency=severity;r->last=std::size_t(clock+1);choices.push_back(std::move(*r));
    }
    // Independent clocks are complete local fits. Keep their finite direct
    // patterns, but do not multiply them through the incumbent composition
    // and opposite-hand pairing portfolio before its tightened fallback.
    for(auto it=choices.begin();it!=choices.end();)if(it->mode.clock==ClockPolicy::Independent){
      independent_choices.push_back(std::move(*it));it=choices.erase(it);
    }else ++it;
    if(!choices.empty())alternatives.push_back(std::move(choices));
  }
  std::sort(alternatives.begin(),alternatives.end(),[](const auto &a,const auto &b){return std::tuple{-a.front().urgency,-a.front().gain,a.front().first}<std::tuple{-b.front().urgency,-b.front().gain,b.front().first};});
  std::vector<Recipe> out=std::move(gap_reentries);
  out.insert(out.end(),std::make_move_iterator(sky_exchanges.begin()),std::make_move_iterator(sky_exchanges.end()));
  out.insert(out.end(),std::make_move_iterator(tail_releases.begin()),std::make_move_iterator(tail_releases.end()));
  out.insert(out.end(),std::make_move_iterator(terminal_extensions.begin()),std::make_move_iterator(terminal_extensions.end()));
  out.insert(out.end(),std::make_move_iterator(slow_recoveries.begin()),std::make_move_iterator(slow_recoveries.end()));
  if(clock_fits.size()>1){
    auto joined=clock_fits.front();
    for(auto it=std::next(clock_fits.begin());it!=clock_fits.end();++it){
      const auto &edit=it->edits.front();
      if(std::any_of(joined.edits.begin(),joined.edits.end(),[&](const auto &e){return e.id==edit.id&&e.a<=edit.b&&edit.a<=e.b;}))continue;
      joined.edits.push_back(edit);joined.targets.push_back(it->first);
      joined.time=std::min(joined.time,it->time);joined.end_time=std::max(joined.end_time,it->end_time);
    }
    if(joined.targets.size()>1)out.push_back(std::move(joined));
  }
  out.insert(out.end(),std::make_move_iterator(clock_fits.begin()),std::make_move_iterator(clock_fits.end()));
  // A physically clearing static candidate may still fail actual red replay.
  // Keep smoothing and both Source clock alternatives in the same bounded
  // search, rather than letting the first geometric proposal suppress them.
  // Adjacent tight transfers share one bounded physical transaction. Fit
  // only the real seed episodes, so overlapping context cannot create
  // conflicting edits or spend separate ECO rounds on the same corridor.
  std::vector<std::size_t> tight_seeds;std::map<std::size_t,std::pair<double,double>> seed_spans;
  for(std::size_t i=0;i<scope.size();++i){const auto &w=scope[i];if(!w.contains("seedWindowMs"))continue;
    std::vector<const json*> members;for(const auto &c:p.at("contacts"))if(base(c)&&c.at("finger")==w.at("finger")&&c.at("endMs").get<double>()>=w.at("seedWindowMs")[0].get<double>()&&c.at("startMs").get<double>()<=w.at("seedWindowMs")[1].get<double>())members.push_back(&c);
    std::sort(members.begin(),members.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
    bool tight=false;for(std::size_t j=1;j<members.size();++j){double gap=members[j]->at("startMs").get<double>()-members[j-1]->at("endMs").get<double>();tight|=gap>0&&gap<=phase+eps;}
    if(tight){tight_seeds.push_back(i);seed_spans[i]={members.front()->at("startMs").get<double>(),members.back()->at("endMs").get<double>()};}
  }
  std::sort(tight_seeds.begin(),tight_seeds.end(),[&](auto i,auto j){return std::tie(scope[i].at("finger"),scope[i].at("startMs"))<std::tie(scope[j].at("finger"),scope[j].at("startMs"));});
  const double maximum_span=judgment::definition("execution").at("search").at("trajectoryRelaxation").at("windowHeuristic").value("maximumSpanMs",2000.);
  for(std::size_t begin=0;begin<tight_seeds.size();){std::size_t end=begin+1;const auto first=tight_seeds[begin];double lo=seed_spans.at(first).first,hi=seed_spans.at(first).second,closure_hi=scope[first].at("endMs");
    while(end<tight_seeds.size()&&end-begin<4){const auto &next=scope[tight_seeds[end]];double next_hi=std::max(hi,seed_spans.at(tight_seeds[end]).second);
      if(next.at("finger")!=scope[first].at("finger")||next.at("startMs").get<double>()>closure_hi||next_hi-lo>maximum_span)break;hi=next_hi;closure_hi=std::max(closure_hi,next.at("endMs").get<double>());++end;
    }
    if(end-begin>=2)for(int clock:{-1,0,1}){Recipe joined;joined.family="seed-window-composition";joined.first=first+1;joined.time=lo;joined.end_time=hi;joined.last=clock+1;std::set<std::string> ids;bool valid=true;
      for(std::size_t j=begin;j<end;++j){auto target=tight_seeds[j];const std::string family="safe-box-transit-ta-clock-source-clock-relaxation-original-exclusive-seed-contacts";const auto mode=ConstraintMode{ClockPolicy::Source,RouteShape::Smooth,SafeBox|Exclusive|SeedContacts|Transit|TAClock,false,false};
        construction.push_back({{"region",target+1},{"family",family},{"clockVariant",clock},{"connectedSeedComposition",true}});
        auto fit=window_recipe(s,p,report,scope[target],target+1,family,mode,clock,phase,review.at("peakSpeedThreshold"),routes.at(scope[target].at("finger")),objects,ticks,construction.back(),nullptr,nullptr,false,&credits);
        if(!fit){valid=false;break;}for(const auto &e:fit->edits)if(!ids.insert(e.id).second)valid=false;if(!valid)break;
        joined.edits.insert(joined.edits.end(),fit->edits.begin(),fit->edits.end());joined.targets.push_back(target+1);joined.gain+=fit->gain;
      }
      if(valid&&!joined.edits.empty()){joined.id=joined.edits.front().id;out.push_back(std::move(joined));}
    }
    begin=end;
  }
  auto compose=[&](std::size_t lo,std::size_t hi,std::size_t variant){
    if(hi-lo<2)return;for(auto i=lo;i<hi;++i)if(!alternatives[i][std::min(variant,alternatives[i].size()-1)].eco.is_null())return;Recipe r;r.mode.composition=true;r.mode.tightened=tightened;r.mode.flags=(fallback||tightened)?SafeBox:0;r.family=tightened?"tightened-safe-box-composition":fallback?"safe-box-composition":"composition";r.last=variant;r.id=alternatives[lo].front().id;r.first=alternatives[lo].front().first;r.urgency=alternatives[lo].front().urgency;r.time=alternatives[lo].front().time;r.end_time=alternatives[lo].front().end_time;
    for(auto i=lo;i<hi;++i){const auto &choices=alternatives[i];if(!fallback&&composition_excluded_targets.count(choices.front().first))continue;const auto &one=choices[std::min(variant,choices.size()-1)];bool overlap=false;for(const auto &e:one.edits)for(const auto &prior:r.edits)overlap|=e.id==prior.id&&e.a<prior.b-eps&&e.b>prior.a+eps;if(overlap)continue;
      r.edits.insert(r.edits.end(),one.edits.begin(),one.edits.end());r.targets.insert(r.targets.end(),one.targets.begin(),one.targets.end());r.gain+=one.gain;r.time=std::min(r.time,one.time);r.end_time=std::max(r.end_time,one.end_time);}
    if(r.targets.size()>1)out.push_back(std::move(r));
  };
  std::size_t variants=0;for(const auto &choices:alternatives)variants=std::max(variants,choices.size());
  // Independent release-window fits of both hands form one proof. Replaying
  // just one side can move the other side's first acquisition/TA witness.
  for(std::size_t variant=0;variant<variants;++variant){
    Recipe combined;combined.family="eco-task-replan";combined.eco=bare(p);
    std::set<std::string> changed;bool initialized=false,conflict=false;
    const auto original_index=contact_index(p);
    for(const auto &choices:alternatives){const auto &one=choices[std::min(variant,choices.size()-1)];
      if(one.eco.is_null()||one.eco.at("contacts").size()!=p.at("contacts").size())continue;
      if(initialized&&(one.time>combined.end_time||one.end_time<combined.time))continue;
      if(!initialized){combined.first=one.first;combined.id=one.id;combined.time=one.time;combined.end_time=one.end_time;combined.last=one.last;initialized=true;}
      else{combined.time=std::min(combined.time,one.time);combined.end_time=std::max(combined.end_time,one.end_time);}
      for(const auto &c:one.eco.at("contacts")){auto it=original_index.find(c.at("id"));
        if(it==original_index.end()){conflict=true;break;}if(c==p.at("contacts").at(it->second))continue;
        if(!changed.insert(c.at("id")).second){conflict=true;break;}
        combined.eco["contacts"].at(it->second)=c;
      }
      if(conflict)break;
      combined.edits.insert(combined.edits.end(),one.edits.begin(),one.edits.end());
      combined.targets.insert(combined.targets.end(),one.targets.begin(),one.targets.end());combined.gain+=one.gain;
    }
    if(!conflict&&combined.targets.size()>1){
      combined.eco_window={{"startMs",combined.time},{"endMs",combined.end_time},{"finger",scope.at(combined.first-1).at("finger")},{"region",scope.at(combined.first-1)},{"contacts",changed}};
      out.push_back(std::move(combined));
    }
  }
  for(std::size_t variant=0;variant<variants;++variant)compose(0,alternatives.size(),variant);
  // Overlapping hands need independent scoring clocks. Matching sibling
  // indices alone misses an early fit on one hand paired with a late fit on
  // the other, even though neither single-hand replay can retain acquisition.
  if(fallback&&scope.size()<=8)for(std::size_t i=0;i<alternatives.size();++i)for(std::size_t j=i+1;j<alternatives.size();++j){
    const auto &left=alternatives[i],&right=alternatives[j];
    if(scope.at(left.front().first-1).at("finger")==scope.at(right.front().first-1).at("finger")||left.front().time>right.front().end_time||right.front().time>left.front().end_time)continue;
    for(std::size_t x=0;x<std::min<std::size_t>(4,left.size());++x)for(std::size_t y=0;y<std::min<std::size_t>(4,right.size());++y){
      if(x==y||!left[x].eco.is_null()||!right[y].eco.is_null())continue;
      auto paired=left[x];paired.family="safe-box-paired-source-clocks";paired.last=100+4*x+y;
      paired.time=std::min(paired.time,right[y].time);paired.end_time=std::max(paired.end_time,right[y].end_time);
      paired.edits.insert(paired.edits.end(),right[y].edits.begin(),right[y].edits.end());
      paired.targets.insert(paired.targets.end(),right[y].targets.begin(),right[y].targets.end());paired.gain+=right[y].gain;
      out.push_back(std::move(paired));
    }
  }
  for(const auto &choices:alternatives)out.push_back(choices.front());
  if(alternatives.size()>3){compose(0,alternatives.size()/2,0);compose(alternatives.size()/2,alternatives.size(),0);}
  for(const auto &choices:alternatives)out.insert(out.end(),std::next(choices.begin()),choices.end());
  // Single-pattern blends remain useful when a full fit crosses a real
  // acquisition corridor. They receive the same existing blend fractions,
  // without generating cross-pattern or cross-contact combinations.
  out.insert(out.end(),std::make_move_iterator(independent_choices.begin()),std::make_move_iterator(independent_choices.end()));
  // A minimum-energy fit can cross an opposite-color acquisition corridor.
  // Retain the original bends as well as fitted knots when approaching that
  // fit, so intermediate proposals preserve the real physical calendar.
  // These are proposals only: local yellow clearance and every replay/probe
  // still have to pass independently.
  if(fallback&&!tightened&&scope.size()<=8){
    const auto originals=out;
    const auto ci=contact_index(p);
    for(double fraction:{.875,.75,.5,.9375})for(const auto &recipe:originals){
      repair_checkpoint();if(!recipe.eco.is_null())continue;
      auto blended=recipe;blended.family+="-reference-blend";
      blended.last+=std::size_t(fraction*16)*100;
      for(auto &edit:blended.edits){
        const auto &old=p.at("contacts").at(ci.at(edit.id));
        json fitted={{"path",edit.path}};std::set<double> clocks;
        for(const auto &k:edit.path)clocks.insert(k.at("timeMs").get<double>());
        for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()>edit.a&&k.at("timeMs").get<double>()<edit.b)clocks.insert(k.at("timeMs").get<double>());
        edit.path=json::array();
        for(double t:clocks){auto x=at(old,t),y=at(fitted,t);Point q;
          for(int d=0;d<2;++d)q[d]=x[d]+fraction*(y[d]-x[d]);
          edit.path.push_back({{"timeMs",t},{"point",q}});
        }
      }
      out.push_back(std::move(blended));
    }
  }
  // Keep short-controller placement proposals out of the composition,
  // pairing and reference-blend portfolios, after all incumbent fits.
  if(exclusive_phase)for(std::size_t i=0;i<scope.size();++i){
    const auto &region=scope[i];if(!region.contains("seedWindowMs"))continue;
    const std::string finger=region.at("finger");if(finger!="L.index"&&finger!="R.index")continue;
    // A short controller entirely inside the seed may have inherited a
    // needless entry jump. The preceding real endpoint is a finite physical
    // placement proposal; moving Arc clocks remain actual replay witnesses.
    for(const auto &c:p.at("contacts")){
      if(c.at("finger")!=finger||!c.at("pressSource").is_null()||c.at("startMs").get<double>()<region.at("seedWindowMs")[0].get<double>()||c.at("endMs").get<double>()>region.at("seedWindowMs")[1].get<double>())continue;
      bool only_arcs=true;std::set<std::string> sources;
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")){
        const auto &o=*objects.at(h.at("source"));only_arcs&=o.kind=="arc"&&arc_hand_candidate_allowed(s,o,finger,h.at("timeMs"));sources.insert(o.id);
      }
      if(!only_arcs||sources.size()<2)continue;
      const json *previous=nullptr;
      for(const auto &other:p.at("contacts"))if(other.at("finger")==finger&&other.at("endMs")<=c.at("startMs")&&(!previous||other.at("endMs")>previous->at("endMs")))previous=&other;
      if(!previous)continue;
      const Point point=at(*previous,previous->at("endMs"));const double a=c.at("startMs"),b=c.at("endMs");
      Recipe stationary;stationary.family="seed-stationary-entry";stationary.first=i+1;stationary.targets={i+1};stationary.id=c.at("id");stationary.time=a;stationary.end_time=b;
      stationary.edits.push_back({c.at("id"),stationary.family,a,b,json::array({{{"timeMs",a},{"point",point}},{{"timeMs",b},{"point",point}}})});
      auto next=apply_recipe(p,stationary,contact_index(p));json evidence;
      if(local_physics_contract(routes.at(finger),finger_route(next,finger),stationary,scope,evidence)){
        stationary.gain=evidence.at("localMotionBefore").get<double>()-evidence.at("localMotionAfter").get<double>();out.push_back(std::move(stationary));
      }
    }
    // Keep healthy acquisition approaches in a long closure intact. One
    // endpoint chord over the actual seed can remove a local detour without
    // replacing the rest of that controller's admitted route.
    for(bool advance_acquisition:{false,true}){
    bool advanced=false;
    Recipe chord;chord.family=advance_acquisition?"seed-acquisition-chord":"seed-chord-smoothing";chord.first=i+1;chord.targets={i+1};chord.time=region.at("seedWindowMs")[0];chord.end_time=region.at("seedWindowMs")[1];
    for(const auto &c:p.at("contacts")){
      if(c.at("finger")!=finger)continue;bool affected=false;
      for(const auto &event:review.at("yellowEvents"))if(event.at("finger")==finger&&event.at("startMs").get<double>()<=chord.end_time&&event.at("endMs").get<double>()>=chord.time)
        for(const auto &id:event.at("contacts"))affected|=id==c.at("id");
      if(!affected)continue;
      const double a=std::max(chord.time,c.at("startMs").get<double>()),b=std::min(chord.end_time,c.at("endMs").get<double>());if(b<=a)continue;
      if(chord.edits.empty())chord.id=c.at("id");
      json path=json::array({{{"timeMs",a},{"point",at(c,a)}}});
      if(advance_acquisition)for(const auto &event:report.at("timelineAudit").at("dye")){
        if(event.value("kind",std::string{})!="acquire"||event.at("contact")!=c.at("id"))continue;
        const double t=event.at("timeMs");auto oi=objects.find(event.at("source"));
        if(t-phase<=a||t>=b||oi==objects.end()||oi->second->kind!="arc"||!arc_hand_allowed(*oi->second,finger))continue;
        // Reach the already admitted acquisition pose one existing phase
        // earlier, retaining the real endpoints and all input clocks.
        path.push_back({{"timeMs",t-phase},{"point",at(c,t)}});advanced=true;break;
      }
      path.push_back({{"timeMs",b},{"point",at(c,b)}});
      chord.edits.push_back({c.at("id"),chord.family,a,b,std::move(path),true,true});
    }
    if(!chord.edits.empty()&&(!advance_acquisition||advanced)){
      auto next=apply_recipe(p,chord,contact_index(p));json evidence;
      if(local_physics_contract(routes.at(finger),finger_route(next,finger),chord,scope,evidence)){
        chord.gain=evidence.at("localMotionBefore").get<double>()-evidence.at("localMotionAfter").get<double>();out.push_back(std::move(chord));
      }
    }
    }
  }
  return out;
}
}
