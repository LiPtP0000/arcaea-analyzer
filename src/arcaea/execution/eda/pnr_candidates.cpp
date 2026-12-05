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

}
