#include "arcaea/execution/eda/red_clear_checkpoint.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <unistd.h>

namespace arcaea::schedule::eda {

bool dual_red_clear(const json &proof){
  if(!proof.value("complete",false)||!proof.contains("scenarios")||proof.at("scenarios").size()!=2)return false;
  const auto &views=proof.at("scenarios");
  return views[0].value("view","")=="original"&&views[1].value("view","")=="mirror"&&
    std::all_of(views.begin(),views.end(),[](const auto &view){
      return view.value("complete",false)&&view.value("nominal",false)&&view.value("redLineClear",false);
    });
}

YellowRouteRank yellow_route_rank(const json &proof){
  std::size_t max_regions=0,total_regions=0,events=0;
  double excess=0.;
  for(const auto &view:proof.at("scenarios")){
    const auto &motion=view.at("motion");
    const auto regions=motion.at("yellowRegionCount").get<std::size_t>();
    max_regions=std::max(max_regions,regions);
    total_regions+=regions;
    events+=motion.at("yellowEvents").size();
    for(const auto &event:motion.at("yellowEvents"))excess+=std::max(0.,event.at("ratio").get<double>()-1.);
  }
  return {max_regions,total_regions,events,excess};
}

RedClearCheckpoint::RedClearCheckpoint(std::string path):path_(std::move(path)){}

bool RedClearCheckpoint::observe(const json &layout,const json &proof){
  if(!dual_red_clear(proof))return false;
  const auto rank=yellow_route_rank(proof);
  if(best_&&rank>=rank_)return false;
  best_=json::object();
  for(const char *key:{"format","timeOriginMs","contacts","supplement","techniqueInvocations"})
    if(layout.contains(key))(*best_)[key]=layout.at(key);
  (*best_)["signoff"]=proof;
  rank_=rank;
  ++updates_;
  if(path_.empty())return true;

  // Persist each strictly better route using an atomic replacement. The
  // previous checkpoint remains available if the worker is interrupted.
  const auto temporary=path_+".tmp."+std::to_string(getpid());
  json disk=*best_;
  disk["redClearCheckpoint"]=progress();
  disk["redClearCheckpoint"]["saved"]=true;
  auto views=std::move(disk["signoff"]["scenarios"]);
  disk.erase("signoff");
  for(auto &view:views){
    view.erase("native");
    view.erase("scope");
    view.erase("responsibility");
    auto &motion=view["motion"];
    motion.erase("examples");
    motion.erase("windowMeasurements");
  }
  disk["redClearCheckpoint"]["views"]=std::move(views);
  bool written=false;
  {
    std::ofstream output(temporary,std::ios::binary|std::ios::trunc);
    if(output){
      output<<disk;
      output.close();
      written=bool(output);
    }
  }
  saved_=written&&std::rename(temporary.c_str(),path_.c_str())==0;
  if(!saved_)std::remove(temporary.c_str());
  return true;
}

void RedClearCheckpoint::restore(json &layout) const{
  const auto &best=best_.value();
  for(const char *field:{"timeOriginMs","supplement","techniqueInvocations"})
    if(!best.contains(field))layout.erase(field);
  for(const auto &[field,value]:best.items())layout[field]=value;
  const auto &proof=best.at("signoff");
  const auto &original=proof.at("scenarios").front();
  layout["report"]=original.at("native");
  layout["fingerPolicy"]=original.at("scope");
  layout["softwareAccepted"]=proof.at("passed");
}

json RedClearCheckpoint::progress() const{
  return {{"updates",updates_},{"saved",saved_},{"maximumYellowRegions",std::get<0>(rank_)},
    {"totalYellowRegions",std::get<1>(rank_)},{"yellowEventCount",std::get<2>(rank_)}};
}
}
