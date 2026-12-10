#include "arcaea/execution/hand_posture.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/route_edits.hpp"

#include <algorithm>
#include <map>
#include <set>

namespace arcaea::schedule {
namespace {
using judgment::Interval;
using judgment::Object;
using judgment::Source;

double floor_sky_height(){
  const auto &geometry=judgment::definition("judgment").at("geometry");
  return (geometry.at("affYOffset").get<double>()+geometry.at("affYScale").get<double>())/
    geometry.at("analyzerUnitScale").get<double>();
}

using ArcDuties=std::map<std::string_view,std::set<const Object*>>;
ArcDuties played_arcs(const Source &source,const json &native){
  std::map<std::string_view,const Object*> arcs;
  for(auto i:source.arc_objects){
    const auto &arc=source.objects[i];
    if(!arc.auxiliary&&!arc.ticks.empty())arcs.emplace(arc.id,&arc);
  }
  ArcDuties duties;
  for(const auto &hit:native.at("judgmentHits")){
    auto arc=arcs.find(hit.at("source").get_ref<const std::string &>());
    if(arc!=arcs.end())duties[hit.at("contact").get_ref<const std::string &>()].insert(arc->second);
  }
  return duties;
}

std::vector<Interval> weave_spans(const Source &source,const ArcDuties &duties,
    const json &thumb,const json &index,double lo,double hi){
  const auto a=duties.find(thumb.at("id").get_ref<const std::string &>());
  const auto b=duties.find(index.at("id").get_ref<const std::string &>());
  if(a==duties.end()||b==duties.end())return {};
  std::vector<Interval> spans;
  for(const auto *u:a->second)for(const auto *v:b->second){
    if(u==v)continue;
    const double begin=std::max(u->time,v->time),end=std::min(u->end,v->end);
    if(std::max(begin,lo)>=std::min(end,hi))continue;
    const auto p=source.target(*u,begin),q=source.target(*u,end);
    const auto r=source.target(*v,begin),s=source.target(*v,end);
    const double first=p[1]-r[1],last=q[1]-s[1];
    constexpr double roundoff=1e-12;
    if(p!=q&&r!=s&&((first<-roundoff&&last>roundoff)||(last<-roundoff&&first>roundoff)))
      spans.push_back({std::max(begin,lo),std::min(end,hi)});
  }
  return spans;
}

void inspect_pair(const Source &source,const ArcDuties &duties,const json &thumb,const json &index,
    double lo,double hi,json &events){
  const auto &profile=judgment::definition("execution").at("profile");
  const double ordinary=profile.at("maximumVerticalInversionFloorSkyFraction");
  const double weave=profile.at("maximumThumbArcVerticalInversionFloorSkyFraction");
  static const double sky=floor_sky_height();
  const auto spans=weave_spans(source,duties,thumb,index,lo,hi);
  std::set<double> clocks{lo,hi};
  for(const auto *contact:{&thumb,&index})for(const auto &k:contact->at("path")){
    const double t=k.at("timeMs");
    if(lo<t&&t<hi)clocks.insert(t);
  }
  for(const auto &span:spans)for(double t:span)clocks.insert(t);
  const auto inversion=[&](double t){
    return (route_edits::path_at(thumb,t)[1]-route_edits::path_at(index,t)[1])/sky;
  };
  double begin=lo,first=inversion(lo);
  json run;
  for(auto it=std::next(clocks.begin());it!=clocks.end();++it){
    const double end=*it,last=inversion(end),mid=begin+(end-begin)/2.;
    const bool crossing=std::any_of(spans.begin(),spans.end(),
      [&](auto span){return span[0]<=mid&&mid<span[1];});
    const double limit=crossing?weave:ordinary;
    if(std::max(first,last)>limit+1e-12){
      double start=begin,stop=end;
      if(first<limit)start=begin+(end-begin)*(limit-first)/(last-first);
      if(last<limit)stop=begin+(end-begin)*(limit-first)/(last-first);
      const double value=std::max(first,last),ratio=value/limit;
      if(run.is_null()||start>run.at("endMs").get<double>()+1e-9||run.at("threshold")!=limit){
        if(!run.is_null())events.push_back(std::move(run));
        run={{"kind","thumb-above-index"},{"category","hand-posture"},{"finger",thumb.at("finger")},
          {"contacts",{thumb.at("id"),index.at("id")}},{"startMs",start},{"endMs",stop},
          {"value",value},{"threshold",limit},{"ratio",ratio},{"witnessStartMs",first>=last?begin:end}};
      }else{
        run["endMs"]=stop;
        if(ratio>run.at("ratio").get<double>()){
          run["value"]=value;run["ratio"]=ratio;run["witnessStartMs"]=first>=last?begin:end;
        }
      }
    }
    begin=end;first=last;
  }
  if(!run.is_null())events.push_back(std::move(run));
}
}

json thumb_index_yellows(const Source &source,const json &plan,const json &native){
  json events=json::array();
  if(!plan.contains("contacts")||!native.contains("judgmentHits"))return events;
  const auto duties=played_arcs(source,native);
  std::vector<const json*> digits;
  for(const auto &contact:plan.at("contacts")){
    const auto finger=contact.value("finger","");
    if((finger=="L.thumb"||finger=="R.thumb"||finger=="L.index"||finger=="R.index")&&
       contact.contains("path")&&!contact.at("path").empty())digits.push_back(&contact);
  }
  std::stable_sort(digits.begin(),digits.end(),
    [](auto a,auto b){return a->at("startMs")<b->at("startMs");});
  for(std::size_t i=0;i<digits.size();++i){
    const auto &a=*digits[i];
    const auto &f=a.at("finger").get_ref<const std::string &>();
    for(std::size_t j=i+1;j<digits.size();++j){
      const auto &b=*digits[j];
      const double lo=b.at("startMs"),end_a=a.at("endMs");
      if(lo>=end_a)break;
      const auto &g=b.at("finger").get_ref<const std::string &>();
      const double hi=std::min(end_a,b.at("endMs").get<double>());
      if(lo>=hi||f[0]!=g[0]||f==g)continue;
      if(f=="L.thumb"||f=="R.thumb")inspect_pair(source,duties,a,b,lo,hi,events);
      else inspect_pair(source,duties,b,a,lo,hi,events);
    }
  }
  return events;
}

json review_execution_yellows(const Source &source,const json &plan,const json &native){
  auto review=review_route_motion(plan);
  auto posture=thumb_index_yellows(source,plan,native);
  review["kinematicYellowLineClear"]=review.at("yellowLineClear");
  review["handPostureYellowCount"]=posture.size();
  for(const auto &event:posture){
    review["yellowEvents"].push_back(event);
    review["yellowRegions"].push_back({{"kind",event.at("kind")},{"finger",event.at("finger")},
      {"startMs",event.at("startMs")},{"endMs",event.at("endMs")},{"contacts",event.at("contacts")}});
    if(review["examples"].size()<16)review["examples"].push_back(event);
  }
  review["yellowRegionCount"]=review.at("yellowRegions").size();
  if(!posture.empty()){
    review["yellowLineClear"]=false;
    review["status"]="yellow-triggered";
  }
  return review;
}
}
