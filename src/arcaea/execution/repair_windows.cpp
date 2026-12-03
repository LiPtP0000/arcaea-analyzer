#include "arcaea/execution/repair_windows.hpp"
#include <algorithm>
#include <vector>
namespace arcaea::schedule {
json heuristic_repair_windows(const json &plan,const json &regions,const json &settings){
  if(!settings.value("enabled",true)||plan.at("contacts").empty())return regions;
  const double eps=1e-7,min_span=settings.value("minimumSpanMs",1000.),idle=settings.value("minimumIdleMs",40.);
  const auto max_knots=settings.value("maximumPathKnots",std::size_t(4096)),max_contacts=settings.value("maximumContacts",std::size_t(128));
  const double max_span=settings.value("maximumSpanMs",2000.);
  std::vector<std::pair<double,double>> spans,blocks;
  for(const auto &c:plan.at("contacts"))spans.push_back({c.at("startMs"),c.at("endMs")});
  std::sort(spans.begin(),spans.end());
  for(auto span:spans){if(blocks.empty()||span.first>blocks.back().second+idle)blocks.push_back(span);else blocks.back().second=std::max(blocks.back().second,span.second);}
  json result=json::array();
  for(auto region:regions){
    const auto original_members=region.at("contacts");
    const double seed_a=region.at("startMs"),seed_b=region.at("endMs");
    double a=seed_a,b=seed_b;
    if(b-a<min_span){const auto pad=(min_span-(b-a))/2;a-=pad;b+=pad;}
    a=std::max(a,spans.front().first);b=std::min(b,blocks.back().second);
    double natural_a=a,natural_b=b;
    for(auto block:blocks)if(block.first<seed_b&&block.second>seed_a){natural_a=std::min(natural_a,block.first);natural_b=std::max(natural_b,block.second);}
    // Include the incoming/outgoing air transfers, and land on the unchanged
    // adjacent physical endpoint instead of a virtual point in empty air.
    double previous=natural_a,next=natural_b;
    for(auto block:blocks){if(block.second<=natural_a)previous=block.second;if(block.first>=natural_b){next=block.first;break;}}
    natural_a=previous;natural_b=next;
    std::size_t contacts=0,knots=0;
    for(const auto &c:plan.at("contacts"))if(c.at("startMs").get<double>()<natural_b&&c.at("endMs").get<double>()>natural_a){
      ++contacts;for(const auto &k:c.at("path")){double t=k.at("timeMs");knots+=t>=natural_a&&t<=natural_b;}}
    const bool within_size=contacts<=max_contacts&&knots<=max_knots;
    const bool full=within_size&&natural_b-natural_a<=max_span;
    if(full){a=natural_a;b=natural_b;}
    else{
      // A long continuous block uses the seed with exact incoming/outgoing
      // context. Still close every directly affected free transfer.
      const auto finger=region.at("finger");std::vector<const json*> ordered;
      for(const auto &c:plan.at("contacts"))if(c.at("finger")==finger)ordered.push_back(&c);
      std::sort(ordered.begin(),ordered.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
      for(std::size_t i=1;i<ordered.size();++i){double lo=ordered[i-1]->at("endMs"),hi=ordered[i]->at("startMs");
        if(hi>lo&&lo<=b+eps&&hi>=a-eps){a=std::min(a,lo);b=std::max(b,hi);}}
      // The bounded solve is a subset of the independent natural closure.
      // A same-finger air endpoint can lie beyond the next global idle block;
      // extending to it would authorize a healthy transfer outside that scope.
      if(within_size){a=std::max(a,natural_a);b=std::min(b,natural_b);}
    }
    region["seedWindowMs"]={seed_a,seed_b};region["startMs"]=a;region["endMs"]=b;
    region["selection"]=full?"idle-boundary-dependency-closure":"bounded-seed-transfer-closure";
    region["estimatedContacts"]=contacts;region["estimatedPathKnots"]=knots;
    region["contacts"]=json::array();
    for(const auto &c:plan.at("contacts"))if(c.at("finger")==region.at("finger")&&c.at("startMs").get<double>()<b-eps&&c.at("endMs").get<double>()>a+eps)region["contacts"].push_back(c.at("id"));
    if(region.at("contacts").empty())region["contacts"]=original_members;
    bool duplicate=false;
    for(auto &old:result)if(old.at("finger")==region.at("finger")&&std::abs(old.at("startMs").get<double>()-a)<=eps&&std::abs(old.at("endMs").get<double>()-b)<=eps){
      for(const auto &id:region.at("contacts"))if(std::find(old["contacts"].begin(),old["contacts"].end(),id)==old["contacts"].end())old["contacts"].push_back(id);
      duplicate=true;break;
    }
    if(!duplicate)result.push_back(std::move(region));
  }
  return result;
}
}
