#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace arcaea::schedule {
namespace {
thread_local const judgment::Source *tool_source=nullptr;
thread_local json tool_rows=json::array();
thread_local std::map<const judgment::Object *,std::string> tool_fingers;
thread_local std::map<const judgment::Object *,std::vector<judgment::Interval>> tool_intervals;
}
json supplement_invocations(const json &request){
  json result=json::array();
  if(!request.contains("supplement"))return result;
  const auto &supplement=request.at("supplement");
  if(!supplement.is_object())throw std::invalid_argument("supplement must be an object");
  const auto tools=supplement.value("tools",json::array());
  if(!tools.is_array())throw std::invalid_argument("supplement.tools must be an array");
  for(const auto &tool:tools){
    if(!tool.is_object()||tool.value("tool","")!="single-hand-dual-arc")
      throw std::invalid_argument("Unknown supplement tool; supported: single-hand-dual-arc");
    const auto &segments=tool.at("segments");
    if(!segments.is_array()||segments.empty())throw std::invalid_argument("Each supplement tool requires explicit segments");
    for(auto segment:segments){
      if(!segment.is_object()||segment.contains("technique"))throw std::invalid_argument("Tool segment must be an object without a technique override");
      segment["technique"]=tool.at("tool");result.push_back(std::move(segment));
    }
  }
  return result;
}
SolveToolScope::SolveToolScope(const judgment::Source &s,const json &request)
  :previous_source(tool_source),previous_rows(tool_rows),previous_fingers(tool_fingers),previous_intervals(tool_intervals){
  if(request.contains("techniqueInvocations"))throw std::invalid_argument("solve tools must be declared in supplement.tools");
  const auto rows=supplement_invocations(request);
  auto validated=validated_technique_invocations(s,{{"techniqueInvocations",rows}});
  // Generation currently places whole Sources. Never extend a local permission
  // across a Source boundary implicitly; split the source/episode explicitly.
  std::map<std::string,std::string> assigned;
  std::map<std::string,std::vector<judgment::Interval>> intervals;
  for(const auto &r:validated)for(const auto &b:r.at("bindings"))for(const auto &id:invocation_sources(b)){
    const auto key=id.get<std::string>(),finger=b.at("finger").get<std::string>();
    const auto &o=*std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &v){return v.id==key;});
    if(o.time<r.at("startMs").get<double>()||o.end>r.at("endMs").get<double>())
      throw std::invalid_argument("solve tool segment must contain each bound Source's whole authored interval");
    auto [it,inserted]=assigned.emplace(key,finger);
    if(!inserted&&it->second!=finger)throw std::invalid_argument("Conflicting solve tool finger bindings for one Source");
    intervals[key].push_back({r.at("startMs").get<double>(),r.at("endMs").get<double>()});
  }
  std::map<const judgment::Object *,std::string> fingers;
  std::map<const judgment::Object *,std::vector<judgment::Interval>> spans;
  for(const auto &o:s.objects)if(auto it=assigned.find(o.id);it!=assigned.end()){
    fingers[&o]=it->second;spans[&o]=std::move(intervals.at(o.id));
  }
  tool_rows=std::move(validated);tool_fingers=std::move(fingers);tool_intervals=std::move(spans);tool_source=&s;
}
SolveToolScope::~SolveToolScope(){tool_source=previous_source;tool_rows=std::move(previous_rows);tool_fingers=std::move(previous_fingers);tool_intervals=std::move(previous_intervals);}
const json &solve_tool_invocations(){return tool_rows;}
std::string solve_tool_finger(const judgment::Object &o){
  // Source identity prevents permissions leaking into another chart/reflection.
  auto it=tool_fingers.find(&o);return it==tool_fingers.end()?std::string():it->second;
}
bool solve_tool_contact_allowed(const judgment::Object &o,const std::string &finger,double begin,double end){
  const auto it=tool_fingers.find(&o);if(it==tool_fingers.end())return true;
  if(it->second!=finger)return false;
  // Auxiliary admission certifies a whole physical episode, not just its Arc
  // judgments. Match finger_policy before beam pruning: borrowing an older
  // down would otherwise delete the complete carrier during finalization.
  // Base indices retain ordinary carries; their E007 exceptions are checked
  // against actual Source/finger/time events by independent replay.
  if(finger=="L.index"||finger=="R.index")return true;
  for(const auto &span:tool_intervals.at(&o))if(begin>=span[0]&&end<=span[1])return true;
  return false;
}
json invocation_sources(const json &binding){
  if(binding.contains("sources")){
    if(binding.contains("source")||!binding.at("sources").is_array()||binding.at("sources").empty())
      throw std::invalid_argument("Binding requires either source or a nonempty sources array");
    return binding.at("sources");
  }
  return json::array({binding.at("source")});
}
json validated_technique_invocations(const judgment::Source &s, const json &plan) {
  const auto declared=supplement_invocations(plan);
  const auto rows=plan.value("techniqueInvocations",declared);
  if(plan.contains("supplement")&&plan.contains("techniqueInvocations")&&rows!=declared)
    throw std::invalid_argument("supplement.tools and techniqueInvocations disagree");
  if(!rows.is_array())throw std::invalid_argument("techniqueInvocations must be an array");
  std::map<std::string,const judgment::Object*> objects;
  for(const auto &o:s.objects)objects[o.id]=&o;
  std::set<std::string> ids;
  for(const auto &r:rows){
    if(!r.is_object()||r.value("technique","")!="single-hand-dual-arc")
      throw std::invalid_argument("Only explicit single-hand-dual-arc invocations are supported");
    const auto id=r.at("id").get<std::string>();
    if(id.empty()||!ids.insert(id).second)throw std::invalid_argument("Invocation IDs must be unique and nonempty");
    const double a=r.at("startMs"),b=r.at("endMs");
    if(!std::isfinite(a)||!std::isfinite(b)||a>=b)throw std::invalid_argument("Invocation requires a finite positive interval in normalized plan milliseconds");
    const auto &bindings=r.at("bindings");
    if(!bindings.is_array()||bindings.size()!=2)throw std::invalid_argument("Dual Arc invocation requires exactly two source/finger bindings");
    std::set<int> colors;std::set<std::string> digits;std::string hand;
    std::vector<std::vector<const judgment::Object*>> controls;
    for(const auto &binding:bindings){
      const auto finger=binding.at("finger").get<std::string>();
      std::set<std::string> seen;std::vector<const judgment::Object*> members;int color=-1;
      for(const auto &key:invocation_sources(binding)){
        const auto source=key.get<std::string>();auto found=objects.find(source);
        if(found==objects.end()||found->second->kind!="arc"||found->second->auxiliary||!seen.insert(source).second)
          throw std::invalid_argument("Invocation binding must name distinct real scoring Arc Sources");
        const auto &o=*found->second;const int current=int(o.arc.color);
        if((current!=0&&current!=1)||(color!=-1&&color!=current)||o.time>=b||o.end<=a)
          throw std::invalid_argument("Each invocation binding must contain overlapping Sources of one color");
        color=current;members.push_back(&o);
      }
      if(!colors.insert(color).second)throw std::invalid_argument("Invocation must bind blue and red controls");
      controls.push_back(std::move(members));
      if(finger!="L.index"&&finger!="R.index"&&finger!="L.thumb"&&finger!="R.thumb")
        throw std::invalid_argument("Dual Arc invocation uses one index and one same-hand thumb");
      if(!digits.insert(finger.substr(2)).second||(!hand.empty()&&hand!=finger.substr(0,1)))
        throw std::invalid_argument("Dual Arc bindings require distinct fingers of the same hand");
      hand=finger.substr(0,1);
    }
    bool overlap=false;for(auto x:controls[0])for(auto y:controls[1])
      overlap|=std::max({a,x->time,y->time})<std::min({b,x->end,y->end});
    if(!overlap)
      throw std::invalid_argument("Bound Arc controls must overlap inside the invocation interval");
  }
  return rows;
}

json witnessed_technique_invocations(const judgment::Source &s,const json &plan,const json &report){
  json result=json::array();
  for(const auto &r:validated_technique_invocations(s,plan)){
    std::vector<std::vector<const json*>> controllers(2);
    for(std::size_t i=0;i<2;++i){const auto &b=r.at("bindings")[i];
      for(const auto &c:plan.at("contacts"))if(c.at("finger")==b.at("finger")){
        bool actual=false;
        const auto sources=invocation_sources(b);
        auto witness=[&](const json &e){const double t=e.at("timeMs");
          return e.at("contact")==c.at("id")&&std::find(sources.begin(),sources.end(),e.value("source",json(nullptr)))!=sources.end()&&
            t>=r.at("startMs").get<double>()&&t<=r.at("endMs").get<double>();};
        for(const auto &h:report.at("judgmentHits"))actual|=witness(h);
        for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire")actual|=witness(e);
        if(actual)controllers[i].push_back(&c);
      }
    }
    bool simultaneous=false;
    for(auto x:controllers[0])for(auto y:controllers[1])
      simultaneous|=x->at("id")!=y->at("id")&&
        std::max({r.at("startMs").get<double>(),x->at("startMs").get<double>(),y->at("startMs").get<double>()})<
        std::min({r.at("endMs").get<double>(),x->at("endMs").get<double>(),y->at("endMs").get<double>()});
    if(simultaneous)result.push_back(r);
  }
  return result;
}

bool invoked_arc_hand(const json &rows,const json &source,const std::string &finger,double time){
  if(!source.is_string())return false;
  for(const auto &r:rows)if(time>=r.at("startMs").get<double>()&&time<=r.at("endMs").get<double>())
    for(const auto &binding:r.at("bindings")){const auto sources=invocation_sources(binding);
      if(std::find(sources.begin(),sources.end(),source)!=sources.end()&&binding.at("finger")==finger)return true;
    }
  return false;
}

json invocation_certificates(const judgment::Source &s,const json &plan){
  json result=json::array();
  for(const auto &r:witnessed_technique_invocations(s,plan,plan.at("report"))){
    json sources=json::array();for(const auto &b:r.at("bindings"))for(const auto &id:invocation_sources(b))sources.push_back(id);
    // This is an optional technique contract, not a Source necessity proof.
    result.push_back({{"id","invocation/"+r.at("id").get<std::string>()},{"kind","invoked-single-hand-dual-arc"},
      {"basis","optional"},{"minimumDistinctFingers",2},{"extraBeyondTwo",1},
      {"startMs",r.at("startMs")},{"endMs",r.at("endMs")},{"sources",sources},
      {"continuousSources",sources},{"downSources",json::array()},{"controls",json::array()},
      {"bindings",r.at("bindings")}});
  }
  return result;
}

json invoke_techniques(const judgment::Source &s,const json &input){
  const auto rows=validated_technique_invocations(s,input);
  if(rows.empty())throw std::invalid_argument("invoke requires at least one technique invocation");
  // Replay first. Declared sources/hits do not choose which contact is moved.
  auto candidate=input;const auto report=check(s,input);
  std::map<std::string,std::string> assignments;
  json changed=json::array();
  for(const auto &r:rows)for(const auto &binding:r.at("bindings")){
    const auto sources=invocation_sources(binding);
    auto bound=[&](const json &id){return std::find(sources.begin(),sources.end(),id)!=sources.end();};
    std::set<std::string> controllers;
    for(const auto &h:report.at("judgmentHits"))if(bound(h.at("source"))&&
        h.at("timeMs").get<double>()>=r.at("startMs").get<double>()&&h.at("timeMs").get<double>()<=r.at("endMs").get<double>())controllers.insert(h.at("contact"));
    for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"&&bound(e.value("source",json(nullptr)))&&
        e.at("timeMs").get<double>()>=r.at("startMs").get<double>()&&e.at("timeMs").get<double>()<=r.at("endMs").get<double>())controllers.insert(e.at("contact"));
    if(controllers.empty())throw std::invalid_argument("No actual controller for an invoked Arc; supply an existing execution episode");
    for(const auto &id:controllers){
      auto [it,inserted]=assignments.emplace(id,binding.at("finger").get<std::string>());
      if(!inserted&&it->second!=binding.at("finger"))throw std::invalid_argument("One physical contact cannot implement both dual Arc bindings");
      for(auto &c:candidate["contacts"])if(c.at("id")==id){
        if(c.at("startMs").get<double>()<r.at("startMs").get<double>()||c.at("endMs").get<double>()>r.at("endMs").get<double>())
          throw std::invalid_argument("Invoked contact crosses the explicit interval; split the execution episode first");
        if(c.at("finger")!=binding.at("finger"))changed.push_back({{"contact",id},{"before",c.at("finger")},{"after",binding.at("finger")}});
        c["finger"]=binding.at("finger");
      }
    }
  }
  candidate["report"]=check(s,candidate);
  candidate["techniqueInvocationAudit"]={{"method","explicit-local-dual-arc/1"},{"changedContacts",changed},
    {"pathsAndClocksPreserved",true},{"necessityClaim",false},{"onlyExemptRule","E007"}};
  return candidate;
}
}
