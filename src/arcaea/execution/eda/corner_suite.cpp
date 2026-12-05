#include "arcaea/execution/eda/corner_suite.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_windows.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/arc_clock_phases.hpp"
#include "arcaea/execution/invocations.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda {
using namespace pnr_detail;
// Pair identities through Source geometry, never through supplied labels. The
// original and reflected AFF each build their own connection and tick clocks.
std::string object_key(const judgment::Object &o,bool flip){
  json k={o.kind,o.time,o.end,o.group,o.score,o.auxiliary};
  if(o.kind=="arc"||o.kind=="auxiliary"){
    double color=o.arc.color;if(flip&&(color==0||color==1))color=1-color;
    k.push_back({o.arc.curve,color});
  }
  return k.dump();
}
bool reflected_identity(const judgment::Object &a,const judgment::Object &b){
  auto near=[](double x,double y){return std::abs(x-y)<=1e-12;};
  if(!near(a.width,b.width)||!near(1-a.point[0],b.point[0])||!near(a.point[1],b.point[1]))return false;
  if(a.kind=="arc"||a.kind=="auxiliary")return near(1-a.arc.x0,b.arc.x0)&&near(1-a.arc.x1,b.arc.x1)&&near(a.arc.y0,b.arc.y0)&&near(a.arc.y1,b.arc.y1);
  return true;
}
Reflection::Reflection(const Source &s){
    auto parsed=s.input();
    for(auto &e:parsed["events"]){auto kind=e.value("kind",std::string());
      if(kind=="tap"||kind=="hold")e["lane"]=5-e.at("lane").get<double>();
      if(kind=="arc"){
        for(const char *key:{"x0","x1"})e[key]=1-e.at(key).get<double>();
        if(e.at("color")==0||e.at("color")==1)e["color"]=1-e.at("color").get<double>();
      }
    }
    source=execution::prepare(std::move(parsed),false).judgments;
    if(source->objects.size()!=s.objects.size())throw std::invalid_argument("Reflected Source object count changed");
    std::map<std::string,std::vector<std::size_t>> pool;
    for(std::size_t i=0;i<source->objects.size();++i)pool[object_key(source->objects[i],false)].push_back(i);
    std::set<std::size_t> used;
    for(const auto &o:s.objects){const auto &v=pool.at(object_key(o,true));
      auto match=std::find_if(v.begin(),v.end(),[&](auto index){return !used.count(index)&&reflected_identity(o,source->objects[index]);});
      if(match==v.end())throw std::invalid_argument("Reflected Source identity is not bijective");
      used.insert(*match);const auto &other=source->objects[*match];
      if(o.ticks.size()!=other.ticks.size())throw std::invalid_argument("Reflected Source judgment count changed");
      objects[o.id]=other.id;inverse_objects[other.id]=o.id;
      for(std::size_t j=0;j<o.ticks.size();++j){auto a=s.ticks[o.ticks[j]].id,b=source->ticks[other.ticks[j]].id;judgments[a]=b;inverse_judgments[b]=a;}
    }
  }
json Reflection::plan(const json &input,bool inverse) const {
    auto out=bare(input);const auto &om=inverse?inverse_objects:objects;const auto &jm=inverse?inverse_judgments:judgments;
    for(auto &c:out["contacts"]){auto name=c.at("finger").get<std::string>();name[0]=name[0]=='L'?'R':'L';c["finger"]=name;
      for(auto &k:c["path"])k["point"][0]=1-k.at("point")[0].get<double>();
      for(auto &id:c["sources"])if(auto it=om.find(id.get<std::string>());it!=om.end())id=it->second;
      if(!c.at("pressSource").is_null())if(auto it=om.find(c.at("pressSource").get<std::string>());it!=om.end())c["pressSource"]=it->second;
      if(c.contains("judgmentHits"))for(auto &h:c["judgmentHits"])if(auto it=jm.find(h.at("judgment").get<std::string>());it!=jm.end())h["judgment"]=it->second;
    }
    if(out.contains("techniqueInvocations"))for(auto &r:out["techniqueInvocations"])for(auto &binding:r["bindings"]){
      auto name=binding.at("finger").get<std::string>();name[0]=name[0]=='L'?'R':'L';binding["finger"]=name;
      if(binding.contains("source"))binding["source"]=om.at(binding.at("source").get<std::string>());
      if(binding.contains("sources"))for(auto &id:binding["sources"])id=om.at(id.get<std::string>());
    }
    return out;
  }json perturb(json p,Offset d,bool include_extras){for(auto &c:p["contacts"])if(base(c)||include_extras){
  c["startMs"]=c.at("startMs").get<double>()+d[2];c["endMs"]=c.at("endMs").get<double>()+d[2];
  for(auto &k:c["path"]){k["timeMs"]=k.at("timeMs").get<double>()+d[2];k["point"][0]=k.at("point")[0].get<double>()+d[0];k["point"][1]=k.at("point")[1].get<double>()+d[1];}
}
return p;}

}

namespace arcaea::schedule {
using judgment::Point;
json coherent_local_perturb(json p,const json &windows,PhysicalOffset offset){
  const auto &cfg=robustness_settings();double slope=cfg.at("maximumLocalClockSlopeChange"),minimum_ramp=cfg.at("minimumLocalRampMs");
  if(!(slope>0&&slope<1&&minimum_ramp>0))throw std::invalid_argument("Invalid coherent local perturbation configuration");
  std::map<std::string,std::vector<const json*>> by_contact;for(const auto &w:windows)by_contact[w.at("contact")].push_back(&w);
  for(auto &c:p["contacts"]){
    auto found=by_contact.find(c.at("id"));if(found==by_contact.end())continue;
    struct Window{double a,b,dt,ramp;};std::vector<Window> local;
    const auto &original=c;double start=c.at("startMs"),end=c.at("endMs");std::vector<double> cuts;
    for(const auto &k:c.at("path"))cuts.push_back(k.at("timeMs"));
    for(auto w:found->second){double a=w->at("startMs"),b=w->at("endMs"),span=b-a;
      double dt=std::copysign(((a==start&&b==end)?std::abs(offset[2]):std::min(std::abs(offset[2]),span*slope/2)),offset[2]);
      double ramp=std::min(span/2,std::max(minimum_ramp,std::abs(dt)/slope));local.push_back({a,b,dt,ramp});cuts.insert(cuts.end(),{a,b,a+ramp,b-ramp});
    }
    std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());json path=json::array();
    const auto &raw=original.at("path");std::size_t cursor=0;
    for(double t:cuts){
      while(cursor+1<raw.size()&&raw[cursor+1].at("timeMs").get<double>()<=t)++cursor;
      auto point=raw[cursor].at("point").get<Point>();
      if(t>raw[cursor].at("timeMs").get<double>()&&cursor+1<raw.size()){
        double f=(t-raw[cursor].at("timeMs").get<double>())/(raw[cursor+1].at("timeMs").get<double>()-raw[cursor].at("timeMs").get<double>());auto q=raw[cursor+1].at("point").get<Point>();point={point[0]+f*(q[0]-point[0]),point[1]+f*(q[1]-point[1])};
      }
      double shifted=t;
      for(auto w:local){if(t<w.a||t>w.b)continue;double weight=1;if(w.a>start)weight=std::min(weight,(t-w.a)/w.ramp);if(w.b<end)weight=std::min(weight,(w.b-t)/w.ramp);weight=std::clamp(weight,0.,1.);
        shifted+=w.dt*weight;point[0]+=offset[0]*weight;point[1]+=offset[1]*weight;break;
      }
      path.push_back({{"timeMs",shifted},{"point",point}});
    }
    c["path"]=std::move(path);c["startMs"]=c.at("path").front().at("timeMs");c["endMs"]=c.at("path").back().at("timeMs");
  }return p;
}
}
