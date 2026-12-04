#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/reentry.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include <algorithm>
#include <map>
#include <set>

namespace arcaea::schedule {
namespace {
using judgment::Point;
constexpr double eps=1e-7;
Point at(const json &c,double time){
  const auto &path=c.at("path");
  auto next=std::upper_bound(path.begin(),path.end(),time,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
  if(next==path.begin())return path.front().at("point").get<Point>();
  if(next==path.end())return path.back().at("point").get<Point>();
  const auto &a=*std::prev(next);double start=a.at("timeMs"),end=next->at("timeMs");
  auto p=a.at("point").get<Point>(),q=next->at("point").get<Point>();double f=(time-start)/(end-start);
  return {p[0]+f*(q[0]-p[0]),p[1]+f*(q[1]-p[1])};
}
std::set<std::string> hits(const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
std::set<std::string> risks(const json &r){std::set<std::string> out;if(red_repair_phase)return out;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;}
std::set<std::string> issues(const json &r){return stable_rule_keys(r);}
bool includes(const std::set<std::string> &a,const std::set<std::string> &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
std::set<std::string> ambiguity_episodes(const json &r){return stable_event_keys(r.at("timelineAudit").at("ambiguities"));}
}
std::optional<json> protected_owner_refresh(const judgment::Source &s,const json &plan,json &audit,int &proposals){
  const auto settings=judgment::definition("execution").at("search").at("replayRepair").at("protectedOwnerRefresh");
  if(!settings.at("enabled").get<bool>())return std::nullopt;
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return std::nullopt;
  const auto &old=plan.at("report");auto old_hits=hits(old),old_risks=risks(old),old_issues=issues(old),old_ambiguities=ambiguity_episodes(old);
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::set<std::string> attempted;
  for(const auto &issue:old.at("issues")){repair_checkpoint();
    if(proposals>=settings.at("maximumNominalProposals").get<int>())break;
    if(issue.at("rule")!="E006"||issue.at("sources").size()<2)continue;
    auto found=objects.find(issue.at("sources").at(0));if(found==objects.end()||found->second->kind!="arc")continue;
    const auto &target=*found->second;
    auto tick=std::find_if(s.ticks.begin(),s.ticks.end(),[&](const judgment::Tick &t){return t.id==issue.at("sources").at(1);});
    if(tick==s.ticks.end())continue;
    for(const auto &desired:plan.at("contacts")){repair_checkpoint();
      if(proposals>=settings.at("maximumNominalProposals").get<int>())break;
      // Actual geometry proposes controllers even without source declarations.
      if(desired.at("finger")!="L.index"&&desired.at("finger")!="R.index")continue;
      std::optional<double> available;
      for(auto w:s.windows(*tick)){
        double lo=std::max(w[0],desired.at("startMs").get<double>()),hi=std::min(w[1],desired.at("endMs").get<double>()-1e-6);
        for(double t=lo;t<=hi+eps;t+=1)if(s.accepts(target,at(desired,t),t)&&!s.color_released(target,t)){available=t;break;}
        if(available)break;
      }
      if(!available)continue;
      std::optional<std::string> owner;
      for(const auto &e:old.at("timelineAudit").at("dye")){repair_checkpoint();
        if(e.at("timeMs").get<double>()>*available+eps)break;
        if(e.at("color")!=target.arc.color)continue;
        if(e.at("kind")=="acquire")owner=e.at("contact");
        if(e.at("kind")=="proximity-release"||e.at("kind")=="cooldown-start"||e.at("kind")=="protected-up")owner.reset();
      }
      int held_color=target.arc.color;bool wrong_color=false;
      std::map<int,std::string> held_by;std::map<int,bool> protected_color;std::map<int,double> protection_time;
      for(const auto &e:old.at("timelineAudit").at("dye")){
        if(e.at("timeMs").get<double>()>*available+eps)break;
        int color=e.at("color");std::string kind=e.at("kind");
        if(kind=="acquire")held_by[color]=e.at("contact");
        if(kind=="group-protection"){protected_color[color]=true;protection_time[color]=e.at("timeMs");}
        if(kind=="protected-up"){held_by.erase(color);protected_color[color]=false;}
        if(kind=="proximity-release"||kind=="cooldown-start")held_by.erase(color);
      }
      for(const auto &[color,id]:held_by)if(color!=target.arc.color&&id==desired.at("id")&&protected_color[color]){
        owner=id;held_color=color;wrong_color=true;break;
      }
      if(!owner||(!wrong_color&&*owner==desired.at("id")))continue;
      auto held=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==*owner;});
      if(held==plan.at("contacts").end()||(!wrong_color&&held->at("finger")==desired.at("finger")))continue;
      const auto &c=*held;std::size_t index=std::size_t(held-plan.at("contacts").begin());
      std::vector<std::pair<double,double>> timings{{*available-2*phase,*available+phase+dwell},{*available-phase,*available+2*phase},{*available-2*phase,*available+dwell}};
      if(protection_time.count(held_color)&&protection_time[held_color]<*available-2*phase)timings.push_back({std::max(protection_time[held_color]+dwell+phase,*available-4*phase),*available+phase+dwell});
      for(double lead:{3*phase,2*phase,phase})for(double gap:{phase+dwell,2*phase+dwell})timings.push_back({*available-lead,*available-lead+gap});
      for(const auto &timing:timings){auto release=timing.first,entry=timing.second;repair_checkpoint();
      if(proposals>=settings.at("maximumNominalProposals").get<int>())break;
      if(release-phase<=c.at("startMs").get<double>()+dwell||entry+phase>=c.at("endMs").get<double>()-phase)continue;
      if(!attempted.insert(*owner+":"+target.id+":"+std::to_string(release)+":"+std::to_string(entry)).second)continue;
      ++proposals;
      std::string id=*owner+"-protected-refresh";
      while(std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &other){return other.at("id")==id;}))id+="-next";
      auto make=[&](double us,double ds){
        auto candidate=plan,prefix=c,suffix=c;double up=release+us,down=entry+ds;json a=json::array(),b=json::array();
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<up)a.push_back(k);
        a.push_back({{"timeMs",up},{"point",at(c,up)}});b.push_back({{"timeMs",down},{"point",at(c,down)}});
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>down)b.push_back(k);
        prefix["path"]=std::move(a);prefix["endMs"]=up;prefix["method"]="protected-refresh-prefix";
        suffix["path"]=std::move(b);suffix["startMs"]=down;suffix["id"]=id;suffix["pressSource"]=nullptr;suffix["method"]="protected-owner-refresh";suffix["sources"]=json::array();
        for(const auto &sid:c.at("sources")){auto o=objects.find(sid);if(o!=objects.end()&&o->second->kind!="tap"&&o->second->kind!="sky")suffix["sources"].push_back(sid);}
        candidate["contacts"][index]=std::move(prefix);candidate["contacts"].push_back(std::move(suffix));return candidate;
      };
      auto candidate=make(0,0);candidate["report"]=check(s,candidate);auto nominal_hits=hits(candidate.at("report"));
      auto valid=[&](const json &r,double us){
        if(r.at("issues").size()>=old.at("issues").size()||!includes(hits(r),old_hits)||!includes(hits(r),nominal_hits)||
           !includes(old_risks,risks(r))||!includes(old_issues,issues(r))||!includes(old_ambiguities,ambiguity_episodes(r))||
           r.at("timelineAudit").at("ambiguities").size()>old.at("timelineAudit").at("ambiguities").size()||
           r.at("physicalContactPeak").get<int>()>old.at("physicalContactPeak").get<int>())return false;
        bool protected_up=false,recovered=false;
        for(const auto &e:r.at("timelineAudit").at("dye"))if(e.at("kind")=="protected-up"&&e.at("contact")==*owner&&e.at("color")==held_color&&std::abs(e.at("timeMs").get<double>()-release-us)<eps)protected_up=true;
        for(const auto &h:r.at("judgmentHits"))if(h.at("source")==target.id&&!old_hits.count(h.at("judgment")))recovered=true;
        std::set<std::string> inputs,old_inputs;
        for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(e.at("source"));
        for(const auto &e:old.at("timelineAudit").at("physicalInputConsumptions"))old_inputs.insert(e.at("source"));
        return protected_up&&recovered&&includes(inputs,old_inputs);
      };
      bool robust=valid(candidate.at("report"),0)&&preserves_extra_boundary(s,boundary,candidate,candidate.at("report"));
      json witness={{"source",target.id},{"oldOwner",*owner},{"desiredController",desired.at("id")},{"releaseMs",release},{"returnMs",entry},
        {"errorsBefore",old.at("issues").size()},{"errorsAfter",candidate.at("report").at("issues").size()},
        {"ambiguitiesBefore",old.at("timelineAudit").at("ambiguities").size()},{"ambiguitiesAfter",candidate.at("report").at("timelineAudit").at("ambiguities").size()},
        {"allContactsBaseIndices",!boundary.hasExtras},{"minimumPerturbedGapMs",dwell},{"phaseVariants",json::array()}};
      if(robust)for(double us:endpoint_shifts(phase)){OuterNominalReplay outer_probe(us!=0);if(!robust)break;for(double ds:endpoint_shifts(phase)){OuterNominalReplay outer_probe(ds!=0);
        auto changed=make(us,ds);auto r=check(s,changed);bool passed=valid(r,us)&&preserves_extra_boundary(s,boundary,changed,r);
        witness["phaseVariants"].push_back({{"upShiftMs",us},{"returnShiftMs",ds},{"hits",r.at("judgmentHits").size()},
          {"errors",r.at("issues").size()},{"risks",r.at("warnings").size()},{"preservesLedgerMarginsAndProtection",passed}});
        if(!passed){robust=false;break;}
      }}
      witness["status"]=robust?"replay-admissible":"rejected";audit.push_back(std::move(witness));
      if(robust)return candidate;
      }
    }
  }
  return std::nullopt;
}
std::optional<json> ordered_color_reentry(const judgment::Source &s,const json &plan,json &audit,int &proposals){
  const auto settings=judgment::definition("execution").at("search").at("replayRepair").at("orderedColorReentry");
  if(!settings.at("enabled").get<bool>()||proposals>=settings.at("maximumNominalProposals").get<int>())return std::nullopt;
  const auto &old=plan.at("report");
  // This expensive repair has a deliberately narrow two-index scope. Hard
  // input failures need their own search; they are never waived by reentry.
  for(const auto &e:old.at("issues"))if(e.at("rule")!="E006"&&e.at("rule")!="E001"&&e.at("rule")!="T003")return std::nullopt;
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return std::nullopt;
  auto old_hits=hits(old),old_risks=risks(old),old_issues=issues(old);
  std::size_t old_ambiguities=old.at("timelineAudit").at("ambiguities").size();
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  constexpr double rx=1.9/8.5,ry=2.5/8.5;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  for(const auto &event:old.at("timelineAudit").at("ambiguities")){
    if(event.at("kind")!="simultaneous-color-priority"||event.at("sources").size()!=2)continue;
    double time=event.at("timeMs"),up=time-settings.at("releaseLeadPhases").get<double>()*phase;
    std::array<const judgment::Object*,2> targets{};std::array<std::size_t,2> indices{};bool ready=true;
    for(int side=0;side<2;++side){
      auto found=objects.find(event.at("sources").at(side));
      if(found==objects.end()||found->second->kind!="arc"){ready=false;break;}targets[side]=found->second;
      std::string id;double nearest=1e30;
      for(const auto &h:old.at("judgmentHits"))if(h.at("source")==targets[side]->id){
        double d=std::abs(h.at("timeMs").get<double>()-time);if(d<nearest){nearest=d;id=h.at("contact");}
      }
      auto contact=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==id;});
      if(contact==plan.at("contacts").end()){ready=false;break;}
      indices[side]=std::size_t(contact-plan.at("contacts").begin());
      if(up<=contact->at("startMs").get<double>()+dwell+phase){ready=false;break;}
      // Every independent release phase must be inside an actual gray interval.
      for(double shift:{-phase,0.,phase})if(!s.color_released(*targets[side],up+shift)){ready=false;break;}
      if(!ready)break;
    }
    if(!ready||indices[0]==indices[1]||plan.at("contacts").at(indices[0]).at("finger")==plan.at("contacts").at(indices[1]).at("finger"))continue;
    for(int first:{0,1}){
      if(proposals>=settings.at("maximumNominalProposals").get<int>())return std::nullopt;
      std::array<double,2> entry{};entry[first]=time+settings.at("entryDelayPhases").get<double>()*phase;entry[1-first]=entry[first]+2*phase+dwell;
      bool interior=true;for(int side=0;side<2;++side)if(entry[side]+dwell+2*phase>=plan.at("contacts").at(indices[side]).at("endMs").get<double>())interior=false;
      if(!interior)continue;
      const auto &first_contact=plan.at("contacts").at(indices[first]);auto centre=s.target(*targets[first],entry[first]),original=at(first_contact,entry[first]);
      std::optional<Point> point;double least=1e30;std::vector<double> grid{0};
      int steps=std::clamp(settings.at("gridSteps").get<int>(),1,4);
      for(int i=steps;i>=1;--i){grid.push_back(-(1-2*fraction)*i/steps);grid.push_back((1-2*fraction)*i/steps);}
      for(double x:grid)for(double y:grid){
        Point p{centre[0]+rx*x,std::clamp(centre[1]+ry*y,1./8.5,5.5/8.5)};bool robust=true;
        for(double shift:endpoint_shifts(phase)){OuterNominalReplay outer_probe(shift!=0);if(!robust)break;for(Point delta:std::array<Point,5>{{{0,0},{rx*fraction,0},{-rx*fraction,0},{0,ry*fraction},{0,-ry*fraction}}}){OuterNominalReplay spatial_probe(delta[0]!=0||delta[1]!=0);
          Point q{p[0]+delta[0],p[1]+delta[1]};double t=entry[first]+shift;
          if(!s.accepts(*targets[first],q,t)||s.color_released(*targets[first],t)){robust=false;break;}
          for(const auto &other:s.objects)if((other.kind=="arc"||other.auxiliary)&&other.arc.color!=targets[first]->arc.color&&s.present(other,t)&&!s.color_released(other,t)&&s.accepts(other,q,t)){robust=false;break;}
          if(!robust)break;
        }}
        double distance=compat::hypot(p[0]-original[0],p[1]-original[1]);if(robust&&distance<least){least=distance;point=p;}
      }
      if(!point)continue;
      ++proposals;
      std::array<std::string,2> ids;
      for(int side=0;side<2;++side){ids[side]=plan.at("contacts").at(indices[side]).at("id").get<std::string>()+"-ordered-reentry";
        while(std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==ids[side];}))ids[side]+="-next";
      }
      auto make=[&](std::array<double,4> shifts){
        auto candidate=plan;
        for(int side=0;side<2;++side){
          const auto &c=plan.at("contacts").at(indices[side]);auto prefix=c,suffix=c;double release=up+shifts[side],start=entry[side]+shifts[2+side],ret=start+dwell+phase;
          json a=json::array(),b=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<release)a.push_back(k);
          a.push_back({{"timeMs",release},{"point",at(c,release)}});Point p=side==first?*point:at(c,start);
          b.push_back({{"timeMs",start},{"point",p}});b.push_back({{"timeMs",start+dwell},{"point",p}});b.push_back({{"timeMs",ret},{"point",at(c,ret)}});
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)b.push_back(k);
          prefix["path"]=std::move(a);prefix["endMs"]=release;prefix["method"]="gray-release-prefix";
          suffix["path"]=std::move(b);suffix["startMs"]=start;suffix["id"]=ids[side];suffix["pressSource"]=nullptr;suffix["method"]="ordered-color-reentry";suffix["sources"]=json::array();
          for(const auto &id:c.at("sources")){auto found=objects.find(id);if(found!=objects.end()&&found->second->kind!="tap"&&found->second->kind!="sky")suffix["sources"].push_back(id);}
          candidate["contacts"][indices[side]]=std::move(prefix);candidate["contacts"].push_back(std::move(suffix));
        }
        return candidate;
      };
      auto candidate=make({0,0,0,0});candidate["report"]=check(s,candidate);const auto &nominal=candidate.at("report");auto nominal_hits=hits(nominal);
      std::size_t ambiguities=nominal.at("timelineAudit").at("ambiguities").size();
      auto valid=[&](const json &r,const std::array<double,4> &shifts){
        if(ambiguities>=old_ambiguities||r.at("timelineAudit").at("ambiguities").size()>ambiguities||r.at("issues").size()>old.at("issues").size()||
           !includes(hits(r),old_hits)||!includes(hits(r),nominal_hits)||!includes(old_risks,risks(r))||!includes(old_issues,issues(r))||
           r.at("physicalContactPeak").get<int>()>old.at("physicalContactPeak").get<int>())return false;
        for(int side=0;side<2;++side){bool acquired=false;double start=entry[side]+shifts[2+side];
          for(const auto &e:r.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"&&e.at("contact")==ids[side]&&e.at("color")==targets[side]->arc.color&&e.at("timeMs").get<double>()>=start-eps&&e.at("timeMs").get<double>()<=start+dwell+eps)acquired=true;
          if(!acquired)return false;
        }
        return true;
      };
      json witness={{"eventMs",time},{"sources",event.at("sources")},{"contacts",json::array({plan.at("contacts").at(indices[0]).at("id"),plan.at("contacts").at(indices[1]).at("id")})},
        {"releaseMs",up},{"entriesMs",entry},{"firstSource",targets[first]->id},{"exclusivePoint",*point},{"ambiguitiesBefore",old_ambiguities},{"ambiguitiesAfter",ambiguities},
        {"allContactsBaseIndices",!boundary.hasExtras},{"phaseVariants",json::array()}};
      bool robust=valid(nominal,{0,0,0,0})&&preserves_extra_boundary(s,boundary,candidate,nominal);
      if(robust&&repair_outer_gate())for(int variant=0;variant<81;++variant){std::array<double,4> shifts{};OuterNominalReplay outer_probe(variant!=40);int code=variant;for(auto &shift:shifts){shift=(code%3-1)*phase;code/=3;}
        auto changed=make(shifts);auto r=check(s,changed);bool passed=valid(r,shifts)&&preserves_extra_boundary(s,boundary,changed,r);
        witness["phaseVariants"].push_back({{"shiftsMs",shifts},{"hits",r.at("judgmentHits").size()},{"errors",r.at("issues").size()},{"risks",r.at("warnings").size()},
          {"ambiguities",r.at("timelineAudit").at("ambiguities").size()},{"preservesLedgerMarginsAndAcquisition",passed}});
        if(!passed){robust=false;break;}
      }
      witness["status"]=robust?"replay-admissible":"rejected";audit.push_back(std::move(witness));
      if(robust)return candidate;
    }
  }
  return std::nullopt;
}
}
