#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/reentry.hpp"
#include "arcaea/execution/recovery.hpp"
#include "arcaea/execution/roles.hpp"
#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <iterator>
#include <chrono>
#include <functional>

namespace arcaea::schedule {
json BuildCertifiedContinuousPortfolio(const judgment::Source &,const json &,const Necessity &);
namespace {
using judgment::Point;
constexpr double eps=1e-7;
Point at(const json &c,double t){
  const auto &path=c.at("path");auto next=std::upper_bound(path.begin(),path.end(),t,[](double time,const json &k){return time<k.at("timeMs").get<double>();});
  if(next==path.begin())return path.front().at("point").get<Point>();
  if(next==path.end())return path.back().at("point").get<Point>();
  auto previous=std::prev(next);double a=previous->at("timeMs"),b=next->at("timeMs"),r=(t-a)/(b-a);
  auto p=previous->at("point").get<Point>(),q=next->at("point").get<Point>();return {p[0]+r*(q[0]-p[0]),p[1]+r*(q[1]-p[1])};
}
void knot(json &path,double time,Point p){
  if(!path.empty()&&std::abs(path.back().at("timeMs").get<double>()-time)<eps){path.back()={{"timeMs",time},{"point",p}};return;}
  path.push_back({{"timeMs",time},{"point",p}});
}
std::set<std::string> hit_ids(const json &report){std::set<std::string> out;for(const auto &h:report.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
std::set<std::string> fragile(const json &report){std::set<std::string> out;for(const auto &w:report.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;}
// Balance the old control window against the next real down's independent
// +/-5 ms clock. The release itself is checked at +/-phase by full replay.
std::vector<double> release_centres(const judgment::Source &s,const json &report,const json &c,double t,double phase){
  double balanced=t-40;
  for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id"))
    for(const auto &tick:s.ticks)if(tick.id==h.at("judgment"))
      for(auto w:tick.contact_windows)if(w[0]<=t-40&&w[1]>=t-40)
        balanced=std::max(balanced,w[0]+2*phase+1);
  std::vector<double> out;
  if(balanced<t-phase-5-eps&&balanced>c.at("startMs").get<double>()+8)out.push_back(balanced);
  for(double u:{t-26,t-40,t-48})if(u<t-phase-5-eps&&u>c.at("startMs").get<double>()+8&&std::find(out.begin(),out.end(),u)==out.end())out.push_back(u);
  return out;
}
std::set<std::string> structural(const json &report){
  std::set<std::string> out;
  for(const auto &e:report.at("issues"))if(e.at("rule")!="E001"&&e.at("rule")!="E006")out.insert(e.at("rule").get<std::string>()+e.at("sources").dump());
  return out;
}
bool preserves_inputs_and_constraints(const json &old,const json &r){
  auto inputs=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(e.at("source"));return out;};
  auto issues=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("issues"))out.insert(e.at("rule").dump()+e.at("sources").dump());return out;};
  auto amb=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("ambiguities"))out.insert(json{{"kind",e.at("kind")},{"timeMs",e.at("timeMs")},{"source",e.value("source",json(nullptr))},{"sources",e.value("sources",json::array())}}.dump());return out;};
  auto contains=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  return contains(inputs(r),inputs(old))&&contains(issues(old),issues(r))&&contains(amb(old),amb(r));
}
// Admission compares actual full replay ledgers, independent of source declarations.
bool strict_progress(const json &old,const json &r,const std::set<std::string> &nominal){
  auto rows=[](const json &r,const char *field){std::set<std::string> out;for(const auto &e:r.at(field))out.insert(e.at("rule").get<std::string>()+e.at("sources").dump());return out;};
  auto amb=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("ambiguities"))out.insert(json{{"kind",e.at("kind")},{"timeMs",e.at("timeMs")},{"source",e.value("source",json(nullptr))},{"sources",e.value("sources",json::array())}}.dump());return out;};
  auto includes=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  auto inputs=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(e.at("source"));return out;};
  return includes(inputs(r),inputs(old))&&includes(hit_ids(r),hit_ids(old))&&includes(hit_ids(r),nominal)&&includes(fragile(old),fragile(r))&&
    includes(rows(old,"issues"),rows(r,"issues"))&&includes(amb(old),amb(r))&&
    r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&
    r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size()<old.at("issues").size()+old.at("timelineAudit").at("ambiguities").size();
}
// Resolve an acquisition tie against each competing route. The old absolute
// route resumes after the crossing; every proposal retains the full ledgers.
std::optional<json> exclusive_ambiguity_episode(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);
  if(!boundary.supported||!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  for(const auto &e:old.at("timelineAudit").at("ambiguities"))if(e.contains("contact")&&e.contains("sources")){
    double lo=e.at("timeMs"),hi=lo;std::vector<const judgment::Object*> targets;
    for(const auto &id:e.at("sources"))for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id==id){targets.push_back(&o);lo=std::min(lo,o.time);hi=std::max(hi,o.end);}}
    bool reacquisition=false;
    for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="proximity-release"&&d.value("contact",json(nullptr))==e.at("contact")&&d.at("timeMs").get<double>()>=lo-phase&&d.at("timeMs").get<double>()<=e.at("timeMs").get<double>())reacquisition=true;
    if(!reacquisition)continue;
    for(auto o:targets)for(Point delta:std::array<Point,5>{{{-.18,0},{.18,0},{0,0},{0,.22},{0,-.22}}}){
      auto make=[&](double a,double b){auto out=plan;for(auto &c:out["contacts"])if(c.at("id")==e.at("contact")){
        auto original=c;double left=std::max(lo-2*phase+a,c.at("startMs").get<double>()+9),right=std::min(hi+b,c.at("endMs").get<double>()-4);if(left>=right)return json(nullptr);json path=json::array();
        for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<left-1)path.push_back(k);knot(path,left-1,at(original,left-1));
        for(double t=left;;t=std::min(right,t+4)){auto q=s.target(*o,std::clamp(t,o->time,o->end));q[0]+=delta[0];q[1]+=delta[1];knot(path,t,q);if(t>=right)break;}
        knot(path,right+1,at(original,right+1));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>right+1)path.push_back(k);c["path"]=path;
      }return out;};
      repair_checkpoint();auto c=make(0,0);if(c.is_null())continue;auto r=check(s,c);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false))continue;
      bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);if(v.is_null()){pass=false;break;}auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);phases.push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok}});pass&=ok;}
      if(pass){audit.push_back({{"method","ExclusiveAmbiguityEpisode"},{"phaseVariants",phases},{"status","replay-admissible"}});c["report"]=r;return c;}
    }
  }return {};
}
// Window visits are proposals, never declarations of scoring ownership.
std::optional<json> unified_window_visits(const judgment::Source &s,const json &plan,json &audit,bool short_arc_fallback=false){
  const auto &old=plan.at("report"),&cs=plan.at("contacts");
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  auto base=[](const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";};
  auto visit=[&](json c,double a,double b,Point q,bool poly){
    double start=c.at("startMs"),end=c.at("endMs"),r=poly?8:4;
    a=std::max(a,start+(c.at("pressSource").is_null()?r:8+r));b=std::min(b,end-r-1);
    if(a>=b)return c;double lo=a-r,hi=b+r;Point prev=at(c,lo),next=at(c,hi);json path=json::array();
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo)path.push_back(k);
    knot(path,lo,prev);
    if(poly){knot(path,a-6,{prev[0],1.05});knot(path,a-2,{q[0],1.05});}
    knot(path,a,q);knot(path,b,q);
    if(poly){knot(path,b+2,{q[0],1.05});knot(path,b+6,{next[0],1.05});}
    knot(path,hi,next);for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);
    c["path"]=path;return c;
  };
  int window_proposals=0;
  auto admit=[&](auto make,const char *method,const std::string &id)->std::optional<json>{
    repair_checkpoint();if(++window_proposals>96)return {};auto c=make(0.,0.);if(c.is_null())return {};auto r=check(s,c);auto nominal=hit_ids(r);
    if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false)){
      if(audit.size()<16)audit.push_back({{"method",method},{"source",id},{"status","nominal-rejected"},{"issues",r.at("issues")}});return {};}
    json proof={{"method",method},{"source",id},{"phaseVariants",json::array()}};
    for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){
      repair_checkpoint();auto v=make(a,b);if(v.is_null())return {};auto q=check(s,v);
      bool pass=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);
      proof["phaseVariants"].push_back({{"visitShiftMs",a},{"tailShiftMs",b},{"passed",pass}});
      if(!pass)return {};
    }proof["status"]="replay-admissible";audit.push_back(proof);c["report"]=r;return c;
  };
  std::set<std::string> missing;for(const auto &e:old.at("issues"))if((e.at("rule")=="E001"||e.at("rule")=="E006"||e.at("rule")=="T003")&&!e.at("sources").empty())missing.insert(e.at("sources")[0]);
  // Batch short visits on calendars with enough prefix and tail, then close
  // every same-color short obligation on that calendar in the same transaction.
  if(short_arc_fallback&&missing.size()>=3){
    auto make=[&](double a,double b){auto out=plan;std::map<std::size_t,int> owners;
      for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(!missing.count(o.id)||o.end-o.time>100)continue;
        std::optional<std::size_t> best;double score=-1e99;
        for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];double start=c.at("startMs"),end=c.at("endMs");
          if(!base(c)||start+12>o.time-24||end<o.end)continue;
          double value=std::min(end-o.end,200.)-std::max(0.,o.time-start-500.);
          for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id"))for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source"))value+=s.objects[ai].arc.color==o.arc.color?20:-20;
          if(value>score){score=value;best=i;}
        }if(best)owners[*best]=int(o.arc.color);
      }
      for(auto [i,color]:owners){auto c=cs[i];double start=c.at("startMs"),end=c.at("endMs");
        for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(int(o.arc.color)!=color||o.end-o.time>100||o.time<start+8||o.end>end)continue;
          double lo=std::max(o.time-24+a,start+8),hi=std::min(o.end+24+b,end-1);if(lo<hi)c=visit(c,lo,hi,s.target(o,o.time),false);
        }out["contacts"][i]=c;
      }return out;};
    if(auto fixed=admit(make,"ShortArcCalendarObligationBatch","calendar"))return fixed;
  }
  // A constant high platform is derived from the common margin-inset rectangle
  // of a connected temporal cluster of short arcs, then checked by native replay.
  if(!short_arc_fallback)for(int color:{0,1}){
    std::vector<const judgment::Object*> cluster;
    auto platform=[&]()->std::optional<json>{
      if(cluster.size()<4||std::none_of(cluster.begin(),cluster.end(),[&](auto o){return missing.count(o->id);}))return {};
      double a=cluster.front()->time-24,end=cluster.back()->end,lx=-1e9,hx=1e9,ly=-1e9,hy=1e9;
      for(auto o:cluster)for(auto n:o->successors)if(s.objects[n].kind=="arc"&&s.objects[n].arc.color==o->arc.color&&s.objects[n].end<a+1100)end=std::max(end,s.objects[n].end);
      double inset=1-judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
      for(auto o:cluster)for(double t:{(o->time+o->end)/2}){auto q=s.target(*o,t);lx=std::max(lx,q[0]-inset*1.9/8.5);hx=std::min(hx,q[0]+inset*1.9/8.5);ly=std::max(ly,q[1]-inset*2.5/8.5);if(q[1]+2.5/8.5<5.5/8.5||q[1]>5.5/8.5)hy=std::min(hy,q[1]+inset*2.5/8.5);}
      std::vector<double> centers;for(auto o:cluster)centers.push_back(s.target(*o,(o->time+o->end)/2)[0]);std::sort(centers.begin(),centers.end());
      if(lx>hx||ly>hy)return {};Point q{std::clamp(centers[centers.size()/2],lx,hx),hy>1e8?std::max(ly,5.5/8.5):(ly+hy)/2};
      // Rebuild both color calendars as one transaction. A real down before
      // the platform remains the owner identity; late continuations may move
      // backwards to the platform entrance, but no real down is swallowed.
      std::vector<const judgment::Object*> opposite;
      for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color!=color&&o.end-o.time<=80&&o.time>=cluster.front()->time-2&&o.time<=cluster.back()->end+2)opposite.push_back(&o);}
      if(opposite.size()>=4){
        double ox0=-1e9,ox1=1e9,oy0=-1e9,oy1=1e9;std::vector<double> xs;
        for(auto o:opposite){auto p=s.target(*o,(o->time+o->end)/2);xs.push_back(p[0]);ox0=std::max(ox0,p[0]-inset*1.9/8.5);ox1=std::min(ox1,p[0]+inset*1.9/8.5);oy0=std::max(oy0,p[1]-inset*2.5/8.5);if(p[1]+2.5/8.5<5.5/8.5||p[1]>5.5/8.5)oy1=std::min(oy1,p[1]+inset*2.5/8.5);}
        std::sort(xs.begin(),xs.end());
        if(ox0<=ox1&&oy0<=oy1){Point oq{std::clamp(xs[xs.size()/2],ox0,ox1),oy1>1e8?std::max(oy0,5.5/8.5):(oy0+oy1)/2};
          for(int assignment:{0,1})for(double offset:{-1.,80.,100.,140.}){
            auto make=[&](double shift,double tail){auto out=plan;std::set<std::string> erased;json additions=json::array();
              for(int side=0;side<2;++side){std::string finger=(side^assignment)?"R.index":"L.index";Point point=side?oq:q;
                double stop=end+2*phase+tail,begin=a;std::vector<const json*> members;
                for(const auto &c:cs)if(c.at("finger")==finger&&c.at("startMs").get<double>()<stop&&c.at("endMs").get<double>()>begin-200)members.push_back(&c);
                if(members.empty())return json(nullptr);std::sort(members.begin(),members.end(),[](auto l,auto r){return l->at("startMs").template get<double>()<r->at("startMs").template get<double>();});
                auto joined=*members.front();int downs=0;
                for(auto c:members){if(!c->at("pressSource").is_null()){++downs;if(c->at("startMs").get<double>()+8>begin)return json(nullptr);joined=*c;}stop=std::max(stop,c->at("endMs").get<double>()+tail);erased.insert(c->at("id"));}
                if(downs>1)return json(nullptr);double start=std::min(begin,joined.at("startMs").get<double>());json path=json::array();
                if(!joined.at("pressSource").is_null()){start=joined.at("startMs");for(const auto &k:joined.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);}
                knot(path,begin,point);knot(path,stop,point);joined["startMs"]=start;joined["endMs"]=stop;joined["path"]=path;
                for(auto hi:s.hold_objects){const auto &h=s.objects[hi];if(h.end<begin||h.time>stop)continue;bool duty=false;
                  for(const auto &hit:old.at("judgmentHits"))if(hit.at("source")==h.id)for(auto c:members)if(hit.at("contact")==c->at("id"))duty=true;
                  if(!duty)continue;
                  if(offset<0){double first=cluster.back()->end+phase-4+shift,step=h.ticks.size()>1?s.ticks[h.ticks[1]].time-s.ticks[h.ticks[0]].time:150.;joined=visit(joined,first,first+2*phase+10,h.point,false);joined=visit(joined,first+step-phase,first+step+3*phase+10,h.point,false);}
                  else for(auto ti:h.ticks){double v=s.ticks[ti].time+offset+shift;if(v-25>begin&&v+30<stop)joined=visit(joined,v-25,v+25,h.point,false);}
                }additions.push_back(joined);
              }
              json contacts=json::array();for(const auto &c:cs)if(!erased.count(c.at("id")))contacts.push_back(c);for(const auto &c:additions)contacts.push_back(c);out["contacts"]=contacts;return out;};
            if(auto fixed=admit(make,"PairedConstantRegionPredecessorFusion",cluster.front()->id))return fixed;
          }
        }
      }
      for(const auto &anchor:cs){if(!base(anchor)||anchor.at("startMs").get<double>()>end+200||anchor.at("endMs").get<double>()<a-200)continue;
        bool owner=false;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==anchor.at("id"))for(auto o:cluster)if(h.at("source")==o->id)owner=true;
        if(!owner){bool arcDuty=false;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==anchor.at("id"))for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source"))arcDuty=true;if(arcDuty)continue;}
        for(double offset:{-1.,140.,280.,80.,100.}){
          auto make=[&](double shift,double tail){auto out=plan;json joined=anchor;std::set<std::string> erased;double begin=a,stop=std::max(end,anchor.at("endMs").get<double>())+tail;
            for(const auto &c:cs)if(c.at("finger")==anchor.at("finger")&&c.at("startMs").get<double>()<stop&&c.at("endMs").get<double>()>begin){
              if(!c.at("pressSource").is_null()){if(c.at("startMs").get<double>()+8>begin)return json(nullptr);if(c.at("startMs").get<double>()<joined.at("startMs").get<double>())joined=c;}
              erased.insert(c.at("id"));}
            json path=json::array();double start=std::min(begin,joined.at("startMs").get<double>());
            if(!joined.at("pressSource").is_null()){start=joined.at("startMs");for(const auto &k:joined.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);}
            knot(path,begin,q);knot(path,stop,q);joined["startMs"]=start;joined["endMs"]=stop;joined["path"]=path;
            for(auto hi:s.hold_objects){const auto &h=s.objects[hi];if(h.end<begin||h.time>stop)continue;bool duty=false;
              for(const auto &hit:old.at("judgmentHits"))if(hit.at("source")==h.id&&erased.count(hit.at("contact")))duty=true;
              if(duty&&offset<0){double first=cluster.back()->end+phase-4+shift,step=h.ticks.size()>1?s.ticks[h.ticks[1]].time-s.ticks[h.ticks[0]].time:150.;
                joined=visit(joined,first,first+2*phase+10,h.point,false);
                joined=visit(joined,first+step-phase,first+step+3*phase+10,h.point,false);
              }
              if(duty&&offset>=0)for(auto ti:h.ticks){double v=s.ticks[ti].time+offset+shift;if(v-25>begin&&v+30<stop)joined=visit(joined,v-25,v+25,h.point,false);}}
            json contacts=json::array();for(const auto &c:cs)if(!erased.count(c.at("id")))contacts.push_back(c);contacts.push_back(joined);out["contacts"]=contacts;return out;};
          if(auto fixed=admit(make,"ConstantRegionHoldOscillation",cluster.front()->id))return fixed;
        }
      }return {};
    };
    for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color!=color||o.end-o.time>80)continue;
      if(!cluster.empty()&&o.time-cluster.back()->end>180){if(auto fixed=platform())return fixed;cluster.clear();}cluster.push_back(&o);}
    if(auto fixed=platform())return fixed;
  }
  // Schedule all short-Arc visits of a discrete carrier together. A carrier
  // may need several disconnected same-color objects before it can release;
  // geometric successor edges alone do not express that calendar.
  if(missing.size()>=3){
    std::map<std::size_t,std::vector<const judgment::Object*>> calendar;
    for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.end-o.time>80)continue;
      std::optional<std::size_t> chosen;double best_score=-1e99;
      for(std::size_t ci=0;ci<cs.size();++ci){const auto &c=cs[ci];if(!base(c)||c.at("startMs").get<double>()+12>o.time-4||c.at("endMs").get<double>()<o.end-4)continue;
        double score=-1e99;
        for(const auto &id:c.at("sources"))for(auto ai:s.arc_objects){const auto &a=s.objects[ai];
          if(a.id==id&&a.arc.color==o.arc.color&&a.end-a.time>80&&a.time<=o.time&&a.end>=c.at("startMs").get<double>())score=std::max(score,a.end-a.time);
        }
        if(score>best_score){chosen=ci;best_score=score;}
      }
      if(chosen)calendar[*chosen].push_back(&o);
    }
    bool relevant=false;for(const auto &[ci,duties]:calendar)for(auto o:duties)if(missing.count(o->id))relevant=true;
    if(relevant){
      auto make=[&](double shift,double tail){auto out=plan;
        for(const auto &[ci,duties]:calendar){bool needed=false;for(auto o:duties)if(missing.count(o->id))needed=true;if(!needed)continue;
          auto c=cs[ci];for(auto o:duties){double a=std::max(o->time-24+shift,c.at("startMs").get<double>()+12),b=std::min(o->end+24+tail,c.at("endMs").get<double>()-1);if(a>=b)continue;
            c=visit(c,a,b,s.target(*o,(a+b)/2),false);json path=json::array();
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<a)path.push_back(k);
            for(double t=a;t<b;t+=4)knot(path,t,s.target(*o,t));knot(path,b,s.target(*o,b));
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>b)path.push_back(k);c["path"]=path;
          }out["contacts"][ci]=c;
        }return out;};
      if(auto fixed=admit(make,"DiscreteCarrierShortArcCalendar",*missing.begin()))return fixed;
    }
  }
  // Close a temporal obligation group across the actual color owners, including
  // already-hit duties on the peer. Geometry successors alone are incomplete.
  if(missing.size()>=3)for(auto focus:s.arc_objects){const auto &seed=s.objects[focus];if(!missing.count(seed.id))continue;
    for(int mode:{0,1})for(double offset:{80.,100.,70.}){
      auto make=[&](double shift,double tail){auto out=plan;std::map<std::size_t,std::set<std::size_t>> duties;
        for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];if(o.kind!="arc"||o.end<seed.time-1000||o.time>seed.end+1000)continue;
          for(std::size_t ci=0;ci<cs.size();++ci){const auto &c=cs[ci];if(!base(c)||c.at("startMs").get<double>()>o.end||c.at("endMs").get<double>()<o.time)continue;
            bool own=false;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("source")==o.id)own=true;
            if(!own&&missing.count(o.id)){int color=-1;double last=-1e100;
              for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id")&&d.at("timeMs").get<double>()<=o.time+100&&d.at("timeMs").get<double>()>last){color=d.at("color");last=d.at("timeMs");}
              own=color==int(o.arc.color);
            }
            if(own)duties[ci].insert(oi);
          }
        }
        for(const auto &[ci,objects]:duties){auto c=cs[ci];for(auto oi:objects){const auto &o=s.objects[oi];
            if(mode==0&&o.end-o.time<=500){double a=std::max(o.time-24+shift,c.at("startMs").get<double>()+12),b=std::min(o.end+24+tail,c.at("endMs").get<double>()-5);if(a>=b)continue;
              c=visit(c,a,b,s.target(o,(a+b)/2),false);json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<a)path.push_back(k);for(double t=a;t<b;t+=4)knot(path,t,s.target(o,t));knot(path,b,s.target(o,b));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>b)path.push_back(k);c["path"]=path;
            }else for(auto ti:o.ticks){double t=s.ticks[ti].time+offset+shift;if(t-45<c.at("startMs").get<double>()+12||t+45>c.at("endMs").get<double>()-5)continue;c=visit(c,t-45,t+45,s.target(o,t),false);}
          }out["contacts"][ci]=c;
        }return out;};
      if(auto fixed=admit(make,"ActualOwnerObligationClosure",seed.id))return fixed;
    }
  }
  std::map<std::string,int> missing_count;for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"&&!e.at("sources").empty())++missing_count[e.at("sources")[0].get<std::string>()];
  std::vector<std::size_t> order;for(std::size_t i=0;i<s.objects.size();++i)if(missing.count(s.objects[i].id))order.push_back(i);
  std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){return missing_count[s.objects[a].id]>missing_count[s.objects[b].id];});
  for(auto oi:order){if(window_proposals>=96)break;const auto &o=s.objects[oi];if(o.kind!="arc"&&o.kind!="hold")continue;
    std::vector<const judgment::Object*> chain{&o};if(o.kind=="arc")for(std::size_t k=0;k<chain.size();++k)for(auto n:chain[k]->successors){auto p=&s.objects[n];if(p->kind=="arc"&&p->arc.color==o.arc.color&&std::find(chain.begin(),chain.end(),p)==chain.end())chain.push_back(p);}
    std::vector<std::size_t> candidates;for(std::size_t i=0;i<cs.size();++i)if(base(cs[i])&&cs[i].at("startMs").get<double>()<o.end+100&&cs[i].at("endMs").get<double>()>o.time-200)candidates.push_back(i);
    auto score=[&](std::size_t i){int n=0;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==cs[i].at("id")){if(h.at("source")==o.id)n+=100;for(const auto &p:s.objects)if(p.id==h.at("source")&&p.kind=="arc"&&o.kind=="arc"&&p.arc.color==o.arc.color)n+=10;}return n;};
    std::stable_sort(candidates.begin(),candidates.end(),[&](auto a,auto b){return score(a)>score(b);});
    // Score orders owners; it must not remove replay-certified owners.
    for(auto i:candidates)for(int mode:{-1,0,1})for(double offset:{80.,100.,70.,140.})for(int sparse:{0,1}){
      if(short_arc_fallback&&mode!=-1)continue;
      if(mode==-1&&(!short_arc_fallback||o.kind!="arc"||o.end-o.time>500||offset!=80.))continue;
      repair_checkpoint();double width=mode==1?36:50;bool poly=mode==1;int stride=1;
      if(o.kind=="hold"&&o.ticks.size()>1&&s.ticks[o.ticks[1]].time-s.ticks[o.ticks[0]].time<width+8)stride=2;
      if(sparse&&o.kind=="hold"&&o.ticks.size()>1){bool covers=true;
        for(std::size_t j=1;j<o.ticks.size();j+=2){double v=s.ticks[o.ticks[j-1]].time+offset;
          bool found=false;for(auto w:s.ticks[o.ticks[j]].contact_windows)if(v-width/2+phase<=w[1]&&v+width/2-phase>=w[0])found=true;
          if(!found)covers=false;}if(covers)stride=2;
      }
      auto make=[&](double shift,double tail){auto out=plan;auto c=cs[i];double end=c.at("endMs"),wanted=end;
        if(c.at("pressSource").is_null()&&!o.ticks.empty()&&o.time<c.at("startMs").get<double>()){
          double old_start=c.at("startMs"),begin=std::min(old_start,s.ticks[o.ticks.front()].time+offset-width/2-phase+tail);
          for(const auto &prev:cs)if(prev.at("id")!=c.at("id")&&prev.at("finger")==c.at("finger")&&prev.at("endMs").get<double>()<=old_start)begin=std::max(begin,prev.at("endMs").get<double>()+phase+8);
          if(begin<old_start){json path=json::array();knot(path,begin,s.target(o,std::clamp(begin,o.time,o.end)));for(const auto &k:c.at("path"))path.push_back(k);c["path"]=path;c["startMs"]=begin;}
        }
        for(auto p:chain)if(!p->ticks.empty())wanted=std::max({wanted,p->end+6*phase+tail,s.ticks[p->ticks.back()].time+offset+width/2+32+tail});
        double next=1e100;for(const auto &other:cs)if(other.at("finger")==c.at("finger")&&other.at("id")!=c.at("id")&&!other.at("pressSource").is_null()&&other.at("startMs").get<double>()>=end)next=std::min(next,other.at("startMs").get<double>()-phase-8);
        wanted=std::min(wanted,next);if(wanted>end){auto path=c.at("path");knot(path,wanted,at(c,end));c["endMs"]=wanted;c["path"]=path;}
        if(mode==-1)for(auto p:chain){double a=std::max(p->time-24+shift,c.at("startMs").get<double>()+12),b=std::min(p->end+24+shift,wanted-5);if(a>=b)continue;
          c=visit(c,a,b,s.target(*p,std::clamp((a+b)/2,p->time,p->end)),false);
          json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<a)path.push_back(k);
          for(double t=a;t<b;t+=4)knot(path,t,s.target(*p,std::clamp(t,p->time,p->end)));knot(path,b,s.target(*p,std::clamp(b,p->time,p->end)));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>b)path.push_back(k);c["path"]=path;
        }
        if(mode!=-1)for(auto p:chain)for(std::size_t j=0;j<p->ticks.size();j+=stride){double v=s.ticks[p->ticks[j]].time+offset+shift;
          if(v+width/2+8>=wanted||v-width/2<c.at("startMs").get<double>()+8)continue;
          c=visit(c,v-width/2,v+width/2,s.target(*p,std::clamp(v,p->time,p->end)),poly);}
        out["contacts"][i]=c;json contacts=json::array();for(std::size_t j=0;j<cs.size();++j){const auto &other=cs[j];
          if(j!=i&&other.at("finger")==c.at("finger")&&other.at("pressSource").is_null()&&other.at("startMs").get<double>()>=end&&other.at("endMs").get<double>()<=wanted)continue;
          contacts.push_back(out["contacts"][j]);}out["contacts"]=contacts;return out;};
      if(auto fixed=admit(make,"UnifiedWindowPeriodicVisitsAndPolylineReturn",o.id))return fixed;
    }
  }return {};
}
// Project a whole shared-control episode, including both existing index
// calendars. Real downs are transferred before a continuation is merged.
// Extend the replayed same-color owner and migrate conflicting real downs
// atomically. The certified packet, rather than the old contact declaration,
// supplies auxiliary admission; the complete replay decides acceptance.
// Rebuild incorrect handoffs together with their downstream protection debts.
// IDs and event times come exclusively from replay and Source geometry.
// Fuse a same-color owner with overlapping/adjacent no-down successors, then
// cover the missing Source while retaining its original absolute tail.
// Release the wrong-color ancestor, then repay every displaced continuous
// obligation with a genuine down carrier and a paired finger calendar.
// Exchange a continuous two-color chain, fuse overlapping successors and
// preserve the genuine down calendar across the next protection consumer.
std::optional<json> paired_chain_closure(const judgment::Source &s,const json &plan,json &audit){
 const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 for(const auto &e:old.at("issues"))if(e.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=e.at("sources")[0])continue;
 double lo=target.time,hi=target.end;for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006")for(auto aj:s.arc_objects){const auto &o=s.objects[aj];if(o.id==issue.at("sources")[0]&&o.arc.color==target.arc.color&&o.time>=target.time&&o.time<target.end+judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())hi=std::max(hi,o.end);}

 for(const auto &carrier:plan.at("contacts")){if(carrier.at("finger")!="L.index"&&carrier.at("finger")!="R.index")continue;if(carrier.at("startMs").get<double>()>=lo||carrier.at("endMs").get<double>()<hi)continue;
 for(const auto &fragment:plan.at("contacts")){if(fragment.at("finger")==carrier.at("finger")||!fragment.at("pressSource").is_null()||fragment.at("startMs").get<double>()<carrier.at("startMs").get<double>()||fragment.at("endMs").get<double>()>=hi)continue;
 const json *predecessor=nullptr,*successor=nullptr;for(const auto &c:plan.at("contacts")){if(c.at("finger")==fragment.at("finger")&&std::abs(c.at("endMs").get<double>()-fragment.at("startMs").get<double>())<2)predecessor=&c;if(c.at("finger")==carrier.at("finger")&&c.at("pressSource").is_null()&&c.at("startMs").get<double>()>carrier.at("endMs").get<double>()&&c.at("startMs").get<double>()<carrier.at("endMs").get<double>()+judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>()&&(!successor||c.at("startMs").get<double>()<successor->at("startMs").get<double>()))successor=&c;}if(!predecessor||!successor)continue;
 auto make=[&](double a,double b){auto out=plan;auto left=carrier,right=*predecessor;double begin=fragment.at("startMs").get<double>()+2.5*phase-1;
 auto overlay=[&](json &c,double start,double end,const std::function<Point(double)> &f){start=std::max(start,c.at("startMs").get<double>());end=std::min(end,c.at("endMs").get<double>());if(start>=end)return;auto original=c;json p=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<start-1)p.push_back(k);if(start>c.at("startMs").get<double>())knot(p,start-1,at(c,start-1));knot(p,start,f(start));for(double t=std::ceil(start/4)*4;t<end;t+=4)if(t>start)knot(p,t,f(t));knot(p,end,f(end));if(end<c.at("endMs").get<double>())knot(p,end+1,at(original,end+1));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>end+1)p.push_back(k);c["path"]=p;};
 auto chain=[&](int color,double t){const judgment::Object *o=nullptr;for(auto aj:s.arc_objects){const auto &v=s.objects[aj];if(!v.auxiliary&&int(v.arc.color)==color&&v.time<=t&&v.end>=t&&(!o||v.time>o->time))o=&v;}return o?s.target(*o,t):s.target(target,t);};
 right["endMs"]=fragment.at("endMs").get<double>()+b;for(const auto &k:fragment.at("path"))if(k.at("timeMs").get<double>()>right.at("path").back().at("timeMs").get<double>()&&k.at("timeMs").get<double>()<right.at("endMs").get<double>())right["path"].push_back(k);knot(right["path"],right.at("endMs"),at(fragment,fragment.at("endMs")));
 overlay(right,fragment.at("startMs"),begin,[&](double){return Point{1.25,0};});overlay(right,begin,fragment.at("endMs"),[&](double t){return chain(1-int(target.arc.color),t);});overlay(left,begin,hi,[&](double t){return chain(int(target.arc.color),t);});
 const judgment::Object *next=nullptr;for(auto aj:s.arc_objects){const auto &o=s.objects[aj];if(!o.auxiliary&&o.arc.color!=target.arc.color&&o.time>=hi&&(!next||o.time<next->time))next=&o;}if(next)overlay(left,next->time+1.6*phase,next->time+6.6*phase,[&](double t){auto p=s.target(*next,t);p[0]-=.18;p[1]=5.5/8.5;return p;});
 double end=left.at("endMs"),seam=successor->at("startMs");knot(left["path"],end+4.5*phase,at(left,end));knot(left["path"],seam-2*phase,at(*successor,seam));for(const auto &k:successor->at("path"))left["path"].push_back(k);left["endMs"]=successor->at("endMs").get<double>()+a;auto original=left;json path=json::array();for(const auto &k:left.at("path"))if(k.at("timeMs").get<double>()<left.at("endMs").get<double>())path.push_back(k);knot(path,left.at("endMs"),at(original,left.at("endMs")));left["path"]=path;
 json cal=json::array();for(auto c:out["contacts"]){if(c.at("id")==fragment.at("id")||c.at("id")==successor->at("id"))continue;if(c.at("id")==left.at("id"))c=left;else if(c.at("id")==right.at("id"))c=right;else if(c.at("finger")==left.at("finger")&&c.at("startMs").get<double>()>=end&&c.at("startMs").get<double>()<seam)c["finger"]=right.at("finger");cal.push_back(c);}out["contacts"]=cal;return out;};
 repair_checkpoint();auto c=make(0,0);auto r=check(s,c);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false)){audit.push_back({{"method","PairedChainClosure"},{"status","nominal-rejected"},{"issues",r.at("issues")},{"warnings",r.at("warnings")},{"ambiguities",r.at("timelineAudit").at("ambiguities")}});continue;}bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"ownerReleaseShiftMs",a},{"peerReleaseShiftMs",b},{"passed",ok}});}audit.push_back({{"method","PairedChainClosure"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){c["report"]=r;return c;}
 }
 }
 }return {};
}

std::optional<json> ancestor_packet_closure(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  auto crop=[&](json c,double a,double b){auto original=c;json path=json::array();knot(path,a,at(original,a));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);knot(path,b,at(original,b));c["path"]=path;c["startMs"]=a;c["endMs"]=b;return c;};
  struct Split{std::string id;const judgment::Object *o;};std::vector<Split> splits;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id!=e.at("sources")[0])continue;for(const auto &c:plan.at("contacts")){
    if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;if(c.at("startMs").get<double>()>=o.time-4*phase||c.at("endMs").get<double>()<o.end)continue;int color=-1;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id")&&d.at("timeMs").get<double>()<=o.time)color=d.at("color");if(color>=0&&color!=int(o.arc.color))splits.push_back({c.at("id"),&o});}}
  if(splits.empty())return {};
  auto make=[&](double release_shift,double owner_shift){auto out=plan;
    for(auto split:splits){auto &cal=out["contacts"];auto it=std::find_if(cal.begin(),cal.end(),[&](const json &c){return c.at("id")==split.id;});if(it==cal.end())return json(nullptr);auto original=*it;double cut=split.o->time-3*phase-8+release_shift,entry=cut+2*phase;*it=crop(original,original.at("startMs"),cut);auto tail=crop(original,entry,original.at("endMs"));tail["id"]=split.id+"/ancestor-reentry";tail["pressSource"]=nullptr;tail["path"]=json::array();knot(tail["path"],entry,s.target(*split.o,entry));knot(tail["path"],tail.at("endMs"),s.target(*split.o,split.o->end));cal.push_back(tail);}
    for(int step=0;step<8;++step){repair_checkpoint();auto r=check(s,out);auto hits=hit_ids(r);const judgment::Object *missing=nullptr;for(const auto &h:old.at("judgmentHits"))if(!hits.count(h.at("judgment")))for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source")){missing=&s.objects[ai];break;}if(!missing)break;
      // Trace the complete connected same-color chain, in both directions.
      double lo=missing->time,hi=missing->end;bool changed=true;while(changed){changed=false;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.auxiliary||o.arc.color!=missing->arc.color||o.end<lo-2||o.time>hi+2)continue;if(o.time<lo){lo=o.time;changed=true;}if(o.end>hi){hi=o.end;changed=true;}}}
      auto &cal=out["contacts"];std::optional<std::size_t> chosen;for(std::size_t i=0;i<cal.size();++i){const auto &c=cal[i];if(c.at("pressSource").is_null()||std::abs(c.at("startMs").get<double>()-lo)>phase||c.at("endMs").get<double>()-c.at("startMs").get<double>()>2*phase)continue;if(c.at("finger")=="L.index"||c.at("finger")=="R.index")chosen=i;}if(!chosen)return json(nullptr);
      auto owner=cal[*chosen];std::string finger=owner.at("finger"),peer=finger=="L.index"?"R.index":"L.index";double start=owner.at("startMs"),stop=hi+2*phase+owner_shift;owner=crop(owner,start,stop);
      for(auto &q:cal)if(q.at("id")!=owner.at("id")&&q.at("startMs").get<double>()>=start&&q.at("startMs").get<double>()<stop){
        if(q.at("finger")==peer&&q.at("startMs").get<double>()<lo+8*phase&&q.at("endMs").get<double>()>lo+8*phase){q=crop(q,q.at("startMs"),q.at("startMs").get<double>()+8);}
        else if(q.at("finger")==finger)q["finger"]=peer;
      }
      for(auto split:splits){std::string assigned;for(const auto &q:cal)if(q.at("id")==split.id)assigned=q.at("finger");for(auto &q:cal)if(q.at("id")==split.id+"/ancestor-reentry")q["finger"]=assigned;}
      // A migrated long carrier can displace a later down beyond stop.
      for(std::size_t i=0;i<cal.size();++i)for(std::size_t k=i+1;k<cal.size();++k){auto &a=cal[i],&b=cal[k];if(a.at("finger")!=peer||b.at("finger")!=peer)continue;double as=a.at("startMs"),bs=b.at("startMs");if(as<bs&&a.at("endMs").get<double>()>bs&&bs>=stop)b["finger"]=finger;else if(bs<as&&b.at("endMs").get<double>()>as&&as>=stop)a["finger"]=finger;}
      json path=json::array();for(const auto &k:owner.at("path"))if(k.at("timeMs").get<double>()<=start+8)path.push_back(k);
      for(double t=lo+2*phase;t<hi;t+=4){const judgment::Object *target=nullptr;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!o.auxiliary&&o.arc.color==missing->arc.color&&o.time<=t&&o.end>=t&&(!target||o.time>target->time))target=&o;}if(target)knot(path,t,s.target(*target,t));}
      knot(path,hi,s.target(*missing,hi));knot(path,stop,s.target(*missing,hi));owner["path"]=path;cal[*chosen]=owner;
    }
    // Reentry tails must leave travel time before the next genuine down.
    // A touching endpoint is not a valid displaced transfer.
    for(auto &tail:out["contacts"])if(tail.at("pressSource").is_null()){
      bool reentry=false;for(auto split:splits)if(tail.at("id")==split.id+"/ancestor-reentry")reentry=true;
      if(!reentry)continue;double stop=tail.at("endMs");
      for(const auto &next:out.at("contacts"))if(next.at("id")!=tail.at("id")&&next.at("finger")==tail.at("finger")&&next.at("startMs").get<double>()>tail.at("startMs").get<double>()&&next.at("startMs").get<double>()<=stop+phase)
        stop=std::min(stop,next.at("startMs").get<double>()-phase-8);
      if(stop>tail.at("startMs").get<double>())tail=crop(tail,tail.at("startMs"),stop);
    }return out;};
  repair_checkpoint();auto c=make(0,0);if(c.is_null())return {};auto r=check(s,c);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false)){audit.push_back({{"method","AncestorPacketClosure"},{"status","nominal-rejected"},{"issues",r.at("issues")}});return {};}
  bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);if(v.is_null()){pass=false;break;}auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"ancestorReleaseShiftMs",a},{"ownerReleaseShiftMs",b},{"passed",ok}});}audit.push_back({{"method","AncestorPacketClosure"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){c["report"]=r;return c;}return {};
}

std::optional<json> overlapping_owner_continuation(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id!=issue.at("sources")[0])continue;
    for(const auto &owner:plan.at("contacts")){
      if(owner.at("finger")!="L.index"&&owner.at("finger")!="R.index")continue;double end=owner.at("endMs"),start=owner.at("startMs");if(start>=o.end||end<o.time-2*phase)continue;
      int color=-1;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==owner.at("id")&&d.at("timeMs").get<double>()<=o.end)color=d.at("color");if(color!=int(o.arc.color))continue;
      auto make=[&](double a,double b){auto out=plan;auto c=owner;double stop=std::max(end,o.end+2*phase);std::set<std::string> removed;bool changed=true;
        while(changed){changed=false;for(const auto &q:plan.at("contacts"))if(q.at("id")!=c.at("id")&&!removed.count(q.at("id"))&&q.at("finger")==c.at("finger")&&q.at("startMs").get<double>()>=start&&q.at("startMs").get<double>()<=stop&&q.at("endMs").get<double>()>end){if(!q.at("pressSource").is_null())return json(nullptr);removed.insert(q.at("id"));double seam=std::max(end,q.at("startMs").get<double>());for(const auto &k:q.at("path"))if(k.at("timeMs").get<double>()>c.at("path").back().at("timeMs").get<double>())c["path"].push_back(k);stop=std::max(stop,q.at("endMs").get<double>());changed=true;}}
        c["endMs"]=stop;if(c.at("path").back().at("timeMs").get<double>()<stop)knot(c["path"],stop,at(c,stop));auto original=c;double lo=std::max(start+8.001,o.time-phase+a),hi=std::min(stop,o.end+phase+b);if(lo>=hi)return json(nullptr);json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo-1)path.push_back(k);knot(path,lo-1,at(c,lo-1));for(double t=lo;t<hi;t+=4)knot(path,t,s.target(o,t));knot(path,hi,s.target(o,hi));if(hi<stop)knot(path,hi+1,at(original,hi+1));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>hi+1)path.push_back(k);c["path"]=path;
        json kept=json::array();for(const auto &q:out["contacts"])if(!removed.count(q.at("id")))kept.push_back(q.at("id")==c.at("id")?c:q);out["contacts"]=kept;return out;};
      repair_checkpoint();auto c=make(0,0);if(c.is_null())continue;auto r=check(s,c);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false))continue;bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);if(v.is_null()){pass=false;break;}auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok}});}audit.push_back({{"method","OverlappingOwnerContinuation"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){c["report"]=r;return c;}
    }
  }return {};
}

std::optional<json> dye_handoff_closure(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");if(old.at("issues").empty())return {};
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  auto extend=[&](json &c,double end){auto p=at(c,end);json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<end)path.push_back(k);knot(path,end,p);c["endMs"]=end;c["path"]=path;};
  auto route=[&](json &c,const judgment::Object &o){auto original=c;double lo=std::max(o.time,c.at("startMs").get<double>()),hi=std::min(o.end,c.at("endMs").get<double>());if(lo>=hi)return;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo-1)path.push_back(k);if(lo>c.at("startMs").get<double>())knot(path,lo-1,at(c,lo-1));
    auto sample=[&](double t){auto centre=s.target(o,t),p=centre;double score=-1e30;for(double dx:{-.18,0.,.18})for(double dy:{-.22,0.,.22}){Point q{centre[0]+dx,centre[1]+dy};if(!s.accepts(o,q,t))continue;double margin=10;for(auto ai:s.arc_objects){const auto &other=s.objects[ai];if(other.auxiliary||other.arc.color==o.arc.color||other.time>t||other.end<t)continue;auto r=s.target(other,t);margin=std::min(margin,std::max(std::abs(q[0]-r[0])/(1.9/8.5),std::abs(std::min(q[1],5.5/8.5)-r[1])/(2.5/8.5)));}if(margin>score){score=margin;p=q;}}return p;};
    knot(path,lo,sample(lo));for(double t=std::ceil(lo/4)*4;t<hi;t+=4)if(t>lo)knot(path,t,sample(t));knot(path,hi,sample(hi));if(hi<c.at("endMs").get<double>())knot(path,hi+1,at(original,hi+1));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>hi+1)path.push_back(k);c["path"]=path;};
  auto trial=plan;std::map<std::string,double> ends;std::vector<std::pair<std::string,const judgment::Object*>> routes;
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id!=issue.at("sources")[0])continue;
    for(const auto &c:plan.at("contacts")){
      double start=c.at("startMs"),end=c.at("endMs");if(start>o.end||end<o.time)continue;
      int color=-1;double acquired=-1e30;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id")&&d.at("timeMs").get<double>()<=o.end){color=d.at("color");acquired=d.at("timeMs");}
      if(color<0||color==int(o.arc.color))continue;
      if(c.at("pressSource").is_null())routes.push_back({c.at("id"),&o});
      else for(const auto &d:old.at("timelineAudit").at("dye"))if((d.at("kind")=="protected-up"||d.at("kind")=="cooldown-start")&&d.at("color")==color&&std::abs(d.at("timeMs").get<double>()-acquired)<2)
        for(const auto &p:plan.at("contacts"))if(p.at("id")==d.at("contact")&&p.at("id")!=c.at("id")&&p.at("finger")!=c.at("finger"))ends[p.at("id")]=p.at("endMs").get<double>()+2*phase;
    }
  }
  if(ends.empty()&&routes.empty())return {};
  for(auto &c:trial["contacts"]){if(ends.count(c.at("id")))extend(c,ends[c.at("id")]);for(auto [id,o]:routes)if(c.at("id")==id)route(c,*o);}
  auto penalty=[&](const json &r){auto hits=hit_ids(r);int lost=0;for(const auto &id:hit_ids(old))lost+=!hits.count(id);int risk=0;for(const auto &id:fragile(r))risk+=!fragile(old).count(id);return 8*lost+8*risk+2*r.at("issues").size()+2*r.at("timelineAudit").at("ambiguities").size();};
  repair_checkpoint();auto report=check(s,trial);
  for(int step=0;step<6&&!strict_progress(old,report,hit_ids(report));++step){
    std::optional<json> chosen;json chosen_report;auto best=penalty(report);std::string chosen_id;double chosen_end=0;
    for(const auto &c:trial.at("contacts")){
      if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;double end=c.at("endMs");bool near=false,up=false;
      for(const auto &e:report.at("issues"))if(end<e.at("startMs").get<double>()&&end>e.at("startMs").get<double>()-judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())near=true;
      for(const auto &d:report.at("timelineAudit").at("dye"))if(d.value("contact",json(nullptr))==c.at("id")&&(d.at("kind")=="protected-up"||d.at("kind")=="cooldown-start"))up=true;
      if(!near||!up)continue;double stop=end+2*phase;bool free=true;for(const auto &q:trial.at("contacts"))if(q.at("id")!=c.at("id")&&q.at("finger")==c.at("finger")&&q.at("startMs").get<double>()>=end&&q.at("startMs").get<double>()<stop)free=false;if(!free)continue;
      repair_checkpoint();auto v=trial;for(auto &q:v["contacts"])if(q.at("id")==c.at("id"))extend(q,stop);auto r=check(s,v);if(penalty(r)<best){best=penalty(r);chosen=std::move(v);chosen_report=std::move(r);chosen_id=c.at("id");chosen_end=stop;}
    }
    if(!chosen)break;trial=std::move(*chosen);report=std::move(chosen_report);ends[chosen_id]=chosen_end;
  }
  if(!strict_progress(old,report,hit_ids(report))||!preserves_extra_boundary(s,boundary,trial,report,false))return {};
  auto nominal=hit_ids(report);bool pass=true;json phases=json::array();
  for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=plan;for(auto &c:v["contacts"]){if(ends.count(c.at("id")))extend(c,ends[c.at("id")]+a);for(auto [id,o]:routes)if(c.at("id")==id)route(c,*o);}
    // Exclusive source intervals remain fixed; only genuinely extended releases
    // move. The second clock is reserved for the original down prefixes.
    for(auto &c:v["contacts"])if(ends.count(c.at("id"))&&!c.at("pressSource").is_null()){double start=c.at("startMs");c["startMs"]=start+b/4;for(auto &k:c["path"])if(k.at("timeMs").get<double>()<=start+8)k["timeMs"]=k.at("timeMs").get<double>()+b/4;}
    auto r=check(s,v);bool ok=strict_progress(old,r,nominal)&&preserves_extra_boundary(s,boundary,v,r,false);pass&=ok;phases.push_back({{"releaseShiftMs",a},{"downShiftMs",b/4},{"passed",ok}});
  }
  audit.push_back({{"method","DyeHandoffClosure"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){trial["report"]=report;return trial;}return {};
}

std::optional<json> CertifiedOwnerContinuation(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto necessity=finger_necessity(s);const auto &old=plan.at("report");
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  auto crop=[&](json c,double a,double b){auto original=c;json path=json::array();knot(path,a,at(original,a));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);knot(path,b,at(original,b));c["startMs"]=a;c["endMs"]=b;c["path"]=path;return c;};
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006")for(const auto &o:s.objects)if(o.id==issue.at("sources")[0]&&o.kind=="arc"){
    std::string owner;double acquired=-1e30;for(const auto &e:old.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"&&e.at("color")==o.arc.color&&e.at("timeMs").get<double>()<=o.time&&e.at("timeMs").get<double>()>acquired){owner=e.at("contact");acquired=e.at("timeMs");}
    for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){const auto &c=plan.at("contacts")[ci];if(c.at("id")!=owner)continue;
      double end=c.at("endMs");if(end>=o.end||end<o.time-1000)continue;
      for(const std::string extra:{"L.index","R.index","L.thumb","R.thumb"})for(double pad:{-2*phase,6*phase,2*phase}){
        auto make=[&](double up,double down){auto out=plan;double stop=o.end+pad+up;auto carrier=crop(c,c.at("startMs"),stop);std::set<std::string> erase;json added=json::array();
          for(const auto &q:out["contacts"])if(q.at("id")!=c.at("id")&&q.at("finger")==c.at("finger")&&q.at("startMs").get<double>()>=end&&q.at("startMs").get<double>()<stop){erase.insert(q.at("id"));
            if(!q.at("pressSource").is_null()){auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &x){return x.id==q.at("pressSource");});if(oi==s.objects.end())return json(nullptr);double t=oi->time+down;Point p=oi->point;if(oi->kind=="tap")p[1]=-.2;
              auto fresh=q;fresh["id"]=q.at("id").get<std::string>()+"/owner-migrated";std::string chosen;for(const std::string f:{extra,extra=="L.index"?std::string("R.index"):extra=="R.index"?std::string("L.index"):extra=="L.thumb"?std::string("R.thumb"):std::string("L.thumb")}){if(f==c.at("finger"))continue;bool free=true;for(const auto &other:out.at("contacts"))if(other.at("id")!=q.at("id")&&other.at("finger")==f&&other.at("startMs").get<double>()<t+8&&other.at("endMs").get<double>()>t)free=false;for(const auto &other:added)if(other.at("finger")==f&&other.at("startMs").get<double>()<t+8&&other.at("endMs").get<double>()>t)free=false;if(free){chosen=f;break;}}
              if(chosen.empty())return json(nullptr);fresh["finger"]=chosen;fresh["startMs"]=t;fresh["endMs"]=t+8;fresh["sources"]=json::array({oi->id});fresh["path"]=json::array();knot(fresh["path"],t,p);knot(fresh["path"],t+8,p);added.push_back(fresh);}}
          double lo=std::max(c.at("startMs").get<double>()+8,end-2*phase),hi=stop-4;json path=json::array();for(const auto &k:carrier.at("path"))if(k.at("timeMs").get<double>()<lo-1)path.push_back(k);knot(path,lo-1,at(c,lo-1));
          for(double t=lo;t<hi;t+=4){const judgment::Object *target=&o;for(auto ai:s.arc_objects){const auto &a=s.objects[ai];if(!a.auxiliary&&a.arc.color==o.arc.color&&a.time<=t&&a.end>=t&&(target==&o||a.time>target->time))target=&a;}knot(path,t,s.target(*target,t));}knot(path,hi,s.target(o,hi));knot(path,stop,s.target(o,stop));carrier["path"]=path;
          json kept=json::array();for(const auto &q:out["contacts"])if(!erase.count(q.at("id")))kept.push_back(q.at("id")==c.at("id")?carrier:q);for(const auto &q:added)kept.push_back(q);out["contacts"]=kept;
          if(pad<0){
            // Close the paired terminal downs in the same transaction. Both
            // old continuous carriers release before the genuine input packet.
            for(const auto &e:old.at("issues"))if(e.at("rule")=="E001")for(const auto &d:s.objects)if(d.id==e.at("sources")[0]&&(d.kind=="tap"||d.kind=="sky")&&std::abs(d.time-o.end)<eps){
              std::string finger;for(auto &q:out["contacts"])if((q.at("finger")=="L.index"||q.at("finger")=="R.index")&&q.at("startMs").get<double>()<stop&&q.at("endMs").get<double>()>=d.time){q=crop(q,q.at("startMs"),stop);}
              for(const std::string f:{"L.index","R.index"}){bool free=true;for(const auto &q:out.at("contacts"))if(q.at("finger")==f&&q.at("startMs").get<double>()<d.time+down+8&&q.at("endMs").get<double>()>d.time+down)free=false;if(free){finger=f;break;}}
              if(finger.empty())return json(nullptr);auto fresh=c;double t=d.time+down;auto point=d.point;if(d.kind=="tap")point[1]=-.2;fresh["id"]=c.at("id").get<std::string>()+"/terminal-down/"+d.id;fresh["finger"]=finger;fresh["pressSource"]=d.id;fresh["sources"]=json::array({d.id});fresh["startMs"]=t;fresh["endMs"]=t+8;fresh["path"]=json::array();knot(fresh["path"],t,point);knot(fresh["path"],t+8,point);out["contacts"].push_back(fresh);
            }
          }return out;};
        repair_checkpoint();auto trial=make(0,0);if(trial.is_null())continue;auto r=check(s,trial);auto nominal=hit_ids(r);
        if(!strict_progress(old,r,nominal)){audit.push_back({{"method","CertifiedOwnerContinuation"},{"status","nominal-rejected"},{"padMs",pad},{"issues",r.at("issues")},{"warnings",r.at("warnings")}});continue;}trial["report"]=r;if(!finger_policy(s,trial,necessity).at("fingerScopeSupported").get<bool>())continue;
        bool pass=true;json phases=json::array();for(double up:{-phase,0.,phase})for(double down:{-5.,0.,5.}){repair_checkpoint();auto v=make(up,down);auto q=check(s,v);v["report"]=q;bool ok=strict_progress(old,q,nominal)&&finger_policy(s,v,necessity).at("fingerScopeSupported").get<bool>();pass&=ok;phases.push_back({{"releaseShiftMs",up},{"downShiftMs",down},{"passed",ok}});}if(!pass)audit.push_back({{"method","CertifiedOwnerContinuation"},{"status","phase-rejected"},{"padMs",pad},{"phaseVariants",phases}});if(pass){audit.push_back({{"method","CertifiedOwnerContinuation"},{"source",o.id},{"phaseVariants",phases}});return trial;}
      }
    }
  }return {};
}
std::optional<json> BifurcatedSkyHeadEntry(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");auto necessity=finger_necessity(s);
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="T003")for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){const auto &c=plan.at("contacts")[ci];if(c.at("id")!=issue.at("sources")[1]||c.at("pressSource").is_null())continue;
    for(const auto &sky:s.objects)if(sky.id==c.at("pressSource")&&sky.kind=="sky")for(double dx:{.17,-.17,0.}){
      auto make=[&](double shift){auto out=plan;auto &d=out["contacts"][ci];double t=sky.time,start=t+5+shift,ret=t+20;json path=json::array();Point p{sky.point[0]+dx,.97};knot(path,start,p);knot(path,ret,at(c,ret));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);d["startMs"]=start;d["path"]=path;return out;};
      repair_checkpoint();auto trial=make(0);auto r=check(s,trial);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal))continue;trial["report"]=r;if(!finger_policy(s,trial,necessity).at("fingerScopeSupported").get<bool>())continue;
      bool pass=true;for(double shift:{-5.,0.,5.}){auto v=make(shift);auto q=check(s,v);v["report"]=q;pass&=strict_progress(old,q,nominal)&&finger_policy(s,v,necessity).at("fingerScopeSupported").get<bool>();}if(pass){audit.push_back({{"method","BifurcatedSkyHeadEntry"},{"source",sky.id},{"timingVariantsChecked",3}});return trial;}
    }
  }return {};
}
// A real terminal down may replace a continuous carrier after a safe release.
// Keep its absolute tail, and test the release and input clocks independently.
std::optional<json> TerminalDownCalendarTransaction(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001")for(const auto &o:s.objects)if(o.id==e.at("sources")[0]&&(o.kind=="tap"||o.kind=="sky")){
    bool consumed=false;for(const auto &v:old.at("timelineAudit").at("physicalInputConsumptions"))if(v.at("source")==o.id)consumed=true;if(consumed)continue;
    for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){const auto &c=plan.at("contacts")[ci];if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
      if(c.at("startMs").get<double>()+8>=o.time-3*phase||c.at("endMs").get<double>()<=o.time+28)continue;
      for(double release:release_centres(s,old,c,o.time,phase)){
        auto make=[&](double up,double down){auto out=plan;double cut=release+up,t=o.time+down;auto prefix=c;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<cut)path.push_back(k);knot(path,cut,at(c,cut));prefix["endMs"]=cut;prefix["path"]=path;out["contacts"][ci]=prefix;
          auto tail=c;tail["id"]=c.at("id").get<std::string>()+"/terminal-repress/"+o.id;tail["startMs"]=t;tail["pressSource"]=o.id;path=json::array();auto point=s.target(o,t);if(o.kind=="tap")point[1]=-.2;knot(path,t,point);knot(path,t+8,point);knot(path,o.time+28,at(c,o.time+28));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>o.time+28)path.push_back(k);tail["path"]=path;out["contacts"].push_back(tail);return out;};
        repair_checkpoint();auto trial=make(0,0);auto r=check(s,trial);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,trial,r,false))continue;
        bool pass=true;json phases=json::array();for(double up:{-phase,0.,phase})for(double down:{-5.,0.,5.}){repair_checkpoint();auto v=make(up,down);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"releaseShiftMs",up},{"downShiftMs",down},{"passed",ok}});}
        if(pass){trial["report"]=r;audit.push_back({{"method","TerminalDownCalendarTransaction"},{"source",o.id},{"phaseVariants",phases}});return trial;}
      }
    }
  }return {};
}
// Stage-two transaction: adapt the exclusive corridor to the affected window.
// Full replay retains the original H/I/R ledgers, including predecessor T002.
std::optional<json> AdaptiveExclusiveWindowTransaction(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  auto best=plan;const auto necessity=finger_necessity(s);
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  // A marginal shared tail can end before the disputed window while keeping
  // every old judgment and input. This boundary is fixed, not a shifted clock.
  for(const auto &e:plan.at("report").at("issues"))if(e.at("rule")=="T003"&&e.at("sources").size()>1){
    auto trial=best;for(auto &c:trial["contacts"])if(c.at("id")==e.at("sources")[1]){
      double cut=e.at("startMs").get<double>()-phase;if(cut<=c.at("startMs").get<double>()+8||cut>=c.at("endMs").get<double>())continue;
      auto original=c;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<cut)path.push_back(k);knot(path,cut,at(original,cut));c["path"]=path;c["endMs"]=cut;
    }repair_checkpoint();auto r=check(s,trial);if(strict_progress(best.at("report"),r,hit_ids(r))){trial["report"]=r;if(finger_policy(s,trial,necessity).at("fingerScopeSupported").get<bool>()){audit.push_back({{"method","CropMarginalSharedTail"},{"boundaryClock","fixed-replay-event"}});best=std::move(trial);}}
  }
  auto overlay=[&](json c,double a,double b,int color,double dx,double dy){
    auto original=c;double start=c.at("startMs"),end=c.at("endMs");a=std::max(a,start+(c.at("pressSource").is_null()?0:8));b=std::min(b,end-4);if(a>=b)return c;
    json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<a-1)path.push_back(k);if(a-1>=start)knot(path,a-1,at(original,a-1));
    auto sample=[&](double t){const judgment::Object *target=nullptr;
      for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!o.auxiliary&&int(o.arc.color)==color&&o.time<=t&&o.end>=t&&(!target||o.time>target->time))target=&o;}
      auto p=at(original,t);if(!target)return p;auto centre=s.target(*target,t);double score=-1e30;
      for(double x:std::vector<double>(dx==.20?std::vector<double>{0.,-.18,.18,-dx,dx}:std::vector<double>{-dx,0.,dx}))for(double y:{-dy,0.,dy}){Point q{centre[0]+x,centre[1]+y};if(!s.accepts(*target,q,t))continue;double margin=10;
        for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.auxiliary||int(o.arc.color)==color||o.time>t||o.end<t)continue;auto r=s.target(o,t);margin=std::min(margin,std::max(std::abs(q[0]-r[0])/(1.9/8.5),std::abs(std::min(q[1],5.5/8.5)-r[1])/(2.5/8.5)));}
        double value=margin-(dx==.20?.2*std::hypot(x,y):0.);if(value>score+1e-12){score=value;p=q;}}
      return p;};
    knot(path,a,sample(a));for(double t=std::ceil(a/4)*4;t<b;t+=4)if(t>a)knot(path,t,sample(t));knot(path,b,sample(b));knot(path,b+1,at(original,b+1));
    for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>b+1)path.push_back(k);c["path"]=path;return c;
  };
  // A late no-down continuation may already precede the missing judgment.
  // Trace its same-color predecessor chain and rebuild both calendars before
  // replay, retaining genuine downs and the successor's absolute tail.
  for(const auto &issue:plan.at("report").at("issues"))if(issue.at("rule")=="E006")
    for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=issue.at("sources")[0])continue;
      double onset=target.time;bool changed=true;
      while(changed){changed=false;for(auto aj:s.arc_objects){const auto &o=s.objects[aj];if(o.arc.color==target.arc.color&&o.time<onset&&o.end>=onset-2&&target.time-o.time<judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>()){onset=o.time;changed=true;}}}
      for(const auto &successor:plan.at("contacts")){
        if(!successor.at("pressSource").is_null()||successor.at("startMs").get<double>()<=onset||successor.at("startMs").get<double>()>target.end||successor.at("endMs").get<double>()<target.end)continue;
        auto sid=successor.at("id");std::string finger=successor.at("finger"),peer=finger=="L.index"?"R.index":"L.index";
        const judgment::Object *next=nullptr;for(auto aj:s.arc_objects){const auto &o=s.objects[aj];if(o.arc.color!=target.arc.color&&o.time>=target.end&&(!next||o.time<next->time))next=&o;}if(!next)continue;
        auto make=[&](double a,double b){auto out=plan;json cal=json::array();double begin=onset-11,restore=target.end-33;
          for(auto c:plan.at("contacts")){
            double start=c.at("startMs"),end=c.at("endMs");
            if(c.at("finger")==finger&&c.at("id")!=sid&&start>=begin&&end<successor.at("startMs").get<double>()&&c.at("pressSource").is_null())continue;
            if(c.at("id")==sid){auto original=c;c["startMs"]=begin;json path=json::array();knot(path,begin,at(original,begin));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>begin)path.push_back(k);c["path"]=path;c=overlay(c,begin,restore,int(target.arc.color),.20,.24);
              // The next crossing is a bounded visit; its original tail resumes.
              double lo=next->time+phase,hi=next->time+7*phase;auto previous=c;json p=json::array();for(const auto &k:previous.at("path"))if(k.at("timeMs").get<double>()<lo-4)p.push_back(k);knot(p,lo-4,at(previous,lo-4));for(double t=lo;t<=hi;t+=4){auto q=s.target(*next,t);q[1]-=.22;knot(p,t,q);}knot(p,hi+4,at(previous,hi+4));for(const auto &k:previous.at("path"))if(k.at("timeMs").get<double>()>hi+4)p.push_back(k);c["path"]=p;
            }else if(c.at("finger")==peer&&start<begin&&end>begin){
              double cut=end;for(const auto &q:plan.at("contacts"))if(q.at("finger")==peer&&!q.at("pressSource").is_null()&&q.at("startMs").get<double>()>end)cut=std::min(cut,q.at("startMs").get<double>()-4*phase-1);cut+=a;
              auto original=c;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<cut)path.push_back(k);knot(path,cut,at(original,cut));c["endMs"]=cut;c["path"]=path;c=overlay(c,std::max(start+8,begin-20*phase),cut-4,1-int(target.arc.color),.20,.24);
            }else if(c.at("finger")==peer&&start>=target.time&&start<next->time){
              c=overlay(c,next->time-14,end-4+b,1-int(target.arc.color),.20,.24);
              double lo=next->time-24,hi=next->time+46;auto original=c;json p=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo-4)p.push_back(k);knot(p,lo-4,at(c,lo-4));knot(p,lo,{-.25,0});knot(p,hi,{-.25,0});knot(p,hi+4,at(c,hi+4));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi+4)p.push_back(k);c["path"]=p;
            }cal.push_back(c);
          }out["contacts"]=cal;return out;};
        repair_checkpoint();auto c=make(0,0);auto r=check(s,c);auto nominal=hit_ids(r);
        if(!strict_progress(plan.at("report"),r,nominal)){audit.push_back({{"method","PairedContinuationClosure"},{"status","nominal-rejected"},{"issues",r.at("issues")},{"warnings",r.at("warnings")}});continue;}
        auto boundary=freeze_extra_boundary(s,plan);if(!preserves_extra_boundary(s,boundary,c,r,false))continue;bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);bool ok=strict_progress(plan.at("report"),q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"ownerReleaseShiftMs",a},{"successorReleaseShiftMs",b},{"passed",ok}});}audit.push_back({{"method","PairedContinuationClosure"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){c["report"]=r;return c;}
      }
    }
  // Close acquisition geometry, marginal owner tails and the next shared
  // branch together. No intermediate route is admitted on its own.
  if(!plan.at("report").at("timelineAudit").at("ambiguities").empty()){
    const auto old=plan.at("report");double first=1e99,last=-1e99;
    for(const auto &e:old.at("timelineAudit").at("ambiguities"))if(e.contains("sources"))
      for(const auto &id:e.at("sources"))for(auto ai:s.arc_objects)if(s.objects[ai].id==id){first=std::min(first,s.objects[ai].time);last=std::max(last,s.objects[ai].end);}
    for(double lead:{24*phase,20*phase,2*phase})for(int assignment:{0,1}){
      auto make=[&](double a,double b){auto out=plan;
        for(auto &c:out["contacts"]){
          bool tied=false;for(const auto &e:old.at("timelineAudit").at("ambiguities"))if(e.value("contact",json(nullptr))==c.at("id"))tied=true;
          if(tied){int color=(c.at("finger")=="R.index")^assignment;c=overlay(c,first-lead+a,last+phase+b,color,.18,.18);}
          for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"&&e.at("sources").size()>1&&e.at("sources")[1]==c.at("id")){
            double cut=e.at("startMs").get<double>()-phase;
            if(cut>c.at("startMs").get<double>()+8&&cut<c.at("endMs").get<double>()&&c.at("endMs").get<double>()-cut<4*phase){
              auto original=c;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<cut)path.push_back(k);knot(path,cut,at(original,cut));c["path"]=path;c["endMs"]=cut;
            }else for(auto ai:s.arc_objects)if(s.objects[ai].id==e.at("sources")[0]){
              const auto &o=s.objects[ai];c=overlay(c,o.time-phase-4+a,o.end+2*phase+4+b,1-int(o.arc.color),.06,0);
            }
          }
        }return out;};
      repair_checkpoint();auto c=make(0,0);auto r=check(s,c);auto nominal=hit_ids(r);
      if(!strict_progress(old,r,nominal)){audit.push_back({{"method","JointAcquisitionTailClosure"},{"status","nominal-rejected"},{"leadMs",lead},{"assignment",assignment},{"issues",r.at("issues")},{"ambiguities",r.at("timelineAudit").at("ambiguities").size()}});continue;}
      c["report"]=r;if(!finger_policy(s,c,necessity).at("fingerScopeSupported").get<bool>())continue;
      bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);v["report"]=q;bool ok=strict_progress(old,q,nominal)&&finger_policy(s,v,necessity).at("fingerScopeSupported").get<bool>();pass&=ok;phases.push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok}});}
      audit.push_back({{"method","JointAcquisitionTailClosure"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});
      if(pass)return c;
    }
  }
  for(int round=0;round<12;++round){
    const auto old=best.at("report");std::vector<std::pair<double,double>> windows;
    for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"){
      for(const auto &o:s.objects)if(o.id==e.at("sources")[0]&&o.kind=="arc")windows.push_back({o.time,o.end});}
    for(const auto &e:old.at("timelineAudit").at("ambiguities")){double lo=e.at("timeMs"),hi=lo;
      // The tie is caused by the complete crossing episode, not just its
      // sampled acquisition instant. Include both competing lifecycles.
      if(e.contains("sources"))for(const auto &id:e.at("sources"))for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id==id){lo=std::min(lo,o.time);hi=std::max(hi,o.end);}}
      if(e.contains("contact"))for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.value("contact",json(nullptr))==e.at("contact")&&d.at("timeMs").get<double>()<=e.at("timeMs").get<double>()&&d.at("timeMs").get<double>()>=lo-judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())lo=std::min(lo,d.at("timeMs").get<double>());
      windows.push_back({lo,hi});}
    // Related crossings share one geometry transaction; do not require each
    // crossing to be independently admissible before editing its neighbours.
    if(windows.size()>1){auto ordered=windows;std::sort(ordered.begin(),ordered.end());std::vector<std::pair<double,double>> joined;for(auto w:ordered){if(!joined.empty()&&w.first<=joined.back().second+4*phase)joined.back().second=std::max(joined.back().second,w.second);else joined.push_back(w);}for(auto it=joined.rbegin();it!=joined.rend();++it)if(std::find(windows.begin(),windows.end(),*it)==windows.end())windows.insert(windows.begin(),*it);}
    if(windows.empty())break;bool changed=false;
    for(auto [lo,hi]:windows){if(changed)break;
      for(double pad:{3*phase,7.5*phase,0.}){if(changed)break;
        for(auto amplitude:std::array<Point,6>{{{.12,0},{.06,0},{.08,0},{.12,.10},{.18,.22},{.18,.18}}}){if(changed)break;
          for(int assignment:{0,1}){if(changed)break;
            for(int both:{1,0,2}){repair_checkpoint();
              auto make=[&](double a,double b){auto out=best;int side=0;for(const std::string f:{"L.index","R.index"}){
                if((!both&&side)||(both==2&&!side)){++side;continue;}for(auto &c:out["contacts"])if(c.at("finger")==f&&c.at("startMs").get<double>()<hi+pad&&c.at("endMs").get<double>()>lo-pad)c=overlay(c,lo-pad+a,hi+pad+b,side^assignment,amplitude[0],amplitude[1]);++side;}return out;};
              auto c=make(0,0);auto r=check(s,c);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal))continue;c["report"]=r;
              if(!finger_policy(s,c,necessity).at("fingerScopeSupported").get<bool>())continue;
              bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);v["report"]=q;bool ok=strict_progress(old,q,nominal)&&finger_policy(s,v,necessity).at("fingerScopeSupported").get<bool>();phases.push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok}});pass&=ok;}
              if(!pass)continue;audit.push_back({{"method","AdaptiveExclusiveWindowTransaction"},{"windowMs",{lo,hi}},{"amplitude",amplitude},{"phaseVariants",phases},{"status","replay-admissible"}});best=std::move(c);changed=true;break;
            }
          }
        }
      }
    }if(!changed)break;
  }
  if(best.at("contacts")!=plan.at("contacts"))return best;return {};
}
std::optional<json> exclusive_route_pair_projection(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  std::vector<std::pair<double,double>> spans;for(const auto &e:old.at("issues"))if(e.at("rule")=="T003")for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id==e.at("sources")[0])spans.push_back({o.time-3*phase,o.end+3*phase});}
  if(spans.empty())return {};std::sort(spans.begin(),spans.end());std::vector<std::pair<double,double>> clusters;for(auto w:spans){if(!clusters.empty()&&w.first<clusters.back().second+8*phase)clusters.back().second=std::max(clusters.back().second,w.second);else clusters.push_back(w);}
  for(int geometry:{3,2,1,0})for(int assignment:{0,1})for(int mode:{1,0})for(int protect_prefix:{2,3,1,0}){
    auto make=[&](double a,double b){auto out=plan;
      for(auto [lo,hi]:clusters){auto &cal=out["contacts"];std::vector<std::size_t> pair;
        for(const std::string f:{"L.index","R.index"}){std::optional<std::size_t> chosen;double longest=-1;for(std::size_t i=0;i<cal.size();++i)if(cal[i].at("finger")==f&&cal[i].at("startMs").get<double>()<lo+3*phase&&cal[i].at("endMs").get<double>()>lo){double length=cal[i].at("endMs").get<double>()-cal[i].at("startMs").get<double>();if(length>longest){chosen=i;longest=length;}}if(chosen)pair.push_back(*chosen);}
        if(pair.size()!=2)continue;
        // Cover the complete connected run of short arcs, including legal
        // successors whose shared-control margin otherwise becomes a debt.
        if(geometry==3){double chain=hi-3*phase;bool grew=true;while(grew){grew=false;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!o.auxiliary&&o.end-o.time<=4*phase&&o.time<=chain+2&&o.end>chain&&o.time>=lo){chain=o.end;grew=true;}}}
          bool truncated=std::min(cal[pair[0]].at("endMs").get<double>(),cal[pair[1]].at("endMs").get<double>())<lo+3*phase;
          hi=chain+(truncated?phase+9:-3*phase);
        }
        std::set<std::string> removed;
        for(int side:{0,1}){auto c=cal[pair[side]];int color=side^assignment;double end=c.at("endMs"),stop=std::max(end,hi+phase+b);
          for(auto &q:cal)if(q.at("id")!=c.at("id")&&q.at("finger")==c.at("finger")&&q.at("startMs").get<double>()>=end&&q.at("startMs").get<double>()<stop){if(q.at("pressSource").is_null()){removed.insert(q.at("id"));stop=std::max(stop,q.at("endMs").get<double>());}else if(mode)q["finger"]=side?"L.index":"R.index";else stop=std::min(stop,q.at("startMs").get<double>()-phase-8);}
          if(stop<end)return json(nullptr);c["endMs"]=stop;if(stop>end)knot(c["path"],stop,at(c,end));double entry=lo+(protect_prefix==3?2*phase+4:1)+a;
          if(protect_prefix)for(const auto &h:old.at("judgmentHits"))if((h.at("contact")==cal[pair[0]].at("id")||h.at("contact")==cal[pair[1]].at("id"))&&h.at("timeMs").get<double>()<=lo&&h.at("timeMs").get<double>()>=lo-phase){
            for(const auto &o:s.objects)if(o.id==h.at("source")&&o.kind=="arc"&&o.time<lo&&o.end>lo){
              double lower=h.at("timeMs").get<double>()+phase+1,upper=o.end-2;
              if(protect_prefix>=2)entry=std::min(entry,o.time-1.6*phase+a);else if(lower<=upper)entry=std::clamp(entry,lower,upper);
            }
          }
          double left=std::max(entry,c.at("startMs").get<double>()+8),right=std::min(hi+b,stop-4);if(left>=right)continue;auto original=c;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<left-1)path.push_back(k);knot(path,left-1,at(c,left-1));
          for(double t=left;t<right+2;t=std::min(right,t+4)){const judgment::Object *target=nullptr;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(int(o.arc.color)==color&&!o.auxiliary&&o.time<=t&&o.end>=t&&(!target||o.time>target->time))target=&o;}auto p=at(original,t);if(target){auto centre=s.target(*target,t);double best=-1e30;for(double dx:{-.18,0.,.18})for(double dy:{-.22,0.,.22}){Point q{centre[0]+dx,centre[1]+dy};if(!s.accepts(*target,q,t))continue;double score=10;for(auto ai:s.arc_objects){const auto &other=s.objects[ai];if(int(other.arc.color)==color||other.auxiliary||!s.present(other,t))continue;auto r=s.target(other,t);score=std::min(score,std::max(std::abs(q[0]-r[0])/(1.9/8.5),std::abs(std::min(q[1],5.5/8.5)-r[1])/(2.5/8.5)));}if(score>best){best=score;p=q;}}if(geometry){int shape=geometry==3?(lo==clusters.front().first?1:2):geometry;p=centre;p[0]=color?std::max(.72+.02*shape,centre[0]-.10):std::min(.28-.02*shape,centre[0]+.10);p[1]=5.5/8.5;}}knot(path,t,p);if(t>=right)break;}
          knot(path,right+1,at(original,right+1));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>right+1)path.push_back(k);c["path"]=path;cal[pair[side]]=c;
        }cal.erase(std::remove_if(cal.begin(),cal.end(),[&](const json &c){return removed.count(c.at("id"));}),cal.end());
      }
      if(mode)for(int depth=0;depth<4;++depth){auto r=check(s,out);auto now=hit_ids(r);bool changed=false;auto &cal=out["contacts"];
        for(const auto &h:old.at("judgmentHits"))if(!now.count(h.at("judgment"))){auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==h.at("source")&&o.kind=="arc";});if(oi==s.objects.end())continue;
          std::optional<std::size_t> chosen;double latest=-1e30;for(std::size_t i=0;i<cal.size();++i){const auto &c=cal[i];double end=c.at("endMs");if(end>=oi->end||end<oi->time-judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())continue;int color=-1;for(const auto &d:r.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id"))color=d.at("color");if(color==int(oi->arc.color)&&end>latest){latest=end;chosen=i;}}if(!chosen)continue;
          auto c=cal[*chosen];double stop=oi->end+phase+b;std::string finger=c.at("finger").get<std::string>(),peer=finger=="L.index"?"R.index":"L.index";std::set<std::string> erase;
          for(auto &q:cal)if(q.at("id")!=c.at("id")&&q.at("finger")==finger&&q.at("startMs").get<double>()>=latest&&q.at("startMs").get<double>()<stop){if(q.at("pressSource").is_null())erase.insert(q.at("id"));else{double cut=q.at("startMs").get<double>()-3*phase-8;q["finger"]=peer;for(auto &other:cal)if(other.at("finger")==peer&&other.at("id")!=q.at("id")&&other.at("startMs").get<double>()<cut&&other.at("endMs").get<double>()>=q.at("startMs").get<double>()){json path=json::array();for(const auto &k:other.at("path"))if(k.at("timeMs").get<double>()<cut)path.push_back(k);knot(path,cut,at(other,cut));other["path"]=path;other["endMs"]=cut;}}}
          json path=c.at("path");for(double t=latest+4;t<stop;t+=4)knot(path,t,s.target(*oi,t));knot(path,stop,s.target(*oi,stop));c["path"]=path;c["endMs"]=stop;cal[*chosen]=c;cal.erase(std::remove_if(cal.begin(),cal.end(),[&](const json &q){return erase.count(q.at("id"));}),cal.end());changed=true;break;
        }if(!changed)break;
      }return out;};
    repair_checkpoint();auto c=make(0,0);if(c.is_null())continue;auto r=check(s,c);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false)){audit.push_back({{"method","ExclusiveRoutePairProjection"},{"geometry",geometry},{"mode",mode},{"prefix",protect_prefix},{"status","nominal-rejected"},{"issues",r.at("issues")}});continue;}
    bool pass=true;json proof={{"method","ExclusiveRoutePairProjection"},{"geometry",geometry},{"mode",mode},{"prefix",protect_prefix},{"phaseVariants",json::array()}};for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);if(v.is_null()){pass=false;break;}auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;proof["phaseVariants"].push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok},{"issues",q.at("issues")},{"fragileJudgments",fragile(q)},{"hits",hit_ids(q).size()}});}proof["status"]=pass?"replay-admissible":"rejected";audit.push_back(proof);if(pass){c["report"]=r;return c;}
  }return {};
}
// Rebuild continuous visits as a single transaction. After visiting a missing
// window, merge any no-down successor needed to close a lost protection token.
// GCC 13 can ICE in RTL block reordering for this large transaction.
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("no-reorder-blocks")))
#endif
std::optional<json> owner_closed_continuous_visit(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");auto hits=hit_ids(old);
  std::vector<const judgment::Object*> targets;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001")for(const auto &o:s.objects)if(o.id==e.at("sources")[0]&&o.kind=="arc"&&std::find(targets.begin(),targets.end(),&o)==targets.end())targets.push_back(&o);
  if(targets.empty())return {};
  auto overlay=[&](json c,const judgment::Object &o,double a,double b){auto original=c;double start=c.at("startMs"),end=c.at("endMs");a=std::max(a,start+(c.at("pressSource").is_null()?0:8));b=std::min(b,end);if(a>=b)return c;json path=json::array();
    for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<a-1)path.push_back(k);if(a>start)knot(path,a-1,at(original,a-1));knot(path,a,s.target(o,a));for(double t=std::ceil(a/4)*4;t<b;t+=4)if(t>a)knot(path,t,s.target(o,t));knot(path,b,s.target(o,b));if(b<end)knot(path,b+1,at(original,b+1));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>b+1)path.push_back(k);c["path"]=path;return c;};
  for(double inset:{6*phase+14,5*phase,8*phase}){
    auto make=[&](double entry_shift,double tail_shift){auto out=plan;
      for(auto o:targets){double lo=-1e30,hi=1e30;for(auto ti:o->ticks)if(!hits.count(s.ticks[ti].id))for(auto w:s.windows(s.ticks[ti])){lo=std::max(lo,w[0]);hi=std::min(hi,w[1]);}if(lo>=hi)continue;
        std::optional<std::size_t> chosen;double best=-1e30;auto &cal=out["contacts"];
        for(std::size_t i=0;i<cal.size();++i){const auto &c=cal[i];if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;double start=c.at("startMs"),end=c.at("endMs");if(start>hi+8*phase||end<lo)continue;
          int col=-1;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id"))for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source"))col=s.objects[ai].arc.color;
          double value=(col==int(o->arc.color)?1000:0)-std::max(0.,start-hi)*2-std::abs(start-lo)*.001;auto p=at(c,std::clamp((lo+hi)/2,start,end)),q=s.target(*o,(lo+hi)/2);value-=std::hypot(p[0]-q[0],p[1]-q[1]);if(value>best){best=value;chosen=i;}
        }if(!chosen)continue;auto c=cal[*chosen];double start=c.at("startMs");
        if(start>hi-phase&&c.at("pressSource").is_null()){
          double begin=hi-inset+entry_shift;for(const auto &other:cal)if(other.at("id")!=c.at("id")&&other.at("finger")==c.at("finger")&&other.at("endMs").get<double>()<start)begin=std::max(begin,other.at("endMs").get<double>()+phase+8);
          if(begin<start){json path=json::array();knot(path,begin,s.target(*o,begin));for(double t=begin+4;t<hi;t+=4)knot(path,t,s.target(*o,t));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);c["startMs"]=begin;c["path"]=path;}
        }else {double mid=(lo+hi)/2;c=overlay(c,*o,mid-55+entry_shift,mid+55+entry_shift);}
        cal[*chosen]=c;
      }
      // Follow actual newly lost hit obligations until their previous calendar
      // can be joined. A genuine down is a hard stop, never silently removed.
      for(int depth=0;depth<6;++depth){auto report=check(s,out);auto now=hit_ids(report);bool changed=false;
        for(const auto &h:old.at("judgmentHits"))if(!now.count(h.at("judgment"))){auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==h.at("source")&&o.kind=="arc";});if(oi==s.objects.end())continue;auto &cal=out["contacts"];auto original=std::find_if(cal.begin(),cal.end(),[&](const json &c){return c.at("id")==h.at("contact");});if(original==cal.end()||!original->at("pressSource").is_null())continue;
          std::optional<std::size_t> previous;double latest=-1e30;for(std::size_t i=0;i<cal.size();++i)if(cal[i].at("id")!=original->at("id")&&cal[i].at("finger")==original->at("finger")&&cal[i].at("endMs").get<double>()<=original->at("startMs").get<double>()&&cal[i].at("endMs").get<double>()>latest){previous=i;latest=cal[i].at("endMs");}if(!previous||original->at("startMs").get<double>()-latest>judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())continue;
          auto c=cal[*previous];double stop=oi->end+2*phase+tail_shift;for(const auto &q:cal)if(q.at("id")!=c.at("id")&&q.at("id")!=original->at("id")&&q.at("finger")==c.at("finger")&&q.at("startMs").get<double>()>=latest)stop=std::min(stop,q.at("startMs").get<double>()-phase-8);if(stop<=latest)continue;auto removed=original->at("id");c["endMs"]=stop;knot(c["path"],stop,at(c,latest));c=overlay(c,*oi,latest+4,stop);cal[*previous]=c;cal.erase(std::remove_if(cal.begin(),cal.end(),[&](const json &q){return q.at("id")==removed;}),cal.end());changed=true;break;
        }if(!changed)break;
      }return out;};
    repair_checkpoint();auto candidate=make(0,0);auto report=check(s,candidate);auto nominal=hit_ids(report);
    if(!strict_progress(old,report,nominal)||!preserves_extra_boundary(s,boundary,candidate,report,false)){audit.push_back({{"method","OwnerClosedContinuousVisit"},{"status","nominal-rejected"},{"issues",report.at("issues")}});continue;}
    json proof={{"method","OwnerClosedContinuousVisit"},{"phaseVariants",json::array()}};bool pass=true;
    for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto r=check(s,v);bool ok=strict_progress(old,r,nominal)&&preserves_extra_boundary(s,boundary,v,r,false);pass&=ok;proof["phaseVariants"].push_back({{"entryShiftMs",a},{"tailShiftMs",b},{"passed",ok}});}proof["status"]=pass?"replay-admissible":"rejected";audit.push_back(proof);if(pass){candidate["report"]=report;return candidate;}
  }return {};
}
// A discrete reacquisition keeps the previous owner's absolute route after
// the real down. Group-end replay, rather than an arbitrary cooldown delay,
// determines how long that route must remain present.
std::optional<json> group_end_reacquisition_tail(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);
  if(!boundary.supported)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"){
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(oi==s.objects.end()||(oi->kind!="tap"&&oi->kind!="sky"))continue;
    for(std::size_t i=0;i<plan.at("contacts").size();++i){const auto &c=plan.at("contacts")[i];double down=oi->time;
      if((c.at("finger")!="L.index"&&c.at("finger")!="R.index")||c.at("startMs").get<double>()+8>=down-3*phase||c.at("endMs").get<double>()<=down)continue;
      int color=-1;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.value("contact",json(nullptr))==c.at("id")&&d.at("kind")=="acquire"&&d.at("timeMs").get<double>()<down)color=d.at("color");
      double clear=-1;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="group-cooldown-clear"&&d.at("color")==color&&d.at("timeMs").get<double>()>=down){clear=d.at("timeMs");break;}
      if(clear<0||clear-down>judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())continue;
      auto make=[&](double release_shift,double down_shift){auto out=plan;double release=down-2*phase+release_shift,end=clear+2*phase;
        auto prefix=c;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<release)path.push_back(k);knot(path,release,at(c,release));prefix["endMs"]=release;prefix["path"]=path;out["contacts"][i]=prefix;
        auto tail=c;tail["id"]=c.at("id").get<std::string>()+"/group-end-down/"+oi->id;tail["startMs"]=down+down_shift;tail["endMs"]=end;tail["pressSource"]=oi->id;tail["sources"]=json::array({oi->id});path=json::array();auto point=s.target(*oi,down);if(oi->kind=="tap")point[1]=-.2;knot(path,down+down_shift,point);knot(path,down+down_shift+8,point);
        for(double t=down+phase;t<end;t+=4)knot(path,t,at(c,t));knot(path,end,at(c,end));tail["path"]=path;out["contacts"].push_back(tail);return out;};
      auto candidate=make(0,0);auto report=check(s,candidate);auto nominal=hit_ids(report);if(!strict_progress(old,report,nominal)||!preserves_extra_boundary(s,boundary,candidate,report,false))continue;
      json proof={{"method","GroupEndReacquisitionTail"},{"source",oi->id},{"phaseVariants",json::array()}};bool pass=true;
      for(double a:{-phase,0.,phase})for(double b:{-5.,0.,5.}){repair_checkpoint();auto v=make(a,b);auto r=check(s,v);bool ok=strict_progress(old,r,nominal)&&preserves_extra_boundary(s,boundary,v,r,false);pass&=ok;proof["phaseVariants"].push_back({{"releaseShiftMs",a},{"downShiftMs",b},{"passed",ok}});}
      proof["status"]=pass?"replay-admissible":"rejected";audit.push_back(proof);if(pass){candidate["report"]=report;return candidate;}
    }
  }return {};
}
// Atomic calendar search. Intermediate states may lose hits; only a complete
// transaction is compared with the frozen replay and independently phased.
#include "calendar_transactions.hpp"

std::optional<json> owner_closed_calendar(const judgment::Source &s,const json &plan,json &audit){
  const auto &old=plan.at("report");
  if(old.at("issues").empty()&&old.at("timelineAudit").at("ambiguities").empty())return {};
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const bool geometric=judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true);
  if(!geometric)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  using Edit=std::function<json(const json &,double,double)>;
  struct State {json plan,report;std::vector<Edit> edits;double score;};
  auto base=[](const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";};
  auto crop=[&](json c,double lo,double hi){auto original=c;json path=json::array();knot(path,lo,at(original,lo));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);knot(path,hi,at(original,hi));c["startMs"]=lo;c["endMs"]=hi;c["path"]=path;return c;};
  auto route=[&](json c,const judgment::Object &o,double lo,double hi,bool exclusive){
    double start=c.at("startMs"),end=c.at("endMs");lo=std::max(lo,start+(c.at("pressSource").is_null()?0:8.001));hi=std::min(hi,end);if(lo>=hi)return c;
    auto choose=[&](double t){auto p=s.target(o,t),best=p;double score=-1e30;
      if(!exclusive)return p;
      for(double dx:{0.,-.12,.12,-.18,.18,-.20,.20,-.22,.22})for(double dy:{0.,-.12,.12,-.18,.18,-.22,.22,-.24,.24}){
        Point q{p[0]+dx,p[1]+dy};if(!s.accepts(o,q,t))continue;double margin=5.;
        for(auto ai:s.arc_objects){const auto &other=s.objects[ai];if(other.arc.color==o.arc.color||!s.present(other,t))continue;
          auto r=s.target(other,t);double v=std::max(std::abs(q[0]-r[0])/(1.9/8.5),std::abs(std::clamp(q[1],1./8.5,5.5/8.5)-r[1])/(2.5/8.5));margin=std::min(margin,v);}
        double v=margin-.2*std::hypot(dx,dy);if(v>score){score=v;best=q;}
      }return best;};
    json p=json::array();double depart=std::max(start,lo-4),ret=std::min(end,hi+4);
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<depart)p.push_back(k);if(depart<lo)knot(p,depart,at(c,depart));
    std::set<double> times{lo,hi};for(double t=lo;t<hi;t+=4)times.insert(t);for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)times.insert(k.at("timeMs").get<double>());
    for(double t:times)knot(p,t,choose(t));if(ret>hi)knot(p,ret,at(c,ret));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)p.push_back(k);c["path"]=p;return c;
  };
  auto score=[&](const json &r){auto hits=hit_ids(r);double lost=0;for(const auto &id:hit_ids(old))lost+=!hits.count(id);return 4*lost+2*r.at("issues").size()+2*r.at("timelineAudit").at("ambiguities").size()+8*std::max(0,r.at("physicalContactPeak").get<int>()-old.at("physicalContactPeak").get<int>());};
  std::vector<State> beam{{plan,old,{},score(old)}};int checked=0;std::set<std::string> visited{plan.at("contacts").dump()};
  struct ExpansionComplete {};
  struct SearchSummary {json &audit;int &checked;~SearchSummary(){if(!audit.empty()&&audit.back().value("status","")=="replay-admissible"){audit.back()["searchProposals"]=checked;return;}audit.push_back({{"method","OwnerClosedCalendarTransaction"},{"status","search-summary"},{"proposals",checked}});}} summary{audit,checked};
  for(int depth=0;depth<16;++depth){std::vector<State> next;
    for(const auto &state:beam){
      int expanded=0;std::string family;std::map<std::string,int> family_expansions;
      try {
      auto submit=[&](Edit edit)->std::optional<json>{
        repair_checkpoint();if(family_expansions[family]>=2)return {};if(expanded>=8||checked>=600)throw ExpansionComplete{};auto c=edit(state.plan,0,0);if(c.is_null()||!visited.insert(c.at("contacts").dump()).second)return {};++expanded;++family_expansions[family];++checked;auto r=check(s,c);auto edits=state.edits;edits.push_back(edit);
        if(strict_progress(old,r,hit_ids(r))&&preserves_extra_boundary(s,boundary,c,r,false)){
          json proof={{"method","OwnerClosedCalendarTransaction"},{"source","replay-ledger"},{"phaseVariants",json::array()},{"transactionEdits",edits.size()}};bool pass=true;
          for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=plan;for(auto &apply:edits){v=apply(v,a,b);if(v.is_null())break;}if(v.is_null()){pass=false;break;}auto q=check(s,v);bool ok=strict_progress(old,q,hit_ids(r))&&preserves_extra_boundary(s,boundary,v,q,false);proof["phaseVariants"].push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok},{"issues",q.at("issues")},{"fragileJudgments",fragile(q)},{"hits",hit_ids(q).size()}});if(!ok){pass=false;break;}}
          if(pass){proof["status"]="replay-admissible";audit.push_back(proof);c["report"]=r;return c;}
        }
        double value=score(r);if(checked<=12&&(checked==1||value<state.score))audit.push_back({{"method","OwnerClosedCalendarTransaction"},{"status","search-state"},{"depth",depth},{"proposal",checked},{"score",value},{"issues",r.at("issues")},{"ambiguities",r.at("timelineAudit").at("ambiguities").size()}});
        // Debt is repaid by later edits in the transaction. A temporary rise
        // relative to the parent is not an admission decision.
        next.push_back({std::move(c),std::move(r),std::move(edits),value});std::stable_sort(next.begin(),next.end(),[](const State &a,const State &b){return a.score<b.score;});if(next.size()>3)next.resize(3);return {};
      };
      std::vector<const judgment::Object*> targets;auto add=[&](const json &ids){for(const auto &id:ids)for(const auto &o:s.objects)if(id==o.id&&(o.kind=="arc"||o.kind=="hold")&&std::find(targets.begin(),targets.end(),&o)==targets.end())targets.push_back(&o);};
      for(const auto &e:state.report.at("issues"))if(e.at("rule")=="E006"||e.at("rule")=="E001"||e.at("rule")=="T003")add(e.at("sources"));
      for(const auto &e:state.report.at("timelineAudit").at("ambiguities"))if(e.contains("sources"))add(e.at("sources"));
      auto remaining=hit_ids(state.report);
      for(const auto &h:old.at("judgmentHits"))if(!remaining.count(h.at("judgment")))add(json::array({h.at("source")}));
      std::stable_sort(targets.begin(),targets.end(),[](auto a,auto b){return a->time<b->time;});
      for(auto target:targets){
        // AdvanceExistingContinuation + CropOwner + TransferDownPrefix.
        // The original absolute successor tail is retained. Blocking genuine
        // downs move as prefixes, with their continuous tails kept separately.
        const auto &calendar=state.plan.at("contacts");family="advance";
        for(const auto &successor:calendar){
          if(!base(successor)||!successor.at("pressSource").is_null())continue;
          double begin=successor.at("startMs"),finish=successor.at("endMs");
          if(begin<=target->time||begin>target->end+judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>()||finish<target->end)continue;
          auto sid=successor.at("id");
          for(double lead:{2*phase,4*phase}){
            Edit advance=[&,sid,target,lead](const json &p,double a,double b){auto out=p;auto &cal=out["contacts"];auto it=std::find_if(cal.begin(),cal.end(),[&](const json &q){return q.at("id")==sid;});if(it==cal.end())return json(nullptr);
              auto original=*it;double start=target->time-lead+a,oldstart=original.at("startMs");if(start>=oldstart)return json(nullptr);auto carrier=crop(original,start,original.at("endMs"));carrier=route(carrier,*target,start,std::min(oldstart,target->end+phase+b),true);
              std::string finger=carrier.at("finger"),peer=finger=="L.index"?"R.index":"L.index";json tails=json::array();
              for(auto &q:cal)if(q.at("id")!=sid&&q.at("finger")==finger&&q.at("endMs").get<double>()>start-2*phase&&q.at("startMs").get<double>()<oldstart){
                double qs=q.at("startMs"),qe=q.at("endMs");
                if(qs<start-2*phase){q=crop(q,qs,start-2*phase+b);continue;}
                if(!q.at("pressSource").is_null()){
                  auto down=q;down["finger"]=peer;down=crop(down,qs,std::min(qe,qs+8));
                  if(qe>qs+28){auto tail=crop(q,qs+28,qe);tail["id"]=q.at("id").get<std::string>()+"/calendar-tail";tail["pressSource"]=nullptr;tails.push_back(tail);}q=down;
                }else return json(nullptr);
              }
              for(auto &q:cal)if(q.at("id")==sid)q=carrier;for(const auto &q:tails)cal.push_back(q);return out;};
            if(auto fixed=submit(advance))return fixed;
          }
        }
        // Exchange only the causally affected interval, including different
        // carrier end times. Prefix input ownership stays with the real down.
        family="exchange";if(target->kind=="arc")for(std::size_t i=0;i<calendar.size();++i)for(std::size_t j=i+1;j<calendar.size();++j){
          const auto &left=calendar[i],&right=calendar[j];if(!base(left)||!base(right)||left.at("finger")==right.at("finger"))continue;
          double lo=std::max({target->time-2*phase,left.at("startMs").get<double>()+8,right.at("startMs").get<double>()+8});
          double hi=std::min({target->end+2*phase,left.at("endMs").get<double>(),right.at("endMs").get<double>()});if(lo>=hi)continue;
          auto lid=left.at("id"),rid=right.at("id");
          Edit exchange=[&,lid,rid,lo,hi](const json &p,double a,double b){auto out=p;auto &cal=out["contacts"];auto l=std::find_if(cal.begin(),cal.end(),[&](const json &q){return q.at("id")==lid;}),r=std::find_if(cal.begin(),cal.end(),[&](const json &q){return q.at("id")==rid;});if(l==cal.end()||r==cal.end())return json(nullptr);auto lc=*l,rc=*r;
            double start=std::max({lo+a,lc.at("startMs").get<double>()+8,rc.at("startMs").get<double>()+8}),end=std::min({hi+b,lc.at("endMs").get<double>(),rc.at("endMs").get<double>()});if(start>=end)return json(nullptr);
            auto overlay=[&](json c,const json &other){json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<start-1)path.push_back(k);knot(path,start-1,at(c,start-1));knot(path,start,at(other,start));for(const auto &k:other.at("path"))if(k.at("timeMs").get<double>()>start&&k.at("timeMs").get<double>()<end)path.push_back(k);knot(path,end,at(other,end));if(end<c.at("endMs").get<double>())knot(path,end+1,at(c,end+1));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>end+1)path.push_back(k);c["path"]=path;return c;};*l=overlay(lc,rc);*r=overlay(rc,lc);return out;};
          if(auto fixed=submit(exchange))return fixed;
        }
        // Release a stale color owner and reacquire on a separate no-down
        // visit. Keep the real input prefix and the original absolute tail.
        family="release";if(target->kind=="arc")for(const auto &contact:calendar){
          if(!base(contact)||contact.at("startMs").get<double>()>=target->time-3*phase||contact.at("endMs").get<double>()<target->time)continue;
          int acquired=-1;for(const auto &d:state.report.at("timelineAudit").at("dye"))if(d.contains("contact")&&d.at("contact")==contact.at("id")&&d.at("kind")=="acquire"&&d.at("timeMs").get<double>()<=target->time)acquired=d.at("color");
          if(acquired<0||acquired==int(target->arc.color))continue;
          std::vector<double> releases{target->time-3*phase-8,target->time-4*phase,target->time-6*phase};
          // Backtrack to the actual acquisition that caused the stale state,
          // rather than limiting every release to the missing tick's vicinity.
          for(const auto &d:state.report.at("timelineAudit").at("dye"))if(d.value("contact",json(nullptr))==contact.at("id")&&d.at("kind")=="acquire"&&d.at("timeMs").get<double>()<target->time&&d.at("color")!=target->arc.color)releases.push_back(d.at("timeMs").get<double>()-2*phase);
          for(double release:releases){double lead=target->time-release;
            auto id=contact.at("id");
            Edit split=[&,id,target,lead](const json &p,double a,double b){auto out=p;auto &cal=out["contacts"];auto it=std::find_if(cal.begin(),cal.end(),[&](const json &c){return c.at("id")==id;});if(it==cal.end())return json(nullptr);
              auto original=*it;double release=target->time-lead+a,entry=release+2*phase+b,end=original.at("endMs");if(release<=original.at("startMs").get<double>()+8||entry>=end)return json(nullptr);
              json prefix=json::array();for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<release)prefix.push_back(k);knot(prefix,release,at(original,release));(*it)["endMs"]=release;(*it)["path"]=prefix;
              auto tail=original;tail["id"]=id.get<std::string>()+"/calendar-reentry";tail["pressSource"]=nullptr;tail["startMs"]=entry;json path=json::array();knot(path,entry,s.target(*target,entry));for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>entry)path.push_back(k);tail["path"]=path;tail=route(tail,*target,entry,target->end+phase,true);cal.push_back(tail);return out;};
            if(auto fixed=submit(split))return fixed;
          }
        }
        family="owner";const auto &cs=state.plan.at("contacts");std::vector<std::size_t> owners;
        for(std::size_t i=0;i<cs.size();++i)if(base(cs[i])&&cs[i].at("startMs").get<double>()<target->end&&cs[i].at("endMs").get<double>()>target->time-1000)owners.push_back(i);
        auto color=[&](std::size_t i){int col=-1;for(const auto &d:state.report.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==cs[i].at("id")&&d.at("timeMs").get<double>()<=target->time+100)col=d.at("color");return col;};
        std::stable_sort(owners.begin(),owners.end(),[&](auto i,auto j){return (color(i)==target->arc.color)>(color(j)==target->arc.color);});
        for(auto i:owners){auto id=cs[i].at("id");
          for(int mode:{0,3,2,1}){double lo=target->time-40,hi=target->end+40;if(mode==1){lo=target->time+24;hi=target->end+80;}
            Edit edit=[&,id,target,lo,hi,mode](const json &p,double a,double b){auto out=p;auto &cal=out["contacts"];auto it=std::find_if(cal.begin(),cal.end(),[&](const json &v){return v.at("id")==id;});if(it==cal.end())return json(nullptr);auto c=*it;double end=c.at("endMs"),stop=std::max(end,hi+b+phase);
              if(mode>=2){ // close the whole same-finger suffix and move genuine downs
                std::string finger=c.at("finger"),peer=finger=="L.index"?"R.index":"L.index";std::set<std::string> removed;
                for(auto &q:cal)if(q.at("id")!=id&&q.at("finger")==finger&&q.at("startMs").get<double>()>=end&&q.at("startMs").get<double>()<stop){
                  if(q.at("pressSource").is_null()){stop=std::max(stop,q.at("endMs").get<double>());auto tail=q;double seam=q.at("startMs");auto path=c.at("path");if(seam>end)knot(path,seam,at(tail,seam));for(const auto &k:tail.at("path"))if(k.at("timeMs").get<double>()>path.back().at("timeMs").get<double>())path.push_back(k);c["path"]=path;removed.insert(q.at("id"));}
                  else q["finger"]=peer;
                }
                json kept=json::array();for(const auto &q:cal)if(!removed.count(q.at("id")))kept.push_back(q);cal=kept;
              }else for(const auto &q:cal)if(q.at("id")!=id&&q.at("finger")==c.at("finger")&&q.at("startMs").get<double>()>=end)stop=std::min(stop,q.at("startMs").get<double>()-phase-8);
              if(stop<end)return json(nullptr);c["endMs"]=stop;if(c.at("path").back().at("timeMs").get<double>()<stop)knot(c["path"],stop,at(c,end));c=route(c,*target,lo+a,hi+b,true);
              for(auto &q:cal)if(q.at("id")==id)q=c;
              if(mode==3&&target->kind=="arc"){
                // G+C+P: calendar transfer and both exclusive corridors are
                // one edit. New replay debts stay in this transaction's queue.
                for(auto &q:cal)if(q.at("id")!=id&&base(q)&&q.at("finger")!=c.at("finger")&&q.at("startMs").get<double>()<hi+b&&q.at("endMs").get<double>()>lo+a)
                  for(auto ai:s.arc_objects){const auto &other=s.objects[ai];if(!other.auxiliary&&other.arc.color!=target->arc.color&&other.time<hi+b&&other.end>lo+a)q=route(q,other,std::max(lo+a,other.time),std::min(hi+b,other.end),true);}
              }return out;};
            if(auto fixed=submit(edit))return fixed;
          }
        }
      }
      } catch(const ExpansionComplete &) {}
    }
    if(next.empty()||checked>600)break;beam=std::move(next);
  }return {};
}
// CloseProtectionAndProvePhase: causal edits are proposals only. Admission replays the complete Source ledger
// under independent clocks, including physical inputs and frozen auxiliaries.
std::optional<json> causal_repair(const judgment::Source &s,const json &plan,json &audit,bool low_corridor_fallback=false){
  static thread_local int causal_depth=0;
  struct Depth {int &n;Depth(int &v):n(v){++n;}~Depth(){--n;}} depth(causal_depth);
  const auto &old=plan.at("report"),&cs=plan.at("contacts");
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  int proposals=0,proposal_limit=900;
  auto crop=[&](const json &c,double lo,double hi){auto d=c;json path=json::array();knot(path,lo,at(c,lo));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);knot(path,hi,at(c,hi));d["startMs"]=lo;d["endMs"]=hi;d["path"]=path;return d;};
  auto admit=[&](const std::function<json(double,double,double,double)> &make,const char *method,const std::string &source,bool joint=false,double second_probe=-1,double first_probe=-1,bool third_only=false)->std::optional<json>{
    repair_checkpoint();if(++proposals>proposal_limit)return {};json c=make(0.,0.,0.,0.);if(c.is_null()||std::any_of(c.at("contacts").begin(),c.at("contacts").end(),[](const json &v){return v.is_null();}))return {};auto r=check(s,c);
    // A compound edit is admitted only against the original ledger. Intermediate
    // regressions are proposal evidence, never a relaxed admission baseline.
    std::map<std::string,json> cleanup;
    std::optional<json> refresh_original;std::string refresh_id;
    if(causal_depth==1&&!strict_progress(old,r,hit_ids(r))&&
       r.at("issues").size()<=old.at("issues").size()+24&&
       ([&]{auto hits=hit_ids(old);for(const auto &h:hit_ids(r))if(!hits.count(h))return true;return r.at("issues").size()<old.at("issues").size();}())){
      auto accept_cleanup=[&](json trial){auto report=check(s,trial);
        if(!strict_progress(old,report,hit_ids(report)))return false;
        for(const auto &v:trial.at("contacts")){
          auto original=std::find_if(c.at("contacts").begin(),c.at("contacts").end(),[&](const json &q){return q.at("id")==v.at("id");});
          if(original==c.at("contacts").end()||*original!=v)cleanup[v.at("id")]=v;
        }c=std::move(trial);r=std::move(report);return true;};
      // Close newly introduced acquisitions on long as well as short contacts.
      // Keep intermediate edits local to this transaction; only the final
      // report is admitted against the original complete ledger.
      {
        auto trial=c;auto report=r;bool edited=false;
        auto penalty=[&](const json &q){auto hits=hit_ids(q);std::size_t lost=0;for(const auto &id:hit_ids(old))lost+=!hits.count(id);
          return 16*lost+q.at("issues").size()+q.at("timelineAudit").at("ambiguities").size();};
        for(int step=0;step<6&&!strict_progress(old,report,hit_ids(report));++step){
          json events=report.at("timelineAudit").at("ambiguities");
          for(const auto &e:report.at("issues"))if(e.at("rule")=="E006"||e.at("rule")=="T003"){
            bool existing=false;for(const auto &v:old.at("issues"))if(v.at("rule")==e.at("rule")&&v.at("sources")==e.at("sources"))existing=true;
            if(!existing||e.at("rule")=="E006"){
              events.push_back({{"timeMs",e.at("startMs")},{"sources",e.at("sources")}});
              for(const auto &d:report.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("timeMs").get<double>()<=e.at("startMs").get<double>()&&d.at("timeMs").get<double>()>e.at("startMs").get<double>()-1000){
                json sources=json::array();for(auto ai:s.arc_objects)if(s.present(s.objects[ai],d.at("timeMs")))sources.push_back(s.objects[ai].id);
                events.push_back({{"timeMs",d.at("timeMs")},{"contact",d.at("contact")},{"sources",sources}});
              }
            }
          }
          std::optional<json> chosen;json chosen_report;auto score=penalty(report);
          for(const auto &event:events){double time=event.at("timeMs");
            for(std::size_t i=0;i<trial.at("contacts").size();++i){const auto &contact=trial.at("contacts")[i];
              if(contact.at("finger")!="L.index"&&contact.at("finger")!="R.index")continue;
              if(event.contains("contact")&&event.at("contact")!=contact.at("id"))continue;
              double start=contact.at("startMs"),end=contact.at("endMs");if(time<start||time>end)continue;
              for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!s.present(o,time))continue;
                bool matched=false;
                if(event.contains("sources")&&event.at("sources").is_array())
                  matched=std::find(event.at("sources").begin(),event.at("sources").end(),o.id)!=event.at("sources").end();
                else if(event.contains("source")&&event.at("source").is_string())
                  matched=(event.at("source").get<std::string>()==o.id);
                if(!matched)continue;
                for(double dx:{.20,-.20,.18,-.18})for(double dy:{0.,.10,-.22}){
                  repair_checkpoint();double lo=std::max(start+(contact.at("pressSource").is_null()?0:8.001),time-24),hi=std::min(end,time+48);
                  if(lo>=hi)continue;auto next=trial;json path=json::array();double depart=std::max(start,lo-4);
                  for(const auto &k:contact.at("path"))if(k.at("timeMs").get<double>()<depart)path.push_back(k);knot(path,depart,at(contact,depart));
                  for(double t=lo;t<hi;t+=4){auto q=s.target(o,t);q[0]+=dx;q[1]+=dy;knot(path,t,q);}auto q=s.target(o,hi);q[0]+=dx;q[1]+=dy;knot(path,hi,q);
                  double ret=std::min(end,hi+4);knot(path,ret,at(contact,ret));for(const auto &k:contact.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);
                  next["contacts"][i]["path"]=path;auto nr=check(s,next);auto value=penalty(nr);
                  if(value<score){chosen=std::move(next);chosen_report=std::move(nr);score=value;}
                }
              }
            }
          }
          if(!chosen)break;trial=std::move(*chosen);report=std::move(chosen_report);edited=true;
        }
        if(edited)accept_cleanup(std::move(trial));
      }
      // Follow the actual dye history, including distant acquisitions. Propose
      // offsets inside the press Source box; full replay rejects unwanted dye
      // or competing-target consumption, including effects after this contact.
      std::set<std::string> seen;int searched=0;bool done=strict_progress(old,r,hit_ids(r));
      json stage_dye=r.at("timelineAudit").at("dye");
      std::vector<double> failures;
      for(const auto &e:r.at("issues")){
        bool existing=false;for(const auto &oe:old.at("issues"))if(e.at("rule")==oe.at("rule")&&e.at("sources")==oe.at("sources"))existing=true;
        if(!existing)failures.push_back(e.at("startMs"));
      }
      for(const auto &e:r.at("timelineAudit").at("ambiguities"))
        if(std::find(old.at("timelineAudit").at("ambiguities").begin(),old.at("timelineAudit").at("ambiguities").end(),e)==old.at("timelineAudit").at("ambiguities").end())failures.push_back(e.at("timeMs"));
      for(const auto &v:c.at("contacts"))if(!v.at("pressSource").is_null())
        for(double t:failures)if(std::abs(v.at("startMs").get<double>()-t)<500){
          stage_dye.push_back({{"kind","acquire"},{"contact",v.at("id")},{"timeMs",v.at("startMs")}});break;
        }
      if(std::string(method)=="joint-idle-protected-refresh")stage_dye=json::array();
      for(const auto &d:stage_dye){
        if(done)break;if(d.at("kind")!="acquire"||!d.contains("contact"))continue;
        std::string id=d.at("contact");if(!seen.insert(id+d.at("timeMs").dump()).second)continue;
        auto ci=std::find_if(c.at("contacts").begin(),c.at("contacts").end(),[&](const json &q){return q.at("id")==id;});
        if(ci==c.at("contacts").end())continue;
        bool causal=false;for(double time:failures)if(d.at("timeMs").get<double>()<=time+25&&time<=ci->at("endMs").get<double>()+1000)causal=true;
        if(!causal)continue;if(++searched>6)break;
        auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==ci->at("pressSource");});
        if(ci->at("pressSource").is_null())for(const auto &h:r.at("judgmentHits"))if(h.at("contact")==id){auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &q){return q.id==h.at("source");});if(o!=s.objects.end())target=o;}
        if(target==s.objects.end())continue;auto index=std::distance(c.at("contacts").begin(),ci);auto contact=*ci;double t=contact.at("startMs");
        for(double dx:{0.,-.1,.1,-.2,.2,-.3,.3}){if(done)break;for(double dy:{0.,-.1,.1,-.2,.2,-.3,.3}){
          repair_checkpoint();Point q{target->point[0]+dx,target->point[1]+dy};if(!s.accepts(*target,q,t))continue;
          auto trial=c;
          double acquire=d.at("timeMs");
          if(acquire>t+8+phase){
            json path=json::array();double depart=acquire-4;
            for(const auto &k:contact.at("path"))if(k.at("timeMs").get<double>()<depart)path.push_back(k);
            knot(path,depart,at(contact,depart));knot(path,acquire,q);knot(path,contact.at("endMs"),q);trial["contacts"][index]["path"]=path;
          }else for(auto &k:trial["contacts"][index]["path"])k["point"]=q;
          if(accept_cleanup(std::move(trial))){done=true;break;}
        }}
      }
      // Consume an extra protection token with a real protected lift and
      // reentry. These are joint edits, never an admitted intermediate plan.
      double changed_at=1e100;auto baseline_hits=hit_ids(old);
      for(const auto &h:r.at("judgmentHits"))if(!baseline_hits.count(h.at("judgment")))changed_at=std::min(changed_at,h.at("timeMs").get<double>());
      auto refresh_dye=r.at("timelineAudit").at("dye");
      if(!done)for(const auto &d:refresh_dye){
        if(done)break;if(d.at("kind")!="group-protection")continue;
        double time=d.at("timeMs");int color=d.at("color");
        bool baseline=false;for(const auto &oe:old.at("timelineAudit").at("dye"))if(oe.at("color")==color&&oe.at("timeMs").get<double>()<=time){if(oe.at("kind")=="group-protection")baseline=true;if(oe.at("kind")=="protected-up")baseline=false;}
        if(time<changed_at)continue;
        for(std::size_t k=0;k<c.at("contacts").size()&&!done;++k){auto active=c.at("contacts")[k];double a=active.at("startMs"),b=active.at("endMs");
          if(active.at("finger")!="L.index"&&active.at("finger")!="R.index")continue;
          if(a>=time||b<time+8*phase)continue;
          for(double refresh:{time+6*phase,time+4*phase,time+8*phase}){
            if(refresh+3*phase>=b)continue;auto trial=c;
            auto left=crop(active,a,refresh),right=crop(active,refresh+3*phase,b);
            right["id"]=active.at("id").get<std::string>()+"/protection-refresh";right["pressSource"]=nullptr;
            trial["contacts"][k]=left;trial["contacts"].push_back(right);
            if(accept_cleanup(trial)){refresh_original=active;refresh_id=active.at("id");done=true;break;}
          }
        }
      }
      if(!done){auto trial=c;trial["report"]=r;json chained=json::array();
        if(auto fixed=causal_repair(s,trial,chained))accept_cleanup(*fixed);
      }
    }
    auto nominal=hit_ids(r);
    auto progresses=[&](const json &report,bool variant=false){
      auto ledger=report;
      if(variant&&first_probe>=0&&std::string(method)=="resolve-j010-exact-discrete-shift"){
        // The nominal checker already certifies the complete phase margin.
        // Probe replays certify Pure hits, not a second nested phase margin.
        std::set<std::string> moved;
        for(const auto &contact:c.at("contacts"))if(contact.at("id")==source)
          for(const auto &h:r.at("judgmentHits"))if(h.at("source")==contact.at("pressSource"))moved.insert(h.at("judgment"));
        auto &warnings=ledger["warnings"];
        warnings.erase(std::remove_if(warnings.begin(),warnings.end(),[&](const json &w){return w.at("rule")=="T002"&&moved.count(w.value("judgment",std::string()));}),warnings.end());
      }
      return strict_progress(old,ledger,nominal)&&
      (std::string(method).rfind("resolve-j010-exact",0)!=0||report.at("timelineAudit").at("ambiguities").size()<old.at("timelineAudit").at("ambiguities").size());};
    if(!progresses(r)||!preserves_extra_boundary(s,boundary,c,r,false)){
      if(audit.size()<64){json lost=json::array();auto now=hit_ids(r);for(const auto &h:old.at("judgmentHits"))if(!now.count(h.at("judgment"))&&lost.size()<3)lost.push_back(h);
        audit.push_back({{"method",method},{"source",source},{"status","nominal-rejected"},{"lostHits",lost},{"issues",r.at("issues")},{"ambiguities",r.at("timelineAudit").at("ambiguities").size()}});}
      return {};
    }
    json w={{"method",method},{"source",source},{"phaseVariants",json::array()},{"cleanupContacts",json::array()}};for(const auto &[id,contact]:cleanup)w["cleanupContacts"].push_back(id);bool ok=true;
    double probe=second_probe<0?phase:second_probe;
    double first=first_probe<0?phase:first_probe;
    for(double a:{-first,0.,first})for(double b:{-probe,0.,probe})for(double x:(joint||refresh_original.has_value())?std::vector<double>{-phase,0.,phase}:std::vector<double>{0.})for(double y:((joint&&!third_only)||refresh_original.has_value())?std::vector<double>{-phase,0.,phase}:std::vector<double>{0.}){
      repair_checkpoint();auto v=make(a,b,x,y);if(v.is_null()||std::any_of(v.at("contacts").begin(),v.at("contacts").end(),[](const json &q){return q.is_null();})){w["status"]="inverted-window";audit.push_back(w);return {};}for(auto &contact:v["contacts"])if(cleanup.count(contact.at("id")))contact=cleanup.at(contact.at("id"));
      for(const auto &[id,contact]:cleanup)if(std::none_of(v.at("contacts").begin(),v.at("contacts").end(),[&](const json &q){return q.at("id")==id;}))v["contacts"].push_back(contact);
      if(refresh_original)for(auto &contact:v["contacts"]){
        if(contact.at("id")==refresh_id)contact=crop(*refresh_original,contact.at("startMs"),contact.at("endMs").get<double>()+x);
        if(contact.at("id")==refresh_id+"/protection-refresh"){auto id=contact.at("id");contact=crop(*refresh_original,contact.at("startMs").get<double>()+y,contact.at("endMs"));contact["id"]=id;contact["pressSource"]=nullptr;}
      }
      auto q=check(s,v);bool pass=progresses(q,true)&&preserves_extra_boundary(s,boundary,v,q,false);ok&=pass;w["phaseVariants"].push_back({{"shiftsMs",{a,b,x,y}},{"passed",pass}});
      if(!pass){w["status"]="rejected";audit.push_back(w);return {};}
    }
    if(std::string(method)=="SharedPrefixThenOrderedVisits"||std::string(method)=="PeelAfterPhysicalDown"){
      for(const auto &original:c.at("contacts")){
        bool selected=original.at("id")==source;
        if(std::string(method)=="PeelAfterPhysicalDown"&&!selected)for(const auto &event:old.at("timelineAudit").at("ambiguities"))
          for(const auto &id:event.value("contacts",json::array()))if(id==original.at("id"))selected=true;
        if(!selected||original.at("pressSource").is_null())continue;
        for(double down:{-5.,0.,5.})for(double up:{-phase,0.,phase}){
          if(std::string(method)=="PeelAfterPhysicalDown"&&original.at("id")==source)continue;
          repair_checkpoint();auto v=c;double start=original.at("startMs").get<double>()+down,end=original.at("endMs").get<double>()+up;
          json path=json::array();knot(path,start,at(original,original.at("startMs")));
          for(const auto &k:original.at("path")){double t=k.at("timeMs");if(t<=original.at("startMs").get<double>())continue;
            if(t<=original.at("startMs").get<double>()+.25+eps)t+=down;
            if(t>start&&t<end)knot(path,t,k.at("point").get<Point>());
          }knot(path,end,at(original,end));
          for(auto &contact:v["contacts"])if(contact.at("id")==original.at("id")){contact["startMs"]=start;contact["endMs"]=end;contact["path"]=path;}
          auto report=check(s,v);bool pass=progresses(report,true)&&preserves_extra_boundary(s,boundary,v,report,false);
          w["physicalEndpointVariants"].push_back({{"contact",original.at("id")},{"downShiftMs",down},{"upShiftMs",up},{"passed",pass}});
          if(!pass){w["status"]="rejected";audit.push_back(w);return {};}
        }
      }
    }
    w["status"]=ok?"replay-admissible":"rejected";audit.push_back(w);if(ok){c["report"]=r;return c;}return {};
  };
  auto base=[](const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";};
  // Exact local geometry is a proposal source only; admit owns nominal and
  // all nine independent seam replays. Stationary paths are subdivided too.
  auto detour=[&](const json &c,double lo,double hi,Point q){
    auto d=c;double start=c.at("startMs"),end=c.at("endMs");
    lo=std::clamp(lo,start,end);hi=std::clamp(hi,start,end);if(lo>=hi)return json(nullptr);json path=json::array();
    double dwell=start+(c.at("pressSource").is_null()?0:8);
    double depart=std::min(lo,std::max(dwell,lo-4));
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<depart)path.push_back(k);
    if(depart<lo)knot(path,depart,at(c,depart));
    knot(path,lo,q);knot(path,hi,q);
    double ret=std::min(end,hi+4);if(ret>hi)knot(path,ret,at(c,ret));
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);
    d["path"]=path;return d;
  };
  // Source same-color closure; score successors may cross colors.
  auto chain=[&](const judgment::Object *seed){
    std::vector<const judgment::Object*> out{seed};
    for(std::size_t k=0;k<out.size();++k)for(auto ai:s.arc_objects){const auto &o=s.objects[ai];
      if(o.arc.color!=seed->arc.color||std::find(out.begin(),out.end(),&o)!=out.end())continue;
      if(judgment::connected(out[k]->arc,o.arc)||judgment::connected(o.arc,out[k]->arc))out.push_back(&o);
    }return out;
  };
  auto moving=[&](const json &c,const std::vector<const judgment::Object*> &track,double lo,double hi,int bias){
    auto d=c;double start=c.at("startMs"),end=c.at("endMs");
    double dwell=start+(c.at("pressSource").is_null()?0:8.001);
    lo=std::max({lo,start,dwell});hi=std::min(hi,end);if(lo>=hi)return d;
    json path=json::array();double depart=std::max(dwell,lo-4);
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<depart)path.push_back(k);
    knot(path,depart,at(c,depart));
    auto exclusive=[&](double t){
      const judgment::Object *target=nullptr;for(auto o:track)if(s.present(*o,t)&&(!target||o->time>target->time))target=o;
      if(!target){double distance=1e30;for(auto o:track){double d=std::min(std::abs(t-o->time),std::abs(t-o->end));if(d<distance){distance=d;target=o;}}}
      if(!target)return at(c,t);Point centre=s.target(*target,t),best=centre;if(bias==1)return centre;double score=-1e30;
      std::vector<const judgment::Object*> opponents;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color!=target->arc.color&&s.present(o,t))opponents.push_back(&o);}
      for(double dx:{0.,-.18,.18,-.20,.20})for(double dy:{0.,-.10,.10,-.24,.24,-.26,.26}){
        Point q{centre[0]+dx,centre[1]+dy};if(!s.accepts(*target,q,t))continue;
        double margin=1e3;bool outside=true;
        for(auto opponent:opponents){const auto &o=*opponent;
          if(s.accepts(o,q,t))outside=false;auto other=s.target(o,t);margin=std::min(margin,std::max(std::abs(q[0]-other[0])/(1.9/8.5),std::abs(std::clamp(q[1],1./8.5,5.5/8.5)-other[1])/(2.5/8.5)));
        }
        double value=std::min(margin,5.)-.2*std::hypot(dx,dy);
        if(value>score){score=value;best=q;}
      }return best;
    };
    for(double t=lo;t<hi;t+=2)knot(path,t,exclusive(t));knot(path,hi,exclusive(hi));
    double ret=std::min(end,hi+4);if(ret>hi)knot(path,ret,at(c,ret));
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);
    d["path"]=path;return d;
  };
  // A released owner may touch an earlier opposite branch before the
  // intended branch appears. Repair the causal acquisition, including short
  // interior visits; keep every prior down and the remainder of the route.
  if(judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&!e.at("sources").empty()){
    auto missing=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});if(missing==s.objects.end())continue;
    for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("color")!=missing->arc.color&&d.at("timeMs").get<double>()<e.at("startMs").get<double>()&&d.at("timeMs").get<double>()>e.at("startMs").get<double>()-judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>()){
      auto found=std::find_if(cs.begin(),cs.end(),[&](const json &c){return base(c)&&c.at("id")==d.at("contact");});if(found==cs.end())continue;auto i=std::size_t(found-cs.begin());double acquired=d.at("timeMs");
      for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color!=missing->arc.color||std::abs(o.time-acquired)>phase)continue;
        for(double dx:{.18,-.18,.20,-.20})for(double dy:{.10,0.,-.10}){
          auto make=[&](double a,double b,double,double){auto out=plan;double lo=std::max(o.time+8+a,cs[i].at("startMs").get<double>()+8.001),hi=std::min(o.time+6*phase+b,cs[i].at("endMs").get<double>()-4);if(lo>=hi)return json(nullptr);auto v=cs[i];json path=json::array();double depart=std::max(v.at("startMs").get<double>()+8.001,lo-4);for(const auto &k:v.at("path"))if(k.at("timeMs").get<double>()<depart)path.push_back(k);knot(path,depart,at(v,depart));
            for(double t=lo;t<hi;t+=4){auto p=s.target(o,t);p[0]+=dx;p[1]+=dy;knot(path,t,p);}auto p=s.target(o,hi);p[0]+=dx;p[1]+=dy;knot(path,hi,p);knot(path,hi+4,at(v,hi+4));for(const auto &k:v.at("path"))if(k.at("timeMs").get<double>()>hi+4)path.push_back(k);v["path"]=path;out["contacts"][i]=v;return out;};
          if(auto fixed=admit(make,"ExclusiveRouteWithProtectedSharedPrefix",missing->id))return fixed;
        }
      }
    }
  }
  // Preserve the shared onset margin, then move toward an exclusive low
  // corridor on the original clock. Both source choices remain proposals.
  if(low_corridor_fallback){for(const auto &event:old.at("timelineAudit").at("ambiguities")){
    if(!event.contains("contact"))continue;double e=event.at("timeMs");
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c)||c.at("id")!=event.at("contact"))continue;
      for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(!s.present(o,e))continue;
        bool matched=false;
        if(event.contains("sources")&&event.at("sources").is_array())
          matched=std::find(event.at("sources").begin(),event.at("sources").end(),o.id)!=event.at("sources").end();
        else if(event.contains("source")&&event.at("source").is_string())
          matched=(event.at("source").get<std::string>()==o.id);
        if(!matched)continue;
        double shared=o.time;for(auto ti:o.ticks)if(s.ticks[ti].time<e-24)shared=std::max(shared,s.ticks[ti].time);
        for(int mode:{0,1}){auto make=[&](double a,double b,double,double){auto out=plan;double start=c.at("startMs"),end=c.at("endMs");
          double lo=std::max(start+8,e-(mode?64:40)+a),hi=std::min(end-4,e+80+b);if(lo>=hi)return json(nullptr);json path=json::array();
          double depart=std::max(start,lo-4);for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<depart)path.push_back(k);knot(path,depart,at(c,depart));
          std::set<double> times;for(double t=lo;t<hi;t+=4)times.insert(t);for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>=lo&&k.at("timeMs").get<double>()<hi)times.insert(k.at("timeMs").get<double>());
          for(double t:times){auto q=mode?at(c,e):s.target(o,t);q[1]-=.22;
            if(mode&&shared+24<e-8){double w=std::clamp((t-shared-24)/(e-8-shared-24),0.,1.);auto r=at(c,t);q={r[0]+w*(q[0]-r[0]),r[1]+w*(q[1]-r[1])};}knot(path,t,q);
          }auto q=mode?at(c,e):s.target(o,hi);q[1]-=.22;knot(path,hi,q);knot(path,hi+4,at(c,hi+4));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi+4)path.push_back(k);out["contacts"][i]["path"]=path;return out;};
          if(auto fixed=admit(make,"SharedOnsetExclusiveLowCorridor",o.id))return fixed;
        }
      }
    }
  }return {};}
  // Preserve the shared Source prefix before withdrawing one owner. The peer
  // already exists; no extra finger or synthetic input is introduced here.
  std::vector<double> shared_events;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"||e.at("rule")=="E006")shared_events.push_back(e.at("startMs"));
  for(const auto &e:old.at("timelineAudit").at("ambiguities"))shared_events.push_back(e.at("timeMs"));
  std::sort(shared_events.begin(),shared_events.end());shared_events.erase(std::unique(shared_events.begin(),shared_events.end()),shared_events.end());
  auto follow_offset=[&](json c,const judgment::Object &o,double a,double b,Point offset){
    a=std::max(a,c.at("startMs").get<double>()+8);b=std::min(b,c.at("endMs").get<double>()-4);if(a>=b)return c;
    auto point=[&](double t){auto q=s.target(o,t);return Point{q[0]+offset[0],q[1]+offset[1]};};
    c=detour(c,a,b,point(a));json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<a)path.push_back(k);
    for(double t=a;t<b;t+=4)knot(path,t,point(t));knot(path,b,point(b));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>b)path.push_back(k);c["path"]=path;return c;
  };
  for(double e:shared_events)for(auto ai:s.arc_objects)for(auto bi:s.arc_objects){
    const auto &low=s.objects[ai],&high=s.objects[bi];
    if(low.arc.color==high.arc.color||std::abs(low.time-high.time)>eps||low.time>e||e-low.time>180||!s.present(low,e)||!s.present(high,e))continue;
    auto head=s.target(low,low.time),other=s.target(high,high.time);if(std::hypot(head[0]-other[0],head[1]-other[1])>eps)continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c)||c.at("startMs").get<double>()>e-80||c.at("endMs").get<double>()<e+240)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &peer=cs[j];if(!base(peer)||peer.at("finger")==c.at("finger")||peer.at("startMs").get<double>()>e-140||peer.at("endMs").get<double>()<e+180)continue;
        auto make=[&](double a,double b,double x,double y){auto out=plan;Point away{head[0],-.4};
          auto primary=detour(c,e-60+a,e+100+b,away);primary=follow_offset(primary,low,e+104+b,e+220+b,{.20,0});
          out["contacts"][i]=primary;out["contacts"][j]=follow_offset(peer,high,e-120+x,e+160+y,{-.18,0});return out;};
        if(auto fixed=admit(make,"SharedOnsetPeerTakeover",low.id,true))return fixed;
      }
      // Keep r(t) until onset+24, then blend continuously into the exclusive
      // point. Advancing a visit must not advance the shared head withdrawal.
      if(e-8<=low.time+24)continue;
      auto make=[&](double a,double b,double,double){auto out=plan;double lo=std::max(e-64+a,c.at("startMs").get<double>()+8),hi=std::min(e+48+b,c.at("endMs").get<double>()-4);
        auto q=at(c,e);q[1]-=.22;auto d=detour(c,lo,hi,q);if(d.is_null())return json(nullptr);json path=json::array();
        for(const auto &k:d.at("path"))if(k.at("timeMs").get<double>()<lo)path.push_back(k);
        for(double t=lo;t<hi;t+=4){double w=std::clamp((t-low.time-24)/(e-8-low.time-24),0.,1.);auto r=at(c,t);knot(path,t,{(1-w)*r[0]+w*q[0],(1-w)*r[1]+w*q[1]});}
        knot(path,hi,q);for(const auto &k:d.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);d["path"]=path;out["contacts"][i]=d;return out;};
      if(auto fixed=admit(make,"SharedOnsetLinearRamp",low.id))return fixed;
    }
  }
  // Recreate missing real downs only in a pre-acquisition gap, in one packet
  // transaction. Existing down identities stay on their original prefixes.
  std::set<double> missing_down_times;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001")for(const auto &o:s.objects)
    if((o.kind=="tap"||o.kind=="sky")&&!e.at("sources").empty()&&o.id==e.at("sources")[0])missing_down_times.insert(o.time);
  for(double time:missing_down_times){
    auto make=[&](double a,double b,double,double){auto out=plan;std::set<std::size_t> used;bool changed=false;
      for(auto oi:s.discrete_order){const auto &o=s.objects[oi];if(std::abs(o.time-time)>eps)continue;
        bool consumed=false;for(const auto &p:old.at("timelineAudit").at("physicalInputConsumptions"))if(p.at("source")==o.id)consumed=true;if(consumed)continue;
        for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];double start=c.at("startMs"),end=c.at("endMs"),cut=time-47+a,down=time+b;
          if(!base(c)||used.count(i)||start+8>=cut||end<=down+8)continue;
          bool dyed=false;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id")&&d.at("timeMs").get<double>()<time)dyed=true;
          bool duty=false;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()>=cut&&h.at("timeMs").get<double>()<time)duty=true;
          if(dyed||duty)continue;
          auto prefix=crop(c,start,cut),suffix=crop(c,down,end);suffix["id"]=c.at("id").get<std::string>()+"/pre-dye-down/"+o.id;suffix["pressSource"]=o.id;
          json path=json::array();knot(path,down,o.point);knot(path,down+8,o.point);for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>down+8)path.push_back(k);if(path.back().at("timeMs").get<double>()<end)knot(path,end,at(c,end));suffix["path"]=path;
          out["contacts"][i]=prefix;out["contacts"].push_back(suffix);used.insert(i);changed=true;break;
        }
      }return changed?out:json(nullptr);};
    if(auto fixed=admit(make,"SplitBeforeUnownedDownPacket",std::to_string(time),false,5))return fixed;
  }
  // A short real sky down can also witness a shared Arc head. Keep all eight
  // milliseconds of its down plateau, then extend its continuous obligation.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="T003")for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(std::find(e.at("sources").begin(),e.at("sources").end(),json(o.id))==e.at("sources").end())continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];double start=c.at("startMs"),end=c.at("endMs");if(!base(c)||c.at("pressSource").is_null()||end-start>8.01||!s.present(o,end))continue;
      auto make=[&](double a,double b,double,double){auto out=plan;double stop=o.end+24+b;for(const auto &q:cs)if(q.at("finger")==c.at("finger")&&q.at("startMs").get<double>()>=end&&q.at("id")!=c.at("id"))stop=std::min(stop,q.at("startMs").get<double>()-phase-8);
        if(stop<=end)return json(nullptr);auto d=c;d["endMs"]=stop;knot(d["path"],stop,at(c,end));d=follow_offset(d,o,std::max(end+4,o.time+24+a),stop-4,{0,0});out["contacts"][i]=d;return out;};
      if(auto fixed=admit(make,"SharedOnsetShortDownExtension",o.id))return fixed;
    }
  }
  // Fuse fragmented no-down calendars before proposing sparse visits. Retain
  // the earliest physical down and rebuild visits for both actual color owners.
  std::set<double> fusion_starts;
  for(const auto &e:old.at("issues"))if((e.at("rule")=="E001"||e.at("rule")=="E006")&&!e.at("sources").empty())for(const auto &o:s.objects)if(o.id==e.at("sources")[0]&&(o.kind=="arc"||o.kind=="hold"))fusion_starts.insert(o.time);
  for(double event:fusion_starts)for(double offset:{80.,100.,55.})for(double width:{50.,24.}){
    auto make=[&](double shift,double tail,double,double){auto out=plan;std::set<std::size_t> erased;bool fused=false;
      for(const auto &finger:{std::string("L.index"),std::string("R.index")}){
        std::vector<std::size_t> calendar;for(std::size_t i=0;i<cs.size();++i)if(cs[i].at("finger")==finger&&cs[i].at("endMs").get<double>()>=event-1200&&cs[i].at("startMs").get<double>()<=event+2600)calendar.push_back(i);
        std::sort(calendar.begin(),calendar.end(),[&](auto i,auto j){return cs[i].at("startMs").template get<double>()<cs[j].at("startMs").template get<double>();});
        if(calendar.empty())continue;std::size_t first=0;while(first+1<calendar.size()&&cs[calendar[first]].at("endMs").get<double>()<event-200)++first;
        // Include the previous true-down episode if only continuation fragments
        // lead into the missing window.
        while(first>0&&cs[calendar[first]].at("pressSource").is_null()&&cs[calendar[first-1]].at("endMs").get<double>()+1000>=cs[calendar[first]].at("startMs").get<double>())--first;
        std::size_t last=first;while(last+1<calendar.size()&&cs[calendar[last+1]].at("pressSource").is_null()&&cs[calendar[last+1]].at("startMs").get<double>()<=cs[calendar[last]].at("endMs").get<double>()+1000)++last;
        if(last==first)continue;auto joined=cs[calendar[first]];double start=joined.at("startMs"),begin=std::max(start+8,event-200),stop=cs[calendar[last]].at("endMs").get<double>()+tail;
        int color=-1;double latest=-1e100;std::set<std::string> ids;
        for(std::size_t k=first;k<=last;++k)ids.insert(cs[calendar[k]].at("id"));
        for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&ids.count(d.at("contact"))&&d.at("timeMs").get<double>()<=event+200&&d.at("timeMs").get<double>()>latest){color=d.at("color");latest=d.at("timeMs");}
        if(color<0)continue;std::vector<const judgment::Object*> track;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color==color&&o.end>=begin&&o.time<=stop)track.push_back(&o);}if(track.empty())continue;
        json path=joined.at("path");for(std::size_t k=first+1;k<=last;++k){const auto &c=cs[calendar[k]];for(const auto &n:c.at("path"))if(n.at("timeMs").get<double>()>path.back().at("timeMs").get<double>())path.push_back(n);erased.insert(calendar[k]);}
        if(stop<=path.front().at("timeMs").get<double>())return json(nullptr);while(!path.empty()&&path.back().at("timeMs").get<double>()>=stop)path.erase(path.end()-1);knot(path,stop,at(cs[calendar[last]],stop));joined["endMs"]=stop;joined["path"]=path;joined=moving(joined,track,begin+shift,stop-1,0);
        std::set<std::string> duties;for(const auto &h:old.at("judgmentHits"))if(ids.count(h.at("contact")))duties.insert(h.at("source"));
        for(auto hi:s.hold_objects){const auto &h=s.objects[hi];if(!duties.count(h.id))continue;
          // Greedy window coverage: an odd tick is omitted only when the prior
          // visit intersects its complete phase-inset acceptance window.
          for(std::size_t j=0;j<h.ticks.size();++j){const auto &tick=s.ticks[h.ticks[j]];double v=tick.time+offset+shift;
            if(j%2){double prior=s.ticks[h.ticks[j-1]].time+offset+shift;bool covered=false;for(auto w:tick.contact_windows)if(prior-width/2+phase<=w[1]&&prior+width/2-phase>=w[0])covered=true;if(covered)continue;}
            if(v-width/2<begin||v+width/2>=stop)continue;joined=detour(joined,v-width/2,v+width/2,h.point);
          }
        }
        out["contacts"][calendar[first]]=joined;fused=true;
      }
      if(!fused)return json(nullptr);for(auto it=erased.rbegin();it!=erased.rend();++it)out["contacts"].erase(out["contacts"].begin()+*it);return out;};
    if(auto fixed=admit(make,"ContinuousOwnerFragmentedCalendarFusion",std::to_string(event)))return fixed;
  }
  // Offset windows retain every original knot and use actual Source acceptance.
  auto offset_window=[&](const json &c,double lo,double hi,Point delta){
    double start=c.at("startMs"),end=c.at("endMs");lo=std::max(lo,start);hi=std::min(hi,end);
    if(lo>=hi)return json(nullptr);auto out=c;std::set<double> times{start,end,lo,hi};
    if(lo+4<hi)times.insert(lo+4);if(hi-4>lo)times.insert(hi-4);
    for(const auto &k:c.at("path"))times.insert(k.at("timeMs").get<double>());json path=json::array();
    for(double t:times){auto q=at(c,t);double w=0;
      if(t>=lo&&t<=hi){w=1;if(lo>start)w=std::min(w,(t-lo)/4);if(hi<end)w=std::min(w,(hi-t)/4);}
      q[0]+=delta[0]*w;q[1]+=delta[1]*w;knot(path,t,q);
    }out["path"]=path;return out;
  };
  // Fix the withdrawal on the original clock before extending a shared
  // onset. Moving the withdrawal with the new start loses the shared tick.
  const bool exclusive_enabled=judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true);
  for(const auto &event:old.at("timelineAudit").at("ambiguities")){
    if(!exclusive_enabled)continue;
    double e=event.at("timeMs");
    bool shared_onset=false;
    for(auto ai:s.arc_objects)for(auto bi:s.arc_objects){const auto &a=s.objects[ai],&b=s.objects[bi];
      if(a.arc.color==b.arc.color||std::abs(a.time-b.time)>eps||!s.present(a,e)||!s.present(b,e))continue;
      auto p=s.target(a,a.time),q=s.target(b,b.time);
      if(std::hypot(p[0]-q[0],p[1]-q[1])<eps)shared_onset=true;
    }
    if(!shared_onset)continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];
      if(!base(c)||!c.at("pressSource").is_null())continue;
      double start=c.at("startMs"),end=c.at("endMs");
      if(e<start||e>start+6*phase||e+4*phase+.1>=end)continue;
      double begin=start-2*phase;
      for(const auto &p:cs)if(p.at("finger")==c.at("finger")&&p.at("id")!=c.at("id")&&p.at("endMs").get<double>()<=start)
        begin=std::max(begin,p.at("endMs").get<double>()+phase+1);
      if(begin>=start)continue;
      double lo=std::max(start+.25,e-2*phase),hi=e+4*phase;
      auto make=[&](double a,double b,double,double){auto out=plan;auto v=c;json path=json::array();
        knot(path,begin+a,at(c,start));
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo-.1)path.push_back(k);
        knot(path,lo-.1,at(c,lo-.1));knot(path,lo,{.5,-.4});knot(path,hi,{.5,-.4});knot(path,hi+.1,at(c,hi+.1));
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi+.1&&k.at("timeMs").get<double>()<end+b)path.push_back(k);
        knot(path,end+b,at(c,end+b));v["startMs"]=begin+a;v["endMs"]=end+b;v["path"]=path;out["contacts"][i]=v;return out;};
      if(auto fixed=admit(make,"EarlySharedOnsetFixedWithdrawal",c.at("id")))return fixed;
    }
  }
  // A long real-down contact needs an interior exclusive visit, not a new
  // physical episode. Preserve all geometry outside the two four-ms ramps.
  for(const auto &event:old.at("timelineAudit").at("ambiguities")){
    if(!exclusive_enabled)continue;
    double e=event.at("timeMs");
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];
      if(!base(c)||e-24-phase-4<c.at("startMs").get<double>()+8||e+48+phase+4>c.at("endMs").get<double>())continue;
      for(auto ai:s.arc_objects){const auto &o=s.objects[ai];
        if(!s.present(o,e)||s.target(o,e)[1]<.5||!s.accepts(o,at(c,e),e))continue;
        for(double dx:{.22,-.22}){
          auto make=[&](double a,double b,double,double){auto out=plan;auto v=c;double lo=e-24+a,hi=e+48+b;json path=json::array();
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo-4)path.push_back(k);knot(path,lo-4,at(c,lo-4));
            for(double t=lo;t<hi;t+=4){auto q=s.target(o,t);q[0]+=dx;knot(path,t,q);}auto q=s.target(o,hi);q[0]+=dx;knot(path,hi,q);
            knot(path,hi+4,at(c,hi+4));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi+4)path.push_back(k);
            v["path"]=path;out["contacts"][i]=v;return out;};
          if(auto fixed=admit(make,"LongContactHighArcExclusiveOffset",c.at("id")))return fixed;
        }
      }
    }
  }
  // Short opposing branches use the existing opposite index's physical
  // presence. Both contacts and every real down keep their identities.
  for(auto ai:s.arc_objects){const auto &o=s.objects[ai];
    if(!exclusive_enabled)continue;
    if(o.end-o.time>50||o.end<=o.time)continue;
    bool relevant=false;for(const auto &e:old.at("issues"))if(e.at("startMs").get<double>()<=o.end+50&&e.at("endMs").get<double>()>=o.time-50)relevant=true;
    for(const auto &e:old.at("timelineAudit").at("ambiguities"))if(std::abs(e.at("timeMs").get<double>()-o.time)<80)relevant=true;
    if(!relevant)continue;
    for(auto bi:s.arc_objects){const auto &other=s.objects[bi];if(other.arc.color==o.arc.color||std::abs(other.time-o.time)>1||std::abs(other.end-o.end)>1)continue;
      auto q=s.target(o,(o.time+o.end)/2),r=s.target(other,(o.time+o.end)/2);
      if(q[0]<=r[0])continue;q[0]+=.15;r[0]-=.15;
      for(std::size_t i=0;i<cs.size();++i)for(std::size_t j=0;j<cs.size();++j){
        if(i==j||!base(cs[i])||!base(cs[j])||cs[i].at("finger")==cs[j].at("finger"))continue;
        if(cs[i].at("startMs").get<double>()+8>=o.time-48||cs[i].at("endMs").get<double>()<o.end+48)continue;
        if(cs[j].at("startMs").get<double>()+8>=o.time-72||cs[j].at("endMs").get<double>()<o.time-200||cs[j].at("endMs").get<double>()>o.end+48)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;
          out["contacts"][i]=detour(cs[i],o.time-24+a,o.end+24+b,q);
          auto v=cs[j];double end=o.end+48+b;v["endMs"]=end;knot(v["path"],end,at(cs[j],cs[j].at("endMs")));
          out["contacts"][j]=detour(v,o.time-48+a,end,r);return out;};
        if(auto fixed=admit(make,"ShortBifurcationOppositeExtension",cs[j].at("id")))return fixed;
      }
    }
  }
  for(const auto &event:old.at("timelineAudit").at("ambiguities")){
    double time=event.at("timeMs");std::vector<std::size_t> active;
    std::vector<const judgment::Object*> arcs;
    for(auto ai:s.arc_objects)if(s.present(s.objects[ai],time))arcs.push_back(&s.objects[ai]);
    for(std::size_t i=0;i<cs.size();++i)if(base(cs[i])&&cs[i].at("startMs").get<double>()<=time&&cs[i].at("endMs").get<double>()>=time)active.push_back(i);
    // PeelAfterPhysicalDown freezes the genuine press and leaves before acquisition.
    if(event.at("kind")=="simultaneous-touch-priority")for(auto i:active){const auto &c=cs[i];
      double start=c.at("startMs"),end=c.at("endMs");if(c.at("pressSource").is_null()||time<=start+.25||time>start+8||end-start>2*phase)continue;
      bool consumed=false;for(const auto &h:old.at("timelineAudit").at("physicalInputConsumptions"))if(h.at("source")==c.at("pressSource"))consumed=true;
      if(!consumed)continue;end=std::max(end,start+16);
      for(double dx:{.6,-.6,1.,-1.}){auto q=at(c,start);q[0]+=dx;bool outside=true;
        for(auto o:arcs)if(s.accepts(*o,q,time))outside=false;if(!outside)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;auto v=c;json path=json::array();knot(path,start+a,at(c,start));knot(path,start+a+.25,q);knot(path,end+b,q);v["startMs"]=start+a;v["endMs"]=end+b;v["path"]=path;out["contacts"][i]=v;return out;};
        if(auto fixed=admit(make,"PeelAfterPhysicalDown",c.at("id"),false,5,5))return fixed;
      }
    }
    // OrderAcquisitionWithYieldingPeer needs just one exclusive acquirer.
    if(active.size()==2)for(int side:{0,1}){auto i=active[side],j=active[1-side];const auto &c=cs[i],&peer=cs[j];
      if(c.at("finger")==peer.at("finger"))continue;
      for(double dx:{-.50,.50})for(Point shift:std::array<Point,4>{{{0,-.12},{0,.12},{-.24,0},{.24,0}}}){
        auto p=at(c,time),q=at(peer,time);p[0]+=dx;q[0]+=shift[0];q[1]+=shift[1];bool outside=true;std::set<int> colors;
        for(auto o:arcs){if(s.accepts(*o,p,time))outside=false;if(s.accepts(*o,q,time))colors.insert(o->arc.color);}
        if(!outside||colors.size()!=1)continue;
        auto make=[&](double a,double b,double x,double y){auto out=plan;
          out["contacts"][i]=offset_window(c,time-4*phase+a,time+4*phase+b,Point{dx,0});
          out["contacts"][j]=offset_window(peer,time-4*phase+x,time+4*phase+y,shift);return out;};
        if(auto fixed=admit(make,"OrderAcquisitionWithYieldingPeer",c.at("id"),true))return fixed;
      }
    }
    // SharedPrefixThenOrderedVisits separates a real gray down from later duties.
    if(event.contains("contact")&&arcs.size()>=2){auto found=std::find_if(active.begin(),active.end(),[&](auto k){return cs[k].at("id")==event.at("contact");});if(found==active.end())continue;auto i=*found;const auto &c=cs[i];double start=c.at("startMs"),end=c.at("endMs");
      if(c.at("pressSource").is_null()||time-start>phase||time<start)continue;
      double stop=std::max(end,start+5*phase);for(const auto &next:cs)if(next.at("finger")==c.at("finger")&&next.at("startMs").get<double>()>start)stop=std::min(stop,next.at("startMs").get<double>()-phase-3);
      for(int order:{0,1})for(double spread:{.3,.5,.7}){auto left=at(c,start),right=left;
        left[0]+=(order?1:-1)*spread;right[0]+=(order?-1:1)*(1.-spread);
        auto make=[&](double a,double b,double,double){auto out=plan;auto v=c;double finish=stop+b;if(finish<=start+9)return json(nullptr);json path=json::array();
          knot(path,start,at(c,start));knot(path,start+.25,at(c,start+8));knot(path,start+9,left);if(start+30+a<finish)knot(path,start+30+a,left);if(start+50+a<finish)knot(path,start+50+a,right);knot(path,finish,right);v["endMs"]=finish;v["path"]=path;out["contacts"][i]=v;return out;};
        if(auto fixed=admit(make,"SharedPrefixThenOrderedVisits",c.at("id")))return fixed;
      }
    }
  }
  const bool unresolved_ambiguities=!old.at("timelineAudit").at("ambiguities").empty();
  // Joint post-grey acquisition and bounded trajectory permutations. Infer
  // desired colors from future actual geometry; sources labels are irrelevant.
  std::set<std::string> episode_pairs;
  for(const auto &acq:old.at("timelineAudit").at("dye"))if(!unresolved_ambiguities&&acq.at("kind")=="acquire"){
    double time=acq.at("timeMs");bool relevant=false;
    for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&e.at("startMs").get<double>()>=time&&e.at("startMs").get<double>()<time+3500){
      bool superseded=false;for(const auto &next:old.at("timelineAudit").at("dye"))if(next.at("kind")=="acquire"&&next.at("contact")==acq.at("contact")&&next.at("timeMs").get<double>()>time&&next.at("timeMs").get<double>()<=e.at("startMs").get<double>())superseded=true;
      if(!superseded)relevant=true;
    }
    if(!relevant)continue;
    for(std::size_t i=0;i<cs.size();++i)if(base(cs[i])&&cs[i].at("id")==acq.at("contact"))for(std::size_t j=0;j<cs.size();++j){
      if(j==i||!base(cs[j])||cs[j].at("finger")==cs[i].at("finger")||cs[j].at("startMs").get<double>()>time||cs[j].at("endMs").get<double>()<=time)continue;
      std::string key=json::array({std::min(i,j),std::max(i,j),time}).dump();if(!episode_pairs.insert(key).second)continue;
      double limit=std::min(cs[i].at("endMs").get<double>(),cs[j].at("endMs").get<double>()),last=time;
      double grey_limit=limit;
      for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("timeMs").get<double>()>time+4*phase&&(d.at("kind")=="proximity-release"||d.at("kind")=="acquire"))grey_limit=std::min(grey_limit,d.at("timeMs").get<double>()-2*phase);
      const judgment::Object *need[2]={nullptr,nullptr};double first[2]={1e30,1e30};
      for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&e.at("startMs").get<double>()>=time&&e.at("startMs").get<double>()<limit){
        auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});if(o==s.objects.end())continue;
        double t=(e.at("startMs").get<double>()+e.at("endMs").get<double>())/2;
        for(int side:{0,1})if(s.accepts(*o,at(cs[side?j:i],t),t)&&t<first[side]){need[side]=&*o;first[side]=t;}
        last=std::max(last,e.at("endMs").get<double>());
      }
      std::vector<int> assignments{0,1};if(need[0]&&need[0]->arc.color==1)std::reverse(assignments.begin(),assignments.end());
      for(int assignment:assignments)for(double duration:{4*phase,6*phase}){
        auto make=[&](double a,double b,double,double){auto out=plan;
          for(int side:{0,1}){auto index=side?j:i;const judgment::Object *seed=nullptr;
            for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color==(side?1-assignment:assignment)&&s.present(o,time))seed=&o;}
            if(!seed)return json(nullptr);
            out["contacts"][index]=moving(cs[index],chain(seed),time-phase+a,time+duration+b,-1);
            double end=cs[index].at("endMs"),stop=end;const judgment::Object *tail=nullptr;
            for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&e.at("startMs").get<double>()>=end-phase&&e.at("startMs").get<double>()<end+4*phase){
              for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id==e.at("sources")[0]&&o.arc.color==seed->arc.color){tail=&o;stop=std::max(stop,e.at("startMs").get<double>()+6*phase);}}}
            if(tail){stop+=b;auto &c=out["contacts"][index];auto &path=c["path"];
              for(double t=end+4;t<stop;t+=4)knot(path,t,s.target(*tail,t));knot(path,stop,s.target(*tail,stop));c["endMs"]=stop;
            }
          }return out;};
        if(auto fixed=admit(make,"ReacquireExclusivePair",acq.at("contact")))return fixed;
      }
      double prefix=std::max(cs[i].at("startMs").get<double>()+(cs[i].at("pressSource").is_null()?0:8.001),cs[j].at("startMs").get<double>()+(cs[j].at("pressSource").is_null()?0:8.001));
      std::vector<double> exits;
      for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("timeMs").get<double>()>last+phase&&d.at("timeMs").get<double>()<limit){
        exits.push_back(d.at("timeMs").get<double>()-2*phase);break;
      }
      for(double exit:{std::min(limit-phase,last+2*phase),limit-2*phase,grey_limit-2*phase})exits.push_back(exit);
      for(double entry:{time+28*phase,time+16*phase,time+8*phase,time+4*phase,time+2*phase})for(double exit:exits){
        if(entry+4*phase>=exit)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;double lo=std::max(prefix,entry+a),hi=exit+b;if(lo>=hi||hi>std::min(cs[i].at("endMs").get<double>(),cs[j].at("endMs").get<double>()))return json(nullptr);
          for(int side:{0,1}){auto index=side?j:i;const auto &from=cs[index],&to=cs[side?i:j];json path=json::array();
            for(const auto &k:from.at("path"))if(k.at("timeMs").get<double>()<lo-4)path.push_back(k);
            knot(path,lo-4,at(from,lo-4));for(double t=lo;t<hi;t+=4)knot(path,t,at(to,t));knot(path,hi,at(to,hi));
            double ret=std::min(hi+4,from.at("endMs").get<double>());knot(path,ret,at(from,ret));
            for(const auto &k:from.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);out["contacts"][index]["path"]=path;
          }return out;};
        if(auto fixed=admit(make,"PermuteOwnedTrajectories",acq.at("contact")))return fixed;
        auto carry=[&](double a,double b,double x,double y){auto out=make(a,b,x,y);if(out.is_null())return out;
          for(int side:{0,1}){auto index=side?j:i;double end=cs[index].at("endMs");if(end>last+2*phase)continue;
            int color=-1;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==cs[index].at("id")&&d.at("timeMs").get<double>()<=time+phase)color=d.at("color");
            double stop=end;const judgment::Object *tail=nullptr;
            for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&e.at("startMs").get<double>()>=end-phase&&e.at("startMs").get<double>()<end+4*phase){
              for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.id==e.at("sources")[0]&&o.arc.color==color){tail=&o;stop=std::max(stop,e.at("startMs").get<double>()+6*phase);}}}
            if(!tail)continue;auto &c=out["contacts"][index];auto &path=c["path"];stop+=b;
            for(double t=end+4;t<stop;t+=4)knot(path,t,s.target(*tail,t));knot(path,stop,s.target(*tail,stop));c["endMs"]=stop;
          }return out;};
        if(auto fixed=admit(carry,"PermuteOwnedTrajectories-carry",acq.at("contact")))return fixed;
      }
    }
  }
  // Before removing a continuation, transfer its full continuous ledger to a
  // surviving calendar. The original complete replay remains the baseline.
  auto reallocate_continuations=[&](json &out,const std::set<std::size_t> &erased){
    std::set<std::string> removed;for(auto i:erased)removed.insert(cs[i].at("id"));
    for(auto i:erased){std::set<std::string> duties;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==cs[i].at("id"))duties.insert(h.at("source"));
      for(const auto &o:s.objects)if((o.kind=="arc"||o.kind=="hold")&&duties.count(o.id)){
        std::optional<std::size_t> owner;int best_score=-100000;
        for(std::size_t j=0;j<out.at("contacts").size();++j){const auto &c=out.at("contacts")[j];if(!base(c)||removed.count(c.at("id"))||c.at("startMs").get<double>()>o.time+200||c.at("endMs").get<double>()<o.end-200)continue;
          int score=0,color=-1;double latest=-1e100;
          for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id")&&d.at("timeMs").get<double>()<=o.time+200&&d.at("timeMs").get<double>()>latest){color=d.at("color");latest=d.at("timeMs");}
          if(o.kind=="arc")score+=color==int(o.arc.color)?100:color<0?0:-100;
          if(c.at("finger")==cs[i].at("finger"))score+=10;
          if(score>best_score){best_score=score;owner=j;}
        }
        if(!owner)return false;auto c=out.at("contacts")[*owner];
        for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==cs[i].at("id")&&h.at("source")==o.id){double t=h.at("timeMs");c=follow_offset(c,o,t-phase-4,t+phase+4,{0,0});}
        out["contacts"][*owner]=c;
      }
    }return true;
  };
  // CarryOwnerAndMigratePacket: extend the replay-certified owner, while
  // moving genuine blocking downs as whole packets to the other index.
  for(const auto &e:old.at("issues"))if(!unresolved_ambiguities&&e.at("rule")=="E006"&&!e.at("sources").empty()){
    auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});
    if(target==s.objects.end())continue;
    for(const auto &d:old.at("timelineAudit").at("dye"))if((d.at("kind")=="cooldown-start"||d.at("kind")=="acquire")&&d.at("color")==target->arc.color&&d.at("timeMs").get<double>()<=e.at("startMs").get<double>()&&
      (d.at("kind")=="acquire"||e.at("startMs").get<double>()-d.at("timeMs").get<double>()<1000)){
      for(std::size_t i=0;i<cs.size();++i){const auto &owner=cs[i];if(!base(owner)||owner.at("id")!=d.at("contact"))continue;
        double end=owner.at("endMs"),deadline=e.at("endMs");if(end>=deadline||end<target->time-1000)continue;
        std::string peer=owner.at("finger")=="L.index"?"R.index":"L.index";
        auto track=chain(&*target);
        for(std::size_t j=0;j<cs.size();++j){const auto &tail=cs[j];double begin=tail.at("startMs");
          if(j==i||tail.at("finger")!=owner.at("finger")||begin<end||tail.at("endMs").get<double>()<=deadline)continue;
          auto make=[&](double a,double b,double,double){auto out=plan;auto joined=owner;auto path=owner.at("path");double seam=begin+(tail.at("pressSource").is_null()?0:28)+a,stop=tail.at("endMs").get<double>()+2*phase+b;
            for(double t=end+4;t<seam;t+=4){auto o=&*target;for(auto q:track)if(s.present(*q,t))o=q;knot(path,t,s.target(*o,t));}knot(path,seam,at(tail,seam));
            for(const auto &k:tail.at("path"))if(k.at("timeMs").get<double>()>seam)path.push_back(k);knot(path,stop,at(tail,stop));
            joined["path"]=path;joined["endMs"]=stop;out["contacts"][i]=joined;std::set<std::size_t> erased;
            for(std::size_t k=0;k<cs.size();++k){const auto &v=cs[k];double t=v.at("startMs");
              if(k==i||v.at("finger")!=owner.at("finger")||t<end||t>=stop)continue;
              if(v.at("pressSource").is_null()){erased.insert(k);continue;}
              auto moved=crop(v,t,t+8);moved["finger"]=peer;
              for(std::size_t n=0;n<cs.size();++n)if(cs[n].at("finger")==peer&&cs[n].at("startMs").get<double>()<t&&cs[n].at("endMs").get<double>()>t){
                double cut=t-2*phase;if(cut<=cs[n].at("startMs").get<double>()+8)return json(nullptr);
                out["contacts"][n]=crop(cs[n],cs[n].at("startMs"),cut);
                if(cs[n].at("endMs").get<double>()>t+28){moved["endMs"]=cs[n].at("endMs");knot(moved["path"],t+28,at(cs[n],t+28));
                  for(const auto &q:cs[n].at("path"))if(q.at("timeMs").get<double>()>t+28)moved["path"].push_back(q);}
              }out["contacts"][k]=moved;
            }
            if(!reallocate_continuations(out,erased))return json(nullptr);
            for(auto k=erased.rbegin();k!=erased.rend();++k)out["contacts"].erase(out["contacts"].begin()+*k);return out;};
          if(auto fixed=admit(make,"CarryOwnerAndMigratePacket-presence-tail",target->id))return fixed;
        }
        for(double fraction:{.65,.85,1.}){
          double finish=e.at("startMs").get<double>()+fraction*(deadline-e.at("startMs").get<double>())+2*phase;
          auto make=[&](double a,double b,double x,double){auto out=plan;double stop=finish+a;std::set<std::size_t> erase;
            auto extended=owner;extended["endMs"]=stop;auto path=owner.at("path");
            for(double t=end+4;t<stop;t+=4){auto o=&*target;for(auto q:track)if(s.present(*q,t))o=q;knot(path,t,s.target(*o,t));}
            knot(path,stop,s.target(*target,stop));extended["path"]=path;out["contacts"][i]=extended;
            for(std::size_t j=0;j<cs.size();++j){if(j==i||!base(cs[j]))continue;const auto &q=cs[j];double lo=q.at("startMs"),hi=q.at("endMs");
              if(q.at("finger")==owner.at("finger")&&lo>=end&&lo<stop){
                if(q.at("pressSource").is_null()){erase.insert(j);continue;}
                out["contacts"][j]["finger"]=peer;
                double release=hi;
                for(const auto &next:cs)if(next.at("finger")==peer&&next.at("startMs").get<double>()>lo)release=std::min(release,next.at("startMs").get<double>()-phase-6+x);
                if(release<hi)out["contacts"][j]=crop(out["contacts"][j],lo,release);
                for(std::size_t k=0;k<cs.size();++k)if(k!=j&&cs[k].at("finger")==peer&&cs[k].at("startMs").get<double>()<lo&&cs[k].at("endMs").get<double>()>lo){
                  double cut=lo-2*phase+b;if(cut<=cs[k].at("startMs").get<double>()+8)return json(nullptr);
                  out["contacts"][k]=crop(cs[k],cs[k].at("startMs"),cut);
                }
              }
            }
            if(!reallocate_continuations(out,erase))return json(nullptr);
            for(auto it=erase.rbegin();it!=erase.rend();++it)out["contacts"].erase(out["contacts"].begin()+*it);
            return out;};
          if(auto fixed=admit(make,"CarryOwnerAndMigratePacket",target->id,true,-1,-1,true))return fixed;
        }
      }
    }
  }
  // Reconstruct ownership from the replay audit rather than declared sources.
  auto repair_dye_episode=[&]()->std::optional<json>{
    for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&!e.at("sources").empty()){
      auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});if(oi==s.objects.end())continue;
      double t=e.at("startMs");int col=oi->arc.color;proposals=0;
      // Replay can acquire inside the failing judgment window, not just before it.
      double window_end=e.at("endMs");
      for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="cooldown-start"&&d.at("color")==col&&d.at("timeMs").get<double>()<=t&&t-d.at("timeMs").get<double>()<=1000){
        bool cleared=false;for(const auto &clear:old.at("timelineAudit").at("dye"))if(clear.at("kind")=="group-cooldown-clear"&&clear.at("color")==col&&clear.at("timeMs").get<double>()>=d.at("timeMs").get<double>()&&clear.at("timeMs").get<double>()<=t)cleared=true;
        if(cleared)continue;
        for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c)||c.at("id")!=d.at("contact"))continue;
          double end=c.at("endMs");if(end>t||end<c.at("startMs").get<double>()+(c.at("pressSource").is_null()?0:8.001))continue;
          // Joint calendar proposals preserve existing trajectories and actual
          // responsibilities. Whole-chart replay certifies every moved down.
          auto same_color_hit=[&](const json &q){
            for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==q.at("id"))
              for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source")&&s.objects[ai].arc.color==col)return true;
            return false;
          };
          for(int operation:{0,1})for(std::size_t j=0;j<cs.size();++j){const auto &tail=cs[j];
            if(j==i||!base(tail)||!tail.at("pressSource").is_null()||!same_color_hit(tail)||
               tail.at("startMs").get<double>()<end||tail.at("startMs").get<double>()>end+2*judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())continue;
            std::string finger=c.at("finger"),peer=finger=="L.index"?"R.index":"L.index";
            if((operation==0&&tail.at("finger")!=peer)||(operation==1&&tail.at("finger")!=finger))continue;
            std::vector<double> cuts{end};
            for(const auto &q:cs)if(base(q)&&q.at("startMs").get<double>()>=end&&q.at("startMs").get<double>()<tail.at("startMs").get<double>())cuts.push_back(q.at("startMs"));
            for(double cut:cuts)for(double lead:{1.5*phase,4*phase,2*phase}){
              auto make_joint=[&](double a,double b,double x,double){auto out=plan;bool possible=true;
                for(std::size_t k=0;k<cs.size();++k){if(k==i||k==j)continue;const auto &q=cs[k];if(!base(q))continue;
                  double qa=q.at("startMs"),qb=q.at("endMs");
                  bool migrate=operation==0?qa>=cut:(q.at("finger")==finger&&qa>=end&&qa<tail.at("startMs").get<double>()&&!q.at("pressSource").is_null());
                  if(migrate){out["contacts"][k]["finger"]=q.at("finger")=="L.index"?"R.index":"L.index";continue;}
                  if(q.at("finger")==peer&&qa<cut&&qb>cut){double last=qa+(q.at("pressSource").is_null()?0:8);
                    for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==q.at("id"))last=std::max(last,h.at("timeMs").get<double>()+phase);
                    double stop=cut-lead+a;if(stop<=qa){possible=false;break;}
                    out["contacts"][k]=crop(q,qa,stop);
                  }
                }
                if(!possible)return json(nullptr);
                auto joined=c;double seam=tail.at("startMs").get<double>()+b;
                auto path=crop(c,c.at("startMs"),end+x).at("path");
                // Keep the continuation's full Hold/Arc geometry after the seam.
                if(seam>end)knot(path,seam,at(tail,seam));
                for(const auto &k:tail.at("path"))if(k.at("timeMs").get<double>()>seam)path.push_back(k);
                double finish=tail.at("endMs").get<double>()+phase+8;
                for(std::size_t k=0;k<cs.size();++k)if(k!=i&&k!=j&&out["contacts"][k].at("finger")==finger&&out["contacts"][k].at("startMs").get<double>()>=tail.at("endMs").get<double>())finish=std::min(finish,out["contacts"][k].at("startMs").get<double>()-phase-3);
                finish=std::max(finish,tail.at("endMs").get<double>());knot(path,finish,at(tail,finish));
                joined["path"]=path;joined["endMs"]=finish;
                // DutyLedgerCalendarSplice: retain intervening continuous duties,
                // including Hold visits that a straight seam would silently skip.
                std::map<std::string,double> duties;
                for(const auto &h:old.at("judgmentHits")){
                  auto original=std::find_if(cs.begin(),cs.end(),[&](const json &v){return v.at("id")==h.at("contact");});
                  auto changed=std::find_if(out.at("contacts").begin(),out.at("contacts").end(),[&](const json &v){return v.at("id")==h.at("contact");});
                  if(original==cs.end()||changed==out.at("contacts").end())continue;
                  double t=h.at("timeMs");
                  if(t>=end-phase&&t<=seam+phase&&changed->at("endMs").get<double>()<t&&original->at("endMs").get<double>()>changed->at("endMs").get<double>())duties[h.at("source")]=t;
                }
                for(const auto &[id,visit]:duties){
                  auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
                  if(object==s.objects.end()||(object->kind!="hold"&&object->kind!="arc"))continue;
                  double lo=std::max(end+4,visit-3*phase),hi=std::min(joined.at("endMs").get<double>()-4,visit+3*phase);
                  if(lo<hi)joined=detour(joined,lo,hi,s.target(*object,visit));
                }
                // Preserve exclusive acquisition at the successor boundary,
                // then repair shared-control visits found by actual replay.
                joined=moving(joined,chain(&*oi),oi->end-2*phase,oi->end+3*phase,-1);
                out["contacts"][i]=joined;
                auto report=check(s,out);
                for(const auto &failure:report.at("issues"))if(failure.at("rule")=="T003"){
                  auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==failure.at("sources")[0];});
                  if(object==s.objects.end())continue;double visit=-1;
                  for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==tail.at("id")&&h.at("source")==object->id)visit=h.at("timeMs");
                  if(visit>=0)joined=detour(joined,visit-4*phase,visit+4*phase,s.target(*object,visit));
                }
                out["contacts"][i]=joined;
                out["contacts"].erase(out["contacts"].begin()+j);return out;
              };
              if(auto fixed=admit(make_joint,operation==0?"DutyLedgerCalendarSplice-hand-swap":"DutyLedgerCalendarSplice-press-migration",oi->id,true,-1,-1,true))return fixed;
            }
          }
          double finish=oi->end+phase;
          std::vector<std::size_t> fused;auto continuation=c;
          bool changed=true;while(changed){changed=false;for(std::size_t j=0;j<cs.size();++j){const auto &next=cs[j];
            if(j==i||std::find(fused.begin(),fused.end(),j)!=fused.end()||next.at("finger")!=c.at("finger")||!next.at("pressSource").is_null())continue;
            double a=next.at("startMs"),b=next.at("endMs");if(a>=end-phase&&a<=finish&&b>end){fused.push_back(j);finish=std::max(finish,b);continuation=next;changed=true;}
          }}
          bool blocked=false;for(std::size_t j=0;j<cs.size();++j)if(j!=i&&std::find(fused.begin(),fused.end(),j)==fused.end()&&cs[j].at("finger")==c.at("finger")&&cs[j].at("startMs").get<double>()<finish&&cs[j].at("endMs").get<double>()>end)blocked=true;
          if(blocked)continue;
          auto make=[&](double a,double b,double,double){auto out=plan;auto extended=c;double join=end+a,stop=finish+b;
            join=std::max(join,c.at("startMs").get<double>()+(c.at("pressSource").is_null()?0:8.001));
            auto path=crop(c,c.at("startMs"),join).at("path");
            auto track=chain(&*oi);for(double x=join+4;x<stop;x+=4){auto target=&*oi;for(auto o:track)if(s.present(*o,x))target=o;
              knot(path,x,x<=target->end?s.target(*target,x):at(continuation,x));}knot(path,stop,at(continuation,stop));
            extended["path"]=path;extended["endMs"]=stop;out["contacts"][i]=extended;
            auto erase=fused;std::sort(erase.rbegin(),erase.rend());for(auto j:erase)out["contacts"].erase(out["contacts"].begin()+j);return out;};
          if(auto fixed=admit(make,"dye-episode-bridge-idle-up",oi->id))return fixed;
          // If both global colors cool together, repairing just one can change
          // the other's acquisition. Construct both bridges before replay.
          for(const auto &other_d:old.at("timelineAudit").at("dye")){
            if(other_d.at("kind")!="cooldown-start"||other_d.at("color")==col||std::abs(other_d.at("timeMs").get<double>()-d.at("timeMs").get<double>())>100)continue;
            int other_col=other_d.at("color");bool other_cleared=false;
            for(const auto &clear:old.at("timelineAudit").at("dye"))if(clear.at("kind")=="group-cooldown-clear"&&clear.at("color")==other_col&&clear.at("timeMs").get<double>()>=other_d.at("timeMs").get<double>()&&clear.at("timeMs").get<double>()<=t)other_cleared=true;
            if(other_cleared)continue;
            const judgment::Object *target=nullptr;
            for(auto ai:s.arc_objects)if(s.objects[ai].arc.color==other_col&&s.present(s.objects[ai],t))target=&s.objects[ai];
            if(!target)continue;auto track=chain(target);
            auto joint=[&](double a,double b,double u,double v){auto out=make(a,b,0,0);
              auto it=std::find_if(out["contacts"].begin(),out["contacts"].end(),[&](const json &q){return q.at("id")==other_d.at("contact");});
              if(it==out["contacts"].end()||!base(*it)||it->at("finger")==c.at("finger"))return out;
              auto original=*it;double begin=original.at("startMs"),end2=original.at("endMs"),stop=target->end+phase;
              std::vector<std::string> remove;auto tail=original;
              for(const auto &q:out.at("contacts"))if(q.at("id")!=original.at("id")&&q.at("finger")==original.at("finger")&&q.at("startMs").get<double>()>=end2-phase&&q.at("startMs").get<double>()<stop){
                if(!q.at("pressSource").is_null())return out;remove.push_back(q.at("id"));if(q.at("endMs").get<double>()>tail.at("endMs").get<double>())tail=q;
              }
              stop=std::max(stop,tail.at("endMs").get<double>())+v;
              double join=std::max(end2+u,begin+(original.at("pressSource").is_null()?0:8.001));
              if(join>=stop)return out;auto path=crop(original,begin,join).at("path");
              for(double time=join+4;time<stop;time+=4){auto o=target;for(auto next:track)if(s.present(*next,time))o=next;knot(path,time,time<=o->end?s.target(*o,time):at(tail,time));}
              knot(path,stop,at(tail,stop));(*it)["path"]=path;(*it)["endMs"]=stop;
              for(auto j=out["contacts"].size();j-->0;)if(std::find(remove.begin(),remove.end(),out["contacts"][j].at("id").get<std::string>())!=remove.end())out["contacts"].erase(out["contacts"].begin()+j);
              return out;
            };
            if(auto fixed=admit(joint,"dye-episode-dual-cooldown-bridge",oi->id,true))return fixed;
          }

        }
      }
      struct OwnerInterval {int color;const json *acquire;double release;std::string release_kind;};
      std::vector<OwnerInterval> history;std::map<int,std::size_t> active_owners;
      for(const auto &d:old.at("timelineAudit").at("dye")){
        double time=d.at("timeMs");if(time>window_end)break;int color=d.at("color");std::string kind=d.at("kind");
        if(kind=="acquire"){
          if(active_owners.count(color))history[active_owners[color]].release=time;
          active_owners[color]=history.size();history.push_back({color,&d,window_end,"open"});
        }else if(kind=="protected-up"||kind=="cooldown-start"||kind=="proximity-release"||kind=="up"){
          auto it=active_owners.find(color);if(it!=active_owners.end()){
            history[it->second].release=time;history[it->second].release_kind=kind;active_owners.erase(it);
          }
        }
      }
      for(const auto &owner:history){if(owner.release<t-600)continue;
        int color=owner.color;auto acq=owner.acquire;double acquired=acq->at("timeMs");
        for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c)||c.at("id")!=acq->at("contact"))continue;
          double start=c.at("startMs"),end=c.at("endMs"),earliest=start+(c.at("pressSource").is_null()?0:12);
          // A wrong-color self owner is relevant when its path accepts the target.
          if(color!=col&&!s.accepts(*oi,at(c,t),t))continue;
          if(color!=col)for(auto ai:s.arc_objects){const auto &wanted=s.objects[ai];if(wanted.arc.color!=col||!s.present(wanted,acquired))continue;
            for(double duration:{4*phase,6*phase,8*phase}){
              auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=moving(c,chain(&wanted),acquired-phase+a,acquired+duration+b,-1);return out;};
              if(auto fixed=admit(make,"ReacquireExclusivePair-single-owner-closure",oi->id))return fixed;
            }
          }
          Point p=at(c,acquired);std::vector<Point> outside;
          for(double dx:{0.,-.8,.8,-1.6,1.6,-2.4,2.4})for(double dy:{0.,-1.,1.,-2.,2.,-3.,3.}){
            Point q{p[0]+dx/8.5,p[1]+dy/8.5};bool safe=true;
            for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color!=color||!s.present(o,acquired))continue;
              for(Point delta:std::array<Point,5>{{{0,0},{.025,0},{-.025,0},{0,.035},{0,-.035}}})if(s.accepts(o,Point{q[0]+delta[0],q[1]+delta[1]},acquired))safe=false;
            }if(safe)outside.push_back(q);
          }
          std::stable_sort(outside.begin(),outside.end(),[&](Point a,Point b){return std::hypot(a[0]-p[0],a[1]-p[1])<std::hypot(b[0]-p[0],b[1]-p[1]);});
          for(double duration:{40.,80.,120.}){
            double lo=std::max(earliest,acquired-phase),hi=std::min(end,acquired+duration);if(lo>=hi)continue;
            for(std::size_t k=0;k<std::min<std::size_t>(2,outside.size());++k){auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=detour(c,std::max(earliest,lo+a),hi+b,outside[k]);return out;};
              if(auto fixed=admit(make,"wrong-acquire-avoidance",oi->id))return fixed;
            }
            if(c.at("pressSource").is_null()&&acquired-start<=200&&hi+phase<end){auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,hi+b,end);return out;};if(auto fixed=admit(make,"wrong-acquire-delay",oi->id))return fixed;}
          }
          // Swap geometry after the opening down prefixes, with independent
          // cut and blend clocks. Finger identities and input labels stay put.
          for(std::size_t j=0;j<cs.size();++j){const auto &other=cs[j];if(j==i||!base(other)||other.at("finger")==c.at("finger")||other.at("startMs").get<double>()>acquired||other.at("endMs").get<double>()<acquired)continue;
            for(double cut:{acquired-phase,acquired})for(double blend:{phase,2*phase}){
              double lo=std::max({cut,earliest,other.at("startMs").get<double>()+(other.at("pressSource").is_null()?0:12)});
              if(lo+blend+2*phase>=std::min(end,other.at("endMs").get<double>()))continue;
              auto make=[&](double a,double b,double x,double y){auto out=plan;double begin=std::max(lo+a,std::max(earliest,other.at("startMs").get<double>()+(other.at("pressSource").is_null()?0:12))),finish=begin+blend+b;
                for(int side:{0,1}){auto index=side?j:i;double beginSide=side?std::max(lo+x,other.at("startMs").get<double>()+(other.at("pressSource").is_null()?0:12)):begin,finishSide=beginSide+blend+(side?y:b);const auto &from=cs[index],&to=cs[side?i:j];json path=json::array();for(const auto &k:from.at("path"))if(k.at("timeMs").get<double>()<beginSide)path.push_back(k);knot(path,beginSide,at(from,beginSide));knot(path,finishSide,at(to,finishSide));double stop=std::min(from.at("endMs").get<double>(),to.at("endMs").get<double>());
                  for(const auto &k:to.at("path"))if(k.at("timeMs").get<double>()>finishSide&&k.at("timeMs").get<double>()<stop)path.push_back(k);knot(path,stop,at(to,stop));double ownEnd=from.at("endMs");if(ownEnd>stop)knot(path,ownEnd,at(from,ownEnd));out["contacts"][index]["path"]=path;
                }return out;};
              if(auto fixed=admit(make,"dye-episode-suffix-swap",oi->id,true))return fixed;
            }
          }
          double last=start+(c.at("pressSource").is_null()?0:8);bool remaining=false;
          for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()<t)last=std::max(last,h.at("timeMs").get<double>());
          for(double up:{last+2*phase,t-3*phase,t-2*phase,t-phase}){if(up-phase<=start+8||up+phase>=end)continue;
            for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()>up)remaining=true;
            for(double gap:{0.,phase+8,2*phase+8}){if(gap==0&&remaining)continue;if(gap&&up+gap+phase>=end)continue;
              auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,start,up+a);if(gap){auto tail=crop(c,up+gap+b,end);tail["pressSource"]=nullptr;tail["id"]=c.at("id").get<std::string>()+"/episode-return";out["contacts"].push_back(tail);}return out;};
              if(auto fixed=admit(make,"dye-episode-protected-release",oi->id))return fixed;
            }
          }
        }
      }
    }return {};
  };
  // PostGrayJointDualDetourAndTailClosure examines acquisitions throughout the
  // preceding judgment window, even if that owner has lifted by its end.
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006"&&!issue.at("sources").empty()){
    auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==issue.at("sources")[0]&&o.kind=="arc";});if(target==s.objects.end())continue;
    double time=issue.at("startMs");
    for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("color")!=target->arc.color&&d.at("timeMs").get<double>()<=time&&time-d.at("timeMs").get<double>()<4*phase){
      double acquired=d.at("timeMs");
      for(std::size_t i=0;i<cs.size();++i)if(base(cs[i])&&cs[i].at("id")==d.at("contact"))for(std::size_t j=0;j<cs.size();++j){
        if(i==j||!base(cs[j])||cs[i].at("finger")==cs[j].at("finger")||cs[j].at("startMs").get<double>()>acquired||cs[j].at("endMs").get<double>()<acquired)continue;
        const judgment::Object *duty=nullptr;
        for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==cs[i].at("id")&&h.at("timeMs").get<double>()<=acquired&&acquired-h.at("timeMs").get<double>()<4*phase)
          for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source"))duty=&s.objects[ai];
        if(!duty)continue;
        for(double dx:{0.,-.2,.2}){auto outside=s.target(*target,acquired);outside[0]+=dx;
          auto make=[&](double a,double b,double x,double y){auto out=plan;
            out["contacts"][i]=detour(cs[i],acquired-4*phase+a,cs[i].at("endMs"),outside);
            out["contacts"][j]=detour(cs[j],acquired-2*phase+b,acquired,s.target(*duty,acquired));
            // Close later protection-coupled tails only on actual new failures.
            auto r=check(s,out);
            for(const auto &e:r.at("issues"))if(e.at("rule")=="E006"&&e.at("startMs").get<double>()>time+1000){
              bool existing=false;for(const auto &oldIssue:old.at("issues"))if(oldIssue.at("sources")==e.at("sources"))existing=true;if(existing)continue;
              auto follow=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});if(follow==s.objects.end())continue;
              for(std::size_t k=0;k<cs.size();++k)if(base(cs[k])&&cs[k].at("endMs").get<double>()>=follow->time-4*phase&&cs[k].at("endMs").get<double>()<follow->end){
                double end=cs[k].at("endMs"),stop=follow->end+2*phase+y;
                for(const auto &next:cs)if(next.at("id")!=cs[k].at("id")&&next.at("finger")==cs[k].at("finger")&&next.at("startMs").get<double>()>=end)stop=std::min(stop,next.at("startMs").get<double>()-phase-8);
                if(stop<=end)continue;bool owns=!cs[k].at("pressSource").is_null();
                for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==cs[k].at("id")&&h.at("source")==follow->id)owns=true;
                if(!owns)continue;auto v=cs[k];auto path=v.at("path");for(double t=end+4;t<stop;t+=4)knot(path,t,s.target(*follow,t));knot(path,stop,s.target(*follow,stop));v["endMs"]=stop;v["path"]=path;
                out["contacts"][k]=moving(v,chain(&*follow),std::max(follow->time+2*phase,cs[k].at("startMs").get<double>()+2*phase+16)+x,stop-4,-1);break;
              }
            }return out;
          };
          if(auto fixed=admit(make,"PostGrayJointDualDetourAndTailClosure",target->id,true))return fixed;
        }
      }
    }
  }
  if(auto fixed=repair_dye_episode())return fixed;
  // ShortPressOwnerCarryAndExclusiveTrack: extend a genuine down, keep an
  // eight-ms dwell, and migrate blocking physical presses as complete contacts.
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006"&&!issue.at("sources").empty()){
    auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==issue.at("sources")[0]&&o.kind=="arc";});if(target==s.objects.end())continue;
    double time=issue.at("startMs");
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];double start=c.at("startMs"),end=c.at("endMs");
      if(!base(c)||c.at("pressSource").is_null()||end-start>phase||time<end||time>end+4*phase)continue;
      auto connected_track=chain(&*target);double finish=target->end+2*phase;for(auto o:connected_track)finish=std::max(finish,o->end+2*phase);std::string peer=c.at("finger")=="L.index"?"R.index":"L.index";
      auto make=[&](double a,double b,double,double){auto out=plan;auto v=c;double stop=finish+b;auto path=c.at("path");
        knot(path,std::max(end,start+8),at(c,end));knot(path,stop,s.target(*target,stop));v["path"]=path;v["endMs"]=stop;
        v=moving(v,connected_track,start+8+4+a,stop-4,-1);out["contacts"][i]=v;
        std::set<std::size_t> erased;
        for(std::size_t j=0;j<cs.size();++j)if(j!=i&&base(cs[j])&&cs[j].at("finger")==c.at("finger")&&cs[j].at("startMs").get<double>()>=end&&cs[j].at("startMs").get<double>()<stop){
          if(cs[j].at("pressSource").is_null()){erased.insert(j);continue;}
          auto press=cs[j];press["finger"]=peer;
          double lo=press.at("startMs");if(press.at("endMs").get<double>()>lo+8)press=crop(press,lo,lo+8);
          out["contacts"][j]=press;
        }
        for(std::size_t j=0;j<cs.size();++j)if(j!=i&&base(cs[j])&&cs[j].at("pressSource").is_null()&&cs[j].at("startMs").get<double>()>=start&&cs[j].at("endMs").get<double>()<=stop)erased.insert(j);
        for(auto it=erased.rbegin();it!=erased.rend();++it)out["contacts"].erase(out["contacts"].begin()+*it);return out;
      };
      if(auto fixed=admit(make,"ShortPressOwnerCarryAndExclusiveTrack",target->id))return fixed;
    }
  }
  // Preserve a stationary Arc owner through a blocking discrete package. The
  // opposite index takes the real down and its previous continuous duty.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"&&!e.at("sources").empty()){
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});if(oi==s.objects.end())continue;
    if(s.target(*oi,oi->time)!=s.target(*oi,oi->end))continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &owner=cs[i];double end=owner.at("endMs");
      if(!base(owner)||end>e.at("startMs").get<double>()||e.at("startMs").get<double>()-end>1000)continue;
      bool actual=false;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==owner.at("id")&&h.at("source")==oi->id)actual=true;
      if(!actual)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &press=cs[j];double down=press.at("startMs");
        if(press.at("finger")!=owner.at("finger")||press.at("pressSource").is_null()||down<end||down>oi->end)continue;
        std::string peer=owner.at("finger")=="L.index"?"R.index":"L.index";
        for(std::size_t k=0;k<cs.size();++k){const auto &opponent=cs[k];
          if(opponent.at("finger")!=peer||opponent.at("startMs").get<double>()>=down-4*phase||opponent.at("endMs").get<double>()<=down)continue;
          auto make=[&](double a,double b,double x,double){auto out=plan;
            auto extended=owner;double finish=oi->end+2*phase+14+a;auto path=owner.at("path");
            for(double t=end+4;t<finish;t+=4)knot(path,t,s.target(*oi,t));knot(path,finish,s.target(*oi,finish));extended["path"]=path;extended["endMs"]=finish;out["contacts"][i]=extended;
            double cut=down-2*phase-12+b;out["contacts"][k]=crop(opponent,opponent.at("startMs"),cut);
            auto migrated=press;migrated["finger"]=peer;double arrive=down+8+phase,end2=opponent.at("endMs").get<double>()+2*phase+2+x;
            json continuation=press.at("path");for(double t=arrive;t<end2;t+=4)knot(continuation,t,at(opponent,t));knot(continuation,end2,at(opponent,end2));
            migrated["path"]=continuation;migrated["endMs"]=end2;out["contacts"][j]=migrated;
            // Use actual discrete centers for a nearby simultaneous pair, so
            // inserting an episode cannot change which down consumes which sky.
            for(std::size_t q=0;q<cs.size();++q)if(!cs[q].at("pressSource").is_null()&&cs[q].at("startMs").get<double>()>finish&&cs[q].at("startMs").get<double>()<finish+1000&&cs[q].at("endMs").get<double>()-cs[q].at("startMs").get<double>()<=8.001){
              auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==cs[q].at("pressSource");});if(target==s.objects.end())continue;
              for(auto &node:out["contacts"][q]["path"])node["point"]=s.target(*target,node.at("timeMs"));
            }
            return out;};
          if(auto fixed=admit(make,"owner-tail-press-migration",oi->id,true))return fixed;
        }
      }
    }
  }
  // Visit missing moving Arc windows while a Hold contact stays physically
  // down. Cluster intersecting windows so one bounded visit can score several
  // ticks; retain the real down and use four-ms transitions in moving().
  std::set<std::string> hold_sources,hold_contacts;
  for(const auto &o:s.objects)if(o.kind=="hold")hold_sources.insert(o.id);
  for(const auto &h:old.at("judgmentHits"))if(hold_sources.count(h.at("source")))hold_contacts.insert(h.at("contact"));
  // Occupied Hold detours for both current color owners form one candidate;
  // a single-arm visit can otherwise change proximity release on its peer.
  std::set<std::string> geometry_missing;for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"&&!e.at("sources").empty())geometry_missing.insert(e.at("sources")[0]);
  struct HoldVisit {std::size_t contact;const judgment::Object *object;double a,b;};
  std::vector<HoldVisit> joint_visits;
  auto already=hit_ids(old);
  for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!geometry_missing.count(o.id))continue;
    std::vector<std::pair<double,double>> windows;
    for(auto ti:o.ticks)if(!already.count(s.ticks[ti].id))for(auto w:s.windows(s.ticks[ti]))windows.push_back({w[0],w[1]});
    if(windows.empty()||windows.size()>8)continue;std::sort(windows.begin(),windows.end());
    std::vector<std::pair<double,double>> groups;
    for(auto w:windows){if(!groups.empty()&&std::min(groups.back().second,w.second)-std::max(groups.back().first,w.first)>=4*phase)groups.back()={std::max(groups.back().first,w.first),std::min(groups.back().second,w.second)};else groups.push_back(w);}
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c)||!hold_contacts.count(c.at("id")))continue;
      if(c.at("startMs").get<double>()>windows.front().first||c.at("endMs").get<double>()<windows.back().first+phase)continue;
      bool owns=false;for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("color")==o.arc.color&&d.value("contact",json(nullptr))==c.at("id")){
        if(d.at("kind")=="acquire"&&d.at("timeMs").get<double>()<=windows.front().first)owns=true;
        if(d.at("timeMs").get<double>()<windows.front().first&&(d.at("kind")=="protected-up"||d.at("kind")=="cooldown-start"))owns=false;
      }
      if(!owns)continue;
      for(std::size_t g=0;g<groups.size();++g){auto w=groups[g];double lo,hi;
        if(g+1==groups.size()){lo=w.first-2.8*phase;hi=w.first+3.7*phase;}
        else {double mid=(w.first+w.second)/2;lo=mid-1.3*phase;hi=mid+2.7*phase;}
        if(lo-phase-4<c.at("startMs").get<double>()+8||hi+phase+4>c.at("endMs").get<double>())continue;
        joint_visits.push_back({i,&o,lo,hi});
      }
    }
  }
  if(!joint_visits.empty()){
    auto make=[&](double a,double b,double x,double y){auto out=plan;
      for(const auto &v:joint_visits){bool right=cs[v.contact].at("finger")=="R.index";
        out["contacts"][v.contact]=moving(out["contacts"][v.contact],{v.object},v.a+(right?x:a),v.b+(right?y:b),1);
      }return out;};
    if(auto fixed=admit(make,"joint-occupied-hold-moving-visits","continuous-windows",true))return fixed;
  }
  for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!geometry_missing.count(o.id))continue;
    std::vector<std::pair<double,double>> windows;auto scored=hit_ids(old);
    for(auto ti:o.ticks)if(!scored.count(s.ticks[ti].id))for(auto w:s.windows(s.ticks[ti]))windows.push_back({w[0],w[1]});
    if(windows.empty())continue;std::sort(windows.begin(),windows.end());
    std::vector<std::pair<double,double>> visits;
    for(auto w:windows){if(!visits.empty()&&std::min(visits.back().second,w.second)-std::max(visits.back().first,w.first)>=4*phase){visits.back()={std::max(visits.back().first,w.first),std::min(visits.back().second,w.second)};}else visits.push_back(w);}
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c))continue;
      if(!hold_contacts.count(c.at("id"))||c.at("endMs").get<double>()<windows.front().first||c.at("startMs").get<double>()>windows.back().second)continue;
      for(double fraction:{.5,.3,.7}){
        auto make=[&](double a,double b,double,double){auto out=plan;auto edited=c;bool changed=false;
          for(auto w:visits){double start=std::max(w.first+phase,c.at("startMs").get<double>()+8+phase+4),end=std::min(w.second-phase,c.at("endMs").get<double>()-phase-4);
            double width=2*phase+40;if(end-start<width)continue;double lo=start+fraction*(end-start-width)+a,hi=lo+width+b-a;
            edited=moving(edited,{&o},lo,hi,0);changed=true;
          }if(!changed)return json(nullptr);out["contacts"][i]=edited;return out;};
        if(auto fixed=admit(make,"occupied-hold-moving-arc-visits",o.id))return fixed;
      }
    }
  }
  // Idle control may change a later protection token. Generate the whole
  // control episode first; admit() closes its downstream protected-up state.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&!e.at("sources").empty()){
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});if(oi==s.objects.end())continue;
    auto track=chain(&*oi);double finish=oi->end;for(auto o:track)if(o->time<=e.at("endMs").get<double>()+phase)finish=std::max(finish,o->time);
    if(finish-e.at("startMs").get<double>()>1200)continue;
    for(const std::string finger:{"L.index","R.index"}){
      double begin=e.at("startMs").get<double>()+phase,end=finish+3*phase+4;bool free=true;
      for(const auto &c:cs)if(c.at("finger")==finger&&c.at("startMs").get<double>()<end+phase&&c.at("endMs").get<double>()>begin-phase)free=false;
      if(!free)continue;
      auto make=[&](double a,double b,double,double){auto out=plan;json path=json::array();double lo=begin+a,hi=end+b;
        for(double t=lo;t<hi;t+=4){const judgment::Object *target=&*oi;for(auto o:track)if(o->time<=t&&o->end>=t)target=o;knot(path,t,s.target(*target,t));}const judgment::Object *tail=&*oi;for(auto o:track)if(o->time<=hi&&o->end>=hi)tail=o;knot(path,hi,s.target(*tail,hi));
        out["contacts"].push_back({{"id","idle-protection/"+oi->id+"/"+finger},{"finger",finger},{"startMs",lo},{"endMs",hi},{"path",path},{"pressSource",nullptr},{"sources",json::array({oi->id})},{"judgmentHits",json::array()}});return out;};
      if(auto fixed=admit(make,"joint-idle-protected-refresh",oi->id))return fixed;
    }
  }
  // Shared opening trajectories can diverge before either needs a second
  // physical down. Offset the existing onset and enter the opposite branch
  // only after two phase margins, preserving the first episode's down.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"&&e.at("startMs").get<double>()==0){
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c)||c.at("startMs").get<double>()>0)continue;
      std::vector<const judgment::Object*> branches;
      for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()==0)
        for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source"))branches.push_back(&s.objects[ai]);
      if(branches.size()!=2)continue;
      for(int orientation:{0,1}){auto first=branches[orientation],second=branches[1-orientation];
        std::string peer=c.at("finger")=="L.index"?"R.index":"L.index";
        auto make=[&](double a,double b,double,double){auto out=plan;auto edited=c;json path=json::array();
          Point exclusive=s.target(*first,first->time+.4*(first->end-first->time));exclusive[1]=s.target(*first,0)[1];
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<=0)knot(path,k.at("timeMs"),exclusive);
          for(double t=phase;t<first->end;t+=4)knot(path,t,s.target(*first,t));knot(path,first->end,s.target(*first,first->end));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>first->end)path.push_back(k);edited["path"]=path;out["contacts"][i]=edited;
          double lo=2*phase+a,hi=second->end+2*phase+b;json other=json::array();
          for(double t=lo;t<hi;t+=4)knot(other,t,s.target(*second,t));knot(other,hi,s.target(*second,hi));
          out["contacts"].insert(out["contacts"].begin(),json{{"id","opening-exclusive/"+second->id},{"finger",peer},{"startMs",lo},{"endMs",hi},{"path",other},{"pressSource",nullptr},{"sources",json::array({second->id})},{"judgmentHits",json::array()}});return out;};
        if(auto fixed=admit(make,"opening-exclusive-delayed-branch",second->id))return fixed;
      }
    }
  }
  // A null-down continuation is the same physical episode. Shift its
  // geometric seam from the original paths, never invent a second down.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"){
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c))continue;
      double end=c.at("endMs");bool owns=false;
      for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&
          end-h.at("timeMs").get<double>()<phase&&end>=h.at("timeMs").get<double>())
        for(const auto &id:e.at("sources"))if(h.at("source")==id)owns=true;
      if(!owns)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &next=cs[j];double start=next.at("startMs");
        if(j==i||next.at("finger")!=c.at("finger")||!next.at("pressSource").is_null()||start<end||start-end>4)continue;
        auto make=[&](double a,double,double,double){auto out=plan;auto joined=c;
          double seam=end+a;json path=json::array();
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<seam)path.push_back(k);
          knot(path,seam,at(c,seam));knot(path,start+a,at(next,start+a));
          for(const auto &k:next.at("path"))if(k.at("timeMs").get<double>()>start+a)path.push_back(k);
          joined["path"]=path;joined["endMs"]=next.at("endMs");
          for(const auto &id:next.at("sources"))if(std::find(joined["sources"].begin(),joined["sources"].end(),id)==joined["sources"].end())joined["sources"].push_back(id);
          out["contacts"][i]=joined;out["contacts"].erase(out["contacts"].begin()+j);return out;};
        if(auto fixed=admit(make,"continuous-same-finger-tail-merge",e.at("sources")[0]))return fixed;
      }
    }
  }
  // Recover after the opponent's acquisition by reusing an idle slot. Keeping
  // the ID and array position preserves simultaneous physical-input ordering.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"&&!e.at("sources").empty()){
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0]&&o.kind=="arc";});if(oi==s.objects.end())continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];
      if(!base(c)||!c.at("pressSource").is_null()||c.at("id").get<std::string>().find("idle-window-")!=0)continue;
      double start=c.at("startMs"),limit=e.at("endMs");if(start<limit||start-limit>400)continue;
      for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("color")!=oi->arc.color&&d.at("timeMs").get<double>()<limit){
        auto peer=std::find_if(cs.begin(),cs.end(),[&](const json &q){return q.at("id")==d.at("contact");});if(peer==cs.end()||peer->at("finger")==c.at("finger"))continue;
        double begin=std::max(e.at("startMs").get<double>()+phase,d.at("timeMs").get<double>()+phase+10);
        if(begin+2*phase>=limit)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;auto extended=c;json path=json::array();double lo=begin+a,end=c.at("endMs").get<double>()+b;
          for(double t=lo;t<limit;t+=4)knot(path,t,s.target(*oi,t));knot(path,limit,s.target(*oi,limit));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>limit&&k.at("timeMs").get<double>()<end)path.push_back(k);
          knot(path,end,at(c,end));extended["startMs"]=lo;extended["endMs"]=end;extended["path"]=path;extended["sources"].push_back(oi->id);out["contacts"][i]=extended;return out;};
        if(auto fixed=admit(make,"post-opponent-idle-extension",oi->id))return fixed;
      }
    }
  }
  // A Hold's legal interior is wider than a stationary Arc's acquisition box.
  // Apply the exclusion to all matching Hold episodes, including distant
  // protection-coupled successors, then replay their complete obligations.
  if(std::any_of(old.at("issues").begin(),old.at("issues").end(),[](const json &e){return e.at("rule")=="E006";}))
  for(double sign:{-1.,1.}){
    double margin=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
    double offset=.25-margin*1.9/8.5-.001;
    auto make=[&](double a,double b,double,double){auto out=plan;bool changed=false;
      for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c))continue;
        const judgment::Object *hold=nullptr;bool only_hold=true;
        for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")){
          auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &q){return q.id==h.at("source");});
          if(o!=s.objects.end()){if(o->kind=="hold")hold=&*o;else if(h.at("source")!=c.at("pressSource"))only_hold=false;}}
        if(!hold||!only_hold)continue;Point q=s.target(*hold,hold->time);q[0]+=sign*offset;
        bool acquires=false,excluded=true;
        for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id")){
          acquires=true;double time=d.at("timeMs");for(auto ai:s.arc_objects)if(s.present(s.objects[ai],time)&&s.accepts(s.objects[ai],q,time))excluded=false;}
        if(!acquires||!excluded)continue;
        if(c.at("pressSource").is_null()){
          auto edited=crop(c,c.at("startMs").get<double>()+a,c.at("endMs").get<double>()+b);
          for(auto &k:edited["path"])k["point"]=q;out["contacts"][i]=edited;
        }else {
          auto edited=c;double start=c.at("startMs"),finish=c.at("endMs").get<double>()+2*phase+b,arrive=start+2*phase+3;json path=json::array();
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<=start+8)path.push_back(k);
          knot(path,arrive,q);for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>arrive&&k.at("timeMs").get<double>()<finish)knot(path,k.at("timeMs"),q);
          knot(path,finish,q);edited["path"]=path;edited["endMs"]=finish;out["contacts"][i]=edited;
        }changed=true;
      }return changed?out:json(nullptr);};
    if(auto fixed=admit(make,"arc-excluding-hold-interior","hold-interior"))return fixed;
  }
  auto joint_tracks=[&](double t,const char *method)->std::optional<json>{
    const judgment::Object *seeds[2]={nullptr,nullptr};
    for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color>=0&&o.arc.color<2&&s.present(o,t))seeds[int(o.arc.color)]=&o;}
    if(!seeds[0]||!seeds[1])return {};
    auto a=chain(seeds[0]),b=chain(seeds[1]);double lo=t,hi=t;
    for(const auto &v:{a,b})for(auto o:v){lo=std::min(lo,o->time);hi=std::max(hi,o->end);}
    // Never cross a new real down. A null-press adjacent episode is handled by fusion.
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c)||c.at("startMs").get<double>()>t||c.at("endMs").get<double>()<=t)continue;
      for(int assignment:{0,1})for(double pre:{0.,20.}){
        double begin=lo-pre-2*phase,finish=hi+2*phase;
        std::string finger=c.at("finger")=="L.index"?"R.index":"L.index";
        std::optional<std::size_t> second;bool free=true;
        for(std::size_t j=0;j<cs.size();++j)if(cs[j].at("finger")==finger&&cs[j].at("startMs").get<double>()<=t&&cs[j].at("endMs").get<double>()>t){if(second)free=false;second=j;}
        std::map<std::size_t,double> trimmed;
        double spawn_start=begin-phase,spawn_end=finish+phase;
        if(!second){
          // The old controller may enter mid-chain. Its idle peer need only
          // enter before acquisition, with a full clock envelope in its calendar.
          begin=std::max(begin,c.at("startMs").get<double>()-2*phase);
          spawn_start=std::max(begin,c.at("startMs").get<double>()-phase);
          spawn_end=hi+phase;
          for(const auto &peer:cs)if(peer.at("finger")==finger&&peer.at("startMs").get<double>()>t)spawn_end=std::min(spawn_end,peer.at("startMs").get<double>()-phase);
          if(spawn_end-phase<hi||spawn_start+phase>t)free=false;
        }
        for(std::size_t j=0;j<cs.size();++j)if(cs[j].at("finger")==finger&&(!second||j!=*second)&&cs[j].at("startMs").get<double>()<spawn_end+phase&&cs[j].at("endMs").get<double>()>spawn_start-phase){
          const auto &peer=cs[j];double cut=spawn_start-phase-1,last=peer.at("startMs").get<double>()+(peer.at("pressSource").is_null()?0:8.001);
          for(const auto &hit:old.at("judgmentHits"))if(hit.at("contact")==peer.at("id"))last=std::max(last,hit.at("timeMs").get<double>()+phase);
          if(!second&&peer.at("endMs").get<double>()<=t&&cut>last&&cut>peer.at("startMs").get<double>())trimmed[j]=cut;else free=false;
        }
        if(!free)continue;
        json other=second?cs[*second]:json{{"id",c.at("id").get<std::string>()+"/exclusive-second"},{"finger",finger},{"startMs",spawn_start},{"endMs",spawn_end},{"pressSource",nullptr},{"sources",json::array()},{"judgmentHits",json::array()},{"method","exclusive-second-index"},{"path",json::array()}};
        if(!second){knot(other["path"],spawn_start,s.target(*seeds[1-assignment],spawn_start));knot(other["path"],spawn_end,s.target(*seeds[1-assignment],spawn_end));}
        auto make=[&](double x,double y,double u,double v){auto out=plan;
          for(const auto &[j,cut]:trimmed)out["contacts"][j]=crop(cs[j],cs[j].at("startMs"),cut);
          out["contacts"][i]=moving(c,assignment?b:a,begin+x,finish+y,assignment?1:-1);
          auto fresh=moving(other,assignment?a:b,begin+u,finish+v,assignment?-1:1);
          if(!second){fresh["startMs"]=other.at("startMs").get<double>()+u;fresh["endMs"]=other.at("endMs").get<double>()+v;fresh=crop(fresh,fresh.at("startMs"),fresh.at("endMs"));out["contacts"].push_back(fresh);}else out["contacts"][*second]=fresh;
          return out;};
        if(auto fixed=admit(make,method,seeds[assignment]->id,true))return fixed;
      }
    }return {};
  };
  auto resolve_j010_exact=[&]()->std::optional<json>{
    json episodes=old.at("timelineAudit").at("ambiguities");
    for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="proximity-release"||d.at("kind")=="protected-up"){
      double time=d.at("timeMs");bool causal=false;
      for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&e.at("startMs").get<double>()>=time&&e.at("startMs").get<double>()-time<4000)causal=true;
      if(causal)episodes.push_back({{"timeMs",time+4},{"kind","post-gray"}});
    }
    for(const auto &event:episodes){
      repair_checkpoint();proposals=0;proposal_limit=120;double t=event.at("timeMs");
      std::vector<const judgment::Object*> arcs;
      for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(s.present(o,t))arcs.push_back(&o);}
      if(arcs.empty())continue;
      int active=0;for(const auto &c:cs)if(base(c)&&c.at("startMs").get<double>()<=t&&c.at("endMs").get<double>()>t)++active;
      if(active==1)if(auto fixed=joint_tracks(t,"resolve-j010-exact-moving-exclusive"))return fixed;
      std::vector<std::size_t> contact_order;for(std::size_t i=0;i<cs.size();++i)contact_order.push_back(i);
      auto discrete=[&](std::size_t i){return !cs[i].at("pressSource").is_null()&&cs[i].at("endMs").get<double>()-cs[i].at("startMs").get<double>()<=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>()+eps;};
      std::stable_sort(contact_order.begin(),contact_order.end(),[&](auto i,auto j){return discrete(i)>discrete(j);});
      for(bool dual:{false,true})for(auto i:contact_order){const auto &c=cs[i];if(!base(c)||(!dual&&!judgment::definition("execution").at("search").at("replayRepair").value("singleContactExactJ010",true)))continue;
        bool participant=event.value("contact",json(nullptr))==c.at("id");
        for(const auto &id:event.value("contacts",json::array()))participant|=id==c.at("id");
        if(!participant){for(auto o:arcs)if(c.at("startMs").get<double>()<=t&&c.at("endMs").get<double>()>=t&&s.accepts(*o,at(c,t),t))participant=true;}
        if(!participant)continue;
        double start=c.at("startMs"),end=c.at("endMs"),earliest=start+(c.at("pressSource").is_null()?0:8.001);
        if(!dual&&discrete(i)&&event.at("kind")=="simultaneous-touch-priority"){
          auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==c.at("pressSource");});
          if(target!=s.objects.end())for(double dx:{0.,-.1,.1,-.2,.2,-.3,.3})for(double dy:{0.,-.1,.1,-.2,.2,-.3,.3}){
            Point q{target->point[0]+dx,target->point[1]+dy};if(!s.accepts(*target,q,start))continue;
            bool safe=true;for(double dt:{-phase,0.,phase,8.+phase})for(auto o:arcs)if(s.present(*o,start+dt)&&s.accepts(*o,q,start+dt))safe=false;
            if(!safe)continue;
            auto make=[&](double a,double,double,double){auto out=plan;auto &v=out["contacts"][i];
              v["startMs"]=start+a;v["endMs"]=end+a;
              for(auto &k:v["path"]){k["point"]=q;k["timeMs"]=k.at("timeMs").get<double>()+a;}return out;};
            if(auto fixed=admit(make,"resolve-j010-exact-spatial-press",c.at("id"),false,0,5))return fixed;
          }
        }
        if(!dual&&end-start<=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>()+eps&&!c.at("pressSource").is_null())for(double shift:{-2.,2.,-4.,4.,-6.,6.,-5.,5.}){
          auto make=[&](double a,double,double,double){auto out=plan;auto moved=c;double delta=shift+a;for(auto &k:moved["path"])k["timeMs"]=k.at("timeMs").get<double>()+delta;moved["startMs"]=start+delta;moved["endMs"]=end+delta;out["contacts"][i]=moved;return out;};
          if(auto fixed=admit(make,"resolve-j010-exact-discrete-shift",c.at("id"),false,0,std::min(phase,std::max(0.,judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase))))return fixed;
        }
        Point p=at(c,t);std::array<std::vector<Point>,3> points;
        std::vector<double> xs,ys;
        for(double dx:{0.,-.8,.8,-1.6,1.6,-2.4,2.4})xs.push_back(p[0]+dx/8.5);
        for(double dy:{0.,-1.,1.,-2.,2.,-3.,3.})ys.push_back(p[1]+dy/8.5);
        for(auto o:arcs){auto centre=s.target(*o,t);
          for(double d:{-1.,0.,1.}){xs.push_back(centre[0]+d*1.9/8.5);ys.push_back(centre[1]+d*2.5/8.5);}}
        auto interiors=[](std::vector<double> &v){std::sort(v.begin(),v.end());v.erase(std::unique(v.begin(),v.end()),v.end());auto edges=v;
          for(std::size_t k=1;k<edges.size();++k)if(edges[k]-edges[k-1]>.01)v.push_back((edges[k]+edges[k-1])/2);};
        interiors(xs);interiors(ys);
        for(double x:xs)for(double y:ys){
          Point q{x,y};bool accept[2]={false,false};bool safe[2]={true,true};
          for(auto o:arcs){int col=o->arc.color;if(col<0||col>1)continue;
            accept[col]|=s.accepts(*o,q,t);
            for(Point delta:std::array<Point,5>{{{0,0},{.025,0},{-.025,0},{0,.035},{0,-.035}}}){
              Point r{q[0]+delta[0],q[1]+delta[1]};
              if(s.accepts(*o,r,t)!=s.accepts(*o,q,t))safe[col]=false;
            }
          }
          int kind=accept[0]&&!accept[1]?0:accept[1]&&!accept[0]?1:!accept[0]&&!accept[1]?2:-1;
          if(kind>=0&&safe[0]&&safe[1])points[kind].push_back(q);
        }
        // Prefer points whose exclusive classification survives the clock
        // envelope, rather than points nearest a moving box boundary.
        for(int category=0;category<3;++category){auto &v=points[category];
          auto stability=[&](Point q){int score=0;for(double dt:{-phase,0.,phase})for(double radius:{.025,.05,.075}){
            bool stable=true;for(Point delta:std::array<Point,5>{{{0,0},{radius,0},{-radius,0},{0,radius},{0,-radius}}}){
              bool accepts[2]={false,false};for(auto o:arcs)if(o->arc.color>=0&&o->arc.color<2&&s.present(*o,t+dt))accepts[int(o->arc.color)]|=s.accepts(*o,Point{q[0]+delta[0],q[1]+delta[1]},t+dt);
              int k=accepts[0]&&!accepts[1]?0:accepts[1]&&!accepts[0]?1:!accepts[0]&&!accepts[1]?2:-1;
              stable=stable&&k==category;
            }score+=stable;
          }return score;};
          std::map<Point,double> scores;
          for(auto q:v){double separation=5.;
            for(auto o:arcs)if(o->arc.color!=category){auto centre=s.target(*o,t);separation=std::min(separation,std::max(std::abs(q[0]-centre[0])/(1.9/8.5),std::abs(std::clamp(q[1],1./8.5,5.5/8.5)-centre[1])/(2.5/8.5)));}
            scores[q]=10*stability(q)+std::min(separation,2.)-.2*std::hypot(q[0]-p[0],q[1]-p[1]);}
          std::stable_sort(v.begin(),v.end(),[&](Point a,Point b){return scores[a]>scores[b];});
        }
        if(dual){
        if(i==0||std::none_of(cs.begin(),cs.begin()+i,[&](const json &v){return base(v)&&v.at("startMs").template get<double>()<=t&&v.at("endMs").template get<double>()>t;}))
          if(auto fixed=joint_tracks(t,event.at("kind")=="post-gray"?"dye-episode-moving-exclusive":"resolve-j010-exact-moving-exclusive"))return fixed;
        // The other index may still occupy the contested midpoint. Move both
        // paths in one proposal; the four seam clocks are replayed independently.
        for(std::size_t j=0;j<cs.size();++j){const auto &other=cs[j];
          if(j==i||!base(other)||other.at("finger")==c.at("finger")||other.at("startMs").get<double>()>t||other.at("endMs").get<double>()<t)continue;
          if(!episode_pairs.insert("dual/"+json::array({std::min(i,j),std::max(i,j),t}).dump()).second)continue;
          double other_earliest=other.at("startMs").get<double>()+(other.at("pressSource").is_null()?0:8.001);
          for(int assignment:{0,1}){if(points[assignment].empty())continue;
            Point q0=points[assignment].front(),origin=at(other,t);std::vector<Point> exclusive;
            for(double dx:{0.,-.8,.8,-1.6,1.6,-2.4,2.4})for(double dy:{0.,-1.,1.,-2.,2.,-3.,3.}){
              Point q{origin[0]+dx/8.5,origin[1]+dy/8.5};bool accepts[2]={false,false};
              for(auto o:arcs)if(o->arc.color>=0&&o->arc.color<2)accepts[int(o->arc.color)]|=s.accepts(*o,q,t);
              if(accepts[1-assignment]&&!accepts[assignment])exclusive.push_back(q);
            }
            std::stable_sort(exclusive.begin(),exclusive.end(),[&](Point a,Point b){return std::hypot(a[0]-origin[0],a[1]-origin[1])<std::hypot(b[0]-origin[0],b[1]-origin[1]);});
            for(std::size_t qi=0;qi<std::min<std::size_t>(2,exclusive.size());++qi)for(double pre:{40.,80.})for(double post:(event.at("kind")=="post-gray"?std::vector<double>{100.,300.,800.}:std::vector<double>{40.,100.}))for(double stagger:{0.,-20.,20.,-40.,40.}){
              double lo0=std::max(earliest,t-pre),lo1=std::max(other_earliest,t-pre+stagger),hi0=std::min(end,t+post),hi1=std::min(other.at("endMs").get<double>(),t+post);
              if(lo0>=hi0||lo1>=hi1)continue;
              auto make=[&](double a,double b,double x,double y){auto out=plan;out["contacts"][i]=detour(c,std::max(earliest,lo0+a),hi0+b,q0);out["contacts"][j]=detour(other,std::max(other_earliest,lo1+x),hi1+y,exclusive[qi]);return out;};
              if(auto fixed=admit(make,event.at("kind")=="post-gray"?"dye-episode-dual-exclusive":"resolve-j010-exact-dual-spread",c.at("id"),true))return fixed;
            }
          }
        }
        }else{
        // Nearest representatives keep nominal replay affordable; every event
        // is visited and the search is independent of chart/source names.
        for(int kind:{0,1,2})for(std::size_t qi=0;qi<std::min<std::size_t>(10,points[kind].size());++qi){Point q=points[kind][qi];
          double overlap_start=t,overlap_end=t;
          for(auto o:arcs){overlap_start=std::min(overlap_start,o->time);overlap_end=std::max(overlap_end,o->end);}
          std::vector<std::pair<double,double>> windows{{std::max(earliest,overlap_start-2*phase),std::min(end,overlap_end+2*phase)},
            {earliest,end},{t,std::min(end,t+4*phase)},{std::max(earliest,t-3*phase),std::min(end,t+5*phase)},
            {std::max(earliest,overlap_start),std::min(end,overlap_end)}};
          if(t-start<4*phase)for(double hold:{20.,40.,60.})windows.push_back({earliest,t+hold});
          for(auto [a,b]:std::vector<std::pair<double,double>>{{-phase,2*phase},{-2*phase,2*phase},{-2*phase,3*phase},{0,2*phase},{-phase,phase}})windows.push_back({std::max(earliest,t+a),t+b});
          if(kind==2&&event.at("kind")=="simultaneous-touch-priority")for(const auto &other:cs){
            if(other.at("id")==c.at("id"))continue;bool involved=false;
            for(const auto &id:event.value("contacts",json::array()))involved|=id==other.at("id");
            if(involved)windows.push_back({std::max(earliest,t-phase),other.at("endMs").get<double>()+phase});
          }
          bool accepts_down=false;
          for(const auto &o:s.objects)if(o.id==c.at("pressSource")&&(o.kind=="tap"||o.kind=="sky")&&s.accepts(o,q,start))accepts_down=true;
          if(accepts_down){
            // No seam exists outside a contact's physical lifetime. Constant
            // exclusive control may retain the real down when it accepts it.
            auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=detour(c,start-2*phase+a,end+2*phase+b,q);return out;};
            if(auto fixed=admit(make,"resolve-j010-exact",c.at("id")))return fixed;
          }
          for(auto [lo,hi]:windows){hi=std::min(hi,end);if(lo>=hi||lo>end)continue;
            auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=detour(c,std::max(earliest,lo+a),hi+b,q);return out;};
            if(auto fixed=admit(make,"resolve-j010-exact",c.at("id")))return fixed;
          }
        }
        if(c.at("pressSource").is_null()&&t-start<4*phase)for(double delay:{12.,24.,40.,60.}){
          if(t+delay+phase>=end)continue;
          auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,t+delay+a,end);return out;};
          if(auto fixed=admit(make,"resolve-j010-exact-delay",c.at("id")))return fixed;
        }
        if(end-t<=4*phase){double last=start+(c.at("pressSource").is_null()?0:8);
          for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id"))last=std::max(last,h.at("timeMs").get<double>());
          for(double lead:{phase,2*phase}){double up=std::max(last+2*phase,t-lead);if(up+phase>=end)continue;
            auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,start,up+a);return out;};
            if(auto fixed=admit(make,"resolve-j010-exact-trim",c.at("id")))return fixed;
          }
        }
        }
      }
    }return {};
  };
  if(judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))
    if(!old.at("timelineAudit").at("ambiguities").empty())if(auto fixed=resolve_j010_exact())return fixed;
  proposals=0;proposal_limit=900;
  // Presence edits are generated for every physical participant, including
  // stationary contacts and short discrete competitors. No declared owner is
  // trusted: independent replay decides which acquisition order is admissible.
  if(judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))
  for(const auto &event:old.at("timelineAudit").at("ambiguities")){
    proposals=0;double t=event.at("timeMs");
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c))continue;
      bool participant=event.value("contact",json(nullptr))==c.at("id");
      if(event.contains("contacts"))for(const auto &id:event.at("contacts"))participant|=id==c.at("id");
      if(!participant)continue;
      double start=c.at("startMs"),end=c.at("endMs");
      if(c.at("pressSource").is_null()&&t-start<=4*phase)
      for(double delay:{phase,2*phase,3*phase,4*phase}){
        if(start+delay+phase>=end)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,start+delay+a,end);return out;};
        auto fixed=admit(make,"ambiguity-delayed-start",c.at("id"));if(fixed)return fixed;
      }
      // A single contact may leave both boxes while the other acquires.
      // Preserve the opening physical down and independently perturb both detour seams.
      for(double duration:{20.,40.,60.}){
        double lo=std::max(start+8,t-phase),hi=t+duration;
        if(hi+2*phase>=end||lo>=hi)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;double begin=std::max(start+8,lo+a),finish=hi+b;json path=json::array();
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          knot(path,begin,at(c,begin));knot(path,begin+1,Point{at(c,begin)[0],-.5});knot(path,finish,Point{at(c,finish)[0],-.5});
          knot(path,finish+phase,at(c,finish+phase));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>finish+phase)path.push_back(k);
          out["contacts"][i]["path"]=path;return out;};
        auto fixed=admit(make,"single-contact-outside-reentry",c.at("id"));if(fixed)return fixed;
      }
      if(end<=t+3*phase)for(double lead:{phase,2*phase,3*phase}){
        if(t-lead-phase<=start+8)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,start,t-lead+a);return out;};
        auto fixed=admit(make,"ambiguity-early-tail-release",c.at("id"));if(fixed)return fixed;
      }
      for(double delay:{2*phase,4*phase,8*phase}){
        double up=t-2*phase,entry=t+delay;
        if(up-phase<=start+8||entry+phase>=end-phase)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,start,up+a);auto tail=crop(c,entry+b,end);tail["id"]=c.at("id").get<std::string>()+"/single-reentry";tail["pressSource"]=nullptr;out["contacts"].push_back(tail);return out;};
        auto fixed=admit(make,"single-contact-ordered-reentry",c.at("id"));if(fixed)return fixed;
      }
      if(event.at("kind")=="simultaneous-touch-priority"&&end-start>8+4*phase)
      for(const auto &other:cs){if(other.at("id")==c.at("id")||other.at("startMs").get<double>()>t||other.at("endMs").get<double>()<t||other.at("endMs").get<double>()-other.at("startMs").get<double>()>8+eps)continue;
        for(double padding:{phase,2*phase,3*phase}){double entry=other.at("endMs").get<double>()+padding;if(entry+3*phase>=end)continue;
          auto make=[&](double a,double b,double,double){auto out=plan;json path=json::array();double arrive=entry+a,ret=entry+2*phase+b;Point press=at(c,start);knot(path,start,press);knot(path,arrive,press);knot(path,ret,at(c,ret));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);out["contacts"][i]["path"]=path;return out;};
          auto fixed=admit(make,"touch-priority-press-carry-delay",c.at("id"));if(fixed)return fixed;
        }
      }
      if(event.at("kind")=="simultaneous-touch-priority"&&!c.at("pressSource").is_null()&&end-start<=8+eps)
      for(double shift:{-4.,4.,-8.,8.,-12.,12.}){
        // Shift both endpoints together; the independent clocks still perturb
        // the physical down and up separately by the configured phase margin.
        auto make=[&](double a,double b,double,double){auto out=plan;auto d=c;d["startMs"]=start+shift+a;d["endMs"]=end+shift+b;d["path"]=json::array();knot(d["path"],start+shift+a,at(c,start));knot(d["path"],end+shift+b,at(c,end));out["contacts"][i]=d;return out;};
        auto fixed=admit(make,"touch-priority-discrete-shift",c.at("id"));if(fixed)return fixed;
      }
    }
  }
  proposals=0;
  // A simultaneous Sky/Tap may precede continuous Hold visits inside their
  // genuine scoring windows. Only the two physical base indices participate.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"&&!e.at("sources").empty()){
    auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(target==s.objects.end()||(target->kind!="sky"&&target->kind!="tap"))continue;
    double down=target->time;
    for(const std::string finger:{"L.index","R.index"}){
      std::vector<std::size_t> affected;std::vector<const judgment::Object*> holds;
      double finish=down+5*phase;bool eligible=true;
      for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(c.at("finger")!=finger||c.at("endMs").get<double>()<=down-2*phase-8||c.at("startMs").get<double>()>=finish)continue;
        if(c.at("startMs").get<double>()<down&&c.at("endMs").get<double>()<=down-2*phase)continue;
        // Keep prior real downs intact. An existing simultaneous discrete
        // input is a different packet role, never a disposable Hold visit.
        if(!c.at("pressSource").is_null()&&c.at("startMs").get<double>()>=down-2*phase-8){eligible=false;break;}
        for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];
          for(double t=std::max(down-2*phase-8,c.at("startMs").get<double>());t<std::min(finish,c.at("endMs").get<double>());t+=4)
            if(s.present(arc,t)&&s.accepts(arc,at(c,t),t))eligible=false;
        }
        for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()>=down-2*phase&&h.at("timeMs").get<double>()<=finish)
          for(const auto &o:s.objects)if(o.id==h.at("source")&&o.kind=="hold"&&std::find(holds.begin(),holds.end(),&o)==holds.end())holds.push_back(&o);
        affected.push_back(i);
      }
      if(!eligible||affected.empty()||holds.empty()||holds.size()>2)continue;
      for(bool reverse:{false,true})for(double arrival:{phase,2*phase}){
        auto order=holds;if(reverse)std::reverse(order.begin(),order.end());
        auto make=[&](double seam,double clock,double,double){auto out=plan;json contacts=json::array();
          for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(std::find(affected.begin(),affected.end(),i)==affected.end()){contacts.push_back(c);continue;}
            double cut=down-2*phase-8+seam;
            if(c.at("startMs").get<double>()<cut){
              if(!c.at("pressSource").is_null()&&cut<c.at("startMs").get<double>()+8)return plan;
              contacts.push_back(crop(c,c.at("startMs"),cut));
            }
            if(c.at("endMs").get<double>()>finish+seam){auto suffix=crop(c,finish+seam,c.at("endMs"));suffix["id"]=c.at("id").get<std::string>()+"/hold-deferred-suffix";suffix["pressSource"]=nullptr;contacts.push_back(suffix);}
          }
          double t=down+clock;json path=json::array();knot(path,t,target->point);knot(path,t+8,target->point);
          double visit=down+arrival;
          for(auto hold:order){if(visit<=t+8)return plan;knot(path,visit,s.target(*hold,visit));knot(path,visit+phase,s.target(*hold,visit));visit+=2*phase;}
          knot(path,std::max(finish+seam,visit-phase),s.target(*order.back(),finish));
          auto c=json{{"id","hold-deferred/"+target->id+"/"+finger},{"finger",finger},{"startMs",t},{"endMs",path.back().at("timeMs")},{"path",path},{"pressSource",target->id},{"sources",{target->id}},{"judgmentHits",json::array()},{"method","hold-deferred-discrete-packet"}};
          for(auto o:order)c["sources"].push_back(o->id);contacts.push_back(c);out["contacts"]=contacts;return out;
        };
        const double probe=std::min(phase,std::max(0.,judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase));
        if(auto fixed=admit(make,"hold-deferred-discrete-packet",target->id,false,probe))return fixed;
      }
    }
  }
  proposals=0;
  // Continue with the contact that actually acquired the requested color.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&!e.at("sources").empty()){
    auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(target==s.objects.end()||target->kind!="arc")continue;
    double t=e.at("startMs");auto track=chain(&*target);double finish=target->end;for(auto o:track)finish=std::max(finish,o->end);
    for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("color")==target->arc.color&&d.at("timeMs").get<double>()<=t){
      for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];double end=c.at("endMs");
        if(!base(c)||c.at("id")!=d.at("contact")||end>=finish||t-end>1000)continue;
        bool free=true;for(std::size_t j=0;j<cs.size();++j)if(j!=i&&cs[j].at("finger")==c.at("finger")&&cs[j].at("startMs").get<double>()<finish+phase&&cs[j].at("endMs").get<double>()>end)free=false;
        if(!free)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;auto extended=c;extended["endMs"]=finish+phase+b;knot(extended["path"],finish+phase+b,at(c,end));
          out["contacts"][i]=moving(extended,track,std::max(c.at("startMs").get<double>()+8,end-phase)+a,finish+phase+b,0);return out;};
        if(auto fixed=admit(make,"actual-color-owner-continuation",target->id))return fixed;
      }
    }
  }
  // Occupied index excursions: full replay decides whether protection survives.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"&&!e.at("sources").empty()){
    auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(target==s.objects.end()||(target->kind!="tap"&&target->kind!="sky"))continue;
    double t=target->time;
    bool occupied=false;for(auto ai:s.arc_objects)if(s.present(s.objects[ai],t))occupied=true;
    if(!occupied)continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c))continue;
      double start=c.at("startMs"),end=c.at("endMs");if(start>=t-48||end<=t+8)continue;
      for(double release:release_centres(s,old,c,t,phase))for(bool stabilize:{false,true}){
        if(end<=t+28)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;double down=t+b,ret=down+28;
          out["contacts"][i]=crop(c,start,release+a);auto tail=c;tail["id"]=c.at("id").get<std::string>()+"/occupied-excursion";
          tail["startMs"]=down;tail["pressSource"]=target->id;json path=json::array();knot(path,down,target->point);knot(path,down+8,target->point);knot(path,ret,at(c,ret));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);tail["path"]=path;out["contacts"].push_back(tail);
          if(stabilize)for(std::size_t j=0;j<cs.size();++j)if(j!=i&&base(cs[j])&&std::abs(cs[j].at("startMs").get<double>()-t)<9){
            auto point=at(cs[j],cs[j].at("endMs"));for(auto &k:out["contacts"][j]["path"])k["point"]=point;
          }return out;};
        if(auto fixed=admit(make,"occupied-discrete-two-stage",target->id,false,5))return fixed;
      }
      bool final=false;for(const auto &o:s.objects)if(o.kind=="arc"&&!o.ticks.empty()){const auto &tick=s.ticks[o.ticks.back()];for(auto w:tick.contact_windows)if(w[0]<=t+25&&w[1]>=t)final=true;}
      if(!final)continue;
      for(double late:{24.,22.,20.}){
        auto make=[&](double a,double b,double,double){auto out=plan;double up=t+late+a,down=t+late+1+b;if(up>=down||down>t+25||down<t-25)return json(nullptr);
          out["contacts"][i]=crop(c,start,up);json path=json::array();knot(path,down,target->point);knot(path,down+8,target->point);
          out["contacts"].push_back({{"id",c.at("id").get<std::string>()+"/late-discrete"},{"finger",c.at("finger")},{"startMs",down},{"endMs",down+8},{"path",path},{"pressSource",target->id}});return out;};
        if(auto fixed=admit(make,"post-final-tick-late-discrete",target->id,false,5))return fixed;
      }
    }
  }
  // Recover a real down in a hit-free interval. Prefix score times come from
  // the actual replay ledger, never AFF duration or declared contact sources.
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"&&!e.at("sources").empty()){
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(oi==s.objects.end()||(oi->kind!="tap"&&oi->kind!="sky"))continue;
    double down=oi->time;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(!base(c))continue;
      double start=c.at("startMs"),end=c.at("endMs");
      bool pull=c.at("pressSource").is_null()&&start>=down-phase&&start<=down+4*phase;
      double last=start+(c.at("pressSource").is_null()?0:8);
      for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()<down)last=std::max(last,h.at("timeMs").get<double>());
      if(!pull&&!(start<down&&end>down&&down-last>=2*phase+16))continue;
      if(end<=down+8+3*phase)continue;
      for(double release:{last+8+phase,last+2*phase,down-2*phase-8})for(double blend:{8.,phase})for(bool swap:{false,true}){
        if(!pull&&(release-phase<=start+8||release+phase>=down-phase))continue;
        if(!pull){
          std::set<int> owned;std::map<int,bool> prot;
          for(const auto &d:old.at("timelineAudit").at("dye")){double dt=d.at("timeMs");if(dt>release+eps)break;int col=d.at("color");const auto &k=d.at("kind");
            if(k=="group-protection")prot[col]=true;
            else if(k=="protected-up"){prot[col]=false;if(d.at("contact")==c.at("id"))owned.erase(col);}
            else if(k=="acquire"){if(d.at("contact")==c.at("id"))owned.insert(col);else owned.erase(col);}
            else if(k=="proximity-release"||k=="cooldown-start"){if(d.at("contact")==c.at("id"))owned.erase(col);}
          }
          bool unprotected_lift=false;for(int col:owned)if(!prot[col]){
            bool clears=false;for(const auto &g:s.color_groups)if(g.color==col&&g.end>=release-eps&&g.end<=down+8+phase)clears=true;
            if(!clears)unprotected_lift=true;
          }
          if(unprotected_lift)continue;
        }
        auto make=[&](double a,double b,double,double){auto out=plan;auto tail=c;double d=down+b,ret=down+8+phase+blend;
          tail["id"]=c.at("id").get<std::string>()+"/discrete-gap";tail["pressSource"]=oi->id;tail["startMs"]=d;json path=json::array();Point press=oi->point;
          if(swap)for(auto &other:out["contacts"])if(other.at("finger")!=c.at("finger")&&base(other)&&std::abs(other.at("startMs").get<double>()-down)<eps&&!other.at("pressSource").is_null()){
            auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==other.at("pressSource");});
            if(object!=s.objects.end()){press=object->point;tail["pressSource"]=object->id;other["pressSource"]=oi->id;for(auto &k:other["path"])if(k.at("timeMs").get<double>()<=down+8)k["point"]=oi->point;}break;
          }
          knot(path,d,press);knot(path,d+8,press);knot(path,ret,at(c,ret));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);tail["path"]=path;
          if(pull){out["contacts"][i]=tail;
            for(std::size_t j=0;j<cs.size();++j)if(j!=i&&cs[j].at("finger")==c.at("finger")&&cs[j].at("endMs").get<double>()<=start&&cs[j].at("endMs").get<double>()>down-2*phase-8){double lastHit=cs[j].at("startMs").get<double>()+8;for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==cs[j].at("id"))lastHit=std::max(lastHit,h.at("timeMs").get<double>());double up=std::max(lastHit+2*phase,down-2*phase-8)+a;if(up<cs[j].at("endMs").get<double>())out["contacts"][j]=crop(cs[j],cs[j].at("startMs"),up);}
          }else{out["contacts"][i]=crop(c,start,release+a);out["contacts"].push_back(tail);}return out;};
        auto fixed=admit(make,pull?"tight-gap-carry-pull":"hit-free-discrete-gap-split",oi->id,false,std::min(phase,std::max(0.,judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase)));if(fixed)return fixed;
      }
    }
  }
  proposals=0;
  for(const auto &e:old.at("issues")){
    repair_checkpoint();if(e.at("sources").empty())continue;
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});if(oi==s.objects.end())continue;
    double t=e.at("startMs");
    if(e.at("rule")=="E006"&&oi->kind=="arc"){
      double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
      const json *cause=nullptr;
      for(const auto &d:old.at("timelineAudit").at("dye")){double dt=d.at("timeMs");if(dt>t)break;if(d.at("color")==oi->arc.color&&d.at("kind")=="cooldown-start"&&t-dt<=cooldown)cause=&d;}
      // A fresh unprotected post-gray owner can steal the needed color.
      // Delay only a non-press base contact; all earlier hits remain mandatory.
      for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("color")==oi->arc.color&&d.at("timeMs").get<double>()<=t&&t-d.at("timeMs").get<double>()<=300){
        double acquired=d.at("timeMs");
        for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(c.at("id")!=d.at("contact")||!base(c)||!c.at("pressSource").is_null())continue;
          for(double delay:{2*phase,4*phase,8*phase}){double entry=acquired+delay;if(entry+phase>=c.at("endMs").get<double>())continue;
            auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,entry+b,c.at("endMs"));return out;};auto fixed=admit(make,"post-gray-owner-delay",oi->id);if(fixed)return fixed;
          }
        }
      }
      if(!cause)continue;
      for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(c.at("id")!=cause->at("contact")||!base(c))continue;
        double up=c.at("endMs");
        // Extend or stitch a no-required-down successor. A short discrete
        // blocker may move to the other index; replay proves its calendar.
        double chainEnd=oi->end;const judgment::ColorGroup *chain=nullptr;
        for(const auto &g:s.color_groups)for(auto member:g.members)if(s.objects[member].id==oi->id){chain=&g;chainEnd=g.end;}
        auto chainTarget=[&](double q){const judgment::Object *target=&*oi;if(chain)for(auto member:chain->members){const auto &o=s.objects[member];if(o.time<=q&&o.end>=q){target=&o;break;}}return s.target(*target,q);};
        for(double finish:{t+3*phase,std::max(t+3*phase,oi->end+3*phase),std::max(t+3*phase,chainEnd+3*phase)})for(double bridgeLead:{2*phase,0.,-phase})for(int mode:{0,1,2}){
          auto make=[&](double a,double b,double,double){auto out=plan;double bridge=std::max(c.at("startMs").get<double>()+8,up-bridgeLead+a),end=finish+b;auto merged=c;json path=json::array();
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<bridge)path.push_back(k);knot(path,bridge,at(c,bridge));
            for(double q=bridge+4;q<end;q+=5){auto p=at(c,bridge),target=chainTarget(q);double blend=std::clamp((q-bridge)/phase,0.,1.);knot(path,q,{p[0]+blend*(target[0]-p[0]),p[1]+blend*(target[1]-p[1])});}knot(path,end,chainTarget(end));merged["path"]=path;merged["endMs"]=end;
            out["contacts"][i]=merged;std::vector<std::size_t> removed;
            if(mode==2)for(std::size_t j=0;j<cs.size();++j)if(j!=i&&base(cs[j])&&cs[j].at("startMs").get<double>()>=up-eps)
              out["contacts"][j]["finger"]=cs[j].at("finger")=="L.index"?"R.index":"L.index";
            for(std::size_t j=cs.size();j-->0;)if(j!=i&&out["contacts"][j].at("finger")==c.at("finger")&&cs[j].at("startMs").get<double>()>=up&&cs[j].at("startMs").get<double>()<=end+phase){
              if(cs[j].at("pressSource").is_null()){
                if(cs[j].at("endMs").get<double>()>end){auto &m=out["contacts"][i];for(const auto &k:cs[j].at("path"))if(k.at("timeMs").get<double>()>end)m["path"].push_back(k);m["endMs"]=cs[j].at("endMs");}
              }else if(mode==1&&cs[j].at("endMs").get<double>()-cs[j].at("startMs").get<double>()<=8+eps){out["contacts"][j]["finger"]=c.at("finger")=="L.index"?"R.index":"L.index";continue;}else continue;
              removed.push_back(j);
            }for(auto j:removed)out["contacts"].erase(out["contacts"].begin()+j);return out;};
          auto fixed=admit(make,"cooldown-hold-through",oi->id);if(fixed)return fixed;
        }
        for(double shift:{-4*phase,-2*phase,2*phase,4*phase,8*phase}){
          double release=up+shift;if(release-phase<=c.at("startMs").get<double>()+8)continue;
          auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,c.at("startMs"),release+a);return out;};
          auto fixed=admit(make,"cooldown-local-release",oi->id);if(fixed)return fixed;
        }
        for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("timeMs").get<double>()<up&&d.at("timeMs").get<double>()>c.at("startMs").get<double>()+8&&d.at("color")==oi->arc.color&&(d.at("kind")=="group-protection"||(d.at("kind")=="proximity-release"&&d.value("contact",json(nullptr))==c.at("id")))){
          double safe=d.at("timeMs");for(double lead:{2*phase,phase,0.,-phase}){auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,c.at("startMs"),safe+lead+a);return out;};auto fixed=admit(make,"cooldown-trim-to-safe-release",oi->id);if(fixed)return fixed;}
        }
      }
    }
    if(e.at("rule")!="T003"||e.at("sources").size()!=2)continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(c.at("id")!=e.at("sources")[1]||!base(c))continue;
      double start=c.at("startMs"),end=c.at("endMs");
      // Preserve every concurrent source actually controlled by this episode.
      auto sharedPoint=[&](double q){
        std::vector<const judgment::Object*> active{&*oi};
        for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")){
          auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==h.at("source");});
          if(o!=s.objects.end()&&(o->kind=="arc"||o->kind=="hold")&&s.present(*o,q)&&s.accepts(*o,at(c,q),q)&&std::find(active.begin(),active.end(),&*o)==active.end())active.push_back(&*o);
        }
        double lx=-1e30,hx=1e30,ly=-1e30,hy=1e30;
        for(auto o:active){auto p=s.target(*o,q);double rx=(o->kind=="hold"?2.4:1.9)/8.5,ry=2.5/8.5;lx=std::max(lx,p[0]-rx+.025);hx=std::min(hx,p[0]+rx-.025);ly=std::max(ly,p[1]-ry+.035);hy=std::min(hy,p[1]+ry-.035);}
        Point p{(lx+hx)/2,(ly+hy)/2};
        for(auto o:active)for(Point delta:std::array<Point,5>{{{0,0},{.025,0},{-.025,0},{0,.035},{0,-.035}}})if(!s.accepts(*o,Point{p[0]+delta[0],p[1]+delta[1]},q))return at(c,q);
        return p;
      };
      if(t>start+phase&&t<end-phase){
        auto make=[&](double a,double b,double,double){auto out=plan;double lo=std::max(start+8,t-2*phase+a),hi=std::min(end,t+2*phase+b);json path=json::array();
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo)path.push_back(k);knot(path,lo,at(c,lo));
          for(double q=lo+2;q<hi;q+=2){auto p=at(c,q),v=sharedPoint(q);double blend=std::clamp(std::min(q-lo,hi-q)/phase,0.,1.);knot(path,q,{p[0]+blend*(v[0]-p[0]),p[1]+blend*(v[1]-p[1])});}
          knot(path,hi,at(c,hi));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);out["contacts"][i]["path"]=path;return out;};
        auto fixed=admit(make,"t003-shared-intersection",oi->id);if(fixed)return fixed;
      }
      for(std::size_t j=0;j<cs.size();++j){const auto &n=cs[j];double ns=n.at("startMs");
        if(j==i||n.at("finger")!=c.at("finger")||ns<end||ns>end+2*phase)continue;
        if(!n.at("pressSource").is_null()){
          for(double delay:{3.,5.}){
            auto make=[&](double a,double b,double,double){auto out=plan;double finish=t+phase+2+a,down=ns+delay+b;
              auto d=c;json path=c.at("path");if(finish>end)knot(path,finish,sharedPoint(finish));else d=crop(c,start,finish);if(finish>end){d["path"]=path;d["endMs"]=finish;}out["contacts"][i]=d;
              auto next=n;next["startMs"]=down;next["endMs"]=n.at("endMs").get<double>()+delay+b;for(auto &k:next["path"])k["timeMs"]=k.at("timeMs").get<double>()+delay+b;out["contacts"][j]=next;return out;};
            double allowance=judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase-delay;
            if(allowance<=0)continue;
            auto fixed=admit(make,"t003-terminal-down-successor",oi->id,false,std::min(1.,allowance/2));if(fixed)return fixed;
          }
          for(bool move_next:{true,false}){auto make=[&](double,double,double,double){auto out=plan;out["contacts"][move_next?j:i]["finger"]=c.at("finger")=="L.index"?"R.index":"L.index";return out;};auto fixed=admit(make,"t003-opposite-index-successor",oi->id);if(fixed)return fixed;}
        }else{
          auto make=[&](double a,double b,double,double){auto out=plan;auto d=c;json path=json::array();double bridge=std::max(start+8,t-2*phase+a),finish=n.at("endMs");
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<bridge)path.push_back(k);knot(path,bridge,at(c,bridge));
            for(double q=bridge+2;q<ns+phase+b;q+=2)knot(path,q,sharedPoint(q));
            for(const auto &k:n.at("path"))if(k.at("timeMs").get<double>()>=ns+phase+b)path.push_back(k);
            knot(path,finish,at(n,finish));d["path"]=path;d["endMs"]=finish;out["contacts"][i]=d;out["contacts"].erase(out["contacts"].begin()+j);return out;};
          auto fixed=admit(make,"t003-terminal-free-successor",oi->id);if(fixed)return fixed;
        }
      }
      if(e.at("reason")=="Stationary shortcut depends on insufficient margin")for(int extend:{0,1}){
        double lo=std::max(start+8,oi->time-phase),hi=std::min(end,oi->end+phase);
        auto make=[&](double a,double b,double,double){auto out=plan;auto d=c;double begin=start,finish=end;if(extend&&c.at("pressSource").is_null()){begin-=2*phase-a;finish+=2*phase+b;}json path=json::array();double l=extend?begin:std::min(end,std::max(begin,lo+a)),h=extend?std::min(finish,oi->end+2*phase+b):std::min(end,std::max(l,hi+b));knot(path,begin,extend?s.target(*oi,begin):at(c,begin));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>begin&&k.at("timeMs").get<double>()<l)path.push_back(k);for(double q=l;q<h;q+=4)knot(path,q,s.target(*oi,q));knot(path,h,s.target(*oi,h));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>h)path.push_back(k);knot(path,finish,at(c,finish));d["path"]=path;d["startMs"]=begin;d["endMs"]=finish;out["contacts"][i]=d;return out;};
        auto fixed=admit(make,"t003-stationary-to-tracking",oi->id);if(fixed)return fixed;
      }
      for(double lead:{phase,2*phase,3*phase})if(t-lead-phase>start+8){
        auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,start,t-lead+a);return out;};
        auto fixed=admit(make,"t003-early-tail-release",oi->id);if(fixed)return fixed;
      }
      // Let the adjacent opposite index straddle the fragile handoff while
      // the grazing tail lifts early. Its physical down remains mandatory.
      for(std::size_t j=0;j<cs.size();++j){const auto &n=cs[j];if(!base(n)||n.at("finger")==c.at("finger")||!n.at("pressSource").is_null())continue;
        double ns=n.at("startMs"),ne=n.at("endMs");if(ns>t+3*phase||ne<t-3*phase||ne<=t+3*phase||t-2*phase<=start+8)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;out["contacts"][i]=crop(c,start,t-phase+a);auto d=n;double lo=std::min(ns,t-3*phase+b),ret=t+3*phase;json path=json::array();
          for(double q=lo;q<ret;q+=4)knot(path,q,s.target(*oi,q));knot(path,ret,at(n,ret));for(const auto &k:n.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);d["path"]=path;d["startMs"]=lo;out["contacts"][j]=d;return out;};
        auto fixed=admit(make,"t003-opposite-boundary-extension",oi->id);if(fixed)return fixed;
      }
      for(double width:{2*phase,4*phase,8*phase,12*phase}){
        if(t-2*phase<=start+8||t+2*phase>=end)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;json path=json::array();double lo=std::max(start+8,t-width+a),hi=std::min(end,t+width+b);
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo)path.push_back(k);knot(path,lo,at(c,lo));
          for(double q=lo+4;q<hi;q+=4){auto p=at(c,q),v=s.target(*oi,q);double blend=std::clamp(std::min(q-lo,hi-q)/phase,0.,1.);knot(path,q,{p[0]+blend*(v[0]-p[0]),p[1]+blend*(v[1]-p[1])});}knot(path,hi,at(c,hi));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);out["contacts"][i]["path"]=path;return out;};
        auto fixed=admit(make,"t003-centre-tracking",oi->id);if(fixed)return fixed;
      }
      if(e.at("reason")!="Partial shared control depends on insufficient margin")continue;
      std::string finger=c.at("finger")=="L.index"?"R.index":"L.index";
      for(int window:{0,1})for(int detour:{0,1,2}){
        double lo=(window?oi->time:t)-3*phase-8,hi=(window?oi->end:t)+3*phase+8;bool free=true;
        for(const auto &n:cs)if(n.at("finger")==finger&&n.at("startMs").get<double>()<=hi+phase&&n.at("endMs").get<double>()>=lo-phase)free=false;if(!free)continue;
        auto make=[&](double a,double b,double,double){auto out=plan;auto d=c;double l=lo+a,h=hi+b;d["id"]=c.at("id").get<std::string>()+"/offload/"+oi->id;d["finger"]=finger;d["pressSource"]=nullptr;d["sources"]=json::array({oi->id});d["startMs"]=l;d["endMs"]=h;d["method"]="source-centre";json path=json::array();for(double q=l;q<h;q+=4)knot(path,q,s.target(*oi,q));knot(path,h,s.target(*oi,h));d["path"]=path;out["contacts"].push_back(d);
          if(detour){json p=json::array();double left=std::max(start+8,l-phase),right=std::min(end,h+phase);for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<left)p.push_back(k);knot(p,left,at(c,left));for(double q=std::max(left,l);q<=std::min(right,h);q+=4){Point pos{at(c,q)[0],-.35};if(detour==2)for(const auto &hit:old.at("judgmentHits"))if(hit.at("contact")==c.at("id")&&hit.at("source")!=oi->id){auto other=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==hit.at("source");});if(other!=s.objects.end()&&s.present(*other,q)&&s.accepts(*other,at(c,q),q)){pos=s.target(*other,q);break;}}knot(p,q,pos);}knot(p,right,at(c,right));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>right)p.push_back(k);out["contacts"][i]["path"]=p;}return out;};
        auto fixed=admit(make,"t003-opposite-index-offload",oi->id);if(fixed)return fixed;
      }
    }
  }
  proposals=0;
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  // Joint geometry covers branching dual-color arcs after proximity-release.
  // Each side has independent departure/entry clocks (81 full replays).
  json dye_events=old.at("timelineAudit").at("ambiguities");
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006"&&!issue.at("sources").empty()){
    auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==issue.at("sources")[0]&&o.kind=="arc";});if(target==s.objects.end())continue;
    double t=issue.at("startMs"),gray=-1e30;
    for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="proximity-release"&&d.at("timeMs").get<double>()<=t&&d.at("timeMs").get<double>()>=t-2000)gray=std::max(gray,d.at("timeMs").get<double>());
    if(gray<0)continue;
    for(auto oi:s.arc_objects){const auto &other=s.objects[oi];if(other.arc.color==target->arc.color||!s.present(other,gray))continue;
      json event={{"timeMs",gray},{"sources",{target->id,other.id}},{"kind","post-gray-e006"}};
      if(std::find(dye_events.begin(),dye_events.end(),event)==dye_events.end())dye_events.push_back(event);break;
    }
  }
  for(const auto &event:dye_events){
    repair_checkpoint();proposals=0;double time=event.at("timeMs");if(!event.contains("sources")||event.at("sources").size()!=2)continue;
    std::vector<const judgment::Object*> targets;
    for(const auto &id:event.at("sources"))for(const auto &o:s.objects)if(o.id==id&&o.kind=="arc")targets.push_back(&o);
    if(targets.size()!=2)continue;
    std::vector<std::size_t> indices;
    for(std::size_t i=0;i<cs.size();++i)if(base(cs[i])&&cs[i].at("startMs").get<double>()<=time&&cs[i].at("endMs").get<double>()>=time)indices.push_back(i);
    if(indices.empty()||indices.size()>2)continue;
    if(event.at("kind")=="post-gray-e006"&&indices.size()==2){
      const auto &c=cs[indices[0]],&d=cs[indices[1]];
      for(double blend:{phase,2*phase}){
        double cut=std::max({time,c.at("startMs").get<double>()+8,d.at("startMs").get<double>()+8});
        if(cut+blend+phase>=std::min(c.at("endMs").get<double>(),d.at("endMs").get<double>()))continue;
        auto make=[&](double a,double b,double,double){auto out=plan;
          for(int side=0;side<2;++side){const auto &from=cs[indices[side]],&to=cs[indices[1-side]];double seam=std::max(from.at("startMs").get<double>()+8,cut+(side?b:a));json path=json::array();
            for(const auto &k:from.at("path"))if(k.at("timeMs").get<double>()<seam)path.push_back(k);
            knot(path,seam,at(from,seam));knot(path,seam+blend,at(to,seam+blend));
            for(const auto &k:to.at("path"))if(k.at("timeMs").get<double>()>seam+blend)path.push_back(k);
            out["contacts"][indices[side]]["path"]=path;out["contacts"][indices[side]]["endMs"]=to.at("endMs");
          }return out;};
        auto fixed=admit(make,"post-gray-dual-suffix-exchange",targets[0]->id);if(fixed)return fixed;
      }
    }
    for(double delay:{20.,40.,60.,100.,160.,240.})for(int swap:{0,1}){
      std::vector<Point> points;bool ready=true;
      for(std::size_t side=0;side<indices.size();++side){const auto &o=*targets[(side+swap)%2];double entry=time+delay+side*2*phase;std::optional<Point> chosen;double distance=1e30;
        for(double dx:{0.,-.12,.12,-.24,.24,-.36,.36})for(double dy:{0.,-.12,.12,-.24,.24}){auto p=s.target(o,entry);p[0]+=dx;p[1]+=dy;bool exclusive=true;
          for(double dt:{-phase,0.,phase})for(Point off:std::array<Point,5>{{{0,0},{.025,0},{-.025,0},{0,.035},{0,-.035}}}){Point q{p[0]+off[0],p[1]+off[1]};if(!s.accepts(o,q,entry+dt)||s.color_released(o,entry+dt))exclusive=false;for(auto ai:s.arc_objects){const auto &other=s.objects[ai];if(other.arc.color!=o.arc.color&&s.present(other,entry+dt)&&!s.color_released(other,entry+dt)&&s.accepts(other,q,entry+dt))exclusive=false;}}
          double d=dx*dx+dy*dy;if(exclusive&&d<distance){chosen=p;distance=d;}
        }
        if(!chosen){ready=false;break;}points.push_back(*chosen);
      }if(!ready)continue;
      for(int style:{0,1}){
        bool carry=false;
        for(auto i:indices)if(!cs[i].at("pressSource").is_null()&&time-2*phase<=cs[i].at("startMs").get<double>()+8)carry=true;
        auto make=[&](double a,double b,double x,double y){auto out=plan;
          for(std::size_t side=0;side<indices.size();++side){auto i=indices[side];const auto &c=cs[i];double start=c.at("startMs"),end=c.at("endMs");double up=std::max(start+8,time-2*phase)+(side?x:a),entry=time+delay+side*2*phase+(side?y:b);const auto &o=*targets[(side+swap)%2];auto d=c;json path=json::array();
            bool split=style==1||(carry&&time-2*phase<=start+8);
            if(split){double release=carry?start+8:up;out["contacts"][i]=crop(c,start,release);d["id"]=c.at("id").get<std::string>()+"/exclusive-tail";d["pressSource"]=nullptr;d["startMs"]=entry;}
            else {for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<up)path.push_back(k);knot(path,up,Point{points[side][0],-.35});knot(path,entry-phase,Point{points[side][0],-.35});}
            knot(path,entry,points[side]);double finish=std::min(end,std::max(time+delay+6*phase,entry+2*phase));
            for(double t=entry+phase;t<finish;t+=4)knot(path,t,s.target(o,t));knot(path,finish,s.target(o,finish));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>finish)path.push_back(k);d["path"]=path;
            if(split)out["contacts"].push_back(d);else out["contacts"][i]=d;
          }return out;};
        auto fixed=admit(make,carry?"carry-split-exclusive-acquisition":"coupled-exclusive-reentry",targets[swap]->id,indices.size()==2);if(fixed)return fixed;
        if(proposals>=180)return {};
      }
    }
  }
  // Project both calendars through a cluster of partial shared-control
  // margins. The protected prefix remains on its original absolute clock.
  if(judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))
  for(const auto &event:old.at("issues"))if(event.at("rule")=="T003"){
    double time=event.at("startMs"),lo=time-6*phase,hi=time+6*phase;
    for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"&&e.at("startMs").get<double>()>=time&&e.at("startMs").get<double>()<time+1000)hi=std::max(hi,e.at("endMs").get<double>()+4*phase);
    std::vector<std::size_t> active;for(std::size_t i=0;i<cs.size();++i)if(base(cs[i])&&cs[i].at("startMs").get<double>()<lo&&cs[i].at("endMs").get<double>()>lo)active.push_back(i);
    for(auto i:active)for(auto j:active)if(i!=j&&cs[i].at("finger")!=cs[j].at("finger"))for(int assignment:{0,1}){
      std::vector<const judgment::Object*> tracks[2];for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.end>=lo&&o.time<=hi)tracks[int(o.arc.color)!=assignment].push_back(&o);}if(tracks[0].empty()||tracks[1].empty())continue;
      auto make=[&](double a,double b,double,double){auto out=plan;std::set<std::size_t> erased;
        for(int side:{0,1}){auto index=side?j:i;auto c=cs[index];double end=c.at("endMs"),stop=std::max(end,hi+phase+b);
          for(std::size_t k=0;k<cs.size();++k)if(k!=index&&cs[k].at("finger")==c.at("finger")&&cs[k].at("startMs").get<double>()>=end&&cs[k].at("startMs").get<double>()<stop){if(cs[k].at("pressSource").is_null())erased.insert(k);else stop=std::min(stop,cs[k].at("startMs").get<double>()-phase-8);}
          if(stop<end)return json(nullptr);if(stop>end){knot(c["path"],stop,at(c,end));c["endMs"]=stop;}c=moving(c,tracks[side],lo+a,std::min(hi+b,stop-4),0);out["contacts"][index]=c;
        }
        for(auto k=erased.rbegin();k!=erased.rend();++k)out["contacts"].erase(out["contacts"].begin()+*k);return out;};
      if(auto fixed=admit(make,"ExclusiveRoutePairProjection",event.at("sources")[0]))return fixed;
    }
  }
  return {};
}

std::optional<json> pocket_repair(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report"),&cs=plan.at("contacts");
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");int proposals=0;
  auto base=[](const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";};
  auto admit=[&](auto make,const char *method,const std::string &source)->std::optional<json>{
    repair_checkpoint();if(++proposals>900)return {};auto c=make(0.,0.,0.,0.);auto r=check(s,c);auto nominal=hit_ids(r);
    if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false))return {};
    json w={{"method",method},{"source",source},{"phaseVariants",json::array()}};bool ok=true;
    for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){
      repair_checkpoint();auto v=make(a,b,0.,0.);auto q=check(s,v);bool pass=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);ok&=pass;
      w["phaseVariants"].push_back({{"arriveShiftMs",a},{"leaveShiftMs",b},{"passed",pass}});
    }
    w["status"]=ok?"replay-admissible":"rejected";audit.push_back(w);if(ok){c["report"]=r;return c;}return {};
  };
  // Local spatial offsets cover a discrete-carry opening and an incidental
  // shared-control visit without discarding either physical input or path tail.
  json pockets=json::array();
  for(const auto &e:old.at("timelineAudit").at("ambiguities"))if(e.contains("contact"))
    pockets.push_back({{"contact",e.at("contact")},{"timeMs",e.at("timeMs")},{"kind","exclusive-carry-local-offset"}});
  for(const auto &e:old.at("timelineAudit").at("ambiguities"))if(e.at("kind")=="simultaneous-touch-priority")for(const auto &id:e.at("contacts"))
    pockets.push_back({{"contact",id},{"timeMs",e.at("timeMs")},{"kind","exclusive-carry-local-offset"}});
  for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"&&e.at("sources").size()==2)
    pockets.push_back({{"contact",e.at("sources")[1]},{"timeMs",e.at("startMs")},{"kind","shared-control-local-offset"}});
  for(const auto &event:pockets){
    proposals=0;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(c.at("id")!=event.at("contact")||!base(c))continue;
      double t=event.at("timeMs"),start=c.at("startMs"),end=c.at("endMs");
      double safe=start;
      for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="proximity-release"&&d.at("timeMs").get<double>()<t)
        safe=std::max(safe,d.at("timeMs").get<double>()+phase+eps);
      for(bool safe_guard:{false,true})for(double arrival:{-2*phase,-phase,0.,phase,2*phase})for(double width:{2*phase,4*phase,8*phase})for(double amount:{.08,.16,.24})for(Point direction:std::array<Point,4>{{{1,0},{-1,0},{0,1},{0,-1}}}){
        auto make=[&](double a,double b,double,double){auto out=plan;json path=json::array();
          double lo=std::min(end,std::max(safe_guard?safe:start,t-width+arrival+a)),hi=std::min(end,t+width+b);
          if(lo>=hi)return out;
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<lo)path.push_back(k);
          knot(path,lo,at(c,lo));
          for(double q=lo+2;q<hi;q+=2){auto p=at(c,q);double weight=std::min({1.,(q-lo)/phase,(hi-q)/phase});
            if(lo==start)weight=std::min(1.,(hi-q)/phase);
            if(hi==end)weight=std::min(1.,(q-lo)/phase);
            p[0]+=direction[0]*amount*weight;p[1]+=direction[1]*amount*weight;knot(path,q,p);}
          if(lo==start){auto p=at(c,start);p[0]+=direction[0]*amount;p[1]+=direction[1]*amount;path[0]["point"]=p;}
          auto p=at(c,hi);if(hi==end){p[0]+=direction[0]*amount;p[1]+=direction[1]*amount;}knot(path,hi,p);
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);
          out["contacts"][i]["path"]=path;return out;};
        auto method=event.at("kind").get<std::string>();auto fixed=admit(make,method.c_str(),c.at("id"));if(fixed)return fixed;
      }
    }
  }
  proposals=0;
  return {};
}

// Resolve the actual reacquisition event, including events inside long chains.
std::optional<json> delayed_exclusive(const judgment::Source &s,const json &plan,json &audit){
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const auto &old=plan.at("report");double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  double radius=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  int proposals=0;
  for(const auto &event:old.at("timelineAudit").at("ambiguities")){
    if(event.at("kind")!="simultaneous-color-priority"&&event.at("kind")!="simultaneous-touch-priority")continue;
    double time=event.at("timeMs"),up=time-2*phase;
    json ids=event.contains("contacts")?event.at("contacts"):event.contains("contact")?json::array({event.at("contact")}):json::array();
    // Remove a competing touch without requiring that it acquire a new Arc.
    // Full replay decides whether the parked contact had any required input.
    if(event.at("kind")=="simultaneous-touch-priority")for(const auto &id:ids)for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){
      const auto &c=plan.at("contacts")[ci];if(c.at("id")!=id||(c.at("finger")!="L.index"&&c.at("finger")!="R.index")||up-phase<=c.at("startMs").get<double>()+8)continue;
      for(double sep=time+40;sep<=time+240;sep+=40){repair_checkpoint();if(sep+2*phase>=c.at("endMs").get<double>())continue;
        auto make=[&](double a,double b){auto out=plan;json path=json::array();double u=up+a,d=sep+b;Point park{at(c,u)[0],-.35};
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<u-phase)path.push_back(k);
          knot(path,u-phase,at(c,u-phase));knot(path,u,park);knot(path,d,park);knot(path,d+phase,at(c,d+phase));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>d+phase)path.push_back(k);
          out["contacts"][ci]["path"]=path;return out;};
        auto candidate=make(0,0);auto r=check(s,candidate);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal))continue;
        json proof={{"method","delayed-exclusive-acquisition"},{"source",event.at("source")},{"eventMs",time},{"separationMs",sep},{"competingContact",id},{"phaseVariants",json::array()}};bool robust=true;
        for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){auto v=make(a,b);auto vr=check(s,v);bool pass=strict_progress(old,vr,nominal)&&preserves_extra_boundary(s,boundary,v,vr,false);robust&=pass;proof["phaseVariants"].push_back({{"upShiftMs",a},{"entryShiftMs",b},{"passed",pass}});}
        proof["status"]=robust?"replay-admissible":"rejected";audit.push_back(proof);if(robust){candidate["report"]=r;return candidate;}
      }
    }
    for(const auto &id:ids)for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){const auto &c=plan.at("contacts")[ci];
      if(c.at("id")!=id||(c.at("finger")!="L.index"&&c.at("finger")!="R.index"))continue;
      for(double sep=time+10;sep<=time+240;sep+=10){repair_checkpoint();
        for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.kind!="arc"||o.auxiliary||!s.present(o,sep)||s.color_released(o,sep))continue;
          auto centre=s.target(o,sep);
          for(double dx:{0.,-.12,.12})for(double dy:{0.,-.12,.12}){Point p{centre[0]+dx,centre[1]+dy};bool exclusive=true;
            for(double dt:{-phase,0.,phase})for(Point off:std::array<Point,7>{{{0,0},{radius*1.9/8.5,0},{-radius*1.9/8.5,0},{0,radius*2.5/8.5},{0,-radius*2.5/8.5},{radius*1.9/8.5,radius*2.5/8.5},{-radius*1.9/8.5,-radius*2.5/8.5}}}){
              Point q{p[0]+off[0],p[1]+off[1]};if(!s.accepts(o,q,sep+dt))exclusive=false;
              for(auto aj:s.arc_objects){const auto &a=s.objects[aj];if(a.arc.color!=o.arc.color&&s.present(a,sep+dt)&&!s.color_released(a,sep+dt)&&s.accepts(a,q,sep+dt))exclusive=false;}
            }if(!exclusive)continue;
            for(bool lift:{false,true}){if(++proposals>100)return {};
              if(up-phase<=c.at("startMs").get<double>()+8)continue;
              bool colored=false;std::set<int> held;
              for(const auto &e:old.at("timelineAudit").at("dye")){if(e.at("timeMs").get<double>()>up-phase)break;if(!e.contains("contact")||e.at("contact")!=id)continue;int color=e.at("color");
                if(e.at("kind")=="acquire")held.insert(color);if(e.at("kind")=="proximity-release"||e.at("kind")=="protected-up"||e.at("kind")=="cooldown-start")held.erase(color);}
              colored=!held.empty();if(lift&&colored)continue;
              double finish=std::max(c.at("endMs").get<double>(),sep+3*phase);std::optional<std::size_t> next;
              for(std::size_t j=0;j<plan.at("contacts").size();++j){const auto &n=plan.at("contacts")[j];if(j!=ci&&n.at("finger")==c.at("finger")&&n.at("startMs").get<double>()>=c.at("endMs").get<double>()&&n.at("startMs").get<double>()<finish+phase){if(!n.at("pressSource").is_null()){finish=-1;break;}next=j;}}
              if(finish<sep+2*phase)continue;
              Point park{p[0],-.35};bool outside=true;for(double t=up-phase;t<=sep;t+=4)for(auto aj:s.arc_objects){const auto &a=s.objects[aj];if(s.present(a,t)&&!s.color_released(a,t)&&s.accepts(a,park,t))outside=false;}if(!lift&&!outside)continue;
              auto make=[&](double us,double ds){auto out=plan;json path=json::array();double u=up+us,d=sep+ds;
                for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<u)path.push_back(k);
                if(lift){knot(path,u,at(c,u));auto prefix=c;prefix["path"]=path;prefix["endMs"]=u;out["contacts"][ci]=prefix;path=json::array();}
                else {knot(path,u,park);knot(path,d-phase/2,park);}
                knot(path,d,p);knot(path,sep+2*phase,at(c,sep+2*phase));
                for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>sep+2*phase)path.push_back(k);
                knot(path,finish,at(c,finish));auto tail=c;tail["path"]=path;tail["endMs"]=finish;tail["method"]="delayed-exclusive-acquisition";
                if(lift){tail["startMs"]=d;tail["id"]=id.get<std::string>()+"/delayed";tail["pressSource"]=nullptr;out["contacts"].push_back(tail);}else out["contacts"][ci]=tail;
                if(next){auto &n=out["contacts"][*next];double start=finish+2*phase+8;json clipped=json::array();knot(clipped,start,at(n,start));for(const auto &k:n.at("path"))if(k.at("timeMs").get<double>()>start)clipped.push_back(k);n["path"]=clipped;n["startMs"]=start;}
                return out;};
              auto candidate=make(0,0);auto r=check(s,candidate);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal))continue;
              json proof={{"method","delayed-exclusive-acquisition"},{"source",o.id},{"eventMs",time},{"separationMs",sep},{"lift",lift},{"phaseVariants",json::array()}};bool robust=true;
              for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){auto v=make(a,b);auto vr=check(s,v);bool pass=strict_progress(old,vr,nominal)&&preserves_extra_boundary(s,boundary,v,vr,false);robust&=pass;proof["phaseVariants"].push_back({{"upShiftMs",a},{"entryShiftMs",b},{"passed",pass}});}
              proof["status"]=robust?"replay-admissible":"rejected";audit.push_back(proof);if(robust){candidate["report"]=r;return candidate;}
            }
          }
        }
      }
    }
  }return {};
}
// Bounded interior detour on a currently occupied index. Existing inputs and
// endpoints stay fixed; only the arrival and departure of the detour move.
std::optional<json> occupied_continuous(const judgment::Source &s,const json &plan,json &audit){
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const auto &old=plan.at("report");auto hits=hit_ids(old);
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  int proposals=0;
  for(const auto &tick:s.ticks){repair_checkpoint();
    const auto &o=s.objects[tick.object];if(hits.count(tick.id)||(o.kind!="hold"&&o.kind!="arc"))continue;
    for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){const auto &c=plan.at("contacts")[ci];
      if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
      for(auto w:s.windows(tick)){
        double lo=std::max(w[0]+2*phase,c.at("startMs").get<double>()+5*phase+8),hi=std::min(w[1]-2*phase,c.at("endMs").get<double>()-5*phase);
        if(lo>hi)continue;
        for(double time:{lo,(lo+hi)/2,hi}){
          if(++proposals>18)return {};
          auto make=[&](double arrive,double leave){auto out=plan;json path=json::array();double begin=time-4*phase,end=time+4*phase;
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
            knot(path,begin,at(c,begin));
            double a=time-2*phase+arrive,b=time+2*phase+leave;
            for(double t=a;t<b;t+=4)knot(path,t,s.target(o,t));
            knot(path,b,s.target(o,b));knot(path,end,at(c,end));
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>end)path.push_back(k);
            out["contacts"][ci]["path"]=std::move(path);return out;};
          auto candidate=make(0,0);auto report=check(s,candidate);auto nominal=hit_ids(report);
          if(!nominal.count(tick.id)||!strict_progress(old,report,nominal)||!preserves_extra_boundary(s,boundary,candidate,report,false))continue;
          json witness={{"method","occupied-index-continuous-detour"},{"source",o.id},{"judgment",tick.id},{"phaseVariants",json::array()}};bool robust=true;
          for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){auto v=make(a,b);auto r=check(s,v);
            bool pass=strict_progress(old,r,nominal)&&preserves_extra_boundary(s,boundary,v,r,false);robust=robust&&pass;
            witness["phaseVariants"].push_back({{"arriveShiftMs",a},{"leaveShiftMs",b},{"passed",pass}});}
          witness["status"]=robust?"replay-admissible":"rejected";audit.push_back(witness);
          if(robust){candidate["report"]=report;return candidate;}
        }
      }
    }
  }
  return {};
}
std::optional<json> continuity_repair(const judgment::Source &s,const json &plan,json &audit){
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const auto &old=plan.at("report");double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  int proposals=0;
  auto admit=[&](auto make,const char *method,const std::string &source)->std::optional<json>{
    if(++proposals>24)return {};
    auto candidate=make(0.,0.);auto report=check(s,candidate);auto nominal=hit_ids(report);
    if(!strict_progress(old,report,nominal)||!preserves_extra_boundary(s,boundary,candidate,report,false))return {};
    json witness={{"method",method},{"source",source},{"phaseVariants",json::array()}};bool robust=true;
    for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){
      auto variant=make(a,b);auto r=check(s,variant);bool passed=strict_progress(old,r,nominal)&&preserves_extra_boundary(s,boundary,variant,r,false);robust=robust&&passed;
      witness["phaseVariants"].push_back({{"firstShiftMs",a},{"secondShiftMs",b},{"passed",passed}});
    }
    witness["status"]=robust?"replay-admissible":"rejected";audit.push_back(witness);
    if(robust){candidate["report"]=report;return candidate;}return {};
  };
  const auto &cs=plan.at("contacts");
  // A premature down may consume a later discrete object without scoring it.
  // Move that actual down into its Source window; never relabel consumption.
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="J007"&&issue.at("sources").size()==2){repair_checkpoint();
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==issue.at("sources")[0];});
    if(oi==s.objects.end()||(oi->kind!="tap"&&oi->kind!="sky"))continue;
    for(std::size_t i=0;i<cs.size();++i)if(cs[i].at("id")==issue.at("sources")[1]){const auto &c=cs[i];
      if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
      auto make=[&](double down,double departure){auto out=plan;double start=oi->time+down,ret=start+2*phase+departure;
        json path=json::array();knot(path,start,oi->point);knot(path,ret,at(c,ret));
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);
        out["contacts"][i]["startMs"]=start;out["contacts"][i]["path"]=path;out["contacts"][i]["pressSource"]=oi->id;return out;};
      if(oi->time+4*phase>=c.at("endMs").get<double>())continue;
      auto result=admit(make,"misplaced-discrete-down",oi->id);if(result)return result;
      // Preserve the early controller's down and arc prefix, but keep that
      // opening point outside the later discrete target. The scheduled down
      // at Source time can then consume the object normally.
      if(c.at("startMs").get<double>()<oi->time-2*phase)for(Point offset:std::array<Point,4>{{{0,-.35},{0,.35},{-.3,0},{.3,0}}}){
        auto avoid=[&](double opening,double returning){auto out=plan;json path=json::array();double start=c.at("startMs"),ret=start+2*phase+returning;
          auto point=at(c,start);point[0]+=offset[0];point[1]+=offset[1];knot(path,start,point);knot(path,start+phase/4+opening/8,point);knot(path,ret,at(c,ret));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>ret)path.push_back(k);
          out["contacts"][i]["path"]=path;
          for(auto &other:out["contacts"])if((other.at("finger")=="L.index"||other.at("finger")=="R.index")&&std::abs(other.at("startMs").get<double>()-oi->time)<eps)
            other["pressSource"]=oi->id;
          return out;};
        if(c.at("startMs").get<double>()+6*phase>=c.at("endMs").get<double>())continue;
        auto fixed=admit(avoid,"avoid-premature-discrete-consumption",oi->id);if(fixed)return fixed;
      }

    }
  }
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="T003"&&issue.at("sources").size()==2){repair_checkpoint();
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==issue.at("sources").at(0);});if(oi==s.objects.end())continue;
    for(std::size_t i=0;i<cs.size();++i)if(cs[i].at("id")==issue.at("sources").at(1)){
      const auto &c=cs[i];double t=issue.at("startMs"),end=std::max(c.at("endMs").get<double>()+2*phase,t+2*phase+8);
      auto next=cs.end();for(auto it=cs.begin();it!=cs.end();++it)if(it->at("finger")==c.at("finger")&&it->at("startMs").get<double>()>=c.at("endMs").get<double>()&&it->at("startMs").get<double>()<end+phase)
        if(next==cs.end()||it->at("startMs")<next->at("startMs"))next=it;
      if(next==cs.end())continue;std::size_t j=std::size_t(next-cs.begin());
      if((c.at("finger")=="L.index"||c.at("finger")=="R.index")&&next->at("pressSource").is_null()&&next->at("startMs").get<double>()-c.at("endMs").get<double>()<=phase){
        double ext=std::max(c.at("endMs").get<double>()+2*phase,t+phase+8),first=next->at("endMs");
        for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==next->at("id"))first=std::min(first,h.at("timeMs").get<double>());
        for(double start:{ext+8,ext+2*phase,std::min(first-2*phase,ext+4*phase)}){
          if(start<=ext+2*phase||start>=next->at("endMs").get<double>()-2*phase)continue;
          auto retime=[&](double up,double down){auto out=plan;auto &left=out["contacts"][i];auto &right=out["contacts"][j];
            json path=c.at("path");for(double q=c.at("endMs").get<double>()+4;q<ext+up;q+=4)knot(path,q,s.target(*oi,q));
            knot(path,ext+up,s.target(*oi,ext+up));left["path"]=path;left["endMs"]=ext+up;left["method"]="pair-boundary-retime";
            path=json::array();knot(path,start+down,at(*next,start+down));
            for(const auto &k:next->at("path"))if(k.at("timeMs").get<double>()>start+down)path.push_back(k);
            right["path"]=path;right["startMs"]=start+down;return out;};
          auto result=admit(retime,"pair-boundary-retime",oi->id);if(result)return result;
        }
        auto stitch=[&](double a,double b){
          auto out=plan;auto merged=c;json path=json::array();
          double begin=std::max(c.at("startMs").get<double>()+8,t-2*phase+a),finish=std::min(next->at("endMs").get<double>(),t+2*phase+b);
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          knot(path,begin,at(c,begin));
          for(double time=begin+5;time<finish;time+=5)knot(path,time,s.target(*oi,time));
          knot(path,finish,s.target(*oi,finish));
          for(const auto &k:next->at("path"))if(k.at("timeMs").get<double>()>finish)path.push_back(k);
          merged["path"]=path;merged["endMs"]=next->at("endMs");merged["method"]="adjacent-same-finger-margin-repair";
          for(const auto &id:next->at("sources"))if(std::find(merged["sources"].begin(),merged["sources"].end(),id)==merged["sources"].end())merged["sources"].push_back(id);
          out["contacts"][i]=merged;out["contacts"].erase(out["contacts"].begin()+j);return out;
        };
        auto result=admit(stitch,"adjacent-same-finger-margin-repair",oi->id);if(result)return result;
      }
      for(bool suffix:{false,true}){
        auto make=[&](double enter,double leave){
          auto out=plan;auto &changed=out["contacts"][i];double begin=std::max(c.at("startMs").get<double>()+8,t-2*phase+enter),until=end+leave;json path=json::array();
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          for(double time=begin;time<until;time+=5){auto p=at(c,time),q=s.target(*oi,time);double r=std::clamp((time-begin)/phase,0.,1.);knot(path,time,{p[0]+r*(q[0]-p[0]),p[1]+r*(q[1]-p[1])});}
          knot(path,until,s.target(*oi,until));changed["path"]=path;changed["endMs"]=until;
          for(std::size_t k=0;k<cs.size();++k)if((cs[k].at("finger")=="L.index"||cs[k].at("finger")=="R.index")&&(k==j||(suffix&&cs[k].at("startMs").get<double>()>=next->at("startMs").get<double>())))
            out["contacts"][k]["finger"]=cs[k].at("finger")=="L.index"?"R.index":"L.index";
          return out;
        };
        auto result=admit(make,"next-down-redistribution",oi->id);if(result)return result;
        // The opposite index can straddle the redistributed down. Retain its
        // original physical down/prefix, split only its interior, and return
        // its suffix on the index freed by the extended tracking contact.
        if(!suffix)for(std::size_t k=0;k<cs.size();++k){const auto &cross=cs[k];
          if(k==i||k==j||cross.at("finger")==c.at("finger")||(cross.at("finger")!="L.index"&&cross.at("finger")!="R.index"))continue;
          double up=next->at("startMs").get<double>()-2*phase-8,down=end+2*phase+8;
          if(up<=cross.at("startMs").get<double>()+2*phase+8||down+2*phase>=cross.at("endMs").get<double>())continue;
          auto split=[&](double release,double resume){auto out=make(0,0);auto prefix=cross,tail=cross;json a=json::array(),b=json::array();
            double u=up+release,d=down+resume;
            for(const auto &q:cross.at("path"))if(q.at("timeMs").get<double>()<u)a.push_back(q);knot(a,u,at(cross,u));
            knot(b,d,at(cross,d));for(const auto &q:cross.at("path"))if(q.at("timeMs").get<double>()>d)b.push_back(q);
            prefix["endMs"]=u;prefix["path"]=a;tail["id"]=cross.at("id").get<std::string>()+"-split-swap";
            tail["startMs"]=d;tail["path"]=b;tail["finger"]=c.at("finger");tail["pressSource"]=nullptr;
            out["contacts"][k]=prefix;out["contacts"].push_back(tail);return out;};
          auto fixed=admit(split,"crossed-boundary-split-swap",oi->id);if(fixed)return fixed;
        }

      }
    }
  }
  // A held color may be routed by the wrong controller after a shared
  // episode. Offer the real owner a bounded target-following excursion.
  for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006"&&proposals<24){repair_checkpoint();
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==issue.at("sources").at(0);});if(oi==s.objects.end()||oi->kind!="arc")continue;
    double first=issue.at("startMs"),last=issue.at("endMs");
    for(double time:{first+2*phase,(first+last)/2}){
      json owner=nullptr;for(const auto &d:old.at("timelineAudit").at("dye")){
        if(d.at("timeMs").get<double>()>time)break;if(d.at("color")!=oi->arc.color)continue;
        if(d.at("kind")=="acquire")owner=d.at("contact");
        if(d.at("kind")=="cooldown-start"||d.at("kind")=="protected-up"||d.at("kind")=="proximity-release")owner=nullptr;
      }
      for(std::size_t i=0;i<cs.size();++i)if(cs[i].at("id")==owner){const auto &c=cs[i];
        bool near_boundary=time-4*phase<=c.at("startMs").get<double>()+8||time+4*phase>=c.at("endMs").get<double>();

        auto make=[&](double arrive,double leave){
          auto out=plan;json path=json::array();double begin=time-4*phase,end=time+4*phase;
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          knot(path,begin,at(c,begin));
          for(double t=time-2*phase+arrive;t<=time+2*phase+leave;t+=5)knot(path,t,s.target(*oi,t));
          knot(path,end,at(c,end));for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>end)path.push_back(k);
          out["contacts"][i]["path"]=path;return out;
        };
        auto result=admit(make,"dye-owner-following",oi->id);if(result)return result;
      }
    }
  }
  // Remove an unnecessary up only when the following episode has no required
  // physical down. Full replay, not the short-gap heuristic, proves legality.
  for(const auto &e:old.at("timelineAudit").at("dye"))if(e.at("kind")=="cooldown-start"){repair_checkpoint();
    auto a=std::find_if(cs.begin(),cs.end(),[&](const json &c){return c.at("id")==e.at("contact");});if(a==cs.end())continue;
    for(auto b=cs.begin();b!=cs.end();++b){
      double up=a->at("endMs"),down=b->at("startMs");
      if(b->at("finger")!=a->at("finger")||!b->at("pressSource").is_null()||down<up||down-up>1000||b->at("endMs").get<double>()<=down+phase)continue;
      auto make=[&](double x,double y){
        auto out=plan;json merged=*a,path=json::array();double begin=std::max(a->at("startMs").get<double>()+8,up-phase+x),end=std::min(b->at("endMs").get<double>(),down+phase+y);
        for(const auto &k:a->at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
        knot(path,begin,at(*a,begin));knot(path,end,at(*b,end));
        for(const auto &k:b->at("path"))if(k.at("timeMs").get<double>()>end)path.push_back(k);
        merged["path"]=path;merged["endMs"]=b->at("endMs");for(const auto &id:b->at("sources"))if(std::find(merged["sources"].begin(),merged["sources"].end(),id)==merged["sources"].end())merged["sources"].push_back(id);
        out["contacts"][std::size_t(a-cs.begin())]=merged;out["contacts"].erase(out["contacts"].begin()+std::size_t(b-cs.begin()));return out;
      };
      auto result=admit(make,"continuous-dye-bridge",a->at("id"));if(result)return result;
      if(proposals>=24)return {};
    }
  }
  return {};
}
// Endpoint and gap proposals change physical presence, never dye state. Replay
// independently proves every input, tick, margin and frozen extra obligation.
std::optional<json> presence_repair(const judgment::Source &s,const json &plan,json &audit){
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const auto &old=plan.at("report"),&cs=plan.at("contacts");
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");int checks=0;
  auto crop=[&](const json &c,double a,double b){auto out=c;json path=json::array();knot(path,a,at(c,a));
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);
    knot(path,b,at(c,b));out["startMs"]=a;out["endMs"]=b;out["path"]=path;return out;};
  auto admit=[&](auto make,const char *method,const std::string &source)->std::optional<json>{
    if(++checks>120)return {};auto c=make(0.,0.);auto r=check(s,c);auto nominal=hit_ids(r);
    if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false))return {};
    json w={{"method",method},{"source",source},{"phaseVariants",json::array()}};bool ok=true;
    for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){auto v=make(a,b);auto q=check(s,v);
      bool pass=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);ok=ok&&pass;
      w["phaseVariants"].push_back({{"firstShiftMs",a},{"secondShiftMs",b},{"passed",pass}});}
    w["status"]=ok?"replay-admissible":"rejected";audit.push_back(w);if(ok){c["report"]=r;return c;}return {};
  };
  json events=json::array();
  for(const auto &e:old.at("timelineAudit").at("ambiguities")){repair_checkpoint();
    if(e.contains("contact"))events.push_back({{"contact",e.at("contact")},{"timeMs",e.at("timeMs")},{"method","ambiguity-release-split"}});
    if(e.contains("contacts"))for(const auto &id:e.at("contacts"))events.push_back({{"contact",id},{"timeMs",e.at("timeMs")},{"method","ambiguity-release-split"}});
  }
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&!e.at("sources").empty()){repair_checkpoint();
    auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &x){return x.id==e.at("sources")[0];});if(o==s.objects.end()||o->kind!="arc")continue;
    json owner=nullptr;double time=e.at("startMs");
    for(const auto &d:old.at("timelineAudit").at("dye")){if(d.at("timeMs").get<double>()>time)break;if(d.at("color")!=o->arc.color)continue;
      if(d.at("kind")=="acquire")owner=d.at("contact");
      if(d.at("kind")=="cooldown-start"||d.at("kind")=="protected-up"||d.at("kind")=="proximity-release")owner=nullptr;}
    if(!owner.is_null())events.push_back({{"contact",owner},{"timeMs",time},{"method","stale-owner-release-split"}});
  }
  for(const auto &e:events)for(std::size_t i=0;i<cs.size();++i)if(cs[i].at("id")==e.at("contact")){repair_checkpoint();
    const auto &c=cs[i];if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
    double t=e.at("timeMs"),start=c.at("startMs"),end=c.at("endMs");
    for(double width:{2*phase+8,4*phase+8,200.,1000.})for(int mode:{0,1,2}){
      double up=t-width,down=t+width;
      if(mode==0&&(up<=start+phase+8||up+phase>=end))continue;
      if(mode==1&&(!c.at("pressSource").is_null()||down-phase<=start||down+phase+8>=end))continue;
      if(mode==2&&(up<=start+phase+8||down+phase+8>=end))continue;
      auto make=[&](double a,double b){auto out=plan;
        if(mode==0)out["contacts"][i]=crop(c,start,up+a);
        if(mode==1)out["contacts"][i]=crop(c,down+b,end);
        if(mode==2){out["contacts"][i]=crop(c,start,up+a);auto tail=crop(c,down+b,end);tail["id"]=c.at("id").get<std::string>()+"-presence-tail";tail["pressSource"]=nullptr;out["contacts"].push_back(tail);}
        return out;};
      auto fixed=admit(make,e.at("method").get<std::string>().c_str(),c.at("id"));if(fixed)return fixed;if(checks>=120)return {};
    }
  }
  for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"&&e.at("sources").size()==2){repair_checkpoint();
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &x){return x.id==e.at("sources")[0];});if(oi==s.objects.end())continue;
    for(std::size_t i=0;i<cs.size();++i)if(cs[i].at("id")==e.at("sources")[1]){
      const auto &c=cs[i];if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
      double start=c.at("startMs"),end=c.at("endMs"),t=e.at("startMs");
      if(c.at("pressSource").is_null()&&t-phase<start){
        double begin=std::min(start-2*phase,t-2*phase);
        for(const auto &other:cs)if(other.at("id")!=c.at("id")&&other.at("finger")==c.at("finger")&&other.at("endMs").get<double>()<=start)begin=std::max(begin,other.at("endMs").get<double>()+phase+8);
        if(begin+phase<start){auto make=[&](double a,double b){auto out=plan;auto changed=c;json path=json::array();double lo=begin+a,hi=std::min(end,t+2*phase+b);
          for(double time=lo;time<hi;time+=5)knot(path,time,s.target(*oi,time));knot(path,hi,s.target(*oi,hi));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);
          changed["startMs"]=lo;changed["path"]=path;out["contacts"][i]=changed;return out;};
          auto fixed=admit(make,"shared-margin-start-extension",oi->id);if(fixed)return fixed;}
      }
      if(c.at("pressSource").is_null()){
        double begin=std::max(0.,start-3*phase),finish=end+3*phase;
        for(const auto &other:cs)if(other.at("id")!=c.at("id")&&other.at("finger")==c.at("finger")){
          if(other.at("endMs").get<double>()<=start)begin=std::max(begin,other.at("endMs").get<double>()+phase+8);
          if(other.at("startMs").get<double>()>=end)finish=std::min(finish,other.at("startMs").get<double>()-phase-8);
        }
        if(begin+phase<start&&finish-phase>end){auto make=[&](double a,double b){auto out=plan;auto changed=c;double lo=begin+a,hi=finish+b;json path=json::array();
          for(double time=lo;time<hi;time+=4)knot(path,time,s.target(*oi,time));knot(path,hi,s.target(*oi,hi));
          changed["startMs"]=lo;changed["endMs"]=hi;changed["path"]=path;out["contacts"][i]=changed;return out;};
          auto fixed=admit(make,"shared-margin-both-extension",oi->id);if(fixed)return fixed;
        }
      }
      for(const char *finger:{"L.index","R.index"}){
        double begin=t-3*phase-8,finish=std::max(t+3*phase+8,oi->end+2*phase);
        if(begin<=start+phase+8)continue;
        auto make=[&](double a,double b){auto out=plan;double lo=begin+a,hi=finish+b;
          out["contacts"][i]=crop(c,start,lo-2*phase-8);auto tail=crop(c,lo,hi);tail["id"]=c.at("id").get<std::string>()+"-dedicated";tail["pressSource"]=nullptr;tail["finger"]=finger;tail["sources"]=json::array({oi->id});json path=json::array();
          for(double time=lo;time<hi;time+=5)knot(path,time,s.target(*oi,time));knot(path,hi,s.target(*oi,hi));tail["path"]=path;out["contacts"].push_back(tail);return out;};
        auto fixed=admit(make,"shared-margin-dedicated-split",oi->id);if(fixed)return fixed;
      }
    }
  }
  return {};
}
// Remove accidental multi-color acquisition by an already-down, uncolored
// index. This changes only a bounded interior path, never input times or laws.
std::optional<json> exclusive_acquisition(const judgment::Source &s,const json &plan,json &audit,int &proposals){
  const auto settings=judgment::definition("execution").at("search").at("replayRepair").value("exclusiveAcquisition",json::object());
  if(!settings.value("enabled",false))return {};
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const auto &old=plan.at("report");auto old_hits=hit_ids(old),old_risks=fragile(old),old_hard=structural(old);
  auto issue_keys=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("issues"))out.insert(e.at("rule").get<std::string>()+e.at("sources").dump());return out;};
  auto ambiguity_keys=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("ambiguities"))out.insert(json{{"kind",e.at("kind")},{"timeMs",e.at("timeMs")},{"sources",e.value("sources",json::array())}}.dump());return out;};
  auto old_issues=issue_keys(old),old_ambiguities=ambiguity_keys(old);
  auto phase=judgment::definition("techniques").at("margin").at("phaseMs").get<double>();
  double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const auto call_started=std::chrono::steady_clock::now();
  int call_proposals=0;
  auto expired=[&]{return std::chrono::duration<double>(std::chrono::steady_clock::now()-call_started).count()>1.5;};
  constexpr double rx=1.9/8.5,ry=2.5/8.5;
  for(double half_width:{4*phase,2*phase,phase})for(int detour:{0,1,2,3,4,5})for(const auto &raw:old.at("timelineAudit").at("ambiguities")){
   if(expired()||call_proposals>=6)return {};
   json events=json::array();
   if(raw.at("kind")=="simultaneous-color-priority"&&raw.contains("contact"))events.push_back(raw);
   if(raw.at("kind")=="simultaneous-touch-priority")for(const auto &cid:raw.at("contacts")){
     json ids=json::array();
     for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==cid&&h.at("source")!=raw.at("source")&&std::abs(h.at("timeMs").get<double>()-raw.at("timeMs").get<double>())<400)
       if(std::find(ids.begin(),ids.end(),h.at("source"))==ids.end())ids.push_back(h.at("source"));
     if(!ids.empty())events.push_back({{"contact",cid},{"sources",ids},{"timeMs",raw.at("timeMs")}});
   }
   for(const auto &event:events){
    auto ci=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==event.at("contact");});
    if(ci==plan.at("contacts").end())continue;
    const auto &c=*ci;double time=event.at("timeMs");auto index=std::size_t(ci-plan.at("contacts").begin());
    bool near_boundary=time-half_width<=c.at("startMs").get<double>()+8||time+half_width>=c.at("endMs").get<double>();

    bool colored=false;
    for(const auto &e:old.at("timelineAudit").at("dye")){repair_checkpoint();
      if(e.at("timeMs").get<double>()>=time-eps)break;
      if(e.value("contact",json(nullptr))!=c.at("id"))continue;
      if(e.at("kind")=="acquire")colored=true;
      else if(e.at("kind")=="proximity-release"||e.at("kind")=="cooldown-start"||e.at("kind")=="protected-up")colored=false;
    }
    if(colored)continue;
    for(const auto &id:event.at("sources")){
      auto target=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});if(target==s.objects.end()||target->kind!="arc")continue;
      auto centre=s.target(*target,time),original=at(c,time);std::optional<Point> chosen;double least=1e30;
      int steps=std::clamp(settings.value("gridSteps",3),1,4);std::vector<double> grid{0};
      for(int i=1;i<=steps;++i){grid.push_back(-(1-2*fraction)*i/steps);grid.push_back((1-2*fraction)*i/steps);}
      for(double x:grid)for(double y:grid){
        Point point{centre[0]+rx*x,std::clamp(centre[1]+ry*y,1./8.5,5.5/8.5)};bool valid=true;
        for(double dt:{-phase,0.,phase})for(Point delta:std::array<Point,5>{{{0,0},{rx*fraction,0},{-rx*fraction,0},{0,ry*fraction},{0,-ry*fraction}}}){
          Point p{point[0]+delta[0],point[1]+delta[1]};double t=time+dt;
          if(s.present(*target,t)&&!s.accepts(*target,p,t))valid=false;
          for(auto oi:s.arc_objects){const auto &other=s.objects[oi];
            if((other.arc.color!=target->arc.color||(raw.at("kind")=="simultaneous-touch-priority"&&other.id==raw.at("source")))&&s.present(other,t)&&!s.color_released(other,t)&&s.accepts(other,p,t))valid=false;
          }
        }
        double distance=compat::hypot(point[0]-original[0],point[1]-original[1]);
        if(valid&&distance<least){chosen=point;least=distance;}
      }
      if(!chosen)continue;
      if(proposals>=settings.value("maximumNominalProposals",4))return {};++proposals;
      auto make=[&](double arrive_shift,double leave_shift){
        auto candidate=plan;json path=json::array();double begin=time-half_width,end=time+half_width;
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
        knot(path,begin,at(c,begin));
        Point via=*chosen;
        if(detour==1||detour==2)via[0]+= (detour==1?1:-1)*2*rx;
        if(detour==3||detour==4)via[1]+= (detour==3?1:-1)*2*ry;
        if(detour>0&&detour<5)knot(path,time-.75*half_width+arrive_shift/2,via);
        knot(path,time-.5*half_width+arrive_shift,*chosen);
        knot(path,time+.5*half_width+leave_shift,*chosen);
        if(detour>0&&detour<5)knot(path,time+.75*half_width+leave_shift/2,via);
        if(detour==5){
          path=json::array();double start=c.at("startMs"),finish=c.at("endMs");
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<std::max(start,time-phase+arrive_shift))path.push_back(k);
          for(double t=std::max(start,time-phase+arrive_shift);t<finish;t+=5)knot(path,t,s.target(*target,t));
          knot(path,finish,s.target(*target,finish));
        }else{
          knot(path,end,at(c,end));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>end)path.push_back(k);
        }
        if(near_boundary){
          // Clip the detour to physical presence; a no-required-down boundary
          // may enter directly through the exclusive box. Clocks are still
          // shifted independently and every variant is replayed below.
          json clipped=json::array();double start=c.at("startMs"),finish=c.at("endMs");
          knot(clipped,start,start>=time-.5*half_width+arrive_shift?*chosen:at(c,start));
          for(const auto &k:path)if(k.at("timeMs").get<double>()>start&&k.at("timeMs").get<double>()<finish)clipped.push_back(k);
          knot(clipped,finish,finish<=time+.5*half_width+leave_shift?*chosen:at(c,finish));path=clipped;
        }
        candidate["contacts"][index]["path"]=std::move(path);candidate["contacts"][index]["method"]="exclusive-acquisition";return candidate;
      };
      if(expired()||++call_proposals>6)return {};
      auto candidate=make(0,0);candidate["report"]=check(s,candidate);auto nominal_hits=hit_ids(candidate.at("report"));
      auto valid=[&](const json &r){auto hits=hit_ids(r),risks=fragile(r),hard=structural(r),issues=issue_keys(r),ambiguities=ambiguity_keys(r);
        return std::includes(old_issues.begin(),old_issues.end(),issues.begin(),issues.end())&&std::includes(old_ambiguities.begin(),old_ambiguities.end(),ambiguities.begin(),ambiguities.end())&& std::includes(hits.begin(),hits.end(),old_hits.begin(),old_hits.end())&&std::includes(hits.begin(),hits.end(),nominal_hits.begin(),nominal_hits.end())&&
          std::includes(old_risks.begin(),old_risks.end(),risks.begin(),risks.end())&&std::includes(old_hard.begin(),old_hard.end(),hard.begin(),hard.end())&&
          r.at("issues").size()<=old.at("issues").size()&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&
          r.at("timelineAudit").at("ambiguities").size()<old.at("timelineAudit").at("ambiguities").size();
      };
      if(!strict_progress(old,candidate.at("report"),nominal_hits))continue;
      json witness={{"eventMs",time},{"source",id},{"contact",c.at("id")},{"point",*chosen},{"detour",detour},{"halfWidthMs",half_width},{"phaseVariants",json::array()}};bool robust=valid(candidate.at("report"));
      if(robust)for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){
        if(!robust||expired()){robust=false;break;}
        auto variant=make(a,b);auto r=check(s,variant);bool passed=valid(r)&&preserves_extra_boundary(s,boundary,variant,r,false);
        witness["phaseVariants"].push_back({{"arriveShiftMs",a},{"leaveShiftMs",b},{"preservesLedgerAndMargins",passed},{"ambiguities",r.at("timelineAudit").at("ambiguities").size()}});
        if(!passed)robust=false;
      }
      witness["status"]=robust?"replay-admissible":"rejected";audit.push_back(std::move(witness));if(robust&&preserves_extra_boundary(s,boundary,candidate,candidate.at("report"),false))return candidate;
    }
  }
  }
  return {};
}
void replay(const judgment::Source &s,json &plan){
  auto report=check(s,plan);std::set<std::string> downs;for(const auto &o:s.objects)if(o.kind=="tap"||o.kind=="sky")downs.insert(o.id);
  std::map<std::string,std::string> actual;for(const auto &h:report.at("judgmentHits"))if(downs.count(h.at("source")))actual[h.at("contact")]=h.at("source");
  bool changed=false;
  for(auto &c:plan["contacts"]){if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;auto found=actual.find(c.at("id"));json id=found==actual.end()?json(nullptr):json(found->second);
    if(c.at("pressSource")!=id)changed=true;c["pressSource"]=id;json ids=json::array();
    for(const auto &source:c.at("sources"))if(!downs.count(source))ids.push_back(source);
    if(!id.is_null())ids.push_back(id);c["sources"]=std::move(ids);
    c["judgmentHits"]=json::array();
    for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id"))
      c["judgmentHits"].push_back({{"judgment",h.at("judgment")},{"timeMs",h.at("timeMs")}});
  }
  plan["report"]=changed?check(s,plan):std::move(report);
}
}
json repair_dye_tracks(const judgment::Source &s,const json &input,bool allow_expensive_reentry){
  json best=input;
  try{best=BuildCertifiedContinuousPortfolio(s,input,finger_necessity(s));}catch(const RepairDeadlineReached &){best=input;}
  auto boundary=[&]{
    struct BoundaryReplay {
      std::chrono::steady_clock::time_point previous=repair_deadline;
      BoundaryReplay(){repair_deadline=std::chrono::steady_clock::time_point::max();}
      ~BoundaryReplay(){repair_deadline=previous;}
    } replay;
    return freeze_extra_boundary(s,best);
  }();json lns_audit=json::array();json history=json::array(),audit=json::array(),spread_audit=json::array(),protected_audit=json::array(),tail_audit=json::array(),ordered_audit=json::array(),refresh_audit=json::array(),idle_audit=json::array(),following_audit=json::array(),exclusive_audit=json::array(),continuity_audit=json::array();const auto &settings=judgment::definition("execution").at("search").at("replayRepair");
  int exclusive_proposals=0;
  int ordered_proposals=0,refresh_proposals=0,idle_proposals=0,idle_applied=0,following_proposals=0,following_applied=0;
  int protected_proposals=0,tail_proposals=0;std::optional<Necessity> tail_necessity;
  int rounds=boundary.supported?settings.at("maximumRounds").get<int>():0,budget=settings.at("maximumProposalsPerRound");double blend=settings.at("blendMs");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  auto started=std::chrono::steady_clock::now();
  bool timed_out=false;
  { const double max_seconds=settings.value("maximumSeconds",18.);
  RepairBudget deadline(max_seconds);
  const auto outer_deadline=repair_deadline;
  if(allow_expensive_reentry)try{if(auto fixed=exclusive_ambiguity_episode(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","ExclusiveAmbiguityEpisode"}});}}catch(const RepairDeadlineReached &){}
  const bool missing_input=std::any_of(best.at("report").at("issues").begin(),best.at("report").at("issues").end(),[](const json &e){return e.at("rule")=="E001";});
  const bool window_demand=max_seconds>=6.&&std::any_of(best.at("report").at("issues").begin(),best.at("report").at("issues").end(),[&](const json &e){if(e.at("rule")!="E001"||e.at("sources").empty())return false;for(const auto &o:s.objects)if(o.id==e.at("sources")[0]&&(o.kind=="arc"||o.kind=="hold"))return true;return false;});
  const double lns_reserve=allow_expensive_reentry&&missing_input?(window_demand?std::min(2.,max_seconds*.15):max_seconds>=6.?std::min(6.,max_seconds*.35):std::min(.8,max_seconds*.35)):0.;
  // Reserve from the effective parent budget too, never extend that deadline.
  const double effective=std::max(0.,std::chrono::duration<double>(outer_deadline-started).count());
  // Certified packet transactions get a first slice before generic causal
  // search; existing occupied auxiliaries must not starve behind geometry.
  if(allow_expensive_reentry&&missing_input&&effective>=6){
    auto saved_progress=packet_progress_deadline;
    repair_deadline=std::min(outer_deadline,started+std::chrono::milliseconds(2000));
    packet_progress_deadline=std::min(outer_deadline-std::chrono::milliseconds(1500),started+std::chrono::milliseconds(4500));
    try{auto strict=finger_necessity(s);
      strict.certificates.erase(std::remove_if(strict.certificates.begin(),strict.certificates.end(),[&](const json &p){
        if(p.value("basis","")!="ergonomic"||p.at("kind")!="ergonomic-concurrent-occupancy")return false;
        // Ground Holds can defer their first judgment while an onset sky
        // packet uses the two indices. Let the established Stage 1 search
        // attempt that calendar before optional occupancy completion.
        bool only_holds=true;
        for(const auto &id:p.at("continuousSources"))for(const auto &o:s.objects)
          if(o.id==id&&o.kind!="hold")only_holds=false;
        if(only_holds)return true;
        // Preserve the cheaper existing protected two-index excursion before
        // adding an optional occupancy contact. Tokens are replayed state.
        double t=p.at("startMs");std::map<int,bool> tokens;
        for(const auto &e:best.at("report").at("timelineAudit").at("dye")){
          if(e.at("timeMs").get<double>()>t)break;int color=e.at("color");
          if(e.at("kind")=="group-protection")tokens[color]=true;
          if(e.at("kind")=="protected-up")tokens[color]=false;
        }
        for(auto [color,available]:tokens)if(available)return true;
        return false;
      }),strict.certificates.end());
      auto completed=complete_necessary_packets(s,best,strict);
      if(hit_ids(completed.at("report")).size()>hit_ids(best.at("report")).size()){
        history.push_back({{"method","necessary-packet-joint-transaction"}});best=std::move(completed);boundary=freeze_extra_boundary(s,best);
      }
    }catch(const RepairDeadlineReached &){}
    packet_progress_deadline=saved_progress;
  }
  repair_deadline=started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(std::max(0.,effective-std::min(lns_reserve+ (allow_expensive_reentry&&missing_input&&!window_demand?2.5:0.),effective))));
  // Tiny ambiguous calendars can spend seconds proving their exact legacy
  // acquisition. Slice large replay workloads; retain that established search
  // for small inputs, using source size rather than any chart identity.
  if(allow_expensive_reentry&&s.objects.size()>128&&(!best.at("report").at("issues").empty()||!best.at("report").at("timelineAudit").at("ambiguities").empty()))
    repair_deadline=std::min(repair_deadline,started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(std::min(effective*.40,4.5))));
  try { for(int round=0;round<rounds;++round){
    repair_checkpoint();
    if(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>settings.value("maximumSeconds",30.))break;
    // Budgets bound each progressing round, so independent later events remain reachable.
    exclusive_proposals=0;ordered_proposals=0;tail_proposals=0;refresh_proposals=0;protected_proposals=0;
    idle_proposals=0;following_proposals=0;idle_applied=0;following_applied=0;
    const auto previous=best.at("report");auto old_hits=hit_ids(previous),old_fragile=fragile(previous),old_structural=structural(previous);
    std::size_t old_ambiguities=previous.at("timelineAudit").at("ambiguities").size();
    std::size_t old_errors=previous.at("issues").size()+old_ambiguities;
    std::optional<json> improved;std::size_t best_errors=old_errors;double best_work=0;int proposals=0;std::set<std::string> attempted;
    auto consider=[&](json candidate,const char *method,const std::string &source){
      repair_checkpoint();if(++proposals>budget)return;
      replay(s,candidate);const auto &report=candidate.at("report");
      if(!preserves_extra_boundary(s,boundary,candidate,report,false)||!preserves_inputs_and_constraints(previous,report))return;auto now=hit_ids(report),risks=fragile(report),hard=structural(report);
      json diagnostic={{"round",round},{"method",method},{"source",source},{"errorsBefore",previous.at("issues").size()},{"errorsAfter",report.at("issues").size()},
        {"hitsBefore",old_hits.size()},{"hitsAfter",now.size()},{"newMissing",json::array()},{"newFragile",json::array()},{"newStructural",json::array()}};
      for(const auto &id:old_hits)if(!now.count(id)&&diagnostic["newMissing"].size()<8)diagnostic["newMissing"].push_back(id);
      for(const auto &id:risks)if(!old_fragile.count(id)&&diagnostic["newFragile"].size()<8)diagnostic["newFragile"].push_back(id);
      for(const auto &id:hard)if(!old_structural.count(id)&&diagnostic["newStructural"].size()<8)diagnostic["newStructural"].push_back(id);
      diagnostic["peakBefore"]=previous.at("physicalContactPeak");diagnostic["peakAfter"]=report.at("physicalContactPeak");
      diagnostic["ambiguitiesBefore"]=old_ambiguities;diagnostic["ambiguitiesAfter"]=report.at("timelineAudit").at("ambiguities").size();
      diagnostic["constraintsBefore"]=old_errors;diagnostic["constraintsAfter"]=report.at("issues").size()+report.at("timelineAudit").at("ambiguities").size();
      if(audit.size()<48)audit.push_back(diagnostic);
      if(!std::includes(now.begin(),now.end(),old_hits.begin(),old_hits.end())||!std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())||!std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end()))return;
      if(report.at("physicalContactPeak").get<int>()>previous.at("physicalContactPeak").get<int>()||report.at("timelineAudit").at("ambiguities").size()>old_ambiguities)return;
      if(std::string(method).rfind("shared-margin-",0)==0){
        auto keys=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("issues"))out.insert(e.at("rule").get<std::string>()+e.at("sources").dump());return out;};
        auto before=keys(previous),after=keys(report);
        if(!std::includes(before.begin(),before.end(),after.begin(),after.end()))return;
      }
      auto errors=report.at("issues").size()+report.at("timelineAudit").at("ambiguities").size();if(errors>=old_errors&&now.size()<=old_hits.size())return;
      double work=demands(s,candidate).at("cost").at("total");
      if(!improved||errors<best_errors||(errors==best_errors&&work<best_work)){
        candidate["repairStep"]={{"method",method},{"source",source},{"errorsBefore",previous.at("issues").size()},{"errorsAfter",report.at("issues").size()},
          {"constraintsBefore",old_errors},{"constraintsAfter",errors},{"ambiguitiesBefore",old_ambiguities},{"ambiguitiesAfter",report.at("timelineAudit").at("ambiguities").size()},
          {"timingVariantsChecked",(std::string(method)=="UnifiedWindowPeriodicVisitsAndPolylineReturn"||std::string(method)=="ConstantRegionHoldOscillation"||std::string(method)=="ShortArcCalendarObligationBatch"||std::string(method)=="SharedOnsetExclusiveLowCorridor")?9:(std::string(method)=="resolve-j010-exact-dual-spread"||std::string(method)=="dye-episode-dual-exclusive"||std::string(method)=="dye-episode-suffix-swap")?81:std::string(method).rfind("resolve-j010-exact",0)==0||std::string(method).rfind("wrong-acquire-",0)==0||std::string(method).rfind("dye-episode-",0)==0?9:std::string(method)=="occupied-discrete-two-stage"||std::string(method)=="post-final-tick-late-discrete"||std::string(method)=="actual-color-owner-continuation"||std::string(method)=="hit-free-discrete-gap-split"||std::string(method)=="tight-gap-carry-pull"||std::string(method)=="ambiguity-delayed-start"||std::string(method)=="ambiguity-early-tail-release"||std::string(method)=="touch-priority-discrete-shift"||std::string(method)=="touch-priority-press-carry-delay"||std::string(method)=="t003-early-tail-release"||std::string(method)=="t003-centre-tracking"||std::string(method)=="t003-opposite-boundary-extension"||std::string(method)=="single-contact-ordered-reentry"||std::string(method)=="post-gray-owner-delay"||std::string(method)=="exclusive-carry-local-offset"||std::string(method)=="shared-control-local-offset"||std::string(method)=="cooldown-local-release"||std::string(method)=="cooldown-hold-through"||std::string(method)=="cooldown-trim-to-safe-release"||std::string(method)=="t003-stationary-to-tracking"||std::string(method)=="t003-opposite-index-offload"||std::string(method)=="adjacent-same-finger-margin-repair"?9:std::string(method)=="coupled-exclusive-reentry"||std::string(method)=="carry-split-exclusive-acquisition"?continuity_audit.back().at("phaseVariants").size():std::string(method)=="ordered-color-reentry"?81:std::string(method)=="ambiguity-release-split"||std::string(method)=="stale-owner-release-split"||std::string(method)=="shared-margin-start-extension"||std::string(method)=="shared-margin-dedicated-split"||std::string(method)=="shared-margin-both-extension"||std::string(method)=="delayed-exclusive-acquisition"?9:std::string(method)=="avoid-premature-discrete-consumption"||std::string(method)=="misplaced-discrete-down"||std::string(method)=="occupied-index-continuous-detour"||std::string(method)=="crossed-boundary-split-swap"||std::string(method)=="missing-discrete-down"||std::string(method)=="next-down-redistribution"||std::string(method)=="continuous-dye-bridge"||std::string(method)=="dye-owner-following"?9:std::string(method)=="exclusive-acquisition"?9:std::string(method)=="post-score-tail-release"?3:std::string(method)=="idle-gap-following"||std::string(method)=="idle-window-recovery"||std::string(method)=="protected-owner-refresh"||std::string(method)=="reacquisition-spread"||std::string(method)=="released-control-reentry"||std::string(method)=="protected-press-excursion"?9:1},{"hitsBefore",old_hits.size()},{"hitsAfter",now.size()}};
        for(auto it=continuity_audit.rbegin();it!=continuity_audit.rend();++it)if(it->value("method",std::string())==method&&it->value("status",std::string())=="replay-admissible"&&it->contains("phaseVariants")){candidate["repairStep"]["timingVariantsChecked"]=it->at("phaseVariants").size();break;}
        best_errors=errors;best_work=work;improved=std::move(candidate);
      }
    };
    if(!improved&&settings.value("exclusiveAcquisition",json::object()).value("enabled",true)&&std::count_if(previous.at("issues").begin(),previous.at("issues").end(),[&](const json &e){if(e.at("sources").empty())return false;auto i=objects.find(e.at("sources")[0]);return i!=objects.end()&&i->second->kind=="arc"&&i->second->end-i->second->time<=500;})>=3){auto fixed=unified_window_visits(s,best,continuity_audit,true);if(fixed){proposals=std::min(proposals,budget-1);consider(std::move(*fixed),continuity_audit.back().at("method").get<std::string>().c_str(),continuity_audit.back().at("source"));}}
    if(!improved&&settings.value("exclusiveAcquisition",json::object()).value("enabled",true)&&previous.at("timelineAudit").at("ambiguities").size()>=2){auto fixed=causal_repair(s,best,continuity_audit,true);if(fixed){proposals=std::min(proposals,budget-1);consider(std::move(*fixed),continuity_audit.back().at("method").get<std::string>().c_str(),continuity_audit.back().at("source"));}}
    if(!improved){auto fixed=causal_repair(s,best,continuity_audit);if(fixed)consider(std::move(*fixed),continuity_audit.back().at("method").get<std::string>().c_str(),continuity_audit.back().at("source"));}
    if(!improved){auto fixed=unified_window_visits(s,best,continuity_audit);if(fixed)consider(std::move(*fixed),continuity_audit.back().at("method").get<std::string>().c_str(),continuity_audit.back().at("source"));}
    const auto tail_settings=settings.value("postScoreRelease",json::object());
    if(tail_settings.value("enabled",false)){
      double phase=judgment::definition("techniques").at("margin").at("phaseMs");
      double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
      std::map<std::string,double> latest;std::map<std::string,std::string> latest_source;
      for(const auto &h:previous.at("judgmentHits")){std::string id=h.at("contact");double time=h.at("timeMs");
        if(!latest.count(id)||time>latest[id]){latest[id]=time;latest_source[id]=h.at("source");}
      }
      std::set<std::string> old_dye_failures;for(const auto &e:previous.at("issues"))if(e.at("rule")=="E006")old_dye_failures.insert(e.at("sources").dump());
      for(const auto &event:previous.at("timelineAudit").at("ambiguities")){
        if(tail_proposals>=tail_settings.value("maximumNominalProposals",2))break;
        json ids=event.contains("contacts")?event.at("contacts"):event.contains("contact")?json::array({event.at("contact")}):json::array();
        for(const auto &id:ids){
          if(tail_proposals>=tail_settings.value("maximumNominalProposals",2))break;
          auto found=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==id;});
          if(found==best.at("contacts").end()||!latest.count(id))continue;
          const auto &old=*found;std::size_t ci=std::size_t(found-best.at("contacts").begin());double end=event.at("timeMs").get<double>()-2*phase-dwell;
          json witness={{"contact",id},{"eventMs",event.at("timeMs")},{"lastActualHitMs",latest.at(id)},
            {"oldEndMs",old.at("endMs")},{"proposedEndMs",end},{"phaseVariants",json::array()}};
          if(latest.at(id)+2*phase+dwell>end||end<=old.at("startMs").get<double>()+2*phase+dwell||end>=old.at("endMs").get<double>()-phase){
            witness["status"]="not-proposed";witness["reason"]="Actual judgments or opening input leave insufficient release margin";
            if(tail_audit.size()<16)tail_audit.push_back(std::move(witness));continue;
          }
          auto key="post-score:"+old.at("id").get<std::string>()+":"+std::to_string(end);
          if(!attempted.insert(key).second)continue;++tail_proposals;
          auto make=[&](double shift){auto candidate=best;auto &c=candidate["contacts"][ci];double release=end+shift;json path=json::array();
            for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<release)path.push_back(k);
            knot(path,release,at(old,release));c["path"]=std::move(path);c["endMs"]=release;c["method"]="post-score-tail-release";return candidate;
          };
          auto candidate=make(0);auto baseline=check(s,candidate);auto baseline_hits=hit_ids(baseline);
          if(baseline.at("timelineAudit").at("ambiguities").size()>=old_ambiguities){witness["status"]="rejected";witness["reason"]="Ambiguity not reduced";tail_audit.push_back(std::move(witness));continue;}
          if(!tail_necessity)tail_necessity=finger_necessity(s);
          bool robust=true;
          for(double shift:{-phase,0.,phase}){
            auto variant=make(shift);variant["report"]=check(s,variant);const auto &report=variant.at("report");
            if(!preserves_extra_boundary(s,boundary,variant,report,false)){robust=false;break;}
            auto now=hit_ids(report),risks=fragile(report),hard=structural(report);std::set<std::string> dye_failures;
            for(const auto &e:report.at("issues"))if(e.at("rule")=="E006")dye_failures.insert(e.at("sources").dump());
            bool scoped=finger_policy(s,variant,*tail_necessity).at("fingerScopeSupported");
            bool valid=std::includes(now.begin(),now.end(),old_hits.begin(),old_hits.end())&&std::includes(now.begin(),now.end(),baseline_hits.begin(),baseline_hits.end())&&
              std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())&&std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())&&
              std::includes(old_dye_failures.begin(),old_dye_failures.end(),dye_failures.begin(),dye_failures.end())&&
              report.at("issues").size()<=previous.at("issues").size()&&report.at("timelineAudit").at("ambiguities").size()<=baseline.at("timelineAudit").at("ambiguities").size()&&
              report.at("physicalContactPeak").get<int>()<=previous.at("physicalContactPeak").get<int>()&&scoped;
            witness["phaseVariants"].push_back({{"releaseShiftMs",shift},{"hits",now.size()},{"errors",report.at("issues").size()},
              {"risks",risks.size()},{"ambiguities",report.at("timelineAudit").at("ambiguities").size()},{"fingerScopeSupported",scoped},{"preservesLedgerAndMargins",valid}});
            if(!valid){robust=false;break;}
          }
          witness["status"]=robust?"replay-admissible":"rejected";witness["reason"]=robust?"All release phases preserve complete old/new judgments and scope":"A release phase violates the ledger or margins";
          tail_audit.push_back(std::move(witness));
          if(robust)consider(std::move(candidate),"post-score-tail-release",latest_source.at(id));
        }
      }
    }

    const auto &protected_settings=settings.at("protectedPressExcursion");
    if(protected_settings.at("enabled").get<bool>())for(const auto &issue:previous.at("issues")){repair_checkpoint();
      if(protected_proposals>=protected_settings.at("maximumNominalProposals").get<int>())break;
      if(issue.at("rule")!="E001"||issue.at("sources").empty())continue;
      auto source=issue.at("sources").front().get<std::string>();auto found=objects.find(source);
      if(found==objects.end()||(found->second->kind!="tap"&&found->second->kind!="sky"))continue;
      const auto &target=*found->second;double down=target.time;
      double phase=judgment::definition("techniques").at("margin").at("phaseMs");
      double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
      double transfer=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
      for(std::size_t ci=0;ci<best.at("contacts").size();++ci){
        const auto &old=best.at("contacts").at(ci);
        if(old.at("finger")!="L.index"&&old.at("finger")!="R.index")continue;
        if(old.at("startMs").get<double>()>=down-3*phase||old.at("endMs").get<double>()<=down-phase)continue;
        std::set<int> colors;
        for(const auto &h:previous.at("judgmentHits"))if(h.at("contact")==old.at("id")){
          auto o=objects.find(h.at("source"));if(o!=objects.end()&&o->second->kind=="arc")colors.insert(int(o->second->arc.color));
        }
        if(colors.empty())continue;
        for(double lead:std::array<double,3>{2*phase+dwell,2*phase+transfer/2,2*phase+transfer}){
          if(protected_proposals>=protected_settings.at("maximumNominalProposals").get<int>())break;
          double up=down-lead;if(up<=old.at("startMs").get<double>()+dwell+phase)continue;
          std::set<int> stored;
          for(int color:colors){bool token=false;
            for(const auto &e:previous.at("timelineAudit").at("dye")){repair_checkpoint();
              double time=e.at("timeMs");if(time>up-phase)break;
              if(e.at("color")!=color)continue;
              if(e.at("kind")=="group-protection")token=true;
              if(e.at("kind")=="protected-up")token=false;
            }
            if(token)stored.insert(color);
          }
          if(stored.empty())continue;
          for(double return_delay:{phase,8.}){
          auto make=[&](double up_shift,double down_shift){
            auto candidate=best,prefix=old,suffix=old;double release=up+up_shift,entry=down+down_shift,ret=entry+dwell+return_delay;
            json first=json::array(),second=json::array();
            for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<release)first.push_back(k);
            knot(first,release,at(old,release));knot(second,entry,target.point);knot(second,entry+dwell,target.point);
            if(old.at("endMs").get<double>()>ret)knot(second,ret,at(old,ret));
            else suffix["endMs"]=entry+dwell;
            for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()>ret)second.push_back(k);
            prefix["path"]=std::move(first);prefix["endMs"]=release;prefix["method"]="protected-control-prefix";
            suffix["path"]=std::move(second);suffix["startMs"]=entry;suffix["pressSource"]=target.id;suffix["method"]="protected-press-excursion";
            suffix["sources"]=json::array();
            for(const auto &id:old.at("sources")){const auto &o=*objects.at(id);if(o.kind!="tap"&&o.kind!="sky")suffix["sources"].push_back(id);}
            suffix["sources"].push_back(target.id);
            std::string id=old.at("id").get<std::string>()+"-protected-"+target.id;
            auto exists=[&](){return std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==id;});};
            while(exists())id+="-next";suffix["id"]=id;
            candidate["contacts"][ci]=std::move(prefix);candidate["contacts"].push_back(std::move(suffix));return candidate;
          };
          auto protected_up=[&](const json &report){
            for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="protected-up"&&e.at("contact")==old.at("id")&&stored.count(e.at("color")))return true;
            return false;
          };
          ++protected_proposals;
          auto candidate=make(0,0);auto baseline=check(s,candidate);auto baseline_hits=hit_ids(baseline);
          bool added=false;for(const auto &h:baseline.at("judgmentHits"))if(h.at("source")==target.id)added=true;
          auto nominal_risks=fragile(baseline);
          json witness={{"source",target.id},{"contact",old.at("id")},{"releaseMs",up},{"downMs",down},{"phaseVariants",json::array()},
            {"nominalErrors",baseline.at("issues").size()},{"nominalRisks",nominal_risks.size()}};
          if(!added||!protected_up(baseline)||baseline_hits.size()<=old_hits.size()||
             !std::includes(old_fragile.begin(),old_fragile.end(),nominal_risks.begin(),nominal_risks.end())){
            witness["status"]="rejected";witness["reason"]="Nominal candidate lacks protected input improvement or adds risk";protected_audit.push_back(std::move(witness));continue;
          }
          bool robust=true;
          for(double us:{-phase,0.,phase}){if(!robust)break;for(double ds:{-phase,0.,phase}){
            auto variant=make(us,ds);auto report=check(s,variant);if(!preserves_extra_boundary(s,boundary,variant,report,false)){robust=false;break;}auto ids=hit_ids(report),risks=fragile(report),hard=structural(report);
            json repeated_phase=json::array();
            // The stationary new down has already passed nominal spatial and
            // temporal margins. This replay shifts its actual time by ds; a
            // second phase probe would test +/-40ms against +/-25ms Pure.
            // Keep the report intact and remove only that duplicate probe
            // from this comparison. Every actual hit is still replayed.
            if(ds!=0)for(const auto &w:report.at("warnings"))if(w.at("rule")=="T002"&&w.at("source")==target.id){
              risks.erase(w.at("judgment"));repeated_phase.push_back(w.at("judgment"));
            }
            witness["phaseVariants"].push_back({{"upShiftMs",us},{"downShiftMs",ds},{"actualErrors",report.at("issues").size()},
              {"reportedRisks",report.at("warnings").size()},{"newDownAlreadyPhaseTested",repeated_phase},{"hits",ids.size()}});
            if(!preserves_inputs_and_constraints(previous,report)||!protected_up(report)||!std::includes(ids.begin(),ids.end(),baseline_hits.begin(),baseline_hits.end())||
              !std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())||
              !std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())||
              report.at("physicalContactPeak").get<int>()>previous.at("physicalContactPeak").get<int>()||
              report.at("timelineAudit").at("ambiguities").size()>old_ambiguities){robust=false;break;}
          }}
          witness["status"]=robust?"replay-admissible":"rejected";witness["reason"]=robust?"All joint phase witnesses preserve the ledger":"A joint phase variant violates the ledger or margins";
          protected_audit.push_back(std::move(witness));
          if(robust)consider(std::move(candidate),"protected-press-excursion",source);
          }
        }
      }
    }

    int reentry_attempts=0;
    for(const auto &event:previous.at("timelineAudit").at("ambiguities")){
      if(proposals>=budget)break;
      if(event.at("kind")!="simultaneous-color-priority")continue;
      double time=event.at("timeMs"),phase=judgment::definition("techniques").at("margin").at("phaseMs");
      double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
      const auto call_started=std::chrono::steady_clock::now();
  int call_proposals=0;
  auto expired=[&]{return std::chrono::duration<double>(std::chrono::steady_clock::now()-call_started).count()>1.5;};
  constexpr double rx=1.9/8.5,ry=2.5/8.5;
      std::array<const judgment::Object*,2> targets{};std::array<std::size_t,2> indices{};std::array<Point,2> points{};bool ready=true;std::string reason="controller-not-available";
      for(int side=0;side<2&&ready;++side){
        auto found=objects.find(event.at("sources").at(side));if(found==objects.end()){ready=false;break;}targets[side]=found->second;
        std::optional<std::string> selected;double nearest=1e30;
        for(const auto &hit:previous.at("judgmentHits"))if(hit.at("source")==targets[side]->id){
          double delta=std::abs(hit.at("timeMs").get<double>()-time);if(delta<nearest){nearest=delta;selected=hit.at("contact");}
        }
        if(!selected){ready=false;break;}
        auto found_contact=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==*selected;});
        if(found_contact==best.at("contacts").end()){ready=false;break;}
        indices[side]=std::size_t(found_contact-best.at("contacts").begin());
        const auto &c=*found_contact;
        if(c.at("startMs").get<double>()+8>=time||c.at("endMs").get<double>()<=time+phase){ready=false;reason="insufficient-contact-interior";break;}
        bool gray=false;for(double q=time-3*phase;q<=time;q+=1)gray|=s.color_released(*targets[side],q);
        if(!gray){ready=false;reason="no-gray-preparation-phase";break;}
        std::array<std::vector<const judgment::Object*>,3> competing;
        for(int sample=0;sample<3;++sample){double t=time+(sample-1)*phase;
          for(const auto &other:s.objects)if(other.kind=="arc"&&other.arc.color!=targets[side]->arc.color&&s.present(other,t)&&!s.color_released(other,t))competing[sample].push_back(&other);
        }
        auto centre=s.target(*targets[side],time),original=at(c,time);double least=1e30;bool found_point=false;
        int steps=std::clamp(settings.value("spreadGridSteps",1),1,4);std::vector<double> grid{0};
        for(int step=1;step<=steps;++step){grid.push_back(-(1-2*fraction)*step/steps);grid.push_back((1-2*fraction)*step/steps);}
        for(double x:grid)for(double y:grid){double dx=rx*x,dy=ry*y;
          Point point{centre[0]+dx,std::clamp(centre[1]+dy,std::min(centre[1],1./8.5),std::max(centre[1],5.5/8.5))};bool robust=true;
          for(int sample=0;sample<3&&robust;++sample)for(Point perturb:std::array<Point,5>{{{0,0},{rx*fraction,0},{-rx*fraction,0},{0,ry*fraction},{0,-ry*fraction}}}){
            Point p{point[0]+perturb[0],point[1]+perturb[1]};double t=time+(sample-1)*phase;
            if(!s.accepts(*targets[side],p,t)){robust=false;break;}
            for(const auto *other:competing[sample])if(s.accepts(*other,p,t)){robust=false;break;}
            if(!robust)break;
          }
          double distance=compat::hypot(point[0]-original[0],point[1]-original[1]);
          if(robust&&distance<least){least=distance;points[side]=point;found_point=true;}
        }
        if(!found_point){ready=false;reason="no-margin-safe-unique-point";}
      }
      if(!ready||indices[0]==indices[1]){
        if(spread_audit.size()<16)spread_audit.push_back({{"round",round},{"eventMs",time},{"sources",event.at("sources")},{"status","not-proposed"},{"reason",ready?"same-actual-contact":reason}});
        continue;
      }
      for(double halfWidth:{2*phase,.5*phase,phase}){
      auto make=[&](double first_shift,double second_shift){
        auto candidate=best;
        for(int side=0;side<2;++side){
          const auto &old=best.at("contacts").at(indices[side]);double shift=side==0?first_shift:second_shift;
          double begin=std::max(old.at("startMs").get<double>()+8,time-halfWidth-phase+shift),arrive=std::max(begin,time-halfWidth+shift),leave=std::max(arrive,time+halfWidth/2+shift),end=std::min(old.at("endMs").get<double>(),std::max(leave,time+halfWidth+shift));
          json path=json::array();for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          knot(path,begin,at(old,begin));knot(path,arrive,points[side]);knot(path,leave,points[side]);knot(path,end,at(old,end));
          for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()>end)path.push_back(k);
          candidate["contacts"][indices[side]]["path"]=std::move(path);candidate["contacts"][indices[side]]["method"]="reacquisition-spread";
        }
        return candidate;
      };
      // Original input times and contact endpoints never move. Independently
      // perturb only the new detour; it must not buy a fragile coloring order.
      auto candidate=make(0,0);auto baseline=check(s,candidate);auto ambiguities=baseline.at("timelineAudit").at("ambiguities").size();
      if(ambiguities>=old_ambiguities){if(spread_audit.size()<16)spread_audit.push_back({{"round",round},{"eventMs",time},{"status","rejected"},{"reason","ambiguity-not-reduced"}});continue;}
      bool robust=true;
      for(double first:{-phase,0.,phase})for(double second:{-phase,0.,phase}){
        auto variant=make(first,second);auto report=check(s,variant);if(!preserves_extra_boundary(s,boundary,variant,report,false)){robust=false;break;}auto ids=hit_ids(report),risks=fragile(report),hard=structural(report);
        if(!std::includes(ids.begin(),ids.end(),old_hits.begin(),old_hits.end())||
           !std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())||
           !std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())||
           report.at("physicalContactPeak").get<int>()>previous.at("physicalContactPeak").get<int>()||
           report.at("timelineAudit").at("ambiguities").size()>ambiguities){robust=false;break;}
      }
      if(spread_audit.size()<16)spread_audit.push_back({{"round",round},{"eventMs",time},{"sources",event.at("sources")},
        {"points",points},{"timingVariantsChecked",9},{"status",robust?"replay-admissible":"rejected"},{"reason",robust?"all-variants-preserve-ledger":"timing-variant-violates-ledger"}});
      if(robust)consider(std::move(candidate),"reacquisition-spread",targets[0]->id);
      }
    }
    // Keep cheaper in-box detours ahead of the four-clock repair. Both use
    // independently replayed input ledgers; the original candidate survives.
    if(allow_expensive_reentry&&proposals<budget&&!improved){
      auto ordered=ordered_color_reentry(s,best,ordered_audit,ordered_proposals);
      if(ordered)consider(std::move(*ordered),"ordered-color-reentry",ordered_audit.back().at("firstSource"));
    }
    if(allow_expensive_reentry&&proposals<budget){
      auto refreshed=protected_owner_refresh(s,best,refresh_audit,refresh_proposals);
      if(refreshed)consider(std::move(*refreshed),"protected-owner-refresh",refresh_audit.back().at("source"));
    }
    if(allow_expensive_reentry&&proposals<budget&&idle_applied<settings.at("idleWindowRecovery").value("maximumAppliedEpisodes",1)){
      auto recovered=recover_idle_index(s,best,idle_audit,idle_proposals);
      if(recovered)consider(std::move(*recovered),"idle-window-recovery",idle_audit.back().at("source"));
    }
    for(const auto &issue:previous.at("issues")){repair_checkpoint();
      if(proposals>=budget)break;
      if(issue.at("rule")!="E006"||issue.at("sources").empty())continue;
      auto source=issue.at("sources").front().get<std::string>();auto found=objects.find(source);if(found==objects.end()||found->second->kind!="arc")continue;
      int color=int(found->second->arc.color);
      // Carrying an old down through an empty gap may preserve the wrong dye.
      // In a real source-free gap, preserve the old down/prefix and propose a
      // fresh control entry. This cannot split a contiguous color obligation.
      double phase=judgment::definition("techniques").at("margin").at("phaseMs");
      for(std::size_t di=0;di<best.at("contacts").size()&&proposals<budget&&reentry_attempts<2;++di){
        const auto &d=best.at("contacts").at(di);double entry=found->second->time;
        if(std::find(d.at("sources").begin(),d.at("sources").end(),json(source))==d.at("sources").end()||
           d.at("startMs").get<double>()>=entry-2*phase||d.at("endMs").get<double>()<=entry+phase)continue;
        double release=d.at("startMs");bool prior=false,clear=true;
        for(const auto &id:d.at("sources")){
          auto object=objects.find(id);if(object==objects.end())continue;const auto &o=*object->second;
          if(o.kind!="arc"&&o.kind!="hold")continue;
          if(o.time<entry){prior=true;release=std::max(release,o.end);if(o.end>=entry-2*phase)clear=false;}
        }
        if(!prior||!clear||release<=d.at("startMs").get<double>()+phase)continue;
        for(const auto &id:d.at("sources")){
          auto object=objects.find(id);if(object==objects.end())continue;const auto &o=*object->second;
          if((o.kind!="arc"&&o.kind!="hold")||o.time>=entry)continue;
          auto index=std::size_t(object->second-s.objects.data());
          if(!s.compute_windows(judgment::Tick{"",index,release+phase,entry-phase,0,{}}).empty())clear=false;
        }
        if(!clear)continue;
        if(!attempted.insert("reentry:"+d.at("id").get<std::string>()+":"+source).second)continue;
        ++reentry_attempts;
        auto make=[&](double up_shift,double down_shift){
          auto candidate=best;auto prefix=d,suffix=d;double up=release+up_shift,down=entry+down_shift;
          json first=json::array(),second=json::array();
          for(const auto &k:d.at("path"))if(k.at("timeMs").get<double>()<up)first.push_back(k);
          knot(first,up,at(d,up));knot(second,down,at(d,down));
          for(const auto &k:d.at("path"))if(k.at("timeMs").get<double>()>down)second.push_back(k);
          prefix["path"]=std::move(first);prefix["endMs"]=up;prefix["method"]="released-control-prefix";
          suffix["path"]=std::move(second);suffix["startMs"]=down;suffix["pressSource"]=nullptr;suffix["method"]="released-control-reentry";
          suffix["id"]=d.at("id").get<std::string>()+"-reentry-"+std::to_string(round)+"-"+source;
          prefix["sources"]=json::array();suffix["sources"]=json::array();
          for(const auto &id:d.at("sources")){
            auto object=objects.find(id);if(object==objects.end())continue;
            if(object->second->time<entry)prefix["sources"].push_back(id);else suffix["sources"].push_back(id);
          }
          candidate["contacts"][di]=std::move(prefix);candidate["contacts"].push_back(std::move(suffix));return candidate;
        };
        auto candidate=make(0,0);auto baseline=check(s,candidate);auto baseline_hits=hit_ids(baseline);
        if(baseline_hits.size()<=old_hits.size())continue;
        bool robust=true;
        for(double up:{-phase,0.,phase})for(double down:{-phase,0.,phase}){
          auto variant=make(up,down);auto report=check(s,variant);if(!preserves_extra_boundary(s,boundary,variant,report,false)){robust=false;break;}auto ids=hit_ids(report),risks=fragile(report),hard=structural(report);
          if(!std::includes(ids.begin(),ids.end(),baseline_hits.begin(),baseline_hits.end())||
             !std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())||
             !std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())||
             report.at("physicalContactPeak").get<int>()>previous.at("physicalContactPeak").get<int>()||
             report.at("timelineAudit").at("ambiguities").size()>old_ambiguities){robust=false;break;}
        }
        if(robust)consider(std::move(candidate),"released-control-reentry",source);
      }
      // Reacquisition can go wrong in the middle of existing episodes, long
      // after their opening downs. Preserve BOTH prefixes and their consumed
      // discrete inputs; an exchange is not a new touch-down.
      double probe=issue.at("startMs"),acquired=-1e30;std::optional<std::string> live_owner;
      for(const auto &event:previous.at("timelineAudit").at("dye")){
        if(event.at("timeMs").get<double>()>probe+eps)break;
        if(event.at("color")!=color)continue;
        auto kind=event.at("kind").get<std::string>();
        if(kind=="acquire"){live_owner=event.at("contact");acquired=event.at("timeMs");}
        if(kind=="proximity-release"||kind=="cooldown-start"||kind=="protected-up")live_owner.reset();
      }
      if(live_owner){
        auto owner_it=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==*live_owner;});
        if(owner_it!=best.at("contacts").end()){
          const auto &c=*owner_it;auto ci=std::size_t(owner_it-best.at("contacts").begin());
          for(std::size_t di=0;di<best.at("contacts").size()&&proposals<budget;++di){
            const auto &d=best.at("contacts").at(di);if(ci==di||c.at("finger")==d.at("finger"))continue;
            if(std::find(d.at("sources").begin(),d.at("sources").end(),json(source))==d.at("sources").end())continue;
            double cut=std::max({acquired,c.at("startMs").get<double>()+eps,d.at("startMs").get<double>()+eps});
            if(cut+blend>=std::min(c.at("endMs").get<double>(),d.at("endMs").get<double>())-eps)continue;
            if(!attempted.insert("both-prefixes:"+c.at("id").get<std::string>()+":"+d.at("id").get<std::string>()+":"+std::to_string(cut)).second)continue;
            auto candidate=best;
            auto exchange=[&](std::size_t into,const json &prefix,const json &suffix){
              json path=json::array();for(const auto &k:prefix.at("path"))if(k.at("timeMs").get<double>()<cut)path.push_back(k);
              knot(path,cut,at(prefix,cut));knot(path,cut+blend,at(suffix,cut+blend));
              double end=suffix.at("endMs");for(const auto &k:suffix.at("path"))if(k.at("timeMs").get<double>()>cut+blend&&k.at("timeMs").get<double>()<end)path.push_back(k);
              knot(path,end,at(suffix,end));auto &result=candidate["contacts"][into];
              result["path"]=std::move(path);result["endMs"]=end;result["method"]="existing-contact-suffix-exchange";
              for(const auto &id:suffix.at("sources"))if(std::find(result.at("sources").begin(),result.at("sources").end(),id)==result.at("sources").end())result["sources"].push_back(id);
            };
            exchange(ci,c,d);exchange(di,d,c);
            auto left=c.at("finger"),right=d.at("finger");
            for(std::size_t ni=0;ni<candidate.at("contacts").size();++ni)if(ni!=ci&&ni!=di&&candidate.at("contacts").at(ni).at("startMs").get<double>()>=cut-eps){
              auto &next=candidate["contacts"][ni];if(next.at("finger")==left)next["finger"]=right;else if(next.at("finger")==right)next["finger"]=left;
            }
            consider(std::move(candidate),"existing-contact-suffix-exchange",source);
          }
        }
      }
      for(std::size_t di=0;di<best.at("contacts").size()&&proposals<budget;++di){
        const auto &d=best.at("contacts").at(di);if(!d.at("pressSource").is_null())continue;
        if(std::find(d.at("sources").begin(),d.at("sources").end(),json(source))==d.at("sources").end())continue;
        double entry=d.at("startMs"),cooldown_end=-1e30;std::optional<std::string> owner,recent;
        for(const auto &event:previous.at("timelineAudit").at("dye")){
          if(event.at("timeMs").get<double>()>entry+eps)break;
          if(event.at("color")!=color)continue;auto kind=event.at("kind").get<std::string>();
          if(kind=="acquire"){owner=event.at("contact");recent.reset();}
          if(kind=="proximity-release"){owner.reset();recent.reset();}
          if(kind=="cooldown-start"){recent=event.at("contact");owner.reset();cooldown_end=event.at("timeMs").get<double>()+judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>();}
          if(kind=="protected-up"){owner.reset();recent.reset();}
          if(kind=="group-cooldown-clear")recent.reset();
        }
        if(entry>cooldown_end)recent.reset();
        auto selected=owner?owner:recent;if(!selected||*selected==d.at("id"))continue;
        auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==*selected;});
        if(ci==best.at("contacts").end())continue;std::size_t index=std::size_t(ci-best.at("contacts").begin());const auto &c=*ci;
        if(c.at("finger")==d.at("finger"))continue;
        double end=c.at("endMs"),dend=d.at("endMs");
        if(end<=entry+eps){
          if(!attempted.insert("stitch:"+c.at("id").get<std::string>()+":"+d.at("id").get<std::string>()).second)continue;
          auto stitched=best;auto &joined=stitched["contacts"][index];auto path=c.at("path");
          auto p=at(c,end),q=at(d,entry);if(entry-end<eps&&compat::hypot(p[0]-q[0],p[1]-q[1])>eps)continue;
          if(entry>end+eps)knot(path,entry,q);
          for(const auto &k:d.at("path"))if(k.at("timeMs").get<double>()>entry+eps)path.push_back(k);
          joined["path"]=path;joined["endMs"]=dend;joined["method"]="continuous-track-stitch";
          for(const auto &id:d.at("sources"))if(std::find(joined.at("sources").begin(),joined.at("sources").end(),id)==joined.at("sources").end())joined["sources"].push_back(id);
          stitched["contacts"].erase(stitched["contacts"].begin()+di);
          consider(stitched,"continuous-track-stitch",source);
          auto left=c.at("finger"),right=d.at("finger");
          for(auto &next:stitched["contacts"])if(next.at("id")!=c.at("id")&&next.at("startMs").get<double>()>=end-eps){
            if(next.at("finger")==left)next["finger"]=right;else if(next.at("finger")==right)next["finger"]=left;
          }
          consider(std::move(stitched),"track-stitch-and-future-role-exchange",source);
        }else for(double cut:{entry,std::max(c.at("startMs").get<double>()+eps,found->second->time)}){
          if(cut>=dend-blend||cut>=end-eps||cut<=c.at("startMs").get<double>())continue;
          if(!attempted.insert("suffix:"+c.at("id").get<std::string>()+":"+d.at("id").get<std::string>()+":"+std::to_string(cut)).second)continue;
          auto exchanged=best;auto &first=exchanged["contacts"][index];auto &second=exchanged["contacts"][di];json path=json::array();
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<cut)path.push_back(k);
          knot(path,cut,at(c,cut));knot(path,cut+blend,at(d,cut+blend));
          for(const auto &k:d.at("path"))if(k.at("timeMs").get<double>()>cut+blend&&k.at("timeMs").get<double>()<dend)path.push_back(k);
          knot(path,dend,at(d,dend));
          first["path"]=std::move(path);first["endMs"]=dend;first["method"]="joint-suffix-exchange";
          for(const auto &id:d.at("sources"))if(std::find(first.at("sources").begin(),first.at("sources").end(),id)==first.at("sources").end())first["sources"].push_back(id);
          json other=json::array();knot(other,cut,at(c,cut));double until=end;
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>cut&&k.at("timeMs").get<double>()<until)other.push_back(k);
          knot(other,until,at(c,until));second["startMs"]=cut;second["endMs"]=until;second["path"]=other;second["sources"]=c.at("sources");second["method"]="joint-suffix-exchange";
          auto left=c.at("finger"),right=d.at("finger");
          for(auto &next:exchanged["contacts"])if(next.at("id")!=c.at("id")&&next.at("id")!=d.at("id")&&next.at("startMs").get<double>()>=cut-eps){
            if(next.at("finger")==left)next["finger"]=right;else if(next.at("finger")==right)next["finger"]=left;
          }
          consider(std::move(exchanged),"joint-suffix-exchange",source);
        }
      }
    }
    if(!improved&&allow_expensive_reentry&&proposals<budget){
      auto exclusive=exclusive_acquisition(s,best,exclusive_audit,exclusive_proposals);
      if(exclusive)consider(std::move(*exclusive),"exclusive-acquisition",exclusive_audit.back().at("source"));
    }
    if(!improved&&allow_expensive_reentry&&settings.at("exclusiveAcquisition").value("enabled",true)){auto fixed=delayed_exclusive(s,best,exclusive_audit);if(fixed)consider(std::move(*fixed),"delayed-exclusive-acquisition",exclusive_audit.back().at("source"));}
    // Extend only a round that the existing repair families would leave
    // unchanged. The new family cannot consume their proposal budget first.
    if(!improved&&allow_expensive_reentry&&proposals<budget&&following_applied<settings.at("idleGapFollowing").value("maximumAppliedEpisodes",1)){
      auto recovered=recover_idle_following(s,best,following_audit,following_proposals);
      if(recovered)consider(std::move(*recovered),"idle-gap-following",following_audit.back().at("source"));
    }
    if(!improved){
    // Follow the actual target locally instead of retaining an edge-grazing
    // shared route. Source geometry only proposes points; complete replay is
    // the authority for hits, margins, dye, capacity and structural legality.
    int margin_checks=0;
    for(const auto &issue:previous.at("issues")){repair_checkpoint();
      if(issue.at("rule")!="T003"||issue.at("sources").size()!=2||margin_checks>=48||improved)continue;
      auto oi=objects.find(issue.at("sources").at(0));if(oi==objects.end())continue;
      const auto &target=*oi->second;
      auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==issue.at("sources").at(1);});
      if(ci==best.at("contacts").end()||(ci->at("finger")!="L.index"&&ci->at("finger")!="R.index"))continue;
      const auto &c=*ci;double t=issue.at("startMs");
      double phase=judgment::definition("techniques").at("margin").at("phaseMs");
      // A short terminal episode can also lack temporal margin. Extend
      // only into the actual free calendar of the same index; full replay
      // rejects any extra dye acquisition or changed input consumption.
      double old_end=c.at("endMs"),extended=old_end+2*phase;
      for(const auto &other:best.at("contacts"))if(other.at("id")!=c.at("id")&&other.at("finger")==c.at("finger")&&other.at("startMs").get<double>()>=old_end-eps)
        extended=std::min(extended,other.at("startMs").get<double>()-8);
      if(extended>old_end+eps&&t+phase>old_end){
        auto candidate=best;auto index=std::size_t(ci-best.at("contacts").begin());auto &changed=candidate["contacts"][index];
        changed["endMs"]=extended;
        for(double time=old_end+5;time<extended;time+=5)knot(changed["path"],time,s.target(target,time));
        knot(changed["path"],extended,s.target(target,extended));
        auto report=check(s,candidate);auto hits=hit_ids(report),risks=fragile(report),hard=structural(report);
        if(report.at("issues").size()<previous.at("issues").size()&&std::includes(hits.begin(),hits.end(),old_hits.begin(),old_hits.end())&&
           std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())&&std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())&&
           report.at("timelineAudit").at("ambiguities")==previous.at("timelineAudit").at("ambiguities")&&report.at("physicalContactPeak").get<int>()<=previous.at("physicalContactPeak").get<int>())
          consider(std::move(candidate),"shared-margin-extension",target.id);
      }
      for(double width:{2.,4.,8.})for(double direction:{-1.,0.,1.})for(double weight:{1.,.5}){
        if(improved||margin_checks>=48||proposals>=budget)break;
        double lo=std::max(t-(direction==1?0:width+1)*phase,c.at("startMs").get<double>()+8),hi=std::min(t+(direction==-1?0:width+1)*phase,c.at("endMs").get<double>());
        if(lo>=hi)continue;
        auto candidate=best;json path=json::array();std::set<double> times{lo,hi};
        for(double time=lo;time<hi;time+=5)times.insert(time);
        for(const auto &k:c.at("path")){double time=k.at("timeMs");if(time<lo)path.push_back(k);else if(time<=hi)times.insert(time);}
        for(double time:times){auto point=at(c,time),centre=s.target(target,time);
          double blend=weight*std::clamp(std::min(time-lo,hi-time)/phase,0.,1.);
          point={point[0]+blend*(centre[0]-point[0]),point[1]+blend*(centre[1]-point[1])};knot(path,time,point);
        }
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>hi)path.push_back(k);
        candidate["contacts"][std::size_t(ci-best.at("contacts").begin())]["path"]=std::move(path);
        ++margin_checks;
        // Failed geometric proposals do not consume other repair families' budget.
        auto report=check(s,candidate);auto hits=hit_ids(report),risks=fragile(report),hard=structural(report);
        auto keys=[](const json &r,const char *field){std::set<std::string> out;for(const auto &e:r.at(field))out.insert(e.at("rule").get<std::string>()+e.at("sources").dump());return out;};
        auto old_issues=keys(previous,"issues"),new_issues=keys(report,"issues");
        auto ambkeys=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("ambiguities"))out.insert(e.dump());return out;};
        auto old_amb=ambkeys(previous),new_amb=ambkeys(report);
        if(report.at("issues").size()<previous.at("issues").size()&&std::includes(hits.begin(),hits.end(),old_hits.begin(),old_hits.end())&&
           std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())&&std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())&&
           std::includes(old_issues.begin(),old_issues.end(),new_issues.begin(),new_issues.end())&&std::includes(old_amb.begin(),old_amb.end(),new_amb.begin(),new_amb.end())&&
           report.at("physicalContactPeak").get<int>()<=previous.at("physicalContactPeak").get<int>())consider(std::move(candidate),"shared-margin-tracking",target.id);
      }
    }
    }
    if(!improved){auto fixed=presence_repair(s,best,continuity_audit);if(fixed){proposals=std::min(proposals,budget-1);consider(std::move(*fixed),continuity_audit.back().at("method").get<std::string>().c_str(),continuity_audit.back().at("source"));}}
    if(!improved){auto fixed=continuity_repair(s,best,continuity_audit);if(fixed){proposals=std::min(proposals,budget-1);consider(std::move(*fixed),continuity_audit.back().at("method").get<std::string>().c_str(),continuity_audit.back().at("source"));}}
    if(!improved){auto fixed=pocket_repair(s,best,continuity_audit);if(fixed){proposals=std::min(proposals,budget-1);consider(std::move(*fixed),continuity_audit.back().at("method").get<std::string>().c_str(),continuity_audit.back().at("source"));}}
    if(!improved&&allow_expensive_reentry){auto fixed=occupied_continuous(s,best,continuity_audit);if(fixed){proposals=std::min(proposals,budget-1);consider(std::move(*fixed),"occupied-index-continuous-detour",continuity_audit.back().at("source"));}}
    if(!improved&&allow_expensive_reentry){
      // Each operator proves its nine clocks against the current complete ledger.
      // A prior round is fixed here; its historical proposal is not a clock proof.
      auto recovered=best;json batches=json::array();
      for(int batch=0;batch<4;++batch){
        auto seed=recovered;seed.erase("discreteInputRecovery");
        auto step=recover_discrete_inputs(s,seed,true);
        if(step.at("contacts")==recovered.at("contacts"))break;
        batches.push_back(step.at("discreteInputRecovery"));recovered=std::move(step);
      }
      if(recovered.at("contacts")!=best.at("contacts")){recovered["discreteRecoveryBatch"]=batches;proposals=std::min(proposals,budget-1);consider(std::move(recovered),"missing-discrete-down","ledger");}
    }
    if(!improved)break;
    best=std::move(*improved);if(best.at("repairStep").at("method")=="idle-window-recovery")++idle_applied;
    if(best.at("repairStep").at("method")=="idle-gap-following")++following_applied;
    history.push_back(best.at("repairStep"));best.erase("repairStep");
    if(best.at("report").at("status")=="valid"&&best.at("report").at("timelineAudit").at("ambiguities").empty())break;
  }
  } catch(const RepairDeadlineReached &) { best["singleContactSoftDeadlineReached"]=true; }
  // Restore the parent deadline after the legacy soft cap. Each stage-two
  // family receives a bounded slice so an unsuccessful family cannot starve peers.
  repair_deadline=outer_deadline;
  best["stageBudgetAudit"]={{"legacySeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},
    {"stageTwoSeconds",std::max(0.,std::chrono::duration<double>(outer_deadline-std::chrono::steady_clock::now()).count())}};
  std::size_t playable_count=0;for(const auto &o:s.objects)if(!o.auxiliary)++playable_count;
  const auto established_deadline=(allow_expensive_reentry&&playable_count>128&&effective>=12.)
      ?std::min(outer_deadline,started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(std::min(8.5,effective*.38))))
      :outer_deadline;
  auto is_clean_plan=[](const json &p){return p.at("report").at("status")=="valid"&&p.at("report").at("timelineAudit").at("ambiguities").empty();};
  // Issue-driven fast-path for pure J010 or pure T003 charts: run the unified
  // closure immediately before spending seconds on unrelated E006/LNS passes.
  if(allow_expensive_reentry&&playable_count>128&&!is_clean_plan(best)){
    const auto &issues=best.at("report").at("issues");
    const bool pure_j010=issues.empty()&&!best.at("report").at("timelineAudit").at("ambiguities").empty();
    const bool pure_t003=!issues.empty()&&std::all_of(issues.begin(),issues.end(),[](const json &e){return e.at("rule")=="T003";});
    if(pure_j010||pure_t003){
      const auto fast_deadline=std::min(outer_deadline,std::chrono::steady_clock::now()+std::chrono::seconds(pure_j010?14:8));
      try{stage2_transactions_pass(s,best,history,continuity_audit,fast_deadline);}catch(const RepairDeadlineReached &){}
      repair_deadline=outer_deadline;
    }
  }
  if(allow_expensive_reentry&&!is_clean_plan(best)){
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(1500));
    try{if(auto fixed=AsymmetricRouteHandoffAndSuffixPermutation(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","AsymmetricRouteHandoffAndSuffixPermutation"}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(700));
    try{for(int n=0;n<3;++n){auto fixed=BifurcatedRouteCalendarClosure(s,best,continuity_audit);if(!fixed)break;best=std::move(*fixed);history.push_back({{"method","BifurcatedRouteCalendarClosure"}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(700));
    try{if(auto fixed=CorrectOwnerReleaseAndDownMigration(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","CorrectOwnerReleaseAndDownMigration"}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(1800));
    try{if(auto fixed=FusedAcquisitionAndIntervalExchange(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","FusedAcquisitionAndIntervalExchange"}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(300));
    try{for(int n=0;n<3;++n){auto fixed=FusedColorCalendarClosure(s,best,continuity_audit);if(!fixed)break;best=std::move(*fixed);history.push_back({{"method","FusedColorCalendarClosure"}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(1800));
    try{for(int n=0;n<3;++n){auto fixed=TailTrajectoryDownTransfer(s,best,continuity_audit);if(!fixed)break;best=std::move(*fixed);history.push_back({{"method","TailTrajectoryDownTransfer"}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(1500));
    try{if(auto fixed=paired_chain_closure(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","PairedChainClosure"}});}}catch(const RepairDeadlineReached &){}
    try{if(auto fixed=ancestor_packet_closure(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","AncestorPacketClosure"}});}}catch(const RepairDeadlineReached &){}
    try{if(auto fixed=overlapping_owner_continuation(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","OverlappingOwnerContinuation"}});}}catch(const RepairDeadlineReached &){}
    try{if(auto fixed=dye_handoff_closure(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","DyeHandoffClosure"}});}}catch(const RepairDeadlineReached &){}
    try{if(auto fixed=TerminalDownCalendarTransaction(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","TerminalDownCalendarTransaction"}});}}catch(const RepairDeadlineReached &){}
    try{for(int n=0;n<4;++n){auto fixed=BifurcatedSkyHeadEntry(s,best,continuity_audit);if(!fixed)break;best=std::move(*fixed);history.push_back({{"method","BifurcatedSkyHeadEntry"}});}}catch(const RepairDeadlineReached &){}
    try{if(auto fixed=CertifiedOwnerContinuation(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","CertifiedOwnerContinuation"}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(2500));
    try{if(auto fixed=AdaptiveExclusiveWindowTransaction(s,best,continuity_audit)){best=std::move(*fixed);history.push_back({{"method","AdaptiveExclusiveWindowTransaction"}});}}catch(const RepairDeadlineReached &){}
    // Preserve the established padded-window choice before introducing new
    // transactions. Bound this first look so unresolved real calendars retain
    // their guaranteed stage-two share.
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(750));
    try{if(auto fixed=replan_unresolved_windows(s,best,lns_audit,.75)){auto before=best.at("report");best=std::move(*fixed);history.push_back({{"method","local-window-replan"},{"errorsBefore",before.at("issues").size()},{"errorsAfter",best.at("report").at("issues").size()},{"timingVariantsChecked",1}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(1800));
    try{if(auto fixed=owner_closed_continuous_visit(s,best,continuity_audit)){auto before=best.at("report");best=std::move(*fixed);history.push_back({{"method","OwnerClosedContinuousVisit"},{"errorsBefore",before.at("issues").size()},{"errorsAfter",best.at("report").at("issues").size()},{"timingVariantsChecked",9}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=established_deadline;
    try{if(auto fixed=group_end_reacquisition_tail(s,best,continuity_audit)){auto before=best.at("report");best=std::move(*fixed);history.push_back({{"method","GroupEndReacquisitionTail"},{"errorsBefore",before.at("issues").size()},{"errorsAfter",best.at("report").at("issues").size()},{"timingVariantsChecked",9}});}}catch(const RepairDeadlineReached &){}
    repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(2500));
  // Established unit-tested repair families retain first choice. Atomic
  // calendar search follows the bounded padded-window first look.
  try{if(auto fixed=owner_closed_calendar(s,best,continuity_audit)){
    const auto before=best.at("report");best=std::move(*fixed);auto proof=continuity_audit.back();
    history.push_back({{"method",proof.at("method")},{"timingVariantsChecked",proof.at("phaseVariants").size()},{"errorsBefore",before.at("issues").size()},{"errorsAfter",best.at("report").at("issues").size()}});
  }}catch(const RepairDeadlineReached &){}
  }
  repair_deadline=established_deadline;
  repair_deadline=std::min(established_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(1200));
  try{if(allow_expensive_reentry&&!is_clean_plan(best))if(auto fixed=exclusive_route_pair_projection(s,best,continuity_audit)){auto before=best.at("report");best=std::move(*fixed);history.push_back({{"method","ExclusiveRoutePairProjection"},{"errorsBefore",before.at("issues").size()},{"errorsAfter",best.at("report").at("issues").size()},{"timingVariantsChecked",9}});}}catch(const RepairDeadlineReached &){}
  repair_deadline=established_deadline;
  const auto packet_started=std::chrono::steady_clock::now();
  repair_deadline=std::min(established_deadline,packet_started+std::chrono::milliseconds(2500));
  const auto saved_packet_deadline=packet_progress_deadline;
  packet_progress_deadline=std::min(established_deadline-std::chrono::milliseconds(1500),packet_started+std::chrono::seconds(7));
  if(allow_expensive_reentry&&std::chrono::duration<double>(established_deadline-std::chrono::steady_clock::now()).count()>.5&&
     std::any_of(best.at("report").at("issues").begin(),best.at("report").at("issues").end(),[](const json &e){return e.at("rule")=="E001";})){
    try {auto completed=complete_necessary_packets(s,best,finger_necessity(s));
      if(completed.at("report").at("judgmentHits").size()>best.at("report").at("judgmentHits").size()){
        history.push_back({{"method","necessary-packet-completion"},{"hitsBefore",best.at("report").at("judgmentHits").size()},{"hitsAfter",completed.at("report").at("judgmentHits").size()}});best=std::move(completed);
      }
      else if(completed.contains("packetCompletion"))best["packetCompletion"]=completed.at("packetCompletion");
    }catch(const RepairDeadlineReached &){}
  }
  packet_progress_deadline=saved_packet_deadline;
  repair_deadline=established_deadline;
  if(allow_expensive_reentry&&!is_clean_plan(best))for(int round=0;round<3;++round){
    double remaining=std::chrono::duration<double>(established_deadline-std::chrono::steady_clock::now()).count();
    if(remaining<=.25){lns_audit.push_back({{"skipReason","budget-exhausted"},{"round",round}});break;}
    try {
      const auto before_report=best.at("report");
      auto local=replan_unresolved_windows(s,best,lns_audit,remaining);
      if(!local)break;
      auto constraints=[](const json &p){return p.at("report").at("issues").size()+p.at("report").at("timelineAudit").at("ambiguities").size();};
      if(constraints(*local)>=constraints(best))break;
      const auto &after_report=local->at("report");
      history.push_back({{"method","local-window-replan"},{"source","window"},
        {"errorsBefore",before_report.at("issues").size()},{"errorsAfter",after_report.at("issues").size()},
        {"constraintsBefore",constraints(best)},{"constraintsAfter",constraints(*local)},
        {"ambiguitiesBefore",before_report.at("timelineAudit").at("ambiguities").size()},
        {"ambiguitiesAfter",after_report.at("timelineAudit").at("ambiguities").size()},
        {"timingVariantsChecked",1},
        {"hitsBefore",hit_ids(before_report).size()},{"hitsAfter",hit_ids(after_report).size()}});
      best=std::move(*local);
      if(is_clean_plan(best))break;
    }catch(const RepairDeadlineReached &){lns_audit.push_back({{"skipReason","budget-exhausted"},{"round",round}});break;}
  }
  repair_deadline=outer_deadline;
  if(allow_expensive_reentry&&!is_clean_plan(best)){
    try{stage2_transactions_pass(s,best,history,continuity_audit,outer_deadline);}catch(const RepairDeadlineReached &){}
  }
  repair_deadline=outer_deadline;
  if(allow_expensive_reentry&&std::chrono::duration<double>(outer_deadline-std::chrono::steady_clock::now()).count()>.1){
    try {auto completed=complete_necessary_packets(s,best,finger_necessity(s));
      if(completed.at("report").at("judgmentHits").size()>best.at("report").at("judgmentHits").size()){
        history.push_back({{"method","necessary-packet-follow-up"}});best=std::move(completed);
      }
    }catch(const RepairDeadlineReached &){}
  }
  timed_out=std::chrono::steady_clock::now()>=outer_deadline;
  }
  best["localWindowReplanAudit"]=lns_audit;
  // Budget only proposal construction. Final replay/reporting remains total.
  struct FinalizeReplay {
    std::chrono::steady_clock::time_point previous=repair_deadline;
    FinalizeReplay(){repair_deadline=std::chrono::steady_clock::time_point::max();}
    ~FinalizeReplay(){repair_deadline=previous;}
  } finalize;
  best["repairBudgetExhausted"]=timed_out;
  if(boundary.hasExtras)best["fingerPolicy"]=finger_policy(s,best,boundary.necessity);
  best["continuityRepairAudit"]=continuity_audit;best["replayRepairs"]=history;best["replayRepairAudit"]=audit;best["reacquisitionSpreadAudit"]=spread_audit;best["protectedExcursionAudit"]=protected_audit;best["postScoreReleaseAudit"]=tail_audit;best["orderedReentryAudit"]=ordered_audit;best["protectedRefreshAudit"]=refresh_audit;best["idleWindowRecoveryAudit"]=idle_audit;best["idleGapFollowingAudit"]=following_audit;best["exclusiveAcquisitionAudit"]=exclusive_audit;best["measurements"]=demands(s,best);// Ergonomic adoption separately enforces its certificate-bounded peak,
  // complete input ledger, phase probes and strictly lower physical cost.
  auto ergonomic=apply_ergonomic_candidates(s,best,finger_necessity(s));
  return ergonomic;
}
json preserve_unsupported_six_packet_inputs(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=json::array();int proposals=0,added=0;bool exhausted=false;
  const auto settings=judgment::definition("execution").at("search").value("unsupportedPacketRetention",json::object());
  int maximum_packets=std::clamp(settings.value("maximumPackets",16),0,16),maximum_checks=std::clamp(settings.value("maximumReplayChecks",48),0,48);
  const int supported=judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");
  if(supported!=5||!s.issues.empty())return best;
  bool has_core=false;for(const auto &proof:necessity.certificates)
    if(proof.at("minimumDistinctFingers")==6&&proof.at("downSources").size()==6&&proof.at("controls").empty())has_core=true;
  if(!has_core)return best;
  std::map<std::string,const judgment::Object*> objects;std::set<std::string> required;
  for(const auto &o:s.objects){repair_checkpoint();objects[o.id]=&o;if((o.kind=="tap"||o.kind=="sky")&&!o.auxiliary)required.insert(o.id);}
  auto consumed=[](const json &report){std::set<std::string> ids;for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))ids.insert(p.at("source"));return ids;};
  auto rows=[](const json &records,bool capacity=false){std::multiset<std::string> out;for(const auto &e:records){repair_checkpoint();
    if(capacity&&e.at("rule")=="E004"&&e.at("reason")=="Physical contact profile capacity is exceeded after reduction")continue;
    out.insert(e.dump());}return out;};
  best["report"]=check(s,best);int packets=0;
  for(const auto &proof:necessity.certificates){
    if(proof.at("minimumDistinctFingers")!=6||proof.at("downSources").size()!=6||!proof.at("controls").empty())continue;
    auto actual=consumed(best.at("report"));std::vector<std::string> missing;
    for(const auto &id:proof.at("downSources"))if(!actual.count(id))missing.push_back(id);
    if(missing.size()!=1)continue;
    if(packets++>=maximum_packets||proposals>=maximum_checks){exhausted=true;break;}
    const auto &o=*objects.at(missing.front());double end=o.time+judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>();
    const auto &old=best.at("report");auto old_hits=rows(old.at("judgmentHits")),old_physical=rows(old.at("timelineAudit").at("physicalInputConsumptions"));
    auto old_issues=rows(old.at("issues"),true),old_warnings=rows(old.at("warnings")),old_ambiguities=rows(old.at("timelineAudit").at("ambiguities"));
    json entry={{"certificate",proof.at("id")},{"missingSource",o.id},{"status","unresolved"},{"proposals",0}};
    for(const auto &finger:generation_fingers()){
      if(proposals>=maximum_checks)break;
      bool occupied=false;std::set<std::string> ids;
      for(const auto &c:best.at("contacts")){repair_checkpoint();ids.insert(c.at("id"));
        if(c.at("finger")==finger&&c.at("startMs").get<double>()<end&&c.at("endMs").get<double>()>o.time)occupied=true;}
      if(occupied)continue;
      ++proposals;entry["proposals"]=entry.at("proposals").get<int>()+1;auto candidate=best;
      std::string id="unsupported-required-"+o.id;while(ids.count(id))id+="-next";
      candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",o.time},{"endMs",end},{"pressSource",o.id},
        {"sources",{o.id}},{"judgmentHits",json::array()},{"method","unsupported-source-required-input-preservation"},
        {"path",{{{"timeMs",o.time},{"point",o.point}},{{"timeMs",end},{"point",o.point}}}}});
      auto report=check(s,candidate);auto now=consumed(report);auto hits=rows(report.at("judgmentHits")),physical=rows(report.at("timelineAudit").at("physicalInputConsumptions"));
      auto issues=rows(report.at("issues"),true),warnings=rows(report.at("warnings")),ambiguities=rows(report.at("timelineAudit").at("ambiguities"));
      bool exact_new=false,unrelated=false;
      for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))if(p.at("contact")==id){
        exact_new=p.at("source")==o.id&&p.at("targetJudgmentHit").get<bool>();if(p.at("source")!=o.id)unrelated=true;}
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==id&&h.at("source")!=o.id)unrelated=true;
      auto includes=[](const auto &whole,const auto &part){return std::includes(whole.begin(),whole.end(),part.begin(),part.end());};
      // Missing-judgment issues may disappear. No issue other than the explicit
      // unsupported-capacity report may be introduced by this diagnostic.
      bool only_removed=includes(old_issues,issues);
      if(!exact_new||unrelated||!now.count(o.id)||!includes(physical,old_physical)||!includes(hits,old_hits)||
        !only_removed||!includes(old_warnings,warnings)||!includes(old_ambiguities,ambiguities)||
        report.at("sourceIssues")!=old.at("sourceIssues")||report.at("timelineAudit").at("dye")!=old.at("timelineAudit").at("dye"))continue;
      bool capacity_reported=false;for(const auto &e:report.at("issues"))
        if(e.at("rule")=="E004"&&e.at("reason")=="Physical contact profile capacity is exceeded after reduction")capacity_reported=true;
      if(!capacity_reported||report.at("physicalContactPeak").get<int>()!=6)continue;
      candidate["report"]=std::move(report);candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);
      if(candidate.at("fingerPolicy").at("accepted").get<bool>()||candidate.at("fingerPolicy").at("fingerScopeSupported").get<bool>())continue;
      candidate["measurements"]=demands(s,candidate);best=std::move(candidate);++added;entry["status"]="retained-unsupported";entry["finger"]=finger;break;
    }
    audit.push_back(std::move(entry));
  }
  auto actual=consumed(best.at("report"));bool complete=std::includes(actual.begin(),actual.end(),required.begin(),required.end());
  std::set<std::string> missing;std::set_difference(required.begin(),required.end(),actual.begin(),actual.end(),std::inserter(missing,missing.end()));
  bool capacity_reported=false;for(const auto &e:best.at("report").at("issues"))
    if(e.at("rule")=="E004"&&e.at("reason")=="Physical contact profile capacity is exceeded after reduction")capacity_reported=true;
  best["fingerPolicy"]=finger_policy(s,best,necessity);best["measurements"]=demands(s,best);
  best["sourceDemandRetention"]={{"method","source-certified-six-input-unsupported-retention/1"},{"status",complete?"unsupported-complete-physical-diagnostic":"unsupported-partial-physical-diagnostic"},
    {"actualDiscreteInputs",actual.size()},{"requiredDiscreteInputs",required.size()},{"allPhysicalInputsRetained",complete},
    {"supportedSimultaneousContacts",supported},{"sourceFamilyLowerBound",6},{"scopeExpanded",false},{"accepted",false},
    {"profileCapacityIssueRetained",capacity_reported},{"addedRequiredInputs",added},{"replayProposals",proposals},{"audit",audit},
    {"budgetExhausted",exhausted||(!complete&&proposals>=maximum_checks)},{"requiredDiscreteSources",required},{"missingPhysicalSources",missing},
    {"searchFailureIsNecessityProof",false},{"globalTwoIndexImpossibilityClaim",false}};
  best["jointEntryExitScheduleSolved"]=false;return best;
}
json complete_necessary_packets(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;
  json audit=json::array();const auto &settings=judgment::definition("execution").at("search").at("packetCompletion");
  if(!settings.at("enabled").get<bool>())return best;
  // Existing auxiliary contacts must already have Source-supported scope.
  if(!finger_policy(s,best,necessity).at("fingerScopeSupported").get<bool>()){
    best["packetCompletion"]={{"status","not-applied"},{"reason","Seed finger scope is unsupported"},{"audit",audit}};return best;
  }
  int maximum=judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");
  bool has_core=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[&](const json &proof){
    return !proof.at("downSources").empty()&&proof.at("minimumDistinctFingers").get<int>()<=maximum;
  });
  if(!has_core){
    auto hits=best.at("report").at("judgmentHits").size();
    best["packetCompletion"]={{"method","source-certified-fresh-packet/1"},{"status","unchanged"},{"packetsAttempted",0},
      {"packetsCompleted",0},{"proposals",0},{"budgetExhausted",false},{"hitsBefore",hits},{"hitsAfter",hits},{"audit",audit}};
    return best;
  }
  json nested=json::object();
  for(const char *key:{"diagnosticAlternative","twoIndexCandidate","certifiedSourceCandidate","packetCompletionCandidate"})if(best.contains(key)){nested[key]=std::move(best[key]);best.erase(key);}
  replay(s,best);const auto initial_hits=hit_ids(best.at("report"));
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  auto dye_failures=[](const json &r){std::set<std::string> ids;for(const auto &e:r.at("issues"))if(e.at("rule")=="E006")ids.insert(e.at("sources").dump());return ids;};
  auto ambiguities=[](const json &r){std::set<std::string> ids;for(const auto &e:r.at("timelineAudit").at("ambiguities"))ids.insert(e.dump());return ids;};
  int attempted=0,accepted=0,proposals=0;bool exhausted=false;
  json packets=json::array();
  for(const auto &proof:necessity.certificates){
    if(proof.at("kind")!="protection-budget-excursion-bound"){packets.push_back(proof);continue;}
    json current=proof;current["downSources"]=json::array();double start=-1e30;
    for(const auto &id:proof.at("downSources")){
      double t=objects.at(id)->time;
      if(t>start+judgment::definition("techniques").at("taxonomy").at("packetMs").get<double>()){
        if(!current["downSources"].empty())packets.push_back(current);current["downSources"]=json::array();start=t;
      }current["downSources"].push_back(id);
    }if(!current["downSources"].empty())packets.push_back(current);
  }
  std::stable_sort(packets.begin(),packets.end(),[](const json &a,const json &b){
    return (a.at("kind")=="ergonomic-concurrent-occupancy")>(b.at("kind")=="ergonomic-concurrent-occupancy");
  });
  try {for(const auto &proof:packets){
    if(std::chrono::duration<double>(repair_deadline-std::chrono::steady_clock::now()).count()<.1){exhausted=true;break;}
    if(solve_expired(2)){exhausted=true;break;}
    if(proof.at("downSources").empty()||proof.at("minimumDistinctFingers").get<int>()>maximum)continue;
    std::set<std::string> actual;for(const auto &h:best.at("report").at("judgmentHits"))actual.insert(h.at("source"));
    std::vector<std::string> missing;
    for(const auto &id:proof.at("downSources"))if(!actual.count(id))missing.push_back(id);
    if(missing.empty())continue;
    json entry={{"certificate",proof.at("id")},{"missingSources",missing},{"proposals",0},{"status","unresolved"}};
    if(missing.size()>proof.at("downSources").size()){
      entry["reason"]="Missing inputs exceed the source-proved extra quota";audit.push_back(std::move(entry));continue;
    }
    if(attempted>=settings.at("maximumPackets").get<int>()){
      exhausted=true;entry["reason"]="Packet proposal budget exhausted";audit.push_back(std::move(entry));continue;
    }
    ++attempted;
    auto old_hits=hit_ids(best.at("report")),old_fragile=fragile(best.at("report")),old_structural=structural(best.at("report"));
    auto old_dye=dye_failures(best.at("report")),old_ambiguities=ambiguities(best.at("report"));
    std::vector<std::vector<std::string>> assignments;
    double phase=judgment::definition("techniques").at("margin").at("phaseMs");
    double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    double time=objects.at(missing.front())->time;
    std::vector<std::string> available;std::map<std::string,std::size_t> excursions;
    std::map<std::string,std::tuple<std::size_t,double,double>> boundary_shifts;
    for(const std::string f:{"L.index","R.index"}){
      bool free=true;std::vector<std::size_t> busy;
      for(std::size_t j=0;j<best.at("contacts").size();++j){const auto &c=best.at("contacts")[j];if(c.at("finger")==f&&c.at("startMs").get<double>()<time+3*phase+2*dwell&&c.at("endMs").get<double>()>time-phase-dwell){free=false;busy.push_back(j);}}
      if(!free&&busy.size()==1){auto j=busy.front();const auto &c=best.at("contacts")[j];bool hold=false,arc=false;
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")){auto kind=objects.at(h.at("source"))->kind;hold=hold||kind=="hold";arc=arc||kind=="arc";}
        for(const auto &id:c.at("sources"))if(objects.count(id)){arc=arc||objects.at(id)->kind=="arc";}
        if(!arc&&c.at("pressSource").is_null()){
          double a=c.at("startMs"),b=c.at("endMs");
          if(b<=time+3*phase+2*dwell&&time-phase-8>a+8){free=true;boundary_shifts[f]={j,a,std::min(b,time-phase-8)};}
          else if(a>=time-phase-dwell&&time+dwell+phase+8<b-8){free=true;boundary_shifts[f]={j,std::max(a,time+dwell+phase+8),b};}
        }
        if(!free&&!arc&&c.at("startMs").get<double>()<time-2*phase-dwell&&c.at("endMs").get<double>()>time+3*phase+2*dwell){free=true;excursions[f]=j;}
      }
      if(free)available.push_back(f);
    }

    std::vector<std::string> truly_free_base,excursion_base;
    for(const auto &f:available)(excursions.count(f)?excursion_base:truly_free_base).push_back(f);
    auto extras=generation_fingers();extras.erase(extras.begin(),extras.begin()+2);
    extras.erase(std::remove_if(extras.begin(),extras.end(),[&](const std::string &f){
      for(const auto &c:best.at("contacts"))if(c.at("finger")==f&&c.at("startMs").get<double>()<time+dwell+phase&&c.at("endMs").get<double>()>time-phase)return true;
      return false;
    }),extras.end());
    // Certified extras must be tried before optional Hold excursions.
    for(int mode:{0,1}){
      auto bases=truly_free_base;
      if(mode)bases.insert(bases.end(),excursion_base.begin(),excursion_base.end());
      bases.resize(std::min(missing.size(),bases.size()));
      std::size_t needed=missing.size()-bases.size();
      if(needed>proof.at("extraBeyondTwo").get<std::size_t>()||needed>extras.size())continue;
      std::vector<std::vector<std::string>> choices{std::vector<std::string>(extras.begin(),extras.begin()+needed)};
      if(needed%2&&needed<extras.size()&&extras[needed].substr(2)==extras[needed-1].substr(2)){
        auto mirrored=choices.front();mirrored.back()=extras[needed];choices.push_back(mirrored);
      }
      for(const auto &extra:choices){auto fingers=bases;fingers.insert(fingers.end(),extra.begin(),extra.end());std::sort(fingers.begin(),fingers.end());
        do{if(std::find(assignments.begin(),assignments.end(),fingers)==assignments.end())assignments.push_back(fingers);}while(std::next_permutation(fingers.begin(),fingers.end()));}
    }
    std::optional<json> improved;std::size_t best_errors=0;double best_work=0;
    bool arc_collision=false;
    for(const auto &id:missing){const auto &o=*objects.at(id);for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];
      if(arc.kind=="arc"&&!arc.auxiliary&&s.present(arc,o.time)&&s.accepts(arc,o.point,o.time))arc_collision=true;
    }}
    struct PacketMatch {std::vector<std::string> fingers,downs;bool whole;bool swap_suffix=false;bool balanced=false;};
    std::vector<PacketMatch> matches;
    for(const auto &a:assignments)matches.push_back({a,missing,false});
    // Re-match the complete certified down packet, including occupied extras.
    // Every proposal below shares the incremental admission and clock checks.
    std::vector<std::string> packet_downs=proof.at("downSources").get<std::vector<std::string>>();
    double packet_ms=judgment::definition("techniques").at("taxonomy").at("packetMs");
    if(packet_downs.size()<=std::size_t(maximum)){
      std::size_t count=std::min(packet_downs.size(),std::size_t(2+proof.at("extraBeyondTwo").get<int>()));
      std::vector<std::string> fingers{"L.index","R.index"};
      for(const auto &c:best.at("contacts"))if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"&&
        c.at("startMs").get<double>()<time+9&&c.at("endMs").get<double>()>time&&
        !c.at("pressSource").is_null()&&std::find(packet_downs.begin(),packet_downs.end(),c.at("pressSource").get<std::string>())!=packet_downs.end()){
          auto f=c.at("finger").get<std::string>();if(std::find(fingers.begin(),fingers.end(),f)==fingers.end())fingers.push_back(f);
      }
      for(const auto &f:generation_fingers())if(fingers.size()<count&&std::find(fingers.begin(),fingers.end(),f)==fingers.end())fingers.push_back(f);
      if(count==packet_downs.size()&&fingers.size()==count){
        std::sort(fingers.begin(),fingers.end());
        do{matches.push_back({fingers,packet_downs,true});}while(std::next_permutation(fingers.begin(),fingers.end()));
      }
    }
    auto originals=matches;for(auto m:originals)if(m.whole){m.balanced=true;matches.push_back(m);m.swap_suffix=true;matches.push_back(std::move(m));}
    auto role_cost=[&](const PacketMatch &m){double n=0;
      for(std::size_t i=0;i<m.downs.size();++i){const auto &o=*objects.at(m.downs[i]);bool base=m.fingers[i]=="L.index"||m.fingers[i]=="R.index";
        for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];if(arc.kind!="arc"||arc.auxiliary)continue;
          bool overlaps=s.present(arc,o.time)&&s.accepts(arc,o.point,o.time);
          if(std::abs(arc.time-o.time)<=phase)overlaps=overlaps||s.accepts(arc,o.point,arc.time);
          if(overlaps&&!base)n+=1000;
        }
        if(base&&m.whole){auto finger=m.swap_suffix?(m.fingers[i]=="L.index"?"R.index":"L.index"):m.fingers[i];
          for(const auto &c:best.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=o.time+dwell+phase&&c.at("endMs").get<double>()>o.time+dwell+phase){
            auto q=at(c,o.time+dwell+phase);n+=std::hypot(o.point[0]-q[0],o.point[1]-q[1]);break;}
        }
      }return n;
    };
    std::stable_sort(matches.begin(),matches.end(),[&](const PacketMatch &a,const PacketMatch &b){
      if(a.whole!=b.whole)return arc_collision?a.whole:!a.whole;
      return role_cost(a)<role_cost(b);
    });
    // Search role partitions before spatial offsets; each role gets its centre
    // proposal before any role consumes the budget on placement variants.
    for(int placement=0;placement<(arc_collision?3:1);++placement)for(const auto &match:matches){
      if(match.whole&&improved)break;
      const auto &assignment=match.fingers;const auto &missing=match.downs;
      if(solve_expired(2)){exhausted=true;break;}
      if(entry.at("proposals").get<int>()>=settings.at("maximumAssignments").get<int>())break;
      entry["proposals"]=entry.at("proposals").get<int>()+1;++proposals;
      auto candidate=best;std::set<std::string> ids;for(const auto &c:candidate.at("contacts"))ids.insert(c.at("id"));
      bool constructed=true;
      for(std::size_t i=0;i<missing.size();++i){
        const auto &o=*objects.at(missing[i]);auto press_point=o.point;
        if(placement){
          int best_overlap=100000;
          for(double dx:(o.kind=="tap"?std::vector<double>{-.18,0.,.18}:std::vector<double>{-.15,0.,.15}))
            for(double dy:(o.kind=="tap"?std::vector<double>{0.}:std::vector<double>{-.08,0.,.08})){
              judgment::Point q{o.point[0]+dx,o.point[1]+dy};if(!s.accepts(o,q,o.time))continue;
              int overlap=0;for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];if(arc.kind=="arc"&&!arc.auxiliary&&s.present(arc,o.time)&&s.accepts(arc,q,o.time))++overlap;}
              if(overlap<best_overlap||(placement==2&&overlap==best_overlap)){best_overlap=overlap;press_point=q;}
            }
        }
        std::string id="necessary-press-"+o.id;while(ids.count(id))id+="-next";ids.insert(id);
        double end=o.time+judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>();
        if(match.whole&&assignment[i]!="L.index"&&assignment[i]!="R.index"){
          std::vector<std::size_t> busy;
          for(std::size_t j=0;j<candidate["contacts"].size();++j){const auto &c=candidate["contacts"][j];
            if(c.at("finger")==assignment[i]&&c.at("startMs").get<double>()<o.time+9&&c.at("endMs").get<double>()>o.time)busy.push_back(j);
          }
          if(busy.size()>1){constructed=false;break;}
          if(!busy.empty()){
            auto &c=candidate["contacts"][busy.front()];
            if(c.at("pressSource").is_null()||std::find(packet_downs.begin(),packet_downs.end(),c.at("pressSource").get<std::string>())==packet_downs.end()){constructed=false;break;}
            c["pressSource"]=o.id;c["path"]=json::array({{{"timeMs",c.at("startMs")},{"point",press_point}},{{"timeMs",c.at("endMs")},{"point",press_point}}});
            continue;
          }
        }
        if(match.whole&&(assignment[i]=="L.index"||assignment[i]=="R.index")){
          std::vector<std::size_t> busy;
          for(std::size_t j=0;j<candidate["contacts"].size();++j){const auto &c=candidate["contacts"][j];
            if(c.at("finger")==assignment[i]&&c.at("startMs").get<double>()<o.time+9&&c.at("endMs").get<double>()>o.time)busy.push_back(j);
          }
          if(busy.size()>1){constructed=false;break;}
          if(!busy.empty()){
            auto j=busy.front();auto original=candidate["contacts"][j];double start=original.at("startMs"),finish=original.at("endMs");
            bool packet_press=!original.at("pressSource").is_null()&&std::find(packet_downs.begin(),packet_downs.end(),original.at("pressSource").get<std::string>())!=packet_downs.end()&&std::abs(start-time)<=packet_ms;
            auto centres=release_centres(s,best.at("report"),original,o.time,phase);
            double cut=match.balanced&&!centres.empty()?centres.front():o.time-40;
            if(!packet_press&&(!original.at("pressSource").is_null()&&start+8>=cut)){constructed=false;break;}
            if(!packet_press&&start<cut){
              auto prefix=original;prefix["endMs"]=cut;prefix["path"]=json::array();
              for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<cut)prefix["path"].push_back(k);
              prefix["path"].push_back({{"timeMs",cut},{"point",at(original,cut)}});candidate["contacts"].push_back(prefix);
            }
            auto suffix_original=original;
            if(match.swap_suffix)for(const auto &c:best.at("contacts"))if(c.at("finger")!=(assignment[i])&&(c.at("finger")=="L.index"||c.at("finger")=="R.index")&&c.at("startMs").get<double>()<=end+phase&&c.at("endMs").get<double>()>end+phase){suffix_original=c;finish=c.at("endMs");break;}
            auto changed=original;changed["id"]=id;changed["pressSource"]=o.id;changed["startMs"]=o.time;changed["endMs"]=std::max(end,finish);
            changed["path"]=json::array({{{"timeMs",o.time},{"point",press_point}},{{"timeMs",end},{"point",press_point}}});
            double ret=std::min(finish,end+phase);
            if(ret>end)changed["path"].push_back({{"timeMs",ret},{"point",at(suffix_original,ret)}});
            for(const auto &k:suffix_original.at("path"))if(k.at("timeMs").get<double>()>ret)changed["path"].push_back(k);
            changed["method"]="necessary-whole-packet-carry";changed["sources"].push_back(o.id);
            candidate["contacts"][j]=changed;continue;
          }
        }
        if(!match.whole&&boundary_shifts.count(assignment[i])){
          auto [j,a,b]=boundary_shifts.at(assignment[i]);auto original=candidate["contacts"][j];json path=json::array({{{"timeMs",a},{"point",at(original,a)}}});
          for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);
          path.push_back({{"timeMs",b},{"point",at(original,b)}});auto &changed=candidate["contacts"][j];changed["startMs"]=a;changed["endMs"]=b;changed["path"]=path;
        }
        if(!match.whole&&excursions.count(assignment[i])){
          auto j=excursions.at(assignment[i]);auto original=candidate["contacts"][j],prefix=original,suffix=original;
          double cut=o.time-phase-8,ret=end+phase;
          prefix["endMs"]=cut;prefix["path"]=json::array();suffix["startMs"]=o.time;suffix["id"]=id;suffix["pressSource"]=o.id;suffix["path"]=json::array();
          for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<cut)prefix["path"].push_back(k);
          prefix["path"].push_back({{"timeMs",cut},{"point",at(original,cut)}});
          suffix["path"].push_back({{"timeMs",o.time},{"point",press_point}});suffix["path"].push_back({{"timeMs",end},{"point",press_point}});suffix["path"].push_back({{"timeMs",ret},{"point",at(original,ret)}});
          for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>ret)suffix["path"].push_back(k);
          candidate["contacts"][j]=prefix;candidate["contacts"].push_back(suffix);continue;
        }
        candidate["contacts"].push_back({{"id",id},{"finger",assignment[i]},{"startMs",o.time},{"endMs",end},{"pressSource",o.id},
          {"sources",{o.id}},{"method","necessary-packet-completion"},{"judgmentHits",json::array()},
          {"path",{{{"timeMs",o.time},{"point",press_point}},{{"timeMs",end},{"point",press_point}}}}});
      }
      if(!constructed)continue;
      if(match.whole&&match.swap_suffix)for(auto &c:candidate["contacts"])if(c.at("startMs").get<double>()>time+dwell+phase&&
        std::any_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &q){return q.at("id")==c.at("id");})){
          if(c.at("finger")=="L.index")c["finger"]="R.index";else if(c.at("finger")=="R.index")c["finger"]="L.index";
      }
      replay(s,candidate);const auto &report=candidate.at("report");auto now=hit_ids(report),risks=fragile(report),hard=structural(report);
      auto dyes=dye_failures(report),ambiguous=ambiguities(report);std::set<std::string> sources;
      for(const auto &h:report.at("judgmentHits"))sources.insert(h.at("source"));
      std::set<std::string> old_inputs,new_inputs;
      for(const auto &h:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))old_inputs.insert(h.at("source"));
      for(const auto &h:report.at("timelineAudit").at("physicalInputConsumptions"))new_inputs.insert(h.at("source"));
      if(!std::includes(new_inputs.begin(),new_inputs.end(),old_inputs.begin(),old_inputs.end())){entry["inputLedgerRejected"]=entry.value("inputLedgerRejected",0)+1;continue;}
      bool all_new=std::all_of(missing.begin(),missing.end(),[&](const auto &id){return sources.count(id);});
      if(!all_new||now.size()<=old_hits.size()||!preserves_inputs_and_constraints(best.at("report"),report)||!std::includes(now.begin(),now.end(),old_hits.begin(),old_hits.end())||
        !std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())||
        !std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())||
        !std::includes(old_dye.begin(),old_dye.end(),dyes.begin(),dyes.end())||
        !std::includes(old_ambiguities.begin(),old_ambiguities.end(),ambiguous.begin(),ambiguous.end())||
        report.at("physicalContactPeak").get<int>()>maximum){
        entry["replayRejected"]=entry.value("replayRejected",0)+1;
        entry["lastRejection"]={{"allMissingHit",all_new},{"preservesHits",std::includes(now.begin(),now.end(),old_hits.begin(),old_hits.end())},{"preservesMargins",std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())},{"preservesStructure",std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())},{"preservesDye",std::includes(old_dye.begin(),old_dye.end(),dyes.begin(),dyes.end())},{"preservesAmbiguities",std::includes(old_ambiguities.begin(),old_ambiguities.end(),ambiguous.begin(),ambiguous.end())}};continue;
      }
      candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);
      if(!candidate.at("fingerPolicy").at("fingerScopeSupported").get<bool>()){entry["scopeRejected"]=entry.value("scopeRejected",0)+1;continue;}
      bool robust=true;json variants=json::array();
      const double probe=std::min(phase,std::max(0.,judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase));
      // Atomic packet clocks: all rebound/new real downs move by +/-5 ms,
      // independently of all cropped index releases moving by +/-20 ms.
      for(double down:{-probe,0.,probe})for(double release:{-phase,0.,phase}){
        repair_checkpoint();auto variant=candidate;
        for(auto &c:variant["contacts"]){
          auto prior=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &v){return v.at("id")==c.at("id");});
          bool real=!c.at("pressSource").is_null()&&std::find(missing.begin(),missing.end(),c.at("pressSource").get<std::string>())!=missing.end();
          bool cropped=prior!=best.at("contacts").end()&&c.at("endMs").get<double>()<prior->at("endMs").get<double>();
          double start=c.at("startMs"),end=c.at("endMs");auto original=c;json path=json::array();
          if(real){c["startMs"]=start+down;if(end-start<=dwell+eps)c["endMs"]=end+down;
            for(auto &k:c["path"])if(k.at("timeMs").get<double>()<=start+dwell+eps)k["timeMs"]=k.at("timeMs").get<double>()+down;
          }
          if(cropped){end=c.at("endMs").get<double>()+release;c["endMs"]=end;
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<end)path.push_back(k);
            knot(path,end,at(original,end));c["path"]=path;
          }
        }
        auto r=check(s,variant);auto vh=hit_ids(r),vf=fragile(r);
        bool pass=std::includes(vh.begin(),vh.end(),now.begin(),now.end())&&std::includes(old_fragile.begin(),old_fragile.end(),vf.begin(),vf.end())&&preserves_inputs_and_constraints(best.at("report"),r)&&r.at("physicalContactPeak").get<int>()<=maximum;
        if(pass){variant["report"]=r;pass=finger_policy(s,variant,necessity).at("fingerScopeSupported").get<bool>();}
        robust&=pass;variants.push_back({{"downShiftMs",down},{"releaseShiftMs",release},{"passed",pass}});
        if(!pass)break;
      }
      for(const auto &[finger,shifted]:boundary_shifts){
        if(match.whole)continue;
        if(std::find(assignment.begin(),assignment.end(),finger)==assignment.end())continue;
        auto [j,a,b]=shifted;const auto &original=best.at("contacts")[j];
        for(bool start_endpoint:{true,false}){
          if((start_endpoint?a:b)==original.at(start_endpoint?"startMs":"endMs").get<double>())continue;
          for(double delta:{-phase,phase}){repair_checkpoint();auto variant=candidate;auto &c=variant["contacts"][j];
            double lo=c.at("startMs"),hi=c.at("endMs");if(start_endpoint)lo+=delta;else hi+=delta;
            json path=json::array({{{"timeMs",lo},{"point",at(original,lo)}}});
            for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);
            path.push_back({{"timeMs",hi},{"point",at(original,hi)}});c["path"]=path;c["startMs"]=lo;c["endMs"]=hi;
            auto r=check(s,variant);auto vh=hit_ids(r),vf=fragile(r);
            bool pass=std::includes(vh.begin(),vh.end(),now.begin(),now.end())&&std::includes(old_fragile.begin(),old_fragile.end(),vf.begin(),vf.end())&&preserves_inputs_and_constraints(best.at("report"),r)&&r.at("physicalContactPeak").get<int>()<=maximum;
            robust&=pass;variants.push_back({{"boundaryFinger",finger},{"startEndpoint",start_endpoint},{"shiftMs",delta},{"passed",pass}});
          }
        }
      }
      if(match.whole)for(std::size_t j=0;j<candidate.at("contacts").size();++j){const auto &c=candidate.at("contacts")[j];
        auto found=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &old){return old.at("id")==c.at("id");});
        if(found==best.at("contacts").end())continue;
        for(bool start_endpoint:{true,false}){const char *key=start_endpoint?"startMs":"endMs";
          if(c.at(key)==found->at(key))continue;
          for(double shift:{-phase,phase}){repair_checkpoint();auto variant=candidate;auto &v=variant["contacts"][j];
            double a=v.at("startMs"),b=v.at("endMs");if(start_endpoint)a+=shift;else b+=shift;
            json path=json::array({{{"timeMs",a},{"point",at(c,a)}}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);
            path.push_back({{"timeMs",b},{"point",at(c,b)}});v["path"]=path;v["startMs"]=a;v["endMs"]=b;
            auto r=check(s,variant);auto vh=hit_ids(r),vf=fragile(r);
            bool pass=std::includes(vh.begin(),vh.end(),now.begin(),now.end())&&std::includes(old_fragile.begin(),old_fragile.end(),vf.begin(),vf.end())&&preserves_inputs_and_constraints(best.at("report"),r)&&r.at("physicalContactPeak").get<int>()<=maximum;
            robust&=pass;variants.push_back({{"boundaryContact",c.at("id")},{"startEndpoint",start_endpoint},{"shiftMs",shift},{"passed",pass}});
          }
        }
      }
      entry["phaseVariants"]=variants;if(!robust){entry["phaseRejected"]=entry.value("phaseRejected",0)+1;continue;}
      auto errors=report.at("issues").size()+report.at("timelineAudit").at("ambiguities").size();
      candidate["measurements"]=demands(s,candidate);double work=candidate.at("measurements").at("cost").at("total");
      if(!improved||errors<best_errors||(errors==best_errors&&work<best_work)){improved=std::move(candidate);best_errors=errors;best_work=work;}
      if(improved&&proof.at("kind")=="protection-budget-excursion-bound"&&missing.size()==1)break;
    }
    if(improved){
      best=std::move(*improved);++accepted;repair_deadline=std::max(repair_deadline,packet_progress_deadline);entry["status"]="completed";entry["hitsAdded"]=hit_ids(best.at("report")).size()-old_hits.size();
    }else entry["reason"]="No assignment preserved the full replay, margins and actual finger scope";
    audit.push_back(std::move(entry));
  }
  }catch(const RepairDeadlineReached &){exhausted=true;}
  // Return already certified packets even when a later proposal hits the slice.
  struct FinishPackets {std::chrono::steady_clock::time_point saved=repair_deadline;
    FinishPackets(){repair_deadline=std::chrono::steady_clock::time_point::max();}
    ~FinishPackets(){repair_deadline=saved;}
  } finish_packets;
  best["fingerPolicy"]=finger_policy(s,best,necessity);best["measurements"]=demands(s,best);
  best["jointEntryExitScheduleSolved"]=best.at("report").at("status")=="valid";
  best["packetCompletion"]={{"method","source-certified-fresh-packet/1"},{"status",accepted?"improved":"unchanged"},
    {"packetsAttempted",attempted},{"packetsCompleted",accepted},{"proposals",proposals},{"budgetExhausted",exhausted},
    {"hitsBefore",initial_hits.size()},{"hitsAfter",hit_ids(best.at("report")).size()},{"audit",audit}};
  for(auto it=nested.begin();it!=nested.end();++it)best[it.key()]=std::move(it.value());
  return best;
}
}
