#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include <algorithm>
#include <chrono>
#include <set>
#include <map>
#include <tuple>

namespace arcaea::schedule {
namespace {
using judgment::Point;
using Keys=std::set<std::string>;
bool contains(const Keys &a,const Keys &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
Keys ledger(const json &r,const char *field,const char *key){Keys out;for(const auto &e:r.at(field))out.insert(e.at(key).dump());return out;}
Keys issues(const json &r){return stable_rule_keys(r);}
Keys risks(const json &r){Keys out;if(red_repair_phase)return out;for(const auto &e:r.at("warnings"))if(e.at("rule")=="T002")out.insert(e.at("judgment").dump());return out;}
Keys ambiguities(const json &r){return stable_event_keys(r.at("timelineAudit").at("ambiguities"));}
std::size_t constraints(const json &r){return r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size();}
Point point(const json &c,double t){const auto &p=c.at("path");if(t<=p.front().at("timeMs").get<double>())return p.front().at("point").get<Point>();for(std::size_t i=1;i<p.size();++i)if(p[i].at("timeMs").get<double>()>=t){double a=p[i-1].at("timeMs"),b=p[i].at("timeMs"),f=std::clamp((t-a)/(b-a),0.,1.);auto x=p[i-1].at("point").get<Point>(),y=p[i].at("point").get<Point>();return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};}return p.back().at("point").get<Point>();}
json clip(json c,double a,double b,bool suffix){json path=json::array({{{"timeMs",a},{"point",point(c,a)}}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);path.push_back({{"timeMs",b},{"point",point(c,b)}});c["path"]=path;c["startMs"]=a;c["endMs"]=b;if(suffix){c["id"]=c.at("id").get<std::string>()+"/lns-suffix";c["pressSource"]=nullptr;}return c;}
bool base(const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";}
struct Job{std::vector<std::size_t> objects;double a,b;};
Point chain_point(const judgment::Source &s,const Job &job,double t){
  std::vector<std::size_t> active;
  for(auto i:job.objects){const auto &o=s.objects[i];if(o.kind=="arc"&&o.time<=t&&t<=o.end)active.push_back(i);}
  if(active.size()>1){
    // Source::accepts uses rx=1.9/8.5, ry=2.5/8.5 and clamps y at sky.
    double lx=-1e30,hx=1e30,ly=-1e30,hy=1e30;
    const double inset=1-judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
    for(auto i:active){auto q=s.target(s.objects[i],t);lx=std::max(lx,q[0]-inset*1.9/8.5);hx=std::min(hx,q[0]+inset*1.9/8.5);
      ly=std::max(ly,q[1]-inset*2.5/8.5);if(q[1]+2.5/8.5<5.5/8.5||q[1]>5.5/8.5)hy=std::min(hy,q[1]+inset*2.5/8.5);}
    // Prefer the spatial interior. A genuinely empty inset can still yield
    // a nominal proposal in the original acceptance intersection; admission
    // retains the old-hit T002 gate and records recovered-risk tier two.
    if(lx>hx||ly>hy){lx=ly=-1e30;hx=hy=1e30;
      for(auto i:active){auto q=s.target(s.objects[i],t);lx=std::max(lx,q[0]-1.9/8.5);hx=std::min(hx,q[0]+1.9/8.5);
        ly=std::max(ly,q[1]-2.5/8.5);if(q[1]+2.5/8.5<5.5/8.5||q[1]>5.5/8.5)hy=std::min(hy,q[1]+2.5/8.5);}}
    Point q{(lx+hx)/2,hy==1e30?std::max(ly,5.5/8.5):(ly+hy)/2};
    if(lx<=hx&&ly<=hy&&std::all_of(active.begin(),active.end(),[&](auto i){return s.accepts(s.objects[i],q,t);}))return q;
    auto nearest=active.front();double distance=1e100;
    for(auto i:active)for(auto ti:s.objects[i].ticks)for(auto w:s.windows(s.ticks[ti])){double d=std::max({w[0]-t,0.,t-w[1]});if(d<distance){distance=d;nearest=i;}}
    return s.target(s.objects[nearest],t);
  }
  const auto *previous=&s.objects[job.objects.front()];
  for(auto i:job.objects){const auto &o=s.objects[i];
    if(t>=o.time&&t<=o.end)return s.target(o,t);
    if(t<o.time){if(t<=previous->end)return s.target(*previous,t);
      auto a=s.target(*previous,previous->end),b=s.target(o,o.time);
      double f=std::clamp((t-previous->end)/(o.time-previous->end),0.,1.);
      return {a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])};}previous=&o;
  }return s.target(*previous,t);
}
std::optional<json> stitch(const judgment::Source &s,const json &a,const json &b){
  return eda::stitch_macro_contacts(s,a,b);
}
struct State{json contacts=json::array();std::map<std::string,json> originals;double end[2]={-1e30,-1e30};double cost=0;};
}
json idle_index_burst_windows(const judgment::Source &s,const json &plan){
  std::map<std::string,const judgment::Object*> objects;
  for(const auto &o:s.objects)objects.emplace(o.id,&o);
  const bool mirror=source_search_mirror(s);
  json windows=json::array();
  for(const std::string finger:{"L.index","R.index"}){
    const std::string opposite=finger=="L.index"?"R.index":"L.index";
    std::vector<const json*> ordered;
    for(const auto &c:plan.at("contacts"))if(c.at("finger")==finger)ordered.push_back(&c);
    std::stable_sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs")<b->at("startMs");});
    auto discrete=[&](const json &c){
      if(c.at("pressSource").is_null()||!objects.count(c.at("pressSource")))return false;
      const auto &o=*objects.at(c.at("pressSource"));if(o.kind!="tap"&&o.kind!="sky")return false;
      for(const auto &id:c.at("sources"))if(objects.count(id)){
        const auto &d=*objects.at(id);if(d.kind=="arc"||d.kind=="hold")return false;
      }
      return true;
    };
    auto short_hold=[&](const json &c){
      if(!c.at("pressSource").is_null()||c.at("endMs").get<double>()-c.at("startMs").get<double>()>8||c.at("sources").empty())return false;
      for(const auto &id:c.at("sources"))if(!objects.count(id)||objects.at(id)->kind!="hold")return false;
      return true;
    };
    auto discrete_press=[&](const json &c){
      if(c.at("pressSource").is_null()||!objects.count(c.at("pressSource")))return false;
      const auto &kind=objects.at(c.at("pressSource"))->kind;return kind=="tap"||kind=="sky";
    };
    for(std::size_t i=1;i<ordered.size();++i){const auto &a=*ordered[i-1],&b=*ordered[i];
      const bool hold_repress=short_hold(a)&&discrete_press(b);
      const double begin=a.at("startMs"),end=hold_repress?std::min(b.at("endMs").get<double>(),b.at("startMs").get<double>()+8):b.at("endMs").get<double>(),dt=b.at("startMs").get<double>()-begin;
      if(dt<=0||dt>=90||(!(discrete(a)&&discrete(b))&&!hold_repress))continue;
      bool idle=true;for(const auto &c:plan.at("contacts"))if(c.at("finger")==opposite&&c.at("startMs").get<double>()<end&&c.at("endMs").get<double>()>begin){idle=false;break;}
      if(!idle)continue;
      if(!windows.empty()&&windows.back().at("finger")==finger&&windows.back().at("contacts").back()==a.at("id")){
        windows.back()["endMs"]=end;windows.back()["contacts"].push_back(b.at("id"));
      }else windows.push_back({{"finger",finger},{"startMs",begin},{"endMs",end},{"contacts",{a.at("id"),b.at("id")}},{"trigger","idle-opposite-index-rapid-burst"}});
    }
  }
  std::stable_sort(windows.begin(),windows.end(),[&](const json &a,const json &b){
    auto hand=[&](const json &w){return int(w.at("finger")=="R.index")^int(mirror);};
    return std::tuple{a.at("startMs").get<double>(),hand(a)}<std::tuple{b.at("startMs").get<double>(),hand(b)};
  });
  return windows;
}
std::optional<json> replan_unresolved_windows(const judgment::Source &s,const json &input,json &audit,double seconds){
  RedRepairPhase repair_phase(input.at("report"));
  json plan=input;
  auto started=std::chrono::steady_clock::now();auto cluster_deadline=started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
  auto expired=[&]{return repair_work_exhausted();};
  if(seconds<=0){audit.push_back({{"accepted",false},{"proposals",0},{"skipReason","budget-exhausted"}});return {};}
  const auto settings=judgment::definition("execution").at("search").at("replayRepair").value("localWindowReplan",json::object());
  if(!settings.value("enabled",true)){audit.push_back({{"accepted",false},{"proposals",0},{"skipReason","disabled"}});return {};}
  auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported){audit.push_back({{"accepted",false},{"proposals",0},{"skipReason","boundary-unsupported"}});return {};}
  auto old=plan.at("report");double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  auto old_hits=ledger(old,"judgmentHits","judgment"),old_risks=risks(old);
  auto recovered_risks=[&](const json &r){std::size_t n=0;for(const auto &id:risks(r))if(!old_hits.count(id))++n;return n;};
  auto valid=[&](const json &c,const json &r,const Keys &nominal){
    auto hits=ledger(r,"judgmentHits","judgment");
    for(const auto &id:risks(r))if(old_hits.count(id)&&!old_risks.count(id))return false;
    if(recovered_risks(r)){
      auto missing=[](const json &r){return std::count_if(r.at("issues").begin(),r.at("issues").end(),[](const json &e){return e.at("rule")=="E001"||e.at("rule")=="E006";});};
      if(missing(r)>=missing(old)||r.at("issues").size()>=old.at("issues").size()||hits.size()<=old_hits.size())return false;
    }
    return contains(hits,old_hits)&&contains(hits,nominal)&&contains(ledger(r.at("timelineAudit"),"physicalInputConsumptions","source"),ledger(old.at("timelineAudit"),"physicalInputConsumptions","source"))&&contains(issues(old),issues(r))&&contains(ambiguities(old),ambiguities(r))&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&constraints(r)<constraints(old)&&preserves_extra_boundary(s,boundary,c,r,false);
  };
  std::vector<double> events;for(const auto &e:old.at("issues")){std::string rule=e.at("rule");if(rule=="E001"||rule=="E006"||rule=="E007"||rule=="T003"||rule=="J006"||rule=="J007")events.push_back(e.value("startMs",e.value("timeMs",0.)));}for(const auto &e:old.at("timelineAudit").at("ambiguities"))events.push_back(e.at("timeMs"));
  if(events.empty()){audit.push_back({{"accepted",false},{"proposals",0},{"skipReason","no-unresolved-targets"}});return {};}
  std::sort(events.begin(),events.end());std::vector<std::pair<double,double>> clusters;for(double t:events){if(clusters.empty()||t-clusters.back().second>600||t-clusters.back().first>9500)clusters.push_back({t,t});else clusters.back().second=t;}
  auto wide=clusters;for(auto [a,b]:wide)if(b-a>4000)for(double x=a;x<b;x+=4000)clusters.push_back({x,std::min(b,x+4000)});
  // Spend the bounded cluster budget on the largest missing ledgers first.
  auto missing_count=[&](const auto &span){int n=0;for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"){double t=e.value("startMs",e.value("timeMs",0.));if(t>=span.first&&t<=span.second)++n;}return n;};
  std::stable_sort(clusters.begin(),clusters.end(),[&](const auto &a,const auto &b){int x=missing_count(a),y=missing_count(b);return x!=y?x>y:a.first<b.first;});
  std::optional<json> best;std::size_t best_n=constraints(old),best_tier=3;double best_w=1e100;int count=0;
  try { for(std::size_t cluster=0;cluster<std::min<std::size_t>(16,clusters.size());++cluster){
    double remaining=seconds;if(remaining<=0){audit.push_back({{"accepted",false},{"proposals",0},{"cluster",cluster},{"skipReason","budget-exhausted"}});break;}
    cluster_deadline=std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(std::min(remaining,std::min(3.5,std::max(.8,remaining/(std::min<std::size_t>(16,clusters.size())-cluster))))));
    auto [cl,ch]=clusters[cluster];
    struct Window {double a,b;bool expanded,bounded;};
    std::vector<Window> windows{{cl-150,ch+150,true,false},{cl-150,ch+150,false,false}};
    for(std::size_t wi=0;wi<windows.size();++wi){auto request=windows[wi];bool expanded=request.expanded;if(expired()){audit.push_back({{"accepted",false},{"proposals",0},{"cluster",cluster},{"expanded",expanded},{"skipReason","budget-exhausted"}});break;}++count;double lo=request.a,hi=request.b;
    double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
    for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006"&&issue.at("startMs").get<double>()>=cl&&issue.at("startMs").get<double>()<=ch){
      auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==issue.at("sources")[0];});if(oi==s.objects.end())continue;
      double causal=-1e30;for(const auto &e:old.at("timelineAudit").at("dye"))if(e.at("color")==oi->arc.color&&e.at("timeMs").get<double>()<=issue.at("startMs").get<double>()){
        if(e.at("kind")=="cooldown-start"||e.at("kind")=="acquire"||e.at("kind")=="proximity-release"||e.at("kind")=="protected-up")causal=e.at("timeMs");
      }
      if(cl-causal<=2500&&hi-(causal-200)<=10500)lo=std::min(lo,causal-200);
    }
    // Include complete short obligations implicated by this cluster. Long
    // unrelated controllers retain their outer prefix/suffix below.
    if(expanded&&!request.bounded)for(const auto &o:s.objects)if(o.time<=hi&&o.end>=lo&&std::max(hi,o.end+4*phase)-std::min(lo,o.time-4*phase)<=10500){lo=std::min(lo,o.time-4*phase);hi=std::max(hi,o.end+4*phase);}
    // Keep seams away from required nominal scoring instants. Replay also
    // proves both independent cut clocks, including actual dye release.
    for(const auto &t:s.ticks){if(std::abs(t.time-lo)<3*phase)lo=t.time-3*phase;if(std::abs(t.time-hi)<3*phase)hi=t.time+3*phase;}
    if(!expanded&&!request.bounded)for(const auto &o:s.objects)if(o.kind=="tap"||o.kind=="sky"){
      if(o.time<cl)lo=std::max(lo,o.time+3*phase);
      else if(o.time>cl)hi=std::min(hi,o.time-3*phase);
    }
    double first_clock=0.;for(const auto &c:plan.at("contacts"))first_clock=std::min(first_clock,c.at("startMs").get<double>());
    lo=std::max(first_clock,lo);
    auto skip=[&](const char *reason){audit.push_back({{"accepted",false},{"proposals",0},{"cluster",cluster},{"window",{lo,hi}},{"expanded",expanded},{"skipReason",reason}});};
    if(hi-lo<2*phase+4){skip("seam-too-narrow");continue;}
    if(request.bounded&&hi-lo>2400){skip("bounded-span-exceeded");continue;}
    if(hi-lo>(expanded?settings.value("maximumSpanMs",10500.):4800.)){skip("span-exceeded");continue;}
    Keys replaced,targets;json outer=json::array();std::map<std::string,json> seam_originals;std::vector<std::pair<std::string,bool>> seams;
    for(const auto &c:plan.at("contacts")){double a=c.at("startMs"),b=c.at("endMs");if(!base(c)||b<=lo||a>=hi){outer.push_back(c);continue;}replaced.insert(c.at("id"));if(a<lo){auto prefix=clip(c,a,lo,false);outer.push_back(prefix);seams.push_back({prefix.at("id"),false});seam_originals[prefix.at("id")]=c;}if(b>hi){auto suffix=clip(c,hi,b,true);outer.push_back(suffix);seams.push_back({suffix.at("id"),true});seam_originals[suffix.at("id")]=c;}}
    for(const auto &h:old.at("judgmentHits"))if(replaced.count(h.at("contact"))){
      auto tick=std::find_if(s.ticks.begin(),s.ticks.end(),[&](const auto &t){return t.id==h.at("judgment");});
      if(tick!=s.ticks.end())for(auto w:s.windows(*tick))if(w[1]>=lo&&w[0]<=hi)targets.insert(h.at("source"));
    }
    for(const auto &h:old.at("timelineAudit").at("physicalInputConsumptions"))if(replaced.count(h.at("contact"))&&h.at("timeMs").get<double>()>=lo&&h.at("timeMs").get<double>()<=hi)targets.insert(h.at("source"));
    auto scored=ledger(old,"judgmentHits","judgment");
    // Acquisition without a scoring hit is still a hard control obligation.
    for(const auto &e:old.at("issues"))if(e.at("rule")=="E007"&&e.at("startMs").get<double>()>=lo&&e.at("startMs").get<double>()<=hi)
      for(const auto &id:e.at("sources"))for(auto ai:s.arc_objects)if(s.objects[ai].id==id)targets.insert(id);
    for(const auto &t:s.ticks)for(auto w:s.windows(t))if(w[1]>=lo&&w[0]<=hi&&!scored.count(json(t.id).dump()))targets.insert(s.objects[t.object].id);
    for(const auto &e:old.at("timelineAudit").at("ambiguities"))if(e.at("timeMs").get<double>()>=lo&&e.at("timeMs").get<double>()<=hi){for(const auto &id:e.value("sources",json::array()))targets.insert(id);if(e.contains("source")&&e.at("source").is_string())targets.insert(e.at("source"));}
    if(targets.empty()||targets.size()>(request.bounded?48u:settings.value("maximumObjects",96u))){
      skip("targets-exceeded");
      if(expanded&&!request.bounded){
        windows.erase(windows.begin()+wi+1,windows.end());
        // Partition at obligation endpoints. Never cut an individual short
        // continuous obligation to manufacture a 46ms discrete-only window.
        std::vector<std::pair<double,double>> spans;
        for(const auto &t:s.ticks)if(targets.count(s.objects[t.object].id))for(auto w:s.windows(t))if(w[1]>=lo&&w[0]<=hi)
          spans.push_back({std::max(lo,w[0]-phase),std::min(hi,w[1]+phase)});
        std::sort(spans.begin(),spans.end());double a=lo,b=lo;std::size_t n=0;
        for(auto [x,y]:spans){
          if(n&&(n>=32||std::max(b,y)-a>2300)){windows.push_back({a,b,true,true});a=x;b=x;n=0;}
          if(!n)a=x;b=std::max(b,y);++n;
        }
        if(n&&b-a<=2400&&n<=48)windows.push_back({a,b,true,true});
      }
      continue;
    }
    audit.push_back(json::object());auto &record=audit.back();record={{"window",{lo,hi}},{"targets",targets.size()},{"proposals",0},{"accepted",false},{"seams",seams.size()}};
    // Replay-derived entering state, including global cooldown/protection.
    std::map<int,std::string> owner;std::map<int,double> cooling;std::map<int,bool> protection;
    for(const auto &e:old.at("timelineAudit").at("dye")){double time=e.at("timeMs");if(time>lo)break;int color=e.at("color");std::string kind=e.at("kind");
      if(kind=="acquire")owner[color]=e.at("contact");
      if(kind=="group-protection")protection[color]=true;
      if(kind=="protected-up"){protection[color]=false;owner.erase(color);}
      if(kind=="proximity-release")owner.erase(color);
      if(kind=="cooldown-start"){owner.erase(color);cooling[color]=time+judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>();}
      if(kind=="group-cooldown-clear")cooling[color]=time;
    }
    record["enteringOwners"]=owner;record["enteringCooldown"]=cooling;record["enteringProtection"]=protection;
    struct DyeState {std::map<int,std::string> owner;std::map<int,double> cooldown;std::map<int,bool> protection;};
    auto dye_state=[&](const json &p,const json &r,double at){DyeState state;
      for(const auto &e:r.at("timelineAudit").at("dye")){double t=e.at("timeMs");if(t>at)break;int color=e.at("color");std::string kind=e.at("kind");
        if(kind=="acquire"){state.owner[color]="";for(const auto &c:p.at("contacts"))if(c.at("id")==e.at("contact"))state.owner[color]=c.at("finger");}
        if(kind=="group-protection")state.protection[color]=true;
        if(kind=="protected-up"){state.protection[color]=false;state.owner.erase(color);}
        if(kind=="proximity-release")state.owner.erase(color);
        if(kind=="cooldown-start"){state.owner.erase(color);state.cooldown[color]=t+cooldown;}
        if(kind=="group-cooldown-clear")state.cooldown[color]=t;
      }return state;
    };
    auto exit_state=dye_state(plan,old,hi);std::set<int> outgoing;
    for(const auto &h:old.at("judgmentHits"))if(h.at("timeMs").get<double>()>=hi&&h.at("timeMs").get<double>()<=hi+cooldown)
      for(auto ai:s.arc_objects)if(s.objects[ai].id==h.at("source"))outgoing.insert(int(s.objects[ai].arc.color));
    auto exit_valid=[&](const json &c,const json &r){auto state=dye_state(c,r,hi);
      for(int color:outgoing){
        if(exit_state.owner.count(color)&&state.owner[color]!=exit_state.owner[color])return false;
        if(exit_state.protection[color]!=state.protection[color])return false;
        if(std::max(hi,state.cooldown[color])>std::max(hi,exit_state.cooldown[color])+1e-6)return false;
      }return true;
    };

    for(int pass=0;pass<84&&!expired();++pass){if(64.<.6)break;int mode=pass<72?(pass%2?36+pass/2:pass/2):pass;repair_checkpoint();std::vector<Job> jobs;
      int strategy=mode%6;bool split_hold=mode>=18;
      std::vector<std::size_t> ordered;for(std::size_t i=0;i<s.objects.size();++i)if(targets.count(s.objects[i].id))ordered.push_back(i);
      std::stable_sort(ordered.begin(),ordered.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
      for(auto i:ordered){const auto &o=s.objects[i];bool discrete=o.kind=="tap"||o.kind=="sky";
        if(discrete){if(o.time>=lo&&o.time+8<=hi)jobs.push_back({{i},o.time,o.time+8});continue;}
        if(o.kind=="arc"){
          bool joined=false;for(auto &job:jobs){const auto &last=s.objects[job.objects.back()];
            bool connected=std::find(last.successors.begin(),last.successors.end(),i)!=last.successors.end();
            bool compatible=true;auto trial=job;trial.objects.push_back(i);
            for(double t=std::max(job.a,o.time);compatible&&t<=std::min(job.b,o.end);t+=4){auto q=chain_point(s,trial,t);
              for(auto id:trial.objects)if(s.objects[id].time<=t&&t<=s.objects[id].end&&!s.accepts(s.objects[id],q,t))compatible=false;}
            if(last.kind=="arc"&&last.arc.color==o.arc.color&&compatible&&(o.time<=job.b||connected||o.time<=last.end+4*phase)){job.objects.push_back(i);job.b=std::max(job.b,std::min(hi,o.end+2*phase));joined=true;break;}}
          if(joined)continue;
        }
        if(o.kind=="hold"&&split_hold){
          // Hold startup is a real down; subsequent scoring windows do not lock a finger.
          if(o.time>=lo&&o.time+8<=hi)jobs.push_back({{i},o.time,o.time+8});
          for(auto ti:o.ticks){const auto &tick=s.ticks[ti];for(auto w:s.windows(tick)){
            double a=std::max(lo,w[0]+phase);
            if(strategy%2)a=std::max(a,w[1]-3*phase-8);
            // Choose within the actual Hold scoring window after competing
            // controls, then coalesce intersecting windows of this Hold.
            double b=std::min(hi,a+2*phase+8);
            if(b-a>8&&b<=w[1]-phase){bool joined=false;
              for(auto &job:jobs)if(job.objects==std::vector<std::size_t>{i}&&job.b+8>=a&&job.a<=b){job.a=std::min(job.a,a);job.b=std::max(job.b,b);joined=true;break;}
              if(!joined)jobs.push_back({{i},a,b});}break;}}
        }else {double a=std::max(lo,o.time-2*phase),b=std::min(hi,o.end+2*phase);if(b-a>8)jobs.push_back({{i},a,b});}
      }
      for(auto &job:jobs){const auto &o=s.objects[job.objects.front()];if(o.kind=="arc"){
        // Delaying exactly one color breaks simultaneous acquisition ties.
        int delayed=strategy>=4?1:0;double delay=(strategy==3||strategy==5)?60:40;
        if(strategy>=2&&o.arc.color==delayed&&job.b-job.a>delay+2*phase)job.a+=delay;
      }}
      if(mode<36&&strategy>=2){
        std::vector<Job> split;
        for(auto job:jobs){const auto &o=s.objects[job.objects.front()];
          if(o.kind=="arc")for(const auto &e:old.at("timelineAudit").at("dye"))if(e.at("kind")=="proximity-release"&&e.at("color")==o.arc.color){double t=e.at("timeMs");
            if(t>job.a+2*phase&&t+80<job.b){split.push_back({job.objects,job.a,t});job.a=t+((int(o.arc.color)==(strategy>=4?1:0))?((strategy%2)?60:40):4);}}
          split.push_back(job);
        }jobs=std::move(split);
      }
      std::sort(jobs.begin(),jobs.end(),[](const Job &a,const Job &b){return a.a<b.a;});std::vector<State> beam(1);
      if(mode>=36){
        if(std::count_if(ordered.begin(),ordered.end(),[&](auto i){return s.objects[i].kind=="hold";})<2&&!std::any_of(ordered.begin(),ordered.end(),[&](auto i){return s.objects[i].kind=="arc";}))continue;
        // Holds and Arcs are visit obligations, not exclusive finger leases.
        struct Visit{std::size_t object;double a,b;std::size_t tick;double dwell;};std::vector<Visit> visits[2];bool possible=true;
        int flip=(mode-36)%2,hold_flip=((mode-36)/2)%2;bool has_hold=std::any_of(ordered.begin(),ordered.end(),[&](auto i){return s.objects[i].kind=="hold";});double dwell=(mode>=76?3:2)*phase+4;
        for(auto oi:ordered){const auto &o=s.objects[oi];if(o.kind!="hold"&&o.kind!="arc")continue;
          for(auto ti:o.ticks){const auto &tick=s.ticks[ti];
            for(auto w:s.windows(tick)){if(w[1]<lo||w[0]>hi)continue;
              bool short_tick=w[1]-w[0]<2*phase+dwell;
              double a=std::max(lo,w[0]+(short_tick?0:phase)),b=std::min(hi,w[1]-(short_tick?0:phase));
              double visit_dwell=short_tick?std::min(dwell,std::max(4.,b-a)):dwell;
              if(b-a>=visit_dwell){
                const double clock=std::clamp(tick.time,a,b);
                const bool left=arc_hand_candidate_allowed(s,o,"L.index",clock),right=arc_hand_candidate_allowed(s,o,"R.index",clock);
                int hand=left&&right?((s.target(o,clock)[0]>.5?1:0)^(o.kind=="arc"?flip:hold_flip)):right?1:left?0:-1;
                if(hand<0){possible=false;break;}
                visits[hand].push_back({oi,a,b,ti,visit_dwell});
              }}
          }
        }
        if(mode>=40&&possible){
          for(int hand=0;hand<2;++hand){
            auto obligations=visits[hand];visits[hand].clear();
            std::vector<double> gaps;
            for(auto oi:ordered){const auto &o=s.objects[oi];for(std::size_t j=1;j<o.ticks.size();++j){double g=s.ticks[o.ticks[j]].time-s.ticks[o.ticks[j-1]].time;if(g>0)gaps.push_back(g);}}
            std::sort(gaps.begin(),gaps.end());
            dwell=(mode>=76?3:2)*phase+4;
            double step=std::clamp(gaps.empty()?80.:gaps[gaps.size()/2]/2.,dwell+8,120.);
            double visit_limit=hi;
            if(has_hold&&std::count_if(ordered.begin(),ordered.end(),[&](auto i){return s.objects[i].kind=="arc";})>2){
              step=dwell+8;double tail=lo;
              for(auto oi:ordered)if(s.objects[oi].kind=="hold")tail=std::max(tail,s.objects[oi].end);
              visit_limit=std::min(hi,tail-phase);
            }
            bool ground=(mode-40)%8<4;std::size_t turn=0;
            double origin=lo+((mode-40)/8)*step/2;
            // Freeze real downs for both hands before starting visit clocks.
            for(const auto &c:plan.at("contacts"))if(base(c)&&!c.at("pressSource").is_null()&&
                c.at("startMs").get<double>()<=lo+4*phase&&c.at("endMs").get<double>()>=lo)
              origin=std::max(origin,c.at("startMs").get<double>()+8+12+phase);
            for(double begin=origin;begin+dwell<=visit_limit;begin+=step,ground=!ground){
              const Visit *chosen=nullptr;double distance=1e100;
              for(const auto &v:obligations){const auto &o=s.objects[v.object];if(has_hold){if((o.kind=="hold")!=ground)continue;}
                else {std::vector<std::size_t> competing;for(auto oi:ordered)if(s.objects[oi].kind=="arc"&&arc_hand_candidate_allowed(s,s.objects[oi],hand?"R.index":"L.index",begin+dwell/2)&&std::any_of(obligations.begin(),obligations.end(),[&](const Visit &q){return q.object==oi;}))competing.push_back(oi);
                  if(competing.empty()||v.object!=competing[turn%competing.size()])continue;}
                if(o.kind=="hold"&&(begin<o.time||begin+dwell>o.end))continue;
                if(o.kind=="arc"&&(begin>o.end||begin+dwell<o.time))continue;
                double d=std::abs((v.a+v.b)/2-(begin+dwell/2));if(d<distance){chosen=&v;distance=d;}}
              if(chosen){double va=(has_hold&&std::count_if(ordered.begin(),ordered.end(),[&](auto i){return s.objects[i].kind=="arc";})>2)?begin:std::clamp(begin,chosen->a,chosen->b-chosen->dwell);
                visits[hand].push_back({chosen->object,va,va+chosen->dwell,chosen->tick,chosen->dwell});}++turn;
            }
            auto covered=[&](const auto &timeline,const Visit &need){
              for(auto w:s.windows(s.ticks[need.tick]))for(const auto &v:timeline)
                if(v.object==need.object&&std::min(v.b,w[1])-std::max(v.a,w[0])>=2*phase+2-1e-6)return true;
              return false;
            };
            // Dense periodic visits are replayed as a complete moving path.
            // A single-window dwell prefilter must not rearrange that clock.
            if(!(has_hold&&std::count_if(ordered.begin(),ordered.end(),[&](auto i){return s.objects[i].kind=="arc";})>2))
            for(const auto &need:obligations){
              if(covered(visits[hand],need))continue;
              bool inserted=false;
              for(auto w:s.windows(s.ticks[need.tick])){
                double a=std::max(lo,w[0]),b=std::min(hi,w[1]),width=2*phase+4;
                if(b-a<width)continue;
                std::vector<double> starts{a,b-width,(a+b-width)/2};
                for(const auto &v:visits[hand])if(v.object==need.object){starts.push_back(std::clamp(v.b,a,b-width));starts.push_back(std::clamp(v.a-width,a,b-width));}
                for(double start:starts){auto trial=visits[hand];Visit extra{need.object,start,start+width,need.tick,width};bool fits=true;
                  for(auto &v:trial){if(v.object==need.object||v.b+8<=extra.a||v.a>=extra.b+8)continue;
                    auto allowed=std::find_if(obligations.begin(),obligations.end(),[&](const Visit &q){return q.object==v.object&&q.tick==v.tick;});
                    if(allowed==obligations.end()){fits=false;break;}
                    double length=v.b-v.a,left=extra.a-8-length,right=extra.b+8;
                    if(left>=allowed->a&&left+length<=allowed->b){v.a=left;v.b=left+length;}
                    else if(right>=allowed->a&&right+length<=allowed->b){v.a=right;v.b=right+length;}
                    else {fits=false;break;}
                  }
                  if(!fits)continue;trial.push_back(extra);
                  for(const auto &q:obligations)if(covered(visits[hand],q)&&!covered(trial,q)){fits=false;break;}
                  // Moving one visit must not introduce another collision.
                  for(std::size_t i=0;fits&&i<trial.size();++i)for(std::size_t j=0;j<i;++j)
                    if(trial[i].object!=trial[j].object&&s.objects[trial[i].object].kind!=s.objects[trial[j].object].kind&&
                       trial[i].a<trial[j].b+8&&trial[j].a<trial[i].b+8)fits=false;
                  if(fits){visits[hand]=std::move(trial);inserted=true;break;}
                }if(inserted)break;
              }
              if(!inserted)record["visitInsertionUncertain"]=record.value("visitInsertionUncertain",0)+1;
            }
          }
        }

        State oscillation;
        for(int hand=0;hand<2&&possible;++hand){auto &v=visits[hand];if(v.empty())continue;
          std::stable_sort(v.begin(),v.end(),[&](auto a,auto b){return a.b!=b.b?a.b<b.b:(mode>=38?s.objects[a.object].kind<s.objects[b.object].kind:s.objects[a.object].kind>s.objects[b.object].kind);});
          json path=json::array(),sources=json::array();double end=-1e30,begin=0,last_begin=0;std::size_t last_object=s.objects.size();
          std::vector<std::tuple<std::size_t,double,double>> covered_segments;std::set<std::size_t> covered_ticks;
          for(auto visit:v){
            const double visit_dwell=visit.dwell;
            if(mode<40){
              if(covered_ticks.count(visit.tick))continue;
              bool covered=false;for(auto [obj,a,b]:covered_segments)if(obj==visit.object&&std::min(b,visit.b)-std::max(a,visit.a)>=visit_dwell){covered=true;break;}
              if(covered){covered_ticks.insert(visit.tick);continue;}
            }
            if(last_object==visit.object&&std::min(end,visit.b)-std::max(last_begin,visit.a)>=visit_dwell)continue;
            bool continuous=last_object<s.objects.size()&&s.objects[last_object].kind=="arc"&&s.objects[visit.object].kind=="arc"&&s.objects[last_object].arc.color==s.objects[visit.object].arc.color&&visit.a-end<=2*phase;
            double a=continuous?visit.a:(last_object==visit.object?std::max(visit.a,last_begin):std::max(visit.a,end+8));
            double b=std::max(end,a+visit_dwell);if(b>visit.b){record["calendarVisitDeferred"]=record.value("calendarVisitDeferred",0)+1;continue;}
            if(path.empty()){
              begin=a;const auto &o=s.objects[visit.object];
              if(mode<40&&o.kind=="hold"&&o.time>=lo&&o.time<=a){begin=o.time;a=begin;}
            }
            if(last_object==visit.object&&!continuous)a=end;else last_begin=a;
            Job chain{{visit.object},a,b};
            if(s.objects[visit.object].kind=="arc"){
              const auto &o=s.objects[visit.object];
              for(auto oi:ordered){const auto &n=s.objects[oi];if(n.kind=="arc"&&n.arc.color==o.arc.color&&oi!=visit.object&&n.time<=b&&n.end>=a){auto trial=chain;trial.objects.push_back(oi);bool cover=true;
                for(double t=a;t<=b;t+=4){auto q=chain_point(s,trial,t);for(auto id:trial.objects)if(s.objects[id].time<=t&&t<=s.objects[id].end&&!s.accepts(s.objects[id],q,t))cover=false;}
                if(cover)chain=std::move(trial);}}
              std::stable_sort(chain.objects.begin(),chain.objects.end(),[&](auto x,auto y){return s.objects[x].time<s.objects[y].time;});
            }
            if(!path.empty()&&a<=end){
              // Rebuild the actual overlapping tail, never append backwards
              // knots and then silently discard the new moving trajectory.
              while(!path.empty()&&path.back().at("timeMs").get<double>()>=a)path.erase(path.end()-1);
              covered_segments.erase(std::remove_if(covered_segments.begin(),covered_segments.end(),[&](const auto &q){return std::get<2>(q)>a;}),covered_segments.end());
              covered_ticks.clear();
            }
            for(double t=a;t<b;t+=4)path.push_back({{"timeMs",t},{"point",chain_point(s,chain,t)}});
            path.push_back({{"timeMs",b},{"point",chain_point(s,chain,b)}});end=b;last_object=visit.object;
            for(auto oi:chain.objects)if(std::find(sources.begin(),sources.end(),s.objects[oi].id)==sources.end())sources.push_back(s.objects[oi].id);
          }
          std::string finger=hand?"R.index":"L.index";for(const auto &c:outer)if(c.at("finger")==finger&&c.at("startMs").get<double>()<end&&c.at("endMs").get<double>()>begin)possible=false;
          double clock_begin=begin;
          // Preserve the actual outer episode through the seam, avoiding an
          // artificial up and its global color cooldown. Conflicts stay frozen.
          for(const auto &c:outer)if(c.at("finger")==finger){
            bool prefix=std::abs(c.at("endMs").get<double>()-lo)<1e-6&&begin>lo;
            bool suffix=std::abs(c.at("startMs").get<double>()-hi)<1e-6&&end<hi;
            double a=prefix?lo:end,b=prefix?begin:hi;bool free=true;
            if(!prefix&&!suffix)continue;
            for(const auto &other:outer)if(other.at("id")!=c.at("id")&&other.at("finger")==finger&&other.at("startMs").get<double>()<b&&other.at("endMs").get<double>()>a)free=false;
            if(!free)continue;
            if(prefix){json extended=json::array({{{"timeMs",lo},{"point",point(c,lo)}}});
              if(begin>lo+phase)extended.push_back({{"timeMs",lo+phase},{"point",path.front().at("point")}});
              for(const auto &k:path)extended.push_back(k);path=std::move(extended);begin=lo;
            }else {if(end<hi-phase)path.push_back({{"timeMs",hi-phase},{"point",point(c,hi)}});
              path.push_back({{"timeMs",hi},{"point",point(c,hi)}});end=hi;}
          }
          if(mode>=40&&has_hold&&std::count_if(ordered.begin(),ordered.end(),[&](auto i){return s.objects[i].kind=="arc";})>2){
            for(auto oi:ordered){const auto &hold=s.objects[oi];if(hold.kind!="hold"||((s.target(hold,hold.time)[0]>.5?1:0)^hold_flip)!=hand)continue;
              if(end+8<hi){path.push_back({{"timeMs",end+8},{"point",s.target(hold,hold.end)}});path.push_back({{"timeMs",hi},{"point",s.target(hold,hold.end)}});end=hi;}break;
            }
          }
          json monotone=json::array();for(const auto &k:path){
            if(monotone.empty()||k.at("timeMs").get<double>()>monotone.back().at("timeMs").get<double>()+1e-6)monotone.push_back(k);
          }if(monotone.size()!=path.size()){possible=false;break;}
          if(path.size()<2){possible=false;break;}
          begin=path.front().at("timeMs");end=path.back().at("timeMs");
          json built={{"path",path}};covered_ticks.clear();
          for(const auto &visit:v)for(auto w:s.windows(s.ticks[visit.tick])){
            double start=std::max(begin,w[0]),stop=std::min(end,w[1]),run=0;
            for(double t=start;t<=stop;t+=1){run=s.accepts(s.objects[visit.object],point(built,t),t)?run+1:0;
              if(run>=std::min(2*phase+2,visit.dwell)){covered_ticks.insert(visit.tick);break;}}
          }
          // This sampled local path omits frozen outer prefixes/suffixes and
          // joined same-color coverage. It cannot certify an uncovered tick.
          // Keep the count for diagnosis; full replay below owns admission.
          for(const auto &visit:v)if(!covered_ticks.count(visit.tick))
            record["sampledCoverageUncertain"]=record.value("sampledCoverageUncertain",0)+1;
          if(!possible)break;
          oscillation.contacts.push_back({{"id","oscillation/"+std::to_string(count)+"/"+std::to_string(hand)},{"finger",finger},{"startMs",begin},{"endMs",end},{"path",path},{"sources",sources},{"pressSource",nullptr},{"judgmentHits",json::array()},{"method","continuous-hold-arc-oscillation"}});
          oscillation.contacts.back()["visitClockStartMs"]=clock_begin;
          if(mode>=40){
            for(const auto &original:plan.at("contacts"))if(original.at("finger")==finger&&
                original.at("startMs").get<double>()<=begin&&original.at("endMs").get<double>()>=lo&&
                (!original.at("pressSource").is_null()||original.at("startMs").get<double>()<lo)){
              double frozen=std::max(lo,original.at("startMs").get<double>()+(original.at("pressSource").is_null()?0:8));
              if(frozen+8+phase>clock_begin)continue;
              auto graft=original;json joined=json::array();
              for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<frozen)joined.push_back(k);
              joined.push_back({{"timeMs",frozen},{"point",point(original,frozen)}});
              for(const auto &k:path)if(k.at("timeMs").get<double>()>frozen)joined.push_back(k);
              graft["path"]=joined;graft["endMs"]=end;graft["method"]="real-down-oscillation";graft["visitClockStartMs"]=clock_begin;
              oscillation.contacts.back()=graft;break;
            }
          }
        }
        beam.clear();if(possible)beam.push_back(std::move(oscillation));
        jobs.erase(std::remove_if(jobs.begin(),jobs.end(),[&](const Job &j){const auto &o=s.objects[j.objects.front()];
          if(o.kind=="hold"||o.kind=="arc")return true;
          for(const auto &c:beam.empty()?json::array():beam.front().contacts)if(c.at("pressSource")==o.id)return true;
          return false;}),jobs.end());
        if(possible)for(const auto &c:beam.front().contacts){int h=c.at("finger")=="R.index";beam.front().end[h]=c.at("endMs");}
      }
      for(const auto &job:jobs){std::vector<State> next;const auto &o=s.objects[job.objects.front()];for(const auto &st:beam)for(int hand=0;hand<2;++hand){
          if(std::any_of(job.objects.begin(),job.objects.end(),[&](auto oi){
            const auto &unit=s.objects[oi];bool observed=false;for(auto ti:unit.ticks)for(auto w:s.windows(s.ticks[ti]))if(w[1]>=job.a&&w[0]<=job.b){
              observed=true;double clock=std::clamp(s.ticks[ti].time,std::max(job.a,w[0]),std::min(job.b,w[1]));
              if(!arc_hand_candidate_allowed(s,unit,hand?"R.index":"L.index",clock))return true;
            }
            return !observed&&!arc_hand_candidate_allowed(s,unit,hand?"R.index":"L.index",job.a);
          }))continue;
          auto working=st;double begin=job.a;
          if(mode>=36&&(o.kind=="tap"||o.kind=="sky"))for(std::size_t ci=0;ci<working.contacts.size();++ci){auto old_contact=working.contacts[ci];
            if(old_contact.at("finger")!=(hand?"R.index":"L.index")||old_contact.at("startMs").get<double>()>=begin-3*phase||old_contact.at("endMs").get<double>()<=job.b+3*phase)continue;
            auto current_protection=protection;
            for(const auto &e:old.at("timelineAudit").at("dye")){double t=e.at("timeMs");if(t<=lo)continue;if(t>begin)break;
              if(e.at("kind")=="group-protection")current_protection[int(e.at("color"))]=true;
              if(e.at("kind")=="protected-up")current_protection[int(e.at("color"))]=false;
            }
            auto q=point(old_contact,begin);bool can_lift=false;
            for(auto oi:ordered){const auto &held=s.objects[oi];if(held.kind=="hold"&&s.accepts(held,q,begin))can_lift=true;
              if(held.kind=="arc"&&s.accepts(held,q,begin)&&current_protection[int(held.arc.color)])can_lift=true;}
            if(!can_lift)continue;
            // Leave a full phase of spare travel around independently moved
            // discrete seams; the other modes retain the tighter calendar.
            double padding=(mode%4<2?3:2)*phase;
            if(begin-padding<=old_contact.at("startMs").get<double>()||job.b+padding>=old_contact.at("endMs").get<double>())continue;
            auto probe=plan;probe["contacts"]=outer;for(const auto &c:working.contacts)probe["contacts"].push_back(c);
            auto probe_report=check(s,probe);auto state=dye_state(probe,probe_report,begin-padding);
            bool safe=true;
            for(const auto &[color,finger]:state.owner)if(finger==(hand?"R.index":"L.index")){
              if(!state.protection[color]){safe=false;break;}
              bool replenished=false,needed=exit_state.protection[color]&&outgoing.count(color);
              for(const auto &e:old.at("timelineAudit").at("dye"))if(e.at("color")==color&&e.at("timeMs").get<double>()>begin-padding){
                if(e.at("kind")=="group-protection"){replenished=true;break;}
                if(e.at("kind")=="protected-up"&&e.at("timeMs").get<double>()<=hi+cooldown){needed=true;break;}
              }
              if(needed&&!replenished){safe=false;break;}
            }
            if(!safe)continue;
            auto prefix=clip(old_contact,old_contact.at("startMs"),begin-padding,false),suffix=clip(old_contact,job.b+padding,old_contact.at("endMs"),true);
            prefix["method"]="oscillation-discrete-prefix";suffix["method"]="oscillation-discrete-suffix";
            working.originals[prefix.at("id")]=old_contact;working.originals[suffix.at("id")]=old_contact;
            working.contacts[ci]=prefix;working.contacts.push_back(suffix);working.end[hand]=begin-padding;break;
          }
          // An immediately preceding discrete down can remain down for an Arc.
          bool carry=false;if(working.end[hand]>begin-8){
            for(const auto &c:working.contacts)if(c.at("finger")== (hand?"R.index":"L.index")&&c.at("endMs")==working.end[hand]&&!c.at("pressSource").is_null()&&o.kind=="arc"&&working.end[hand]<=begin+2*phase){carry=true;begin=std::max(begin,working.end[hand]);}
            if(!carry)continue;
          }
          std::string finger=hand?"R.index":"L.index";bool free=true;for(const auto &c:outer)if(c.at("finger")==finger&&c.at("startMs").get<double>()<job.b&&c.at("endMs").get<double>()>begin)free=false;for(const auto &c:working.contacts)if(c.at("finger")==finger&&c.at("startMs").get<double>()<job.b&&c.at("endMs").get<double>()>begin)free=false;
          if(!free)continue;
          auto n=working;auto target_point=[&](double t){auto p=chain_point(s,job,t);if(o.kind!="arc"||strategy<2)return p;
            double margin=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
            for(double dx:{0.,-(1-2*margin)*1.9/8.5,(1-2*margin)*1.9/8.5})for(double dy:{0.,-(1-2*margin)*2.5/8.5,(1-2*margin)*2.5/8.5}){Point q{p[0]+dx,std::clamp(p[1]+dy,std::min(p[1],1./8.5),std::max(p[1],5.5/8.5))};bool exclusive=s.accepts(o,q,t);for(auto id:job.objects)if(s.objects[id].time<=t&&t<=s.objects[id].end&&!s.accepts(s.objects[id],q,t))exclusive=false;for(auto oi:s.arc_objects){const auto &other=s.objects[oi];if(other.kind=="arc"&&other.arc.color!=o.arc.color&&s.present(other,t)&&!s.color_released(other,t)&&s.accepts(other,q,t))exclusive=false;}if(exclusive)return q;}return p;};
          json path=json::array();for(double t=begin;t<job.b;t+=4)path.push_back({{"timeMs",t},{"point",target_point(t)}});path.push_back({{"timeMs",job.b},{"point",target_point(job.b)}});
          std::string id="lns/"+std::to_string(count)+"/"+std::to_string(mode)+"/"+std::to_string(n.contacts.size());while(std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="/new";
          n.contacts.push_back({{"id",id},{"finger",finger},{"startMs",begin},{"endMs",job.b},{"path",path},{"pressSource",o.kind=="tap"||o.kind=="sky"?json(o.id):json(nullptr)},{"sources",json::array()},{"judgmentHits",json::array()},{"method","local-window-replan"}});for(auto oi:job.objects)n.contacts.back()["sources"].push_back(s.objects[oi].id);n.end[hand]=job.b;
          if(mode<36&&n.contacts.back().at("pressSource").is_null()){
            auto &contact=n.contacts.back();double end=job.b;
            for(const auto &c:outer)if(c.at("finger")==finger){
              bool prefix=std::abs(c.at("endMs").get<double>()-lo)<1e-6&&begin>lo;
              bool suffix=std::abs(c.at("startMs").get<double>()-hi)<1e-6&&end<hi;
              if(!prefix&&!suffix)continue;
              double a=prefix?lo:end,b=prefix?begin:hi;bool clear=true;
              for(const auto &other:outer)if(other.at("id")!=c.at("id")&&other.at("finger")==finger&&other.at("startMs").get<double>()<b&&other.at("endMs").get<double>()>a)clear=false;
              for(std::size_t j=0;j+1<n.contacts.size();++j)if(n.contacts[j].at("finger")==finger&&n.contacts[j].at("startMs").get<double>()<b&&n.contacts[j].at("endMs").get<double>()>a)clear=false;
              if(!clear)continue;
              if(prefix){json extended=json::array({{{"timeMs",lo},{"point",point(c,lo)}}});for(const auto &k:contact.at("path"))extended.push_back(k);contact["path"]=extended;contact["startMs"]=lo;}
              else {contact["path"].push_back({{"timeMs",hi},{"point",point(c,hi)}});contact["endMs"]=hi;n.end[hand]=hi;}
            }
          }
          n.cost+=std::abs(s.target(o,job.a)[0]-(hand?1.:0.));if(strategy%2)n.cost+=hand==0?-.3:.3;
          if(o.kind=="tap"||o.kind=="sky"){
            const json *previous=nullptr;for(const auto &c:working.contacts)if(c.at("finger")==finger&&(!previous||c.at("startMs")>previous->at("startMs")))previous=&c;
            if(previous&&!previous->at("pressSource").is_null()&&begin>previous->at("startMs").get<double>()&&begin-previous->at("startMs").get<double>()<90){
              bool idle=true;for(const auto &c:outer)if(c.at("finger")!=(finger)&&base(c)&&c.at("startMs").get<double>()<job.b&&c.at("endMs").get<double>()>previous->at("startMs").get<double>())idle=false;
              for(const auto &c:working.contacts)if(c.at("finger")!=finger&&base(c)&&c.at("startMs").get<double>()<job.b&&c.at("endMs").get<double>()>previous->at("startMs").get<double>())idle=false;
              if(idle)n.cost+=2;
            }
          }
          if(o.kind=="arc"&&owner.count(int(o.arc.color)))for(const auto &c:plan.at("contacts"))if(c.at("id")==owner[int(o.arc.color)]&&c.at("finger")!=finger)n.cost+=2;
          // Entering ownership is a preference only; full replay enforces it.
          for(const auto &h:old.at("judgmentHits"))if(h.at("source")==o.id&&h.at("timeMs").get<double>()<lo)for(const auto &c:plan.at("contacts"))if(c.at("id")==h.at("contact")&&c.at("finger")!=finger)n.cost+=2;
          next.push_back(std::move(n));}
        std::stable_sort(next.begin(),next.end(),[](const State &a,const State &b){return a.cost<b.cost;});if(next.size()>12)next.resize(12);beam=std::move(next);if(beam.empty()||expired())break;}
      if(expired())break;
      // Several full assignments survive calendar construction; limit native
      // replay to two per strategy to bound chart-wide verification cost.
      std::map<std::string,json> replay_cache;
      auto replay_cached=[&](const json &c){auto key=std::string(outer_nominal_replay?"outer:":"nominal:")+c.at("contacts").dump();auto it=replay_cache.find(key);if(it!=replay_cache.end())return it->second;auto r=check(s,c);if(replay_cache.size()<32)replay_cache.emplace(std::move(key),r);return r;};
      int finalists=0;for(const auto &st:beam){if(finalists++>=2||expired())break;auto candidate_seams=seams;
        for(const auto &c:st.contacts){auto method=c.value("method","");if(method=="oscillation-discrete-prefix"||method=="oscillation-discrete-suffix")candidate_seams.push_back({c.at("id"),method=="oscillation-discrete-suffix"});}
        std::set<std::string> internal_seams;
        auto make=[&](const std::string &shift_id,double shift,double suffix_shift=0.){auto candidate=plan;json contacts=outer;
          for(const auto &g:st.contacts)if(g.value("method","")=="real-down-oscillation")
            contacts.erase(std::remove_if(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==g.at("id");}),contacts.end());
          for(auto &c:contacts)for(const auto &[id,suffix]:seams)if(c.at("id")==id){double a=c.at("startMs"),b=c.at("endMs");
            if(strategy==1&&!suffix&&b-2*phase>a+8)c=clip(c,a,b-2*phase,false);
            if(!internal_seams.count(id)&&(id==shift_id||shift_id=="*")){a=c.at("startMs");b=c.at("endMs");double delta=shift_id=="*"&&suffix?suffix_shift:shift;if(suffix&&delta)record["originalSuffixReclips"]=record.value("originalSuffixReclips",0)+1;auto original=seam_originals.at(id);auto clipped=clip(original,suffix?a+delta:a,suffix?b:b+delta,false);clipped["id"]=c.at("id");clipped["pressSource"]=c.at("pressSource");c=std::move(clipped);}
          }
          for(auto c:st.contacts){
            if(shift_id=="*"&&c.value("method","")=="real-down-oscillation"&&c.contains("visitClockStartMs")){
              double delta=c.at("finger")=="L.index"?shift:suffix_shift;
              double clock=c.at("visitClockStartMs"),end=c.at("endMs"),start=c.at("startMs");json path=json::array();
              for(auto k:c.at("path")){double t=k.at("timeMs");if(t>=clock&&t>start&&t<end)k["timeMs"]=t+delta;path.push_back(k);}
              c["path"]=path;
            }
            if(c.at("id")==shift_id||(shift_id=="*"&&std::any_of(candidate_seams.begin(),candidate_seams.end(),[&](const auto &seam){return seam.first==c.at("id");}))){double a=c.at("startMs"),b=c.at("endMs");bool suffix=c.value("method","")=="oscillation-discrete-suffix";double delta=shift_id=="*"&&suffix?suffix_shift:shift;auto original=st.originals.count(c.at("id"))?st.originals.at(c.at("id")):c;auto clipped=clip(original,suffix?a+delta:a,suffix?b:b+delta,false);clipped["id"]=c.at("id");clipped["pressSource"]=c.at("pressSource");c=std::move(clipped);}contacts.push_back(c);}
          std::sort(contacts.begin(),contacts.end(),[](const json &a,const json &b){return a.at("startMs").template get<double>()<b.at("startMs").template get<double>();});
          json merged=json::array();for(const auto &c:contacts){bool joined=false;
            for(auto &prev:merged)if(!(strategy==1&&std::any_of(seams.begin(),seams.end(),[&](const auto &seam){return !seam.second&&prev.at("id")==seam.first;}))&&c.at("startMs").get<double>()<=hi+phase&&prev.at("endMs").get<double>()>=lo-phase&&base(c)&&prev.at("finger")==c.at("finger")&&c.at("pressSource").is_null()&&
              c.at("startMs").get<double>()>=prev.at("endMs").get<double>()-2*phase&&c.at("startMs").get<double>()-prev.at("endMs").get<double>()<=2*phase&&
              c.at("endMs").get<double>()>prev.at("endMs").get<double>()){
              if(auto scheduled=stitch(s,prev,c)){prev=std::move(*scheduled);joined=true;break;}}
            if(!joined)merged.push_back(c);
          }candidate["contacts"]=merged;return candidate;};auto candidate=make("",0);
        // A seam absorbed inside an episode has no physical up/down to shift.
        for(const auto &seam:candidate_seams){
          const auto &id=seam.first;const auto &suffix=seam.second;
          auto original=std::find_if(outer.begin(),outer.end(),[&](const json &c){return c.at("id")==id;});
          if(original==outer.end())continue;double t=original->at(suffix?"startMs":"endMs");
          for(const auto &c:candidate.at("contacts"))if(c.at("finger")==original->at("finger")&&c.at("startMs").get<double>()<t&&c.at("endMs").get<double>()>t)internal_seams.insert(id);
        }
        record["internalSeamsSkipped"]=internal_seams.size();
        auto r=replay_cached(candidate);record["proposals"]=record.at("proposals").get<int>()+1;if(!valid(candidate,r,{})||!exit_valid(candidate,r)){
          {json failures=json::array();for(const auto &e:r.at("issues"))if(failures.size()<6)failures.push_back(e);
          record["oscillationReplay"].push_back({{"mode",mode},{"issues",failures},{"preservesHits",contains(ledger(r,"judgmentHits","judgment"),ledger(old,"judgmentHits","judgment"))},{"preservesIssues",contains(issues(old),issues(r))},{"preservesPhysical",contains(ledger(r.at("timelineAudit"),"physicalInputConsumptions","source"),ledger(old.at("timelineAudit"),"physicalInputConsumptions","source"))},{"preservesRisks",contains(risks(old),risks(r))},{"preservesAmbiguities",contains(ambiguities(old),ambiguities(r))},{"preservesPeak",r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()},{"preservesExtraBoundary",preserves_extra_boundary(s,boundary,candidate,r,false)},{"extraBoundary",extra_boundary_comparison(s,boundary,candidate,r)},{"newOldHitRisks",[&]{json ids=json::array();for(const auto &id:risks(r))if(old_hits.count(id)&&!old_risks.count(id)&&ids.size()<6)ids.push_back(json::parse(id));return ids;}()},{"newRecoveredRisks",recovered_risks(r)},{"lostHits",[&]{json lost=json::array();auto now=ledger(r,"judgmentHits","judgment");for(const auto &h:old.at("judgmentHits"))if(!now.count(h.at("judgment").dump())&&lost.size()<6)lost.push_back(h);return lost;}()},{"constraints",constraints(r)}});}
          continue;}
        if(constraints(r)==0)cluster_deadline=started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
        auto nominal=ledger(r,"judgmentHits","judgment");bool robust=true;int checks=0;std::size_t tier=recovered_risks(r)?2:1;
        for(const auto &[id,suffix]:candidate_seams)for(double shift:endpoint_shifts(phase,false)){OuterNominalReplay outer_probe(shift!=0);if(expired()){record["phaseRejected"].push_back({{"mode",mode},{"constraints",constraints(r)},{"reason","deadline"}});robust=false;break;}auto v=make(id,shift);auto vr=replay_cached(v);++checks;if(recovered_risks(vr))tier=2;if(!valid(v,vr,nominal)||!exit_valid(v,vr)){record["phaseRejected"].push_back({{"mode",mode},{"constraints",constraints(r)},{"seam",id},{"suffix",suffix},{"shiftMs",shift},{"variantConstraints",constraints(vr)},{"lostNominalHits",[&]{json lost=json::array();auto hits=ledger(vr,"judgmentHits","judgment");for(const auto &id:nominal)if(!hits.count(id)&&lost.size()<4)lost.push_back(json::parse(id));return lost;}()},{"variantIssues",[&]{json es=json::array();for(const auto &e:vr.at("issues"))if(es.size()<4)es.push_back(e);return es;}()},{"oldHitT002",[&]{json ids=json::array();for(const auto &id:risks(vr))if(old_hits.count(id)&&!old_risks.count(id)&&ids.size()<4)ids.push_back(json::parse(id));return ids;}()}});robust=false;break;}}
        json phase_variants=json::array();
        if(robust)for(double a:endpoint_shifts(phase))for(double b:endpoint_shifts(phase)){OuterNominalReplay outer_probe(b!=0||a!=0);
          if(expired()){robust=false;break;}
          auto v=make("*",a,b);auto vr=replay_cached(v);++checks;if(recovered_risks(vr))tier=2;bool pass=valid(v,vr,nominal)&&exit_valid(v,vr);robust=robust&&pass;
          phase_variants.push_back({{"shiftsMs",{a,b}},{"passed",pass}});
        }
        // Once internal seams disappear, probe the real merged release
        // endpoints instead. Reclip from the original nominal merged paths.
        json release_variants=json::array();
        bool real_oscillation=std::any_of(st.contacts.begin(),st.contacts.end(),[](const json &c){return c.value("method","")=="real-down-oscillation";});
        if(robust&&real_oscillation)for(double a:endpoint_shifts(phase))for(double b:endpoint_shifts(phase)){OuterNominalReplay outer_probe(b!=0||a!=0);
          if(expired()){robust=false;break;}auto v=candidate;
          for(auto &c:v["contacts"])if(std::any_of(st.contacts.begin(),st.contacts.end(),[&](const json &g){return g.value("method","")=="real-down-oscillation"&&g.at("id")==c.at("id");}))
            c=clip(c,c.at("startMs"),c.at("endMs").get<double>()+(c.at("finger")=="L.index"?a:b),false);
          auto vr=replay_cached(v);++checks;bool pass=valid(v,vr,nominal)&&exit_valid(v,vr);robust&=pass;
          release_variants.push_back({{"shiftsMs",{a,b}},{"passed",pass}});
        }
        if(real_oscillation&&release_variants.size()!=endpoint_shifts(phase).size()*endpoint_shifts(phase).size())robust=false;
        if(real_oscillation)record["releasePhaseVariants"]=release_variants;
        if(!robust||phase_variants.size()!=endpoint_shifts(phase).size()*endpoint_shifts(phase).size()){record["phaseRejected"].push_back({{"mode",mode},{"constraints",constraints(r)},{"reason",expired()?"deadline":"phase-or-seam"},{"phaseVariants",phase_variants}});continue;}
        record["phaseVariants"]=phase_variants;
        double w=demands(s,candidate).at("cost").at("total");auto n=constraints(r);if(tier<best_tier||(tier==best_tier&&(n<best_n||(n==best_n&&w<best_w)))){candidate["report"]=r;best=std::move(candidate);best_n=n;best_w=w;best_tier=tier;record["acceptedMode"]=mode;record["riskTier"]=tier;record["newRecoveredRisks"]=recovered_risks(r);record["accepted"]=true;record["constraintsAfter"]=n;record["boundaryChecks"]=checks;if(n==0)return best;}
      }
    }if(best&&record.value("accepted",false)&&best_tier==1){
      plan=*best;old=plan.at("report");old_hits=ledger(old,"judgmentHits","judgment");old_risks=risks(old);
      best_tier=3;best_n=constraints(old);best_w=1e100;
    }
  }} }catch(const RepairDeadlineReached &){audit.push_back({{"accepted",false},{"proposals",0},{"skipReason","budget-exhausted"}});}
  return best;
}
}
