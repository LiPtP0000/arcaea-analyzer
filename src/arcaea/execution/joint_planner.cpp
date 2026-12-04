#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/source_windows.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <array>
#include <map>
#include <set>
#include <tuple>
#include <cmath>
#include <functional>

namespace arcaea::schedule {
namespace {
constexpr int maxTotalReplays = 160;
constexpr int maxRounds=3,maxClustersPerRound=16,beamWidth=12;
constexpr int maxBeamExpansions=1024,maxSurgicalReplays=12,maxBeamReplays=4;
using Point=judgment::Point;
using Keys=std::set<std::string>;
int hand(const json &c){return c.at("finger")=="L.index"?0:c.at("finger")=="R.index"?1:-1;}
const char *finger(int h){return h?"R.index":"L.index";}
std::size_t constraints(const json &r){return r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size();}
Keys ledger(const json &r,const char *field,const char *key){Keys k;for(const auto &v:r.at(field))k.insert(v.at(key).dump());return k;}
template<class T> bool includes(const T &a,const T &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
Point point(const json &c,double t){const auto &p=c.at("path");if(t<=p.front().at("timeMs").get<double>())return p.front().at("point").get<Point>();
  for(std::size_t i=1;i<p.size();++i)if(t<=p[i].at("timeMs").get<double>()){
    double a=p[i-1].at("timeMs"),b=p[i].at("timeMs"),f=b>a?(t-a)/(b-a):0;
    auto x=p[i-1].at("point").get<Point>(),y=p[i].at("point").get<Point>();return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};}
  return p.back().at("point").get<Point>();
}
json clip(json c,double lo,double hi){json p=json::array({{{"timeMs",lo},{"point",point(c,lo)}}});
  for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)p.push_back(k);
  p.push_back({{"timeMs",hi},{"point",point(c,hi)}});c["path"]=p;c["startMs"]=lo;c["endMs"]=hi;return c;
}
// Intended responsibilities exclude erroneous incidental Arc judgments. A pure
// wrong-hand declared control retains its duty so the beam can swap its hand.
std::vector<std::size_t> intended_duties(const judgment::Source &s,const json &c,const json &r){
  Keys declared,ids,e007;
  for(const auto &id:c.value("sources",json::array()))declared.insert(id.get<std::string>());
  auto declared_allowed=[&](const judgment::Object &o){
    // This is proposal ownership only. Preserve a named Tool constructor's
    // responsibility; its actual exemption still needs independent replay.
    if(arc_hand_allowed(o,c.at("finger")))return true;
    bool observed=false;for(const auto &h:r.at("judgmentHits"))if(h.at("source")==o.id&&h.at("contact")==c.at("id")){
      observed=true;if(arc_hand_allowed_at(o,c.at("finger"),h.value("nativeColorReleased",false)))return true;
    }
    return !observed&&arc_hand_candidate_allowed(s,o,c.at("finger"),std::clamp(o.time,c.at("startMs").get<double>(),c.at("endMs").get<double>()));
  };
  bool legal=false;
  for(const auto &o:s.objects)if(declared.count(o.id)&&o.kind=="arc"&&declared_allowed(o))legal=true;
  for(const auto &e:r.at("issues"))if(e.at("rule")=="E007"){
    bool matches=e.value("contact",json(nullptr))==c.at("id");
    for(const auto &id:e.value("sources",json::array()))if(id==c.at("id"))matches=true;
    if(matches)for(const auto &id:e.value("sources",json::array()))e007.insert(id.get<std::string>());
  }
  for(const auto &o:s.objects)if(declared.count(o.id)&&!(legal&&o.kind=="arc"&&!declared_allowed(o)))ids.insert(o.id);
  for(const auto &h:r.at("timelineAudit").at("physicalInputConsumptions"))if(h.contains("contact")&&h.at("contact")==c.at("id"))ids.insert(h.at("source").get<std::string>());
  for(const auto &h:r.at("judgmentHits"))if(h.contains("contact")&&h.at("contact")==c.at("id")){
    auto found=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==h.at("source");});
    if(found==s.objects.end())continue;const auto &o=*found;
    bool intended_wrong=!legal&&declared.count(o.id);
    if(o.kind!="arc"||arc_hand_allowed_at(o,c.at("finger"),h.value("nativeColorReleased",false))||intended_wrong){
      if(o.kind!="arc"||!e007.count(o.id)||declared.count(o.id))ids.insert(o.id);
    }
  }
  std::vector<std::size_t> out;for(std::size_t i=0;i<s.objects.size();++i)if(ids.count(s.objects[i].id))out.push_back(i);return out;
}
// Proposal eligibility follows every known visit, rather than a whole-Source
// color waiver. The final replay separately decides its real release bit.
bool candidate_duties_hand(const judgment::Source &s,const json &c,const json &report,
    const std::vector<std::size_t> &duties,const std::string &finger){
  const double a=c.at("startMs"),b=c.at("endMs");if(a>b)return false;
  for(auto oi:duties){const auto &o=s.objects[oi];if(arc_hand_allowed(o,finger))continue;
    bool observed=false;
    for(const auto &h:report.at("judgmentHits"))if(h.at("source")==o.id&&h.at("contact")==c.at("id")){
      observed=true;if(!arc_hand_candidate_allowed(s,o,finger,std::clamp(h.at("timeMs").get<double>(),a,b)))return false;
    }
    if(!observed)for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(w[1]>=a&&w[0]<=b){
      observed=true;if(!arc_hand_candidate_allowed(s,o,finger,std::clamp(s.ticks[ti].time,std::max(a,w[0]),std::min(b,w[1]))))return false;
    }
    if(!observed&&!arc_hand_candidate_allowed(s,o,finger,std::clamp(o.time,a,b)))return false;
  }
  return true;
}
// Add an offset to the original trajectory; retain exterior knots and press dwell.
std::optional<json> trapezoid_offset_bump(const json &c,double t_lo,double t_hi,Point offset,double phase,bool endpoints=false){
  const double begin=c.at("startMs").get<double>()+(c.at("pressSource").is_null()?0:8),end=c.at("endMs");
  t_lo=std::max(t_lo,begin);t_hi=std::min(t_hi,end);
  if(t_hi<t_lo)return {};
  const double mag=std::hypot(offset[0],offset[1]);
  const double ramp=std::min(120.,std::max(2.0*phase,std::ceil(mag*1000.0/(0.85*route_peak_speed_trigger()))));
  const double a=std::max(begin,t_lo-ramp),b=std::min(end,t_hi+ramp);
  // Never introduce a jump at a clipped ramp or move a protected down dwell.
  const bool entry=endpoints&&c.at("pressSource").is_null()&&t_lo==begin,terminal=endpoints&&t_hi==end;
  if((a>=t_lo&&!entry)||(b<=t_hi&&!terminal)||mag==0)return {};
  std::set<double> times{a,t_lo,t_hi,b};
  for(const auto &k:c.at("path"))times.insert(k.at("timeMs").get<double>());
  for(double t=a+4;t<b;t+=4)times.insert(t);
  json path=json::array();
  for(double t:times){auto q=point(c,t);double w=0;
    if((t>a||(entry&&t==a))&&(t<b||(terminal&&t==b)))w=t<t_lo?(t-a)/(t_lo-a):t>t_hi?(b-t)/(b-t_hi):1.;
    path.push_back({{"timeMs",t},{"point",Point{q[0]+w*offset[0],q[1]+w*offset[1]}}});
  }
  auto v=c;v["path"]=std::move(path);return v;
}
// Used by both ordinary and stitched beam paths, including gray geometry.
int wrong_hand_geometry(const judgment::Source &s,const json &c){
  int count=0;for(auto oi:s.arc_objects){const auto &o=s.objects[oi];
    if(o.auxiliary||arc_hand_allowed(o,c.at("finger")))continue;
    double lo=std::max(c.at("startMs").get<double>(),o.time),hi=std::min(c.at("endMs").get<double>(),o.end);if(lo>hi)continue;
    auto touches=[&](double t){return !arc_hand_candidate_allowed(s,o,c.at("finger"),t)&&s.present(o,t)&&s.accepts(o,point(c,t),t);};
    bool hit=touches(lo)||touches(hi);for(double t=lo+15;!hit&&t<hi;t+=15)hit=touches(t);
    count+=hit;
  }return count;
}
struct JointWindowState {
  std::array<int,2> active{{-1,-1}},colorOwner{{-1,-1}};
  std::array<double,2> cooldownUntil{{0,0}};
  std::array<bool,2> protectionToken{{false,false}};
  unsigned holdStartedMask=0;
  double futureDutyReservation=0;
  std::string key()const{return json::array({active,colorOwner,cooldownUntil,protectionToken,holdStartedMask,std::round(futureDutyReservation)}).dump();}
};
JointWindowState dye_state(const json &plan,const json &r,double at){
  JointWindowState st;std::map<std::string,int> hands;
  for(const auto &c:plan.at("contacts"))hands[c.at("id")]=hand(c);
  double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  for(const auto &e:r.at("timelineAudit").at("dye")){double t=e.at("timeMs");if(t>at)continue;
    int color=e.at("color");if(color<0||color>1)continue;std::string k=e.at("kind");
    if(k=="acquire"){auto it=hands.find(e.at("contact"));st.colorOwner[color]=it==hands.end()?-1:it->second;}
    if(k=="group-protection")st.protectionToken[color]=true;
    if(k=="protected-up"){st.protectionToken[color]=false;st.colorOwner[color]=-1;}
    if(k=="proximity-release")st.colorOwner[color]=-1;
    if(k=="cooldown-start"){st.colorOwner[color]=-1;st.cooldownUntil[color]=t+cooldown;}
    if(k=="group-cooldown-clear")st.cooldownUntil[color]=t;
  }return st;
}
bool conserved(const JointWindowState &a,const JointWindowState &b,const std::set<int> &out,double hi){
  for(int c:out)if((a.colorOwner[c]>=0&&(required_arc_hand(c).empty()||std::string(1,finger(a.colorOwner[c])[0])==required_arc_hand(c))&&a.colorOwner[c]!=b.colorOwner[c])||
      (a.protectionToken[c]&&!b.protectionToken[c])||std::max(hi,b.cooldownUntil[c])>std::max(hi,a.cooldownUntil[c])+1e-6)return false;
  return true;
}
Keys risks(const json &r){Keys out;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment").dump());return out;}
int missing(const json &r){int n=0;for(const auto &e:r.at("issues"))if(e.at("rule")=="E001"||e.at("rule")=="E006")++n;return n;}
bool monotone(const json &old,const json &r,const Keys &hits,bool strict){
  return includes(ledger(r,"judgmentHits","judgment"),hits)&&
    includes(ledger(r.at("timelineAudit"),"physicalInputConsumptions","source"),ledger(old.at("timelineAudit"),"physicalInputConsumptions","source"))&&
    includes(stable_rule_events(old),stable_rule_events(r))&&
    includes(stable_event_rows(old.at("timelineAudit").at("ambiguities")),stable_event_rows(r.at("timelineAudit").at("ambiguities")))&&
    r.at("sourceIssues")==old.at("sourceIssues")&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&(!strict||constraints(r)<constraints(old));
}
struct ContactPatch {
  std::vector<std::pair<std::size_t, json>> replace;
  std::vector<std::size_t> erase;
  std::vector<json> append;
  std::string action;
  double work = 0;
};
json materialize(const json &base_contacts,const ContactPatch &patch){
  json contacts=json::array();
  for(std::size_t i=0;i<base_contacts.size();++i){
    if(std::find(patch.erase.begin(),patch.erase.end(),i)!=patch.erase.end())continue;
    auto edit=std::find_if(patch.replace.begin(),patch.replace.end(),[&](const auto &v){return v.first==i;});
    if(edit==patch.replace.end())contacts.push_back(base_contacts[i]);
    else{
      auto c=edit->second;const auto &before=base_contacts[i];
      if(before.contains("sourceWindowExclusive")&&c.value("sourceWindowExclusive",json(nullptr))==before.at("sourceWindowExclusive")&&
          (c.at("path")!=before.at("path")||c.at("startMs")!=before.at("startMs")||c.at("endMs")!=before.at("endMs")))c.erase("sourceWindowExclusive");
      contacts.push_back(std::move(c));
    }
  }
  for(const auto &c:patch.append)contacts.push_back(c);
  return contacts;
}
using PatchKey=std::vector<std::size_t>;
PatchKey patch_key(const ContactPatch &patch){
  PatchKey key{patch.replace.size(),patch.erase.size(),patch.append.size()};
  for(const auto &[i,c]:patch.replace){key.push_back(i);key.push_back(std::hash<json>{}(c));}
  key.insert(key.end(),patch.erase.begin(),patch.erase.end());
  for(const auto &c:patch.append)key.push_back(std::hash<json>{}(c));
  return key;
}
bool same_patch(const ContactPatch &a,const ContactPatch &b){
  return a.replace==b.replace&&a.erase==b.erase&&a.append==b.append;
}
void normalize(ContactPatch &patch){
  std::sort(patch.replace.begin(),patch.replace.end(),[](const auto &a,const auto &b){return a.first<b.first;});
  std::sort(patch.erase.begin(),patch.erase.end());
}
// Two separate Sky inputs coincide with the two colored Arc heads. If one
// index already covers its side by carrying an unrelated earlier episode over
// a Source-empty gap, give that index a real up/down and keep both hands on
// their respective paths. The incoming press and all prior duties survive.
std::optional<ContactPatch> paired_head_presses(const judgment::Source &s,const json &plan,const json &issue,
    double &begin,double &group_end,std::set<int> &colors){
  const auto &old=plan.at("report"),&cs=plan.at("contacts");
  const auto missing=issue.at("sources").front();
  const auto first=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==missing;});
  if(first==s.objects.end()||first->kind!="sky")return {};
  const double t=first->time;
  auto source=[&](const json &id)->const judgment::Object*{
    auto i=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
    return i==s.objects.end()?nullptr:&*i;
  };
  auto owns=[&](const json &c,const judgment::Object &o){
    for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("source")==o.id)return true;
    return false;
  };
  for(const auto &row:old.at("timelineAudit").at("physicalInputConsumptions")){
    if(row.at("timeMs")!=t)continue;
    auto other=source(row.at("source"));if(!other||other->kind!="sky"||other->time!=t||other->point==first->point)continue;
    std::array<const judgment::Object*,2> heads{};
    for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];
      if(arc.auxiliary||arc.time!=t||arc.end<=t||arc.arc.color<0||arc.arc.color>1)continue;
      for(int i=0;i<2;++i)if(s.target(arc,t)==(i?other->point:first->point))heads[i]=&arc;
    }
    if(!heads[0]||!heads[1]||heads[0]->arc.color==heads[1]->arc.color)continue;
    auto actor=std::find_if(cs.begin(),cs.end(),[&](const auto &c){return c.at("id")==row.at("contact");});
    if(actor==cs.end()||hand(*actor)<0||actor->at("startMs")!=t||actor->at("pressSource")!=other->id||
       !arc_hand_allowed(*heads[0],actor->at("finger"))||!owns(*actor,*heads[0]))continue;
    json moved=*actor;
    bool joined=false;
    for(auto &k:moved["path"]){double u=k.at("timeMs");if(u>heads[0]->end)break;
      auto target=s.target(*heads[0],u);
      if(k.at("point")==target){joined=true;break;}
      k["point"]=target;
    }
    if(!joined)continue;
    moved["pressSource"]=first->id;for(auto &id:moved["sources"])if(id==other->id)id=first->id;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];
      if(hand(c)<0||hand(c)==hand(*actor)||c.at("startMs").get<double>()>=t||c.at("endMs").get<double>()<=t||
         !arc_hand_allowed(*heads[1],c.at("finger"))||!owns(c,*heads[1])||point(c,t)!=other->point)continue;
      json earlier=json::array(),later=json::array({other->id});
      double end=c.at("startMs");bool split=true;
      for(const auto &id:c.at("sources")){auto o=source(id);if(!o){split=false;break;}
        if(o->end<t){earlier.push_back(id);end=std::max(end,o->end);}
        else if(o->time>=t)later.push_back(id);
        else{split=false;break;}
      }
      if(!split||end<=c.at("startMs").get<double>()||end>=t)continue;
      auto prefix=clip(c,c.at("startMs"),end),suffix=clip(c,t,c.at("endMs"));
      prefix["sources"]=std::move(earlier);suffix["sources"]=std::move(later);suffix["pressSource"]=other->id;
      std::string id="paired-head-"+other->id;
      while(std::any_of(cs.begin(),cs.end(),[&](const auto &v){return v.at("id")==id;}))id+="-next";
      suffix["id"]=id;suffix.erase("sourceWindowExclusive");
      begin=end;group_end=t;
      for(const auto &g:s.color_groups)for(auto head:heads){
        auto oi=std::size_t(head-s.objects.data());
        if(std::find(g.members.begin(),g.members.end(),oi)!=g.members.end()){
          group_end=std::max(group_end,g.end);colors.insert(g.color);
        }
      }
      return ContactPatch{{{i,std::move(prefix)},{std::size_t(actor-cs.begin()),std::move(moved)}},{},{std::move(suffix)},"paired-head-repress"};
    }
  }
  return {};
}
struct Node {
  JointWindowState state;
  std::vector<std::pair<std::size_t,json>> edits;
  std::vector<std::size_t> erased;
  const json *contact(const json &base,int index)const{
    if(index<0||std::find(erased.begin(),erased.end(),std::size_t(index))!=erased.end())return nullptr;
    for(const auto &[i,c]:edits)if(i==std::size_t(index))return &c;
    return &base[std::size_t(index)];
  }
  void set(std::size_t index,const json &value){
    for(auto &[i,c]:edits)if(i==index){c=value;return;}
    edits.emplace_back(index,value);
  }
  std::array<double,2> end{{-1e30,-1e30}};
  std::array<Point,2> last{};
  int violations=0;
  double excess=0,work=0;
  auto rank()const{return std::tuple{violations,excess,work+state.futureDutyReservation};}
};
}
std::optional<json> plan_joint_conflict_windows(const judgment::Source &s,const json &input,json &audit,bool coarse_e007_only){
  json plan=input;bool changed=false;
  const int replay_limit=coarse_e007_only?12:maxTotalReplays;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const bool mirror=source_search_mirror(s);
  auto frame=[&](Point p){auto x=static_cast<long long>(std::nearbyint(p[0]*1e9));p[0]=double(mirror?1000000000LL-x:x)/1e9;return p;};
  json actions=json::object(),cleared=json::object();json records=json::array();int totalExpansions=0,totalReplays=0,accepted=0,escalations=0,clusterCount=0;
  auto boundary=freeze_extra_boundary(s,plan,coarse_e007_only);
  auto finish=[&]{audit={{"budgetCapReached",totalReplays>=replay_limit},{"clusters",clusterCount},{"tierEscalations",escalations},{"beamExpansions",totalExpansions},{"finalistReplays",totalReplays},{"acceptedActions",accepted},{"constraintsBefore",constraints(input.at("report"))},{"constraintsAfter",constraints(plan.at("report"))},{"windows",records},{"acceptedByAction",actions},{"clearedByAction",cleared}};};
  if(!boundary.supported){records.push_back({{"skipReason","boundary-unsupported"}});finish();return {};}
  try {for(int round=0;round<maxRounds&&totalReplays<replay_limit;++round){bool progress=false;std::set<std::pair<long long,long long>> seen_windows;
    std::vector<double> events;const auto initial=plan.at("report");
    for(const auto &e:initial.at("issues")){std::string r=e.at("rule");if(r=="E007"||(!coarse_e007_only&&(r=="E006"||r=="E001"||r=="T003"||r=="J006"||r=="J007")))events.push_back(e.value("startMs",e.value("timeMs",0.)));}
    if(!coarse_e007_only)for(const auto &e:initial.at("timelineAudit").at("ambiguities"))events.push_back(e.at("timeMs"));
    std::sort(events.begin(),events.end());std::vector<std::pair<double,double>> clusters;
    for(double t:events){if(clusters.empty()||t-clusters.back().second>600)clusters.emplace_back(t,t);else clusters.back().second=t;}
    clusterCount+=int(clusters.size());
    for(int ci=0;ci<std::min(maxClustersPerRound,int(clusters.size()))&&totalReplays<replay_limit;++ci){repair_checkpoint();auto cl=clusters[ci].first,ch=clusters[ci].second;
      for(int tier=0;tier<3&&totalReplays<replay_limit;++tier){if(tier)++escalations;
        const auto old=plan.at("report");const double maxSpan=std::array<double,3>{2400,4800,10500}[tier];
        double lo=cl-120,hi=ch+120;
        for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&e.value("startMs",0.)>=cl&&e.value("startMs",0.)<=ch){
          for(const auto &id:e.value("sources",json::array()))for(auto oi:s.arc_objects)if(s.objects[oi].id==id)
            for(const auto &d:old.at("timelineAudit").at("dye")){double t=d.at("timeMs");std::string k=d.at("kind");
              if(d.at("color")==s.objects[oi].arc.color&&t<=cl&&cl-t<=2500&&(k=="acquire"||k=="cooldown-start"||k=="proximity-release"||k=="protected-up")&&hi-(t-120)<=maxSpan)lo=std::min(lo,t-120);}
        }
        // A paired repress can change protection until both downstream Arc
        // groups close. Validate their actual exit state, including cooldown.
        std::vector<ContactPatch> head_presses;
        std::set<int> paired_colors;
        if(!coarse_e007_only)for(const auto &e:old.at("issues"))if(e.at("rule")=="E001"){
          double t=e.at("startMs");if(t<cl||t>ch)continue;
          double begin=t,end=t;std::set<int> colors;
          auto patch=paired_head_presses(s,plan,e,begin,end,colors);if(!patch)continue;
          double a=std::min(lo,begin-phase),b=std::max(hi,end+phase);
          if(b-a>maxSpan)continue;
          lo=a;hi=b;paired_colors.insert(colors.begin(),colors.end());head_presses.push_back(std::move(*patch));
        }
        double first=1e30,last=-1e30;for(const auto &c:plan.at("contacts")){first=std::min(first,c.at("startMs").get<double>());last=std::max(last,c.at("endMs").get<double>());}
        lo=std::max(lo,first);hi=std::min(hi,last);
        if(hi-lo>maxSpan||hi<=lo)continue;
        for(double radius:{3*phase,phase}){double a=lo,b=hi;
          for(const auto &t:s.ticks){if(std::abs(t.time-lo)<=radius)a=std::min(a,t.time-radius-1e-6);if(std::abs(t.time-hi)<=radius)b=std::max(b,t.time+radius+1e-6);}
          a=std::max(a,first);b=std::min(b,last);
          if(lo-a<=radius&&b-hi<=radius&&b-a<=maxSpan){lo=a;hi=b;break;}
        }
        if(!seen_windows.emplace(std::llround(lo*1e3),std::llround(hi*1e3)).second)continue;
        auto entering=dye_state(plan,old,lo),exiting=dye_state(plan,old,hi);std::set<int> outgoing=paired_colors;
        for(const auto &h:old.at("judgmentHits"))if(h.at("timeMs").get<double>()>=hi&&h.at("timeMs").get<double>()<=hi+1000)
          for(auto oi:s.arc_objects)if(s.objects[oi].id==h.at("source")&&s.objects[oi].arc.color>=0&&s.objects[oi].arc.color<2)outgoing.insert(s.objects[oi].arc.color);
        std::vector<std::size_t> contacts;for(std::size_t i=0;i<plan.at("contacts").size();++i){const auto &c=plan.at("contacts")[i];if(hand(c)>=0&&c.at("endMs").get<double>()>lo&&c.at("startMs").get<double>()<hi)contacts.push_back(i);}
        std::stable_sort(contacts.begin(),contacts.end(),[&](std::size_t a,std::size_t b){const auto &x=plan.at("contacts")[a],&y=plan.at("contacts")[b];return std::tuple{x.at("startMs").get<double>(),x.at("endMs").get<double>(),hand(x)^int(mirror),frame(point(x,x.at("startMs")))[0]}<std::tuple{y.at("startMs").get<double>(),y.at("endMs").get<double>(),hand(y)^int(mirror),frame(point(y,y.at("startMs")))[0]};});
        if(contacts.size()>48){
          auto distance=[&](std::size_t i){const auto &c=plan.at("contacts")[i];return std::max({0.,cl-c.at("endMs").get<double>(),c.at("startMs").get<double>()-ch});};
          std::stable_sort(contacts.begin(),contacts.end(),[&](auto a,auto b){return std::tuple{distance(a),a}<std::tuple{distance(b),b};});
          contacts.resize(48);
          // The beam consumes a chronological calendar after nearest selection.
          std::stable_sort(contacts.begin(),contacts.end(),[&](std::size_t a,std::size_t b){const auto &x=plan.at("contacts")[a],&y=plan.at("contacts")[b];return std::tuple{x.at("startMs").get<double>(),x.at("endMs").get<double>(),a}<std::tuple{y.at("startMs").get<double>(),y.at("endMs").get<double>(),b};});
        }
        std::vector<ContactPatch> surgical;
        std::map<std::string,int> actionCounts;
        std::map<std::pair<std::string,int>,int> handActionCounts;
        std::set<PatchKey> patchKeys;
        auto add_patch=[&](ContactPatch patch){
          if(coarse_e007_only&&patch.action!="source-window-exclusive"&&patch.action!="exclusive-offset"&&patch.action!="grazing-trapezoid-bump"&&patch.action!="crossing-avoidance-bump"&&patch.action!="post-gray-age-reset"&&patch.action!="gray-continuation-role-exchange")return;
          normalize(patch);
          int patchHand=patch.replace.empty()?(patch.append.empty()?-1:hand(patch.append.front())):hand(patch.replace.front().second);
          auto handKey=std::make_pair(patch.action,patchHand);
          if(patch.action=="joint-synchronized-entry"){
            // A reshaped trajectory no longer certifies a rigid Source translation.
            for(auto &[i,c]:patch.replace)c.erase("sourceWindowExclusive");
            for(auto &c:patch.append)c.erase("sourceWindowExclusive");
          }
          if(!patchKeys.insert(patch_key(patch)).second&&std::any_of(surgical.begin(),surgical.end(),[&](const auto &v){return same_patch(v,patch);}))return;
          // Keep bounded slots for either hand as new candidates arrive.
          if(actionCounts[patch.action]>=12){
            auto worst=surgical.end();
            for(auto it=surgical.begin();it!=surgical.end();++it)if(it->action==patch.action){
              int h=it->replace.empty()?hand(it->append.front()):hand(it->replace.front().second);
              bool reserve=handActionCounts[handKey]<6&&handActionCounts[{patch.action,h}]>6;
              if(h!=patchHand&&!reserve)continue;
              if(worst==surgical.end()||it->work>worst->work)worst=it;
            }
            if(worst==surgical.end())return;
            int h=worst->replace.empty()?hand(worst->append.front()):hand(worst->replace.front().second);
            if(h==patchHand&&patch.work>=worst->work)return;
            --handActionCounts[{patch.action,h}];++handActionCounts[handKey];*worst=std::move(patch);return;
          }
          if(surgical.size()>=144)return;
          ++actionCounts[patch.action];++handActionCounts[handKey];surgical.push_back(std::move(patch));
        };
        auto propose=[&](std::size_t i,const json &v,const char *action){if(v!=plan.at("contacts")[i])add_patch({{{i,v}},{},{},action});};
        // Retain every relevant wrong-color acquisition in the cooldown
        // lookback, rather than only the latest (possibly already legal) one.
        const bool residual_window=constraints(old)<=3;
        for(auto &patch:head_presses)add_patch(std::move(patch));
        // A legal-hand discrete down can accidentally acquire the previous
        // Arc at its group endpoint and start a new cooldown on its up.
        // Re-center only that short, otherwise discrete-only input; preserve
        // its real down/up clocks and let the normal replay gates decide.
        if(residual_window&&!coarse_e007_only)for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"){
          double tick=e.value("startMs",0.);if(tick<cl||tick>ch)continue;
          for(const auto &id:e.value("sources",json::array()))for(auto oi:s.arc_objects)if(s.objects[oi].id==id)
            for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("color")==s.objects[oi].arc.color&&d.at("timeMs").get<double>()<=tick&&tick-d.at("timeMs").get<double>()<=2500)
              for(auto index:contacts){const auto &c=plan.at("contacts")[index];
                if(c.at("id")!=d.at("contact")||c.at("pressSource").is_null()||c.at("endMs").get<double>()-c.at("startMs").get<double>()>8+phase)continue;
                auto duties=intended_duties(s,c,old);
                for(auto di:duties){const auto &press=s.objects[di];
                  if((press.kind!="tap"&&press.kind!="sky")||press.id!=c.at("pressSource")||duties.size()!=1)continue;
                  auto centered=c;for(auto &k:centered["path"])k["point"]=press.point;
                  centered.erase("sourceWindowExclusive");propose(index,centered,"causal-press-center");
                }
              }
        }
        json causal_errors=json::array();
        if(residual_window)for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"){
          double tick=e.value("startMs",0.);if(tick<cl||tick>ch)continue;
          for(const auto &id:e.value("sources",json::array()))for(auto oi:s.arc_objects)if(s.objects[oi].id==id)
            for(const auto &d:old.at("timelineAudit").at("dye")){
              double at=d.at("timeMs");
              if(d.at("kind")!="acquire"||d.at("color")!=s.objects[oi].arc.color||at>tick||tick-at>2500)continue;
              for(const auto &c:plan.at("contacts"))if(c.at("id")==d.at("contact")&&!arc_hand_allowed(s.objects[oi],c.at("finger"))){
                causal_errors.push_back({{"rule","E007"},{"subtype","wrong-hand-acquisition"},{"startMs",at},
                  {"causalEventMs",tick},{"color",d.at("color")},{"contact",d.at("contact")},{"sources",{d.at("source"),d.at("contact")}}});
              }
            }
        }
        std::vector<const json*> errors;
        for(const auto &e:old.at("issues"))if(!coarse_e007_only||e.at("rule")=="E007")errors.push_back(&e);
        if(!coarse_e007_only)for(const auto &e:old.at("timelineAudit").at("ambiguities"))errors.push_back(&e);
        for(const auto &e:causal_errors)errors.push_back(&e);
        auto overlaps_error=[&](const json &c,double a,double b){
          for(const auto *e:errors){double t=e->value("timeMs",e->value("startMs",0.));
            if(t>=a&&t<=b&&t>=c.at("startMs").get<double>()&&t<=c.at("endMs").get<double>())return true;
          }return false;
        };
        auto implicated=[&](const json &c){
          if(overlaps_error(c,lo,hi))return true;
          for(const auto *e:errors){double t=e->value("timeMs",e->value("startMs",0.));if(t<lo||t>hi)continue;
            if(e->value("contact",json(nullptr))==c.at("id"))return true;
            for(const auto &id:e->value("contacts",json::array()))if(id==c.at("id"))return true;
          }return false;
        };
        // A judgment can be wrong while both colors are temporarily released,
        // so there need not be an acquire row at the offending judgment clock.
        // Anchor repairs to the authored overlap as well as to the dye history.
        const auto &base_contacts=plan.at("contacts");
        bool ambiguous_window=false;
        for(const auto &e:old.at("timelineAudit").at("ambiguities")){double at=e.at("timeMs");ambiguous_window|=at>=cl&&at<=ch;}
        json repair_errors=old.at("issues");for(const auto &e:causal_errors)repair_errors.push_back(e);
        for(const auto &error:repair_errors){
          const std::string rule=error.at("rule");
          const double event=error.value("causalEventMs",error.value("timeMs",error.value("startMs",0.)));
          if(!residual_window||ambiguous_window||(rule!="E007"&&rule!="E006")||event<cl||event>ch)continue;
          for(auto oi:s.arc_objects){const auto &bad=s.objects[oi];
            bool named=false;for(const auto &id:error.value("sources",json::array()))named|=id==bad.id;
            if(!named||bad.auxiliary)continue;
            for(auto wi:contacts){const auto &c=base_contacts[wi];
              bool involved=false;for(const auto &id:error.value("sources",json::array()))involved|=id==c.at("id");
              if(rule=="E006")for(const auto &d:old.at("timelineAudit").at("dye"))
                if(d.at("color")==bad.arc.color&&d.value("contact",json(nullptr))==c.at("id")&&
                    d.at("timeMs").get<double>()<=event&&event-d.at("timeMs").get<double>()<=2500)involved=true;
              if(!involved||arc_hand_allowed(bad,c.at("finger")))continue;
              const double start=c.at("startMs"),end=c.at("endMs");
              const auto duties=intended_duties(s,c,old);
              // Keep all legitimate earlier and later duties. A short lift can
              // end exactly at an own-color group endpoint without cooldown.
              double before=start+(c.at("pressSource").is_null()?1.:8.),after=end;
              for(const auto &hit:old.at("judgmentHits"))if(hit.value("contact",json(nullptr))==c.at("id")){
                bool legal=false;for(auto di:duties)if(s.objects[di].id==hit.at("source"))
                  legal=s.objects[di].kind!="arc"||arc_hand_allowed(s.objects[di],c.at("finger"));
                if(!legal)continue;
                double at=hit.at("timeMs");if(at<bad.time)before=std::max(before,at);else after=std::min(after,at);
              }
              bool tight_endpoint=false;
              std::vector<double> cuts{bad.time-1,bad.time-phase};
              for(auto di:duties){const auto &own=s.objects[di];
                if(own.kind=="arc"&&own.end<=bad.time&&bad.time-own.end<=2*phase){tight_endpoint=true;cuts.push_back(own.end);}
              }
              for(double cut:cuts)if((tight_endpoint||rule=="E006"||error.contains("causalEventMs"))&&cut>=before&&cut>start+8&&cut<end){
                if(after==end)propose(wi,clip(c,start,cut),"causal-clean-release");
                else for(double resume:{bad.time+2*phase,after-phase,bad.end+1})if(resume>cut+1&&resume<=after&&resume<end){
                  auto suffix=clip(c,resume,end);suffix["pressSource"]=nullptr;suffix.erase("sourceWindowExclusive");
                  suffix["id"]=c.at("id").get<std::string>()+".clean-transfer-"+std::to_string(cut)+"-"+std::to_string(resume);
                  add_patch({{{wi,clip(c,start,cut)}},{},{suffix},"causal-clean-release",resume-cut});
                }
              }
              // Depart in the direction in which the two authored paths
              // separate. Use the canonical frame for ties and reflection.
              for(auto di:duties){const auto &own=s.objects[di];
                if(own.kind!="arc"||!arc_hand_allowed(own,c.at("finger"))||own.end<bad.time||own.time>event)continue;
                if(!tight_endpoint&&std::abs(own.time-bad.time)>phase&&rule!="E006"&&!error.contains("causalEventMs"))continue;
                double onset=std::max(own.time,bad.time),until=std::min({own.end,bad.end,std::max(event+3*phase,onset+6*phase)});
                if(until<=onset)continue;
                auto a=frame(s.target(own,std::min(own.end,onset+3*phase)));
                auto b=frame(s.target(bad,std::min(bad.end,onset+3*phase)));
                for(int axis:{0,1}){
                  if(std::abs(a[axis]-b[axis])<1e-7)continue;
                  const double radius=(axis==0?1.9:2.5)/8.5;
                  for(double fraction:{.65,.8,.98,1.015}){
                    Point offset{};offset[axis]=(a[axis]<b[axis]?-1.:1.)*radius*fraction;
                    if(mirror&&axis==0)offset[0]=-offset[0];
                    // A routed approach may still be between two legal
                    // duties at the new head. Rebuild its entry from the last
                    // scored duty, instead of translating that delayed point.
                    auto ownHead=frame(s.target(own,onset)),routedHead=frame(point(c,onset));
                    double shoulder=std::max({start+(c.at("pressSource").is_null()?0.:8.),before,onset-4*phase});
                    double tail=std::min(end,until+2*phase);
                    if(std::abs(ownHead[axis]-routedHead[axis])>.1*radius&&onset-shoulder>=8&&tail>=until){
                      std::set<double> times{shoulder,onset,until,tail};
                      for(const auto &k:c.at("path"))times.insert(k.at("timeMs").get<double>());
                      for(double at=shoulder+4;at<tail;at+=4)times.insert(at);
                      Point delta{};delta[axis]=(a[axis]<b[axis]?-1.:1.)*radius*fraction;
                      if(mirror&&axis==0)delta[0]=-delta[0];
                      auto entry=s.target(own,onset),exit=s.target(own,until),firstPoint=point(c,shoulder),lastPoint=point(c,tail);
                      for(int k=0;k<2;++k){entry[k]+=delta[k];exit[k]+=delta[k];}
                      json path=json::array();
                      for(double at:times){auto q=point(c,at);
                        if(at>shoulder&&at<onset){double w=(at-shoulder)/(onset-shoulder);for(int k=0;k<2;++k)q[k]=firstPoint[k]+w*(entry[k]-firstPoint[k]);}
                        else if(at>=onset&&at<=until){q=s.target(own,at);for(int k=0;k<2;++k)q[k]+=delta[k];}
                        else if(at>until&&at<tail){double w=(at-until)/(tail-until);for(int k=0;k<2;++k)q[k]=exit[k]+w*(lastPoint[k]-exit[k]);}
                        path.push_back({{"timeMs",at},{"point",q}});
                      }
                      auto rebuilt=c;rebuilt["path"]=std::move(path);add_patch({{{wi,std::move(rebuilt)}},{},{},"causal-source-entry",fraction});
                    }
                    auto moved=trapezoid_offset_bump(c,onset,until,offset,phase,true);if(!moved)continue;
                    ContactPatch patch{{{wi,*moved}},{},{},"causal-directional-entry",fraction};add_patch(patch);
                    for(auto pi:contacts){const auto &peer=base_contacts[pi];if(hand(peer)==hand(c)||!arc_hand_allowed(bad,peer.at("finger")))continue;
                      bool duty=false;for(auto id:intended_duties(s,peer,old))duty|=id==oi;if(!duty)continue;
                      Point opposite{-offset[0],-offset[1]};
                      if(auto paired=trapezoid_offset_bump(peer,onset,until,opposite,phase,true)){
                        auto joint=patch;joint.replace.emplace_back(pi,*paired);add_patch(std::move(joint));
                      }
                    }
                  }
                }
              }
            }
          }
        }
        // A frozen, certified extra finger can be the incidental wrong
        // judge. Keep it intact and bring its declared index peer in on time.
        if(residual_window&&!ambiguous_window)for(const auto &e:old.at("issues"))if(e.at("rule")=="E007"){
          double at=e.value("timeMs",e.value("startMs",0.));if(at<cl||at>ch)continue;
          for(const auto &id:e.value("sources",json::array()))for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.id!=id||o.auxiliary)continue;
            for(std::size_t pi=0;pi<base_contacts.size();++pi){const auto &peer=base_contacts[pi];
              double start=peer.at("startMs"),sync=std::min(at,o.time);
              if(hand(peer)<0||!arc_hand_allowed(o,peer.at("finger"))||!peer.at("pressSource").is_null()||start<=sync||sync>=o.end)continue;
              bool declared=false,free=true;for(const auto &source:peer.at("sources"))declared|=source==o.id;if(!declared)continue;
              for(std::size_t i=0;i<base_contacts.size();++i)if(i!=pi&&base_contacts[i].at("finger")==peer.at("finger")&&
                  base_contacts[i].at("endMs").get<double>()>sync&&base_contacts[i].at("startMs").get<double>()<start)free=false;
              if(!free)continue;
              auto pulled=peer;pulled["startMs"]=sync;json path=json::array();
              auto originalHead=point(peer,start),targetHead=s.target(o,std::clamp(start,o.time,o.end));
              for(double t=sync;t<start;t+=4){auto q=s.target(o,std::clamp(t,o.time,o.end));double w=(t-sync)/(start-sync);
                for(int k=0;k<2;++k)q[k]+=w*(originalHead[k]-targetHead[k]);path.push_back({{"timeMs",t},{"point",q}});}
              for(const auto &k:peer.at("path"))path.push_back(k);pulled["path"]=std::move(path);
              add_patch({{{pi,std::move(pulled)}},{},{},"causal-owner-entry",start-sync});
            }
          }
        }
        // Resolve the causal acquisition as well as a later missing-color tick.
        const auto &cs=plan.at("contacts");
        for(const auto &error:old.at("issues")){
          std::string rule=error.at("rule");
          if(rule!="E007"&&rule!="E006")continue;
          double t=error.value("timeMs",error.value("startMs",0.));
          if(t<cl||t>ch)continue;
          int color=error.value("color",-1);json bad_id=error.value("contact",json(nullptr));
          if(bad_id.is_null())for(const auto &id:error.value("sources",json::array()))for(const auto &contact:cs)if(contact.at("id")==id)bad_id=id;
          if(rule=="E006"){
            for(const auto &id:error.value("sources",json::array()))for(auto oi:s.arc_objects)if(s.objects[oi].id==id)color=s.objects[oi].arc.color;
            const json *latest=nullptr;
            for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("color")==color&&d.at("timeMs").get<double>()<=t&&t-d.at("timeMs").get<double>()<=2500)
              if(!latest||d.at("timeMs").get<double>()>=latest->at("timeMs").get<double>())latest=&d;
            if(!latest)continue;
            bad_id=latest->at("contact");t=latest->at("timeMs");
          }
          auto legal=required_arc_hand(color);if(legal.empty())continue;
          for(auto index:contacts){const auto &c=cs[index];
            if(c.at("id")!=bad_id||hand(c)<0||std::string(1,finger(hand(c))[0])==legal)continue;
            double start=c.at("startMs"),end=c.at("endMs");
            if(t<start||t>end)continue;
            double prox=-1e30;bool gray=false;
            std::map<std::string,int> owners;
            for(const auto &d:old.at("timelineAudit").at("dye")){
              double dt=d.at("timeMs");if(dt>t+1)continue;std::string kind=d.at("kind");
              if(kind=="proximity-release"&&(d.value("contact",json(nullptr))==c.at("id")||d.at("color")==color)&&dt>=t-250){gray=true;prox=std::max(prox,dt);}
              if(dt>=t)continue;
              if(kind=="acquire")owners[d.at("contact").get<std::string>()]=d.at("color");
              if(kind=="proximity-release"||kind=="protected-up"||kind=="cooldown-start"){
                for(auto it=owners.begin();it!=owners.end();)if(it->second==d.at("color").get<int>())it=owners.erase(it);else ++it;
              }
            }
            bool peer=false;
            for(const auto &other:cs)if(hand(other)==1-hand(c)&&other.at("startMs").get<double>()<=t&&other.at("endMs").get<double>()>=t&&start<=other.at("startMs").get<double>()){
              peer=true;if(!owners.count(c.at("id").get<std::string>())&&!owners.count(other.at("id").get<std::string>()))gray=true;
            }
            // Reset both colorless ages atomically: an owner released one ms
            // later must not steal the first owner's next color on re-entry.
            auto split_contact=[&](std::size_t i,double cut,double reenter,ContactPatch &patch){
              const auto &v=cs[i];double a=v.at("startMs"),b=v.at("endMs");
              if(cut<=a+(v.at("pressSource").is_null()?1.:8.5)||reenter>=b-2||reenter<=cut+1)return false;
              for(const auto &hit:old.at("judgmentHits"))if(hit.value("contact",json(nullptr))==v.at("id")&&
                  hit.at("timeMs").get<double>()>cut-2&&hit.at("timeMs").get<double>()<reenter+2)
                for(const auto &o:s.objects)if(o.id==hit.at("source")&&o.kind!="arc")return false;
              auto suffix=clip(v,reenter,b);suffix["pressSource"]=nullptr;
              std::string id=v.at("id").get<std::string>()+"-paired-age-reset-"+std::to_string(cut)+"-"+std::to_string(reenter);
              while(std::any_of(cs.begin(),cs.end(),[&](const json &other){return other.at("id")==id;}))id+="-next";
              suffix["id"]=id;patch.replace.emplace_back(i,clip(v,a,cut));patch.append.push_back(std::move(suffix));return true;
            };
            if(rule=="E007"&&error.value("subtype","")=="wrong-hand-acquisition")for(auto oi:s.arc_objects){const auto &bad=s.objects[oi];
              if(bad.arc.color!=color||!s.present(bad,t)||!s.accepts(bad,point(c,t),t))continue;
              bool own_end=false;for(auto di:intended_duties(s,c,old)){const auto &own=s.objects[di];
                if(own.kind=="arc"&&arc_hand_allowed(own,c.at("finger"))&&std::abs(own.end-t)<1e-3)own_end=true;
              }
              if(!gray&&!own_end)continue;
              for(std::size_t pi=0;pi<cs.size();++pi){const auto &pc=cs[pi];
                if(hand(pc)!=1-hand(c)||pc.at("startMs").get<double>()>t||pc.at("endMs").get<double>()<t||start>pc.at("startMs").get<double>())continue;
                // At a colorless group end, lifting at the endpoint itself
                // can precede the gray release and start a global cooldown.
                // Also offer the peer's already-colorless prefix before the
                // endpoint; replay must preserve all of its existing hits.
                if(bad.end<=t+5)for(auto cg:std::array<std::pair<double,double>,2>{{{t-12,bad.end+3},{t-24,bad.end+4}}})
                  for(auto pg:std::array<std::pair<double,double>,3>{{{t-12,bad.end+12},{bad.end,bad.end+16},{bad.end+.1,bad.end+12}}}){
                    ContactPatch patch;patch.action="post-gray-age-reset";patch.work=pg.first<t?-3:-2;
                    if(split_contact(index,cg.first,cg.second,patch)&&split_contact(pi,pg.first,pg.second,patch))add_patch(std::move(patch));
                  }
                // At an exact own-color endpoint lift without cooldown, while
                // its peer dodges the next own-color onset inside its duty box.
                if(own_end&&bad.end>t+5)for(auto ni:s.arc_objects){const auto &next=s.objects[ni];
                  if(next.auxiliary||!arc_hand_allowed(next,c.at("finger"))||next.time<t-1e-3||next.time>t+5)continue;
                  auto center=frame(s.target(next,next.time));auto base=frame(point(pc,next.time));
                  for(double side:{-1.,1.})for(bool onset_guard:{false,true}){auto q=base;q[0]=center[0]+side*(1.9/8.5+(onset_guard?.002:.015));q=frame(q);
                    if(!onset_guard&&!s.accepts(bad,q,t+1))continue;
                    Point offset{q[0]-point(pc,next.time)[0],q[1]-point(pc,next.time)[1]};
                    if(auto bumped=trapezoid_offset_bump(pc,onset_guard?next.time:t-2,t+10,offset,phase)){
                      // Equal Arc heads have no in-box separating point.
                      // Keep the peer in its onset box, then dodge the next
                      // judgment while the reset contact is briefly lifted.
                      if(onset_guard&&!s.accepts(bad,point(*bumped,bad.time),bad.time))continue;
                      ContactPatch patch;patch.action="post-gray-age-reset";patch.work=-1;
                      if(split_contact(index,t,t+4,patch)){patch.replace.emplace_back(pi,*bumped);add_patch(std::move(patch));}
                    }
                  }
                }
              }
            }
            if(gray&&peer&&error.value("subtype","")=="wrong-hand-acquisition"){
              std::vector<std::pair<double,double>> gaps{{t-12,t+4},{t-24,t+4},{t-8,t+2},{t-2,t+8}};
              if(prox>=t-60&&prox<=t-2)gaps.emplace_back(prox+1,t+4);
              for(auto [cut,reenter]:gaps){
                if(cut<=start+(c.at("pressSource").is_null()?1.:8.5)||reenter>=end-2||reenter<=cut+1)continue;
                bool protected_hit=false;
                if(!c.at("pressSource").is_null()&&start>cut-2&&start<reenter+2)protected_hit=true;
                for(const auto &h:old.at("judgmentHits"))if(h.value("contact",json(nullptr))==c.at("id")&&h.at("timeMs").get<double>()>cut-2&&h.at("timeMs").get<double>()<reenter+2)
                  for(const auto &o:s.objects)if(o.id==h.at("source")&&o.kind!="arc")protected_hit=true;
                if(protected_hit)continue;
                auto suffix=clip(c,reenter,end);suffix["pressSource"]=nullptr;
                std::string id=c.at("id").get<std::string>()+"-age-reset-"+std::to_string(cut)+"-"+std::to_string(reenter);
                while(std::any_of(cs.begin(),cs.end(),[&](const json &v){return v.at("id")==id;}))id+="-next";
                suffix["id"]=id;add_patch({{{index,clip(c,start,cut)}},{},{suffix},"post-gray-age-reset"});
              }
            }
            if(rule!="E007")continue;
            constexpr double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
            for(auto oi:s.arc_objects){const auto &bad=s.objects[oi];
              if(bad.arc.color!=color||!s.present(bad,t)||!s.accepts(bad,point(c,t),t))continue;
              auto now=frame(point(c,t)),target=frame(s.target(bad,t));std::vector<Point> pushed{{target[0]+rx+.015,now[1]},{target[0]-rx-.015,now[1]},{now[0],target[1]-ry-.015}};
              if(!(target[1]<=sky&&sky-target[1]<=ry))pushed.push_back({now[0],target[1]+ry+.015});
              auto dist=[&](Point q){return std::hypot(q[0]-now[0],q[1]-now[1]);};
              std::stable_sort(pushed.begin(),pushed.end(),[&](auto a,auto b){return std::nearbyint(dist(a)/1e-7)<std::nearbyint(dist(b)/1e-7);});
              pushed.resize(2);
              for(auto q:pushed)for(double hw:{.1,2.,16.})for(bool narrow:{true,false}){
                const double displacement=dist(q);auto physical=q;if(mirror)physical[0]=1-physical[0];
                double ramp=narrow?std::max(2.,displacement*1000/(.8*route_peak_speed_trigger())):std::clamp(std::max(35.,displacement/6.*1000.),35.,120.);
                double t0=std::max(start+8,t-hw-ramp),t1=t-hw,t2=t+hw,t3=std::min(end,t+hw+ramp);
                if(t0>=t1||t2>=t3||(!c.at("pressSource").is_null()&&start>=t0&&start<=t3))continue;
                std::set<double> times{t0,t1,t2,t3};for(const auto &k:c.at("path"))times.insert(k.at("timeMs").get<double>());
                for(double at=t0+4;at<t3;at+=4)times.insert(at);
                auto v=c;json path=json::array();
                for(double at:times){auto p=point(c,at);double w=0;
                  if(at>t0&&at<t3){w=at<t1?(at-t0)/(t1-t0):at>t2?(t3-at)/(t3-t2):1.;if(!narrow)w=w*w*(3-2*w);}
                  path.push_back({{"timeMs",at},{"point",Point{p[0]+w*(physical[0]-p[0]),p[1]+w*(physical[1]-p[1])}}});
                }
                v["path"]=std::move(path);add_patch({{{index,v}},{},{},"crossing-avoidance-bump",std::nearbyint(displacement/1e-7)*1e-7+(narrow?0.:1.)});
              }
            }
          }
        }
        // Synchronized ownership entry: edit only the participating contacts.
        // The canonical hand side is reflected together with geometry and color.
        auto free_hand=[&](int h,double a,double b,std::size_t skip){
          for(std::size_t i=0;i<cs.size();++i)if(i!=skip&&hand(cs[i])==h&&
              cs[i].at("endMs").get<double>()>a&&cs[i].at("startMs").get<double>()<b)return false;
          return true;
        };
        auto separated=[&](const json &c,double t,Point q){
          auto v=c;double a=c.at("startMs"),b=c.at("endMs");
          double dwell=c.at("pressSource").is_null()?a:a+8;
          // A down near the conflict can move within its hitbox, retaining a
          // constant eight-ms dwell and the exact press clock.
          bool onset=std::abs(a-t)<=25;
          auto base=point(c,t);Point d{q[0]-base[0],q[1]-base[1]};
          double ramp=std::max(12.,std::hypot(d[0],d[1])*1000/(.8*route_peak_speed_trigger()));
          std::set<double> times{a,b,std::clamp(t-12.,a,b),std::clamp(t+12.,a,b),std::clamp(t+12+ramp,a,b)};
          if(!onset)times.insert(std::clamp(t-12-ramp,dwell,b));
          if(!c.at("pressSource").is_null())times.insert(std::min(dwell,b));
          for(const auto &k:c.at("path"))times.insert(k.at("timeMs").get<double>());
          json path=json::array();
          for(double at:times){auto p=point(c,at);double w=onset?1.:std::clamp((at-(t-12-ramp))/ramp,0.,1.);
            w*=std::clamp((t+12+ramp-at)/ramp,0.,1.);
            if(!onset&&at<=dwell)w=0;
            p[0]+=w*d[0];p[1]+=w*d[1];path.push_back({{"timeMs",at},{"point",p}});
          }
          v["path"]=std::move(path);return v;
        };
        for(const auto &e:old.at("issues")){
          if(e.at("rule")!="E007")continue;
          auto subtype=e.value("subtype","");if(subtype!="wrong-hand-judgment"&&subtype!="wrong-hand-acquisition")continue;
          double t=e.value("timeMs",e.value("startMs",0.));if(t<cl||t>ch)continue;
          for(std::size_t wi=0;wi<cs.size();++wi){const auto &wrong=cs[wi];
            bool involved=e.value("contact",json(nullptr))==wrong.at("id");
            for(const auto &id:e.value("sources",json::array()))if(id==wrong.at("id"))involved=true;
            if(!involved||hand(wrong)<0)continue;
            const int req=1-hand(wrong);
            for(auto oi:s.arc_objects){const auto &bad=s.objects[oi];
              bool named=false;for(const auto &id:e.value("sources",json::array()))if(id==bad.id)named=true;
              if(!named||bad.auxiliary||!arc_hand_allowed(bad,finger(req)))continue;
              // A genuinely gray head may have been assigned to the hand
              // needed for an upcoming Hold, then resume its fixed color.
              // Exchange those two complete duties and release the former
              // gray controller only after its last actual credit. Keeping
              // that unused tail would make the exchanged Hold unreachable.
              bool gray_credit=false;
              for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==wrong.at("id")&&h.at("source")==bad.id&&h.value("nativeColorReleased",false))gray_credit=true;
              if(gray_credit&&wrong.at("pressSource").is_null()){
                std::size_t prior=cs.size();
                for(std::size_t i=0;i<cs.size();++i)if(i!=wi&&hand(cs[i])==hand(wrong)&&cs[i].at("endMs").get<double>()<=wrong.at("startMs").get<double>()+1e-7)
                  if(prior==cs.size()||cs[i].at("endMs").get<double>()>cs[prior].at("endMs").get<double>())prior=i;
                if(prior<cs.size()){
                  const auto &before=cs[prior];double last=-1e30;
                  for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==before.at("id"))last=std::max(last,h.at("timeMs").get<double>());
                  const double edge=std::max(before.at("startMs").get<double>()+8,last+phase+4);
                  bool gray=false,colored=false;
                  for(auto di:intended_duties(s,before,old)){const auto &o=s.objects[di];if(o.kind!="arc"||!s.present(o,edge))continue;
                    if(s.color_released(o,edge))gray=true;else colored=true;
                  }
                  if(last>-1e29&&gray&&!colored&&edge<before.at("endMs").get<double>()-8)
                    for(std::size_t pi=0;pi<cs.size();++pi){const auto &hold=cs[pi];
                      if(pi==wi||hand(hold)!=req||!hold.at("pressSource").is_null()||hold.at("startMs").get<double>()>=wrong.at("endMs").get<double>()||hold.at("endMs").get<double>()<=wrong.at("startMs").get<double>()||hold.at("startMs").get<double>()<=edge+phase)continue;
                      auto duties=intended_duties(s,hold,old);if(duties.empty()||std::any_of(duties.begin(),duties.end(),[&](auto di){return s.objects[di].kind!="hold";}))continue;
                      auto arc=wrong,ground=hold;arc["finger"]=finger(req);ground["finger"]=wrong.at("finger");
                      arc.erase("sourceWindowExclusive");ground.erase("sourceWindowExclusive");
                      add_patch({{{wi,std::move(arc)},{pi,std::move(ground)},{prior,clip(before,before.at("startMs"),edge)}},{},{},"gray-continuation-role-exchange",-4});
                    }
                }
              }
              std::set<std::size_t> chain{oi};std::vector<std::size_t> successors{oi};
              for(std::size_t k=0;k<successors.size();++k)for(auto next:s.objects[successors[k]].successors)
                if(s.objects[next].arc.color==bad.arc.color&&chain.insert(next).second)successors.push_back(next);
              std::size_t peer=cs.size();bool peer_duty=false;
              for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];
                if(hand(c)!=req||c.at("startMs").get<double>()>std::min(bad.end+40,t+180)||c.at("endMs").get<double>()<t-5)continue;
                bool duty=false;for(auto di:intended_duties(s,c,old))if(chain.count(di))duty=true;
                bool overlap=c.at("startMs").get<double>()<=bad.end&&c.at("endMs").get<double>()>=bad.time;
                if(!duty&&!overlap)continue;
                if(peer==cs.size()||(duty&&!peer_duty)||(duty==peer_duty&&c.at("startMs").get<double>()<cs[peer].at("startMs").get<double>())){peer=i;peer_duty=duty;}
              }
              if(peer==cs.size()||!peer_duty)for(std::size_t ti=0;ti<cs.size();++ti){const auto &thumb=cs[ti];
                if(thumb.at("finger")!=(req==0?"L.thumb":"R.thumb")||!thumb.at("pressSource").is_null()||thumb.at("startMs").get<double>()<=t)continue;
                bool certified=false;for(const auto &id:thumb.at("sources"))if(id==bad.id)certified=true;
                if(!certified)continue;
                double sync=std::min(t,bad.time),old_start=thumb.at("startMs");bool free=true;
                for(std::size_t i=0;i<cs.size();++i)if(i!=ti&&cs[i].at("finger")==thumb.at("finger")&&cs[i].at("endMs").get<double>()>sync&&cs[i].at("startMs").get<double>()<old_start)free=false;
                if(!free)continue;
                auto pulled=thumb;pulled["startMs"]=sync;json path=json::array();
                for(double at=sync;at<old_start;at+=4)path.push_back({{"timeMs",at},{"point",s.target(bad,std::clamp(at,bad.time,bad.end))}});
                for(const auto &k:thumb.at("path"))path.push_back(k);
                pulled["path"]=std::move(path);
                ContactPatch patch{{{ti,pulled}},{},{},"joint-synchronized-entry",-2};add_patch(patch);
                auto target=frame(s.target(bad,t));auto origin=frame(point(wrong,t));
                for(double side:{-1.,1.}){auto q=origin;q[0]=target[0]+side*(1.9/8.5+.015);q=frame(q);
                  auto paired=patch;paired.work=-1;paired.replace.emplace_back(wi,separated(wrong,t,q));add_patch(std::move(paired));
                }
              }
              double prev=-1e30;
              double peer_start=peer<cs.size()?cs[peer].at("startMs").get<double>():t;
              for(std::size_t i=0;i<cs.size();++i)if(i!=peer&&hand(cs[i])==req&&cs[i].at("endMs").get<double>()<=peer_start)
                prev=std::max(prev,cs[i].at("endMs").get<double>());
              std::vector<double> syncs;
              for(double lead:{12.,2.})syncs.push_back(std::max(prev+8,std::min(t,bad.time)-lead));
              if(wrong.at("startMs").get<double>()>=t-30)syncs.push_back(std::min(wrong.at("startMs").get<double>()-2,bad.time-2));
              for(double sep:{.08,.14})for(double sync:syncs){
                if(sep>=.85*(1.9/8.5))continue;
                // frame() is its own inverse (up to its deterministic rounding).
                double side=((req^int(mirror))==0?-1.:1.);
                auto qp=frame(s.target(bad,std::max(bad.time,sync)));qp[0]+=side*sep;qp=frame(qp);
                if(!s.accepts(bad,qp,bad.time))continue;
                auto qw=frame(point(wrong,t));qw[0]-=side*sep;qw=frame(qw);
                bool wrong_ok=true;
                for(auto di:intended_duties(s,wrong,old)){const auto &own=s.objects[di];
                  if(own.kind=="arc"&&s.present(own,t)&&arc_hand_allowed(own,wrong.at("finger"))&&!s.accepts(own,qw,t))wrong_ok=false;
                  if(!wrong.at("pressSource").is_null()&&own.id==wrong.at("pressSource")&&std::abs(own.time-t)<=25&&
                      !s.accepts(own,qw,wrong.at("startMs")))wrong_ok=false;
                }
                if(!wrong_ok)qw=point(wrong,t);
                // An earlier non-press down must not consume a pending Sky/Tap.
                // Approach from outside that down box, then enter the Arc box.
                Point entry=qp;
                for(const auto &down:s.objects)if(!wrong.at("pressSource").is_null()&&down.id==wrong.at("pressSource")&&
                    std::abs(down.time-t)<=25&&s.accepts(down,entry,sync)){
                  auto q=frame(entry),center=frame(down.point);
                  double radius=down.kind=="tap"?.25:(1.9/8.5)*down.width;
                  q[0]=center[0]+side*(radius+.002);entry=frame(q);
                }
                auto arrival_path=[&](double end){
                  std::set<double> times{sync,end};if(t>sync&&t<end)times.insert(t);
                  for(double at=sync+4;at<end;at+=4)times.insert(at);
                  json path=json::array();
                  for(double at:times){Point p;
                    if(at<t&&sync<t){double w=(at-sync)/(t-sync);p={entry[0]+w*(qp[0]-entry[0]),entry[1]+w*(qp[1]-entry[1])};}
                    else{p=s.target(bad,std::clamp(at,bad.time,bad.end));double w=std::clamp((t+24-at)/24.,0.,1.);p[0]+=w*(qp[0]-s.target(bad,bad.time)[0]);}
                    path.push_back({{"timeMs",at},{"point",p}});
                  }
                  return path;
                };
                auto shifted_wrong=separated(wrong,t,qw);
                ContactPatch base;base.action="joint-synchronized-entry";base.work=2+sep;
                if(peer<cs.size()){
                  const auto &pc=cs[peer];
                  if(peer_start>t){
                    if(prev>sync-4||!free_hand(req,sync-2,peer_start,peer))continue;
                    if(pc.at("pressSource").is_null()){
                      auto pulled=pc;pulled["startMs"]=sync;
                      json path=json::array({{{"timeMs",sync},{"point",entry}}});
                      if(sync<t)path.push_back({{"timeMs",t},{"point",qp}});
                      // Join the original multi-segment path at a speed-bounded knot.
                      double join=std::max({t+12,peer_start,sync+std::hypot(point(pc,peer_start)[0]-qp[0],point(pc,peer_start)[1]-qp[1])*1000/(.8*route_peak_speed_trigger())});
                      join=std::min(join,pc.at("endMs").get<double>());
                      path.push_back({{"timeMs",join},{"point",point(pc,join)}});
                      for(const auto &k:pc.at("path"))if(k.at("timeMs").get<double>()>join)path.push_back(k);
                      pulled["path"]=std::move(path);base.replace.emplace_back(peer,std::move(pulled));
                    }else{
                      if(peer_start-sync<16||!free_hand(req,sync,peer_start-8,peer))continue;
                      auto arrival=pc;arrival["id"]=pc.at("id").get<std::string>()+".joint-arrival-"+std::to_string(sync);
                      arrival["pressSource"]=nullptr;arrival["sources"]={bad.id};arrival["startMs"]=sync;arrival["endMs"]=peer_start-8;
                      arrival["path"]=arrival_path(peer_start-8);
                      base.append.push_back(std::move(arrival));
                    }
                  }else if(pc.at("endMs").get<double>()>=t){
                    auto q=frame(s.target(bad,t));q[0]+=side*sep;q=frame(q);
                    if(!s.accepts(bad,q,t))continue;
                    bool safe=true;for(auto di:intended_duties(s,pc,old)){const auto &own=s.objects[di];
                      if(own.kind=="arc"&&s.present(own,t)&&!s.accepts(own,q,t))safe=false;
                      if(!pc.at("pressSource").is_null()&&own.id==pc.at("pressSource")&&std::abs(own.time-t)<=25&&!s.accepts(own,q,peer_start))safe=false;
                    }
                    if(!safe)continue;
                    base.replace.emplace_back(peer,separated(pc,t,q));
                  }else continue;
                }else{
                  if(prev>sync-4||!free_hand(req,sync,bad.end+4,cs.size()))continue;
                  json arrival={{"id",wrong.at("id").get<std::string>()+".joint-owner-"+std::to_string(sync)},
                    {"finger",finger(req)},{"startMs",sync},{"endMs",bad.end+4},{"pressSource",nullptr},{"sources",{bad.id}},{"path",json::array()}};
                  arrival["path"]=arrival_path(bad.end+4);base.append.push_back(std::move(arrival));
                }
                add_patch(base);
                auto paired=base;paired.replace.emplace_back(wi,shifted_wrong);add_patch(std::move(paired));
                bool later_hit=false;for(const auto &hit:old.at("judgmentHits"))if(hit.value("contact",json(nullptr))==wrong.at("id")&&hit.at("timeMs").get<double>()>t-1)later_hit=true;
                if(!later_hit&&wrong.at("endMs").get<double>()<=t+40&&wrong.at("startMs").get<double>()<t-1){
                  auto trimmed=base;trimmed.replace.emplace_back(wi,clip(wrong,wrong.at("startMs"),t-1));add_patch(std::move(trimmed));
                }
                if(wrong.at("startMs").get<double>()<sync&&t-8>wrong.at("startMs").get<double>()+(wrong.at("pressSource").is_null()?1:8)&&t+2<wrong.at("endMs").get<double>()){
                  bool gray=false;std::set<int> owned;
                  for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("timeMs").get<double>()<t-8){
                    if(d.at("kind")=="acquire"&&d.value("contact",json(nullptr))==wrong.at("id"))owned.insert(d.at("color").get<int>());
                    if(d.at("kind")=="proximity-release"||d.at("kind")=="protected-up"||d.at("kind")=="cooldown-start")owned.erase(d.at("color").get<int>());
                    if(d.at("kind")=="proximity-release"&&d.value("contact",json(nullptr))==wrong.at("id"))gray=true;
                  }
                  if(gray&&owned.empty()){
                    auto reset=base;reset.replace.emplace_back(wi,clip(shifted_wrong,wrong.at("startMs"),t-8));
                    auto suffix=clip(shifted_wrong,t+2,wrong.at("endMs"));suffix["pressSource"]=nullptr;
                    suffix["id"]=wrong.at("id").get<std::string>()+".joint-reset-"+std::to_string(t);reset.append.push_back(std::move(suffix));add_patch(std::move(reset));
                  }
                }
              }
            }
          }
        }
        std::map<std::size_t,std::vector<json>> exclusive;
        for(auto index:contacts){const auto &c=plan.at("contacts")[index];if(!implicated(c))continue;auto duties=intended_duties(s,c,old);
          // Retain only the four distinct smallest rigid offsets while generating.
          std::vector<std::pair<std::tuple<bool,double,int,int>,json>> offsets;
          auto retain_offset=[&](std::tuple<bool,double,int,int> distance,const json &v){
            if(v==c||std::any_of(offsets.begin(),offsets.end(),[&](const auto &row){return row.second==v;}))return;
            offsets.emplace_back(distance,v);
            std::stable_sort(offsets.begin(),offsets.end(),[](const auto &a,const auto &b){return a.first<b.first;});
            if(offsets.size()>4)offsets.resize(4);
          };
          for(auto oi:duties)if(s.objects[oi].kind=="arc"&&arc_hand_allowed(s.objects[oi],c.at("finger")))for(bool whole:{false,true}){
            for(const auto &curve:source_window_exclusive_curves(s,c,s.objects[oi],duties,whole))if(auto v=source_window_exclusive_variant(s,c,s.objects[oi],curve)){ContactPatch patch{{{index,*v}},{},{},"source-window-exclusive"};patch.work=(whole?1.:0.)+std::nearbyint(std::hypot(curve.offset[0],curve.offset[1])/1e-7)*1e-7;add_patch(std::move(patch));}
            // Direct orthogonal projection, including strict gray-release avoidance.
            const auto &own=s.objects[oi];double a=std::max(c.at("startMs").get<double>(),own.time),b=std::min(c.at("endMs").get<double>(),own.end);
            std::vector<std::pair<std::tuple<bool,double,int,int>,json>> projected;
            for(bool exclude_released:{false,true})for(int axis:{0,1})for(int raw_sign:{-1,1}){int sign=raw_sign;double delta=0,limit=(axis==0?1.9:2.5)/8.5*0.90;bool valid=b>a;
              std::vector<double> calendar{a,b};for(double t=a+phase/2;t<b;t+=phase/2)calendar.push_back(t);
              auto samples=calendar;std::sort(samples.begin(),samples.end());
              for(auto peer:s.arc_objects){const auto &bad=s.objects[peer];if(bad.arc.color==own.arc.color)continue;
                for(std::size_t k=1;k<samples.size();++k){double l=samples[k-1],r=samples[k];bool released=s.color_released(bad,l);if(released==s.color_released(bad,r))continue;
                  for(int step=0;step<64;++step){double mid=(l+r)/2;if(s.color_released(bad,mid)==released)l=mid;else r=mid;}calendar.push_back(l);calendar.push_back(r);}}
              for(double t:calendar){auto base=frame(point(c,t));
                for(auto peer:s.arc_objects){const auto &bad=s.objects[peer];if(bad.arc.color==own.arc.color||!s.present(bad,t)||(exclude_released&&s.color_released(bad,t)))continue;
                  auto q=frame(s.target(bad,t));int other=1-axis;double r=(axis==0?1.9:2.5)/8.5,ro=(other==0?1.9:2.5)/8.5;
                  if(std::abs(base[other]-q[other])<=ro){double edge=q[axis]+sign*r*1.1-base[axis];delta=sign<0?std::min(delta,edge):std::max(delta,edge);}}

              }
              if(delta!=0)delta=(delta<0?std::floor(delta/1e-7)-1:std::ceil(delta/1e-7)+1)*1e-7;
              valid=valid&&std::abs(delta)<=limit;
              if(valid&&delta!=0){Point d{};d[axis]=delta;if(mirror&&axis==0)d[0]=-d[0];SourceExclusiveCurve curve{d,c.at("startMs").get<double>()+(c.at("pressSource").is_null()?0:8),a,b,c.at("endMs"),whole};
                if(auto v=source_window_exclusive_variant(s,c,own,curve))projected.emplace_back(std::tuple{whole,std::nearbyint(std::abs(delta)/1e-7),axis,raw_sign},std::move(*v));}
            }
            std::stable_sort(projected.begin(),projected.end(),[](const auto &a,const auto &b){return a.first<b.first;});
            for(const auto &[delta,v]:projected){retain_offset(delta,v);}
          }
          for(auto &[distance,v]:offsets){exclusive[index].push_back(std::move(v));propose(index,exclusive[index].back(),"exclusive-offset");}
          for(const auto *error:errors){const auto &e=*error;double t=e.value("timeMs",e.value("startMs",0.));if(t<lo||t>hi||t<c.at("startMs").get<double>()||t>c.at("endMs").get<double>())continue;
            double firstHit=1e30,lastHit=-1e30;
            for(const auto &h:old.at("judgmentHits"))if(h.contains("contact")&&h.at("contact")==c.at("id")){bool own=false;for(auto oi:duties)if(h.at("source")==s.objects[oi].id&&arc_hand_allowed_at(s.objects[oi],c.at("finger"),h.value("nativeColorReleased",false)))own=true;if(own){firstHit=std::min(firstHit,h.at("timeMs").get<double>());lastHit=std::max(lastHit,h.at("timeMs").get<double>());}}
            double start=c.at("startMs"),end=c.at("endMs");
            for(double release:{t-2*phase,t-phase-8})if(lastHit<=t-2*phase&&release>start+8&&release<end&&(c.at("pressSource").is_null()||start+8<t-2*phase))propose(index,clip(c,start,release),"wrong-hand-early-release");
            if(c.at("pressSource").is_null()&&firstHit>=t+2*phase)for(double onset:{t+20,t+40,t+60,start+40,start+60})if(onset>start&&onset<end&&onset<=firstHit)propose(index,clip(c,onset,end),"wrong-hand-delay");
            const auto rule=e.value("rule",std::string("J010"));
            const auto subtype=e.value("subtype",std::string());
            if(rule!="J010"&&(rule!="E007"||(subtype!="wrong-hand-acquisition"&&subtype!="wrong-hand-judgment")))continue;
            auto involved=[&](const json &contact){
              if(e.value("contact",json(nullptr))==contact.at("id"))return true;
              for(const char *field:{"contacts","sources"})for(const auto &id:e.value(field,json::array()))if(id==contact.at("id"))return true;
              return false;
            };
            if(!involved(c))continue;
            constexpr double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
            auto safe=[&](const json &contact,Point offset){auto q=frame(point(contact,t));auto d=offset;if(mirror)d[0]=-d[0];q[0]+=d[0];q[1]+=d[1];
              for(auto oi:intended_duties(s,contact,old)){const auto &own=s.objects[oi];
                if(own.kind!="arc"||!arc_hand_candidate_allowed(s,own,contact.at("finger"),t)||!s.present(own,t))continue;
                auto target=frame(s.target(own,t));bool upper_unbounded=target[1]<=sky&&sky-target[1]<=ry;
                if(std::abs(q[0]-target[0])>=0.90*rx||q[1]-target[1]<=-0.90*ry||(!upper_unbounded&&q[1]-target[1]>=0.90*ry))return false;
              }return true;
            };
            for(auto oi:s.arc_objects){const auto &bad_obj=s.objects[oi];
              if(arc_hand_candidate_allowed(s,bad_obj,c.at("finger"),t)||!s.present(bad_obj,t)||!s.accepts(bad_obj,point(c,t),t))continue;
              auto q=frame(point(c,t)),bad=frame(s.target(bad_obj,t));
              for(int axis:{0,1})for(int raw_sign:{-1,1}){
                // Low-sky boxes have no upper Y edge.
                if(axis==1&&raw_sign>0&&bad[1]<=sky&&sky-bad[1]<=ry)continue;
                Point offset{};offset[axis]=bad[axis]+raw_sign*((axis==0?rx:ry)+0.005)-q[axis];
                if(mirror)offset[0]=-offset[0];
                if(!safe(c,offset))continue;
                for(double radius:{2.0,phase})if(auto v=trapezoid_offset_bump(c,t-radius,t+radius,offset,phase)){
                  ContactPatch single{{{index,*v}},{},{},"grazing-trapezoid-bump"};single.work=std::hypot(offset[0],offset[1]);add_patch(single);
                  for(auto peer:contacts){const auto &other=plan.at("contacts")[peer];
                    if(hand(other)!=1-hand(c)||other.at("startMs").get<double>()>t||other.at("endMs").get<double>()<t)continue;
                    Point opposite{-offset[0],-offset[1]};if(!safe(other,opposite))continue;
                    if(auto paired=trapezoid_offset_bump(other,t-radius,t+radius,opposite,phase))
                      add_patch({{{index,*v},{peer,*paired}},{},{},"grazing-trapezoid-bump",2*single.work});
                  }
                }
              }
            }
          }
        }
        for(const auto &e:old.at("issues"))if(e.at("rule")=="E007"&&e.value("subtype",std::string())=="wrong-hand-acquisition"){
          double t=e.value("timeMs",e.value("startMs",0.));if(t<lo||t>hi)continue;
          auto required=required_arc_hand(e.at("color").get<int>());if(required.empty())continue;
          int legal_h=required=="L"?0:1;
          const auto &cs=plan.at("contacts");std::vector<std::size_t> calendar;
          for(std::size_t i=0;i<cs.size();++i)if(hand(cs[i])==legal_h)calendar.push_back(i);
          std::stable_sort(calendar.begin(),calendar.end(),[&](std::size_t a,std::size_t b){return cs[a].at("startMs").get<double>()<cs[b].at("startMs").get<double>();});
          for(std::size_t k=0;k<calendar.size();++k){auto pi=calendar[k];const auto &prev=cs[pi];double end=prev.at("endMs");
            if(end<t-25||end>t+5)continue;
            const json *next=k+1<calendar.size()?&cs[calendar[k+1]]:nullptr;
            double start=next?next->at("startMs").get<double>():1e30;
            if(start<end)continue;
            if(next&&start<=end+80&&next->at("pressSource").is_null()){
              auto bridge=prev;bridge["endMs"]=next->at("endMs");
              if(start>end)bridge["path"].push_back({{"timeMs",start},{"point",point(*next,start)}});
              for(const auto &knot:next->at("path"))if(knot.at("timeMs").get<double>()>start)bridge["path"].push_back(knot);
              for(const auto &id:next->at("sources"))if(std::find(bridge["sources"].begin(),bridge["sources"].end(),id)==bridge["sources"].end())bridge["sources"].push_back(id);
              add_patch({{{pi,bridge}},{calendar[k+1]},{},"legal-owner-bridge"});
            }
            if(start>end+20){
              auto held=point(prev,end);bool inside=false;
              for(const auto &id:e.at("sources"))for(auto oi:s.arc_objects)if(s.objects[oi].id==id){
                const auto &bad=s.objects[oi];inside=true;
                for(double at=end;at<=end+16;at+=2)if(!s.present(bad,at)||!s.accepts(bad,held,at))inside=false;
              }
              if(inside){auto v=prev;v["endMs"]=end+16;v["path"].push_back({{"timeMs",end+16},{"point",held}});propose(pi,v,"legal-owner-bridge");}
            }
          }
        }

        int paired=0;
        for(auto a=exclusive.begin();a!=exclusive.end()&&paired<16;++a)for(auto b=std::next(a);b!=exclusive.end()&&paired<16;++b){
          const auto &x=plan.at("contacts")[a->first],&y=plan.at("contacts")[b->first];
          if(hand(x)==hand(y)||!overlaps_error(x,cl,ch)||!overlaps_error(x,std::max(cl,y.at("startMs").get<double>()),std::min(ch,y.at("endMs").get<double>()))||x.at("endMs").get<double>()<=y.at("startMs").get<double>()||y.at("endMs").get<double>()<=x.at("startMs").get<double>())continue;
          for(std::size_t i=0;i<std::min<std::size_t>(2,a->second.size())&&paired<16;++i)
            for(std::size_t j=0;j<std::min<std::size_t>(2,b->second.size())&&paired<16;++j){
              ++paired;add_patch({{{a->first,a->second[i]},{b->first,b->second[j]}},{},{},"paired-exclusive-offset"});
            }
        }
        // Cooldown bridges are atomic with migration of every intervening discrete down.
        for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"&&e.value("startMs",0.)>=cl&&e.value("startMs",0.)<=ch)
          for(const auto &d:old.at("timelineAudit").at("dye"))if(d.at("kind")=="cooldown-start"&&d.at("timeMs").get<double>()>=lo&&d.at("timeMs").get<double>()<=ch)
            for(auto pi:contacts){const auto &prev=plan.at("contacts")[pi];if(prev.at("id")!=d.at("contact"))continue;int h=hand(prev),col=d.at("color");
              for(auto ni:contacts){const auto &next=plan.at("contacts")[ni];if(hand(next)!=h||next.at("startMs").get<double>()<prev.at("endMs").get<double>()||!next.at("pressSource").is_null())continue;
                bool duty=false;for(auto oi:intended_duties(s,next,old))if(s.objects[oi].kind=="arc"&&s.objects[oi].arc.color==col)duty=true;
                if(!duty&&next.at("startMs").get<double>()>d.at("timeMs").get<double>()+1000)continue;
                ContactPatch patch;patch.action="cooldown-hold-through";bool ok=true;const auto &cs=plan.at("contacts");
                for(std::size_t bi=0;bi<cs.size();++bi){const auto &block=plan.at("contacts")[bi];if(bi==pi||bi==ni||hand(block)!=h||block.at("endMs").get<double>()<prev.at("endMs").get<double>()-1||block.at("startMs").get<double>()>next.at("startMs").get<double>()+1)continue;
                  double a=block.at("startMs"),b=block.at("endMs");if(block.at("pressSource").is_null()||b-a>20){ok=false;break;}
                  for(std::size_t qi=0;qi<cs.size();++qi)if(qi!=bi&&hand(cs[qi])==1-h&&cs[qi].at("endMs").get<double>()>a-phase&&cs[qi].at("startMs").get<double>()<b+phase)ok=false;
                  if(!candidate_duties_hand(s,block,old,intended_duties(s,block,old),finger(1-h)))ok=false;
                  auto moved=block;moved["finger"]=finger(1-h);patch.replace.emplace_back(bi,std::move(moved));
                }
                // A seam cut can itself be the cooldown cause. First offer
                // the exact existing paths joined across their real up/down
                // gap; retiming all declared sources is unnecessary here.
                if(residual_window&&ok&&next.at("startMs").get<double>()>prev.at("endMs").get<double>()){
                  auto joined=prev;joined["endMs"]=next.at("endMs");
                  for(const auto &k:next.at("path"))joined["path"].push_back(k);
                  for(const auto &id:next.at("sources"))if(std::find(joined["sources"].begin(),joined["sources"].end(),id)==joined["sources"].end())joined["sources"].push_back(id);
                  auto direct=patch;direct.work=-1;direct.replace.emplace_back(pi,joined);direct.erase.push_back(ni);add_patch(direct);
                  // Across a tight opposite-color head, continuity alone can
                  // steal the other color during the one-ms exposed interval.
                  // Keep the old owner down while dodging that head, then let
                  // the paired gray geometry release it without cooldown.
                  const double seam=prev.at("endMs");
                  for(auto bi:s.arc_objects){const auto &bad=s.objects[bi];
                    if(bad.auxiliary||arc_hand_allowed(bad,prev.at("finger"))||std::abs(bad.time-seam)>phase)continue;
                    auto ownPoint=frame(point(next,std::min(next.at("endMs").get<double>(),next.at("startMs").get<double>()+3*phase)));
                    auto badPoint=frame(s.target(bad,std::min(bad.end,bad.time+3*phase)));
                    for(int axis:{0,1})for(double fraction:{1.015,1.1})for(double duration:{phase,4*phase}){
                      Point offset{};double side=ownPoint[axis]<badPoint[axis]?-1.:1.;
                      offset[axis]=side*fraction*(axis==0?1.9:2.5)/8.5;if(mirror&&axis==0)offset[0]=-offset[0];
                      if(auto dodged=trapezoid_offset_bump(joined,bad.time,bad.time+duration,offset,phase)){
                        auto separated=patch;separated.work=fraction+axis;separated.replace.emplace_back(pi,*dodged);separated.erase.push_back(ni);add_patch(separated);
                        for(auto qi:contacts){const auto &peer=cs[qi];
                          if(hand(peer)==h||!arc_hand_allowed(bad,peer.at("finger")))continue;
                          bool declared=false;for(const auto &id:peer.at("sources"))declared|=id==bad.id;if(!declared)continue;
                          if(duration>phase&&peer.at("pressSource").is_null()&&peer.at("startMs").get<double>()>=bad.time-phase&&
                              peer.at("startMs").get<double>()<bad.time+duration&&bad.time+duration<peer.at("endMs").get<double>()){
                            auto delayed=clip(peer,bad.time+duration,peer.at("endMs"));delayed.erase("sourceWindowExclusive");
                            auto joint=separated;joint.work=-4.+axis+fraction*.01;joint.replace.emplace_back(qi,std::move(delayed));add_patch(std::move(joint));
                          }
                          Point opposite{-offset[0],-offset[1]};
                          if(auto shifted=trapezoid_offset_bump(peer,bad.time,bad.time+duration,opposite,phase)){
                            auto joint=separated;joint.work=(duration>phase?-3.:-2.)+axis+fraction*.01;
                            joint.replace.emplace_back(qi,*shifted);add_patch(std::move(joint));
                          }
                        }
                      }
                    }
                  }
                }
                if(ok)if(auto bridge=source_window_stitch(s,prev,next)){patch.replace.emplace_back(pi,std::move(*bridge));patch.erase.push_back(ni);add_patch(std::move(patch));}
                break;
              }
            }
        for(const auto &e:old.at("issues"))if(e.at("rule")=="E001")for(const auto &id:e.value("sources",json::array()))for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];if(o.id!=id)continue;
          double t=e.value("startMs",e.value("timeMs",0.));if(t<lo||t>hi)continue;
          for(auto index:contacts){const auto &c=plan.at("contacts")[index];if(!arc_hand_allowed(o,c.at("finger")))continue;double a=c.at("startMs"),b=c.at("endMs");
            if(o.kind=="tap"||o.kind=="sky"){
              // A completed controller can make room for a new down instead
              // of keeping its unused authored tail through that down. Use
              // actual credits and gray transitions; the full boundary gate
              // below still preserves future auxiliary protection/cooldown.
              const double down=o.time;
              // This closes one final missing input after all continuous
              // responsibilities are complete. Early insertion into a large
              // unresolved itinerary steals its later closure's replay slots.
              if(old.at("issues").size()==1&&old.at("timelineAudit").at("ambiguities").empty()&&
                  down>=lo&&down+8<=hi&&b>=down-2*phase&&b<=down+2*phase){
                double last=-1e30;
                for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id"))last=std::max(last,h.at("timeMs").get<double>());
                if(last>-1e20){
                  std::vector<std::pair<double,double>> releases;
                  for(const auto &d:old.at("timelineAudit").at("dye"))
                    if(d.value("kind",std::string{})=="proximity-release"&&d.value("contact",json())==c.at("id")&&d.at("timeMs").get<double>()>last)
                      releases.emplace_back(d.at("timeMs").get<double>()+1,0.);
                  for(double lead:{2*phase,3*phase})releases.emplace_back(std::max({last+lead,a+8,lo+1}),1.);
                  std::set<double> seen_releases;
                  for(const auto &[release,preference]:releases){
                    if(release<a+8||release<lo||release>=b||release>=down||!seen_releases.insert(release).second)continue;
                    bool busy=false;std::set<std::string> ids;
                    for(std::size_t j=0;j<cs.size();++j){const auto &other=cs[j];ids.insert(other.at("id"));
                      if(j!=index&&other.at("finger")==c.at("finger")&&other.at("startMs").get<double>()<down+8&&other.at("endMs").get<double>()>down)busy=true;
                    }
                    if(busy)continue;
                    std::string fresh="post-score-down-"+o.id;while(ids.count(fresh))fresh+="-new";
                    json press={{"id",fresh},{"finger",c.at("finger")},{"startMs",down},{"endMs",down+8},{"pressSource",o.id},
                      {"sources",json::array({o.id})},{"judgmentHits",json::array()},{"method","post-score-required-down"},
                      {"path",json::array({json{{"timeMs",down},{"point",o.point}},json{{"timeMs",down+8},{"point",o.point}}})}};
                    add_patch({{{index,clip(c,a,release)}},{},{std::move(press)},"post-score-required-down",preference});
                  }
                }
              }
              if(t-2*phase-8<=a||a+3*phase>=t||b<=t+2*phase||t+8+phase>=b)continue;
              auto state=dye_state(plan,old,t-2*phase);bool safe=true;for(int col=0;col<2;++col)if(state.colorOwner[col]==hand(c)&&!state.protectionToken[col])safe=false;
              if(!safe)continue;
              auto prefix=clip(c,a,t-2*phase-8),suffix=clip(c,t,b);suffix["id"]=c.at("id").get<std::string>()+".joint-resume";suffix["pressSource"]=o.id;
              json path=json::array({{{"timeMs",t},{"point",o.point}},{{"timeMs",t+8},{"point",o.point}},{{"timeMs",t+8+phase},{"point",point(c,t+8+phase)}}});
              for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>t+8+phase)path.push_back(k);
              suffix["path"]=path;
              add_patch({{{index,std::move(prefix)}},{},{std::move(suffix)},"protected-excursion"});
            }else for(auto ti:o.ticks){const auto &tick=s.ticks[ti];if(tick.time!=t)continue;for(const auto &w:s.windows(tick)){double mid=(w[0]+w[1])/2;
                if(mid-phase-2<w[0]+phase||mid+phase+2>w[1]-phase)continue;
                auto target=s.target(o,mid),base=point(c,mid);
                if(auto v=trapezoid_offset_bump(c,mid-phase-2,mid+phase+2,{target[0]-base[0],target[1]-base[1]},phase))propose(index,*v,"continuous-visit-detour");}}
          }
        }
        std::vector<Node> beam(1);beam[0].state=entering;int expansions=0,maxVariants=0;
        if(!coarse_e007_only)for(auto index:contacts){const auto &c=plan.at("contacts")[index];std::vector<json> variants{c};auto duties=intended_duties(s,c,old);
          bool interior=c.at("startMs").get<double>()>=lo&&c.at("endMs").get<double>()<=hi;
          auto swapped=c;swapped["finger"]=finger(1-hand(c));if(interior)variants.push_back(swapped);
          auto offsets=exclusive.find(index);
          if(offsets!=exclusive.end())for(std::size_t i=0;i<std::min<std::size_t>(2,offsets->second.size());++i)variants.push_back(offsets->second[i]);
          int bumps=0;for(const auto &patch:surgical)if(bumps<2&&patch.replace.size()==1&&patch.replace.front().first==index&&patch.erase.empty()&&patch.append.empty()&&(patch.action=="grazing-trapezoid-bump"||patch.action=="crossing-avoidance-bump")){variants.push_back(patch.replace.front().second);++bumps;}
          for(double delay:{40.,60.})if(interior&&c.at("pressSource").is_null()&&c.at("endMs").get<double>()-c.at("startMs").get<double>()>delay+8)variants.push_back(clip(c,c.at("startMs").get<double>()+delay,c.at("endMs")));
          if(variants.size()>8)variants.resize(8);
          maxVariants=std::max(maxVariants,int(variants.size()));
          std::vector<Node> next;std::set<std::string> dedup;
          for(const auto &node:beam)for(auto v:variants){if(expansions>=maxBeamExpansions)break;++expansions;
            if(!interior&&v!=c){double a=std::max(lo,c.at("startMs").get<double>()+(c.at("pressSource").is_null()?0:8)),b=std::min(hi,c.at("endMs").get<double>());if(b-a<=2*phase)continue;
              json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<a)path.push_back(k);
              path.push_back({{"timeMs",a},{"point",point(c,a)}});path.push_back({{"timeMs",a+phase},{"point",point(v,a+phase)}});
              for(const auto &k:v.at("path"))if(k.at("timeMs").get<double>()>a+phase&&k.at("timeMs").get<double>()<b-phase)path.push_back(k);
              path.push_back({{"timeMs",b-phase},{"point",point(v,b-phase)}});path.push_back({{"timeMs",b},{"point",point(c,b)}});
              for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>b)path.push_back(k);
              v["path"]=path;v.erase("sourceWindowExclusive");
            }
            int h=hand(v);double a=v.at("startMs"),b=v.at("endMs");if(a<node.end[h])continue;
            if(!candidate_duties_hand(s,v,old,duties,finger(h)))continue;
            if(interior&&v.at("pressSource").is_null()&&node.state.active[h]>=0){auto previous=node.contact(plan.at("contacts"),node.state.active[h]);
              if(previous&&previous->at("startMs").get<double>()>=lo)
                if(auto joined=source_window_stitch(s,*previous,v)){Node stitched=node;auto erased=std::size_t(node.state.active[h]);stitched.erased.push_back(erased);
                  stitched.edits.erase(std::remove_if(stitched.edits.begin(),stitched.edits.end(),[&](const auto &v){return v.first==erased;}),stitched.edits.end());stitched.set(index,*joined);stitched.state.active[h]=int(index);stitched.end[h]=b;stitched.last[h]=point(*joined,b);
                  for(auto oi:duties)if(s.objects[oi].kind=="arc"&&s.objects[oi].arc.color>=0&&s.objects[oi].arc.color<2){int color=s.objects[oi].arc.color;if(stitched.state.colorOwner[color]>=0&&stitched.state.colorOwner[color]!=h)++stitched.violations;stitched.state.colorOwner[color]=h;}
                  stitched.violations+=wrong_hand_geometry(s,*joined);
                  auto key=stitched.state.key()+json::array({stitched.edits,stitched.erased}).dump();if(dedup.insert(key).second)next.push_back(std::move(stitched));}
            }
            Node n=node;auto q=point(v,a);double dt=a-n.end[h],dist=std::hypot(q[0]-n.last[h][0],q[1]-n.last[h][1]);
            if(n.end[h]>-1e20){if(dt<=0&&dist>1e-6)continue;double speed=dt>0?dist*1000/dt:0;n.excess+=std::pow(std::max(0.,speed-route_peak_speed_trigger()),2)*std::max(0.,dt)/1000;n.work+=dist;}
            for(int color=0;color<2;++color)if(n.state.colorOwner[color]>=0&&n.end[n.state.colorOwner[color]]<a){int owner=n.state.colorOwner[color];for(const auto &g:s.color_groups)if(g.color==color&&g.end<=a&&g.end<=n.end[owner]){auto prev=n.contact(plan.at("contacts"),n.state.active[owner]);if(prev&&prev->at("startMs").get<double>()<=g.end)for(auto oi:g.members)if(s.accepts(s.objects[oi],point(*prev,g.end),g.end)){n.state.protectionToken[color]=true;n.state.cooldownUntil[color]=0;break;}}
              n.state.colorOwner[color]=-1;if(n.state.protectionToken[color])n.state.protectionToken[color]=false;else {bool released=true;auto previous=n.contact(plan.at("contacts"),n.state.active[owner]);if(previous)for(auto oi:intended_duties(s,*previous,old))if(s.objects[oi].kind=="arc"&&s.objects[oi].arc.color==color&&!s.color_released(s.objects[oi],n.end[owner]))released=false;if(!released)n.state.cooldownUntil[color]=n.end[owner]+1000;}}
            for(auto oi:duties){const auto &o=s.objects[oi];if(o.kind=="arc"&&o.arc.color>=0&&o.arc.color<2){int color=o.arc.color;if(n.state.cooldownUntil[color]>a|| (n.state.colorOwner[color]>=0&&n.state.colorOwner[color]!=h))++n.violations;n.state.colorOwner[color]=h;}if(o.kind=="hold")n.state.holdStartedMask|=1u<<h;}
            
            n.violations+=wrong_hand_geometry(s,v);
            n.state.futureDutyReservation=0;int reserved=0;for(const auto &tick:s.ticks)if(tick.time>b&&tick.time<=hi&&reserved++<4){double lateness=1e30;for(int hh=0;hh<2;++hh)if(arc_hand_candidate_allowed(s,s.objects[tick.object],finger(hh),tick.time)){double ready=hh==h?b:n.end[hh];auto origin=hh==h?point(v,b):n.last[hh];auto target=s.target(s.objects[tick.object],tick.time);lateness=std::min(lateness,std::max(0.,ready+std::hypot(target[0]-origin[0],target[1]-origin[1])*1000/route_peak_speed_trigger()-tick.time));}n.state.futureDutyReservation+=lateness;}
            n.state.active[h]=int(index);n.end[h]=b;n.last[h]=point(v,b);if(v!=c)n.set(index,v);
            auto key=n.state.key()+json::array({n.end,n.edits,n.erased}).dump();if(dedup.insert(key).second)next.push_back(std::move(n));
          }
          std::stable_sort(next.begin(),next.end(),[](const Node &a,const Node &b){return a.rank()<b.rank();});if(next.size()>beamWidth)next.resize(beamWidth);beam=std::move(next);if(beam.empty()||expansions>=maxBeamExpansions)break;
        }
        totalExpansions+=expansions;int replays=0;std::optional<json> best;std::tuple<int,int,std::size_t,int,int,double,int,double> bestRank{4,0,constraints(old),0,0,1e100,14,1e100};
        const auto baseMotion=measure_transition_motion(s,plan);
        const double motionLimit=std::max(route_peak_speed_trigger(),baseMotion.at("transitionPeakSpeed").is_number()?baseMotion.at("transitionPeakSpeed").get<double>():0.);
        const auto oldHits=ledger(old,"judgmentHits","judgment"),oldRisks=risks(old);std::map<PatchKey,std::vector<const ContactPatch*>> seen;
        std::vector<ContactPatch> finalists;
        for(auto &node:beam)if(!node.edits.empty()||!node.erased.empty())finalists.push_back({std::move(node.edits),std::move(node.erased),{},"state-aware-beam",node.work});
        // Prioritize operators against the defects actually present in this cluster.
        bool has_e007_judg=false,has_e007_acq=false,has_j010=false,has_e006=false,has_e001=false;
        for(const auto &e:old.at("issues")){
          double t=e.value("timeMs",e.value("startMs",0.));if(t<cl||t>ch)continue;
          auto rule=e.at("rule");has_e006|=rule=="E006";has_e001|=rule=="E001";
          has_e007_judg|=rule=="E007"&&e.value("subtype","")=="wrong-hand-judgment";
          has_e007_acq|=rule=="E007"&&e.value("subtype","")=="wrong-hand-acquisition";
        }
        for(const auto &e:old.at("timelineAudit").at("ambiguities")){
          double t=e.at("timeMs");has_j010|=t>=cl&&t<=ch;
        }
        std::vector<std::string> order;
        if(has_e007_judg)order={"joint-synchronized-entry","source-window-exclusive","crossing-avoidance-bump","grazing-trapezoid-bump","exclusive-offset","post-gray-age-reset","legal-owner-bridge","wrong-hand-early-release","wrong-hand-delay","paired-exclusive-offset","cooldown-hold-through","protected-excursion","continuous-visit-detour"};
        else if(has_e007_acq)order={"post-gray-age-reset","source-window-exclusive","joint-synchronized-entry","crossing-avoidance-bump","grazing-trapezoid-bump","exclusive-offset","legal-owner-bridge","paired-exclusive-offset","wrong-hand-early-release","wrong-hand-delay","cooldown-hold-through","protected-excursion","continuous-visit-detour"};
        else if(has_j010)order={"source-window-exclusive","exclusive-offset","paired-exclusive-offset","post-gray-age-reset","joint-synchronized-entry","wrong-hand-delay","grazing-trapezoid-bump","crossing-avoidance-bump","legal-owner-bridge","cooldown-hold-through","protected-excursion","wrong-hand-early-release","continuous-visit-detour"};
        else order={"cooldown-hold-through","protected-excursion","post-gray-age-reset","legal-owner-bridge","continuous-visit-detour","source-window-exclusive","joint-synchronized-entry","exclusive-offset","grazing-trapezoid-bump","crossing-avoidance-bump","paired-exclusive-offset","wrong-hand-early-release","wrong-hand-delay"};
        if(actionCounts["causal-owner-entry"]>0)order.insert(order.begin(),"causal-owner-entry");
        if(actionCounts["causal-source-entry"]>0)order.insert(order.begin(),"causal-source-entry");
        if(actionCounts["causal-directional-entry"]>0)order.insert(order.begin(),"causal-directional-entry");
        if(actionCounts["causal-clean-release"]>0)order.insert(order.begin(),"causal-clean-release");
        if(actionCounts["post-score-required-down"]>0)order.insert(order.begin(),"post-score-required-down");
        if(actionCounts["gray-continuation-role-exchange"]>0)order.insert(order.begin(),"gray-continuation-role-exchange");
        if(actionCounts["causal-press-center"]>0)order.insert(order.begin(),"causal-press-center");
        if(actionCounts["paired-head-repress"]>0)order.insert(order.begin(),"paired-head-repress");
        auto priority=[&](const std::string &action){return std::find(order.begin(),order.end(),action)-order.begin();};
        // Within a class, prefer paths that clear the causal contact/Arc
        // geometry over the next few phases, rather than a cheap one-ms escape.
        // This is a proposal hint only; ownership and every admission gate are
        // still decided by the bounded independent replays below.
        auto causal_samples=[&](const ContactPatch &patch){
          int count=0;
          for(const auto &e:old.at("issues"))if(e.at("rule")=="E007"){
            double t=e.value("timeMs",e.value("startMs",0.));if(t<cl||t>ch)continue;
            for(const auto &id:e.value("sources",json::array()))for(std::size_t wi=0;wi<cs.size();++wi)if(cs[wi].at("id")==id){
              const json *c=&cs[wi];for(const auto &[i,v]:patch.replace)if(i==wi)c=&v;
              for(const auto &source:e.value("sources",json::array()))for(auto oi:s.arc_objects)if(s.objects[oi].id==source){
                const auto &bad=s.objects[oi];
                for(double dt:{0.,phase,2*phase,3*phase}){double at=t+dt;if(at>bad.end||!s.present(bad,at))continue;
                  auto touches=[&](const json &v){return hand(v)==hand(cs[wi])&&v.at("startMs").get<double>()<=at&&v.at("endMs").get<double>()>at+1e-7&&s.accepts(bad,point(v,at),at);};
                  bool hit=std::find(patch.erase.begin(),patch.erase.end(),wi)==patch.erase.end()&&touches(*c);
                  for(const auto &v:patch.append)hit|=touches(v);
                  count+=hit;
                }
              }
            }
          }
          return count;
        };
        std::vector<std::pair<int,ContactPatch>> scored;
        for(auto &patch:surgical){int samples=causal_samples(patch);scored.emplace_back(samples,std::move(patch));}
        std::stable_sort(scored.begin(),scored.end(),[&](const auto &a,const auto &b){return std::tuple{priority(a.second.action),a.first,a.second.work}<std::tuple{priority(b.second.action),b.first,b.second.work};});
        surgical.clear();for(auto &row:scored)surgical.push_back(std::move(row.second));
        const auto surgicalPatches=surgical.size();
        std::vector<ContactPatch> ranked;
        std::vector<std::vector<ContactPatch>> classes(order.size());
        for(auto &patch:surgical)classes[priority(patch.action)].push_back(std::move(patch));
        // Reserve the second primary slot for the other hand when available.
        for(std::size_t cls=0;cls<2;++cls)if(classes[cls].size()>1){
          auto patch_hand=[](const ContactPatch &p){return p.replace.empty()?hand(p.append.front()):hand(p.replace.front().second);};
          int first_hand=patch_hand(classes[cls].front());
          auto other=std::find_if(std::next(classes[cls].begin()),classes[cls].end(),[&](const auto &p){return patch_hand(p)!=first_hand;});
          if(other!=classes[cls].end())std::rotate(std::next(classes[cls].begin()),other,std::next(other));
        }
        std::vector<std::size_t> cursor(order.size());
        for(std::size_t round=0;;++round){bool any=false;
          for(std::size_t cls=0;cls<classes.size();++cls){
            const int count=round==0&&cls<2?2:1;
            for(int n=0;n<count&&cursor[cls]<classes[cls].size();++n){
              ranked.push_back(std::move(classes[cls][cursor[cls]++]));any=true;
            }
          }
          if(!any)break;
        }
        if(!coarse_e007_only)for(auto &v:finalists)ranked.push_back(std::move(v));
        for(auto &patch:ranked)normalize(patch);
        json candidateAudit=json::array();
        std::string bestAction;int beamReplays=0,surgicalReplays=0;
        for(const auto &proposal:ranked){if(replays>=maxSurgicalReplays+maxBeamReplays||totalReplays>=replay_limit)break;bool isBeam=proposal.action=="state-aware-beam";if((isBeam?beamReplays:surgicalReplays)>=(isBeam?(has_e006&&residual_window?maxBeamReplays-2:maxBeamReplays):maxSurgicalReplays))continue;auto &duplicates=seen[patch_key(proposal)];
          if(std::any_of(duplicates.begin(),duplicates.end(),[&](const auto *p){return same_patch(*p,proposal);}))continue;
          duplicates.push_back(&proposal);
          json candidate=json::object();for(auto it=plan.begin();it!=plan.end();++it)if(it.key()!="contacts")candidate[it.key()]=it.value();
          candidate["contacts"]=materialize(plan.at("contacts"),proposal);
          if(candidate.at("contacts")==plan.at("contacts"))continue;
          // Reuse the unchanged base measurement and this candidate's motion.
          // The full independent continuous admission below still certifies winners.
          const auto motion=measure_transition_motion(s,candidate);
          if(motion.at("untimedDisplacements")!=0||!motion.at("transitionPeakSpeed").is_number()||motion.at("transitionPeakSpeed").get<double>()>motionLimit+1e-7)continue;
          if(isBeam)++beamReplays;else ++surgicalReplays;
          repair_checkpoint();++replays;++totalReplays;auto r=check(s,candidate);
          if(coarse_e007_only&&!preserves_actual_arc_hand_events(s,plan,old,candidate,r))continue;
          // An existing certified non-press thumb may extend only its own
          // onset prefix. Every other extra contact and the old path stay fixed.
          auto preserves_boundary=[&](const json &p,const json &report){
            if(preserves_extra_boundary(s,boundary,p,report,false))return true;
            if(proposal.action!="joint-synchronized-entry"||!boundary.hasExtras||!boundary.supported||
                report.at("physicalContactPeak").get<int>()>old.at("physicalContactPeak").get<int>()||p.at("contacts").size()!=cs.size())return false;
            int changed_thumbs=0;
            for(std::size_t i=0;i<cs.size();++i){const auto &a=cs[i],&b=p.at("contacts")[i];
              if(hand(a)>=0||a==b)continue;
              if((a.at("finger")!="L.thumb"&&a.at("finger")!="R.thumb")||!a.at("pressSource").is_null()||!b.at("pressSource").is_null()||b.at("startMs").get<double>()>=a.at("startMs").get<double>())return false;
              auto unchanged=b;unchanged["startMs"]=a.at("startMs");unchanged["path"]=a.at("path");unchanged.erase("sourceWindowExclusive");auto original=a;original.erase("sourceWindowExclusive");
              if(unchanged!=original)return false;
              json tail=json::array();for(const auto &k:b.at("path"))if(k.at("timeMs").get<double>()>=a.at("startMs").get<double>())tail.push_back(k);
              if(tail!=a.at("path"))return false;
              bool own=false;
              for(const auto &e:old.at("issues"))if(e.at("rule")=="E007")for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];
                bool named=false,declared=false;for(const auto &id:e.value("sources",json::array()))if(id==arc.id)named=true;
                for(const auto &id:a.at("sources"))if(id==arc.id)declared=true;
                double sync=std::min(e.value("timeMs",e.value("startMs",0.)),arc.time);
                if(!named||!declared||!arc_hand_allowed(arc,b.at("finger"))||std::abs(b.at("startMs").get<double>()-sync)>1e-6)continue;
                bool follows=true;for(const auto &k:b.at("path"))if(k.at("timeMs").get<double>()<a.at("startMs").get<double>()){
                  double at=k.at("timeMs");auto q=k.at("point").get<Point>(),target=s.target(arc,std::clamp(at,arc.time,arc.end));
                  if(std::hypot(q[0]-target[0],q[1]-target[1])>1e-7)follows=false;
                }
                own|=follows;
              }
              if(!own)return false;
              for(std::size_t j=0;j<cs.size();++j)if(j!=i&&p.at("contacts")[j].at("finger")==b.at("finger")&&
                  p.at("contacts")[j].at("endMs").get<double>()>b.at("startMs").get<double>()&&p.at("contacts")[j].at("startMs").get<double>()<a.at("startMs").get<double>())return false;
              ++changed_thumbs;
            }
            if(changed_thumbs!=1)return false;
            auto checked=p;checked["report"]=report;auto policy=finger_policy(s,checked,boundary.necessity);
            return policy.at("fingerScopeSupported").get<bool>()&&policy.at("sameHandGeometryCompliant").get<bool>();
          };
          bool keepsLedger=monotone(old,r,oldHits,true),keepsBoundary=keepsLedger&&preserves_boundary(candidate,r),keepsDye=keepsBoundary&&conserved(exiting,dye_state(candidate,r,hi),outgoing,hi),keepsMotion=keepsDye&&continuous_red_repair_admitted(s,plan,candidate);
          candidateAudit.push_back({{"action",proposal.action},{"constraints",constraints(r)},{"ledger",keepsLedger},{"boundary",keepsBoundary},{"outgoingDye",keepsDye},{"continuousMotion",keepsLedger&&keepsBoundary&&keepsDye?json(keepsMotion):json(nullptr)}});
          if(!keepsLedger||!keepsBoundary||!keepsDye||!keepsMotion)continue;
          if(proposal.action=="crossing-avoidance-bump"&&!includes(oldRisks,risks(r)))continue;
          if(proposal.action=="post-gray-age-reset"){
            bool cooling=false;
            for(const auto &[i,prefix]:proposal.replace)if(prefix.at("endMs").get<double>()<cs[i].at("endMs").get<double>())
              for(const auto &d:r.at("timelineAudit").at("dye"))if(d.at("kind")=="cooldown-start"&&d.value("contact",json(nullptr))==prefix.at("id")&&std::abs(d.at("timeMs").get<double>()-prefix.at("endMs").get<double>())<1e-6)cooling=true;
            if(cooling)continue;
          }
          int riskTier=1;bool riskOK=true;for(const auto &id:risks(r))if(!oldRisks.count(id)){riskTier=2;if(oldHits.count(id))riskOK=false;}
          if(!riskOK||(riskTier==2&&(missing(r)>=missing(old)||r.at("issues").size()>=old.at("issues").size()))){
            if(red_repair_phase&&constraints(r)<constraints(old)&&missing(r)<missing(old))riskTier=3;
            else continue;
          }
          json windows;
          try{windows=changed_motion_windows(plan,candidate);}
          catch(const std::invalid_argument &){
            windows=json::array();
            std::map<std::string,const json*> original;
            for(const auto &c:plan.at("contacts"))original[c.at("id")]=&c;
            for(const auto &c:candidate.at("contacts")){
              auto previous=original.find(c.at("id"));
              if(previous!=original.end()&&c==*previous->second)continue;
              if(hand(c)<0)continue;
              double a=std::max(lo-phase,c.at("startMs").get<double>()),b=std::min(hi+phase,c.at("endMs").get<double>());
              if(b>a)windows.push_back({{"contact",c.at("id")},{"startMs",a},{"endMs",b}});
            }
          }
          bool robust=true;for(auto offset:(red_repair_phase&&!repair_outer_gate()?std::vector<PhysicalOffset>{}:coherent_offsets())){OuterNominalReplay outer_probe(true);auto p=coherent_local_perturb(candidate,windows,offset);auto pr=check(s,p);
            if(!monotone(r,pr,ledger(r,"judgmentHits","judgment"),false)||!preserves_boundary(p,pr)||!conserved(exiting,dye_state(p,pr,hi),outgoing,hi)){robust=false;break;}}
          if(!robust&&!red_repair_phase)continue;
          if(constraints(r)==0)cleared[proposal.action]=cleared.value(proposal.action,0)+1;
          int robustTier=robust?0:1;
          auto rank=std::tuple{riskTier,robustTier,constraints(r),int(proposal.action=="causal-clean-release"||proposal.action=="causal-directional-entry"||proposal.action=="causal-source-entry"||proposal.action=="causal-owner-entry"),int(!proposal.append.empty()||!proposal.erase.empty()||proposal.action=="wrong-hand-delay"||proposal.action=="wrong-hand-early-release"),motion.at("transitionSpeedExcess").get<double>(),int(priority(proposal.action)),proposal.work};
          if(rank<bestRank){bestAction=proposal.action;bestRank=rank;candidate["report"]=r;best=std::move(candidate);if(coarse_e007_only)break;}
        }
        json dyeReplanAudit=json::array();
        if(!best&&residual_window&&has_e006&&!coarse_e007_only&&hi-lo>=240&&replays<=maxSurgicalReplays+maxBeamReplays-2&&totalReplays<=replay_limit-2){
          auto rebuilt=replan_window(s,replan_contacts(plan),plan,old,{lo+120,hi-120,120},ReplanReason::Dye,dyeReplanAudit);
          int used=0;for(const auto &row:dyeReplanAudit)used+=row.value("nativeReplays",0);replays+=used;totalReplays+=used;
          if(rebuilt){auto candidate=plan;candidate["contacts"]=rebuilt->plan.at("contacts");candidate["report"]=rebuilt->report;
            if(monotone(old,rebuilt->report,oldHits,true)&&includes(oldRisks,risks(rebuilt->report))&&preserves_extra_boundary(s,boundary,candidate,rebuilt->report,false)&&
                conserved(exiting,dye_state(candidate,rebuilt->report,hi),outgoing,hi)&&continuous_red_repair_admitted(s,plan,candidate)){
              best=std::move(candidate);bestAction="dye-window-replan";
            }
          }
        }
        records.push_back({{"round",round},{"cluster",ci},{"tier",tier},{"actionPriority",order},{"defectProfile",{{"e007Judgment",has_e007_judg},{"e007Acquisition",has_e007_acq},{"j010",has_j010},{"e006",has_e006},{"e001",has_e001}}},{"window",{lo,hi}},{"contacts",contacts.size()},{"surgicalPatches",surgicalPatches},{"candidateAudit",candidateAudit},{"dyeReplanAudit",dyeReplanAudit},{"upstreamDyeCandidates",causal_errors.size()},{"pairedPatchesGenerated",paired},{"maximumContactVariants",maxVariants},{"beamExpansions",expansions},{"beamSurvivors",beam.size()},{"finalistReplays",replays},{"accepted",bool(best)},{"action",bestAction}});
        if(best){actions[bestAction]=actions.value(bestAction,0)+1;plan=std::move(*best);
          if(bestAction=="joint-synchronized-entry"&&boundary.hasExtras)boundary=freeze_extra_boundary(s,plan,coarse_e007_only);
          changed=progress=true;++accepted;break;}
      }
    }if(!progress||constraints(plan.at("report"))==0)break;
  }}catch(const RepairDeadlineReached &){records.push_back({{"skipReason","outer-emergency-fuse"}});}
  finish();return changed?std::optional<json>(plan):std::nullopt;
}
std::vector<ReplanContact> replan_contacts(const json &plan){
  std::vector<ReplanContact> out;out.reserve(plan.at("contacts").size());
  for(const auto &c:plan.at("contacts")){
    ReplanContact v;v.id=c.at("id");v.finger=c.at("finger");v.begin_ms=c.at("startMs");v.end_ms=c.at("endMs");v.original_index=out.size();
    if(!c.at("pressSource").is_null())v.press_source=c.at("pressSource").get<std::string>();
    for(const auto &id:c.at("sources"))v.sources.push_back(id.get<std::string>());
    for(const auto &k:c.at("path"))v.knots.push_back({k.at("timeMs"),k.at("point").get<Point>()});
    out.push_back(std::move(v));
  }return out;
}

namespace {
struct CoupledPlateau {json plan;std::vector<ReplanAssignment> assignments;};
// A common Source-group end separates a dense two-hand tail from a fresh
// pair of one-tick controls. Propose the two tails, real releases and later
// real downs together; no box, ownership or margin is granted by this fit.
std::vector<CoupledPlateau> terminal_plateaus(const judgment::Source &s,const json &plan,const json &report,
    const json &motion,double region_start,double region_end,double lo,double hi,double phase){
  constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
  const double margin=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const bool mirror=source_search_mirror(s);
  std::map<std::string,std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)objects[s.objects[i].id]=i;
  std::vector<std::array<const judgment::ColorGroup*,2>> pairs;
  for(const auto &a:s.color_groups)if(a.color==0&&a.end>=region_start-4*phase&&a.end<=region_end+4*phase)
    for(const auto &b:s.color_groups)if(b.color==1&&std::abs(a.end-b.end)<=eps)pairs.push_back({&a,&b});
  std::stable_sort(pairs.begin(),pairs.end(),[&](const auto &a,const auto &b){return std::tuple{a[0]->end,source_search_key(s.objects[a[0]->last],mirror).dump()}<std::tuple{b[0]->end,source_search_key(s.objects[b[0]->last],mirror).dump()};});
  if(pairs.size()>16)pairs.resize(16);
  std::vector<CoupledPlateau> out;
  for(const auto &groups:pairs){repair_checkpoint();if(out.size()>=4)break;
    const double reset=groups[0]->end,release=reset+phase+1,dwell=2*phase+4;
    auto end0=s.target(s.objects[groups[0]->last],reset),end1=s.target(s.objects[groups[1]->last],reset);
    if(compat::hypot(end0[0]-end1[0],end0[1]-end1[1])>eps||release+6*phase+dwell>hi)continue;
    double hot=1e30;
    for(const auto &r:motion.at("yellowRegions"))if((r.at("finger")=="L.index"||r.at("finger")=="R.index")&&
        r.at("startMs").get<double>()<=region_end&&r.at("endMs").get<double>()>=region_start&&
        r.at("startMs").get<double>()<reset-3*phase&&r.at("endMs").get<double>()>=reset-4*phase&&r.at("endMs").get<double>()<=reset+4*phase)
      hot=std::min(hot,r.at("startMs").get<double>());
    const double begin=hot-5*phase;
    if(hot==1e30||begin<lo||begin+phase>=reset-phase)continue;
    std::array<std::set<std::size_t>,2> members;
    std::array<std::optional<std::size_t>,2> head,prefix,incoming,receiver;
    bool valid=true;
    for(int side:{0,1}){
      members[side].insert(groups[side]->members.begin(),groups[side]->members.end());
      for(auto oi:groups[side]->members){const auto &o=s.objects[oi];
        if(o.kind=="arc"&&!o.auxiliary&&o.ticks.size()==1&&std::abs(o.time-hot)<=2*phase&&o.end-o.time<=4*phase&&
            (!head[side]||std::tuple{std::abs(o.time-hot),o.time,source_search_key(o,mirror).dump()}<std::tuple{std::abs(s.objects[*head[side]].time-hot),s.objects[*head[side]].time,source_search_key(s.objects[*head[side]],mirror).dump()}))head[side]=oi;
      }
      const std::string own=finger(side);
      for(std::size_t i=0;i<plan.at("contacts").size();++i){const auto &c=plan.at("contacts")[i];
        if(c.at("finger")!=own||!c.at("pressSource").is_null()||c.at("startMs").get<double>()>=begin||c.at("endMs").get<double>()<hot)continue;
        std::set<std::size_t> credited;
        for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()>=begin&&h.at("timeMs").get<double>()<reset&&objects.count(h.at("source"))){
          auto oi=objects.at(h.at("source"));if(members[side].count(oi)&&s.objects[oi].ticks.size()==1)credited.insert(oi);
        }
        if(credited.size()>=4&&(!prefix[side]||c.at("startMs")>plan.at("contacts")[*prefix[side]].at("startMs")))prefix[side]=i;
      }
      std::set<std::pair<std::size_t,std::size_t>> following;
      for(const auto &h:report.at("judgmentHits"))if(objects.count(h.at("source"))){auto oi=objects.at(h.at("source"));const auto &o=s.objects[oi];
        if(o.kind!="arc"||o.auxiliary||o.ticks.size()!=1||members[side].count(oi)||!arc_hand_allowed(o,own)||std::abs(o.time-reset)>eps||o.end>hi)continue;
        for(std::size_t i=0;i<plan.at("contacts").size();++i)if(plan.at("contacts")[i].at("id")==h.at("contact")&&plan.at("contacts")[i].at("finger")==own)following.insert({oi,i});
      }
      if(following.size()==1){incoming[side]=following.begin()->first;receiver[side]=following.begin()->second;}
      valid&=head[side].has_value()&&prefix[side].has_value()&&incoming[side].has_value()&&receiver[side].has_value();
    }
    if(!valid)continue;
    auto h0=s.target(s.objects[*head[0]],s.objects[*head[0]].time),h1=s.target(s.objects[*head[1]],s.objects[*head[1]].time);
    if(std::abs(s.objects[*head[0]].time-s.objects[*head[1]].time)>phase||compat::hypot(h0[0]-h1[0],h0[1]-h1[1])>rx)continue;
    const double center=(h0[0]+h1[0])/2,y=(h0[1]+h1[1])/2+ry*margin;
    std::array<double,2> direction;
    for(int side:{0,1}){const auto &o=s.objects[*head[side]];double dx=s.target(o,std::min(o.end,o.time+phase))[0]-center;
      if(std::abs(dx)<=eps)valid=false;direction[side]=dx<0?-1.:1.;
      const auto &c=plan.at("contacts")[*receiver[side]];
      if(!c.at("pressSource").is_null())valid=false;
      if(*receiver[side]!=*prefix[side]&&(c.at("sources").size()!=1||c.at("sources")[0]!=s.objects[*incoming[side]].id||c.at("startMs").get<double>()<lo||c.at("endMs").get<double>()>hi))valid=false;
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==plan.at("contacts")[*prefix[side]].at("id")&&h.at("timeMs").get<double>()>reset&&h.at("source")!=s.objects[*incoming[side]].id)valid=false;
    }
    if(!valid||direction[0]==direction[1]||std::abs(s.objects[*incoming[0]].end-s.objects[*incoming[1]].end)>eps)continue;
    std::optional<double> down;
    for(auto a:s.windows(s.ticks[s.objects[*incoming[0]].ticks.front()]))for(auto b:s.windows(s.ticks[s.objects[*incoming[1]].ticks.front()])){
      double low=std::max({a[0]+phase,b[0]+phase,reset+6*phase+1}),high=std::min({a[1]-phase-dwell,b[1]-phase-dwell,hi-dwell});
      if(low<=high&&(!down||low<*down))down=low;
    }
    if(!down)continue;
    CoupledPlateau candidate{plan,{}};
    for(int side:{0,1}){const auto ci=*prefix[side],ri=*receiver[side],oi=*incoming[side];const auto &old=plan.at("contacts")[ci];auto &c=candidate.plan["contacts"][ci];
      Point plateau{center+direction[side]*rx*(1+2*margin),y},tail{(end0[0]+end1[0])/2+direction[side]*rx*.5,y};
      json path=json::array();for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
      for(const auto &[t,q]:std::vector<std::pair<double,Point>>{{begin,point(old,begin)},{begin+phase,plateau},{reset-phase,plateau},{reset,tail},{release,tail}})path.push_back({{"timeMs",t},{"point",q}});
      c["path"]=path;c["endMs"]=release;c.erase("sourceWindowExclusive");
      auto &ids=c["sources"];ids.erase(std::remove(ids.begin(),ids.end(),json(s.objects[oi].id)),ids.end());
      const std::string id=ri==ci?old.at("id").get<std::string>()+".paired-terminal-"+s.objects[oi].id:plan.at("contacts")[ri].at("id").get<std::string>();
      if(ri==ci&&std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const auto &v){return v.at("id")==id;})){valid=false;break;}
      const auto q=s.target(s.objects[oi],*down);json next={{"id",id},{"finger",finger(side)},{"startMs",*down},{"endMs",*down+dwell},{"pressSource",nullptr},{"sources",json::array({s.objects[oi].id})},{"path",json::array({json{{"timeMs",*down},{"point",q}},json{{"timeMs",*down+dwell},{"point",q}}})}};
      if(ri==ci)candidate.plan["contacts"].push_back(next);else candidate.plan["contacts"][ri]=next;
      candidate.assignments.push_back({groups[side]->last,ci,finger(side),begin,release});candidate.assignments.push_back({oi,ri,finger(side),*down,*down+dwell});
    }
    if(valid)out.push_back(std::move(candidate));
  }return out;
}
}

std::optional<ReplanResult> replan_window(const judgment::Source &s,const std::vector<ReplanContact> &contacts,
    const json &native_plan,const json &baseline_report,ReplanWindow window,ReplanReason reason,json &audit){
  const bool mirror=source_search_mirror(s);
  auto frame=[&](Point p){auto x=static_cast<long long>(std::nearbyint(p[0]*1e9));p[0]=double(mirror?1000000000LL-x:x)/1e9;return p;};
  auto position=[](const ReplanContact &c,double t){
    auto it=std::upper_bound(c.knots.begin(),c.knots.end(),t,[](double t,const ReplanKnot &k){return t<k.time_ms;});
    if(it==c.knots.begin())return it->point;
    if(it==c.knots.end())return c.knots.back().point;
    const auto &a=*std::prev(it);double f=(t-a.time_ms)/(it->time_ms-a.time_ms);
    return Point{a.point[0]+f*(it->point[0]-a.point[0]),a.point[1]+f*(it->point[1]-a.point[1])};
  };
  double lo=window.region_start-std::clamp(window.buffer_ms,120.,250.),hi=window.region_end+std::clamp(window.buffer_ms,120.,250.);
  // Motion keeps the full buffered calendar, including idle release tails.
  // Dye repair retains its original discrete boundary pins.
  for(const auto &c:contacts)if(reason!=ReplanReason::Motion&&c.press_source){double t=c.begin_ms;
    if(t<window.region_start&&t>lo)lo=t;
    if(t>window.region_end&&t<hi)hi=t;
  }
  // A receiving controller may span the outgoing seam without having any
  // duty at the new down. Include its finite suffix so a real re-press can
  // inherit that suffix; the entering prefix and outgoing path stay frozen.
  for(const auto &c:contacts)if(reason==ReplanReason::Motion&&(c.finger=="L.index"||c.finger=="R.index")&&
      c.begin_ms<window.region_end&&c.end_ms>window.region_start&&c.end_ms<=window.region_end+1000)
    hi=std::max(hi,c.end_ms);
  if(reason==ReplanReason::Motion)for(const auto &c:contacts)if((c.finger=="L.index"||c.finger=="R.index")&&c.press_source&&
      c.begin_ms<window.region_start&&c.end_ms>window.region_end&&window.region_start-c.begin_ms<=1000)
    lo=std::min(lo,c.begin_ms-judgment::definition("techniques").at("margin").at("phaseMs").get<double>());
  json record={{"reason",reason==ReplanReason::Motion?"Motion":"Dye"},{"windowMs",{lo,hi}},{"beamWidth",12},{"nativeReplays",0},{"nativeReplayMode","nominal-only"},{"accepted",false}};
  std::vector<ReplanBoundary> pins;
  for(std::size_t i=0;i<contacts.size();++i)for(double t:{lo,hi})if(contacts[i].begin_ms<t&&contacts[i].end_ms>t)
    pins.push_back({i,t,position(contacts[i],t),contacts[i].finger});
  record["boundaryPins"]=pins.size();
  std::map<std::string,std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)objects.emplace(s.objects[i].id,i);
  struct Duty {std::size_t object;double time;};
  std::map<std::string,std::vector<Duty>> duties;
  for(const auto &h:baseline_report.at("judgmentHits"))if(objects.count(h.at("source"))){auto oi=objects.at(h.at("source"));if(s.objects[oi].kind=="arc"||s.objects[oi].kind=="hold")duties[h.at("contact")].push_back({oi,h.at("timeMs")});}
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  struct Task {std::size_t object,donor;bool shared;double begin,end;};std::vector<Task> tasks;
  for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];if(c.finger!="L.index"&&c.finger!="R.index")continue;
    if(c.press_source){auto it=objects.find(*c.press_source);if(it!=objects.end()){const auto &o=s.objects[it->second];
      if((o.kind=="tap"||o.kind=="sky")&&c.begin_ms>=lo&&c.begin_ms+8<=hi){
        bool continuous=false;for(const auto &d:duties[c.id])continuous|=s.objects[d.object].kind=="arc"||s.objects[d.object].kind=="hold";
        if(continuous||c.end_ms<=hi)tasks.push_back({it->second,i,continuous,c.begin_ms,continuous?c.begin_ms+8:c.end_ms});
      }
    }}
    std::set<std::size_t> holds;for(const auto &d:duties[c.id])if(s.objects[d.object].kind=="hold"&&d.time>=lo&&d.time<=hi)holds.insert(d.object);
    for(auto oi:holds){bool shared=false;double first=hi,last=lo;for(const auto &d:duties[c.id]){
        shared|=d.object!=oi;if(d.object==oi&&d.time>=lo&&d.time<=hi){first=std::min(first,d.time);last=std::max(last,d.time);}}
      if(!shared&&c.begin_ms>=lo&&c.end_ms<=hi)tasks.push_back({oi,i,false,c.begin_ms,c.end_ms});
      else if(shared){double a=std::max({lo,c.begin_ms,first-phase-4}),b=std::min({hi,c.end_ms,last+phase+4});if(b>a)tasks.push_back({oi,i,true,a,b});}
    }
  }
  std::stable_sort(tasks.begin(),tasks.end(),[&](const Task &a,const Task &b){
    const auto &x=contacts[a.donor],&y=contacts[b.donor];
    return std::tuple{s.objects[a.object].time,source_search_key(s.objects[a.object],mirror).dump(),int(x.finger=="R.index")^int(mirror),x.begin_ms,x.end_ms,frame(position(x,x.begin_ms))}<
           std::tuple{s.objects[b.object].time,source_search_key(s.objects[b.object],mirror).dump(),int(y.finger=="R.index")^int(mirror),y.begin_ms,y.end_ms,frame(position(y,y.begin_ms))};
  });
  if(tasks.size()>24)tasks.resize(24);
  record["tasks"]=tasks.size();
  if(tasks.empty()&&reason!=ReplanReason::Motion){record["beamExpansions"]=0;audit.push_back(std::move(record));return {};}
  struct State {
    std::map<std::size_t,ReplanContact> edits;std::vector<ReplanContact> added;std::vector<ReplanAssignment> assignments;
    int missing=0,conflicts=0,fast=0,rapid=0;double excess=0,work=0;
    bool short_arc_release=false,short_arc_hold=false,coupled_plateau=false,smoothed_press=false;
    auto rank()const{return std::tuple{missing+conflicts,fast,excess,rapid,work};}
  };
  auto get=[&](const State &n,std::size_t i)->const ReplanContact&{auto it=n.edits.find(i);return it==n.edits.end()?contacts[i]:it->second;};
  const double trigger=route_peak_speed_trigger();
  auto evaluate=[&](State &n){
    n.missing=0;n.conflicts=0;n.fast=0;n.rapid=0;n.excess=0;n.work=0;
    std::vector<const ReplanContact*> order;order.reserve(contacts.size()+n.added.size());
    for(std::size_t i=0;i<contacts.size();++i)order.push_back(&get(n,i));
    for(const auto &c:n.added)order.push_back(&c);
    std::stable_sort(order.begin(),order.end(),[&](const auto *a,const auto *b){return std::tuple{a->begin_ms,int(a->finger=="R.index")^int(mirror),a->end_ms,frame(a->knots.front().point)}<std::tuple{b->begin_ms,int(b->finger=="R.index")^int(mirror),b->end_ms,frame(b->knots.front().point)};});
    std::map<std::string,const ReplanContact*> previous;
    auto discrete=[&](const ReplanContact &c){
      if(!c.press_source||!objects.count(*c.press_source))return false;
      const auto &o=s.objects[objects.at(*c.press_source)];if(o.kind!="tap"&&o.kind!="sky")return false;
      for(const auto &id:c.sources)if(objects.count(id)){const auto &d=s.objects[objects.at(id)];if(d.kind=="arc"||d.kind=="hold")return false;}
      return true;
    };
    auto short_hold=[&](const ReplanContact &c){
      if(c.press_source||c.end_ms-c.begin_ms>8||c.sources.empty())return false;
      for(const auto &id:c.sources)if(!objects.count(id)||s.objects[objects.at(id)].kind!="hold")return false;
      return true;
    };
    auto press=[&](const ReplanContact &c){if(!c.press_source||!objects.count(*c.press_source))return false;const auto &kind=s.objects[objects.at(*c.press_source)].kind;return kind=="tap"||kind=="sky";};
    auto segment=[&](Point a,Point b,double dt){a=frame(a);b=frame(b);double d=compat::hypot(b[0]-a[0],b[1]-a[1]);if(dt<=0){if(d>1e-7)++n.conflicts;return;}
      double v=d*1000/dt;if(v>trigger+1e-7){++n.fast;n.excess+=(v-trigger)*dt/1000;}n.work+=d*d*1000/dt;};
    for(const auto *c:order){if(c->finger!="L.index"&&c->finger!="R.index")continue;
      auto it=previous.find(c->finger);if(it!=previous.end()){const auto &p=*it->second;if(p.end_ms>c->begin_ms+1e-7)++n.conflicts;
        segment(p.knots.back().point,c->knots.front().point,c->begin_ms-p.end_ms);
        const bool hold_repress=short_hold(p)&&press(*c);
        if(((discrete(p)&&discrete(*c))||hold_repress)&&c->begin_ms-p.begin_ms>0&&c->begin_ms-p.begin_ms<90){
          const double end=hold_repress?std::min(c->end_ms,c->begin_ms+8):c->end_ms;
          bool idle=true;for(const auto *other:order)if(other->finger!=c->finger&&(other->finger=="L.index"||other->finger=="R.index")&&other->begin_ms<end&&other->end_ms>p.begin_ms){idle=false;break;}
          if(idle)++n.rapid;
        }
      }
      for(std::size_t j=1;j<c->knots.size();++j)segment(c->knots[j-1].point,c->knots[j].point,c->knots[j].time_ms-c->knots[j-1].time_ms);
      previous[c->finger]=c;
      for(const auto &id:c->sources)if(objects.count(id)){
        const auto &o=s.objects[objects.at(id)];if(arc_hand_allowed(o,c->finger))continue;
        bool observed=false,allowed=true;for(const auto &d:duties[c->id])if(d.object==objects.at(id)){
          observed=true;allowed&=arc_hand_candidate_allowed(s,o,c->finger,std::clamp(d.time,c->begin_ms,c->end_ms));
        }
        if(!observed)allowed=arc_hand_candidate_allowed(s,o,c->finger,std::clamp(o.time,c->begin_ms,c->end_ms));
        if(!allowed)++n.conflicts;
      }
    }
    // A cheap duty/dye estimate precedes the speed/work objective. Actual
    // scoring and acquisition remain the native finalist replay's decision.
    auto covers=[&](const ReplanContact &c,const Duty &d){return d.time>=c.begin_ms&&d.time<=c.end_ms&&arc_hand_candidate_allowed(s,s.objects[d.object],c.finger,d.time)&&s.accepts(s.objects[d.object],position(c,d.time),d.time);};
    for(const auto &[i,c]:n.edits)for(const auto &d:duties[contacts[i].id]){
      bool retained=covers(c,d);for(const auto &[other_i,other]:n.edits)if(other_i!=i&&!retained)retained=covers(other,d);for(const auto &extra:n.added)if(!retained)retained=covers(extra,d);
      if(!retained)++n.missing;
    }
    for(const auto &c:n.added)for(auto oi:s.arc_objects){const auto &o=s.objects[oi];
      if(!o.auxiliary&&!arc_hand_candidate_allowed(s,o,c.finger,c.begin_ms)&&s.present(o,c.begin_ms)&&s.accepts(o,c.knots.front().point,c.begin_ms))++n.missing;
    }
  };
  auto split=[&](const State &n,const Task &task,bool handoff=false)->std::optional<State>{
    for(const auto &assignment:n.assignments)if(assignment.donor==task.donor)return {};
    State next=n;const auto &old=get(n,task.donor);std::string receiver=old.finger=="L.index"?"R.index":"L.index";
    auto moved=old;
    if(task.shared){
      moved.id=old.id+".eco."+std::to_string(task.object)+"."+std::to_string(task.begin)+"."+std::to_string(task.end);moved.original_index.reset();moved.finger=receiver;moved.begin_ms=task.begin;moved.end_ms=task.end;
      const bool discrete=s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky";
      moved.sources={s.objects[task.object].id};moved.press_source=discrete?std::optional<std::string>(s.objects[task.object].id):std::nullopt;
      // Preserve the original selected down clock and press geometry. Rebuild
      // its dwell as a real stationary contact, with a real lift at its end.
      // A detached press is an independent duty. Its authored center gives
      // a full TA margin and avoids inheriting an Arc-biased shared down.
      auto q=discrete&&reason!=ReplanReason::Motion?position(old,old.begin_ms):frame(frame(s.target(s.objects[task.object],task.begin)));
      moved.knots={{task.begin,q},{task.end,q}};
      auto donor=old;if(discrete)donor.press_source.reset();
      bool outside_duty=false;for(const auto &d:duties[old.id])if(d.object==task.object&&(d.time<task.begin||d.time>task.end))outside_duty=true;
      if(discrete||!outside_duty)donor.sources.erase(std::remove(donor.sources.begin(),donor.sources.end(),s.objects[task.object].id),donor.sources.end());
      std::vector<std::size_t> continuous;for(const auto &id:donor.sources)if(objects.count(id)){
        auto oi=objects.at(id);if(oi!=task.object&&(s.objects[oi].kind=="arc"||s.objects[oi].kind=="hold"))continuous.push_back(oi);
      }
      if(continuous.empty())return {};
      std::stable_sort(continuous.begin(),continuous.end(),[&](auto a,auto b){return source_search_key(s.objects[a],mirror).dump()<source_search_key(s.objects[b],mirror).dump();});
      const double a=std::max(lo,old.begin_ms),b=std::min(hi,old.end_ms);
      // Use actual scoring clocks and their Source windows. Sampling every
      // authored segment boundary would force jumps between disconnected Arcs
      // even where neither segment has a scoring duty.
      std::map<double,std::vector<std::size_t>> anchors;
      for(const auto &d:duties[old.id]){
        if(d.object==task.object&&d.time>=task.begin&&d.time<=task.end)continue;
        if(d.time<a||d.time>b)continue;
        anchors[d.time].push_back(d.object);
        const auto &o=s.objects[d.object];
        if(handoff&&o.kind=="hold")continue;
        for(auto ti:o.ticks){const auto &tick=s.ticks[ti];bool owns=false;for(auto w:s.windows(tick))if(d.time>=w[0]-1e-7&&d.time<=w[1]+1e-7)owns=true;if(!owns)continue;
          for(double t:{d.time-phase,d.time+phase})if(t>a&&t<b&&s.present(o,t)){
            bool inside=false;for(auto w:s.windows(tick))inside|=t>=w[0]&&t<=w[1];if(inside)anchors[t].push_back(d.object);
          }
        }
      }
      anchors[a];anchors[b];
      if(donor.press_source&&old.begin_ms+8>a&&old.begin_ms+8<b)anchors[old.begin_ms+8];
      std::vector<ReplanKnot> path;for(const auto &k:old.knots)if(k.time_ms<a)path.push_back(k);
      for(const auto &[t,owners]:anchors){
        Point q{};bool pinned=false;for(const auto &pin:pins)if(pin.contact==task.donor&&pin.time_ms==t){q=pin.point;pinned=true;break;}
        if(donor.press_source&&t<=old.begin_ms+8){q=position(old,t);pinned=true;}
        if(!pinned){
          auto active=owners;std::stable_sort(active.begin(),active.end(),[&](auto x,auto y){return source_search_key(s.objects[x],mirror).dump()<source_search_key(s.objects[y],mirror).dump();});active.erase(std::unique(active.begin(),active.end()),active.end());
          if(active.empty()){
            auto nearest=continuous.front();double gap=1e100;for(auto oi:continuous){const auto &o=s.objects[oi];double d=std::max({o.time-t,t-o.end,0.});if(d<gap){gap=d;nearest=oi;}}
            const auto &o=s.objects[nearest];q=frame(s.target(o,std::clamp(t,o.time,o.end)));
          }else{
            for(auto oi:active){auto p=frame(s.target(s.objects[oi],t));q[0]+=p[0]/active.size();q[1]+=p[1]/active.size();}
            auto raw=frame(q);for(auto oi:active)if(!s.accepts(s.objects[oi],raw,t))return {};
          }
          q=frame(q);
        }
        path.push_back({t,q});
      }
      for(const auto &k:old.knots)if(k.time_ms>b)path.push_back(k);
      if(handoff){
        struct Bound {Point low{-1e30,-1e30},high{1e30,1e30};};
        std::vector<Bound> bounds(path.size());
        for(std::size_t i=0;i<path.size();++i){auto &k=path[i];auto &bound=bounds[i];
          if(k.time_ms<=a||k.time_ms>=b){bound.low=bound.high=frame(k.point);continue;}
          if(auto it=anchors.find(k.time_ms);it!=anchors.end())for(auto oi:it->second){const auto &o=s.objects[oi];auto q=frame(s.target(o,k.time_ms));
            Point low,high;if(o.kind=="hold"){low={q[0]-.25+1.9/8.5*.2,-1e30};high={q[0]+.25-1.9/8.5*.2,(1+4.5*.4)/8.5-2.5/8.5*.2};}
            else{low={q[0]-1.9/8.5*.8,q[1]-2.5/8.5*.8};high={q[0]+1.9/8.5*.8,q[1]+2.5/8.5*.8};}
            for(int d=0;d<2;++d){bound.low[d]=std::max(bound.low[d],low[d]);bound.high[d]=std::min(bound.high[d],high[d]);if(bound.low[d]>bound.high[d])return {};}
          }
        }
        for(auto &k:path)k.point=frame(k.point);
        for(int pass=0;pass<96;++pass)for(int reverse:{0,1})for(std::size_t j=1;j+1<path.size();++j){auto i=reverse?path.size()-1-j:j;if(path[i].time_ms<=a||path[i].time_ms>=b)continue;
          double l=1/(path[i].time_ms-path[i-1].time_ms),r=1/(path[i+1].time_ms-path[i].time_ms);
          for(int d=0;d<2;++d)path[i].point[d]=std::clamp((l*path[i-1].point[d]+r*path[i+1].point[d])/(l+r),bounds[i].low[d],bounds[i].high[d]);
        }
        for(auto &k:path)k.point=frame(k.point);
      }
      donor.knots=std::move(path);next.edits[task.donor]=std::move(donor);next.added.push_back(moved);
    }else{
      // Isolated discrete/Hold tasks retain their real path, press and release.
      moved.finger=receiver;next.edits[task.donor]=moved;
      if(s.objects[task.object].kind=="hold"&&!moved.press_source){
        const double shift=task.begin-moved.begin_ms;
        moved.begin_ms+=shift;moved.end_ms+=shift;for(auto &k:moved.knots)k.time_ms+=shift;
        next.edits[task.donor]=moved;
      }
    }
    if(reason==ReplanReason::Motion&&(s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky")){
      bool continuation=false;
      auto install=[&]{if(task.shared)next.added.back()=moved;else next.edits[task.donor]=moved;};
      for(std::size_t ri=0;ri<contacts.size();++ri){if(ri==task.donor)continue;const auto receiving=get(next,ri);
        if(receiving.finger!=receiver||receiving.begin_ms>=moved.end_ms||receiving.end_ms<=moved.begin_ms)continue;
        bool arc_controller=false;for(const auto &id:receiving.sources)if(objects.count(id))arc_controller|=s.objects[objects.at(id)].kind=="arc";
        if(!arc_controller)return {};
        const double clearance=std::max(20.,phase)+4;
        const double cut=moved.begin_ms-clearance;
        if(cut<=std::max(lo,receiving.begin_ms+8)||receiving.end_ms>hi)return {};
        if(receiving.press_source&&receiving.begin_ms+8+clearance>cut)return {};
        // All earlier duties retain a complete release shoulder. Later ones
        // belong to the re-pressed controller, including its outgoing pin.
        double first=receiving.end_ms;bool future=false;
        for(const auto &d:duties[receiving.id]){
          if(d.time<moved.begin_ms){if(d.time+clearance>cut)return {};}
          else{first=std::min(first,d.time);future=true;}
        }
        if(!future)return {};
        auto prefix=receiving;prefix.end_ms=cut;prefix.knots.clear();
        for(const auto &k:receiving.knots)if(k.time_ms<cut)prefix.knots.push_back(k);
        prefix.knots.push_back({cut,position(receiving,cut)});
        if(prefix.press_source&&objects.count(*prefix.press_source)){
          const auto &press=s.objects[objects.at(*prefix.press_source)];
          if((press.kind=="tap"||press.kind=="sky")&&!press.ticks.empty())for(auto w:s.windows(s.ticks[press.ticks.front()])){
            const double a=std::max(lo,w[0]+phase),b=std::min(cut-8,w[1]-phase);if(a>b)continue;
            const double down=std::clamp(press.time,a,b);
            if(std::abs(prefix.begin_ms-down)<1e-7)break;
            // A modified receiver will be stressed again as part of the final
            // cumulative plan. Center its original real press now, rather than
            // retaining a 20 ms early down that fails the later -20 ms probe.
            const auto q=frame(frame(s.target(press,down)));
            prefix.begin_ms=down;prefix.knots={{down,q},{down+8,q}};
            for(const auto &k:receiving.knots)if(k.time_ms>down+8&&k.time_ms<cut)prefix.knots.push_back(k);
            prefix.knots.push_back({cut,position(receiving,cut)});break;
          }
        }
        next.edits[ri]=std::move(prefix);
        auto q=frame(frame(s.target(s.objects[task.object],moved.begin_ms)));
        // Center the detached down in its touch box. The continuation meets
        // the original receiver before the first retained scoring shoulder.
        const double join=std::max(moved.begin_ms+8,first-clearance);
        if(join>=receiving.end_ms)return {};
        moved.end_ms=receiving.end_ms;moved.knots={{moved.begin_ms,q},{moved.begin_ms+8,q}};
        if(join>moved.begin_ms+8)moved.knots.push_back({join,position(receiving,join)});
        for(const auto &k:receiving.knots)if(k.time_ms>join)moved.knots.push_back(k);
        for(const auto &id:receiving.sources)if(std::find(moved.sources.begin(),moved.sources.end(),id)==moved.sources.end())moved.sources.push_back(id);
        continuation=true;install();
      }
      if(!continuation){
        const double clearance=std::max(20.,phase)+4;
        const ReplanContact *before=nullptr,*after=nullptr;std::optional<std::size_t> before_index;
        for(std::size_t i=0;i<contacts.size();++i){if(i==task.donor)continue;const auto &c=get(next,i);if(c.finger!=receiver)continue;
          if(c.end_ms<=moved.begin_ms&&(!before||c.end_ms>before->end_ms)){before=&c;before_index=i;}
          if(c.begin_ms>=moved.end_ms&&(!after||c.begin_ms<after->begin_ms))after=&c;
        }
        // An idle tail has no scoring obligation. Release it with a full
        // phase shoulder instead of charging a new down for the entire tail.
        if(before&&before_index&&!duties[before->id].empty()){
          double last=before->begin_ms+8;for(const auto &d:duties[before->id])last=std::max(last,d.time+clearance);
          if(last>=lo&&last+clearance<moved.begin_ms&&last<before->end_ms){
            auto trimmed=*before;trimmed.end_ms=last;trimmed.knots.clear();
            for(const auto &k:before->knots)if(k.time_ms<last)trimmed.knots.push_back(k);
            trimmed.knots.push_back({last,position(*before,last)});next.edits[*before_index]=std::move(trimmed);before=&get(next,*before_index);
          }
        }
        Point desired{};double weight=0;
        if(before&&moved.begin_ms>before->end_ms){double w=1/(moved.begin_ms-before->end_ms);auto q=frame(before->knots.back().point);for(int d=0;d<2;++d)desired[d]+=w*q[d];weight+=w;}
        if(after&&after->begin_ms>moved.end_ms){double w=1/(after->begin_ms-moved.end_ms);auto q=frame(after->knots.front().point);for(int d=0;d<2;++d)desired[d]+=w*q[d];weight+=w;}
        const auto &o=s.objects[task.object];auto center=frame(s.target(o,moved.begin_ms));
        if(weight)for(int d=0;d<2;++d)desired[d]/=weight;else desired=center;
        if(task.shared&&!handoff)desired=center;
        const double rx=1.9/8.5,ry=2.5/8.5;
        const double inset=2*judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
        Point low,high;
        if(o.kind=="tap"){low={center[0]-.25+rx*inset,-1e30};high={center[0]+.25-rx*inset,(1+4.5*.4)/8.5-ry*inset};}
        else{low={center[0]-rx*o.width+rx*inset,center[1]-ry+ry*inset};high={center[0]+rx*o.width-rx*inset,center[1]<=5.5/8.5?1e30:center[1]+ry-ry*inset};}
        for(int d=0;d<2;++d)desired[d]=std::clamp(desired[d],low[d],high[d]);
        const auto q=frame(desired);for(auto &k:moved.knots)k.point=q;
        install();
      }
    }
    if(handoff&&task.shared&&s.objects[task.object].kind=="hold"){
      for(std::size_t ri=0;ri<contacts.size();++ri){const auto &receiver_contact=get(next,ri);
        if(ri==task.donor||receiver_contact.finger!=receiver||receiver_contact.begin_ms>task.begin||receiver_contact.end_ms<task.end)continue;
        auto merged=receiver_contact;const double a=std::max(lo,merged.begin_ms),b=std::min(hi,merged.end_ms);
        struct Box {Point low{-1e30,-1e30},high{1e30,1e30},q{};bool fixed=false;};
        std::map<double,Box> anchors;
        for(double t:{a,b}){auto q=frame(position(merged,t));anchors[t]={q,q,q,true};}
        auto anchor=[&](const Duty &d,bool transferred){
          double t=d.time;if(t<a||t>b)return true;
          const auto &o=s.objects[d.object];
          if(transferred){
            bool found=false;
            for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(d.time>=w[0]-1e-7&&d.time<=w[1]+1e-7){
              double l=std::max(a,w[0]+phase),h=std::min(b,w[1]-phase);if(l>h)continue;
              t=std::clamp(d.time-phase,l,h);found=true;break;
            }
            if(!found)return false;
          }
          auto target=frame(s.target(o,t));auto &box=anchors[t];
          Point low,high;
          if(o.kind=="hold"){
            const double inset=1.9/8.5*.2;
            low={target[0]-.25+inset,-1e30};high={target[0]+.25-inset,(1+4.5*.4)/8.5-2.5/8.5*.2};
          }else{
            low={target[0]-1.9/8.5*.8,target[1]-2.5/8.5*.8};
            high={target[0]+1.9/8.5*.8,target[1]+2.5/8.5*.8};
          }
          for(int d=0;d<2;++d){box.low[d]=std::max(box.low[d],low[d]);box.high[d]=std::min(box.high[d],high[d]);if(box.low[d]>box.high[d])return false;box.q[d]=std::clamp(frame(position(merged,t))[d],box.low[d],box.high[d]);}
          return true;
        };
        bool valid=true;for(const auto &d:duties[merged.id])valid&=anchor(d,false);
        for(const auto &d:duties[old.id])if(d.object==task.object&&d.time>=task.begin&&d.time<=task.end)valid&=anchor(d,true);
        if(!valid)continue;
        std::vector<double> clocks;for(const auto &[t,box]:anchors)clocks.push_back(t);
        for(int pass=0;pass<96;++pass)for(int reverse:{0,1})for(std::size_t j=1;j+1<clocks.size();++j){
          std::size_t i=reverse?clocks.size()-1-j:j;auto &box=anchors.at(clocks[i]);if(box.fixed)continue;
          double l=1/(clocks[i]-clocks[i-1]),r=1/(clocks[i+1]-clocks[i]);
          for(int d=0;d<2;++d)box.q[d]=std::clamp((l*anchors.at(clocks[i-1]).q[d]+r*anchors.at(clocks[i+1]).q[d])/(l+r),box.low[d],box.high[d]);
        }
        std::vector<ReplanKnot> path;for(const auto &k:merged.knots)if(k.time_ms<a)path.push_back(k);
        for(const auto &[t,box]:anchors)path.push_back({t,frame(box.q)});for(const auto &k:merged.knots)if(k.time_ms>b)path.push_back(k);
        merged.knots=std::move(path);if(std::find(merged.sources.begin(),merged.sources.end(),s.objects[task.object].id)==merged.sources.end())merged.sources.push_back(s.objects[task.object].id);
        next.edits[ri]=std::move(merged);next.added.pop_back();
        next.assignments.push_back({task.object,task.donor,receiver,task.begin,task.end});evaluate(next);return next;
      }
      return {};
    }
    for(std::size_t i=0;i<contacts.size();++i){if(!task.shared&&i==task.donor)continue;const auto &c=get(next,i);
      if(c.finger==receiver&&c.begin_ms<moved.end_ms+1e-7&&c.end_ms>moved.begin_ms-1e-7)return {};
    }
    for(std::size_t i=0;i+std::size_t(task.shared)<next.added.size();++i){const auto &c=next.added[i];if(c.finger==receiver&&c.begin_ms<moved.end_ms+1e-7&&c.end_ms>moved.begin_ms-1e-7)return {};}
    next.assignments.push_back({task.object,task.donor,receiver,moved.begin_ms,moved.end_ms});evaluate(next);return next;
  };
  auto press_clocks=[&](const State &n,const Task &task){
    std::vector<double> clocks{task.begin};const auto &o=s.objects[task.object];
    if(reason==ReplanReason::Motion&&!task.shared&&o.kind=="hold"&&o.ticks.size()==1&&!get(n,task.donor).press_source&&task.end-task.begin<=2*phase){
      const double dwell=task.end-task.begin,clearance=std::max(20.,phase)+4;
      const auto &donor=get(n,task.donor);const std::string receiver=donor.finger=="L.index"?"R.index":"L.index";
      for(auto w:s.windows(s.ticks[o.ticks.front()])){
        double a=std::max(lo,w[0]+clearance),b=std::min(hi-dwell,w[1]-clearance-dwell);
        for(std::size_t i=0;i<contacts.size();++i)if(i!=task.donor){const auto &c=get(n,i);if(c.finger!=receiver)continue;
          if(c.begin_ms<=task.begin)a=std::max(a,c.end_ms+clearance);
          else b=std::min(b,c.begin_ms-clearance-dwell);
        }
        if(a<=b){clocks.push_back((a+b)/2);clocks.push_back(b);clocks.push_back(a);}
      }
      return clocks;
    }
    if(!task.shared||(o.kind!="tap"&&o.kind!="sky")||o.ticks.empty())return clocks;
    const auto &donor=get(n,task.donor);std::string receiver=donor.finger=="L.index"?"R.index":"L.index";
    std::vector<std::pair<double,double>> busy;
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=get(n,i);if(c.finger==receiver)busy.emplace_back(c.begin_ms,c.end_ms);}
    for(const auto &c:n.added)if(c.finger==receiver)busy.emplace_back(c.begin_ms,c.end_ms);
    std::sort(busy.begin(),busy.end());
    for(auto w:s.windows(s.ticks[o.ticks.front()])){
      double inset=w[1]-w[0]>=2*phase?phase:0;
      std::vector<std::pair<double,double>> free{{std::max(lo,w[0]+inset),std::min(hi-8,w[1]-inset)}};
      for(auto [a,b]:busy){std::vector<std::pair<double,double>> next;for(auto [l,h]:free){
          if(h<a-8-.001||l>b+.001){next.emplace_back(l,h);continue;}
          if(l<=a-8-.001)next.emplace_back(l,std::min(h,a-8-.001));
          if(h>=b+.001)next.emplace_back(std::max(l,b+.001),h);
        }free=std::move(next);
      }
      for(auto [l,h]:free)if(l<=h){clocks.push_back(std::clamp(task.begin,l,h));clocks.push_back(l);clocks.push_back(h);
        if(reason==ReplanReason::Motion)for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];if(arc.auxiliary||arc_hand_allowed(arc,receiver))continue;
          double boundary=arc.end+phase+.001;if(boundary>=l&&boundary<=h)clocks.push_back(boundary);
        }
      }
    }
    std::sort(clocks.begin(),clocks.end());clocks.erase(std::unique(clocks.begin(),clocks.end()),clocks.end());
    if(reason==ReplanReason::Motion){const auto down=frame(frame(s.target(o,o.time)));
      clocks.erase(std::remove_if(clocks.begin(),clocks.end(),[&](double clock){
        for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];if(arc.auxiliary)continue;
          for(double dt:{-phase,0.,phase})if(!arc_hand_candidate_allowed(s,arc,receiver,clock+dt)&&s.present(arc,clock+dt)&&s.accepts(arc,down,clock+dt))return true;
        }return false;
      }),clocks.end());
    }
    std::stable_sort(clocks.begin(),clocks.end(),[&](double a,double b){return std::tuple{std::abs(a-task.begin),a}<std::tuple{std::abs(b-task.begin),b};});
    if(clocks.size()>3)clocks.resize(3);
    return clocks;
  };
  State baseline;evaluate(baseline);std::vector<State> beam{baseline};int expansions=0;
  for(const auto &task:tasks){repair_checkpoint();std::vector<State> next=beam;
    for(const auto &n:beam)for(double clock:press_clocks(n,task)){auto trial=task;
      if(task.shared&&(s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky")){trial.begin=clock;trial.end=clock+8;}
      else if(s.objects[task.object].kind=="hold"){trial.begin=clock;trial.end=clock+task.end-task.begin;}
      ++expansions;if(auto changed=split(n,trial))if(changed->conflicts<=baseline.conflicts)next.push_back(std::move(*changed));
    }
    // Stable ties inherit the whole-Source ordered task/assignment expansion.
    std::stable_sort(next.begin(),next.end(),[](const State &a,const State &b){return a.rank()<b.rank();});if(next.size()>12)next.resize(12);beam=std::move(next);
  }
  record["beamExpansions"]=expansions;int replays=0;const auto old_review=review_route_motion(native_plan);const auto necessity=finger_necessity(s);
  std::set<std::string> seen;
  // Only after all primary states have been screened do continuous-chain
  // handoffs get a chance. They share the same two-replay budget.
  std::vector<State> finalists=beam;
  if(reason==ReplanReason::Motion){
    std::vector<State> handoffs;
    // A standalone one-tick Arc need not retain its unscored authored tail.
    // Keep a real down before its head and a full phase shoulder afterwards.
    // Coupled heads are proposed together: changing only one crossing Arc
    // can change the other controller's acquisition order. These are only
    // candidates; the normal replay, motion and outer refinement gates remain
    // responsible for accepting their actual input and local topology.
    std::vector<std::pair<std::size_t,std::size_t>> short_arcs;
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];
      if(c.press_source||c.sources.size()!=1||!objects.count(c.sources.front())||
          (c.finger!="L.index"&&c.finger!="R.index")||c.begin_ms<lo||c.end_ms>hi||
          c.end_ms<window.region_start||c.begin_ms>window.region_end)continue;
      const auto oi=objects.at(c.sources.front());const auto &o=s.objects[oi];
      if(o.kind!="arc"||o.auxiliary||o.ticks.size()!=1||!arc_hand_candidate_allowed(s,o,c.finger,o.time)||
          o.end-o.time<phase+4||o.time-phase<lo||o.time+phase+4>=c.end_ms)continue;
      short_arcs.emplace_back(i,oi);
    }
    if(!short_arcs.empty()&&short_arcs.size()<=4)for(double scale:{0.,.6,.8}){
      State released;released.short_arc_release=true;
      for(auto [i,oi]:short_arcs){const auto &o=s.objects[oi];auto c=contacts[i];
        c.begin_ms=std::min(c.begin_ms,o.time-phase);c.end_ms=o.time+phase+4;
        const auto head=s.target(o,o.time),tail=s.target(o,c.end_ms);
        Point endpoint{};for(int axis=0;axis<2;++axis)endpoint[axis]=head[axis]+scale*(tail[axis]-head[axis]);
        c.knots={{c.begin_ms,head},{o.time,head},{c.end_ms,endpoint}};
        released.assignments.push_back({oi,i,c.finger,c.begin_ms,c.end_ms});released.edits[i]=std::move(c);
      }
      evaluate(released);if(!released.conflicts&&!released.missing)handoffs.push_back(std::move(released));
    }
    // A late acquisition of an Arc shorter than two clock shoulders cannot
    // survive a positive phase shift. Move the real down before its head and
    // retain the contact past its tail instead of fitting the unscored sweep.
    // The small inward displacement reserves spatial margin in its direction
    // of travel. Native replay decides the new scoring clock; the old witness
    // clock used by evaluate() is deliberately not an admission requirement.
    State held;held.short_arc_hold=true;
    constexpr double short_rx=1.9/8.5,short_ry=2.5/8.5;
    const double inset=2*judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];
      if(c.press_source||c.sources.size()!=1||!objects.count(c.sources.front())||
          (c.finger!="L.index"&&c.finger!="R.index")||c.begin_ms<lo||c.end_ms>hi||
          c.end_ms<window.region_start||c.begin_ms>window.region_end)continue;
      const auto oi=objects.at(c.sources.front());const auto &o=s.objects[oi];
      if(o.kind!="arc"||o.auxiliary||o.ticks.size()!=1||!arc_hand_candidate_allowed(s,o,c.finger,o.time)||
          o.end<=o.time||o.end-o.time>2*phase||c.begin_ms<=o.time||o.time-phase<lo||o.end+phase+1>hi)continue;
      bool phase_room=false;for(auto w:s.windows(s.ticks[o.ticks.front()]))if(c.begin_ms+phase<=w[1])phase_room=true;
      if(phase_room)continue;
      auto changed=c;changed.begin_ms=o.time-phase;changed.end_ms=o.end+phase+1;
      auto head=s.target(o,o.time),tail=s.target(o,o.end);Point delta{tail[0]-head[0],tail[1]-head[1]};
      double span=std::max(std::abs(delta[0])/short_rx,std::abs(delta[1])/short_ry);
      const double fraction=span>0?std::min(1.,inset/span):0.;
      for(int axis=0;axis<2;++axis)head[axis]+=fraction*delta[axis];
      changed.knots={{changed.begin_ms,head},{changed.end_ms,head}};
      held.assignments.push_back({oi,i,c.finger,changed.begin_ms,changed.end_ms});held.edits[i]=std::move(changed);
    }
    if(!held.edits.empty()&&held.edits.size()<=4){evaluate(held);if(!held.conflicts)handoffs.push_back(std::move(held));}
    auto plateaus=terminal_plateaus(s,native_plan,baseline_report,old_review,window.region_start,window.region_end,lo,hi,phase);
    record["pairedTerminalPlateauProposals"]=plateaus.size();
    for(auto &p:plateaus){State n;n.coupled_plateau=true;n.assignments=std::move(p.assignments);auto changed=replan_contacts(p.plan);
      for(std::size_t i=0;i<contacts.size();++i)if(p.plan.at("contacts")[i]!=native_plan.at("contacts")[i]){changed[i].original_index=contacts[i].original_index;n.edits[i]=std::move(changed[i]);}
      for(std::size_t i=contacts.size();i<changed.size();++i){changed[i].original_index.reset();n.added.push_back(std::move(changed[i]));}
      evaluate(n);if(!n.conflicts)handoffs.push_back(std::move(n));
    }
    for(const auto &task:tasks)if(task.shared&&(s.objects[task.object].kind=="hold"||s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky")){
      bool fast_seam=false;const auto &c=contacts[task.donor];
      std::set<std::size_t> continuous;for(const auto &d:duties[c.id])continuous.insert(d.object);
      for(std::size_t i=1;i<c.knots.size();++i){const auto &u=c.knots[i-1],&v=c.knots[i];if(v.time_ms<lo||u.time_ms>hi||v.time_ms<=u.time_ms)continue;
        auto x=frame(u.point),y=frame(v.point);fast_seam|=compat::hypot(y[0]-x[0],y[1]-x[1])*1000/(v.time_ms-u.time_ms)>trigger;
      }
      if(continuous.size()>=2&&fast_seam)for(double clock:press_clocks(baseline,task)){
        auto trial=task;if(s.objects[task.object].kind!="hold"){trial.begin=clock;trial.end=clock+8;}
        auto n=split(baseline,trial,true);
        if(record["sharedPressConstruction"].is_null())record["sharedPressConstruction"]=json::array();
        if(record["sharedPressConstruction"].size()<12)record["sharedPressConstruction"].push_back({{"donor",c.id},{"clock",clock},{"constructed",bool(n)},{"conflicts",n?n->conflicts:-1},{"fast",n?n->fast:-1}});
        if(n&&!n->conflicts){n->smoothed_press=s.objects[task.object].kind!="hold";handoffs.push_back(std::move(*n));}
      }
    }
    record["suffixPairsTried"]=0;record["suffixScreens"]=json::array();
    // Exchange neutral suffix duties between two live base controllers while
    // retaining each controller's colored duties and both outgoing pins.
    // Native replay below owns dye, cooldown and acquisition validation.
    auto suffix_tasks=tasks;
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];if(c.finger!="L.index"&&c.finger!="R.index")continue;
      for(const auto &d:duties[c.id])if(d.time>=lo&&d.time<=hi&&s.objects[d.object].kind=="hold"){
        bool present=false;for(const auto &task:suffix_tasks)present|=task.donor==i&&task.object==d.object;
        if(!present)suffix_tasks.push_back({d.object,i,true,std::max(lo,c.begin_ms),std::min(hi,c.end_ms)});
      }
    }
    std::stable_sort(suffix_tasks.begin(),suffix_tasks.end(),[&](const Task &a,const Task &b){return std::tuple{source_search_key(s.objects[a.object],mirror).dump(),int(contacts[a.donor].finger=="R.index")^int(mirror),contacts[a.donor].begin_ms}<std::tuple{source_search_key(s.objects[b.object],mirror).dump(),int(contacts[b.donor].finger=="R.index")^int(mirror),contacts[b.donor].begin_ms};});
    if(suffix_tasks.size()>24)suffix_tasks.resize(24);
    for(const auto &tx:suffix_tasks)for(const auto &ty:suffix_tasks){
      if(tx.donor>=ty.donor||s.objects[tx.object].kind!="hold"||s.objects[ty.object].kind!="hold"||tx.object==ty.object)continue;
      const auto i=tx.donor,j=ty.donor;const auto &x=contacts[i],&y=contacts[j];if(x.finger==y.finger)continue;
      const double a=std::max({lo,x.begin_ms,y.begin_ms}),b=std::min({hi,x.end_ms,y.end_ms});if(b<=a)continue;
      double cut=b;for(const auto *c:{&x,&y})for(std::size_t k=1;k<c->knots.size();++k){const auto &u=c->knots[k-1],&v=c->knots[k];
        if(v.time_ms<a||u.time_ms>b||v.time_ms<=u.time_ms)continue;
        const auto p=frame(u.point),q=frame(v.point);
        if(std::abs(q[0]-p[0])>.6&&compat::hypot(q[0]-p[0],q[1]-p[1])*1000/(v.time_ms-u.time_ms)>trigger)cut=std::min(cut,std::max(a,u.time_ms));
      }
      if(cut==b)continue;
      State exchanged;bool valid=true;int moved[2]={0,0};
      ++record["suffixPairsTried"].get_ref<json::number_integer_t&>();
      for(int side=0;side<2&&valid;++side){const auto index=side?j:i;const auto &old=contacts[index],&other=contacts[side?i:j];auto changed=old;
        const auto own=side?ty.object:tx.object,incoming=side?tx.object:ty.object;
        struct Box {Point low{-1e30,-1e30},high{1e30,1e30},q{};};std::map<double,Box> anchors;
        double prefix_end=a,last_incoming=cut;
        for(const auto &d:duties[old.id])if(d.time>=a&&d.time<=cut)prefix_end=std::max(prefix_end,d.time);
        prefix_end=std::min(cut,prefix_end+phase);
        for(const auto &d:duties[other.id])if(d.object==incoming&&d.time>cut&&d.time<=b)last_incoming=std::max(last_incoming,d.time);
        for(double t:{a,b,prefix_end}){auto q=frame(position(old,t));anchors[t]={q,q,q};}
        for(const auto &k:old.knots)if(k.time_ms>a&&k.time_ms<prefix_end){auto q=frame(k.point);anchors[k.time_ms]={q,q,q};}
        auto constrain=[&](const Duty &d){const auto &o=s.objects[d.object];
          // A retained colored suffix can score later in its real window,
          // leaving a full phase shoulder for the last transferred Hold.
          double clock=d.time;
          if(o.kind=="arc")for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(d.time>=w[0]&&d.time<=w[1])clock=std::clamp(std::max(d.time,last_incoming+3*phase),w[0],w[1]);
          for(double dt:std::vector<double>{-phase,0.,phase}){
            double t=clock+dt;if(t<a||t>b||!s.present(o,t))continue;auto q=frame(s.target(o,t));auto [it,fresh]=anchors.try_emplace(t);auto &box=it->second;if(fresh)box.q=frame(position(old,t));
            Point low,high;if(o.kind=="hold"){low={q[0]-.25+1.9/8.5*.2,-1e30};high={q[0]+.25-1.9/8.5*.2,(1+4.5*.4)/8.5-2.5/8.5*.2};}
            else{low={q[0]-1.9/8.5*.8,q[1]-2.5/8.5*.8};high={q[0]+1.9/8.5*.8,q[1]<=5.5/8.5?1e30:q[1]+2.5/8.5*.8};}
            for(int axis=0;axis<2;++axis){box.low[axis]=std::max(box.low[axis],low[axis]);box.high[axis]=std::min(box.high[axis],high[axis]);if(box.low[axis]>box.high[axis]){valid=false;return;}box.q[axis]=std::clamp(box.q[axis],box.low[axis],box.high[axis]);}
          }
        };
        for(const auto &d:duties[old.id])if(d.time>cut&&d.time<=b&&d.object!=own){
          if(s.objects[d.object].kind=="hold"&&(d.time<a+phase||d.time>b-phase)){auto q=frame(position(old,d.time));anchors[d.time]={q,q,q};}
          else constrain(d);
        }
        for(const auto &d:duties[other.id])if(d.object==incoming&&d.time>cut&&d.time<=b){constrain(d);exchanged.assignments.push_back({d.object,side?i:j,old.finger,d.time,d.time});++moved[side];}
        if(std::find(changed.sources.begin(),changed.sources.end(),s.objects[incoming].id)==changed.sources.end())changed.sources.push_back(s.objects[incoming].id);
        if(!valid||!moved[side]){valid=false;break;}
        std::vector<double> times;for(const auto &[t,box]:anchors)times.push_back(t);
        for(int pass=0;pass<96;++pass)for(int reverse:{0,1})for(std::size_t k=1;k+1<times.size();++k){auto n=reverse?times.size()-1-k:k;auto &box=anchors[times[n]];
          double l=1/(times[n]-times[n-1]),r=1/(times[n+1]-times[n]);
          for(int axis=0;axis<2;++axis)box.q[axis]=std::clamp((l*anchors[times[n-1]].q[axis]+r*anchors[times[n+1]].q[axis])/(l+r),box.low[axis],box.high[axis]);
        }
        // Project the convex boxes against adjacent speed discs as well as
        // minimizing work. Energy alone can leave a short seam just above the
        // speed ruler even when the two-sided clock corridor is feasible.
        for(int pass=0;pass<192;++pass){if(pass%16==0)repair_checkpoint();for(int reverse:{0,1})for(std::size_t k=1;k+1<times.size();++k){
          auto n=reverse?times.size()-1-k:k;auto &box=anchors[times[n]];
          for(auto neighbor:{n-1,n+1}){const auto &q=anchors[times[neighbor]].q;
            const double radius=trigger*.999*std::abs(times[n]-times[neighbor])/1000;
            double dx=box.q[0]-q[0],dy=box.q[1]-q[1],length=compat::hypot(dx,dy);
            if(length>radius&&length>0){box.q[0]=q[0]+dx*radius/length;box.q[1]=q[1]+dy*radius/length;}
            for(int axis=0;axis<2;++axis)box.q[axis]=std::clamp(box.q[axis],box.low[axis],box.high[axis]);
          }
        }}
        changed.knots.clear();for(const auto &k:old.knots)if(k.time_ms<a)changed.knots.push_back(k);
        for(const auto &[t,box]:anchors)changed.knots.push_back({t,frame(box.q)});
        for(const auto &k:old.knots)if(k.time_ms>b)changed.knots.push_back(k);
        exchanged.edits[index]=std::move(changed);
      }
      if(valid){evaluate(exchanged);json fast_spans=json::array();for(const auto &[ci,c]:exchanged.edits)for(std::size_t k=1;k<c.knots.size();++k){const auto &u=c.knots[k-1],&v=c.knots[k];auto p=frame(u.point),q=frame(v.point);double speed=compat::hypot(q[0]-p[0],q[1]-p[1])*1000/(v.time_ms-u.time_ms);if(speed>trigger+1e-7)fast_spans.push_back({u.time_ms,v.time_ms,speed});}
      record["suffixScreens"].push_back({{"missing",exchanged.missing},{"conflicts",exchanged.conflicts},{"fast",exchanged.fast},{"excess",exchanged.excess},{"fastSpans",fast_spans}});if(!exchanged.conflicts&&!exchanged.missing)handoffs.push_back(std::move(exchanged));}
    }
    std::stable_sort(handoffs.begin(),handoffs.end(),[](const State &a,const State &b){return a.rank()<b.rank();});
    finalists.insert(finalists.end(),std::make_move_iterator(handoffs.begin()),std::make_move_iterator(handoffs.end()));
  }
  std::optional<ReplanResult> deferred;
  for(const auto &n:finalists){if(n.assignments.empty()||n.conflicts||replays>=2)continue;
    if(window.rapid_burst&&n.rapid>=baseline.rapid)continue;
    const bool handoff=std::size_t(&n-finalists.data())>=beam.size();
    if(deferred&&!handoff)continue;
    json candidate={{"format","execution-plan/2"},{"contacts",json::array()}};std::vector<ReplanContact> result;
    auto append=[&](const ReplanContact &c){json v=c.original_index?native_plan.at("contacts").at(*c.original_index):json::object();
      v["id"]=c.id;v["finger"]=c.finger;v["startMs"]=c.begin_ms;v["endMs"]=c.end_ms;v["sources"]=c.sources;v["pressSource"]=c.press_source?json(*c.press_source):json(nullptr);v["path"]=json::array();
      if((n.short_arc_release||n.short_arc_hold||n.coupled_plateau)&&c.original_index&&n.edits.count(*c.original_index))v.erase("sourceWindowExclusive");
      for(const auto &k:c.knots)v["path"].push_back({{"timeMs",k.time_ms},{"point",k.point}});
      candidate["contacts"].push_back(std::move(v));result.push_back(c);};
    for(std::size_t i=0;i<contacts.size();++i)append(get(n,i));
    for(const auto &c:n.added)append(c);
    // Equal assignments can have different real donor trajectories. Screen
    // each distinct input once; a rejected center fit must not hide its
    // bounded Source-box fit. The native replay cap remains shared.
    if(!seen.insert(candidate.at("contacts").dump()).second)continue;
    auto review=review_route_motion(candidate);const auto &a=old_review.at("route"),&b=review.at("route");
    if(n.smoothed_press){if(record["sharedPressScreens"].is_null())record["sharedPressScreens"]=json::array();
      if(record["sharedPressScreens"].size()<8)record["sharedPressScreens"].push_back({{"missing",n.missing},{"motionAfter",b.at("motionDemand")},{"peakAfter",b.at("peakSpeed")},{"yellowAfter",review.at("yellowRegionCount")}});}
    if(record["geometryScreens"].is_null())record["geometryScreens"]=json::array();
    if(record["geometryScreens"].size()<8)record["geometryScreens"].push_back({{"missing",n.missing},{"fast",n.fast},{"idleIndexBursts",n.rapid},{"motionBefore",a.at("motionDemand")},{"motionAfter",b.at("motionDemand")},{"peakAfter",b.at("peakSpeed")},{"yellowAfter",review.at("yellowRegionCount")}});
    bool progress=review.at("yellowRegionCount")<old_review.at("yellowRegionCount")||b.at("peakSpeed").get<double>()<a.at("peakSpeed").get<double>()-1e-7||b.at("motionDemand").get<double>()<a.at("motionDemand").get<double>()-1e-7;
    if(!progress)continue;
    if(reason==ReplanReason::Motion&&(review.at("yellowRegionCount")>old_review.at("yellowRegionCount")||b.at("peakSpeed").get<double>()>a.at("peakSpeed").get<double>()+1e-7||b.at("motionDemand").get<double>()>a.at("motionDemand").get<double>()+1e-7))continue;
    repair_checkpoint();++replays;auto report=[&]{OuterNominalReplay nominal_only;return check(s,candidate);}();
    bool clean=report.at("status")=="valid"&&report.at("timelineAudit").at("ambiguities").empty()&&report.at("physicalContactPeak").get<int>()<=std::min(5,baseline_report.at("physicalContactPeak").get<int>());
    const auto old_hits=ledger(baseline_report,"judgmentHits","judgment"),new_hits=ledger(report,"judgmentHits","judgment");clean&=includes(new_hits,old_hits)&&new_hits.size()==s.ticks.size();
    for(const auto &e:report.at("issues"))if(e.at("rule")=="E001"||e.at("rule")=="E006"||e.at("rule")=="E007")clean=false;
    candidate["report"]=report;auto policy=finger_policy(s,candidate,necessity);clean&=policy.value("fingerScopeSupported",false)&&policy.value("sameHandGeometryCompliant",false)&&policy.value("accepted",false);
    record["lastScreen"]={{"status",report.at("status")},{"issues",report.at("issues").size()},{"ambiguities",report.at("timelineAudit").at("ambiguities").size()},{"peak",report.at("physicalContactPeak")},{"scope",policy.value("fingerScopeSupported",false)},{"geometry",policy.value("sameHandGeometryCompliant",false)}};
    if(clean){
      record["reassignedTasks"]=n.assignments.size();
      ReplanResult accepted{std::move(result),std::move(candidate),std::move(report),lo,hi};
      if(reason==ReplanReason::Motion&&!handoff&&!finalists.empty()&&finalists.size()>beam.size()&&review.at("yellowRegionCount")>=old_review.at("yellowRegionCount")){
        deferred=std::move(accepted);continue;
      }
      record["nativeReplays"]=replays;record["accepted"]=true;record["continuousHandoff"]=handoff;record["shortArcHeadRelease"]=n.short_arc_release;record["shortArcHeadHold"]=n.short_arc_hold;record["pairedTerminalPlateau"]=n.coupled_plateau;audit.push_back(record);return accepted;
    }
  }
  record["nativeReplays"]=replays;record["accepted"]=bool(deferred);audit.push_back(std::move(record));return deferred;
}
}
