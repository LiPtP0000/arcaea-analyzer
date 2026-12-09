#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/route_edits.hpp"
#include <algorithm>
#include <iostream>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <functional>
#include <numeric>
#include <optional>

namespace arcaea::schedule {
namespace {
using namespace eda::grant_detail;
// Joint certified portfolio: index carriers own exclusive color corridors,
// while one thumb visits the certified Hold windows. No existing auxiliary
// episode is relabelled. Every proposal is independently replayed as a whole.
} // namespace
namespace {
// A missed ground down can start a connected Arc carrier. Keep that index
// down through the colour group while the displaced discrete inputs use
// their own Source-authorized thumb episodes and real judgment windows.
std::optional<json> recover_ground_entry_carrier(const judgment::Source &s,const json &old,
                                                const Necessity &necessity,int &checks){
  if(legacy_endpoint_diagnostics())return {};
  std::set<std::string> blocked,missing;
  const auto &before=old.at("report");
  for(const auto &e:before.at("issues")){
    if(e.at("rule")=="E006")blocked.insert(e.at("sources")[0]);
    if(e.at("rule")=="E001")missing.insert(e.at("sources")[0]);
  }
  if(blocked.empty()||missing.empty())return {};
  std::map<std::string,std::size_t> ids;
  for(std::size_t i=0;i<s.objects.size();++i)ids.emplace(s.objects[i].id,i);
  const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  const auto &consumed=before.at("timelineAudit").at("physicalInputConsumptions");
  for(const auto &proof:necessity.certificates){
    if(proof.value("kind","")!="general-continuous-routing"||proof.value("basis","")!="necessary")continue;
    for(const auto &control:proof.at("controls")){
      const auto &chain=control.at("sources");if(chain.size()<2)continue;
      const auto &root=s.objects[ids.at(chain.front())],&last=s.objects[ids.at(chain.back())];
      if(!blocked.count(root.id)||root.kind!="arc"||root.auxiliary||last.end<=root.time)continue;
      auto hand=required_arc_hand(int(root.arc.color)),index=hand+".index",thumb=hand+".thumb";
      std::set<std::string> duties;double end=root.time;bool linear=true;
      for(const auto &id:chain){const auto &o=s.objects[ids.at(id)];
        if(o.kind!="arc"||o.auxiliary||o.arc.color!=root.arc.color||std::abs(o.time-end)>eps||
           !arc_candidate_span(s,o,index,o.time,o.end)){linear=false;break;}
        duties.insert(o.id);end=o.end;
      }
      if(!linear)continue;
      for(const auto &id:missing){
        const auto &tap=s.objects[ids.at(id)];
        if(tap.kind!="tap"||tap.time<root.time||tap.time>root.time+dwell||
           !s.accepts(root,tap.point,tap.time))continue;
        auto trial=old;std::vector<std::size_t> pulses;
        bool supported=true;
        for(std::size_t ci=0;ci<old.at("contacts").size();++ci){
          const auto &original=old.at("contacts")[ci];
          if(original.at("finger")!=index||original.at("endMs").get<double>()<=tap.time||
             original.at("startMs").get<double>()>=end)continue;
          auto press=original.at("pressSource");
          if(!press.is_string()||!ids.count(press)||!discrete(s.objects[ids.at(press)])||
             !necessity.eligible_extra_sources.count(ids.at(press))){supported=false;break;}
          for(const auto &d:original.at("sources"))if(d!=press&&!duties.count(d)){supported=false;break;}
          if(!supported)break;
          auto &c=trial["contacts"][ci];const double down=c.at("startMs");
          auto point=c.at("path").front().at("point");c["finger"]=thumb;c["sources"]=json::array({press});c["endMs"]=down+dwell;
          c["path"]=json::array({json{{"timeMs",down},{"point",point}},json{{"timeMs",down+dwell},{"point",point}}});
          pulses.push_back(ci);
        }
        if(!supported||pulses.empty())continue;
        auto carrier=ergonomic_contact(s,ids.at(id),index);
        carrier["id"]="ground-Arc-entry-"+tap.id;
        if(std::any_of(old.at("contacts").begin(),old.at("contacts").end(),[&](const auto &c){return c.at("id")==carrier.at("id");}))continue;
        carrier["endMs"]=end;carrier["method"]="ground-down-connected-Arc";
        for(const auto &d:chain){
          const auto &o=s.objects[ids.at(d)];carrier["sources"].push_back(d);
          for(double t=std::max(o.time,carrier.at("path").back().at("timeMs").get<double>()+4);t<o.end;t+=4)
            carrier["path"].push_back({{"timeMs",t},{"point",s.target(o,t)}});
          if(carrier.at("path").back().at("timeMs").get<double>()<o.end)
            carrier["path"].push_back({{"timeMs",o.end},{"point",s.target(o,o.end)}});
        }
        trial["contacts"].push_back(carrier);
        // Separate two coincident real downs by one pulse duration,
        // splitting the shift so both retain interior temporal margin.
        for(auto it=pulses.rbegin();it!=pulses.rend();++it)for(double shift:{0.,-dwell/2,dwell/2}){
          if(checks>=8||repair_work_exhausted())return {};
          auto proposal=trial;auto &pulse=proposal["contacts"][*it];
          std::map<std::string,double> clock_changes;
          auto retime=[&](json &c,double offset){
            clock_changes[c.at("id")]=offset;
            for(auto key:{"startMs","endMs"})c[key]=c.at(key).get<double>()+offset;
            for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+offset;
          };
          if(shift!=0){
            auto &contacts=proposal["contacts"];const double t=pulse.at("startMs");
            auto peer=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){
              return c.at("id")!=pulse.at("id")&&!c.at("pressSource").is_null()&&
                c.at("finger").get<std::string>().substr(2)=="thumb"&&c.at("startMs")==t&&
                c.at("sources").is_array()&&c.at("sources").size()==1&&c.at("sources")[0]==c.at("pressSource")&&
                c.at("endMs").get<double>()-t<=dwell+eps;
            });
            if(peer==contacts.end())continue;
            retime(*peer,-shift);retime(pulse,shift);
          }
          if(!same_hand_geometry(proposal,&s)||!same_hand_techniques_compliant(s,proposal))continue;
          repair_checkpoint();++checks;auto r=check(s,proposal);
          if(!replay_repair_progress(before,r,{}))continue;
          std::multiset<std::string> rows;
          for(const auto &row:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(row.dump());
          bool intact=true;for(auto row:consumed){
            auto moved=clock_changes.find(row.at("contact"));
            if(moved!=clock_changes.end())row["timeMs"]=row.at("timeMs").get<double>()+moved->second;
            auto found=rows.find(row.dump());if(found==rows.end()){intact=false;break;}rows.erase(found);
          }
          if(!intact||rows.size()!=1||json::parse(*rows.begin()).at("source")!=tap.id)continue;
          proposal["report"]=r;auto policy=finger_policy(s,proposal,necessity);
          if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>()||
             !continuous_red_repair_admitted(s,old,proposal))continue;
          std::map<std::string,double> old_failures;
          for(const auto &w:failing_touch_area_witnesses(s,old,before))old_failures[w.at("judgment")]=w.at("stability");
          bool stable=true;
          for(const auto &w:failing_touch_area_witnesses(s,proposal,r)){
            auto f=old_failures.find(w.at("judgment"));
            if(f==old_failures.end()||w.at("stability").get<double>()+eps<f->second){stable=false;break;}
          }
          if(!stable)continue;
          proposal["fingerPolicy"]=std::move(policy);proposal["measurements"]=demands(s,proposal);
          proposal["ergonomicCandidateAudit"].push_back({{"method","ground-down-connected-Arc"},{"certificateId",proof.at("id")},{"input",tap.id},{"usedInPlan",true}});
          return proposal;
        }
      }
    }
  }
  return {};
}
}
json certified_arc_carriers(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=input.value("ergonomicCandidateAudit",json::array());
  auto ledger=[](const json &r,const char *field,const char *key){std::set<std::string> v;for(const auto &h:r.at(field))v.insert(h.at(key));return v;};
  auto risks=[](const json &r){std::set<std::string> v;if(red_repair_phase)return v;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")v.insert(w.at("judgment"));return v;};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  // Applied means that an actual auxiliary episode uses a proof; it does not
  // mean that every Source in that proof was completed. Close the remaining
  // continuous Sources individually, including proofs with >4 raw segments.
  std::set<std::string> pending;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001")pending.insert(e.at("sources")[0]);
  // Base-index visits need no extra-finger evidence. Dedicated auxiliary
  // carriers below still require their own Source certificate.
  if(pending.empty())return best;
  // Without a certified control family, leave the ordinary complete closure
  // its original proposal order and budget. This visitor closes one final
  // continuous judgment after other legality errors are resolved, rather than
  // replacing an early many-Source or many-judgment itinerary.
  if(necessity.certificates.empty()&&(pending.size()!=1||best.at("report").at("issues").size()!=1||
      !best.at("report").at("timelineAudit").at("ambiguities").empty()))return best;
  int local_checks=0;
  try{
  if(auto recovered=recover_ground_entry_carrier(s,best,necessity,local_checks))return *recovered;
  std::vector<std::size_t> source_order(s.objects.size());std::iota(source_order.begin(),source_order.end(),0);
  const bool reflected=source_search_mirror(s);
  std::stable_sort(source_order.begin(),source_order.end(),[&](auto a,auto b){return source_search_key(s.objects[a],reflected)<source_search_key(s.objects[b],reflected);});
  for(auto oi:source_order){const auto &o=s.objects[oi];
    if(local_checks>=8||repair_work_exhausted()||solve_expired(2))break;
    if(!pending.count(o.id)||(o.kind!="hold"&&o.kind!="arc"))continue;
    const json *proof=nullptr;
    for(const auto &p:necessity.certificates)if(continuous_certificate(p)&&
        std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(o.id))!=p.at("continuousSources").end()){proof=&p;break;}
    auto point_at=[](const json &c,double t){const auto &path=c.at("path");
      auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
      if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
      const auto &a=*std::prev(it),&b=*it;double u=(t-a.at("timeMs").get<double>())/(b.at("timeMs").get<double>()-a.at("timeMs").get<double>());
      auto x=a.at("point").get<judgment::Point>(),y=b.at("point").get<judgment::Point>();return judgment::Point{x[0]+u*(y[0]-x[0]),x[1]+u*(y[1]-x[1])};};
    const auto old=best;
    auto oldhits=ledger(old.at("report"),"judgmentHits","judgment");
    auto admissible=[&](json &p){
      if(!same_hand_geometry(p,&s)||!same_hand_techniques_compliant(s,p))return false;
      p["report"]=check(s,p);++local_checks;
      auto hits=ledger(p.at("report"),"judgmentHits","judgment");
      if(hits.size()<=oldhits.size()||!std::includes(hits.begin(),hits.end(),oldhits.begin(),oldhits.end())||
         !replay_repair_progress(old.at("report"),p.at("report"),hits)||
         !continuous_red_repair_admitted(s,old,p))return false;
      auto policy=finger_policy(s,p,necessity);
      if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())return false;
      p["fingerPolicy"]=std::move(policy);return true;
    };
    // Complete one residual connected Source on its already acquired,
    // Source-certified carrier before searching for an unrelated new down.
    // The old physical episode/prefix remains exact and the normal replay,
    // capacity, actual-hand and motion gates still admit the complete result.
    const bool terminal=old.at("report").at("timelineAudit").at("ambiguities").empty()&&
      std::all_of(old.at("report").at("issues").begin(),old.at("report").at("issues").end(),[](const auto &e){return e.at("rule")=="E001";});
    // A predecessor can need a shared Hold/Arc prefix before the later
    // four-control span authorizes the ordinary dedicated carrier. Transfer
    // the existing continuous suffix to the index and its pure ground calendar
    // to the thumb; never add a fourth controller to an unproved prefix.
    if(terminal&&o.kind=="arc"&&!o.auxiliary){
      std::vector<std::size_t> prefix{oi};bool prefix_valid=true;
      while(prefix.size()<128){std::vector<std::size_t> next;for(auto n:s.objects[prefix.back()].successors)if(pending.count(s.objects[n].id)&&s.objects[n].kind=="arc"&&!s.objects[n].auxiliary&&s.objects[n].arc.color==o.arc.color)next.push_back(n);
        if(next.empty())break;if(next.size()!=1||std::find(prefix.begin(),prefix.end(),next.front())!=prefix.end()){prefix_valid=false;break;}prefix.push_back(next.front());}
      for(const auto &id:pending)if(std::none_of(prefix.begin(),prefix.end(),[&](auto n){return s.objects[n].id==id;}))prefix_valid=false;
      const json *role_proof=nullptr;for(const auto &p:necessity.certificates)if(continuous_certificate(p))for(auto n:prefix)if(std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(s.objects[n].id))!=p.at("continuousSources").end())role_proof=&p;
      auto find_object=[&](const json &id)->const judgment::Object*{for(const auto &v:s.objects)if(v.id==id)return &v;return nullptr;};
      auto pure_hold=[&](const json &c){if(!c.at("pressSource").is_null()||c.at("sources").empty())return false;auto v=find_object(c.at("sources")[0]);if(!v||v->kind!="hold")return false;
        for(const auto &id:c.at("sources")){auto q=find_object(id);if(!q||q->kind!="hold"||compat::hypot(q->point[0]-v->point[0],q->point[1]-v->point[1])>eps)return false;}
        for(const auto &k:c.at("path"))if(compat::hypot(k.at("point")[0].template get<double>()-v->point[0],k.at("point")[1].template get<double>()-v->point[1])>eps)return false;
        for(const auto &h:old.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")){auto q=find_object(h.at("source"));if(!q||q->kind!="hold"||compat::hypot(q->point[0]-v->point[0],q->point[1]-v->point[1])>eps)return false;}return true;};
      bool shared_done=false;
      for(std::size_t ai=0;prefix_valid&&role_proof&&ai<old.at("contacts").size()&&!shared_done&&local_checks<8;++ai){const auto &carrier=old.at("contacts")[ai];auto thumb=carrier.at("finger").get<std::string>();
        if((thumb!="L.thumb"&&thumb!="R.thumb")||!carrier.at("pressSource").is_null()||std::abs(carrier.at("startMs").get<double>()-s.objects[prefix.back()].end)>eps||carrier.at("endMs").get<double>()-o.time>16000)continue;
        std::string index=thumb.substr(0,1)+".index";bool connected=false,pure=true;
        for(const auto &id:carrier.at("sources")){auto v=find_object(id);if(!v||v->kind!="arc"||v->auxiliary||v->arc.color!=o.arc.color)pure=false;
          if(v&&std::find(s.objects[prefix.back()].successors.begin(),s.objects[prefix.back()].successors.end(),std::size_t(v-s.objects.data()))!=s.objects[prefix.back()].successors.end())connected=true;}
        for(auto n:prefix)if(!arc_candidate_span(s,s.objects[n],index,s.objects[n].time,s.objects[n].end))pure=false;
        for(const auto &h:old.at("report").at("judgmentHits"))if(h.at("contact")!=carrier.at("id")&&std::any_of(prefix.begin(),prefix.end(),[&](auto n){return h.at("source")==s.objects[n].id;}))pure=false;
        if(!pure||!connected)continue;
        double seam=carrier.at("startMs"),finish=carrier.at("endMs");
        for(std::size_t gi=0;gi<old.at("contacts").size()&&!shared_done&&local_checks<8;++gi){const auto &ground=old.at("contacts")[gi];
          if(ground.at("finger")!=index||!pure_hold(ground)||ground.at("startMs").get<double>()>o.time||ground.at("endMs").get<double>()<=seam+phase)continue;
          const auto &hold=*find_object(ground.at("sources")[0]);std::vector<std::size_t> switched;bool valid=true;
          for(std::size_t j=0;j<old.at("contacts").size();++j){const auto &c=old.at("contacts")[j];if(j==gi||c.at("finger")!=index||c.at("startMs").get<double>()>=finish||c.at("endMs").get<double>()<=seam)continue;
            if(c.at("startMs").get<double>()<seam||c.at("endMs").get<double>()>finish||!pure_hold(c)){valid=false;break;}switched.push_back(j);}
          if(!valid||o.ticks.empty())continue;
          const auto &ta=judgment::definition("execution").at("motionReview").at("touchAreaStability");double radius=ta.at("radiusFraction"),threshold=ta.at("minimumStability");
          const double rx=1.9/8.5,ry=2.5/8.5,top=(1+4.5*.4)/8.5;
          auto root=s.target(o,o.time);judgment::Point shared{std::clamp(root[0],hold.point[0]-.25*(1-radius),hold.point[0]+.25*(1-radius)),std::min(root[1],top-ry*radius)};
          auto stable=[&](judgment::Point q,double t){for(double d:nominal_acceptance_only?std::vector<double>{0.}:std::vector<double>{-phase,0.,phase})if(s.present(o,t+d)&&(nominal_acceptance_only?!s.accepts(o,q,t+d):touch_area_stability(s,o,q,t+d,radius)<threshold))return false;return true;};
          std::optional<double> witness;for(const auto &w:s.windows(s.ticks[o.ticks.front()])){
            double t=w[1]-phase;if(t>=w[0]&&t+phase<=s.objects[prefix.front()].end&&t-phase>=o.time){witness=t;break;}}
          if(!witness)continue;double pulse_lo=*witness-phase,pulse_hi=*witness+phase;
          judgment::Point low{-1e9,-1e9},high{1e9,1e9};for(double t:{pulse_lo,*witness,pulse_hi}){auto q=s.target(o,t);low[0]=std::max(low[0],q[0]-rx*(1-radius));high[0]=std::min(high[0],q[0]+rx*(1-radius));low[1]=std::max(low[1],q[1]-ry*(1-radius));high[1]=std::min(high[1],q[1]+ry*(1-radius));}
          if(low[0]>high[0]||low[1]>high[1])continue;judgment::Point pulse{std::clamp(shared[0],low[0],high[0]),std::clamp(shared[1],low[1],high[1])};
          double entry=ground.at("startMs"),exit=seam-phase,leave=ground.at("startMs");std::vector<std::string> delayed_ground;
          for(const auto &h:old.at("report").at("judgmentHits"))if(h.at("contact")==ground.at("id")){double t=h.at("timeMs");
            if(t+phase<=pulse_lo)entry=std::max(entry,t+phase);else if(t-phase>=pulse_hi)exit=std::min(exit,t-phase);else if(!s.accepts(hold,pulse,t)||(!nominal_acceptance_only&&touch_area_stability(s,hold,pulse,t,radius)<threshold))delayed_ground.push_back(h.at("judgment"));
            if(t+phase<seam)leave=std::max(leave,t+phase);}
          double begin=std::max(ground.at("startMs").get<double>(),o.time-phase-4);entry=std::max(entry,pulse_lo-phase);leave=std::max(leave,exit);
          for(const auto &id:delayed_ground){bool room=false;for(auto ti:hold.ticks)if(s.ticks[ti].id==id)for(const auto &w:s.windows(s.ticks[ti])){double t=std::max(w[0],exit+phase);if(t<=std::min(w[1],ground.at("endMs").get<double>())&&s.accepts(hold,shared,t))room=true;}if(!room)valid=false;}
          if(!valid||begin>=entry||entry>=pulse_lo||pulse_hi>=exit||leave>=seam||!stable(pulse,*witness))continue;
          auto candidate=old;auto &continued=candidate["contacts"][gi];json path=json::array();for(const auto &k:ground.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          auto knot=[&](double t,judgment::Point q){path.push_back({{"timeMs",t},{"point",q}});};
          knot(begin,point_at(ground,begin));knot(entry,shared);knot(pulse_lo,pulse);knot(pulse_hi,pulse);knot(exit,shared);if(leave>exit)knot(leave,shared);
          for(const auto &k:carrier.at("path"))path.push_back(k);continued["path"]=std::move(path);continued["endMs"]=finish;for(auto n:prefix)continued["sources"].push_back(s.objects[n].id);for(const auto &id:carrier.at("sources"))continued["sources"].push_back(id);
          auto returned=ground;returned["id"]=carrier.at("id");returned["finger"]=thumb;returned["startMs"]=seam;returned["path"]=json::array({json{{"timeMs",seam},{"point",hold.point}},json{{"timeMs",ground.at("endMs")},{"point",hold.point}}});candidate["contacts"][ai]=std::move(returned);
          for(auto j:switched)candidate["contacts"][j]["finger"]=thumb;
          auto rows=[](const json &r){std::multiset<std::string> v;for(const auto &x:r.at("timelineAudit").at("physicalInputConsumptions"))v.insert(x.dump());return v;};
          bool pass=admissible(candidate);std::string rejection=pass?"":"native-motion-or-scope";
          if(pass&&rows(candidate.at("report"))!=rows(old.at("report"))){pass=false;rejection="physical-input-ledger";}
          if(pass&&!refinement_touch_area_admitted(s,old,old.at("report"),candidate,candidate.at("report"))){pass=false;rejection="touch-area";}
          audit.push_back({{"method","shared-predecessor-role-transfer"},{"source",o.id},{"carrier",carrier.at("id")},{"certificateId",role_proof->at("id")},{"usedInPlan",pass},{"rejection",rejection}});
          if(pass){best=std::move(candidate);shared_done=true;for(auto n:prefix)pending.erase(s.objects[n].id);}
        }
      }
      if(shared_done)continue;
    }
    if(terminal&&o.kind=="arc"&&!o.auxiliary){
      std::set<std::size_t> ancestors;std::vector<std::size_t> queue(o.predecessors.begin(),o.predecessors.end());
      while(!queue.empty()&&ancestors.size()<128){auto ai=queue.back();queue.pop_back();if(!ancestors.insert(ai).second)continue;const auto &a=s.objects[ai];
        if(a.kind!="arc"||a.auxiliary||a.arc.color!=o.arc.color){ancestors.erase(ai);continue;}for(auto previous:a.predecessors)queue.push_back(previous);}
      std::vector<std::size_t> chain{oi};std::set<std::size_t> seen{oi};bool linear=true;
      while(chain.size()<128){const auto &last=s.objects[chain.back()];std::vector<std::size_t> next;
        for(auto ni:last.successors)if(s.objects[ni].kind=="arc"&&!s.objects[ni].auxiliary&&s.objects[ni].arc.color==o.arc.color)next.push_back(ni);
        if(next.empty())break;if(next.size()!=1||!seen.insert(next.front()).second){linear=false;break;}const auto &following=s.objects[next.front()];
        auto a=s.target(last,last.end),b=s.target(following,following.time);
        if(following.time<last.end-eps||compat::hypot(a[0]-b[0],a[1]-b[1])>eps){linear=false;break;}chain.push_back(next.front());}
      if(chain.size()==128&&!s.objects[chain.back()].successors.empty())linear=false;
      // Segmenting the same linear control must not turn one residual into
      // several unrelated duties. Every pending Source must belong to this
      // one connected tail; a second control still keeps its old closure.
      for(const auto &id:pending)if(std::none_of(chain.begin(),chain.end(),[&](auto member){return s.objects[member].id==id;}))linear=false;
      for(std::size_t ci=0;linear&&ci<old.at("contacts").size()&&local_checks<8;++ci){const auto &c=old.at("contacts")[ci];auto finger=c.at("finger").get<std::string>();
        if((finger!="L.thumb"&&finger!="R.thumb")||!c.at("pressSource").is_null()||std::any_of(chain.begin(),chain.end(),[&](auto member){const auto &a=s.objects[member];return !arc_candidate_span(s,a,finger,a.time,a.end);}))continue;
        double end=c.at("endMs");if(end<o.time-phase-4||end>o.time+phase+4||end>=o.end)continue;
        auto endpoint=c.at("path").back().at("point").get<judgment::Point>();
        const auto head=s.target(o,o.time);
        if(end<o.time?compat::hypot(endpoint[0]-head[0],endpoint[1]-head[1])>eps:!s.accepts(o,endpoint,end))continue;
        const bool acquired=std::any_of(old.at("report").at("timelineAudit").at("dye").begin(),old.at("report").at("timelineAudit").at("dye").end(),[&](const auto &event){return event.at("kind")=="acquire"&&event.value("contact",json())==c.at("id")&&event.at("color")==int(o.arc.color);});
        const json *root_proof=nullptr;
        if(acquired)for(const auto &hit:old.at("report").at("judgmentHits"))if(hit.at("contact")==c.at("id"))
          for(auto ai:ancestors)if(hit.at("source")==s.objects[ai].id)for(const auto &p:necessity.certificates)if(continuous_certificate(p)&&p.value("basis","")!="optional"&&
              std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(s.objects[ai].id))!=p.at("continuousSources").end())root_proof=&p;
        if(!root_proof)continue;
        const double finish=s.objects[chain.back()].end+phase+4;
        if(std::any_of(old.at("contacts").begin(),old.at("contacts").end(),[&](const auto &peer){return peer.at("id")!=c.at("id")&&peer.at("finger")==finger&&peer.at("startMs").template get<double>()<finish&&peer.at("endMs").template get<double>()>end;}))continue;
        auto p=old;auto &continued=p["contacts"][ci];continued["endMs"]=finish;json sources=json::array();
        for(auto member:chain){const auto &a=s.objects[member];sources.push_back(a.id);auto route=ergonomic_contact(s,member,finger);
          for(const auto &k:route.at("path")){double t=k.at("timeMs");if(t>end&&t>=a.time&&t<=a.end&&t>continued.at("path").back().at("timeMs").get<double>())continued["path"].push_back(k);}
          if(std::find(continued["sources"].begin(),continued["sources"].end(),json(a.id))==continued["sources"].end())continued["sources"].push_back(a.id);}
        continued["path"].push_back({{"timeMs",finish},{"point",s.target(s.objects[chain.back()],finish)}});
        bool pass=admissible(p);
        if(pass){auto warnings=[](const json &r){json rows=json::array();for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")rows.push_back(w);return stable_event_rows(rows);};auto before=warnings(old.at("report")),after=warnings(p.at("report"));
          pass=p.at("report").at("issues").empty()&&std::includes(before.begin(),before.end(),after.begin(),after.end())&&p.at("report").at("timelineAudit").at("physicalInputConsumptions")==old.at("report").at("timelineAudit").at("physicalInputConsumptions");}
        audit.push_back({{"source",o.id},{"carrier",c.at("id")},{"certificateId",root_proof->at("id")},{"controlSources",sources},{"method","connected-carrier-continuation"},{"usedInPlan",pass}});
        if(pass){best=std::move(p);best["ergonomicCandidateAudit"]=audit;return best;}
      }
    }
    // A packet elsewhere in the chart does not certify an ordinary visit.
    // Connected carrier completion above has its own real Source root.
    if(!proof&&(pending.size()!=1||best.at("report").at("issues").size()!=1||
        !best.at("report").at("timelineAudit").at("ambiguities").empty()))continue;
    // A continuous miss may lie in a real gap between index episodes. It is
    // not a down packet and needs no extra-finger certificate. Search the
    // actual tick windows, including calendar edges, before occupied owners.
    bool gap_completed=false;
    const double transfer=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
    auto blocks_pending_continuation=[&](double up){
      if(o.kind!="arc")return false;
      const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
      std::vector<std::size_t> queue{oi};std::set<std::size_t> seen;
      while(!queue.empty()&&seen.size()<128){auto ai=queue.back();queue.pop_back();if(!seen.insert(ai).second)continue;
        const auto &arc=s.objects[ai];if(arc.kind!="arc"||arc.auxiliary||arc.arc.color!=o.arc.color)continue;
        for(auto ti:arc.ticks)if(!oldhits.count(s.ticks[ti].id)){
          const auto &windows=s.windows(s.ticks[ti]);
          if(!windows.empty()&&std::all_of(windows.begin(),windows.end(),[&](auto w){return w[0]>up+eps&&w[1]<up+cooldown-eps;}))return true;
        }
        for(auto next:arc.successors)queue.push_back(next);
      }return false;
    };
    for(const std::string f:{reflected?"R.index":"L.index",reflected?"L.index":"R.index"}){
      for(auto ti:o.ticks){if(oldhits.count(s.ticks[ti].id))continue;
        for(auto window:s.windows(s.ticks[ti])){
          const double dwell=8;
          std::vector<double> starts{window[0],(window[0]+window[1]-dwell)/2,window[1]-dwell};
          for(const auto &c:old.at("contacts"))if(c.at("finger")==f){
            starts.push_back(c.at("endMs").get<double>()+transfer);
            starts.push_back(c.at("startMs").get<double>()-transfer-dwell);
          }
          std::sort(starts.begin(),starts.end());
          starts.erase(std::unique(starts.begin(),starts.end()),starts.end());
          for(double begin:starts){
            double end=begin+dwell;
            if(begin<window[0]||end>window[1]||local_checks>=8||!arc_hand_candidate_allowed(s,o,f,begin))continue;
            // A locally earned Arc must not buy a short up whose published
            // cooldown blocks unresolved judgments on that same control or
            // its connected continuation. Keep the existing-owner candidates
            // below available for one uninterrupted physical carrier.
            if(blocks_pending_continuation(end))continue;
            if(std::any_of(old.at("contacts").begin(),old.at("contacts").end(),[&](const json &c){return c.at("finger")==f&&c.at("startMs").get<double>()<end+transfer&&c.at("endMs").get<double>()>begin-transfer;}))continue;
            auto p=old;json path=json::array();
            for(double t=begin;t<end;t+=4)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});
            path.push_back({{"timeMs",end},{"point",s.target(o,end)}});
            std::string id="continuous-index-window-"+o.id;
            while(std::any_of(p.at("contacts").begin(),p.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="-next";
            p["contacts"].push_back({{"id",id},{"finger",f},{"startMs",begin},{"endMs",end},{"pressSource",nullptr},{"sources",{o.id}},{"path",path},{"method","continuous-index-source-window"}});
            if(admissible(p)){best=std::move(p);gap_completed=true;break;}
          }if(gap_completed)break;
        }if(gap_completed)break;
      }if(gap_completed)break;
    }
    if(gap_completed){audit.push_back({{"method","continuous-index-source-window"},{"source",o.id},{"certificateId",proof?proof->at("id"):json(nullptr)},{"usedInPlan",true}});pending.erase(o.id);continue;}
    // A certified successor can already occupy the only admissible thumb.
    // Extend that same no-down controller over its connected predecessor,
    // retaining its identity and every successor knot instead of overlapping
    // it with a second contact on the same physical finger.
    bool continued=false;
    if(proof&&o.kind=="arc")for(std::size_t ci=0;ci<old.at("contacts").size();++ci){
      const auto &c=old.at("contacts")[ci];double start=c.at("startMs");
      if(!c.at("pressSource").is_null()||!arc_candidate_span(s,o,c.at("finger"),o.time,o.end)||start<o.time||start>o.end+phase+4)continue;
      bool connected=false;
      for(auto successor:o.successors)if(std::find(c.at("sources").begin(),c.at("sources").end(),json(s.objects[successor].id))!=c.at("sources").end())connected=true;
      if(!connected)continue;
      const double inward=c.at("finger").get<std::string>()[0]=='L'?1.:-1.;
      for(double offset:{0.,inward*.22,-inward*.22}){
        auto p=old;auto &next=p["contacts"][ci];double begin=o.time-phase-4;
        auto point=[&](double t){auto q=s.target(o,t);q[0]+=offset*std::clamp((o.end-t)/(o.end-o.time),0.,1.);return q;};
        json path=json::array();for(double t=begin;t<o.end;t+=4)path.push_back({{"timeMs",t},{"point",point(t)}});
        path.push_back({{"timeMs",o.end},{"point",s.target(o,o.end)}});
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>o.end)path.push_back(k);
        next["startMs"]=begin;next["path"]=std::move(path);next["sources"].push_back(o.id);
        if(admissible(p)){best=std::move(p);continued=true;break;}
      }
      if(continued)break;
    }
    if(continued){audit.push_back({{"method","certified-owner-predecessor-continuation"},{"source",o.id},{"certificateId",proof->at("id")},{"usedInPlan",true}});pending.erase(o.id);continue;}
    // Prefer an existing owner. Adding a same-color thumb cannot acquire while
    // the index still owns that color, even when the target ticks are missing.
    bool completed=false;
    std::vector<std::size_t> carrier_order(old.at("contacts").size());std::iota(carrier_order.begin(),carrier_order.end(),0);
    auto rank=[](const std::string &f){auto n=f.substr(2);return n=="index"?0:n=="thumb"?1:n=="middle"?2:3;};
    for(int extra=0;extra<3;++extra)carrier_order.push_back(old.at("contacts").size()+extra);
    auto carrier_rank=[&](std::size_t ci){return ci<old.at("contacts").size()?rank(old.at("contacts")[ci].at("finger")):int(ci-old.at("contacts").size()+1);};
    std::stable_sort(carrier_order.begin(),carrier_order.end(),[&](auto a,auto b){return carrier_rank(a)<carrier_rank(b);});
    for(auto ci:carrier_order){
      if(local_checks>=8||repair_work_exhausted())break;
      const bool dedicated=ci>=old.at("contacts").size();
      if(dedicated&&!proof)continue;
      if(!dedicated){const auto &c=old.at("contacts")[ci];
        if(c.at("endMs").get<double>()<=o.time+phase+4||c.at("startMs").get<double>()>=o.end-phase-4)continue;
      }
      auto make=[&](double delta){auto p=old;
        if(dedicated){auto hand=o.kind=="arc"?required_arc_hand(int(o.arc.color)):(o.point[0]<.5?"L":"R");
          if(hand.empty())return json(nullptr);auto c=ergonomic_contact(s,std::size_t(&o-s.objects.data()),hand+std::vector<std::string>{".thumb",".middle",".ring"}.at(ci-old.at("contacts").size()));
          std::string id="certified-source-"+o.id;
          while(std::any_of(p.at("contacts").begin(),p.at("contacts").end(),[&](const json &v){return v.at("id")==id;}))id+="-next";
          c["id"]=id;c["method"]="certified-source-completion";
          if(!ergonomic_endpoints(c,delta))return json(nullptr);p["contacts"].push_back(std::move(c));return p;
        }
        auto &c=p["contacts"][ci];auto f=c.at("finger").get<std::string>();
        double lo=std::max(o.time,c.at("startMs").get<double>()+phase+4),hi=std::min(o.end,c.at("endMs").get<double>()-phase-4);
        if(lo>=hi||!arc_candidate_span(s,o,f,lo,hi))return json(nullptr);
        const auto original=c;json path=json::array();double a=lo-phase-4+delta,b=hi+phase+4-delta;
        for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<a)path.push_back(k);
        path.push_back({{"timeMs",a},{"point",point_at(original,a)}});
        for(double t=lo;t<hi;t+=4)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});
        path.push_back({{"timeMs",hi},{"point",s.target(o,hi)}});path.push_back({{"timeMs",b},{"point",point_at(original,b)}});
        for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>b)path.push_back(k);
        c["path"]=std::move(path);return p;
      };
      // Missing continuous ticks outside a certificate still admit a visit
      // by an existing index. Certificates authorize extras, not base repair.
      if(!dedicated){
        const auto &carrier=old.at("contacts")[ci];
        if(carrier.at("finger")=="L.index"||carrier.at("finger")=="R.index"){
          bool visited=false;
          for(auto ti:o.ticks){if(oldhits.count(s.ticks[ti].id))continue;
            for(auto window:s.windows(s.ticks[ti])){
              double a=std::max(window[0],carrier.at("startMs").get<double>()+phase+4),b=std::min(window[1],carrier.at("endMs").get<double>()-phase-4);
              if(a>b)continue;
              for(double t:{a,(a+b)/2,b}){if(local_checks>=8)break;if(!arc_hand_candidate_allowed(s,o,carrier.at("finger"),t))continue;auto visit=old;
                visit["contacts"][ci]=route_edits::overlay_fn(carrier,t-phase,t+phase,[&](double time){return s.target(o,time);});
                if(admissible(visit)){best=std::move(visit);visited=true;break;}
              }if(visited)break;
            }if(visited)break;
          }
          if(visited){completed=true;audit.push_back({{"method","existing-owner-missing-window-visit"},{"source",o.id},{"usedInPlan",true},{"certificateId",proof?proof->at("id"):json(nullptr)}});break;}
        }
      }
      auto p=make(0);if(p.is_null()||!admissible(p))continue;
      auto nominal=ledger(p.at("report"),"judgmentHits","judgment");
      bool robust=true;json phases=json::array({json{{"endpointShiftMs",0},{"passed",true}}});
      for(double delta:endpoint_shifts(phase,false)){OuterNominalReplay probe(delta!=0);auto v=make(delta);
        bool pass=!v.is_null()&&admissible(v);if(pass){auto hits=ledger(v.at("report"),"judgmentHits","judgment");pass=std::includes(hits.begin(),hits.end(),nominal.begin(),nominal.end());}
        phases.push_back({{"endpointShiftMs",delta},{"passed",pass}});robust&=pass;
      }
      audit.push_back({{"certificateId",proof?proof->at("id"):json(nullptr)},{"method","certified-source-completion"},{"source",o.id},{"usedInPlan",robust},{"phaseVariants",phases}});
      if(robust){best=std::move(p);completed=true;break;}
    }
    if(completed)pending.erase(o.id);
  }
  for(const auto &proof:necessity.certificates){
    if(!continuous_certificate(proof))continue;
    std::vector<std::vector<std::size_t>> chains;std::set<std::string> covered;bool missing=false;
    for(const auto &id:proof.at("continuousSources")){
      auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});if(it==s.objects.end()||it->kind!="arc"||covered.count(it->id))continue;
      for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001"&&e.at("sources")[0]==id)missing=true;
      std::vector<std::size_t> chain{std::size_t(it-s.objects.begin())};
      for(std::size_t k=0;k<chain.size()&&chain.size()<128;++k)for(auto n:s.objects[chain[k]].successors){const auto &o=s.objects[n];
        if(o.kind=="arc"&&!o.auxiliary&&o.arc.color==it->arc.color&&std::find(chain.begin(),chain.end(),n)==chain.end())chain.push_back(n);
      }
      std::sort(chain.begin(),chain.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
      for(auto n:chain)covered.insert(s.objects[n].id);chains.push_back(std::move(chain));
    }
    if(!missing||chains.empty())continue;
    const auto all_chains=chains;std::vector<std::vector<std::vector<std::size_t>>> portfolios;
    for(const auto &chain:all_chains)portfolios.push_back({chain});
    if(all_chains.size()==2)portfolios.push_back(all_chains);
    bool portfolio_completed=false;
    for(const auto &portfolio:portfolios){
    std::vector<std::vector<std::string>> suffix_choices{{}};
    for(std::size_t k=0;k<portfolio.size();++k){std::vector<std::vector<std::string>> next;
      for(const auto &choice:suffix_choices)for(const std::string suffix:{".thumb",".middle",".ring"}){
        if(suffix!=".thumb"&&proof.value("basis","")=="ergonomic")continue;
        auto v=choice;v.push_back(suffix);next.push_back(std::move(v));
      }
      suffix_choices=std::move(next);
    }
    auto priority=[](const std::vector<std::string> &v){return std::pair{std::count(v.begin(),v.end(),".ring"),std::count(v.begin(),v.end(),".middle")};};
    std::stable_sort(suffix_choices.begin(),suffix_choices.end(),[&](const auto &a,const auto &b){return priority(a)<priority(b);});
    for(const auto &suffixes:suffix_choices){
    if(repair_work_exhausted())break;
    chains=portfolio;covered.clear();for(const auto &chain:chains)for(auto n:chain)covered.insert(s.objects[n].id);
    auto make=[&](double shift){auto candidate=best;json retained=json::array();
      for(const auto &c:best.at("contacts")){
        std::set<std::string> actual;double last_other=-1e99;
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")){
          actual.insert(h.at("source"));if(!covered.count(h.at("source")))last_other=std::max(last_other,h.at("timeMs").get<double>());
        }
        bool affected=false;for(const auto &id:actual)affected|=covered.count(id)>0;for(const auto &id:c.value("sources",json::array()))affected|=covered.count(id)>0;
        if(!affected){retained.push_back(c);continue;}
        if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")return json(nullptr);
        if(last_other< -1e90&&c.at("pressSource").is_null())continue;
        auto d=c;double end=std::min(c.at("endMs").get<double>(),std::max(c.at("startMs").get<double>()+8,last_other+phase+4));
        if(end<c.at("endMs").get<double>()){
          d["endMs"]=end;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<end)path.push_back(k);
          // The retained prefix keeps its original input and non-carrier work.
          if(path.empty())return json(nullptr);path.push_back({{"timeMs",end},{"point",path.back().at("point")}});d["path"]=path;
        }retained.push_back(d);
      }
      std::set<std::string> assigned_thumbs;
      for(std::size_t k=0;k<chains.size();++k){const auto &chain=chains[k];const auto &root=s.objects[chain.front()];double end=root.end;for(auto n:chain)end=std::max(end,s.objects[n].end);
        // Acquisition must precede the first score window even in the late
        // endpoint probe. Starting at the nominal head made that probe lose
        // the first tick, rejecting otherwise legal same-color portfolios.
        double begin=root.time-phase-4+shift,finish=end+phase+4+shift;if(finish-begin>16000)return json(nullptr);
        json path=json::array(),ids=json::array();for(auto n:chain)ids.push_back(s.objects[n].id);
        auto point=[&](double t){auto oi=chain.front();for(auto n:chain)if(s.objects[n].time<=t)oi=n;return s.target(s.objects[oi],t);};
        for(double t=begin;t<finish;t+=4)path.push_back({{"timeMs",t},{"point",point(t)}});path.push_back({{"timeMs",finish},{"point",point(finish)}});
        auto hand=required_arc_hand(int(root.arc.color));std::string thumb=hand.empty()?(k?"R":"L")+suffixes[k]:hand+suffixes[k];
        if(!assigned_thumbs.insert(thumb).second)return json(nullptr);
        retained.push_back({{"id","certified-carrier-"+root.id},{"finger",thumb},{"startMs",begin},{"endMs",finish},{"pressSource",nullptr},{"sources",ids},{"path",path},{"method","certified-same-color-carrier"}});
      }candidate["contacts"]=retained;return candidate;
    };
    const auto &old=best.at("report");auto oldhits=ledger(old,"judgmentHits","judgment"),oldrisks=risks(old);
    auto oldinputs=ledger(old.at("timelineAudit"),"physicalInputConsumptions","source");
    std::string rejection;
    auto admit=[&](json &p){if(p.is_null()){rejection="mixed-carrier-calendar";return false;}if(!same_hand_geometry(p,&s)||!same_hand_techniques_compliant(s,p)){rejection="same-hand-calendar-or-span";return false;}p["report"]=check(s,p);const auto &r=p.at("report");auto hits=ledger(r,"judgmentHits","judgment"),inputs=ledger(r.at("timelineAudit"),"physicalInputConsumptions","source"),risk=risks(r);
      p["fingerPolicy"]=finger_policy(s,p,necessity);
      std::set<std::string> old_constraints;
      for(const auto &e:old.at("issues"))if(e.at("rule")!="E001")old_constraints.insert(json{e.at("rule"),e.at("sources"),e.at("reason")}.dump());
      for(const auto &e:r.at("issues"))if(e.at("rule")!="E001"&&!old_constraints.count(json{e.at("rule"),e.at("sources"),e.at("reason")}.dump())){rejection="new-replay-constraint";return false;}
      bool pass=r.at("issues").size()<old.at("issues").size()&&r.at("timelineAudit").at("ambiguities").size()<=old.at("timelineAudit").at("ambiguities").size()&&
        std::includes(hits.begin(),hits.end(),oldhits.begin(),oldhits.end())&&std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end())&&std::includes(oldrisks.begin(),oldrisks.end(),risk.begin(),risk.end())&&p.at("fingerPolicy").at("fingerScopeSupported").get<bool>();
      if(!pass)rejection="hit-input-margin-or-scope";return pass;};
    auto candidate=make(0);bool accepted=admit(candidate);json phases=json::array({json{{"endpointShiftMs",0},{"passed",accepted}}});
    if(accepted)for(double shift:endpoint_shifts(phase,false)){OuterNominalReplay outer_probe(shift!=0);auto variant=candidate;
      bool constructed=true;for(auto &c:variant["contacts"])if(c.value("method","")=="certified-same-color-carrier"&&covered.count(c.at("sources").front()))constructed&=ergonomic_endpoints(c,shift);
      bool pass=constructed&&admit(variant);phases.push_back({{"endpointShiftMs",shift},{"passed",pass}});accepted&=pass;}
    audit.push_back({{"certificateId",proof.at("id")},{"method","certified-same-color-carrier"},{"usedInPlan",accepted},{"phaseVariants",phases},{"rejection",accepted?"":rejection}});
    if(accepted){best=std::move(candidate);portfolio_completed=true;break;}
    }
    if(portfolio_completed)break;
    }
  }
  }catch(const RepairDeadlineReached &){best["certifiedSourceCompletionBudgetExhausted"]=true;}
  best["ergonomicCandidateAudit"]=audit;return best;
}

json BuildCertifiedContinuousPortfolio(const judgment::Source &s,const json &input,const Necessity &necessity){
  const bool diagnostic=std::getenv("ARCAEA_REPAIR_DIAGNOSTICS")!=nullptr;
  auto carriers=certified_arc_carriers(s,input,necessity);if(carriers.at("contacts")!=input.at("contacts"))return carriers;
  if(input.at("report").at("issues").empty())return input;
  std::set<std::string> certified;double lo=1e99,hi=-1e99;
  for(const auto &p:necessity.certificates)if(p.at("kind")=="ergonomic-sustained-overlap")for(const auto &id:p.at("continuousSources"))certified.insert(id);
  std::vector<const judgment::Object*> holds;
  for(const auto &o:s.objects)if(o.kind=="hold"&&certified.count(o.id)){holds.push_back(&o);lo=std::min(lo,o.time);hi=std::max(hi,o.end);}
  if(diagnostic)std::cerr<<"portfolio holds="<<holds.size()<<" lo="<<lo<<" hi="<<hi<<"\n";if(holds.size()<3||hi-lo>16000)return input;
  const auto &cs=input.at("contacts");std::array<const json*,2> tails{};
  for(const auto &c:cs){auto f=c.at("finger").get<std::string>();if(f!="L.index"&&f!="R.index")continue;int h=f=="R.index";
    if(c.at("startMs").get<double>()>lo&&c.at("startMs").get<double>()<hi&&c.at("endMs").get<double>()>=hi&&c.at("pressSource").is_null())
      if(!tails[h]||c.at("startMs").get<double>()<tails[h]->at("startMs").get<double>())tails[h]=&c;
  }
  if(!tails[0]||!tails[1]){if(diagnostic)std::cerr<<"portfolio missing tails\n";return input;}
  double seam=std::min(tails[0]->at("startMs").get<double>(),tails[1]->at("startMs").get<double>());
  double finish=std::min(tails[0]->at("endMs").get<double>(),tails[1]->at("endMs").get<double>());
  std::vector<double> starts;for(const auto &c:cs)if(c.at("pressSource").is_null()&&c.at("startMs").get<double>()>=lo&&c.at("startMs").get<double>()<seam)starts.push_back(c.at("startMs"));
  std::sort(starts.begin(),starts.end());if(starts.size()>3)starts.resize(3);
  auto point=[](const json &c,double t){const auto &path=c.at("path");auto it=std::upper_bound(path.begin(),path.end(),t,[](double t,const json &k){return t<k.at("timeMs").get<double>();});if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();auto prev=std::prev(it);double w=(t-prev->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prev->at("timeMs").get<double>());auto a=prev->at("point").get<judgment::Point>(),b=it->at("point").get<judgment::Point>();return judgment::Point{a[0]+w*(b[0]-a[0]),a[1]+w*(b[1]-a[1])};};
  auto hits=[](const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;};auto oldhits=hits(input.at("report"));
  auto risks=[](const json &r){std::set<std::string> out;if(red_repair_phase)return out;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;};auto oldrisks=risks(input.at("report"));
  for(double begin:starts){double gray=1e99;for(const auto &e:input.at("report").at("timelineAudit").at("dye"))if(e.at("kind")=="proximity-release"&&e.at("timeMs").get<double>()>begin)gray=std::min(gray,e.at("timeMs").get<double>());
    std::array<const json*,2> prefix{};bool blocked=false;
    for(const auto &c:cs)if(c.at("startMs").get<double>()<=begin&&c.at("endMs").get<double>()>begin){auto f=c.at("finger").get<std::string>();if(f!="L.index"&&f!="R.index"){blocked=true;break;}prefix[f=="R.index"]=&c;}
    if(blocked||!prefix[0]||!prefix[1])continue;
    for(int orientation:{0,1}){
      auto make=[&](double upShift,double entryShift,double thumbShift){auto out=input;json retained=json::array();double up=seam-44+upShift,entry=seam+16+entryShift;
        for(const auto &c:cs){double a=c.at("startMs"),b=c.at("endMs");if(b<=begin||a>=finish){retained.push_back(c);continue;}if(!c.at("pressSource").is_null()&&a>=begin){blocked=true;return json(nullptr);}if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"){blocked=true;return json(nullptr);}}
        // ProjectExclusiveRoutesAfterGray: sample the Source clock and maximize
        // separation with clamped top height; withdraw if no exclusive point.
        auto route=[&](int color,double t){const judgment::Object *target=nullptr;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(int(o.arc.color)==color&&s.present(o,t)&&(!target||o.time>target->time))target=&o;}if(!target)return judgment::Point{.5,-1};auto p=s.target(*target,t),best=p;double sep=-1e99;
          for(double dx:{-.18,0.,.18})for(double dy:{-.22,0.,.22}){judgment::Point q{p[0]+dx,p[1]+dy};double d=1e99;
            for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(int(o.arc.color)==color||!s.present(o,t))continue;auto r=s.target(o,t);d=std::min(d,std::max(std::abs(q[0]-r[0])/(1.9/8.5),std::abs(std::min(q[1],5.5/8.5)-r[1])/(2.5/8.5)));}if(d>sep){sep=d;best=q;}}
          return sep>1.02?best:judgment::Point{.5,-1};};
        for(int h=0;h<2;++h){auto c=*prefix[h];json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          for(double t=begin;t<up;t+=4)path.push_back({{"timeMs",t},{"point",route(h^orientation^(t>=gray),t)}});path.push_back({{"timeMs",up},{"point",route(h^orientation^(up>=gray),up)}});c["endMs"]=up;c["path"]=path;retained.push_back(c);
          // CloseOwnerPermutationAtSuccessor: release both roles, leave a
          // 60ms nominal gap, then rejoin the original successor calendars.
          auto d=*tails[h];d["id"]=c.at("id").get<std::string>()+"/portfolio-successor";d["pressSource"]=nullptr;d["startMs"]=entry;path=json::array();double join=std::max(entry,d.at("startMs").get<double>());join=std::max(entry,tails[h]->at("startMs").get<double>());
          for(double t=entry;t<join;t+=4)path.push_back({{"timeMs",t},{"point",route(1-h,t)}});path.push_back({{"timeMs",join},{"point",point(*tails[h],join)}});
          for(const auto &k:tails[h]->at("path"))if(k.at("timeMs").get<double>()>join)path.push_back(k);d["path"]=path;retained.push_back(d);
        }
        struct Visit{double t;const judgment::Object *o;};std::vector<Visit> visits;for(auto o:holds)if(o->time>=begin&&o->time<seam)for(auto ti:o->ticks){const auto &tick=s.ticks[ti];if(!tick.contact_windows.empty())visits.push_back({tick.contact_windows.back()[1],o});}
        std::stable_sort(visits.begin(),visits.end(),[](const auto &a,const auto &b){return a.t<b.t;});
        std::stable_sort(visits.begin(),visits.end(),[&](const auto &a,const auto &b){auto first=[&](const auto &v){for(auto ti:v.o->ticks)if(!s.ticks[ti].contact_windows.empty()&&s.ticks[ti].contact_windows.back()[1]==v.t)return s.ticks[ti].contact_windows.back()[0];return v.t;};return first(a)<first(b);});json path=json::array();double last=begin+16;
        for(const auto &v:visits){const judgment::Tick *tick=nullptr;for(auto ti:v.o->ticks)if(!s.ticks[ti].contact_windows.empty()&&s.ticks[ti].contact_windows.back()[1]==v.t)tick=&s.ticks[ti];if(!tick)continue;auto w=tick->contact_windows.back();double t=std::min(std::max(w[0]+28,last+64),w[1]-24)+thumbShift;if(t-22<=last&& !path.empty())continue;path.push_back({{"timeMs",t-22},{"point",v.o->point}});path.push_back({{"timeMs",t+22},{"point",v.o->point}});last=t-thumbShift;}
        if(path.empty())return json(nullptr);retained.push_back({{"id","certified-continuous-portfolio"},{"finger","L.thumb"},{"startMs",path.front().at("timeMs")},{"endMs",path.back().at("timeMs")},{"path",path},{"pressSource",nullptr},{"sources",json::array()},{"method","BuildCertifiedContinuousPortfolio"}});out["contacts"]=retained;return out;};
      auto candidate=make(0,0,0);if(candidate.is_null())continue;candidate["report"]=check(s,candidate);auto now=hits(candidate.at("report")); if(diagnostic)std::cerr<<"portfolio begin="<<begin<<" gray="<<gray<<" orientation="<<orientation<<" issues="<<candidate.at("report").at("issues").dump()<<" amb="<<candidate.at("report").at("timelineAudit").at("ambiguities").size()<<"\n";
      if(!candidate.at("report").at("issues").empty()||!candidate.at("report").at("timelineAudit").at("ambiguities").empty()||!std::includes(now.begin(),now.end(),oldhits.begin(),oldhits.end()))continue;
      candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);auto risk=risks(candidate.at("report"));for(const auto &w:candidate.at("report").at("warnings"))if(w.at("rule")=="T002")for(const auto &h:candidate.at("report").at("judgmentHits"))if(h.at("judgment")==w.at("judgment"))if(diagnostic)std::cerr<<"portfolio risk hit="<<h<<"\n";if(diagnostic)std::cerr<<"portfolio scope="<<candidate.at("fingerPolicy").at("fingerScopeSupported")<<" accepted="<<candidate.at("fingerPolicy").at("accepted")<<" risk="<<json(risk)<<" old="<<json(oldrisks)<<" warnings="<<candidate.at("report").at("warnings")<<"\n";if(!candidate.at("fingerPolicy").at("accepted").get<bool>()||!std::includes(oldrisks.begin(),oldrisks.end(),risk.begin(),risk.end()))continue;
      bool robust=true;for(double u:endpoint_shifts(20.))for(double e:endpoint_shifts(20.))for(double t:endpoint_shifts(20.)){OuterNominalReplay outer_probe(t!=0||e!=0||u!=0);auto v=make(u,e,t);if(v.is_null()){robust=false;continue;}v["report"]=check(s,v);auto vr=risks(v.at("report"));if(v.at("report").at("status")!="valid"||!v.at("report").at("timelineAudit").at("ambiguities").empty()||!std::includes(oldrisks.begin(),oldrisks.end(),vr.begin(),vr.end())||!finger_policy(s,v,necessity).at("fingerScopeSupported").get<bool>())robust=false;}
      if(diagnostic)std::cerr<<"portfolio robust="<<robust<<" cost="<<demands(s,candidate).at("cost").at("total")<<" old="<<demands(s,input).at("cost").at("total")<<"\n";if(robust&&demands(s,candidate).at("cost").at("total").get<double>()<demands(s,input).at("cost").at("total").get<double>()){candidate["continuousPortfolioAudit"]={{"method","BuildCertifiedContinuousPortfolio"},{"phaseVariants",27},{"accepted",true}};return candidate;}
    }
  }return input;
}

Necessity finger_necessity(const judgment::Source &s){return eda::derive_finger_grants(s);}
static json complete_certified_holds(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=best.value("certifiedHoldCompletionAudit",json::array());
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const int limit=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("maximumHoldCompletionProposals");
  auto hits=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;};
  auto inputs=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("timelineAudit").at("physicalInputConsumptions"))ids.insert(h.at("source"));return ids;};
  auto constraints=[](const json &r){auto ids=stable_rule_keys(r);auto a=stable_event_keys(r.at("timelineAudit").at("ambiguities"));ids.insert(a.begin(),a.end());return ids;};
  auto risks=[](const json &r){std::set<std::string> ids;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002"||w.at("rule")=="T003")ids.insert(stable_event_key(w));return ids;};
  std::vector<std::size_t> pending;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001"){
    auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(it==s.objects.end()||it->kind!="hold"||it->end-it->time<2*phase)continue;
    const auto oi=std::size_t(it-s.objects.begin());
    bool certified=false;for(const auto &p:necessity.certificates)if(p.at("kind")=="ergonomic-sustained-overlap"&&
      std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(it->id))!=p.at("continuousSources").end())certified=true;
    if(certified&&std::find(pending.begin(),pending.end(),oi)==pending.end())pending.push_back(oi);
  }
  int probes=0;
  try{for(auto oi:pending){repair_checkpoint();const auto &o=s.objects[oi];
    const auto current_hits=hits(best.at("report"));
    bool still_missing=false;for(auto ti:o.ticks)if(!current_hits.count(s.ticks[ti].id))still_missing=true;
    if(!still_missing)continue;
    const auto old_hits=hits(best.at("report")),old_inputs=inputs(best.at("report")),old_constraints=constraints(best.at("report")),old_risks=risks(best.at("report"));
    auto input_rows=[](const json &r){std::multiset<std::string> rows;for(const auto &row:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(row.dump());return rows;};
    const auto old_input_rows=input_rows(best.at("report"));
    const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
    double score_tail=o.time+3*phase+minimum;for(auto ti:o.ticks)score_tail=std::max(score_tail,s.ticks[ti].time+2*phase);
    std::vector<double> endings{o.end};if(score_tail<o.end-eps)endings.push_back(score_tail);
    bool completed=false;
    const std::string preferred=(o.point[0]<.5||(o.point[0]==.5&&!source_search_mirror(s)))?"L.thumb":"R.thumb";
    for(const auto &finger:std::vector<std::string>{preferred,preferred=="L.thumb"?"R.thumb":"L.thumb"}){
      for(double target_end:endings){if(++probes>limit)break;repair_checkpoint();
      auto make=[&](double down,double up,double trim_shift=0.){auto p=best;auto c=ergonomic_contact(s,oi,finger);
        // An early down outside the Hold cannot activate it. Opening shifts
        // stay at/after its real onset; each new episode preserves its own down.
        double a=o.time+phase+down,b=target_end+up;
        json edits=json::array();std::vector<std::size_t> calendar;
        for(std::size_t i=0;i<p.at("contacts").size();++i)if(p.at("contacts")[i].at("finger")==finger)calendar.push_back(i);
        std::sort(calendar.begin(),calendar.end(),[&](auto i,auto j){return p.at("contacts")[i].at("startMs").template get<double>()<p.at("contacts")[j].at("startMs").template get<double>();});
        for(auto ci:calendar){auto &previous=p["contacts"][ci];double lo=previous.at("startMs"),hi=previous.at("endMs");
          if(hi<=a-phase||lo>=b+phase)continue;
          double served_end=-std::numeric_limits<double>::infinity(),last_hit=lo;bool served=false;
          auto observe=[&](const json &h){if(h.at("contact")!=previous.at("id"))return;
            auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &v){return v.id==h.at("source");});
            if(object==s.objects.end())return;served=true;last_hit=std::max(last_hit,h.at("timeMs").get<double>());
            served_end=std::max(served_end,discrete(*object)?object->time+8:object->end);};
          for(const auto &h:best.at("report").at("judgmentHits"))observe(h);
          for(const auto &h:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))observe(h);
          double cut=std::max({lo+8,served_end,last_hit+phase})+trim_shift;
          if(served&&cut<hi&&cut<a-phase){
            const auto path=previous.at("path");auto it=std::upper_bound(path.begin(),path.end(),cut,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
            auto q=path.back().at("point").get<judgment::Point>();
            if(it==path.begin())q=path.front().at("point").get<judgment::Point>();
            else if(it!=path.end()){auto prior=std::prev(it);double u=(cut-prior->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prior->at("timeMs").get<double>());
              auto x=prior->at("point").get<judgment::Point>(),y=it->at("point").get<judgment::Point>();q={x[0]+u*(y[0]-x[0]),x[1]+u*(y[1]-x[1])};}
            previous["endMs"]=cut;previous["path"]=json::array();for(const auto &k:path)if(k.at("timeMs").get<double>()<cut)previous["path"].push_back(k);
            previous["path"].push_back({{"timeMs",cut},{"point",q}});
            edits.push_back({{"contact",previous.at("id")},{"oldEndMs",hi},{"endMs",cut},{"reason","completed-source-tail"}});
          }else if(lo<b&&hi>a-phase){a=std::max(a,hi+phase+down);}
        }
        // The optional trimmed tail retains the original sustained span even
        // under the two independent endpoint clocks. All required scores still
        // have to survive complete native replay and per-hit TA admission.
        if(a>=b||(target_end<o.end-eps&&b-a<minimum-eps))return json(nullptr);
        c["id"]="certified-hold-"+o.id+"-"+finger;c["method"]="certified-hold-completion";
        c["startMs"]=a;c["endMs"]=b;c["path"]=json::array({json{{"timeMs",a},{"point",o.point}},json{{"timeMs",b},{"point",o.point}}});
        p["certifiedHoldCalendarEdits"]=edits;
        p["contacts"].push_back(c);return p;};
      std::string rejection;std::set<std::string> nominal;
      auto admissible=[&](json &p){if(p.is_null()){rejection="no-free-activation-window";return false;}
        if(!same_hand_geometry(p,&s)||!same_hand_techniques_compliant(s,p)){rejection="same-hand-geometry";return false;}
        p["report"]=check(s,p);const auto &r=p.at("report");auto h=hits(r),in=inputs(r),c=constraints(r),w=risks(r);
        if(!std::includes(h.begin(),h.end(),old_hits.begin(),old_hits.end())||!std::includes(h.begin(),h.end(),nominal.begin(),nominal.end())){rejection="judgment-ledger";return false;}
        if(!std::includes(in.begin(),in.end(),old_inputs.begin(),old_inputs.end())||input_rows(r)!=old_input_rows||!std::includes(old_constraints.begin(),old_constraints.end(),c.begin(),c.end())||!std::includes(old_risks.begin(),old_risks.end(),w.begin(),w.end())||r.at("issues").size()>=best.at("report").at("issues").size()){rejection="replay-ledger";return false;}
        if(!continuous_red_repair_admitted(s,best,p)){rejection="transition-motion";return false;}
        if(!nominal_acceptance_only){
        // Topology changes here: the new Hold episode and any trimmed old
        // episodes need per-judgment TA, without the refinement helper's
        // fixed-contact-topology assumption.
        std::map<std::string,std::string> old_owner;for(const auto &v:best.at("report").at("judgmentHits"))old_owner[v.at("judgment")]=v.at("contact");
        std::set<std::string> trimmed;for(const auto &edit:p.at("certifiedHoldCalendarEdits"))trimmed.insert(edit.at("contact"));
        json required={{"judgmentHits",json::array()}},old_trimmed=required,new_trimmed=required;
        for(const auto &v:r.at("judgmentHits")){auto it=old_owner.find(v.at("judgment"));if(it==old_owner.end()||it->second!=v.at("contact")||v.at("contact")==p.at("contacts").back().at("id"))required["judgmentHits"].push_back(v);
          else if(trimmed.count(v.at("contact")))new_trimmed["judgmentHits"].push_back(v);}
        for(const auto &v:best.at("report").at("judgmentHits"))if(trimmed.count(v.at("contact")))old_trimmed["judgmentHits"].push_back(v);
        const double threshold=judgment::definition("execution").at("motionReview").at("touchAreaStability").at("minimumStability");
        if(measure_touch_area_stability(s,p,required).at("minimumStability").get<double>()<threshold){rejection="touch-area-stability";return false;}
        std::map<std::string,double> old_ta;for(const auto &v:failing_touch_area_witnesses(s,best,old_trimmed))old_ta[v.at("judgment")]=v.at("stability");
        for(const auto &v:failing_touch_area_witnesses(s,p,new_trimmed)){auto it=old_ta.find(v.at("judgment"));if(it==old_ta.end()||v.at("stability").get<double>()+1e-14<it->second){rejection="trimmed-contact-TA-regression";return false;}}
        }
        p["fingerPolicy"]=finger_policy(s,p,necessity);
        if(!p.at("fingerPolicy").at("fingerScopeSupported").get<bool>()){rejection="finger-scope";return false;}
        return true;};
      auto candidate=make(0,0);bool pass=admissible(candidate);json phases=json::array();
      if(pass){nominal=hits(candidate.at("report"));for(double down:endpoint_shifts(phase)){
        if(!pass)break;for(double up:endpoint_shifts(phase)){if(!pass)break;
          const auto trims=candidate.at("certifiedHoldCalendarEdits").empty()?std::vector<double>{0.}:endpoint_shifts(phase);
          for(double trim:trims){OuterNominalReplay outer(down!=0||up!=0||trim!=0);repair_checkpoint();
            auto v=make(down,up,trim);bool ok=admissible(v);phases.push_back({{"downShiftMs",down},{"upShiftMs",up},{"trimShiftMs",trim},{"passed",ok}});if(!ok){pass=false;break;}}}
      }}
      audit.push_back({{"source",o.id},{"finger",finger},{"endMs",target_end},{"sourceEndMs",o.end},{"applied",pass},{"rejection",pass?"":rejection},{"calendarEdits",candidate.is_null()?json::array():candidate.at("certifiedHoldCalendarEdits")},{"phaseVariants",phases}});
      if(pass){best=std::move(candidate);best["measurements"]=demands(s,best);completed=true;break;}
      }
      if(completed||probes>=limit)break;
    }
    if(probes>=limit)break;
  }}catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  best["certifiedHoldCompletionAudit"]=audit;return best;
}
// Construct a Source-certified handoff from preparation thumbs to the two
// Arc indices, then place the independent outer Holds on middle fingers.
// This spends the caller's existing Hold-completion slice and replay quota.
static json shared_hold_openings(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=input.value("sharedHoldOpeningAudit",json::array());
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  const double xr=1.9/8.5*(1-2*fraction),yr=2.5/8.5*(1-2*fraction);
  const double threshold=judgment::definition("execution").at("motionReview").at("touchAreaStability").at("minimumStability");
  std::map<std::string,std::size_t> object_index;for(std::size_t i=0;i<s.objects.size();++i)object_index[s.objects[i].id]=i;
  try{for(const auto &proof:necessity.certificates){repair_checkpoint();
    if(proof.value("basis","")!="ergonomic"||proof.at("kind")!="ergonomic-sustained-overlap"||proof.at("minimumDistinctFingers")!=4)continue;
    std::vector<std::size_t> holds;for(const auto &id:proof.at("continuousSources"))if(object_index.count(id)&&s.objects[object_index.at(id)].kind=="hold")holds.push_back(object_index.at(id));
    if(holds.size()!=4)continue;std::stable_sort(holds.begin(),holds.end(),[&](auto a,auto b){return s.objects[a].point[0]<s.objects[b].point[0];});
    std::array<std::size_t,2> inner{holds[1],holds[2]},outer{holds[0],holds[3]};
    double head=proof.at("startMs"),finish=proof.at("endMs"),begin=s.objects[inner[0]].time;
    if(head-begin<6*phase||finish-head<minimum||finish-begin>16000||std::abs(s.objects[inner[1]].time-begin)>eps)continue;
    bool valid=true;for(auto oi:holds){const auto &o=s.objects[oi];if(std::abs(o.end-finish)>eps)valid=false;}
    for(auto oi:outer)if(std::abs(s.objects[oi].time-head)>eps)valid=false;
    for(std::size_t i=0;i<holds.size();++i)for(std::size_t j=0;j<i;++j)if(!ergonomic_separate(s,s.objects[holds[i]],s.objects[holds[j]],head,finish))valid=false;
    if(!valid)continue;
    std::array<std::vector<std::size_t>,2> chains;
    for(int hand=0;hand<2&&valid;++hand){
      std::vector<std::size_t> heads;for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary||o.kind!="arc"||required_arc_hand(int(o.arc.color))!=(hand?"R":"L")||o.time>head||o.end<=head+minimum)continue;
        auto q=s.target(o,head);if(std::abs(q[0]-s.objects[inner[hand]].point[0])<=2*xr&&std::abs(q[1])<=2*yr)heads.push_back(oi);}
      if(heads.size()!=1){valid=false;break;}auto current=heads.front();std::set<std::size_t> seen{current};
      while(s.objects[current].time>begin+eps){std::vector<std::size_t> previous;for(auto oi:s.objects[current].predecessors)if(!s.objects[oi].auxiliary&&s.objects[oi].arc.color==s.objects[current].arc.color)previous.push_back(oi);
        if(previous.size()!=1||!seen.insert(previous.front()).second){valid=false;break;}current=previous.front();}
      if(!valid||std::abs(s.objects[current].time-begin)>2){valid=false;break;}
      chains[hand].push_back(current);seen={current};while(s.objects[current].end<finish-eps){std::vector<std::size_t> next;
        for(auto oi:s.objects[current].successors)if(!s.objects[oi].auxiliary&&s.objects[oi].arc.color==s.objects[current].arc.color&&s.objects[oi].time>s.objects[current].time)next.push_back(oi);
        if(next.size()!=1||!seen.insert(next.front()).second||seen.size()>128){valid=false;break;}current=next.front();chains[hand].push_back(current);}
      if(std::abs(s.objects[current].end-finish)>eps)valid=false;
    }
    if(!valid)continue;std::set<std::string> covered;for(auto oi:holds)covered.insert(s.objects[oi].id);for(const auto &chain:chains)for(auto oi:chain)covered.insert(s.objects[oi].id);
    bool missing=false;for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001"&&covered.count(e.at("sources")[0]))missing=true;
    if(!missing)continue;
    const double restore=finish+4*phase;std::array<const json*,2> tails{};std::set<std::string> replaced;
    for(const auto &c:best.at("contacts")){double a=c.at("startMs"),b=c.at("endMs");if(b<=begin||a>=restore)continue;
      bool related=false;for(const auto &id:c.at("sources"))related|=covered.count(id)>0;
      for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id"))related|=covered.count(h.at("source"))>0;
      if(!related)continue;
      if(!c.at("pressSource").is_null()){valid=false;break;}
      for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")&&!covered.count(h.at("source"))&&h.at("timeMs").get<double>()<restore)valid=false;
      if(b>restore){auto f=c.at("finger").get<std::string>();if(f!="L.index"&&f!="R.index"){valid=false;break;}int hand=f=="R.index";if(tails[hand]){valid=false;break;}tails[hand]=&c;}
      replaced.insert(c.at("id"));
    }
    if(!valid)continue;
    auto arc_point=[&](int hand,double t){auto oi=chains[hand].front();for(auto next:chains[hand])if(s.objects[next].time<=t)oi=next;return s.target(s.objects[oi],t);};
    // The shared index retains the inner Hold's horizontal control. An Arc
    // may outlive its last required score; native replay and the unchanged
    // per-hit TA gate, rather than an endpoint clamp, prove every Arc duty.
    auto shared_point=[&](int hand,double t)->std::optional<judgment::Point>{auto a=arc_point(hand,t),h=s.objects[inner[hand]].point;
      return judgment::Point{h[0],std::clamp(a[1],h[1]-yr,h[1]+yr)};};
    const auto old=best;
    auto make=[&](double down_shift,double transfer_shift)->std::optional<json>{
      auto out=old;json contacts=json::array();for(const auto &c:old.at("contacts"))if(!replaced.count(c.at("id")))contacts.push_back(c);
      auto fresh_id=[&](std::string id){while(std::any_of(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==id;}))id+="-next";return id;};
      const double blend=head-2*phase+transfer_shift,arrive=head-phase+transfer_shift;
      for(int hand=0;hand<2;++hand){std::string prefix=hand?"R":"L";double down=begin+3*phase+dwell+down_shift,tail=finish+2*phase;
        if(down>=blend)return {};auto arrival=shared_point(hand,arrive);if(!arrival)return {};
        auto point=[&](double t)->std::optional<judgment::Point>{if(t<blend)return arc_point(hand,t);if(t<arrive){auto q=arc_point(hand,blend);double u=(t-blend)/(arrive-blend);return judgment::Point{q[0]+u*((*arrival)[0]-q[0]),q[1]+u*((*arrival)[1]-q[1])};}return shared_point(hand,std::min(t,finish));};
        std::vector<double> times{down,blend,arrive,tail};for(double t=down;t<finish;t+=phase/5)times.push_back(t);for(auto oi:chains[hand])for(double t:s.objects[oi].target_times)if(t>down&&t<finish)times.push_back(t);
        std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());json path=json::array(),sources=json::array();for(auto oi:chains[hand])sources.push_back(s.objects[oi].id);sources.push_back(s.objects[inner[hand]].id);
        for(double t:times){repair_checkpoint();auto q=point(t);if(!q)return {};path.push_back({{"timeMs",t},{"point",*q}});}
        if(tails[hand]){const auto &future=*tails[hand];path.push_back({{"timeMs",restore},{"point",route_edits::path_at(future,restore)}});for(const auto &k:future.at("path"))if(k.at("timeMs").get<double>()>restore)path.push_back(k);tail=future.at("endMs");for(const auto &id:future.at("sources"))if(std::find(sources.begin(),sources.end(),id)==sources.end())sources.push_back(id);}
        contacts.push_back({{"id",fresh_id("shared-hold-index-"+s.objects[inner[hand]].id)},{"finger",prefix+".index"},{"startMs",down},{"endMs",tail},{"pressSource",nullptr},{"sources",sources},{"path",path},{"method","source-shared-hold-opening"}});
        const double outer_down=head+phase+down_shift;
        const auto &outer_hold=s.objects[outer[hand]];
        auto outer_point=outer_hold.point;
        outer_point[1]=std::max({outer_point[1],route_edits::path_at(contacts.back(),outer_down)[1],
          route_edits::path_at(contacts.back(),finish)[1]});
        for(const auto &k:path){
          const double t=k.at("timeMs");
          if(t>outer_down&&t<finish)outer_point[1]=std::max(outer_point[1],k.at("point")[1].get<double>());
        }
        if(!s.accepts(outer_hold,outer_point,outer_down))return {};
        auto ground=[&](std::size_t oi,const std::string &digit,double a,double b,judgment::Point q){contacts.push_back({{"id",fresh_id("shared-hold-"+digit+"-"+s.objects[oi].id)},{"finger",prefix+"."+digit},{"startMs",a},{"endMs",b},{"pressSource",nullptr},{"sources",{s.objects[oi].id}},{"path",json::array({json{{"timeMs",a},{"point",q}},json{{"timeMs",b},{"point",q}}})},{"method","source-shared-hold-opening"}});};
        ground(inner[hand],"thumb",begin+phase+down_shift,head-4*phase+transfer_shift,s.objects[inner[hand]].point);
        ground(outer[hand],"middle",outer_down,finish,outer_point);
      }out["contacts"]=std::move(contacts);return out;
    };
    std::set<std::string> oldhits;for(const auto &h:old.at("report").at("judgmentHits"))oldhits.insert(h.at("judgment"));
    auto input_rows=[](const json &r){std::multiset<std::string> rows;for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(v.dump());return rows;};
    const auto old_inputs=input_rows(old.at("report"));
    std::string rejection;
    auto admissible=[&](json &p,const std::set<std::string> *nominal){
      if(!same_hand_geometry(p,&s)||!same_hand_techniques_compliant(s,p)){rejection="same-hand-geometry-or-technique";return false;}p["report"]=check(s,p);const auto &r=p.at("report");std::set<std::string> hits;for(const auto &h:r.at("judgmentHits"))hits.insert(h.at("judgment"));
      if(hits.size()<=oldhits.size()||!std::includes(hits.begin(),hits.end(),oldhits.begin(),oldhits.end())||(nominal&&!std::includes(hits.begin(),hits.end(),nominal->begin(),nominal->end()))){rejection="judgment-ledger";return false;}
      if(!replay_repair_progress(old.at("report"),r,hits)){rejection="replay-events";return false;}
      if(r.at("physicalContactPeak").get<int>()>old.at("report").at("physicalContactPeak").get<int>()){rejection="physical-peak";return false;}
      if(input_rows(r)!=old_inputs){rejection="physical-input-ledger";return false;}
      if(!continuous_red_repair_admitted(s,old,p)){rejection="transition-motion";return false;}
      auto local=r;local["judgmentHits"]=json::array();for(const auto &h:r.at("judgmentHits"))if(covered.count(h.at("source")))local["judgmentHits"].push_back(h);
      if(!nominal_acceptance_only&&measure_touch_area_stability(s,p,local).at("minimumStability").get<double>()<threshold){rejection="touch-area-stability";return false;}
      p["fingerPolicy"]=finger_policy(s,p,necessity);bool scope=p.at("fingerPolicy").at("fingerScopeSupported").get<bool>()&&p.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>();if(!scope)rejection="Source-scope";return scope;
    };
    auto candidate=make(0,0);bool accepted=candidate&&admissible(*candidate,nullptr);json phases=json::array({json{{"downShiftMs",0},{"transferShiftMs",0},{"passed",accepted}}});
    if(accepted){std::set<std::string> nominal;for(const auto &h:candidate->at("report").at("judgmentHits"))nominal.insert(h.at("judgment"));
      for(double a:endpoint_shifts(phase)){if(!accepted)break;for(double b:endpoint_shifts(phase)){if(a==0&&b==0)continue;OuterNominalReplay probe(a!=0||b!=0);auto p=make(a,b);bool pass=p&&admissible(*p,&nominal);phases.push_back({{"downShiftMs",a},{"transferShiftMs",b},{"passed",pass}});accepted&=pass;if(!accepted)break;}}
    }
    audit.push_back({{"method","source-shared-hold-opening"},{"certificateId",proof.at("id")},{"usedInPlan",accepted},{"phaseVariants",phases},{"rejection",accepted?"":rejection}});
    if(accepted){best=std::move(*candidate);break;}
    // One geometric family uses one existing proposal slot; a failed phase
    // does not manufacture another independent search or repair allowance.
    break;
  }}catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  best["sharedHoldOpeningAudit"]=std::move(audit);return best;
}
namespace {
// A certified stationary press can steal an opening Arc tick before its
// correct moving index arrives. Spend only the early part of the physical
// input window, then let the established controllers score their own Arcs.
void release_incidental_head_press(const judgment::Source &s,json &best,const Necessity &necessity){
  if(legacy_endpoint_diagnostics()||necessity.certificates.empty())return;
  std::map<std::string,std::set<std::string>> heads;
  for(const auto &issue:best.at("report").at("issues"))
    if(issue.at("rule")=="T003"&&issue.at("reason")=="Stationary shortcut depends on insufficient margin"&&issue.at("sources").size()==2)
      heads[issue.at("sources")[1]].insert(issue.at("sources")[0]);
  if(heads.empty())return;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  for(std::size_t i=0;i<best.at("contacts").size();++i){
    const auto &c=best.at("contacts")[i];auto h=heads.find(c.at("id"));
    if(h==heads.end()||c.at("finger").get<std::string>().substr(2)=="index"||!c.at("sources").is_array()||c.at("sources").size()!=1||
       c.at("pressSource")!=c.at("sources")[0]||c.at("endMs").get<double>()-c.at("startMs").get<double>()>dwell+eps)continue;
    const auto &sky=*objects.at(c.at("pressSource"));if(sky.kind!="sky"||sky.ticks.size()!=1)continue;
    bool at_head=true;
    for(const auto &id:h->second){const auto &arc=*objects.at(id);
      if(arc.kind!="arc"||arc.auxiliary||std::abs(arc.time-sky.time)>eps||!s.accepts(arc,sky.point,arc.time))at_head=false;}
    if(!at_head)continue;
    const auto &tick=s.ticks[sky.ticks.front()];
    const double down=tick.early+phase,up=sky.time-1.;
    if(down>=up||up-down>dwell||down+phase>tick.end||up>c.at("endMs").get<double>())continue;
    repair_checkpoint();auto candidate=best;auto &press=candidate["contacts"][i];
    const auto point=c.at("path").front().at("point");
    press["startMs"]=down;press["endMs"]=up;
    press["path"]=json::array({json{{"timeMs",down},{"point",point}},json{{"timeMs",up},{"point",point}}});
    auto r=check(s,candidate);const auto &old=best.at("report");
    if(!replay_repair_progress(old,r,{}))continue;
    std::set<std::string> acquired;
    for(const auto &v:r.at("judgmentHits"))if(h->second.count(v.at("source"))){
      const auto &arc=*objects.at(v.at("source"));const auto owner=required_arc_hand(int(arc.arc.color))+".index";
      for(const auto &controller:candidate.at("contacts"))if(controller.at("id")==v.at("contact")&&controller.at("finger")==owner&&
          std::find(controller.at("sources").begin(),controller.at("sources").end(),v.at("source"))!=controller.at("sources").end())
        acquired.insert(v.at("source"));
    }
    if(acquired!=h->second)continue;
    std::multiset<std::string> inputs,expected;
    for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(v.dump());
    for(auto v:old.at("timelineAudit").at("physicalInputConsumptions")){
      if(v.at("contact")==c.at("id")&&v.at("source")==sky.id)v["timeMs"]=down;
      expected.insert(v.dump());
    }
    if(inputs!=expected||!refinement_touch_area_admitted(s,best,old,candidate,r)||
       !continuous_red_repair_admitted(s,best,candidate))continue;
    candidate["report"]=std::move(r);auto policy=finger_policy(s,candidate,necessity);
    if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())continue;
    candidate["fingerPolicy"]=std::move(policy);candidate["measurements"]=demands(s,candidate);
    candidate["incidentalHeadRelease"]={{"input",sky.id},{"movingControllersRecovered",acquired},{"downMs",down},{"upMs",up}};
    best=std::move(candidate);
  }
}
}
json apply_ergonomic_candidates(const judgment::Source &s,const json &input,const Necessity &necessity){
  MotionFrame motion_frame(s);
  auto best=input;
  try{release_incidental_head_press(s,best,necessity);}catch(const RepairDeadlineReached &){}
  {WorkSlice work_slice(.12);RepairBudget budget(2.);
    best=shared_hold_openings(s,best,necessity);
    best=recover_hold_activations(s,best,necessity);
    best=complete_certified_holds(s,best,necessity);}
  // Missing certified downs get the inexpensive matched batch before costly
  // whole-control offloads. A partially applied proof is still pending work.
  bool missing_certified_down=false;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001")
    for(const auto &p:necessity.certificates)if(std::find(p.at("downSources").begin(),p.at("downSources").end(),e.at("sources")[0])!=p.at("downSources").end())missing_certified_down=true;
  if(missing_certified_down&&!solve_expired(3))try{RepairBudget packets(2.);best=complete_necessary_packets(s,best,necessity);}catch(const RepairDeadlineReached &){}
  try{best=BuildCertifiedContinuousPortfolio(s,best,necessity);}catch(const RepairDeadlineReached &){}
  json audit=best.value("ergonomicCandidateAudit",json::array());
  auto hitset=[](const json &r){std::set<std::string> v;for(const auto &h:r.at("judgmentHits"))v.insert(h.at("judgment"));return v;};
  auto failures=[](const json &r){auto v=stable_rule_keys(r);auto a=stable_event_keys(r.at("timelineAudit").at("ambiguities"));v.insert(a.begin(),a.end());return v;};
  auto risks=[](const json &r){std::set<std::string> v;if(red_repair_phase)return v;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002"||w.at("rule")=="T003")v.insert(stable_event_key(w));return v;};
  // Hold activation has an interval and must not enter Tap/Sky-only packet
  // builders, which place their discrete down at the exact nominal onset.
  auto input_sources=[](const json &proof){auto ids=proof.value("downSources",json::array());
    for(const auto &id:proof.value("holdActivationSources",json::array()))ids.push_back(id);return ids;};
  auto missing_down=[&](const json &proof){for(const auto &id:input_sources(proof)){
    bool hit=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==id)hit=true;
    if(!hit)return true;
  }return false;};
  auto proofs=necessity.certificates;
  std::stable_sort(proofs.begin(),proofs.end(),[&](const json &a,const json &b){return missing_down(a)>missing_down(b);});
  try{for(const auto &proof:proofs){if(proof.value("basis","")!="ergonomic")continue;
    if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!missing_down(proof)&&repair_work_exhausted())continue;
    if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!proof.contains("candidateContacts")){
      for(const auto &id:input_sources(proof)){
        auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
        if(it==s.objects.end()||(!discrete(*it)&&it->kind!="hold"))continue;
        const bool hold_down=it->kind=="hold"&&proof.value("supportMethod","")=="single-judgment-hold-input-window";
        if(it->kind=="hold"&&!hold_down)continue;
        bool hit=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==id)hit=true;
        if(hold_down&&hit)continue;
        bool mirror_frame=false;for(const auto &object:s.objects)if(std::abs(object.point[0]-.5)>eps){mirror_frame=object.point[0]>.5;break;}
        std::vector<std::string> thumbs=(it->point[0]>.5||(it->point[0]==.5&&mirror_frame))?std::vector<std::string>{"R.thumb","L.thumb"}:std::vector<std::string>{"L.thumb","R.thumb"};
        for(const auto &thumb:thumbs){
          auto candidate=best;
          if(hit){
            bool offloaded=false;
            for(auto &c:candidate["contacts"]){
              bool owns=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==id&&h.at("contact")==c.at("id"))owns=true;
              if(!owns||(c.at("finger")!="L.index"&&c.at("finger")!="R.index"))continue;
              const judgment::Object *control=nullptr;
              for(const auto &sid:c.at("sources"))for(const auto &o:s.objects)if(o.id==sid&&(o.kind=="arc"||o.kind=="hold")&&!o.auxiliary&&o.time<=it->time&&o.end>=it->time+8)control=&o;
              if(!control)continue;
              // Removing the down removes its complete index excursion. A
              // nearby-knot patch can leave short controls on a return chord.
              auto &path=c["path"];
              double lo=std::max(c.at("startMs").get<double>(),control->time);
              double hi=std::min(c.at("endMs").get<double>(),control->end);
              for(auto &k:path){double t=k.at("timeMs");if(t>=lo&&t<=hi)k["point"]=s.target(*control,t);}
              for(double t:control->target_times)if(t>=lo&&t<=hi)path.push_back({{"timeMs",t},{"point",s.target(*control,t)}});
              for(double t:{lo,hi})path.push_back({{"timeMs",t},{"point",s.target(*control,t)}});
              std::stable_sort(path.begin(),path.end(),[](const json &a,const json &b){return a.at("timeMs").get<double>()<b.at("timeMs").get<double>();});
              path.erase(std::unique(path.begin(),path.end(),[](const json &a,const json &b){return a.at("timeMs")==b.at("timeMs");}),path.end());
              if(c.at("pressSource")==id)c["pressSource"]=nullptr;
              json retained=json::array();for(const auto &sid:c.at("sources"))if(sid!=id)retained.push_back(sid);c["sources"]=retained;offloaded=true;
            }
            if(!offloaded)continue;
          }
          auto contact=ergonomic_contact(s,std::size_t(it-s.objects.begin()),thumb);
          if(hold_down){const auto &window=proof.at("activationWindowMs");
            double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
            double down=(window[0].get<double>()+window[1].get<double>()-dwell)/2;
            contact["startMs"]=down;contact["endMs"]=down+dwell;contact["path"]={json{{"timeMs",down},{"point",it->point}},json{{"timeMs",down+dwell},{"point",it->point}}};}
          candidate["contacts"].push_back(contact);
          auto oldhits=hitset(best.at("report")),oldfail=failures(best.at("report")),oldrisks=risks(best.at("report"));
          std::set<std::string> oldinputs;for(const auto &v:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))oldinputs.insert(v.at("source"));
          auto admissible=[&](json &p){if(!same_hand_geometry(p,&s)||!same_hand_techniques_compliant(s,p))return false;p["report"]=check(s,p);const auto &r=p.at("report");
            auto h=hitset(r),f=failures(r),w=risks(r);std::set<std::string> inputs;for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(v.at("source"));
            if(r.at("physicalContactPeak").get<int>()>5||!std::includes(h.begin(),h.end(),oldhits.begin(),oldhits.end())||!std::includes(oldfail.begin(),oldfail.end(),f.begin(),f.end())||!std::includes(oldrisks.begin(),oldrisks.end(),w.begin(),w.end())||!std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end()))return false;
            if(hold_down){auto warnings=[](const json &report){json rows=json::array();for(const auto &e:report.at("warnings"))if(e.at("rule")=="T002"||e.at("rule")=="T003")rows.push_back(e);return stable_event_rows(rows);};
              auto before=warnings(best.at("report")),after=warnings(r);
              if(!replay_repair_progress(best.at("report"),r,h)||!std::includes(before.begin(),before.end(),after.begin(),after.end())||
                 stable_event_rows(r.at("timelineAudit").at("physicalInputConsumptions"))!=stable_event_rows(best.at("report").at("timelineAudit").at("physicalInputConsumptions")))return false;}
            p["fingerPolicy"]=finger_policy(s,p,necessity);return p.at("fingerPolicy").at("fingerScopeSupported").get<bool>();};
          bool clean=admissible(candidate);
          double before=demands(s,best).at("cost").at("total"),after=clean?demands(s,candidate).at("cost").at("total").get<double>():before;
          bool accepted=clean&&(candidate.at("report").at("issues").size()<best.at("report").at("issues").size()||after+proof.value("sameHandSpanCoordinationCost",0.)<before);
          json phases=json::array({json{{"endpointShiftMs",0},{"passed",clean}}});
          if(accepted)for(double delta:endpoint_shifts(robustness_settings().at("phaseMs").get<double>(),false)){
            OuterNominalReplay probe(delta!=0);auto v=candidate;auto &c=v["contacts"].back();
            double shift=hold_down?delta:delta/4;c["startMs"]=c.at("startMs").get<double>()+shift;c["endMs"]=c.at("endMs").get<double>()+shift;for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+shift;
            bool pass=admissible(v);accepted&=pass;phases.push_back({{"endpointShiftMs",delta},{"passed",pass}});
          }
          audit.push_back({{"certificateId",proof.at("id")},{"usedInPlan",accepted},{"phaseVariants",phases}});
          if(accepted){best=std::move(candidate);best["measurements"]=demands(s,best);break;}
        }
      }
      continue;
    }
    auto candidate=best;std::set<std::string> covered;for(const auto &id:proof.at("sources"))covered.insert(id);
    json additions=json::array();
    if(proof.contains("candidateContacts")){
      additions=proof.at("candidateContacts");covered.clear();for(const auto &c:additions)covered.insert(c.at("pressSource"));
    }
    else {
      std::vector<std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)if(std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(s.objects[i].id))!=proof.at("continuousSources").end())objects.push_back(i);
      if(objects.size()<3||objects.size()>4)continue;
      const bool reflected=source_search_mirror(s);
      std::stable_sort(objects.begin(),objects.end(),[&](auto i,auto j){return source_search_key(s.objects[i],reflected)<source_search_key(s.objects[j],reflected);});
      // Sorting sources by x does not assign physical color roles: a blue
      // source can be to the right of red. Enumerate the small role matching
      // with native-dye-conditioned hands at each tick and exact same-hand geometry.
      std::vector<std::string> fingers{"L.index","R.index","L.thumb","R.thumb"};
      if(reflected)for(auto &f:fingers)f[0]=f[0]=='L'?'R':'L';
      std::vector<std::string> owners,trial;json routes=json::array();double minimum_cost=std::numeric_limits<double>::infinity();
      std::function<void(std::size_t,double)> match=[&](std::size_t k,double cost){
        if(k==objects.size()){if(cost<minimum_cost-eps&&same_hand_geometry(json{{"contacts",routes}},&s)){minimum_cost=cost;owners=trial;}return;}
        for(const auto &f:fingers){if(std::find(trial.begin(),trial.end(),f)!=trial.end()||!arc_candidate_span(s,s.objects[objects[k]],f,s.objects[objects[k]].time,s.objects[objects[k]].end))continue;
          auto c=ergonomic_contact(s,objects[k],f);double extra=f.substr(2)=="index"?0.:1.;
          if(s.objects[objects[k]].kind=="arc"&&extra)extra+=1.;
          routes.push_back(c);trial.push_back(f);match(k+1,cost+extra);trial.pop_back();routes.erase(routes.size()-1);
        }
      };match(0,0.);
      if(owners.empty()){
        double lo=proof.at("startMs"),hi=proof.at("endMs");
        // Candidate extent follows the actual continuous Source support;
        // fresh finger_policy below still decides every object's permission.
        for(auto oi:objects){lo=std::min(lo,s.objects[oi].time);hi=std::max(hi,s.objects[oi].end);}
        auto alternatives=local_layer_candidates(s,best,necessity,lo,hi);
        const auto oldhits=hitset(best.at("report")),oldfail=failures(best.at("report")),oldrisks=risks(best.at("report"));
        std::set<std::string> oldinputs;for(const auto &v:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))oldinputs.insert(v.at("source"));
        auto valid=[&](json &q){
          if(!same_hand_geometry(q,&s)||!same_hand_techniques_compliant(s,q))return false;
          q["report"]=check(s,q);const auto &r=q.at("report");auto h=hitset(r),f=failures(r),w=risks(r);
          std::set<std::string> inputs;for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(v.at("source"));
          if(!std::includes(h.begin(),h.end(),oldhits.begin(),oldhits.end())||!std::includes(oldfail.begin(),oldfail.end(),f.begin(),f.end())||!std::includes(oldrisks.begin(),oldrisks.end(),w.begin(),w.end())||!std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end()))return false;
          if(r.at("physicalContactPeak").get<int>()>std::max(best.at("report").at("physicalContactPeak").get<int>(),proof.at("minimumDistinctFingers").get<int>()))return false;
          q["fingerPolicy"]=finger_policy(s,q,necessity);return q.at("fingerPolicy").at("fingerScopeSupported").get<bool>();
        };
        std::size_t tried=0;bool applied=false;
        for(auto &q:alternatives){repair_checkpoint();++tried;
          if(measure_route_speed_excess(q)>=measure_route_speed_excess(best)-eps||!valid(q))continue;
          bool robust=true;
          for(double delta:endpoint_shifts(robustness_settings().at("phaseMs").get<double>(),false)){
            OuterNominalReplay probe(delta!=0);auto v=q;
            for(auto &c:v["contacts"]){auto original=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &x){return x.at("id")==c.at("id");});
              if(original!=best.at("contacts").end()&&*original==c)continue;
              if(c.at("pressSource").is_null()){if(!ergonomic_endpoints(c,delta)){robust=false;break;}}
              else {c["startMs"]=c.at("startMs").get<double>()+delta;c["endMs"]=c.at("endMs").get<double>()+delta;for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+delta;}
            }
            if(!robust||!valid(v)){robust=false;break;}
          }
          if(robust){best=std::move(q);best["measurements"]=demands(s,best);applied=true;}
        }
        audit.push_back({{"certificateId",proof.at("id")},{"status",applied?"local-takeover-applied":"local-takeover-unresolved"},{"candidates",tried},{"usedInPlan",applied}});continue;
      }
      for(std::size_t j=0;j<objects.size();++j)additions.push_back(ergonomic_contact(s,objects[j],owners[j]));
      // Discrete downs remain on their original base contacts. Full replay
      // rejects busy-finger collisions instead of silently moving other inputs.
      covered.clear();for(const auto &id:proof.at("continuousSources"))covered.insert(id);
    }
    std::map<std::string,std::set<std::string>> actual;
    std::map<std::string,double> last_hit_time;
    for(const auto &h:best.at("report").at("judgmentHits")){
      actual[h.at("contact")].insert(h.at("source"));
      auto &lt=last_hit_time[h.at("contact")];
      lt=std::max(lt,h.at("timeMs").get<double>());
    }
    const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
    std::map<std::string,double> addition_first_start;
    for(const auto &d:additions){
      auto f=d.at("finger").get<std::string>();double st=d.at("startMs").get<double>();
      auto it=addition_first_start.find(f);
      if(it==addition_first_start.end()||st<it->second)addition_first_start[f]=st;
    }
    json retained=json::array();bool blocked=false;
    for(const auto &c:best.at("contacts")){
      bool affected=false;auto sources=actual[c.at("id")];for(const auto &id:c.value("sources",json::array()))sources.insert(id);
      for(const auto &id:sources)if(covered.count(id))affected=true;
      if(!affected){
        auto it_add=addition_first_start.find(c.at("finger").get<std::string>());
        if(proof.at("kind")=="ergonomic-sustained-overlap"&&it_add!=addition_first_start.end()){
          double t_add=it_add->second;
          double c_start=c.at("startMs").get<double>(),c_end=c.at("endMs").get<double>();
          auto lt_it=last_hit_time.find(c.at("id"));
          double lh=(lt_it==last_hit_time.end()?c_start:lt_it->second);
          if(c_start<t_add&&c_end>t_add-phase-8&&lh+phase+4<=t_add-phase-4){
            auto d=c;double trim_end=std::max(c_start+8,lh+phase+4);
            d["endMs"]=trim_end;
            const auto &path=c.at("path");
            auto pt_at=[&](double t){auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
              if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
              auto prev=std::prev(it);double f=(t-prev->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prev->at("timeMs").get<double>());
              auto a=prev->at("point").get<judgment::Point>(),b=it->at("point").get<judgment::Point>();return judgment::Point{a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])};};
            d["path"]=json::array();for(const auto &k:path)if(k.at("timeMs").get<double>()<trim_end)d["path"].push_back(k);
            d["path"].push_back({{"timeMs",trim_end},{"point",pt_at(trim_end)}});
            retained.push_back(std::move(d));continue;
          }
        }
        retained.push_back(c);continue;
      }
      bool mixed=false;for(const auto &id:sources)if(!covered.count(id))mixed=true;
      // An earlier partial completion can already own one of these controls.
      // Rebuild that episode together with the complete certified group when
      // every actual/declared duty is included; the full replay below retains
      // its hits and input consumptions. Mixed auxiliary duties stay intact.
      if(mixed&&c.at("finger")!="L.index"&&c.at("finger")!="R.index"){blocked=true;break;}
      if(mixed){
        double lo=1e99,hi=-1e99;for(const auto &d:additions){lo=std::min(lo,d.at("startMs").get<double>());hi=std::max(hi,d.at("endMs").get<double>());}
        lo-=phase+4;hi+=phase+4;
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")&&!covered.count(h.at("source"))&&h.at("timeMs").get<double>()>lo&&h.at("timeMs").get<double>()<hi)blocked=true;
        auto point_at=[&](double t){const auto &path=c.at("path");auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
          if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
          auto prev=std::prev(it);double f=(t-prev->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prev->at("timeMs").get<double>());
          auto a=prev->at("point").get<judgment::Point>(),b=it->at("point").get<judgment::Point>();return judgment::Point{a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])};};
        auto crop=[&](double a,double b,bool suffix){if(b<=a)return;auto d=c;d["startMs"]=a;d["endMs"]=b;if(suffix){d["id"]=c.at("id").get<std::string>()+"-ergonomic-suffix";d["pressSource"]=nullptr;}
          d["path"]=json::array({json{{"timeMs",a},{"point",point_at(a)}}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)d["path"].push_back(k);
          d["path"].push_back({{"timeMs",b},{"point",point_at(b)}});d["sources"]=json::array();for(const auto &id:sources)if(!covered.count(id))d["sources"].push_back(id);retained.push_back(std::move(d));};
        crop(c.at("startMs"),std::min(lo,c.at("endMs").get<double>()),false);crop(std::max(hi,c.at("startMs").get<double>()),c.at("endMs"),true);
      }
    }
    if(blocked&&proof.at("kind")=="ergonomic-sustained-overlap"){
      // Surgical Hold-to-Thumb offload when L.index/R.index carry ongoing Arcs
      // across adjacent segments: keep index carriers intact (stripping only
      // rapid up/down sweep detours to the non-mergeable ground Holds) and place
      // dedicated stationary thumb contacts on the 1-2 non-mergeable Holds.
      std::vector<std::size_t> holds_in_proof,arcs_in_proof;
      for(std::size_t i=0;i<s.objects.size();++i){
        const auto &o=s.objects[i];
        if(std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(o.id))==proof.at("continuousSources").end())continue;
        if(o.kind=="hold")holds_in_proof.push_back(i);
        else if(o.kind=="arc")arcs_in_proof.push_back(i);
      }
      if(!holds_in_proof.empty()&&holds_in_proof.size()<=2&&!arcs_in_proof.empty()){
        std::sort(holds_in_proof.begin(),holds_in_proof.end(),[&](auto i,auto j){return s.objects[i].point[0]<s.objects[j].point[0];});
        std::vector<std::string> thumb_names;
        if(holds_in_proof.size()==1)thumb_names.push_back(s.objects[holds_in_proof[0]].point[0]<.5?"L.thumb":"R.thumb");
        else thumb_names={"L.thumb","R.thumb"};
        json thumb_additions=json::array();std::set<std::string> offload_ids;
        bool thumb_conflict=false;
        for(std::size_t k=0;k<holds_in_proof.size();++k){
          const auto &h=s.objects[holds_in_proof[k]];
          const auto &tf=thumb_names[k];
          for(const auto &c:best.at("contacts")){
            if(c.at("finger")!=tf)continue;
            if(c.at("startMs").get<double>()<h.end+phase+8&&c.at("endMs").get<double>()>h.time-phase-8){thumb_conflict=true;break;}
          }
          if(thumb_conflict)break;
          auto tc=ergonomic_contact(s,holds_in_proof[k],tf);
          double proof_a_t=proof.at("startMs").get<double>();
          if(h.time+24<proof_a_t){
            double start_t=proof_a_t;
            tc["startMs"]=start_t;
            double end_t=tc.at("endMs");
            tc["path"]=json::array({json{{"timeMs",start_t},{"point",s.target(h,start_t)}},json{{"timeMs",end_t},{"point",s.target(h,end_t)}}});
          }
          thumb_additions.push_back(std::move(tc));
          offload_ids.insert(h.id);
        }
        if(!thumb_conflict&&!thumb_additions.empty()){
          double h_lo=1e99,h_hi=-1e99;
          for(auto hi_idx:holds_in_proof){h_lo=std::min(h_lo,s.objects[hi_idx].time);h_hi=std::max(h_hi,s.objects[hi_idx].end);}
          // Map each index contact to its active non-hold Arc objects during [h_lo, h_hi]
          std::map<std::string,std::vector<std::pair<double,std::size_t>>> contact_arc_hits;
          std::map<std::string,std::size_t> obj_idx;
          for(std::size_t i=0;i<s.objects.size();++i)obj_idx[s.objects[i].id]=i;
          for(const auto &hit:best.at("report").at("judgmentHits")){
            double ht=hit.at("timeMs").get<double>();
            if(ht<h_lo-60||ht>h_hi+60)continue;
            auto it=obj_idx.find(hit.at("source").get<std::string>());
            if(it!=obj_idx.end()&&s.objects[it->second].kind=="arc")
              contact_arc_hits[hit.at("contact").get<std::string>()].push_back({ht,it->second});
          }
          json surgical_retained=json::array();
          for(const auto &c:best.at("contacts")){
            auto d=c;
            bool touches_hold=false;
            for(const auto &sid:actual[c.at("id")])if(offload_ids.count(sid))touches_hold=true;
            for(const auto &sid:c.value("sources",json::array()))if(offload_ids.count(sid))touches_hold=true;
            if(touches_hold&&(c.at("finger")=="L.index"||c.at("finger")=="R.index")){
              // Strip offloaded Hold IDs from sources; if this index contact has
              // no non-hold hits at all, drop it (thumb now owns the Hold exclusively).
              bool has_other_hit=false;
              for(const auto &sid:actual[c.at("id")])if(!offload_ids.count(sid))has_other_hit=true;
              if(!has_other_hit&&c.at("pressSource").is_null())continue;
              json new_srcs=json::array();
              for(const auto &sid:c.value("sources",json::array()))if(!offload_ids.count(sid))new_srcs.push_back(sid);
              d["sources"]=std::move(new_srcs);
              // Smooth out rapid ground-Hold dips inside [h_lo, h_hi] onto the contact's own Arcs
              auto &ah=contact_arc_hits[c.at("id").get<std::string>()];
              if(!ah.empty()){
                std::sort(ah.begin(),ah.end());
                double c_start=d.at("startMs").get<double>(),c_end=d.at("endMs").get<double>();
                double proof_a=proof.at("startMs").get<double>(),proof_b=proof.at("endMs").get<double>();
                double eff_lo=std::max(h_lo,proof_a);
                double win_lo=std::max(c_start,eff_lo-8),win_hi=std::min(c_end,std::max(h_hi,proof_b)+8);
                // If an unrelated non-arc hit (e.g. an opening Tap at hold onset) lies before
                // proof_a, clamp win_lo after that hit so we still smooth the sustained overlap!
                bool has_other_non_arc_hit=false;
                for(const auto &hit:best.at("report").at("judgmentHits")){
                  if(hit.at("contact")!=c.at("id"))continue;
                  double ht=hit.at("timeMs").get<double>();
                  if(ht<win_lo-4||ht>win_hi+4)continue;
                  auto sid=hit.at("source").get<std::string>();
                  if(offload_ids.count(sid))continue;
                  auto it=obj_idx.find(sid);
                  if(it!=obj_idx.end()&&s.objects[it->second].kind!="arc"){
                    if(ht+12<proof_a)win_lo=std::max(win_lo,ht+12);
                    else if(ht-12>proof_b)win_hi=std::min(win_hi,ht-12);
                    else {has_other_non_arc_hit=true;break;}
                  }
                }
                if(!has_other_non_arc_hit&&win_hi>win_lo+4){
                  auto arc_pt=[&](double t)->judgment::Point{
                    std::size_t best_oi=ah.front().second;double best_dt=1e99;
                    for(auto [ht,oi]:ah){
                      const auto &ao=s.objects[oi];
                      if(t>=ao.time-eps&&t<=ao.end+eps){best_oi=oi;best_dt=0;break;}
                      double dd=std::abs(ht-t);if(dd<best_dt){best_dt=dd;best_oi=oi;}
                    }
                    return s.target(s.objects[best_oi],t);
                  };
                  json new_path=json::array();
                  for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<win_lo-eps)new_path.push_back(k);
                  std::vector<double> ts{win_lo,win_hi};
                  for(double t=win_lo+20;t<win_hi-eps;t+=20)ts.push_back(t);
                  for(auto [ht,oi]:ah){
                    const auto &ao=s.objects[oi];
                    for(double t:{ao.time,ao.end})if(t>win_lo&&t<win_hi)ts.push_back(t);
                  }
                  std::sort(ts.begin(),ts.end());ts.erase(std::unique(ts.begin(),ts.end(),[](double x,double y){return std::abs(x-y)<1e-6;}),ts.end());
                  for(double t:ts)new_path.push_back({{"timeMs",t},{"point",arc_pt(t)}});
                  for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>win_hi+eps)new_path.push_back(k);
                  if(new_path.size()>=2)d["path"]=std::move(new_path);
                }
              }
            }
            surgical_retained.push_back(std::move(d));
          }
          additions=std::move(thumb_additions);
          retained=std::move(surgical_retained);
          blocked=false;
        }
      }
    }
    if(blocked){audit.push_back({{"certificateId",proof.at("id")},{"status","mixed-or-existing-extra-contact-preserved"}});continue;}
    for(const auto &c:additions)retained.push_back(c);candidate["contacts"]=retained;
    if(!same_hand_geometry(candidate,&s)||!same_hand_techniques_compliant(s,candidate)){
      audit.push_back({{"certificateId",proof.at("id")},{"usedInPlan",false},{"rejection","same-hand-calendar-or-span"},
        {"phaseVariants",json::array({json{{"endpointShiftMs",0},{"passed",false}}})}});continue;
    }
    candidate["report"]=check(s,candidate);
    auto oldhits=hitset(best.at("report")),oldfail=failures(best.at("report")),oldrisks=risks(best.at("report"));
    std::set<std::string> oldinputs;for(const auto &c:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))oldinputs.insert(c.at("source"));
    std::string rejection;
    auto admissible=[&](json &p){const auto &r=p.at("report");auto h=hitset(r),f=failures(r),w=risks(r);
      std::set<std::string> inputs;for(const auto &c:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(c.at("source"));
      if(!std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end())){rejection="physical-input-ledger";return false;}
      if(!std::includes(h.begin(),h.end(),oldhits.begin(),oldhits.end())){rejection="judgment-ledger";return false;}
      if(!std::includes(oldfail.begin(),oldfail.end(),f.begin(),f.end())){rejection="replay-constraints";return false;}
      if(!std::includes(oldrisks.begin(),oldrisks.end(),w.begin(),w.end())){rejection="margins";return false;}
      if(r.at("physicalContactPeak").get<int>()>std::max(best.at("report").at("physicalContactPeak").get<int>(),proof.at("minimumDistinctFingers").get<int>())){rejection="physical-peak";return false;}
      p["fingerPolicy"]=finger_policy(s,p,necessity);bool pass=p.at("fingerPolicy").at("fingerScopeSupported").get<bool>();if(!pass)rejection="actual-finger-scope";return pass;};
    auto sweep_pressure=[](const json &plan){
      double total=0.;constexpr double ref_speed=4.0;
      for(const auto &c:plan.at("contacts")){
        const auto &path=c.at("path");
        for(std::size_t i=1;i<path.size();++i){
          double dt=(path[i].at("timeMs").get<double>()-path[i-1].at("timeMs").get<double>())/1000.;
          if(dt<=1e-6)continue;
          auto p0=path[i-1].at("point").get<judgment::Point>(),p1=path[i].at("point").get<judgment::Point>();
          double dist=compat::hypot(p1[0]-p0[0],p1[1]-p0[1]);
          double speed=dist/dt;
          if(speed>ref_speed)total+=dist*std::log2(speed/ref_speed);
        }
      }
      return total;
    };
    auto before_dem=demands(s,best).at("cost"),after_dem=demands(s,candidate).at("cost");
    double before=before_dem.at("total"),after=after_dem.at("total");
    bool reduces_sustained_sweep=false;
    if(proof.at("kind")=="ergonomic-sustained-overlap"){
      double sb=sweep_pressure(best),sa=sweep_pressure(candidate);
      before+=sb;after+=sa;
      double tb=before_dem.value("continuousTravel",0.)+sb,ta=after_dem.value("continuousTravel",0.)+sa;
      reduces_sustained_sweep=(ta+0.1<tb);
    }
    double overhead=proof.value("sameHandSpanCoordinationCost",0.);
    bool nominal=admissible(candidate);
    bool accepted=nominal&&(after+overhead<before||reduces_sustained_sweep||candidate.at("report").at("issues").size()<best.at("report").at("issues").size());
    if(nominal&&!accepted)rejection="no-cost-or-replay-improvement";
    json phases=json::array({json{{"endpointShiftMs",0},{"passed",nominal}}});
    if(accepted)for(double delta:endpoint_shifts(robustness_settings().at("phaseMs").get<double>(),false)){OuterNominalReplay outer_probe(delta!=0);
      auto v=candidate;for(auto &c:v["contacts"])if(c.value("method","")=="source-ergonomic-candidate"){
        // Preserve plateau and motion clocks; move only continuous endpoints.
        if(c.at("pressSource").is_null()){
          if(!ergonomic_endpoints(c,delta)){accepted=false;break;}
        }else{double shift=delta/4; c["startMs"]=c.at("startMs").get<double>()+shift;c["endMs"]=c.at("endMs").get<double>()+shift;for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+shift;}
      }
      v["report"]=check(s,v);bool pass=admissible(v);phases.push_back({{"endpointShiftMs",delta},{"passed",pass}});accepted&=pass;
    }
    audit.push_back({{"certificateId",proof.at("id")},{"twoIndexCost",before},{"ergonomicCost",after+overhead},{"usedInPlan",accepted},{"phaseVariants",phases},{"rejection",accepted?"":rejection}});
    if(accepted){best=std::move(candidate);best["measurements"]=demands(s,best);}
  }
  }catch(const RepairDeadlineReached &){best["ergonomicCandidateBudgetExhausted"]=true;}
  if(best.at("contacts")!=input.at("contacts")&&input.at("report").at("status")=="valid"&&
      review_route_motion(input).at("yellowLineClear").get<bool>()&&!review_route_motion(best).at("yellowLineClear").get<bool>()){
    best=input;audit.push_back({{"certificateId",nullptr},{"method","preserve-clean-motion"},{"usedInPlan",false},{"rejection","yellow-motion-regression"}});
  }
  best["ergonomicCandidateAudit"]=audit;best["fingerPolicy"]=finger_policy(s,best,necessity);return best;
}
// A middle can replace the released preparation thumb in a real four-Hold
// arrangement when both indices already share their Hold and Arc duties.
// This uses the existing four-control Source witness and its original quota;
// it never turns an ergonomic preference into unrestricted digit permission.
json finger_policy(const judgment::Source &s,const json &plan,const Necessity &necessity){
  const auto &native=plan.at("report");
  return eda::assess_finger_scope(s,plan,necessity,native,arc_hand_violations(s,plan,native));
}
}
