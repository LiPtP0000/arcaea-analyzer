#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include <stdexcept>

namespace arcaea::schedule::eda {
bool DrcOracle::passage(std::size_t object,judgment::Point point,double time) const {
  return design_.source().accepts(design_.objects().at(object),point,time);
}
bool DrcOracle::native_eligibility(std::size_t tick,const TimelineContactView &contact,
                                  const TimelineFrameView &frame) const {
  if(&frame.source!=&design_.source())throw std::invalid_argument("Observer Source mismatch");
  const auto &t=design_.ticks().at(tick);
  const auto &o=design_.objects().at(t.object);
  // Discrete consumption is assigned by the timeline packet matcher; a box
  // intersection alone cannot predict which actual down consumes the object.
  if(o.kind=="tap"||o.kind=="sky")return false;
  bool window=false;
  for(auto w:design_.source().windows(t))
    if(frame.time>=w[0]-1e-7&&frame.time<=w[1]+1e-7)window=true;
  if(!window||!passage(t.object,contact.position,frame.time))return false;
  if(o.kind=="hold"&&!frame.hold_started.at(t.object))return false;
  return o.kind!="arc"||frame.released_colors.count(int(o.arc.color))||contact.color==int(o.arc.color);
}
NativeObservation DrcOracle::observe(const std::vector<const json*> &contacts) const {
  NativeObservation result;
  class Observer final: public TimelineObserver {
    const DrcOracle &oracle;
    NativeObservation &output;
  public:
    Observer(const DrcOracle &o,NativeObservation &r):oracle(o),output(r) {}
    void on_frame(const TimelineFrameView &frame) override {
      ++output.frames;
      for(std::size_t i=0;i<frame.source.ticks.size();++i)
        for(const auto &c:frame.contacts)if(oracle.native_eligibility(i,c,frame)){
          const auto &o=frame.source.objects[frame.source.ticks[i].object];
          output.support.push_back({i,frame.time,c.record.at("id"),c.record.at("finger"),
            o.kind=="arc"&&frame.released_colors.count(int(o.arc.color))!=0});
        }
    }
  } observer(*this,result);
  result.report=replay_timeline_observed(design_.source(),contacts,observer);
  return result;
}
}

#include "arcaea/execution/eda/finger_grants.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include <algorithm>
#include <limits>
#include <optional>
namespace arcaea::schedule::eda {
static std::map<std::string,std::set<std::string>> shared_four_hold_middles(
    const judgment::Source &s,const json &plan,const Necessity &necessity,const json &native_report){
  using namespace grant_detail;
  std::map<std::string,std::set<std::string>> result;
  if(std::none_of(plan.at("contacts").begin(),plan.at("contacts").end(),[](const json &c){return c.at("finger")=="L.middle"||c.at("finger")=="R.middle";}))return result;
  std::map<std::string,const json*> contacts;for(const auto &c:plan.at("contacts"))contacts[c.at("id")]=&c;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  const auto &hits=native_report.at("judgmentHits");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
  auto point=[](const json &c,double t){const auto &path=c.at("path");auto it=std::upper_bound(path.begin(),path.end(),t,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
    if(it==path.begin())return it->at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
    auto a=std::prev(it);double w=(t-a->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-a->at("timeMs").get<double>());auto p=a->at("point").get<judgment::Point>(),q=it->at("point").get<judgment::Point>();return judgment::Point{p[0]+w*(q[0]-p[0]),p[1]+w*(q[1]-p[1])};};
  for(const auto &proof:necessity.certificates){
    if(proof.value("basis","")!="ergonomic"||proof.at("kind")!="ergonomic-sustained-overlap"||proof.at("minimumDistinctFingers")!=4)continue;
    // A stronger existing witness may also list the two shareable Arcs.
    // Recover only its four separated Hold controls, never count those Arcs
    // as additional independent fingers or expand the witness's clocks.
    std::vector<std::string> holds;for(const auto &id:proof.at("continuousSources"))
      if(auto it=objects.find(id.get<std::string>());it!=objects.end()&&it->second->kind=="hold")holds.push_back(id);
    if(holds.size()!=4)continue;
    double lo=proof.at("startMs"),hi=proof.at("endMs");std::map<std::string,std::string> owners;bool valid=true;
    for(std::size_t i=0;i<holds.size();++i)for(std::size_t j=0;j<i;++j)
      if(!ergonomic_separate(s,*objects.at(holds[i]),*objects.at(holds[j]),lo,hi))valid=false;
    if(!valid)continue;
    for(const auto &id:holds){
      std::string owner;for(const auto &h:hits)if(h.at("source")==id&&h.at("timeMs").get<double>()>=lo+phase&&h.at("timeMs").get<double>()<=hi-phase){
        auto cid=h.at("contact").get<std::string>();if(!owner.empty()&&owner!=cid){valid=false;break;}owner=cid;}
      if(!valid||owner.empty()||!contacts.count(owner)){valid=false;break;}owners[id]=owner;
    }
    if(!valid)continue;std::set<std::string> ids,names,middles;
    for(const auto &[source,cid]:owners){(void)source;const auto &c=*contacts.at(cid);ids.insert(cid);names.insert(c.at("finger"));lo=std::max(lo,c.at("startMs").get<double>());hi=std::min(hi,c.at("endMs").get<double>());}
    if(ids.size()!=4||names!=std::set<std::string>{"L.index","R.index","L.middle","R.middle"}||hi-lo<minimum)continue;
    const auto &presence=s.presence_windows(lo,hi);
    for(const auto &[source,cid]:owners){const auto &o=*objects.at(source);const auto &c=*contacts.at(cid);auto finger=c.at("finger").get<std::string>();
      bool present=false;for(auto w:presence[std::size_t(&o-s.objects.data())])if(w[0]<=lo+eps&&w[1]>=hi-eps)present=true;
      if(!present||!s.accepts(o,point(c,lo),lo)||!s.accepts(o,point(c,hi),hi)){valid=false;break;}
      for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi&&!s.accepts(o,k.at("point").get<judgment::Point>(),k.at("timeMs"))){valid=false;break;}
      for(auto ti:o.ticks)if(s.ticks[ti].time>=lo&&s.ticks[ti].time<=hi){bool earned=false;for(const auto &h:hits)if(h.at("judgment")==s.ticks[ti].id&&h.at("contact")==cid)earned=true;if(!earned)valid=false;}
      if(finger=="L.index"||finger=="R.index"){
        double first=std::numeric_limits<double>::infinity(),last=-first;
        for(const auto &h:hits)if(h.at("contact")==cid&&h.at("timeMs").get<double>()>=lo&&h.at("timeMs").get<double>()<=hi&&objects.at(h.at("source"))->kind=="arc"){
          first=std::min(first,h.at("timeMs").get<double>());last=std::max(last,h.at("timeMs").get<double>());}
        if(last-first<minimum)valid=false;
      }else{
        double down=c.at("startMs"),end=c.at("endMs");
        if(!c.at("pressSource").is_null()||down<proof.at("startMs").get<double>()||end>proof.at("endMs").get<double>()||!s.accepts(o,point(c,down),down))valid=false;
        for(const auto &h:hits)if(h.at("contact")==cid&&h.at("source")!=source)valid=false;
        for(const auto &other:plan.at("contacts")){if(other.at("id")==cid)continue;auto f=other.at("finger").get<std::string>();
          double t=other.at("startMs");if(t>=o.time&&t<=down+eps&&s.accepts(o,point(other,t),t))valid=false;
          if(f[0]==finger[0]&&f.substr(2)=="thumb"&&other.at("startMs").get<double>()<end&&other.at("endMs").get<double>()>down)valid=false;
        }
        middles.insert(cid);
      }
      if(!valid)break;
    }
    if(valid&&middles.size()==2)for(const auto &cid:middles)result[cid].insert(proof.at("id"));
  }
  return result;
}
static json assess_finger_scope_native(const judgment::Source &s,const json &plan,const Necessity &source_necessity,const json &native_report,const json &hand_violations){
  using namespace grant_detail;
  const auto invoked=invocation_certificates(s,plan,native_report);
  std::optional<Necessity> extended;
  if(!invoked.empty()){
    extended=source_necessity;
    for(const auto &proof:invoked)extended->certificates.push_back(proof);
  }
  const auto &necessity=extended?*extended:source_necessity;
  const auto shared_middles=shared_four_hold_middles(s,plan,necessity,native_report);
  json episodes=json::array(),family_issues=json::array();bool all=true;std::map<std::string,std::vector<std::string>> actual;
  std::map<std::string,std::string> judgment_contact;
  const bool has_extras=std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[](const json &c){return c.at("finger")!="L.index"&&c.at("finger")!="R.index";});
  struct HitSpan {double first=std::numeric_limits<double>::infinity(),last=-std::numeric_limits<double>::infinity();};
  std::map<std::string,std::map<std::string,HitSpan>> hit_spans;
  for(const auto &h:native_report.at("judgmentHits")){
    actual[h.at("contact")].push_back(h.at("source"));judgment_contact[h.at("judgment")]=h.at("contact");
    if(has_extras){auto &span=hit_spans[h.at("contact")][h.at("source")];double t=h.at("timeMs");span.first=std::min(span.first,t);span.last=std::max(span.last,t);}
  }
  // Replays call admission repeatedly. Index event clocks once: scanning all
  // contacts/hits for every auxiliary entry can consume the repair slice.
  std::map<int,std::vector<double>> interruptions;
  std::map<int,std::vector<std::pair<double,std::string>>> acquisitions;
  std::map<std::string,std::map<std::string,double>> carrier_acquisitions;
  if(has_extras)for(const auto &e:native_report.at("timelineAudit").at("dye")){
    const auto kind=e.at("kind").get<std::string>();int color=e.at("color");double t=e.at("timeMs");
    if(kind=="proximity-release"||kind=="cooldown-start"||kind=="protected-up")interruptions[color].push_back(t);
    else if(kind=="acquire"){
      acquisitions[color].push_back({t,e.at("contact")});
      // A connected predecessor may have no scoring ticks. Its real color
      // acquisition still starts this carrier; declared Source IDs do not.
      if(e.contains("source")&&e.at("source").is_string()){
        auto &roots=carrier_acquisitions[e.at("contact")];auto [it,inserted]=roots.emplace(e.at("source"),t);
        if(!inserted)it->second=std::min(it->second,t);
      }
    }
  }
  for(auto &[color,clocks]:interruptions){(void)color;std::sort(clocks.begin(),clocks.end());}
  for(auto &[color,events]:acquisitions){(void)color;std::sort(events.begin(),events.end());}
  auto interruption_after=[&](int color,const std::string &contact,double begin){
    double end=std::numeric_limits<double>::infinity();
    if(auto found=interruptions.find(color);found!=interruptions.end()){
      auto next=std::upper_bound(found->second.begin(),found->second.end(),begin);if(next!=found->second.end())end=*next;}
    if(auto found=acquisitions.find(color);found!=acquisitions.end()){
      auto next=std::upper_bound(found->second.begin(),found->second.end(),begin,[](double t,const auto &event){return t<event.first;});
      for(;next!=found->second.end();++next)if(next->second!=contact){end=std::min(end,next->first);break;}}
    return end;
  };
  std::map<double,std::map<std::string,int>> extra_events;
  if(has_extras)for(const auto &c:plan.at("contacts")){
    ++extra_events[c.at("startMs")][c.at("finger")];--extra_events[c.at("endMs")][c.at("finger")];
  }
  std::vector<std::pair<double,std::size_t>> extra_activity,auxiliary_activity;std::map<std::string,int> active_extra_counts;
  for(const auto &[t,deltas]:extra_events){for(const auto &[finger,delta]:deltas){auto &count=active_extra_counts[finger];count+=delta;if(count<=0)active_extra_counts.erase(finger);}
    std::size_t auxiliary=0;for(const auto &[finger,count]:active_extra_counts){(void)count;if(finger!="L.index"&&finger!="R.index")++auxiliary;}
    extra_activity.push_back({t,contacts_beyond_base(active_extra_counts.size())});auxiliary_activity.push_back({t,auxiliary});}
  auto active_at=[&](double t){auto it=std::upper_bound(extra_activity.begin(),extra_activity.end(),t,[](double clock,const auto &state){return clock<state.first;});
    return it==extra_activity.begin()?std::size_t(0):std::prev(it)->second;};
  auto auxiliary_at=[&](double t){auto it=std::upper_bound(auxiliary_activity.begin(),auxiliary_activity.end(),t,[](double clock,const auto &state){return clock<state.first;});
    return it==auxiliary_activity.begin()?std::size_t(0):std::prev(it)->second;};
  // A down may consume a necessary physical Source while missing its target
  // score window. It remains an execution error, not an absent physical input.
  for(const auto &p:native_report.at("timelineAudit").at("physicalInputConsumptions"))
    if(!p.at("targetJudgmentHit").get<bool>())actual[p.at("contact")].push_back(p.at("source"));
  // A short real down can activate a Hold before its first scoring window,
  // then hand every tick to an existing controller. Recover that physical
  // duty from Source geometry and chronology, never from declared sources.
  std::map<std::string,std::set<std::string>> hold_activations;
  if(has_extras){
    const double short_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    std::vector<const json*> short_extras;
    for(const auto &c:plan.at("contacts"))if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"&&
        c.at("endMs").get<double>()-c.at("startMs").get<double>()<=short_press+eps)short_extras.push_back(&c);
    for(auto oi:s.hold_objects){if(short_extras.empty())break;const auto &o=s.objects[oi];
      const json *first=nullptr;double earliest=std::numeric_limits<double>::infinity();bool tied=false;
      for(const auto *c:short_extras){double t=c->at("startMs");
        if(t<o.time||t>o.end||c->at("path").empty()||!s.accepts(o,c->at("path").front().at("point").get<judgment::Point>(),t))continue;
        if(t<earliest-eps){earliest=t;first=c;tied=false;}else if(std::abs(t-earliest)<=eps)tied=true;
      }
      if(!first||tied)continue;
      bool redundant=false;
      for(const auto &c:plan.at("contacts")){double t=c.at("startMs");if(&c==first||t<o.time||t>earliest+eps||c.at("path").empty())continue;
        if(s.accepts(o,c.at("path").front().at("point").get<judgment::Point>(),t)){redundant=true;break;}}
      if(redundant)continue;
      double first_hit=std::numeric_limits<double>::infinity();
      for(const auto &h:native_report.at("judgmentHits"))if(h.at("source")==o.id)first_hit=std::min(first_hit,h.at("timeMs").get<double>());
      if(earliest>first_hit||!std::isfinite(first_hit))continue;
      const auto cid=first->at("id").get<std::string>();hold_activations[cid].insert(o.id);
      if(std::find(actual[cid].begin(),actual[cid].end(),o.id)==actual[cid].end())actual[cid].push_back(o.id);
    }
  }
  std::map<std::string,bool> applicable;std::set<std::string> applied;
  std::map<std::string,std::string> source_kinds;std::map<std::string,const judgment::Object*> source_objects;
  for(const auto &o:s.objects){source_kinds[o.id]=o.kind;source_objects[o.id]=&o;}
  std::map<std::string,std::vector<judgment::Interval>> carrier_support;
  auto support=[&](const std::string &id)->const std::vector<judgment::Interval>&{
    auto found=carrier_support.find(id);if(found!=carrier_support.end())return found->second;
    const auto &o=*source_objects.at(id);double lo=o.time,hi=o.end;
    for(auto ti:o.ticks){const auto &ws=s.windows(s.ticks[ti]);if(!ws.empty()){lo=std::min(lo,ws.front()[0]);hi=std::max(hi,ws.back()[1]);}}
    auto windows=s.compute_windows(judgment::Tick{"",std::size_t(&o-s.objects.data()),lo,hi,0,{}});
    return carrier_support.emplace(id,std::move(windows)).first->second;
  };
  const int maximum=judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");
  for(const auto &proof:necessity.certificates){bool valid=proof.at("minimumDistinctFingers").get<int>()<=maximum;
    for(const auto &control:proof.at("controls")){
      if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!control.contains("firstJudgment"))continue;
      auto first=judgment_contact.find(control.at("firstJudgment")),last=judgment_contact.find(control.at("lastJudgment"));
      if(first==judgment_contact.end()||last==judgment_contact.end()||(!protection_budget(proof)&&first->second!=last->second)){
        valid=false;family_issues.push_back({{"certificate",proof.at("id")},{"sources",control.at("sources")},{"reason","No single actual episode witnesses the registered contiguous-color obligation"}});
      }
    }
    applicable[proof.at("id")]=valid;
  }
  for(const auto &c:plan.at("contacts")){
    auto name=c.at("finger").get<std::string>();if(name=="L.index"||name=="R.index")continue;
    const auto cid=c.at("id").get<std::string>();
    const auto &sources=actual[cid];std::set<std::string> unique(sources.begin(),sources.end()),covered,evidence_ids,incidental;
    double short_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    bool stationary=!c.at("path").empty();
    for(const auto &k:c.at("path"))if(k.at("point")!=c.at("path").front().at("point"))stationary=false;
    if(stationary&&!c.at("pressSource").is_null()&&c.at("endMs").get<double>()-c.at("startMs").get<double>()<=short_press+eps){
      auto down=c.at("pressSource").get<std::string>();auto found=source_kinds.find(down);
      if(unique.count(down)&&found!=source_kinds.end()&&(found->second=="tap"||found->second=="sky")){
        for(auto it=unique.begin();it!=unique.end();){
          if(source_kinds.at(*it)!="tap"&&source_kinds.at(*it)!="sky"){incidental.insert(*it);it=unique.erase(it);}
          else ++it;
        }
      }
    }
    // A physical auxiliary episode can serve adjacent certificates. Merge
    // their closed certified spans, never bridge an uncertified time gap.
    std::vector<judgment::Interval> spans,carrier_intervals;std::set<std::string> carrier_roots;
    const auto &physical_roots=carrier_acquisitions[cid];
    for(const auto &proof:necessity.certificates){
      if(!applicable.at(proof.at("id"))||proof.at("kind")=="single-hand-dual-arc")continue;
      bool relevant=false;for(const auto &id:proof.at("sources"))relevant|=unique.count(id)>0;
      if(relevant)spans.push_back({proof.at("startMs"),proof.at("endMs")});
      // Continuous roots already authorize their actual carrier, including
      // preparation and valid post-tail score support. Include that exact
      // Source presence when joining a down to the same physical episode;
      // nominal certificate clocks alone can cut an ongoing Arc/Hold in half.
      if(continuous_certificate(proof)&&(proof.value("basis","")!="ergonomic"||name=="L.thumb"||name=="R.thumb"))
        for(const auto &id:proof.value("continuousSources",json::array()))if(unique.count(id)||physical_roots.count(id)){
          const auto &windows=support(id);carrier_intervals.insert(carrier_intervals.end(),windows.begin(),windows.end());
          if(physical_roots.count(id))carrier_roots.insert(id);
        }
    }
    std::sort(spans.begin(),spans.end());std::vector<judgment::Interval> segments;
    for(auto span:spans){if(segments.empty()||span[0]>segments.back()[1]+eps)segments.push_back(span);
      else segments.back()[1]=std::max(segments.back()[1],span[1]);}
    std::map<std::string,std::set<std::string>> closure;
    double necessary_carrier_end=-std::numeric_limits<double>::infinity();
    for(const auto &proof:necessity.certificates){
      if(!applicable.at(proof.at("id"))||!continuous_certificate(proof))continue;
      if(proof.value("basis","")=="ergonomic"&&name!="L.thumb"&&name!="R.thumb")continue;
      auto &allowed=closure[proof.at("id")];
      // Retain the existing ergonomic whole-chain carrier admission. Necessary
      // closure below remains bounded by its certified contiguous lock/segment.
      double certified_end=proof.value("basis","")=="ergonomic"?
        std::numeric_limits<double>::infinity():proof.at("endMs").get<double>();
      if(proof.value("basis","")=="necessary")for(const auto &control:proof.at("controls"))
        if(control.value("extraEligible",true))certified_end=std::max(certified_end,control.at("requiredSpanMs")[1].get<double>());
      for(auto span:segments)if(span[0]<=proof.at("startMs").get<double>()+eps&&span[1]>=certified_end-eps)certified_end=span[1];
      for(const auto &root:proof.value("continuousSources",json::array()))if(unique.count(root)||physical_roots.count(root)){
        auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==root;});
        if(it==s.objects.end()||it->kind!="arc")continue;
        std::vector<std::size_t> pending{std::size_t(it-s.objects.begin())};std::set<std::size_t> visited;
        double root_hit=unique.count(root)?hit_spans.at(cid).at(root).first:physical_roots.at(root);
        if(physical_roots.count(root))carrier_roots.insert(root);
        int color=int(it->arc.color);double interrupted_at=interruption_after(color,cid,root_hit);
        const bool necessary_root=proof.value("basis","")=="necessary"&&physical_roots.count(root);
        const double physical_end=necessary_root?interruption_after(color,cid,physical_roots.at(root)):-std::numeric_limits<double>::infinity();
        if(necessary_root&&unique.count(root)&&hit_spans.at(cid).at(root).last<physical_end)
          for(auto w:support(root))necessary_carrier_end=std::max(necessary_carrier_end,w[1]);
        while(!pending.empty()){auto oi=pending.back();pending.pop_back();if(!visited.insert(oi).second)continue;
          const auto &o=s.objects[oi];if(o.kind!="arc"||o.arc.color!=it->arc.color||o.time>certified_end+eps)continue;
          if(o.id!=root&&unique.count(o.id)){
            const auto &span=hit_spans.at(cid).at(o.id);double first=span.first,last=span.last;
            bool uninterrupted=root_hit<=first&&last<=certified_end+eps&&last<interrupted_at;
            if(uninterrupted){allowed.insert(o.id);
              // Dye continuity also covers genuine short geometry gaps in a
              // connected snake, without inventing a new scoring obligation.
              carrier_intervals.push_back({root_hit,last});
              if(necessary_root&&last<physical_end)for(auto w:support(o.id))necessary_carrier_end=std::max(necessary_carrier_end,w[1]);
            }
          }
          for(auto next:o.successors)pending.push_back(next);
        }
      }
    }
    // Joining a down may use the support of its already certified carrier.
    // Keep that separate from necessary successor closure, whose end is still
    // bounded by the actual certified lock/obligation segment above.
    for(const auto &[certificate,allowed]:closure){(void)certificate;
      for(const auto &id:allowed){const auto &windows=support(id);carrier_intervals.insert(carrier_intervals.end(),windows.begin(),windows.end());}}
    carrier_intervals.insert(carrier_intervals.end(),spans.begin(),spans.end());
    std::sort(carrier_intervals.begin(),carrier_intervals.end());std::vector<judgment::Interval> episode_segments;
    for(auto span:carrier_intervals){if(episode_segments.empty()||span[0]>episode_segments.back()[1]+eps)episode_segments.push_back(span);
      else episode_segments.back()[1]=std::max(episode_segments.back()[1],span[1]);}
    int entry_limit=maximum;std::set<std::string> quota_evidence_ids;
    for(const auto &source:unique){const json *chosen=nullptr;std::vector<const json*> serving_proofs;
      for(const auto &proof:necessity.certificates){if(proof.at("kind")=="single-hand-dual-arc"||!applicable.at(proof.at("id")))continue;
        if(proof.at("kind")=="invoked-single-hand-dual-arc"){
          bool bound=false;for(const auto &binding:proof.at("bindings")){
            const auto ids=invocation_sources(binding);
            if(std::find(ids.begin(),ids.end(),json(source))!=ids.end()&&binding.at("finger")==name)bound=true;
          }
          if(bound&&c.at("startMs").get<double>()>=proof.at("startMs").get<double>()&&
              c.at("endMs").get<double>()<=proof.at("endMs").get<double>())chosen=&proof;
          continue;
        }
        bool serves=std::find(proof.at("downSources").begin(),proof.at("downSources").end(),json(source))!=proof.at("downSources").end();
        if(proof.value("supportMethod","")=="single-judgment-hold-input-window"&&hold_activations[cid].count(source)){
          const auto &inputs=proof.at("holdActivationSources");
          serves=std::find(inputs.begin(),inputs.end(),json(source))!=inputs.end();}
        for(const auto &control:proof.at("controls"))if(control.value("extraEligible",true)&&c.at("startMs").get<double>()<proof.at("startMs").get<double>()&&c.at("endMs").get<double>()>proof.at("endMs").get<double>())
          if(std::find(control.at("sources").begin(),control.at("sources").end(),json(source))!=control.at("sources").end())serves=true;
        if(continuous_certificate(proof)&&proof.value("basis","")!="ergonomic"){
          const auto continuous=proof.value("continuousSources",json::array());
          if(std::find(continuous.begin(),continuous.end(),json(source))!=continuous.end())
            serves=c.at("startMs").get<double>()<=proof.at("endMs").get<double>()&&c.at("endMs").get<double>()>=proof.at("startMs").get<double>();
          if(closure[proof.at("id")].count(source))serves=true;
        }
        if(proof.value("basis","")=="ergonomic"){
          bool shared_middle=false;if(auto it=shared_middles.find(cid);it!=shared_middles.end())shared_middle=it->second.count(proof.at("id"));
          if(name!="L.thumb"&&name!="R.thumb"&&!shared_middle)continue;
          double lo=proof.at("startMs"),hi=proof.at("endMs");
          if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(source))!=proof.at("continuousSources").end())continue;
          if(std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(source))!=proof.at("continuousSources").end())serves=c.at("startMs").get<double>()<=hi&&c.at("endMs").get<double>()>=lo;
          else if(closure[proof.at("id")].count(source))serves=true;
          else {
            bool episode_covered=c.at("startMs").get<double>()>=lo-5-eps&&c.at("endMs").get<double>()<=hi+5+eps;
            // Extending a discrete proof to a continuous carrier requires a
            // connected union of certified obligations, not just a valid down
            // at its entry. Preserve the original short-episode admission.
            const double padding=judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4;
            for(auto span:episode_segments)if(c.at("startMs").get<double>()>=span[0]-padding-eps&&
                c.at("endMs").get<double>()<=span[1]+padding+eps)episode_covered=true;
            // A certified down can prepare the same necessary Arc carrier.
            // Keeping that touch alive preserves its actual acquisition age;
            // lifting in this free-transfer interval is not an equivalent
            // routing. Require a real uninterrupted acquisition and bound the
            // suffix by that carrier's Source support, never an arbitrary tail.
            if(c.at("startMs").get<double>()>=lo-5-eps&&c.at("startMs").get<double>()<=hi+5+eps&&
                c.at("endMs").get<double>()<=necessary_carrier_end+padding+eps)episode_covered=true;
            serves=serves&&episode_covered;
          }
        }
        if(!serves)continue;
        // Source admission still chooses its strongest individual witness.
        // Equal-capacity adjacent witnesses also retain their own local
        // quota clocks; choosing the first one must not erase the next span.
        serving_proofs.push_back(&proof);
        if(!chosen||proof.at("extraBeyondTwo").get<int>()>chosen->at("extraBeyondTwo").get<int>()||
           (proof.at("extraBeyondTwo")==chosen->at("extraBeyondTwo")&&proof.at("controls").empty()&&!chosen->at("controls").empty()))chosen=&proof;
      }
      if(chosen){covered.insert(source);evidence_ids.insert(chosen->at("id"));entry_limit=std::min(entry_limit,chosen->at("extraBeyondTwo").get<int>());
        for(const auto *p:serving_proofs)if(p->at("extraBeyondTwo")==chosen->at("extraBeyondTwo"))quota_evidence_ids.insert(p->at("id"));}
    }
    json evidence=json::array();for(const auto &id:evidence_ids){evidence.push_back(id);applied.insert(id);}
    double start=c.at("startMs");const auto entry_extras=active_at(start+eps);
    quota_evidence_ids.insert(evidence_ids.begin(),evidence_ids.end());
    std::vector<const json*> selected_proofs;for(const auto &proof:necessity.certificates)
      if(quota_evidence_ids.count(proof.at("id")))selected_proofs.push_back(&proof);
    const bool optional_dual=std::any_of(selected_proofs.begin(),selected_proofs.end(),[](const json *p){return p->at("kind")=="invoked-single-hand-dual-arc";});
    auto quota_proofs=selected_proofs;
    if(optional_dual)for(const auto &proof:necessity.certificates)
      if(proof.at("basis")!="optional"&&proof.at("kind")!="single-hand-dual-arc"&&applicable.at(proof.at("id")))quota_proofs.push_back(&proof);
    const int common_limit=entry_limit;
    auto limit_at=[&](double t){int limit=0;
      const double padding=judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4;
      for(const auto *proof:selected_proofs){
        if(t>=proof->at("startMs").get<double>()-padding-eps&&t<=proof->at("endMs").get<double>()+padding+eps)
          limit=std::max(limit,proof->at("extraBeyondTwo").get<int>());
      }
      // The named Arc thumb may coexist with separately certified downs.
      // It does not impose a three-contact ceiling on a four-down packet,
      // nor grant that packet admission: each other auxiliary is checked
      // against its own actual Source evidence by this same policy loop.
      if(optional_dual)for(const auto *proof:quota_proofs){
        if(proof->at("basis")=="optional"||t<proof->at("startMs").get<double>()-padding-eps||t>proof->at("endMs").get<double>()+padding+eps)continue;
        bool peer_witness=false;
        for(const auto &peer:plan.at("contacts")){
          const auto peer_name=peer.at("finger").get<std::string>();
          if(peer.at("id")==c.at("id")||peer_name=="L.index"||peer_name=="R.index"||peer.at("startMs").get<double>()>t||peer.at("endMs").get<double>()<=t)continue;
          for(const auto &id:actual[peer.at("id").get<std::string>()])
            if(std::find(proof->at("sources").begin(),proof->at("sources").end(),json(id))!=proof->at("sources").end())peer_witness=true;
        }
        if(peer_witness)limit=std::max(limit,proof->at("extraBeyondTwo").get<int>());
      }
      return limit?limit:common_limit;
    };
    entry_limit=limit_at(start);bool within_quota=entry_extras<=std::size_t(entry_limit);
    std::size_t peak_extras=entry_extras,peak_auxiliary=auxiliary_at(start+eps);
    for(const auto &[t,count]:extra_activity){(void)count;
      if(t<start)continue;if(t>=c.at("endMs").get<double>())break;
      const auto active=active_at(t+eps);peak_extras=std::max(peak_extras,active);peak_auxiliary=std::max(peak_auxiliary,auxiliary_at(t+eps));within_quota&=active<=std::size_t(limit_at(t));
    }
    // Quotas can decrease while all contacts remain down. Inspect those
    // certificate edges too, not only the clocks of new contact entries.
    for(const auto *proof:quota_proofs){
      double t=proof->at("endMs").get<double>()+judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4+2*eps;
      if(t<=start||t>=c.at("endMs").get<double>())continue;
      within_quota&=active_at(t)<=std::size_t(limit_at(t));
    }
    bool certified=!unique.empty()&&covered.size()==unique.size()&&within_quota;all=all&&certified;
    episodes.push_back({{"contact",c.at("id")},{"finger",name},{"sources",sources},{"certificates",evidence},
      {"holdActivationSources",hold_activations[cid]},
      {"quotaCertificates",quota_evidence_ids},
      {"admissionSources",unique},{"incidentalContinuousSources",incidental},{"carrierAcquisitionSources",carrier_roots},
      {"necessaryCarrierSourceEndMs",std::isfinite(necessary_carrier_end)?json(necessary_carrier_end):json(nullptr)},
      {"extraLimitAtEntry",entry_limit},{"activeExtraFingersAtEntry",auxiliary_at(start+eps)},{"peakActiveExtraFingers",peak_auxiliary},
      {"activeContactsBeyondTwoAtEntry",entry_extras},{"peakContactsBeyondTwo",peak_extras},
      {"status",certified?(std::any_of(invoked.begin(),invoked.end(),[&](const json &p){return evidence_ids.count(p.at("id"));})?"optional-technique-certified":"necessary-chord-certified"):"two-index-search-unresolved"}});
  }
  const bool geometry_compliant=episodes.empty()||(same_hand_geometry(plan)&&same_hand_techniques_compliant(s,plan));
  const bool ergonomic_extras=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[&](const json &proof){return proof.value("basis","")=="ergonomic"&&applied.count(proof.at("id"));});
  if(ergonomic_extras)all=all&&geometry_compliant;
  bool legal=native_report.at("status")=="valid"&&hand_violations.empty()&&geometry_compliant;
  // Every episode above checks the complete physical contact timeline against
  // its certificate budget. Counting named auxiliary episodes again would
  // reject two thumbs plus one index even though its physical peak is three.
  std::string status=legal&&episodes.empty()?"two-index-witness":legal&&all?"necessary-chord-certified":"two-index-search-unresolved";
  if(legal&&all&&std::any_of(invoked.begin(),invoked.end(),[&](const json &p){return applied.count(p.at("id"));}))status="optional-technique-certified";
  int local_lower_bound=0;json outside_profile=json::array();
  for(const auto &proof:necessity.certificates){int lower=proof.at("minimumDistinctFingers");if(proof.value("basis","")=="necessary")local_lower_bound=std::max(local_lower_bound,lower);
    if(lower>maximum)outside_profile.push_back(proof.at("id"));}
  // Certificate diagnostics use the same physical witnesses as admission.
  // Index them once instead of scanning every contact twice per certificate.
  std::map<std::string,std::set<std::size_t>> source_contacts;
  std::map<std::string,std::vector<std::pair<double,double>>> finger_spans;
  const auto &contact_rows=plan.at("contacts");
  for(std::size_t i=0;i<contact_rows.size();++i){const auto &c=contact_rows[i];const std::string id=c.at("id");
    for(const auto &source:actual[id])source_contacts[source].insert(i);
    if(auto roots=carrier_acquisitions.find(id);roots!=carrier_acquisitions.end())for(const auto &[source,time]:roots->second){(void)time;source_contacts[source].insert(i);}
    double a=c.at("startMs"),b=c.at("endMs");if(b>a)finger_spans[c.at("finger")].push_back({a,b});
  }
  for(auto &[finger,spans]:finger_spans){(void)finger;std::sort(spans.begin(),spans.end());std::vector<std::pair<double,double>> merged;
    for(auto span:spans){if(!merged.empty()&&span.first<=merged.back().second)merged.back().second=std::max(merged.back().second,span.second);else merged.push_back(span);}spans=std::move(merged);
  }
  auto active_fingers_at=[&](double t){int count=0;for(const auto &[finger,spans]:finger_spans){(void)finger;
    auto it=std::upper_bound(spans.begin(),spans.end(),t,[](double clock,const auto &span){return clock<span.first;});
    if(it!=spans.begin()&&std::prev(it)->second>t)++count;}return count;
  };
  json segments=json::array();
  for(const auto &proof:necessity.certificates){
    double lo=proof.at("startMs"),hi=proof.at("endMs");std::set<std::string> fingers;int peak=0;
    std::set<std::size_t> candidates;for(const auto &source:proof.at("sources")){auto found=source_contacts.find(source);if(found!=source_contacts.end())candidates.insert(found->second.begin(),found->second.end());}
    for(auto index:candidates){const auto &c=contact_rows[index];double t=std::max(lo,c.at("startMs").get<double>());if(t>hi||c.at("endMs").get<double>()<=lo)continue;
      bool relevant=false;for(const auto &id:actual[c.at("id")])if(std::find(proof.at("sources").begin(),proof.at("sources").end(),json(id))!=proof.at("sources").end())relevant=true;
      if(!relevant){auto roots=carrier_acquisitions.find(c.at("id"));if(roots!=carrier_acquisitions.end())
        for(const auto &[id,time]:roots->second){(void)time;if(std::find(proof.at("sources").begin(),proof.at("sources").end(),json(id))!=proof.at("sources").end())relevant=true;}}
      if(!relevant)continue;fingers.insert(c.at("finger"));
      peak=std::max(peak,active_fingers_at(t));
    }
    json segment={{"certificateId",proof.at("id")},{"basis",proof.at("basis")},{"kind",proof.at("kind")},{"startMs",lo},{"endMs",hi},
      {"requiredFingers",proof.at("minimumDistinctFingers")},{"usedInPlan",applied.count(proof.at("id"))>0},{"peakFingersObserved",peak},{"fingersUsed",fingers}};
    if(proof.at("basis")=="ergonomic")for(const char *key:{"twoIndexCost","ergonomicCost","costReductionRatio"})segment[key]=proof.contains(key)?proof.at(key):json(nullptr);
    if(proof.at("basis")=="ergonomic"&&plan.contains("ergonomicCandidateAudit"))for(const auto &a:plan.at("ergonomicCandidateAudit"))
      if(a.at("certificateId")==proof.at("id")&&a.contains("twoIndexCost")&&a.value("usedInPlan",false)){
        // Chord certificates retain their local optimal-comparison evidence.
        // Sustained spans use the actual two-index parent replay cost.
        if(!proof.contains("twoIndexCost")){
          segment["twoIndexCost"]=a.at("twoIndexCost");segment["ergonomicCost"]=a.at("ergonomicCost");
          segment["costReductionRatio"]=1-a.at("ergonomicCost").get<double>()/a.at("twoIndexCost").get<double>();
        }
      }
    segments.push_back(std::move(segment));
  }
  return {{"quotaUnit","simultaneous-physical-contacts-beyond-base-count"},{"sameHandGeometryCompliant",geometry_compliant},{"shikiMacroCells",necessity.shiki_macro_cells},{"multiFingerSegments",segments},{"status",status},{"accepted",status!="two-index-search-unresolved"},{"arcHandAssignment",{{"rule","E007"},{"accepted",hand_violations.empty()},{"violations",hand_violations}}},{"certificates",necessity.certificates},{"extraEpisodes",episodes},
    {"fingerScopeSupported",episodes.empty()||all},{"appliedCertificates",applied},
    {"registeredRequirementScope",{{"method","source-registered-family-scope/1"},{"maximumSupportedPhysicalContacts",maximum},
      {"maximumRegisteredLocalLowerBound",local_lower_bound?json(local_lower_bound):json(nullptr)},
      {"outsideSupportedProfile",!outside_profile.empty()},{"unsupportedCertificates",outside_profile},
      {"allNecessityFamiliesCovered",false},{"globalTwoIndexImpossibilityClaim",false}}},
    {"familyIssuePolicy","Only applicable certificates used by actual extra sources authorize an episode; unrelated family failures remain diagnostic"},
    {"controlLocks",necessity.control_locks},
    {"rejectedControlLocks",necessity.rejected_control_locks},
    {"protectionReleases",necessity.protection_releases},
    {"scope","registered-ordinary-technique-families"},{"familyIssues",family_issues},{"globalTwoIndexImpossibilityClaim",false},
    {"modeledNecessityFamilies",{"hold-only-locks","general-continuous-routing","stored-protection-swap"}},
    {"unmodeledNecessityFamilies",{"non-singleton-hold-routing","unresolved-stored-token-consumption"}},
    {"judgmentSemantics",judgment::version}};
 }
json assess_finger_scope(const judgment::Source &s,const json &input,const Necessity &necessity,const json &report,const json &hand_violations){
  auto actual=input;std::map<std::string,std::size_t> indices;
  for(std::size_t i=0;i<actual.at("contacts").size();++i){auto &c=actual["contacts"][i];indices[c.at("id")]=i;c["sources"]=json::array();c["pressSource"]=nullptr;}
  auto source=[&](const json &event,bool down){
    auto it=indices.find(event.at("contact"));if(it==indices.end())return;
    auto &c=actual["contacts"][it->second];if(down)c["pressSource"]=event.at("source");
    if(std::find(c["sources"].begin(),c["sources"].end(),event.at("source"))==c["sources"].end())c["sources"].push_back(event.at("source"));
  };
  for(const auto &hit:report.at("judgmentHits"))source(hit,false);
  for(const auto &down:report.at("timelineAudit").at("physicalInputConsumptions"))source(down,true);
  auto result=assess_finger_scope_native(s,actual,necessity,report,hand_violations);
  result["sourceEvidence"]="fresh-native-consumption-and-activation; declared labels ignored";return result;
}
}

#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/work_budget.hpp"
#include <iostream>
namespace arcaea::schedule::eda {
using judgment::Source;using judgment::Point;using judgment::Tick;using judgment::Object;
using namespace layout_detail;
namespace {
constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
bool discrete(const Object &o){return o.kind=="tap"||o.kind=="sky";}
bool inside(const std::vector<judgment::Interval> &windows,double t){for(auto w:windows)if(t>=w[0]-eps&&t<=w[1]+eps)return true;return false;}
}
json DrcOracle::assess(const json &plan) const {
  const auto &s=design_.source();
  MotionFrame motion_frame(s);
  repair_checkpoint();++work_usage.replayChecks;
  if(work_progress&&work_usage.replayChecks%128==0)std::cerr<<json{{"stage","work-progress"},{"replayChecks",work_usage.replayChecks},{"probeChecks",work_usage.probeChecks}}.dump()<<'\n';
  json issues=json::array(),hits=json::array(),warnings=json::array();
  const auto indexing=judgment::definition("execution").at("search").value("replayIndexes",json::object());
  const bool index_contacts=indexing.value("contacts",false),index_paths=indexing.value("paths",false);
  auto emit=[&](std::string rule,std::string reason,double start,double end,json sources=json::array()) {
    issues.push_back({{"rule",rule},{"reason",reason},{"startMs",std::min(start,end)},{"endMs",std::max(start,end)},{"sources",sources}});
  };
  if(plan.value("format","")!="execution-plan/2")throw std::invalid_argument("Unsupported execution plan format");
  const auto &cs=plan.at("contacts");std::vector<const json*> ordered;
  std::map<std::string,const json*> contact_by_id;
  std::set<std::string> contact_ids;
  for(const auto &c:cs) {
    if(!contact_ids.insert(c.at("id").get<std::string>()).second){emit("E002","Duplicate contact identity",0,0,{c.at("id")});continue;}
    if(finger(c.value("finger",""))<0){emit("E002","Unknown physical finger",0,0);continue;}
    double a=c.at("startMs"),b=c.at("endMs");const auto &path=c.at("path");
    bool bad=path.empty()||b<=a;
    if(!path.empty())bad=bad||std::abs(path.front().at("timeMs").get<double>()-a)>eps||std::abs(path.back().at("timeMs").get<double>()-b)>eps;
    for(std::size_t i=1;i<path.size();++i)bad=bad||path[i-1].at("timeMs").get<double>()>path[i].at("timeMs").get<double>()||
      (path[i].at("timeMs").get<double>()==path[i-1].at("timeMs").get<double>()&&distance(path[i-1].at("point").get<Point>(),path[i].at("point").get<Point>())>eps);
    // Compare a complete equal-time group with its first point, so splitting
    // one instantaneous jump into individually tiny steps cannot hide it.
    std::size_t same_time=0;for(std::size_t i=1;i<path.size();++i){if(path[i].at("timeMs")!=path[same_time].at("timeMs"))same_time=i;else if(distance(path[same_time].at("point").get<Point>(),path[i].at("point").get<Point>())>eps)bad=true;}
    if(bad){emit("E003","Invalid or displaced zero-time path",a,b,{c.at("id")});continue;}
    ordered.push_back(&c);
    if(index_contacts)contact_by_id.emplace(c.at("id").get<std::string>(),&c);
  }
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  std::optional<SupportTrace> responsibility_support;
  if(!outer_nominal_replay&&ordered.size()==cs.size())responsibility_support.emplace(s,plan);
  auto timeline=responsibility_support?responsibility_support->native_report():replay_timeline(s,ordered);
  hits=timeline.at("judgmentHits");
  for(const auto &issue:timeline.at("issues"))issues.push_back(issue);
  for(const auto &v:arc_hand_violations(s,plan,{{"judgmentHits",hits},{"timelineAudit",timeline}})){
    auto sources=json::array();if(!v.at("source").is_null())sources.push_back(v.at("source"));sources.push_back(v.at("contact"));
    emit("E007","Arc color requires hand "+v.at("requiredHand").get<std::string>()+" but actual finger is "+v.at("finger").get<std::string>(),v.at("timeMs"),v.at("timeMs"),sources);
    issues.back()["subtype"]=v.at("evidence")=="actual-dye-acquisition"?"wrong-hand-acquisition":"wrong-hand-judgment";issues.back()["color"]=v.at("color");issues.back()["actualFinger"]=v.at("finger");issues.back()["requiredHand"]=v.at("requiredHand");
  }
  timeline.erase("judgmentHits");timeline.erase("issues");
  std::map<std::size_t,std::pair<int,double>> discrete_owners;
  std::map<std::string,std::size_t> source_index;
  for(std::size_t i=0;i<s.objects.size();++i)source_index[s.objects[i].id]=i;
  for(const auto &h:hits) {
    auto oi=source_index.at(h.at("source"));if(!discrete(s.objects[oi]))continue;
    if(index_contacts){const auto c=contact_by_id.at(h.at("contact"));discrete_owners[oi]={finger(c->at("finger")),h.at("timeMs")};}
    else for(auto c:ordered)if(c->at("id")==h.at("contact"))discrete_owners[oi]={finger(c->at("finger")),h.at("timeMs")};
  }
  std::vector<std::pair<double,int>> edges;
  for(auto c:ordered){edges.push_back({c->at("startMs"),1});edges.push_back({std::max(c->at("startMs").get<double>()+.001,c->at("endMs").get<double>()),-1});}
  std::sort(edges.begin(),edges.end());int peak=0,active=0;
  for(auto e:edges){active+=e.second;peak=std::max(peak,active);}
  if(peak>contact_limit())emit("E004","Physical contact profile capacity is exceeded after reduction",0,0);
  std::array<const json*,finger_count> previous_contact{};
  for(auto c:ordered) {
    int f=finger(c->at("finger"));auto a=previous_contact[f];
    if(a) {
      double end=a->at("endMs"),start=c->at("startMs");
      if(start<end)emit("E005","Concurrent episodes reuse a physical finger",start,end,{a->at("id"),c->at("id")});
      else if(start==end&&distance(path_at(*a,end,index_paths),path_at(*c,start,index_paths))>eps)emit("E003","Displaced transfer has no time",end,start,{a->at("id"),c->at("id")});
    }
    if(!a||c->at("endMs").get<double>()>a->at("endMs").get<double>())previous_contact[f]=c;
  }
  // A Pure-window overlap is not permission to roll a simultaneous chord.
  std::array<std::optional<std::size_t>,finger_count> previous_down;
  std::vector<std::size_t> downs;for(auto &v:discrete_owners)downs.push_back(v.first);
  std::sort(downs.begin(),downs.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
  for(auto oi:downs) {
    int f=discrete_owners.at(oi).first;
    if(previous_down[f]&&std::abs(s.objects[*previous_down[f]].time-s.objects[oi].time)<=2)
      emit("T001","Unregistered rolled simultaneous inputs",s.objects[*previous_down[f]].time,s.objects[oi].time,{s.objects[*previous_down[f]].id,s.objects[oi].id});
    previous_down[f]=oi;
  }
  // Margin risk is distinct from legality. Check presence as well as position.
  int fragile=0;
  std::map<std::string,const Tick*> tick_by_id;for(const auto &t:s.ticks)tick_by_id[t.id]=&t;
  // Parse once; preserve path_at's lower-bound behavior at duplicate knots.
  struct ParsedPath {
    std::vector<double> times;std::vector<Point> points;
    Point at(double t) const {
      if(times.size()==1)return points.front();
      auto it=std::lower_bound(std::next(times.begin()),times.end(),t);
      if(it==times.end())return points.back();
      auto i=std::size_t(it-times.begin()),j=i-1;
      double r=times[i]==times[j]?0:std::clamp((t-times[j])/(times[i]-times[j]),0.,1.);
      return {points[j][0]+r*(points[i][0]-points[j][0]),points[j][1]+r*(points[i][1]-points[j][1])};
    }
  };
  std::map<const json*,ParsedPath> parsed_paths;
  for(auto c:ordered){auto &p=parsed_paths[c];for(const auto &k:c->at("path")){p.times.push_back(k.at("timeMs"));p.points.push_back(k.at("point").get<Point>());}}
  if(!outer_nominal_replay)for(auto &h:hits) {
    auto ti=tick_by_id.at(h.at("judgment").get<std::string>());
    const auto &o=s.objects[ti->object];const json *c=nullptr;
    if(index_contacts)c=contact_by_id.at(h.at("contact"));else for(auto p:ordered)if(p->at("id")==h.at("contact"))c=p;
    double t=h.at("timeMs");bool robust=true;
    // A later state-eligible supporter may discharge a margin defect only
    // after it passes the exact same six native probes. Retain a successful
    // original witness instead of replacing it with a weaker alternative.
    auto margin_robust=[&](const json *c,double t){bool robust=true;
    for(auto delta:std::array<std::array<double,3>,6>{{{rx*margin_fraction(),0,0},{-rx*margin_fraction(),0,0},{0,ry*margin_fraction(),0},{0,-ry*margin_fraction(),0},{0,0,margin_ms()},{0,0,-margin_ms()}}}) {
      if(discrete(o)) {
        double shifted=t+delta[2];auto p=parsed_paths.at(c).at(t);p[0]+=delta[0];p[1]+=delta[1];
        robust=robust&&inside(s.windows(*ti),shifted)&&s.accepts(o,p,shifted);
      } else {
        bool witnessed=false;
        for(auto w:s.windows(*ti)) {
          double a=std::max(w[0],c->at("startMs").get<double>()+delta[2]),b=std::min(w[1],c->at("endMs").get<double>()+delta[2]-1e-6);
          auto accepts=[&](double time){auto p=parsed_paths.at(c).at(time-delta[2]);p[0]+=delta[0];p[1]+=delta[1];return s.accepts(o,p,time);};
          if(a<=b+eps) {
            witnessed=accepts(a)||accepts(b);
            for(double time=a+1;!witnessed&&time<b;time+=1)witnessed=accepts(time);
          }
          if(witnessed)break;
        }
        robust=robust&&witnessed;
      }
    }
      return robust;
    };
    robust=margin_robust(c,t);
    if(!robust&&!discrete(o)&&responsibility_support){
      auto support=responsibility_support->best(std::size_t(ti-s.ticks.data()),judgment::definition("execution").at("motionReview").at("touchAreaStability").at("radiusFraction"));
      if(support.eligible&&support.stability>=1.)for(auto actual:ordered)if(actual->at("id")==support.contact&&margin_robust(actual,support.time)){c=actual;t=support.time;robust=true;break;}
    }
    if(!robust){
      ++fragile;warnings.push_back({{"rule","T002"},{"source",o.id},{"judgment",ti->id},{"timeMs",t},{"reason","Low absolute judgment margin"}});
    }
  }
  std::size_t count=hits.size();bool unsupported=!s.issues.empty();
  json report={{"format","rule-report/2"},{"status",unsupported?"unsupported":issues.empty()?"valid":"unresolved"},
    {"issues",issues},{"warnings",warnings},{"sourceIssues",s.issues},{"judgmentHits",hits},
    {"coverage",s.ticks.empty()?1.:double(count)/s.ticks.size()},{"physicalContactPeak",peak},
    {"counts",{{"error",issues.size()},{"risk",fragile}}},{"judgmentSemantics",judgment::version},{"executionSemantics",version},{"timelineAudit",timeline}};
  report["arcHandActualEvents"]=actual_arc_hand_events(s,plan,report);
  if(plan.contains("techniqueInvocations")||plan.contains("supplement"))report["arcHandExemptions"]=arc_hand_exemption_audit(s,plan,report);
  return report;
}

}

#include "arcaea/execution/eda/layout_codec.hpp"
namespace arcaea::schedule {
namespace eda::hand_detail {
json arc_hand_observations(const judgment::Source &s,const json &plan,const json &report,bool deduplicate,bool apply_exemptions){
  const auto invocations=witnessed_technique_invocations(s,plan,report);
  std::map<std::string,std::string> fingers;for(const auto &c:plan.at("contacts"))fingers[c.at("id")]=c.at("finger");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  json out=json::array();std::set<std::pair<std::string,int>> seen;
  auto observe=[&](const std::string &id,int color,double time,const json &source,const char *kind,const json &tick){
    auto hand=required_arc_hand(color);auto f=fingers.find(id);if(hand.empty()||f==fingers.end()||f->second.substr(0,1)==hand||(apply_exemptions&&invoked_arc_hand(invocations,source,f->second,time))||(deduplicate&&!seen.emplace(id,color).second))return;
    out.push_back({{"contact",id},{"finger",f->second},{"color",color},{"requiredHand",hand},{"timeMs",time},{"source",source},{"evidence",kind}});
    if(!deduplicate&&!tick.is_null())out.back()["judgment"]=tick;
  };
  // Acquisition counts even if no tick was earned; labels on a contact do not
  // authorize a hand. Incidental control and auxiliary dye are included.
  if(report.contains("timelineAudit"))for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"){
    // Native replay records the unit that actually acquired this contact.
    // Other simultaneously present units of the same color are not evidence.
    json source=e.value("source",json(nullptr));
    if(source.is_null())for(const auto &c:plan.at("contacts"))if(c.at("id")==e.at("contact")){
      double t=e.at("timeMs");auto p=stage2_util::path_at(c,t);
      for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color==e.at("color").get<int>()&&s.present(o,t)&&s.accepts(o,p,t)){source=o.id;break;}}
    }
    observe(e.at("contact"),e.at("color"),e.at("timeMs"),source,"actual-dye-acquisition",nullptr);
  }
  if(report.contains("judgmentHits"))for(const auto &h:report.at("judgmentHits")){
    auto o=objects.find(h.at("source"));if(o!=objects.end()&&o->second->kind=="arc"){
      auto f=fingers.find(h.at("contact"));
      if(f!=fingers.end()&&arc_hand_allowed_at(*o->second,f->second,h.value("nativeColorReleased",false)))continue;
      observe(h.at("contact"),int(o->second->arc.color),h.at("timeMs"),h.at("source"),"actual-arc-judgment",h.at("judgment"));
    }
  }
  return out;
}
HandLedger hand_ledger(const json &observations){
  HandLedger out;for(const auto &v:observations)++out[json({v.at("contact"),v.at("color"),v.at("source"),v.at("evidence"),v.value("judgment",json(nullptr))}).dump()];return out;
}
bool ledger_contains(const HandLedger &before,const HandLedger &after){
  for(const auto &[key,count]:after){auto i=before.find(key);if(i==before.end()||i->second<count)return false;}return true;
}
}
using namespace eda::hand_detail;
json arc_hand_violations(const judgment::Source &s,const json &plan,const json &report){
  // Public E007 accounting stays one issue per actual contact/color pair.
  // Repair progress additionally needs every acquisition and judgment, so
  // correcting one episode does not require clearing all other episodes first.
  return arc_hand_observations(s,plan,report,true);
}
json arc_hand_exemption_audit(const judgment::Source &s,const json &plan,const json &report){
  const auto declared=validated_technique_invocations(s,plan);
  const auto rows=witnessed_technique_invocations(s,plan,report);json events=json::array();
  if(!rows.empty())for(auto e:arc_hand_observations(s,plan,report,false,false))
    for(const auto &r:rows)if(invoked_arc_hand(json::array({r}),e.at("source"),e.at("finger"),e.at("timeMs"))){
      e["invocation"]=r.at("id");events.push_back(std::move(e));break;
    }
  return {{"rule","E007"},{"invocations",declared},{"witnessedInvocations",rows},{"exemptedEvents",events},{"otherRulesExempted",false},{"necessityClaim",false}};
}
std::size_t actual_arc_hand_event_count(const judgment::Source &s,const json &plan,const json &report){return arc_hand_observations(s,plan,report).size();}
json actual_arc_hand_events(const judgment::Source &s,const json &plan,const json &report){
  auto observations=arc_hand_observations(s,plan,report);json ledger=json::object();
  for(const auto &[key,count]:hand_ledger(observations))ledger[key]=count;
  return {{"count",observations.size()},{"ledger",ledger},{"identity","Source-keyed actual acquisitions and stable consumed judgment IDs, with multiplicity; clocks excluded"}};
}
bool preserves_actual_arc_hand_events(const judgment::Source &s,const json &before,const json &old,const json &after,const json &next){
  return ledger_contains(hand_ledger(arc_hand_observations(s,before,old)),hand_ledger(arc_hand_observations(s,after,next)));
}

}

namespace arcaea::schedule::eda {
PassageDecision DrcOracle::passage_decision(std::size_t object,judgment::Point point,double time,const std::string &finger) const {
  const auto &o=design_.objects().at(object);
  const bool inside=passage(object,point,time);
  // Source geometry is an acceptance region, not a physical wall. A path
  // can pass through another color without assuming its ongoing duty. Its
  // actual acquisitions are always independently checked on the full clock.
  return {inside,false,inside&&o.kind=="arc",arc_hand_color_preferred(o,finger)};
}
json DrcOracle::passage_report(const json &contact) const {
  MotionFrame frame(design_.source());
  auto route=review_route_motion(json{{"contacts",json::array({contact})}});
  return {{"pathDefects",route.at("invalidRouteConditions")},{"route",route},
    {"sourceOverlapsAreNotViolations",true},{"requiresNativeAcquisitionReplay",true}};
}
json DrcOracle::responsibility(const json &plan) const {
  SupportTrace trace(design_.source(),plan);const auto &native=trace.native_report();
  json report={{"judgmentHits",native.at("judgmentHits")},{"timelineAudit",native}};
  return {{"violations",arc_hand_violations(design_.source(),plan,report)},
    {"actualEvents",actual_arc_hand_events(design_.source(),plan,report)},
    {"freshNativeEvidence",true}};
}
SupportTrace DrcOracle::support(const json &plan) const{return SupportTrace(design_.source(),plan);}
}
