#include "arcaea/execution/eda/hand_geometry.hpp"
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
struct ScopeHit {std::string judgment,source,contact;double time;bool released=false;};
struct ScopeDown {std::string source,contact;bool hit;};
struct ScopeHoldActivation {std::string source,contact;double time;};
struct ScopeDye {std::string kind,source,contact;int color;double time;};
struct ScopeEvidence {
  std::vector<ScopeHit> hits;
  std::vector<ScopeDown> downs;
  std::vector<ScopeHoldActivation> hold_activations;
  std::vector<ScopeDye> dye;
};
static std::map<std::string,std::set<std::string>> shared_four_hold_middles(
    const judgment::Source &s,const std::vector<TimelineContact> &layout,const Necessity &necessity,const ScopeEvidence &evidence){
  using namespace grant_detail;
  std::map<std::string,std::set<std::string>> result;
  if(std::none_of(layout.begin(),layout.end(),[](const TimelineContact &c){return c.finger=="L.middle"||c.finger=="R.middle";}))return result;
  std::map<std::string,const TimelineContact*> contacts;for(const auto &c:layout)contacts[c.id]=&c;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  const auto &hits=evidence.hits;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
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
      std::string owner;for(const auto &h:hits)if(h.source==id&&h.time>=lo+phase&&h.time<=hi-phase){
        auto cid=h.contact;if(!owner.empty()&&owner!=cid){valid=false;break;}owner=cid;}
      if(!valid||owner.empty()||!contacts.count(owner)){valid=false;break;}owners[id]=owner;
    }
    if(!valid)continue;std::set<std::string> ids,names,middles;
    for(const auto &[source,cid]:owners){(void)source;const auto &c=*contacts.at(cid);ids.insert(cid);names.insert(c.finger);lo=std::max(lo,c.start);hi=std::min(hi,c.end);}
    if(ids.size()!=4||names!=std::set<std::string>{"L.index","R.index","L.middle","R.middle"}||hi-lo<minimum)continue;
    const auto &presence=s.presence_windows(lo,hi);
    for(const auto &[source,cid]:owners){const auto &o=*objects.at(source);const auto &c=*contacts.at(cid);auto finger=c.finger;
      bool present=false;for(auto w:presence[std::size_t(&o-s.objects.data())])if(w[0]<=lo+eps&&w[1]>=hi-eps)present=true;
      if(!present||!s.accepts(o,timeline_contact_point(c,lo),lo)||!s.accepts(o,timeline_contact_point(c,hi),hi)){valid=false;break;}
      for(const auto &k:c.path)if(k.time>lo&&k.time<hi&&!s.accepts(o,k.point,k.time)){valid=false;break;}
      for(auto ti:o.ticks)if(s.ticks[ti].time>=lo&&s.ticks[ti].time<=hi){bool earned=false;for(const auto &h:hits)if(h.judgment==s.ticks[ti].id&&h.contact==cid)earned=true;if(!earned)valid=false;}
      if(finger=="L.index"||finger=="R.index"){
        double first=std::numeric_limits<double>::infinity(),last=-first;
        for(const auto &h:hits)if(h.contact==cid&&h.time>=lo&&h.time<=hi&&objects.at(h.source)->kind=="arc"){
          first=std::min(first,h.time);last=std::max(last,h.time);}
        if(last-first<minimum)valid=false;
      }else{
        double down=c.start,end=c.end;
        if(c.press||down<proof.at("startMs").get<double>()||end>proof.at("endMs").get<double>()||!s.accepts(o,timeline_contact_point(c,down),down))valid=false;
        for(const auto &h:hits)if(h.contact==cid&&h.source!=source)valid=false;
        for(const auto &other:layout){if(other.id==cid)continue;auto f=other.finger;
          double t=other.start;if(t>=o.time&&t<=down+eps&&s.accepts(o,timeline_contact_point(other,t),t))valid=false;
          if(f[0]==finger[0]&&f.substr(2)=="thumb"&&other.start<end&&other.end>down)valid=false;
        }
        middles.insert(cid);
      }
      if(!valid)break;
    }
    if(valid&&middles.size()==2)for(const auto &cid:middles)result[cid].insert(proof.at("id"));
  }
  return result;
}
static PrefixFingerScope assess_scope(const judgment::Source &s,const std::vector<TimelineContact> &layout,
    const Necessity &source_necessity,const ScopeEvidence &evidence,const json &invoked,
    bool native_valid,const json &hand_violations,const json *input,json *output){
  using namespace grant_detail;
  std::optional<Necessity> extended;
  if(!invoked.empty()){
    extended=source_necessity;
    for(const auto &proof:invoked)extended->certificates.push_back(proof);
  }
  const auto &necessity=extended?*extended:source_necessity;
  const auto shared_middles=shared_four_hold_middles(s,layout,necessity,evidence);
  json episodes=json::array(),family_issues=json::array();bool all=true;std::map<std::string,std::vector<std::string>> actual;
  std::map<std::string,std::string> judgment_contact;
  const bool has_extras=std::any_of(layout.begin(),layout.end(),[](const TimelineContact &c){return c.finger!="L.index"&&c.finger!="R.index";});
  struct HitSpan {double first=std::numeric_limits<double>::infinity(),last=-std::numeric_limits<double>::infinity();};
  std::map<std::string,std::map<std::string,HitSpan>> hit_spans;
  for(const auto &h:evidence.hits){
    actual[h.contact].push_back(h.source);judgment_contact[h.judgment]=h.contact;
    if(has_extras){auto &span=hit_spans[h.contact][h.source];double t=h.time;span.first=std::min(span.first,t);span.last=std::max(span.last,t);}
  }
  // Replays call admission repeatedly. Index event clocks once: scanning all
  // contacts/hits for every auxiliary entry can consume the repair slice.
  std::map<int,std::vector<double>> interruptions;
  std::map<int,std::vector<std::pair<double,std::string>>> acquisitions;
  std::map<std::string,std::map<std::string,double>> carrier_acquisitions;
  if(has_extras)for(const auto &e:evidence.dye){
    const auto kind=e.kind;int color=e.color;double t=e.time;
    if(kind=="proximity-release"||kind=="cooldown-start"||kind=="protected-up")interruptions[color].push_back(t);
    else if(kind=="acquire"){
      acquisitions[color].push_back({t,e.contact});
      // A connected predecessor may have no scoring ticks. Its real color
      // acquisition still starts this carrier; declared Source IDs do not.
      if(!e.source.empty()){
        auto &roots=carrier_acquisitions[e.contact];auto [it,inserted]=roots.emplace(e.source,t);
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
  if(has_extras)for(const auto &c:layout){
    ++extra_events[c.start][c.finger];--extra_events[c.end][c.finger];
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
  std::map<std::string,std::string> consumed_downs;
  for(const auto &p:evidence.downs){
    if(has_extras)consumed_downs.emplace(p.source,p.contact);
    if(!p.hit)actual[p.contact].push_back(p.source);
  }
  // The contact that activates a Hold and the contact that scores it can
  // differ. Keep the real activation as a duty even if every tick is handed off.
  std::map<std::string,std::set<std::string>> hold_activations;
  std::map<std::string,double> hold_activation_clock;
  std::map<std::string,bool> applicable;std::set<std::string> applied;
  std::map<std::string,const judgment::Object*> source_objects;
  for(const auto &o:s.objects)source_objects[o.id]=&o;
  std::map<std::string,const TimelineContact*> observed_contacts;
  std::vector<const TimelineContact*> base_contacts;
  std::map<char,std::vector<const TimelineContact*>> hand_indices;
  if(has_extras)for(const auto &c:layout){
    observed_contacts[c.id]=&c;
    if(c.finger=="L.index"||c.finger=="R.index"){
      base_contacts.push_back(&c);hand_indices[c.finger[0]].push_back(&c);
    }
  }
  for(auto &[hand,indices]:hand_indices){
    (void)hand;
    std::sort(indices.begin(),indices.end(),[](auto a,auto b){return a->start<b->start;});
  }
  std::set<std::string_view> hold_witnesses;
  for(const auto &activation:evidence.hold_activations)hold_witnesses.insert(activation.contact);
  std::vector<const TimelineContact*> idle_indices;
  for(const auto *c:base_contacts)if(!actual.count(c->id)&&!carrier_acquisitions.count(c->id)&&
      !hold_witnesses.count(c->id))idle_indices.push_back(c);
  const auto idle_index_present=[&](double t){
    return std::any_of(idle_indices.begin(),idle_indices.end(),
      [&](const auto *index){return index->start<=t&&t<index->end;});
  };
  auto index_unavailable=[&](const TimelineContact &c,const judgment::Object &down){
    const auto &indices=hand_indices[c.finger[0]];
    const auto next=std::upper_bound(indices.begin(),indices.end(),c.start,
      [](double t,const TimelineContact *index){return t<index->start;});
    if(next!=indices.begin()){
      const auto &prior=**std::prev(next);
      if(prior.end>c.start||
         index_transfer_unreachable(s,down,prior.path.back().point,prior.end,c.start,c.start-prior.end))return true;
    }
    return next!=indices.end()&&index_transfer_unreachable(s,down,(*next)->path.front().point,
      (*next)->start,c.start,(*next)->start-c.end);
  };
  const double short_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  if(has_extras){
    std::set<std::string> scored;
    for(const auto &hit:evidence.hits)scored.insert(hit.source);
    for(const auto &activation:evidence.hold_activations){
      const auto &c=*observed_contacts.at(activation.contact);
      const auto &hold=*source_objects.at(activation.source);
      hold_activation_clock.emplace(activation.source,activation.time);
      if(c.finger=="L.index"||c.finger=="R.index")continue;
      // A short activation alone requires a uniquely witnessed down and
      // at least one actual score, which may belong to the receiving contact.
      if(c.end-c.start<=short_press+eps&&
         (!scored.count(hold.id)||activation.time<hold.time||activation.time>hold.end||
          std::any_of(layout.begin(),layout.end(),[&](const auto &peer){
            return peer.id!=c.id&&std::abs(peer.start-activation.time)<=eps&&
              s.accepts(hold,peer.path.front().point,activation.time);
          })))continue;
      hold_activations[c.id].insert(hold.id);
      auto &duties=actual[c.id];
      if(std::find(duties.begin(),duties.end(),hold.id)==duties.end())duties.push_back(hold.id);
    }
  }
  // A new carry permission is an exact pair inside an existing chord.
  // Recover its two thumbs and two indices from native consumed downs.
  std::map<std::string,std::map<std::string,std::string>> chord_carries;
  if(has_extras&&!necessity.ground_arc_carry_limits.empty()){
    std::map<std::string,const TimelineContact *> actual_contacts;
    std::map<std::string,std::string> actual_downs;
    for(const auto &c:layout)actual_contacts.emplace(c.id,&c);
    for(const auto &down:evidence.downs)if(down.hit)actual_downs.emplace(down.source,down.contact);
    for(const auto &proof:necessity.certificates){
      if(!proof.contains("groundArcCarryPairs"))continue;
      std::set<std::string> fingers;
      std::map<std::string,std::string> carries;
      for(const auto &down:proof.at("downSources")){
        const auto found=actual_downs.find(down.get<std::string>());
        if(found==actual_downs.end())break;
        const auto &contact=*actual_contacts.at(found->second);
        if(contact.start<proof.at("startMs").get<double>()||contact.start>proof.at("endMs").get<double>())break;
        const auto &pairs=proof.at("groundArcCarryPairs");
        auto pair=std::find_if(pairs.begin(),pairs.end(),[&](const auto &row){return row.at("down")==down;});
        if(pair!=pairs.end()){
          const auto arc=pair->at("arc").template get<std::string>();
          if(contact.finger!=required_arc_hand(int(source_objects.at(arc)->arc.color))+".thumb")break;
          carries.emplace(contact.id,arc);
        }else if(contact.finger!="L.index"&&contact.finger!="R.index")break;
        fingers.insert(contact.finger);
      }
      if(fingers==std::set<std::string>{"L.index","R.index","L.thumb","R.thumb"}&&carries.size()==2)
        chord_carries.emplace(proof.at("id"),std::move(carries));
    }
  }
  std::map<std::string,std::vector<judgment::Interval>> carrier_support;
  auto support=[&](const std::string &id)->const std::vector<judgment::Interval>&{
    auto found=carrier_support.find(id);if(found!=carrier_support.end())return found->second;
    const auto &o=*source_objects.at(id);double lo=o.time,hi=o.end;
    for(auto ti:o.ticks){const auto &ws=s.windows(s.ticks[ti]);if(!ws.empty()){lo=std::min(lo,ws.front()[0]);hi=std::max(hi,ws.back()[1]);}}
    auto windows=s.compute_windows(judgment::Tick{"",std::size_t(&o-s.objects.data()),lo,hi,0,{}});
    return carrier_support.emplace(id,std::move(windows)).first->second;
  };
  const int maximum=judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");
  std::set<std::string> locally_witnessed_packets;
  for(const auto &proof:necessity.certificates){bool valid=proof.at("minimumDistinctFingers").get<int>()<=maximum;
    for(const auto &control:proof.at("controls")){
      if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!control.contains("firstJudgment"))continue;
      auto first=judgment_contact.find(control.at("firstJudgment")),last=judgment_contact.find(control.at("lastJudgment"));
      if(first==judgment_contact.end()||last==judgment_contact.end()||(!protection_budget(proof)&&first->second!=last->second)){
        valid=false;if(output)family_issues.push_back({{"certificate",proof.at("id")},{"sources",control.at("sources")},{"reason","No single actual episode witnesses the registered contiguous-color obligation"}});
      }
    }
    applicable[proof.at("id")]=valid;
    if(valid||!has_extras||proof.at("minimumDistinctFingers").get<int>()>maximum||
       !proof.contains("allowedDownIntervalMs")||proof.at("downSources").empty()||proof.at("controls").empty())continue;
    // A missed remote anchor can still leave the packet itself witnessed.
    // Recover its colored owners and fresh downs independently at these
    // actual clocks. This supports only the packet's short down episodes.
    const auto &window=proof.at("allowedDownIntervalMs");
    double lo=window[1],hi=window[0];
    std::set<std::string> fingers;
    bool witnessed=true;
    for(const auto &id:proof.at("downSources")){
      auto consumed=consumed_downs.find(id);
      if(consumed==consumed_downs.end()){witnessed=false;break;}
      const auto &c=*observed_contacts.at(consumed->second);
      if(c.start<window[0]||c.start>window[1]||!fingers.insert(c.finger).second){witnessed=false;break;}
      lo=std::min(lo,c.start);hi=std::max(hi,c.start);
    }
    if(!witnessed)continue;
    for(const auto &control:proof.at("controls")){
      if(!control.contains("color")){witnessed=false;break;}
      const int color=control.at("color");
      const auto owners=acquisitions.find(color);
      if(owners==acquisitions.end()){witnessed=false;break;}
      const auto &events=owners->second;
      auto next=std::lower_bound(events.begin(),events.end(),lo-eps,
        [](const auto &event,double time){return event.first<time;});
      if(next==events.begin()){witnessed=false;break;}
      const auto &entry=*std::prev(next);
      const double acquired=entry.first;
      const auto &id=entry.second;
      const auto &owner=*observed_contacts.at(id);
      const auto &members=control.at("sources");
      const auto roots=carrier_acquisitions.find(id);
      if(owner.end<=hi||interruption_after(color,id,acquired)<=hi||!fingers.insert(owner.finger).second||
         roots==carrier_acquisitions.end()||
         std::none_of(members.begin(),members.end(),[&](const auto &member){
           const auto key=member.template get<std::string>();
           const auto root=roots->second.find(key);
           return root!=roots->second.end()&&root->second==acquired&&
             arc_hand_allowed_at(*source_objects.at(key),owner.finger,false);
         })){witnessed=false;break;}
    }
    if(witnessed)locally_witnessed_packets.insert(proof.at("id"));
  }
  for(const auto &c:layout){
    auto name=c.finger;if(name=="L.index"||name=="R.index")continue;
    const auto cid=c.id;
    const auto &sources=actual[cid];std::set<std::string> unique(sources.begin(),sources.end()),covered,evidence_ids,incidental;
    const double padding=judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4;
    const bool ring=name.substr(2)=="ring";
    auto digit_authorized=[&](const json &proof){
      if(proof.value("supportMethod","")=="low-carrier-under-sky"&&name!="L.thumb"&&name!="R.thumb")return false;
      if(proof.contains("pairedGroundArc")&&std::none_of(chord_carries.begin(),chord_carries.end(),[&](const auto &entry){
        auto carry=entry.second.find(cid);
        return carry!=entry.second.end()&&carry->second==proof.at("pairedGroundArc");
      }))return false;
      return !ring||(ring_grant(proof,name[0])&&c.end>proof.at("startMs").get<double>()-padding&&
        c.start<=proof.at("endMs").get<double>()+padding);
    };
    std::map<std::string,std::string> permitted_carries;
    for(const auto &[proof,carriers]:chord_carries)if(auto found=carriers.find(cid);found!=carriers.end()){
      const auto &arc=*source_objects.at(found->second);
      if(c.end<=arc.end+eps&&(unique.count(arc.id)||carrier_acquisitions[cid].count(arc.id)))
        permitted_carries.emplace(proof,arc.id);
    }
    // A physical auxiliary episode can serve adjacent certificates. Merge
    // their closed certified spans, never bridge an uncertified time gap.
    std::vector<judgment::Interval> spans,carrier_intervals;std::set<std::string> carrier_roots;
    const auto &physical_roots=carrier_acquisitions[cid];
    for(const auto &proof:necessity.certificates){
      if(!digit_authorized(proof)||!applicable.at(proof.at("id"))||proof.at("kind")=="single-hand-dual-arc")continue;
      bool relevant=false;for(const auto &id:proof.at("sources"))relevant|=unique.count(id)>0;
      if(relevant)spans.push_back({proof.at("startMs"),proof.at("endMs")});
      if(auto carry=permitted_carries.find(proof.at("id"));carry!=permitted_carries.end()){
        const auto &arc=*source_objects.at(carry->second);
        carrier_intervals.push_back({arc.time,arc.end});
      }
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
      if(!applicable.at(proof.at("id"))||!continuous_certificate(proof)||
         (proof.contains("pairedGroundArc")&&!digit_authorized(proof)))continue;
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
        pending=it->predecessors;
        visited.clear();
        while(!pending.empty()){
          const auto oi=pending.back();pending.pop_back();if(!visited.insert(oi).second)continue;
          const auto &o=s.objects[oi];if(o.kind!="arc"||o.arc.color!=it->arc.color)continue;
          if(auto hit=hit_spans[cid].find(o.id);hit!=hit_spans[cid].end()&&
             hit->second.first<=root_hit&&hit->second.last<interrupted_at&&
             root_hit<interruption_after(color,cid,hit->second.first)){
            allowed.insert(o.id);
            carrier_intervals.push_back({hit->second.first,root_hit});
          }
          pending.insert(pending.end(),o.predecessors.begin(),o.predecessors.end());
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
    // A registered chord down can also be the real acquisition of an Arc
    // starting at that down. Follow only replayed hits on its same-color chain.
    std::map<std::string,std::set<std::string>> down_carriers;
    std::map<std::string,double> down_carrier_end;
    if(!physical_roots.empty())for(const auto &proof:necessity.certificates){
      const auto kind=proof.at("kind");
      if(kind!="distinct-down-no-roll"&&kind!="contiguous-color-control-and-downs"&&
         kind!="general-continuous-routing"&&kind!="ergonomic-concurrent-occupancy")continue;
      const auto id=proof.at("id").get<std::string>();
      const auto &downs=proof.at("downSources");
      if(!applicable.at(id)||c.start<proof.at("startMs").get<double>()-padding||
         c.start>proof.at("endMs").get<double>()+padding)continue;
      if(proof.at("basis")=="ergonomic"&&name!="L.thumb"&&name!="R.thumb")continue;
      const bool certified_press=c.press&&std::find(downs.begin(),downs.end(),json(*c.press))!=downs.end();
      const auto controls=proof.value("continuousSources",json::array());
      for(const auto &[root,acquired]:physical_roots){
        const auto &arc=*source_objects.at(root);
        if(arc.kind!="arc"||acquired>c.start+eps)continue;
        const double onset_padding=judgment::definition("techniques").at("ergonomicOccupancyRefinement").at("nominalOnsetAllowanceMs");
        auto onset_matches=[&](double onset,const json *registered){
          auto matches=[&](const auto &o){
            return std::abs(onset-o.time)<=onset_padding+eps&&
              (!registered||std::find(registered->begin(),registered->end(),json(o.id))!=registered->end());
          };
          if(matches(arc))return true;
          if(std::abs(onset-arc.end)>onset_padding+eps)return false;
          // At a connected seam replay may acquire the outgoing Source
          // while the same contact scores the incoming one immediately.
          return std::any_of(arc.successors.begin(),arc.successors.end(),[&](auto oi){
            const auto &next=s.objects[oi];
            return next.kind=="arc"&&next.arc.color==arc.arc.color&&
              matches(next)&&hit_spans[cid].count(next.id);
          });
        };
        const bool shared_onset=certified_press&&onset_matches(source_objects.at(*c.press)->time,nullptr);
        const bool concurrent_onset=kind=="ergonomic-concurrent-occupancy"&&
          std::any_of(downs.begin(),downs.end(),[&](const json &down){
            auto consumed=consumed_downs.find(down);
            if(consumed==consumed_downs.end()||consumed->second==cid)return false;
            const auto &peer=*observed_contacts.at(consumed->second);
            return peer.start>=c.start-padding&&peer.start<c.end&&peer.end>c.start&&
              onset_matches(source_objects.at(down)->time,&controls);
          });
        if(!shared_onset&&!concurrent_onset)continue;
        const double interrupted=interruption_after(int(arc.arc.color),cid,acquired);
        std::vector<std::size_t> pending{std::size_t(&arc-s.objects.data())};
        std::set<std::size_t> seen;
        for(std::size_t i=0;i<pending.size();++i){
          const auto oi=pending[i];if(!seen.insert(oi).second)continue;
          const auto &o=s.objects[oi];if(o.kind!="arc"||o.arc.color!=arc.arc.color)continue;
          if(auto hit=hit_spans[cid].find(o.id);hit!=hit_spans[cid].end()&&hit->second.last<interrupted){
            down_carriers[id].insert(o.id);
            for(const auto &w:support(o.id)){
              auto [it,inserted]=down_carrier_end.emplace(id,std::min(w[1]+padding,interrupted));
              if(!inserted)it->second=std::max(it->second,std::min(w[1]+padding,interrupted));
            }
          }
          pending.insert(pending.end(),o.successors.begin(),o.successors.end());
        }
      }
      if(auto end=down_carrier_end.find(id);end!=down_carrier_end.end()&&c.end>end->second+eps){
        down_carrier_end.erase(end);down_carriers.erase(id);
      }
    }
    int entry_limit=maximum;std::set<std::string> quota_evidence_ids;
    for(const auto &source:unique){const json *chosen=nullptr;std::vector<const json*> serving_proofs;
      for(const auto &proof:necessity.certificates){
        if(!digit_authorized(proof)||proof.at("kind")=="single-hand-dual-arc")continue;
        if(!applicable.at(proof.at("id"))&&(!locally_witnessed_packets.count(proof.at("id"))||
           !c.press||source!=*c.press||c.end-c.start>short_press+eps))continue;
        if(proof.at("kind")=="invoked-single-hand-dual-arc"){
          bool bound=false;for(const auto &binding:proof.at("bindings")){
            const auto ids=invocation_sources(binding);
            if(std::find(ids.begin(),ids.end(),json(source))!=ids.end()&&binding.at("finger")==name)bound=true;
          }
          if(bound&&c.start>=proof.at("startMs").get<double>()&&
              c.end<=proof.at("endMs").get<double>())chosen=&proof;
          continue;
        }
        bool serves=std::find(proof.at("downSources").begin(),proof.at("downSources").end(),json(source))!=proof.at("downSources").end();
        bool hold_input=false;
        if(proof.contains("holdActivationSources")&&hold_activations[cid].count(source)){
          const auto &inputs=proof.at("holdActivationSources");
          hold_input=std::find(inputs.begin(),inputs.end(),json(source))!=inputs.end();
          serves|=hold_input;
        }
        for(const auto &control:proof.at("controls"))if(control.value("extraEligible",true)&&c.start<proof.at("startMs").get<double>()&&c.end>proof.at("endMs").get<double>())
          if(std::find(control.at("sources").begin(),control.at("sources").end(),json(source))!=control.at("sources").end())serves=true;
        if(continuous_certificate(proof)&&proof.value("basis","")!="ergonomic"){
          const auto continuous=proof.value("continuousSources",json::array());
          if(std::find(continuous.begin(),continuous.end(),json(source))!=continuous.end())
            serves=c.start<=proof.at("endMs").get<double>()&&c.end>=proof.at("startMs").get<double>();
          if(closure[proof.at("id")].count(source))serves=true;
        }
        if(proof.value("basis","")=="ergonomic"){
          bool shared_middle=false;if(auto it=shared_middles.find(cid);it!=shared_middles.end())shared_middle=it->second.count(proof.at("id"));
          if(name!="L.thumb"&&name!="R.thumb"&&!shared_middle)continue;
          double lo=proof.at("startMs"),hi=proof.at("endMs");
          if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!hold_input&&std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(source))!=proof.at("continuousSources").end()){
            auto carry=permitted_carries.find(proof.at("id"));
            auto acquired=down_carriers.find(proof.at("id"));
            if((carry==permitted_carries.end()||carry->second!=source)&&
               (acquired==down_carriers.end()||!acquired->second.count(source)))continue;
          }
          if(std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(source))!=proof.at("continuousSources").end())serves=c.start<=hi&&c.end>=lo;
          else if(closure[proof.at("id")].count(source))serves=true;
          else {
            bool episode_covered=c.start>=lo-5-eps&&c.end<=hi+5+eps;
            // Extending a discrete proof to a continuous carrier requires a
            // connected union of certified obligations, not just a valid down
            // at its entry. Preserve the original short-episode admission.
            for(auto span:episode_segments)if(c.start>=span[0]-padding-eps&&
                c.end<=span[1]+padding+eps)episode_covered=true;
            // A certified down can prepare the same necessary Arc carrier.
            // Keeping that touch alive preserves its actual acquisition age;
            // lifting in this free-transfer interval is not an equivalent
            // routing. Require a real uninterrupted acquisition and bound the
            // suffix by that carrier's Source support, never an arbitrary tail.
            if(c.start>=lo-5-eps&&c.start<=hi+5+eps&&
                c.end<=necessary_carrier_end+padding+eps)episode_covered=true;
            // A nearby real opening press may lead directly into a
            // certified Arc on this contact, including a gray Arc whose
            // scoring does not emit an acquire event.
            if(!serves&&episode_covered&&proof.at("kind")=="ergonomic-sustained-overlap"&&
               c.press&&source==*c.press&&c.start<lo&&c.start>=lo-padding-eps){
              for(const auto &id:proof.at("continuousSources")){
                const auto &arc=*source_objects.at(id);
                if(arc.kind!="arc"||arc.time<c.start||arc.time-c.start>padding+eps||!hit_spans[cid].count(arc.id))continue;
                if(s.accepts(arc,timeline_contact_point(c,arc.time),arc.time)){serves=true;break;}
              }
            }
            serves=serves&&episode_covered;
          }
        }
        if(auto carrier=down_carriers.find(proof.at("id"));carrier!=down_carriers.end()&&
            (carrier->second.count(source)||(c.press&&source==*c.press&&
              std::find(proof.at("downSources").begin(),proof.at("downSources").end(),json(source))!=proof.at("downSources").end())))serves=true;
        if(!serves)continue;
        // Source admission chooses its strongest witness. Keep the other
        // witnesses' clocks so a lower-capacity gap retains its own quota.
        serving_proofs.push_back(&proof);
        if(!chosen||proof.at("extraBeyondTwo").get<int>()>chosen->at("extraBeyondTwo").get<int>()||
           (proof.at("extraBeyondTwo")==chosen->at("extraBeyondTwo")&&proof.at("controls").empty()&&!chosen->at("controls").empty()))chosen=&proof;
      }
      if(chosen){covered.insert(source);evidence_ids.insert(chosen->at("id"));entry_limit=std::min(entry_limit,chosen->at("extraBeyondTwo").get<int>());
        for(const auto *p:serving_proofs)quota_evidence_ids.insert(p->at("id"));}
    }
    // The continuous tick costs no new down when another episode already
    // activated the Hold. Require an independently admitted duty on this
    // contact, so a Hold-only auxiliary cannot authorize itself this way.
    const bool short_stationary_down=c.press&&covered.count(*c.press)&&!c.path.empty()&&
      c.end-c.start<=short_press+eps&&std::all_of(c.path.begin(),c.path.end(),
        [&](const auto &knot){return knot.point==c.path.front().point;});
    if(!covered.empty())for(const auto &source:unique){
      if(covered.count(source))continue;
      const auto &object=*source_objects.at(source);
      if(short_stationary_down&&(object.kind=="hold"||object.kind=="arc")){
        incidental.insert(source);
        continue;
      }
      if(hold_activations[cid].count(source)){
        // Coincident Hold heads in one timing group share the same real
        // activation in this lane. The second judgment track has no new down.
        const auto &activation=hold_activation_clock.at(source);
        if(std::any_of(covered.begin(),covered.end(),[&](const auto &id){
            if(!hold_activations[cid].count(id)||hold_activation_clock.at(id)!=activation)return false;
            const auto &peer=*source_objects.at(id);
            return peer.group==object.group&&peer.time==object.time&&peer.point==object.point;
          })){
          const auto &windows=support(source);
          if(!windows.empty()&&c.end<=windows.back()[1]+padding+eps)incidental.insert(source);
        }
        continue;
      }
      auto activated=hold_activation_clock.find(source);
      if(activated!=hold_activation_clock.end()&&activated->second<=hit_spans[cid].at(source).first+eps){
        incidental.insert(source);
        continue;
      }
      if(object.kind!="arc"||physical_roots.count(source))continue;
      bool witnessed=false, redundant=true;
      for(const auto &hit:evidence.hits)if(hit.contact==cid&&hit.source==source){
        witnessed=true;
        if(!hit.released||std::none_of(base_contacts.begin(),base_contacts.end(),[&](const auto *peer){
            return peer->start<=hit.time&&peer->end>hit.time&&arc_hand_allowed_at(object,peer->finger,true)&&
              s.accepts(object,timeline_contact_point(*peer,hit.time),hit.time);
          })){redundant=false;break;}
      }
      if(witnessed&&redundant)incidental.insert(source);
    }
    for(const auto &source:incidental)unique.erase(source);
    json evidence=json::array();for(const auto &id:evidence_ids){if(output)evidence.push_back(id);applied.insert(id);}
    double start=c.start;const auto entry_extras=active_at(start+eps);
    quota_evidence_ids.insert(evidence_ids.begin(),evidence_ids.end());
    std::vector<const json*> selected_proofs;for(const auto &proof:necessity.certificates)
      if(quota_evidence_ids.count(proof.at("id")))selected_proofs.push_back(&proof);
    const bool optional_dual=std::any_of(selected_proofs.begin(),selected_proofs.end(),[](const json *p){return p->at("kind")=="invoked-single-hand-dual-arc";});
    auto quota_proofs=selected_proofs;
    if(optional_dual)for(const auto &proof:necessity.certificates)
      if(proof.at("basis")!="optional"&&proof.at("kind")!="single-hand-dual-arc"&&applicable.at(proof.at("id")))quota_proofs.push_back(&proof);
    const int common_limit=entry_limit;
    const auto proof_quota=[&](const json &proof,double t){
      const int extra=proof.at("extraBeyondTwo");
      // Sustained low carriers can free both indices. Their ergonomic grant
      // cannot spend the fourth slot on an index without a native duty.
      if(extra>1&&proof.value("supportMethod","")=="low-carrier-under-sky"&&active_at(t)>=2&&idle_index_present(t))
        return 1;
      return extra;
    };
    auto limit_at=[&](double t){int limit=0;
      for(const auto *proof:selected_proofs){
        double hi=proof->at("endMs").get<double>()+padding+eps;
        if(auto it=down_carrier_end.find(proof->at("id"));it!=down_carrier_end.end())hi=std::max(hi,it->second);
        if(t>=proof->at("startMs").get<double>()-padding-eps&&t<=hi)
          limit=std::max(limit,proof_quota(*proof,t));
      }
      // The named Arc thumb may coexist with separately certified downs.
      // It does not impose a three-contact ceiling on a four-down packet,
      // nor grant that packet admission: each other auxiliary is checked
      // against its own actual Source evidence by this same policy loop.
      if(optional_dual)for(const auto *proof:quota_proofs){
        if(proof->at("basis")=="optional"||t<proof->at("startMs").get<double>()-padding-eps||t>proof->at("endMs").get<double>()+padding+eps)continue;
        bool peer_witness=false;
        for(const auto &peer:layout){
          const auto peer_name=peer.finger;
          if(peer.id==c.id||peer_name=="L.index"||peer_name=="R.index"||peer.start>t||peer.end<=t)continue;
          for(const auto &id:actual[peer.id])
            if(std::find(proof->at("sources").begin(),proof->at("sources").end(),json(id))!=proof->at("sources").end())peer_witness=true;
        }
        if(peer_witness)limit=std::max(limit,proof_quota(*proof,t));
      }
      if(limit||!permitted_carries.empty())return limit;
      if(common_limit>1&&active_at(t)>=2&&idle_index_present(t)&&std::none_of(selected_proofs.begin(),selected_proofs.end(),
          [&](const auto *proof){return proof_quota(*proof,t)>1;}))return 1;
      return common_limit;
    };
    entry_limit=limit_at(start);bool within_quota=entry_extras<=std::size_t(entry_limit);
    double first_excess=within_quota?INFINITY:start;
    std::size_t peak_extras=entry_extras,peak_auxiliary=auxiliary_at(start+eps);
    for(const auto &[t,count]:extra_activity){(void)count;
      if(t<start)continue;if(t>=c.end)break;
      const auto active=active_at(t+eps);peak_extras=std::max(peak_extras,active);peak_auxiliary=std::max(peak_auxiliary,auxiliary_at(t+eps));if(active>std::size_t(limit_at(t))){within_quota=false;first_excess=std::min(first_excess,t);}
    }
    // Quotas can decrease while all contacts remain down. Inspect those
    // certificate edges too, not only the clocks of new contact entries.
    for(const auto *proof:quota_proofs){
      double t=proof->at("endMs").get<double>()+judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4+2*eps;
      if(t<=start||t>=c.end)continue;
      if(active_at(t)>std::size_t(limit_at(t))){within_quota=false;first_excess=std::min(first_excess,t);}
    }
    bool idle_index=false,far_cross=false;
    if(c.press&&discrete(*source_objects.at(*c.press))&&unique==std::set<std::string>{*c.press}&&
       (physical_roots.empty()||c.end-c.start<=short_press+eps)){
      const auto &down=*source_objects.at(*c.press);
      const bool tool_bound=solve_tool_finger(down)==name;
      idle_index=(ring||name.substr(2)=="middle")&&!tool_bound&&!index_unavailable(c,down);
      far_cross=!tool_bound&&std::any_of(c.path.begin(),c.path.end(),
        [&](const auto &knot){return auxiliary_far_cross(name[0],knot.point);});
    }
    const bool certified=!unique.empty()&&covered.size()==unique.size()&&within_quota&&!idle_index&&!far_cross;
    all=all&&certified;
    std::set<std::string> uncovered;
    if(output)std::set_difference(unique.begin(),unique.end(),covered.begin(),covered.end(),std::inserter(uncovered,uncovered.end()));
    if(output)episodes.push_back({{"contact",c.id},{"finger",name},{"sources",sources},{"certificates",evidence},
      {"holdActivationSources",hold_activations[cid]},
      {"quotaCertificates",quota_evidence_ids},{"idleSameHandIndex",idle_index},{"isolatedAuxiliaryFarCross",far_cross},
      {"firstQuotaExcessMs",std::isfinite(first_excess)?json(first_excess):json(nullptr)},
      {"admissionSources",unique},{"uncoveredSources",uncovered},{"incidentalContinuousSources",incidental},{"carrierAcquisitionSources",carrier_roots},
      {"necessaryCarrierSourceEndMs",std::isfinite(necessary_carrier_end)?json(necessary_carrier_end):json(nullptr)},
      {"extraLimitAtEntry",entry_limit},{"activeExtraFingersAtEntry",auxiliary_at(start+eps)},{"peakActiveExtraFingers",peak_auxiliary},
      {"activeContactsBeyondTwoAtEntry",entry_extras},{"peakContactsBeyondTwo",peak_extras},
      {"status",certified?(std::any_of(invoked.begin(),invoked.end(),[&](const json &p){return evidence_ids.count(p.at("id"));})?"optional-technique-certified":"necessary-chord-certified"):"two-index-search-unresolved"}});
  }
  GeometryDefects geometry_defects;
  const bool posture_compliant=!has_extras||same_hand_geometry(layout,&s,invoked,output?&geometry_defects:nullptr,false);
  const bool technique_geometry_compliant=!has_extras||((output||posture_compliant)&&same_hand_techniques_compliant(s,layout));
  const bool geometry_compliant=posture_compliant&&technique_geometry_compliant;
  const bool ergonomic_extras=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[&](const json &proof){return proof.value("basis","")=="ergonomic"&&applied.count(proof.at("id"));});
  if(ergonomic_extras)all=all&&geometry_compliant;
  bool legal=native_valid&&hand_violations.empty()&&geometry_compliant;
  // Every episode above checks the complete physical contact timeline against
  // its certificate budget. Counting named auxiliary episodes again would
  // reject two thumbs plus one index even though its physical peak is three.
  std::string status=legal&&!has_extras?"two-index-witness":legal&&all?"necessary-chord-certified":"two-index-search-unresolved";
  if(legal&&all&&std::any_of(invoked.begin(),invoked.end(),[&](const json &p){return applied.count(p.at("id"));}))status="optional-technique-certified";
  const PrefixFingerScope scope{!has_extras||all,geometry_compliant};
  if(!output)return scope;
  int local_lower_bound=0;json outside_profile=json::array();
  for(const auto &proof:necessity.certificates){int lower=proof.at("minimumDistinctFingers");if(proof.value("basis","")=="necessary")local_lower_bound=std::max(local_lower_bound,lower);
    if(lower>maximum)outside_profile.push_back(proof.at("id"));}
  // Certificate diagnostics use the same physical witnesses as admission.
  // Index them once instead of scanning every contact twice per certificate.
  std::map<std::string,std::set<std::size_t>> source_contacts;
  std::map<std::string,std::vector<std::pair<double,double>>> finger_spans;
  const auto &contact_rows=layout;
  for(std::size_t i=0;i<contact_rows.size();++i){const auto &c=contact_rows[i];const std::string id=c.id;
    for(const auto &source:actual[id])source_contacts[source].insert(i);
    if(auto roots=carrier_acquisitions.find(id);roots!=carrier_acquisitions.end())for(const auto &[source,time]:roots->second){(void)time;source_contacts[source].insert(i);}
    double a=c.start,b=c.end;if(b>a)finger_spans[c.finger].push_back({a,b});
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
    for(auto index:candidates){const auto &c=contact_rows[index];double t=std::max(lo,c.start);if(t>hi||c.end<=lo)continue;
      bool relevant=false;for(const auto &id:actual[c.id])if(std::find(proof.at("sources").begin(),proof.at("sources").end(),json(id))!=proof.at("sources").end())relevant=true;
      if(!relevant){auto roots=carrier_acquisitions.find(c.id);if(roots!=carrier_acquisitions.end())
        for(const auto &[id,time]:roots->second){(void)time;if(std::find(proof.at("sources").begin(),proof.at("sources").end(),json(id))!=proof.at("sources").end())relevant=true;}}
      if(!relevant)continue;fingers.insert(c.finger);
      peak=std::max(peak,active_fingers_at(t));
    }
    json segment={{"certificateId",proof.at("id")},{"basis",proof.at("basis")},{"kind",proof.at("kind")},{"startMs",lo},{"endMs",hi},
      {"requiredFingers",proof.at("minimumDistinctFingers")},{"usedInPlan",applied.count(proof.at("id"))>0},{"peakFingersObserved",peak},{"fingersUsed",fingers}};
    if(proof.at("basis")=="ergonomic")for(const char *key:{"twoIndexCost","ergonomicCost","costReductionRatio"})segment[key]=proof.contains(key)?proof.at(key):json(nullptr);
    if(proof.at("basis")=="ergonomic"&&input->contains("ergonomicCandidateAudit"))for(const auto &a:input->at("ergonomicCandidateAudit"))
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
  *output={{"quotaUnit","simultaneous-physical-contacts-beyond-base-count"},{"sameHandGeometryCompliant",geometry_compliant},{"shikiMacroCells",necessity.shiki_macro_cells},{"multiFingerSegments",segments},{"status",status},{"accepted",status!="two-index-search-unresolved"},{"arcHandAssignment",{{"rule","E007"},{"accepted",hand_violations.empty()},{"violations",hand_violations}}},{"certificates",necessity.certificates},{"extraEpisodes",episodes},
    {"sameHandGeometryDefects",geometry_defects},{"sameHandTechniqueGeometryCompliant",technique_geometry_compliant},
    {"fingerScopeSupported",scope.supported},{"appliedCertificates",applied},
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
  return scope;
}
static void bind_scope_evidence(std::vector<TimelineContact> &contacts,const ScopeEvidence &evidence,
                                bool prefix=false){
  std::map<std::string,TimelineContact*> by_id;
  for(auto &c:contacts){c.sources.clear();c.press.reset();by_id[c.id]=&c;}
  auto bind=[&](const std::string &id,const std::string &source,bool down){
    auto it=by_id.find(id);if(it==by_id.end())return;
    auto &c=*it->second;
    if(down)c.press=source;
    if(std::find(c.sources.begin(),c.sources.end(),source)==c.sources.end())c.sources.push_back(source);
  };
  for(const auto &hit:evidence.hits)bind(hit.contact,hit.source,false);
  for(const auto &down:evidence.downs)bind(down.contact,down.source,true);
  // A prefix can end between real color acquisition and the first scored
  // tick. The nominal whole-chart check still requires a scored Arc hit.
  if(prefix)for(const auto &event:evidence.dye){
    if(event.kind!="acquire"||event.source.empty())continue;
    const auto it=by_id.find(event.contact);
    if(it!=by_id.end())bind(event.contact,event.source,false);
  }
}

PrefixFingerScope assess_prefix_finger_scope(const judgment::Source &s,const Necessity &grants,
    const std::vector<TimelineContact> &actual,const TimelineReplayState &state,double horizon,const json &invoked){
  if(std::none_of(actual.begin(),actual.end(),[&](const auto &c){
      return c.start<horizon&&c.finger!="L.index"&&c.finger!="R.index";
    }))return {};
  std::vector<TimelineContact> contacts;
  for(const auto &row:actual){
    if(row.start>=horizon)continue;
    auto &c=contacts.emplace_back(row);
    if(c.end<=horizon)continue;
    const auto next=std::lower_bound(c.path.begin(),c.path.end(),horizon,
      [](const auto &knot,double t){return knot.time<t;});
    auto endpoint=next==c.path.end()?c.path.back().point:next->point;
    if(next!=c.path.begin()&&next!=c.path.end()){
      const auto &prev=*std::prev(next);
      const double u=(horizon-prev.time)/(next->time-prev.time);
      endpoint={prev.point[0]+u*(next->point[0]-prev.point[0]),prev.point[1]+u*(next->point[1]-prev.point[1])};
    }
    c.end=horizon;
    c.path.erase(next,c.path.end());
    c.path.push_back({horizon,endpoint});
  }
  ScopeEvidence evidence;
  const auto ledger=replay_ledger(state);
  for(const auto &h:ledger.hits)if(h.time<horizon){
    const auto &t=s.ticks[h.tick];
    evidence.hits.push_back({t.id,s.objects[t.object].id,ledger.contacts[h.contact].id,h.time,h.released.value_or(false)});
  }
  for(const auto &d:ledger.downs)if(d.time<horizon)
    evidence.downs.push_back({s.objects[d.source].id,ledger.contacts[d.contact].id,d.hit});
  for(const auto &h:ledger.hold_activations)if(h.time<horizon)
    evidence.hold_activations.push_back({s.objects[h.source].id,ledger.contacts[h.contact].id,h.time});
  for(const auto &e:ledger.dye)if(e.time<horizon)
    evidence.dye.push_back({e.kind,e.source?s.objects[*e.source].id:std::string(),
      e.contact>=0?ledger.contacts[e.contact].id:std::string(),e.color,e.time});
  bind_scope_evidence(contacts,evidence,true);
  return assess_scope(s,contacts,grants,evidence,invoked,false,json(),nullptr,nullptr);
}
json assess_finger_scope(const judgment::Source &s,const json &input,const Necessity &necessity,const json &report,const json &hand_violations){
  const auto &rows=input.at("contacts");
  const bool has_extras=std::any_of(rows.begin(),rows.end(),[](const auto &row){return row.at("finger")!="L.index"&&row.at("finger")!="R.index";});
  std::vector<TimelineContact> contacts;
  contacts.reserve(rows.size());
  for(const auto &row:rows){
    TimelineContact c;
    c.id=row.at("id");c.finger=row.at("finger");c.start=row.at("startMs");c.end=row.at("endMs");
    if(has_extras){
      const auto &path=row.at("path");
      c.path.reserve(path.size());
      for(const auto &k:path)c.path.push_back({k.at("timeMs"),k.at("point")});
    }
    contacts.push_back(std::move(c));
  }
  ScopeEvidence evidence;
  for(const auto &h:report.at("judgmentHits"))evidence.hits.push_back(
    {h.at("judgment"),h.at("source"),h.at("contact"),h.at("timeMs"),h.value("nativeColorReleased",false)});
  for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))
    evidence.downs.push_back({p.at("source"),p.at("contact"),p.at("targetJudgmentHit")});
  for(const auto &h:report.at("timelineAudit").at("holdActivations"))
    evidence.hold_activations.push_back({h.at("source"),h.at("contact"),h.at("timeMs")});
  for(const auto &d:report.at("timelineAudit").at("dye"))
    evidence.dye.push_back({d.at("kind"),d.value("source",std::string()),d.value("contact",std::string()),d.at("color"),d.at("timeMs")});
  bind_scope_evidence(contacts,evidence);
  const auto invoked=invocation_certificates(s,input,report);
  json output;
  assess_scope(s,contacts,necessity,evidence,invoked,report.at("status")=="valid",hand_violations,&input,&output);
  output["sourceEvidence"]="fresh-native-consumption-and-activation; declared labels ignored";
  return output;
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
  json issues=json::array(),warnings=json::array();
  auto emit=[&](std::string rule,std::string reason,double start,double end,json sources=json::array()) {
    issues.push_back({{"rule",rule},{"reason",reason},{"startMs",std::min(start,end)},{"endMs",std::max(start,end)},{"sources",sources}});
  };
  if(plan.value("format","")!="execution-plan/2")throw std::invalid_argument("Unsupported execution plan format");
  const auto &cs=plan.at("contacts");std::vector<const json*> ordered;
  std::unordered_map<std::string_view,const json*> contact_by_id;
  contact_by_id.reserve(cs.size());
  ordered.reserve(cs.size());
  if(parsed_contacts_.size()>2*cs.size())parsed_contacts_.clear();
  for(const auto &c:cs) {
    const auto &id=c.at("id").get_ref<const std::string &>();
    auto [entry,unique]=contact_by_id.emplace(id,nullptr);
    if(!unique){emit("E002","Duplicate contact identity",0,0,{c.at("id")});continue;}
    if(outer_nominal_replay){
      const auto cached=parsed_contacts_.find(id);
      if(cached!=parsed_contacts_.end()&&cached->second.physical==c){
        ordered.push_back(&c);entry->second=&c;
        continue;
      }
    }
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
    if(outer_nominal_replay)parsed_contacts_.insert_or_assign(id,ParsedContact{c,timeline_contact_from_json(c)});
    ordered.push_back(&c);
    entry->second=&c;
  }
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  std::optional<SupportTrace> responsibility_support;
  if(!outer_nominal_replay&&ordered.size()==cs.size())responsibility_support.emplace(s,plan);
  auto replay=[&]{
    if(responsibility_support)return responsibility_support->native_report();
    if(!timeline_)timeline_.emplace(s);
    if(!outer_nominal_replay)return replay_timeline(*timeline_,ordered);
    std::vector<TimelineContact> current;
    current.reserve(ordered.size());
    for(const auto *contact:ordered)
      current.push_back(parsed_contacts_.at(contact->at("id").get_ref<const std::string &>()).native);
    return replay_timeline(*timeline_,current);
  };
  auto timeline=replay();
  json report=json::object();
  report["judgmentHits"]=std::move(timeline.at("judgmentHits"));
  for(auto &issue:timeline.at("issues"))issues.push_back(std::move(issue));
  timeline.erase("judgmentHits");
  timeline.erase("issues");
  report["timelineAudit"]=std::move(timeline);
  const auto &hits=report.at("judgmentHits");
  const auto hand_observations=hand_detail::arc_hand_observations(s,plan,report);
  std::set<std::pair<std::string_view,int>> reported_hands;
  for(const auto &v:hand_observations){
    if(!reported_hands.emplace(v.at("contact").get_ref<const std::string &>(),v.at("color").get<int>()).second)continue;
    auto sources=json::array();if(!v.at("source").is_null())sources.push_back(v.at("source"));sources.push_back(v.at("contact"));
    emit("E007","Arc color requires hand "+v.at("requiredHand").get<std::string>()+" but actual finger is "+v.at("finger").get<std::string>(),v.at("timeMs"),v.at("timeMs"),sources);
    issues.back()["subtype"]="wrong-hand-judgment";issues.back()["color"]=v.at("color");issues.back()["actualFinger"]=v.at("finger");issues.back()["requiredHand"]=v.at("requiredHand");
  }
  std::map<std::size_t,std::pair<int,double>> discrete_owners;
  if(source_index_.empty()){
    source_index_.reserve(s.objects.size());
    for(std::size_t i=0;i<s.objects.size();++i)source_index_[s.objects[i].id]=i;
  }
  for(const auto &h:hits) {
    auto oi=source_index_.at(h.at("source").get_ref<const std::string &>());if(!discrete(s.objects[oi]))continue;
    const auto c=contact_by_id.at(h.at("contact").get_ref<const std::string &>());
    discrete_owners[oi]={finger(c->at("finger")),h.at("timeMs")};
  }
  std::vector<std::pair<double,int>> edges;
  edges.reserve(2*ordered.size());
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
      else if(start==end&&distance(path_at(*a,end,true),path_at(*c,start,true))>eps)emit("E003","Displaced transfer has no time",end,start,{a->at("id"),c->at("id")});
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
  if(!outer_nominal_replay){
  std::map<std::string,const Tick*> tick_by_id;
  for(const auto &t:s.ticks)tick_by_id[t.id]=&t;
  std::map<const json*,ParsedPath> parsed_paths;
  for(auto c:ordered){auto &p=parsed_paths[c];for(const auto &k:c->at("path")){p.times.push_back(k.at("timeMs"));p.points.push_back(k.at("point").get<Point>());}}
  for(auto &h:hits) {
    auto ti=tick_by_id.at(h.at("judgment").get<std::string>());
    const auto &o=s.objects[ti->object];
    const auto *c=contact_by_id.at(h.at("contact").get_ref<const std::string &>());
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
  }
  std::size_t count=hits.size();bool unsupported=!s.issues.empty();
  report.update({{"format","rule-report/2"},{"status",unsupported?"unsupported":issues.empty()?"valid":"unresolved"},
    {"sourceIssues",s.issues},{"coverage",s.ticks.empty()?1.:double(count)/s.ticks.size()},
    {"physicalContactPeak",peak},{"counts",{{"error",issues.size()},{"risk",fragile}}},
    {"judgmentSemantics",judgment::version},{"executionSemantics",version}});
  report["issues"]=std::move(issues);
  report["warnings"]=std::move(warnings);
  report["arcHandActualEvents"]=hand_detail::encode_arc_hand_events(hand_observations);
  if(plan.contains("techniqueInvocations")||plan.contains("supplement"))report["arcHandExemptions"]=arc_hand_exemption_audit(s,plan,report);
  return report;
}

}

#include "arcaea/execution/eda/layout_codec.hpp"
namespace arcaea::schedule {
namespace eda::hand_detail {
json arc_hand_observations(const judgment::Source &s,const json &plan,const json &report,bool deduplicate,bool apply_exemptions){
  const auto invocations=witnessed_technique_invocations(s,plan,report);
  std::unordered_map<std::string_view,std::string_view> fingers;
  fingers.reserve(plan.at("contacts").size());
  for(const auto &c:plan.at("contacts"))
    fingers[c.at("id").get_ref<const std::string &>()]=c.at("finger").get_ref<const std::string &>();
  std::unordered_map<std::string_view,const judgment::Object*> objects;
  objects.reserve(s.objects.size());
  for(const auto &o:s.objects)objects[o.id]=&o;
  const std::array<std::string,2> required{required_arc_hand(0),required_arc_hand(1)};
  json out=json::array();std::set<std::pair<std::string,int>> seen;
  // Acquisition remains in the native dye ledger. E007 attributes earned
  // colored judgments, while the timeline still enforces ownership and cooldown.
  if(report.contains("judgmentHits"))for(const auto &h:report.at("judgmentHits")){
    const auto &source=h.at("source").get_ref<const std::string &>();
    const auto o=objects.find(source);
    if(o==objects.end()||o->second->kind!="arc"||h.value("nativeColorReleased",false))continue;
    const auto &id=h.at("contact").get_ref<const std::string &>();
    const auto f=fingers.find(id);
    if(f==fingers.end())continue;
    const int color=int(o->second->arc.color);
    const auto hand=(color==0||color==1)?required[color]:required_arc_hand(color);
    if(hand.empty()||f->second.substr(0,1)==hand)continue;
    const double time=h.at("timeMs");
    if((apply_exemptions&&!invocations.empty()&&invoked_arc_hand(invocations,h.at("source"),std::string(f->second),time))||
       (deduplicate&&!seen.emplace(id,color).second))continue;
    out.push_back({{"contact",id},{"finger",f->second},{"color",color},{"requiredHand",hand},{"timeMs",time},
      {"source",source},{"evidence","actual-arc-judgment"}});
    if(!deduplicate&&!h.at("judgment").is_null())out.back()["judgment"]=h.at("judgment");
  }
  return out;
}
HandLedger hand_ledger(const json &observations){
  HandLedger out;for(const auto &v:observations)++out[json({v.at("contact"),v.at("color"),v.at("source"),v.at("evidence"),v.value("judgment",json(nullptr))}).dump()];return out;
}
bool ledger_contains(const HandLedger &before,const HandLedger &after){
  for(const auto &[key,count]:after){auto i=before.find(key);if(i==before.end()||i->second<count)return false;}return true;
}
json encode_arc_hand_events(const json &observations){
  json ledger=json::object();
  for(const auto &[key,count]:hand_ledger(observations))ledger[key]=count;
  return {{"count",observations.size()},{"ledger",std::move(ledger)},
    {"identity","Source-keyed consumed colored judgments; clocks excluded"}};
}
}
using namespace eda::hand_detail;
json arc_hand_violations(const judgment::Source &s,const json &plan,const json &report){
  // Public E007 accounting stays one issue per actual contact/color pair.
  // Repair progress retains the identity of each wrong-hand episode.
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
  return encode_arc_hand_events(arc_hand_observations(s,plan,report));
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
