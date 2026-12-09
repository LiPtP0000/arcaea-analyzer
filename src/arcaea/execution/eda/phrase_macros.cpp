#include "arcaea/execution/eda/phrase_macros.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda {
namespace {
struct MeterSegment {double begin,end,bar,bpm,beats;};
class MusicalGrid {
  std::vector<MeterSegment> segments;
public:
  std::size_t nonpositive=0;
  explicit MusicalGrid(const judgment::Source &source){
    std::vector<std::array<double,3>> timing;
    for(const auto &e:source.input().at("events"))if(e.at("kind")=="timing"&&e.value("group",0)==0)timing.push_back({e.at("time"),e.at("bpm"),e.at("beats")});
    std::stable_sort(timing.begin(),timing.end(),[](auto a,auto b){return a[0]<b[0];});
    auto first=std::find_if(timing.begin(),timing.end(),[](auto t){return t[1]>0;});
    if(first==timing.end())throw std::invalid_argument("Musical macro grid requires a positive main-group timing");
    double last=(*first)[0],bpm=(*first)[1],beats=(*first)[2]>0?(*first)[2]:4.,bar=0;
    double positive_bpm=bpm,positive_beats=beats;
    for(auto t:timing){if(t[0]<last)continue;
      if(t[0]>last){segments.push_back({last,t[0],bar,bpm,beats});bar+=(t[0]-last)*bpm/(60000*beats);}
      if(t[1]>0)bpm=t[1];else {bpm=0;++nonpositive;}
      if(t[2]>0)beats=t[2];last=t[0];
      if(bpm>0){positive_bpm=bpm;positive_beats=beats;}
    }
    // A stopped/reversed visual clock must not inherit a preceding extreme
    // BPM pulse. Advance no planning bars there. If the chart ends stopped,
    // provide a finite inverse only beyond its last actual native duty.
    if(bpm==0){double finish=last;
      for(const auto &o:source.objects)if(!o.auxiliary)finish=std::max(finish,o.end);
      for(const auto &t:source.ticks)finish=std::max(finish,t.time);
      if(finish>last)segments.push_back({last,finish,bar,0,beats});
      last=finish;bpm=positive_bpm;beats=positive_beats;
    }
    segments.push_back({last,std::numeric_limits<double>::infinity(),bar,bpm,beats});
  }
  double bars(double t) const {
    for(const auto &s:segments)if(t<s.end)return s.bar+(t-s.begin)*s.bpm/(60000*s.beats);
    throw std::logic_error("Musical grid has no terminal segment");
  }
  double clock(double bar) const {
    for(const auto &s:segments){
      if(s.bpm==0){if(bar<=s.bar+1e-9)return s.begin;continue;}
      if(bar<=s.bar+(s.end-s.begin)*s.bpm/(60000*s.beats)+1e-9)return s.begin+(bar-s.bar)*60000*s.beats/s.bpm;
    }
    throw std::logic_error("Musical grid has no terminal segment");
  }
};
double scalar(double x){return std::nearbyint(x*1e8)/1e8;}
json note_key(const judgment::Object &o,double origin,bool mirror,const json &groups){
  auto point=o.point;if(mirror)point[0]=1-point[0];
  (void)origin;
  json key={o.kind,scalar(point[0]),scalar(point[1]),scalar(o.width),o.score};
  if(o.kind=="arc"){
    double color=o.arc.color;if(mirror&&(color==0||color==1))color=1-color;
    key.push_back({scalar(mirror?1-o.arc.x0:o.arc.x0),scalar(mirror?1-o.arc.x1:o.arc.x1),o.arc.curve,o.arc.y0,o.arc.y1,color});
  }
  if(o.kind=="arc"||o.kind=="hold"){key.push_back(o.bpm);key.push_back(o.calculation_bpm);}
  for(const auto &g:groups)if(g.at("id")==o.group){key.push_back(g.value("flags",std::string()));break;}
  return key;
}
struct Candidate {
  PhraseMacro macro;
  std::string key,reflected;
  std::vector<std::size_t> order,mirror_order;
  double cost=0;
};
std::string signature(const judgment::Source &source,const std::vector<std::size_t> &notes,bool mirror,std::vector<std::size_t> &order){
  if(notes.empty())return {};
  double origin=source.objects[notes.front()].time;for(auto i:notes)origin=std::min(origin,source.objects[i].time);
  const auto &groups=source.input().at("groups");std::vector<std::pair<std::string,std::size_t>> keyed;
  for(auto i:notes)keyed.push_back({note_key(source.objects[i],origin,mirror,groups).dump(),i});
  std::stable_sort(keyed.begin(),keyed.end(),[&](const auto &a,const auto &b){if(a.first!=b.first)return a.first<b.first;const auto &x=source.objects[a.second],&y=source.objects[b.second];return std::tuple{x.time,x.end,a.second}<std::tuple{y.time,y.end,b.second};});json result=json::array();
  for(auto &[key,i]:keyed){result.push_back(key);order.push_back(i);}return result.dump();
}
struct PartitionState {
  std::vector<std::size_t> selected;
  std::map<std::string,std::vector<std::size_t>> mirror_templates;
  std::size_t reused_notes=0;
  double cost=0;
};
bool mirror_clocks(const judgment::Source &source,const std::vector<std::size_t> &original,const std::vector<std::size_t> &target,double *shift=nullptr){
  if(original.empty()||original.size()!=target.size())return false;
  double low=INFINITY,high=-INFINITY;
  for(std::size_t i=0;i<original.size();++i){const auto &a=source.objects[original[i]],&b=source.objects[target[i]];
    for(double delta:{b.time-a.time,b.end-a.end}){low=std::min(low,delta);high=std::max(high,delta);}
  }
  // Integer AFF timestamps can differ by one millisecond after a musical
  // repetition. This recognizes a candidate association only: no native
  // judgment/TA margin is widened, and copied contacts need fresh replay.
  if(high-low>1.+1e-7)return false;if(shift)*shift=source.objects[target.front()].time-source.objects[original.front()].time;return true;
}
auto rank(const PartitionState &s){return std::tuple{std::numeric_limits<std::size_t>::max()-s.reused_notes,s.cost,s.selected.size()};}

bool native_equivalent(const judgment::Source &source,const PhraseMacro &a,
    const PhraseMacro &b,const PhraseAssociation &relation){
  auto equal=[](double x,double y){return std::abs(x-y)<=1e-7;};
  auto shifted=[&](double x,double y){return equal(x+relation.shift,y);};
  std::set<std::size_t> original_ticks,target_ticks;
  auto mapped_edges=[&](const auto &from,const auto &to){
    std::set<std::size_t> mapped;
    for(auto index:from){
      auto found=relation.notes.find(index);
      if(found==relation.notes.end())return false;
      mapped.insert(found->second);
    }
    return mapped==std::set<std::size_t>(to.begin(),to.end());
  };
  for(auto [i,j]:relation.notes){
    const auto &x=source.objects[i],&y=source.objects[j];
    if(!shifted(x.time,y.time)||!shifted(x.end,y.end)||
       x.ticks.size()!=y.ticks.size()||x.target_times.size()!=y.target_times.size()||
       !mapped_edges(x.predecessors,y.predecessors)||!mapped_edges(x.successors,y.successors))return false;
    const double origin_x=source.primitive(x.group,x.time),origin_y=source.primitive(y.group,y.time);
    for(std::size_t k=0;k<x.target_times.size();++k){
      const auto t=x.target_times[k],u=y.target_times[k];
      if(!shifted(t,u)||!equal(source.primitive(x.group,t)-origin_x,source.primitive(y.group,u)-origin_y))return false;
    }
    for(std::size_t k=0;k<x.ticks.size();++k){
      const auto &p=source.ticks[x.ticks[k]],&q=source.ticks[y.ticks[k]];
      if(!shifted(p.time,q.time)||!shifted(p.end,q.end)||
         ((x.kind=="tap"||x.kind=="sky")&&!shifted(p.early,q.early))||
         p.contact_windows.size()!=q.contact_windows.size())return false;
      for(std::size_t w=0;w<p.contact_windows.size();++w)
        if(!shifted(p.contact_windows[w][0],q.contact_windows[w][0])||
           !shifted(p.contact_windows[w][1],q.contact_windows[w][1]))return false;
      original_ticks.insert(x.ticks[k]);target_ticks.insert(y.ticks[k]);
    }
  }
  return original_ticks==std::set<std::size_t>(a.ticks.begin(),a.ticks.end())&&
    target_ticks==std::set<std::size_t>(b.ticks.begin(),b.ticks.end());
}

void associate_closed_phrases(PhrasePartition &partition){
  const auto &source=partition.design->source();
  struct Template {std::size_t phrase;PhraseTransform transform;std::vector<std::size_t> notes;};
  std::map<std::string,std::vector<Template>> index;
  for(auto &phrase:partition.macros){
    if(phrase.notes.empty()||!phrase.incoming_carry.empty()||!phrase.outgoing_carry.empty())continue;
    std::vector<std::size_t> order,reflected;
    auto key=signature(source,phrase.notes,false,order);
    auto mirror_key=signature(source,phrase.notes,true,reflected);
    if(auto prior=index.find(key);prior!=index.end()){
      for(auto transform:{PhraseTransform::Identity,PhraseTransform::Mirror}){
        for(const auto &candidate:prior->second){
          if(candidate.transform!=transform)continue;
          PhraseAssociation relation{candidate.phrase,transform,
            source.objects[order.front()].time-source.objects[candidate.notes.front()].time,{}};
          for(std::size_t i=0;i<order.size();++i)relation.notes.emplace(candidate.notes[i],order[i]);
          if(native_equivalent(source,partition.macros[candidate.phrase],phrase,relation)){
            phrase.reuse=std::move(relation);
            break;
          }
        }
        if(phrase.reuse)break;
      }
    }
    index[key].push_back({phrase.id,PhraseTransform::Identity,std::move(order)});
    index[mirror_key].push_back({phrase.id,PhraseTransform::Mirror,std::move(reflected)});
  }
}
}

PhrasePartition partition_phrases(const DesignSpec &input,const PhrasePartitionOptions &options){
  if(options.target_bars<2||options.target_bars%2||options.maximum_bars<options.target_bars||options.maximum_bars%2||options.partition_beam==0)throw std::invalid_argument("Phrase lengths must be positive multiples of two bars");
  PhrasePartition out;out.design=std::make_shared<const DesignSpec>(input);const auto &s=out.design->source();
  double first=INFINITY,finish=-INFINITY,last_onset=-INFINITY;
  for(const auto &o:s.objects)if(!o.auxiliary){first=std::min(first,o.time);finish=std::max(finish,o.end);last_onset=std::max(last_onset,o.time);}
  if(!std::isfinite(first))return out;
  MusicalGrid grid(s);
  for(const auto &t:s.ticks)finish=std::max(finish,t.time);
  std::vector<Candidate> best_candidates;PartitionState best;bool have_best=false;
  for(int phase=0;phase<2;++phase){
    const int begin_bar=phase+2*int(std::floor((grid.bars(first)-phase)/2));int end_bar=phase+2*int(std::ceil((grid.bars(finish)-phase)/2));
    while(std::floor(grid.clock(end_bar)+1e-7)<=last_onset)end_bar+=2;
    if(end_bar-begin_bar>16384)throw std::invalid_argument("Musical macro grid is too fine for bounded partitioning");
    const auto cells=std::size_t((end_bar-begin_bar)/2);std::vector<Candidate> candidates;std::vector<std::vector<std::size_t>> starts(cells);
    for(std::size_t cell=0;cell<cells;++cell)for(int length=2;length<=options.maximum_bars&&cell+length/2<=cells;length+=2){
      Candidate candidate;auto &m=candidate.macro;m.start_bar=double(begin_bar)+2*double(cell);m.bars=length;m.begin=std::floor(grid.clock(m.start_bar)+1e-7);m.end=std::floor(grid.clock(m.start_bar+length)+1e-7);
      for(std::size_t i=0;i<s.objects.size();++i){const auto &o=s.objects[i];if(o.auxiliary)continue;
        if(o.time>=m.begin&&o.time<m.end)m.notes.push_back(i);
        if(o.kind=="arc"||o.kind=="hold"){
          if(o.time<m.begin&&o.end>m.begin)m.incoming_carry.push_back(i);
          if(o.time<m.end&&o.end>m.end)m.outgoing_carry.push_back(i);
        }
      }
      for(std::size_t i=0;i<s.ticks.size();++i)if(s.ticks[i].time>=m.begin&&s.ticks[i].time<m.end)m.ticks.push_back(i);
      candidate.key=signature(s,m.notes,false,candidate.order);candidate.reflected=signature(s,m.notes,true,candidate.mirror_order);
      std::size_t evidence=0;for(const auto &proof:input.finger_grants().certificates)if(proof.at("minimumDistinctFingers").get<int>()>2&&proof.at("startMs").get<double>()<m.end&&proof.at("endMs").get<double>()>m.end)++evidence;
      const auto n=double(m.notes.size());candidate.cost=300+std::pow(n,1.3)+75*std::abs(length-options.target_bars)+50*m.outgoing_carry.size()+300*evidence+4*std::max(0.,n-double(options.preferred_note_limit));
      starts[cell].push_back(candidates.size());candidates.push_back(std::move(candidate));
    }
    std::vector<std::vector<PartitionState>> states(cells+1);states[0].push_back({});
    for(std::size_t cell=0;cell<cells;++cell){auto &current=states[cell];std::stable_sort(current.begin(),current.end(),[](auto &a,auto &b){return rank(a)<rank(b);});if(current.size()>options.partition_beam)current.resize(options.partition_beam);
      for(const auto &state:current)for(auto index:starts[cell]){const auto &candidate=candidates[index];auto next=state;
        if(!candidate.key.empty())if(auto found=next.mirror_templates.find(candidate.key);found!=next.mirror_templates.end())for(auto prior:found->second)if(mirror_clocks(s,candidates[prior].mirror_order,candidate.order)){next.reused_notes+=candidate.macro.notes.size();break;}
        if(!candidate.reflected.empty())next.mirror_templates[candidate.reflected].push_back(index);
        next.selected.push_back(index);next.cost+=candidate.cost;states[cell+candidate.macro.bars/2].push_back(std::move(next));
      }
      current.clear();current.shrink_to_fit();
    }
    auto &terminal=states.back();if(terminal.empty())continue;auto found=std::min_element(terminal.begin(),terminal.end(),[](auto &a,auto &b){return rank(a)<rank(b);});
    if(!have_best||rank(*found)<rank(best)){best=*found;best_candidates=std::move(candidates);have_best=true;}
  }
  if(!have_best)throw std::runtime_error("No bounded nonoverlapping musical macro partition");
  std::map<std::string,std::vector<std::pair<std::size_t,std::vector<std::size_t>>>> templates;
  std::vector<std::size_t> owners(s.objects.size(),std::numeric_limits<std::size_t>::max()),tick_owners(s.ticks.size(),std::numeric_limits<std::size_t>::max());
  for(auto index:best.selected){auto candidate=std::move(best_candidates[index]);auto &m=candidate.macro;m.id=out.macros.size();
    if(!candidate.key.empty())if(auto cached=templates.find(candidate.key);cached!=templates.end())for(const auto &[id,order]:cached->second)if(mirror_clocks(s,order,candidate.order,&m.mirror_clock_shift)){
      m.mirror_of=id;for(std::size_t i=0;i<candidate.order.size();++i)m.mirror_notes[order.at(i)]=candidate.order[i];break;
    }
    if(!candidate.reflected.empty())templates[candidate.reflected].push_back({m.id,candidate.mirror_order});
    for(auto note:m.notes){if(owners[note]!=std::numeric_limits<std::size_t>::max())throw std::logic_error("A Note belongs to two musical Macros");owners[note]=m.id;}
    for(auto tick:m.ticks){if(tick_owners[tick]!=std::numeric_limits<std::size_t>::max())throw std::logic_error("A Tick belongs to two musical execution domains");tick_owners[tick]=m.id;}
    out.macros.push_back(std::move(m));
  }
  for(std::size_t i=0;i<s.objects.size();++i)if(!s.objects[i].auxiliary&&owners[i]==std::numeric_limits<std::size_t>::max())throw std::logic_error("Musical partition omitted a Note");
  for(auto owner:tick_owners)if(owner==std::numeric_limits<std::size_t>::max())throw std::logic_error("Musical partition omitted a Tick");
  std::vector<PhraseMacro> compact;std::vector<std::size_t> remap(out.macros.size());
  int leading_bars=0;double leading_begin=0,leading_bar=0;std::size_t folded=0;
  for(auto &m:out.macros){
    const bool idle=m.notes.empty()&&m.ticks.empty()&&m.incoming_carry.empty()&&m.outgoing_carry.empty();
    if(idle){++folded;
      if(compact.empty()){if(!leading_bars){leading_begin=m.begin;leading_bar=m.start_bar;}leading_bars+=m.bars;remap[m.id]=0;}
      else {auto &prior=compact.back();prior.end=m.end;prior.bars+=m.bars;prior.outgoing_carry=m.outgoing_carry;remap[m.id]=prior.id;}
      continue;
    }
    remap[m.id]=compact.size();m.id=compact.size();
    if(leading_bars){m.begin=leading_begin;m.start_bar=leading_bar;m.bars+=leading_bars;leading_bars=0;}
    compact.push_back(std::move(m));
  }
  for(auto &m:compact)if(m.mirror_of)m.mirror_of=remap.at(*m.mirror_of);
  out.macros=std::move(compact);
  associate_closed_phrases(out);
  out.musical_grid={{"source","main-group AFF timing with declared beats"},{"nonpositiveTimingPoints",grid.nonpositive},{"nonpositivePolicy","pause planning bars; invert a terminal stop only beyond the last native duty; native game clocks unchanged"}};
  out.selection={{"targetBars",options.target_bars},{"allowedBarMultiple",2},{"nonuniform",true},{"partitionBeam",options.partition_beam},{"linkedMirrorNotes",best.reused_notes},{"foldedIdleDomains",folded},{"allNotesOwnedExactlyOnce",true},{"carryReferencesOwnNoNotes",true},{"boundaryFeasibilityCertified",false},{"signoffIssued",false}};
  return out;
}

json PhrasePartition::describe() const {
  json blocks=json::array();for(const auto &m:macros)blocks.push_back({{"id",m.id},{"startMs",m.begin},{"endMs",m.end},{"startBar",m.start_bar},{"bars",m.bars},
    {"ownedNotes",m.notes},{"ownedTicks",m.ticks},{"incomingCarry",m.incoming_carry},{"outgoingCarry",m.outgoing_carry},
    {"mirrorOf",m.mirror_of?json(*m.mirror_of):json(nullptr)},{"mirrorNoteBijection",m.mirror_notes},{"mirrorClockShiftMs",m.mirror_clock_shift},
    {"reuse",m.reuse?json{{"fromPhrase",m.reuse->source},{"transform",phrase_transform_name(m.reuse->transform)},
      {"clockShiftMs",m.reuse->shift},{"noteBijection",m.reuse->notes}}:json(nullptr)}});
  return {{"format","eda-phrase-partition/1"},{"macros",blocks},{"musicalGrid",musical_grid},{"selection",selection},{"executionSearchUsed",false}};
}
}
