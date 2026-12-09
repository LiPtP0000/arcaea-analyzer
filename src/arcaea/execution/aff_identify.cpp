#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
constexpr double rx=1.9/8.5,ry=2.5/8.5,ground=(1+4.5*.4)/8.5;
bool supported_curve(const std::string &s){
  return s=="s"||s=="b"||s=="si"||s=="so"||s=="sisi"||s=="siso"||s=="sosi"||s=="soso";
}
json sources(const judgment::Source &s,const std::vector<std::size_t> &ids){
  json result=json::array();for(auto i:ids)result.push_back(s.objects[i].id);return result;
}
json bound(double x){return std::isfinite(x)?json(x):json(nullptr);}
}

std::optional<StationaryCover> stationary_cover(const judgment::Source &s,const std::vector<std::size_t> &members){
  const auto &config=judgment::definition("execution").at("search").at("affIdentification");
  if(!config.at("enabled").get<bool>()||members.size()>config.at("maximumCoverMembers").get<std::size_t>())return {};
  StationaryCover c;c.objects=members;
  std::sort(c.objects.begin(),c.objects.end());c.objects.erase(std::unique(c.objects.begin(),c.objects.end()),c.objects.end());
  if(c.objects.size()<2)return {};
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const double inset=1-fraction;
  c.low={-std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
  c.high={std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()};
  c.begin=-std::numeric_limits<double>::infinity();c.end=std::numeric_limits<double>::infinity();
  std::set<int> colors;std::vector<judgment::Point> holds;int obligations=0;
  for(auto i:c.objects){
    if(i>=s.objects.size())return {};
    const auto &o=s.objects[i];
    if(o.auxiliary||(o.kind!="hold"&&o.kind!="arc")||o.end<=o.time)return {};
    obligations+=!o.ticks.empty();c.begin=std::max(c.begin,o.time);c.end=std::min(c.end,o.end);
    if(o.kind=="hold"){
      c.low[0]=std::max(c.low[0],o.point[0]-.25*inset+eps);
      c.high[0]=std::min(c.high[0],o.point[0]+.25*inset-eps);
      c.high[1]=std::min(c.high[1],ground-ry*fraction-eps);holds.push_back(o.point);
    }else{
      if(!supported_curve(o.arc.curve))return {};
      colors.insert(int(o.arc.color));
      // Supported easing is monotone in each coordinate. Endpoint extrema
      // enclose the entire curve, including non-linear and zero-slope parts.
      const auto a=geometry::position(o.arc,o.time),b=geometry::position(o.arc,o.end);
      c.low[0]=std::max(c.low[0],std::max(a[0],b[0])-rx*inset+eps);
      c.high[0]=std::min(c.high[0],std::min(a[0],b[0])+rx*inset-eps);
      // Use a bounded subset of the sky-extension rule. Missing a candidate
      // here is unknown, never proof that no fixed/timed cover exists.
      c.low[1]=std::max(c.low[1],std::max(a[1],b[1])-ry*inset+eps);
      c.high[1]=std::min(c.high[1],std::min(a[1],b[1])+ry*inset-eps);
    }
  }
  if(obligations<2||c.begin>=c.end||c.low[0]>=c.high[0]||c.low[1]>=c.high[1])return {};
  c.mixed_colors=colors.size()>1;
  const double x=(c.low[0]+c.high[0])/2;
  const double y=!holds.empty()?std::clamp(0.,c.low[1],c.high[1]):(c.low[1]+c.high[1])/2;
  c.points.push_back({x,y});
  for(auto p:holds){
    const double q=std::clamp(p[0],c.low[0],c.high[0]);
    for(auto point:std::vector<judgment::Point>{{(x+q)/2,y},{q,y}})
      if(std::none_of(c.points.begin(),c.points.end(),[&](auto old){return std::abs(old[0]-point[0])<eps&&std::abs(old[1]-point[1])<eps;}))c.points.push_back(point);
  }
  return c;
}

std::map<std::size_t,ArcHoldCover> detect_arc_hold_covers(const judgment::Source &s){
  std::map<std::size_t,ArcHoldCover> result;
  if(!s.issues.empty())return result;
  std::vector<std::size_t> arcs;
  arcs.reserve(s.arc_objects.size());
  for(auto ai:s.arc_objects){
    const auto &arc=s.objects[ai];
    if(!arc.auxiliary&&arc.kind=="arc"&&!arc.ticks.empty()&&arc.end>arc.time)arcs.push_back(ai);
  }
  if(arcs.empty())return result;
  std::sort(arcs.begin(),arcs.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
  for(auto hi:s.hold_objects){
    const auto &hold=s.objects[hi];
    if(hold.auxiliary||hold.kind!="hold"||hold.ticks.empty()||hold.end<=hold.time)continue;
    std::vector<bool> tick_covered(hold.ticks.size(),false);
    std::vector<std::vector<std::size_t>> tick_arcs(hold.ticks.size());
    for(std::size_t k=0;k<hold.ticks.size();++k){
      const auto ti=hold.ticks[k];
      const auto windows=s.windows(s.ticks[ti]);
      if(windows.empty())continue;
      const double win_lo=windows.front()[0],win_hi=windows.back()[1];
      for(auto ai:arcs){
        const auto &arc=s.objects[ai];
        if(arc.time>win_hi)break;
        if(arc.end<win_lo)continue;
        bool hits_window=false;
        for(const auto &w:windows){
          const double lo=std::max(arc.time,w[0]),hi=std::min(arc.end,w[1]);
          if(lo>hi)continue;
          const int samples=hi>lo?8:0;
          for(int step=0;step<=samples;++step){
            const double t=samples>0?lo+(hi-lo)*double(step)/double(samples):lo;
            const auto point=geometry::position(arc.arc,t);
            if(s.accepts(hold,point,t)){hits_window=true;break;}
          }
          if(hits_window)break;
        }
        if(hits_window){
          tick_covered[k]=true;
          tick_arcs[k].push_back(ai);
        }
      }
    }
    // Hide the maximal covered suffix of Hold ticks (including full coverage).
    std::size_t suffix_begin=hold.ticks.size();
    while(suffix_begin>0&&tick_covered[suffix_begin-1])--suffix_begin;
    if(suffix_begin==hold.ticks.size())continue;
    ArcHoldCover cover;
    cover.hold=hi;
    cover.activation_time=hold.time;
    cover.activation_point=hold.point;
    cover.fully_covered=(suffix_begin==0);
    std::set<std::size_t> participating;
    for(std::size_t k=0;k<suffix_begin;++k)cover.kept_ticks.push_back(hold.ticks[k]);
    double horizon=hold.time;
    for(std::size_t k=suffix_begin;k<hold.ticks.size();++k){
      const auto ti=hold.ticks[k];
      cover.hidden_ticks.push_back(ti);
      horizon=std::max(horizon,s.ticks[ti].end);
      for(auto ai:tick_arcs[k])participating.insert(ai);
    }
    cover.verify_horizon=horizon;
    cover.arcs.assign(participating.begin(),participating.end());
    result.emplace(hi,std::move(cover));
  }
  return result;
}

json identify_aff_constraints(const judgment::Source &s,const json &certificates){
  const auto config=judgment::definition("execution").at("search").at("affIdentification");
  json cover_rows=json::array(),necessary=json::array(),ergonomic=json::array();
  json downs=json::array(),activations=json::array();
  for(const auto &o:s.objects){
    if(o.auxiliary)continue;
    if(o.kind=="tap"||o.kind=="sky"){
      json windows=json::array();for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))windows.push_back(w);
      downs.push_back({{"source",o.id},{"kind",o.kind},{"nominalTimeMs",o.time},{"windows",windows},
        {"freshPhysicalDownRequired",true},{"scoreWeight",o.score},{"zeroScoreStillRequired",o.score==0}});
    }
    if(o.kind=="hold")activations.push_back({{"source",o.id},{"nominalSpanMs",{o.time,o.end}},
      {"realDownInsidePresentBoxRequired",!o.ticks.empty()},{"sharedDownMayActivateMultipleHolds",true}});
  }
  std::vector<StationaryCover> covers;
  std::vector<std::size_t> continuous;
  const bool mirror=source_search_mirror(s);
  for(std::size_t i=0;i<s.objects.size();++i){const auto &o=s.objects[i];
    if(!o.auxiliary&&(o.kind=="hold"||o.kind=="arc")&&!o.ticks.empty()&&o.end>o.time)continuous.push_back(i);
  }
  std::stable_sort(continuous.begin(),continuous.end(),[&](auto a,auto b){return source_search_key(s.objects[a],mirror)<source_search_key(s.objects[b],mirror);});
  std::size_t checks=0;bool exhausted=false;
  std::set<std::vector<std::size_t>> seen;
  const auto max_checks=config.at("maximumPairChecks").get<std::size_t>(),max_candidates=config.at("maximumCoverCandidates").get<std::size_t>();
  auto consider=[&](const std::vector<std::size_t> &ids){
    if(checks>=max_checks||covers.size()>=max_candidates){exhausted=true;return;}
    ++checks;auto c=stationary_cover(s,ids);
    if(c&&seen.insert(c->objects).second)covers.push_back(std::move(*c));
  };
  if(config.at("enabled").get<bool>()&&s.issues.empty()){
    for(std::size_t i=0;i<continuous.size()&&!exhausted;++i)for(std::size_t j=i+1;j<continuous.size()&&!exhausted;++j){
      const auto &a=s.objects[continuous[i]],&b=s.objects[continuous[j]];
      if(b.time>=a.end)break;
      if(std::max(a.time,b.time)<std::min(a.end,b.end))consider({continuous[i],continuous[j]});
    }
    // Grow actual common intersections, rather than merging pairwise labels.
    for(std::size_t i=0;i<covers.size()&&!exhausted;++i){const auto c=covers[i];
      if(c.objects.size()>=config.at("maximumCoverMembers").get<std::size_t>())continue;
      for(auto oi:continuous){if(exhausted)break;
        if(std::find(c.objects.begin(),c.objects.end(),oi)!=c.objects.end())continue;
        const auto &o=s.objects[oi];if(o.time>=c.end||o.end<=c.begin)continue;
        auto ids=c.objects;ids.push_back(oi);std::sort(ids.begin(),ids.end());
        if(!seen.count(ids))consider(ids);
      }
    }
  }
  for(const auto &c:covers){json holds=json::array();for(auto i:c.objects)if(s.objects[i].kind=="hold")holds.push_back(s.objects[i].id);
    cover_rows.push_back({{"id","cover-"+std::to_string(cover_rows.size())},{"sources",sources(s,c.objects)},
      {"overlapSpanMs",{c.begin,c.end}},{"region",{{"x",{bound(c.low[0]),bound(c.high[0])}},{"y",{bound(c.low[1]),bound(c.high[1])}}}},
      {"points",c.points},{"method","whole-authored-path-inset-intersection/1"},{"fixedPointWitness",true},
      {"mixedColors",c.mixed_colors},{"automaticSingleContactCandidate",!c.mixed_colors},
      {"holdActivationSources",holds},{"executionAdmissionPending",true},{"e007Exempt",false}});
  }
  for(const auto &proof:certificates){
    if(proof.value("minimumDistinctFingers",0)<3)continue;
    const auto basis=proof.value("basis",std::string());
    json row={{"certificate",proof.at("id")},{"kind",proof.at("kind")},{"basis",basis},
      {"spanMs",{proof.at("startMs"),proof.at("endMs")}},{"sources",proof.at("sources")},
      {"minimumDistinctFingers",proof.at("minimumDistinctFingers")},{"downSources",proof.value("downSources",json::array())},
      {"explicitInvocationRequired",proof.value("requiresExplicitInvocation",false)},
      {"e007Exempt",false},
      {"scope","Registered family/packet only; not mandatory occupancy at every instant"}};
    if(basis=="necessary"){
      row["necessaryWithinRegisteredFamily"]=true;necessary.push_back(row);
    }else if(basis=="ergonomic"){
      row["proposedFingerCount"]=row.at("minimumDistinctFingers");row.erase("minimumDistinctFingers");
      row["lowerBoundClaim"]=false;ergonomic.push_back(row);
    }
  }
  json coupled=json::array();
  for(const auto &cover:cover_rows){json overlap=json::array();const auto span=cover.at("overlapSpanMs");
    for(const auto *rows:{&necessary,&ergonomic})for(const auto &m:*rows){const auto p=m.at("spanMs");
      if(p[0].get<double>()<=span[1].get<double>()&&p[1].get<double>()>=span[0].get<double>())overlap.push_back(m.at("certificate"));
    }
    if(!overlap.empty())coupled.push_back({{"cover",cover.at("id")},{"multiFingerEvidence",overlap},{"independentChunkCompositionAllowed",false}});
  }
  return {{"format","aff-constraint-identification/1"},{"input","AFF and J/E/T rules only"},
    {"status",!s.issues.empty()?"unsupported":!config.at("enabled").get<bool>()?"disabled":exhausted?"bounded-incomplete":"complete-bounded-pass"},
    {"sharedCoverCandidates",cover_rows},{"necessaryMultiFingerEvidence",necessary},{"ergonomicMultiFingerOptions",ergonomic},
    {"freshDownObligations",downs},{"holdActivationObligations",activations},
    {"coupledCandidates",coupled},{"issues",s.issues},{"continuousObjects",continuous.size()},
    {"work",{{"checks",checks},{"maximumChecks",max_checks},{"maximumCandidates",max_candidates},
      {"maximumCoverMembers",config.at("maximumCoverMembers")},{"budgetExhausted",exhausted}}},
    {"globalMinimumContacts",nullptr},{"missingCoverMeansImpossible",false},{"allTimingAlternativesEnumerated",false},
    {"notEnumerated",{"window-retimed covers","low-motion shared paths","larger source sets","unbounded sky extensions"}},
    {"executionPlanRead",false},{"labelsRead",false},{"e007ExemptionsCreated",false},
    {"admission","Keep all real downs, Hold activation, Source windows, dye, cooldown, physical capacity, hand geometry and full independent replay"}};
}
}
