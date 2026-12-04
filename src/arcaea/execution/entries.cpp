#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
using judgment::Point;
Point at(const json &c,double t){
  const auto &p=c.at("path");auto i=std::upper_bound(p.begin(),p.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
  if(i==p.begin())return p.front().at("point").get<Point>();
  if(i==p.end())return p.back().at("point").get<Point>();
  auto j=std::prev(i);double a=j->at("timeMs"),b=i->at("timeMs"),f=(t-a)/(b-a);
  auto x=j->at("point").get<Point>(),y=i->at("point").get<Point>();return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};
}
std::set<std::string> hits(const json &r){std::set<std::string> v;for(const auto &h:r.at("judgmentHits"))v.insert(h.at("judgment"));return v;}
std::set<std::string> risks(const json &r){std::set<std::string> v;if(red_repair_phase)return v;for(const auto &h:r.at("warnings"))if(h.at("rule")=="T002")v.insert(h.at("judgment"));return v;}
bool includes(const std::set<std::string> &a,const std::set<std::string> &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
struct Recipe {std::size_t index;double gap,up,down;std::string fresh;};
double continuous_lateness(const judgment::Source &s,const json &report){
  return continuous_judgment_lateness(s,report);
}
std::set<std::string> issue_signatures(const json &report){return stable_rule_keys(report);}
std::set<std::string> ambiguity_signatures(const json &report){return stable_event_keys(report.at("timelineAudit").at("ambiguities"));}
bool stationary_prefix_color_free(const judgment::Source &s,Point point,double lo,double hi){
  const double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
  double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction"),mx=rx*fraction,my=ry*fraction;
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];if(o.kind!="arc"&&!o.auxiliary)continue;
    auto timing=s.timings.find(o.group);if(timing==s.timings.end())timing=s.timings.find(0);bool nonpositive=false;
    if(timing!=s.timings.end())for(std::size_t k=0;k<timing->second.size();++k){const auto &t=timing->second[k];
      double a=k?t.time:-std::numeric_limits<double>::infinity(),b=k+1<timing->second.size()?timing->second[k+1].time:std::numeric_limits<double>::infinity();
      if(t.bpm<=0&&a<std::max(hi,o.end)&&b>std::min(lo,o.time))nonpositive=true;
    }
    std::function<bool(double,double,int)> separated=[&](double a,double b,int depth){
      auto x=s.target(o,a),y=s.target(o,b);Point low{std::min(x[0],y[0]),std::min(x[1],y[1])},high{std::max(x[0],y[0]),std::max(x[1],y[1])};
      // A nonmonotone/flat scroll inverse outside the Source interval may
      // select an earlier root. Its full geometry envelope is conservative.
      if(nonpositive&&(a<o.time||b>o.end)&&o.kind=="arc"){
        low={std::min(o.arc.x0,o.arc.x1),(1+4.5*std::min(o.arc.y0,o.arc.y1))/8.5};
        high={std::max(o.arc.x0,o.arc.x1),(1+4.5*std::max(o.arc.y0,o.arc.y1))/8.5};
      }
      double prefix_low_y=std::min(point[1]-my,sky),prefix_high_y=point[1]+my;
      if(point[0]+mx<low[0]-rx-eps||point[0]-mx>high[0]+rx+eps||prefix_high_y<low[1]-ry-eps||prefix_low_y>high[1]+ry+eps)return true;
      if(depth==0||b-a<.001)return false;
      double mid=(a+b)/2;return separated(a,mid,depth-1)&&separated(mid,b,depth-1);
    };
    // Full availability, including post-tail and noinput geometry, rather than
    // the nominal Source end. Monotone pieces are split at every timing edge.
    for(auto w:s.compute_windows(judgment::Tick{"",oi,lo,hi,0,{}})){
      std::vector<double> cuts{w[0],w[1]};for(double t:{o.time,o.end})if(t>w[0]&&t<w[1])cuts.push_back(t);
      if(timing!=s.timings.end())for(const auto &t:timing->second)if(t.time>w[0]&&t.time<w[1])cuts.push_back(t.time);
      std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());
      if(cuts.size()==1&&!separated(cuts[0],cuts[0],12))return false;
      for(std::size_t k=1;k<cuts.size();++k)if(!separated(cuts[k-1],cuts[k],12))return false;
    }
  }return true;
}
std::optional<Point> color_free_prefix_point(const judgment::Source &s,const judgment::Object &down,Point old,double lo,double hi){
  double f=judgment::definition("techniques").at("margin").at("spatialRadiusFraction"),mx=1.9/8.5*f,my=2.5/8.5*f;
  double half=down.kind=="tap"?.25:1.9/8.5*down.width;
  std::vector<Point> candidates{old,down.point};if(half>2*mx){auto left=down.point,right=down.point;left[0]-=half-2*mx;right[0]+=half-2*mx;candidates.push_back(left);candidates.push_back(right);}
  std::stable_sort(candidates.begin(),candidates.end(),[&](Point a,Point b){return compat::hypot(a[0]-old[0],a[1]-old[1])<compat::hypot(b[0]-old[0],b[1]-old[1]);});
  std::optional<Point> chosen;double nearest=std::numeric_limits<double>::infinity();bool tied=false;
  for(auto p:candidates){bool robust=true;for(double dx:{-mx,0.,mx})for(double dy:{-my,0.,my})if(!s.accepts(down,{p[0]+dx,p[1]+dy},lo))robust=false;
    if(!robust||!stationary_prefix_color_free(s,p,lo,hi))continue;
    double d=compat::hypot(p[0]-old[0],p[1]-old[1]);if(d<nearest-eps){chosen=p;nearest=d;tied=false;}else if(std::abs(d-nearest)<=eps&&p!=*chosen)tied=true;
  }return tied?std::optional<Point>{}:chosen;
}
json split(const json &input,const Recipe &r,double us,double ds){
  auto plan=input;const auto &c=input.at("contacts").at(r.index);auto prefix=c,suffix=c;double up=r.up+us,down=r.down+ds;
  json a=json::array(),b=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<up)a.push_back(k);
  a.push_back({{"timeMs",up},{"point",at(c,up)}});b.push_back({{"timeMs",down},{"point",at(c,down)}});
  for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>down)b.push_back(k);
  prefix["endMs"]=up;prefix["path"]=std::move(a);prefix["sources"]={c.at("pressSource")};prefix["method"]="retained-discrete-prefix";
  suffix["id"]=r.fresh;suffix["startMs"]=down;suffix["path"]=std::move(b);suffix["pressSource"]=nullptr;suffix["sources"]=json::array();suffix["method"]="deferred-continuous-entry";
  for(const auto &id:c.at("sources"))if(id!=c.at("pressSource"))suffix["sources"].push_back(id);
  plan["contacts"][r.index]=std::move(prefix);plan["contacts"].push_back(std::move(suffix));return plan;
}
json optimize_compact_carry(const judgment::Source &s,const json &input,const json &settings){
  const auto options=settings.at("shortCarry");auto best=input;double before_lateness=continuous_lateness(s,input.at("report"));json audit=json::array();
  auto finish=[&](const char *status,bool applied){
    best["entryOptimization"]={{"method","compact-carried-down-then-controller/1"},{"status",status},{"appliedSplits",applied?1:0},{"audit",audit},
      {"continuousLatenessBeforeSeconds",before_lateness},{"continuousLatenessAfterSeconds",continuous_lateness(s,best.at("report"))},
      {"latenessFormula","Sum max(0,actualHitMs-nominalJudgmentMs)/1000 over consumed Arc/Hold requirements; missing inputs remain a separate gate"},
      {"remainingIssues",best.at("report").at("issues")},{"globalOptimalityClaim",false},{"bAccepted",false},
      {"evidenceScope","One actual carried-down split, full Source and final-role nine independent endpoint replays; old structural clocks fixed, no arbitrary joint perturbation claim"}};
    return best;
  };
  if(!s.issues.empty())return finish("unsupported-source",false);
  if(input.value("entryOptimization",json::object()).value("appliedSplits",0)>0||input.value("pathLegalization",json::object()).value("appliedDetours",0)>0||input.value("handoffOptimization",json::object()).value("appliedHandoffs",0)>0){best["compactCarryAttempt"]={{"status","existing-structural-lineage-preserved"}};return best;}
  const auto &old=input.at("report");bool partial=old.at("status")!="valid"||!old.at("timelineAudit").at("ambiguities").empty();
  if(partial&&!options.value("allowUnresolvedParent",json::object()).value("enabled",false))return finish("requires-complete-unambiguous-parent",false);
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E004"||e.at("rule")=="E005")return finish("invalid-physical-path-or-finger-timeline",false);
  auto boundary=freeze_extra_boundary(s,input,options.value("allowUnresolvedParent",json::object()).value("enabled",false));
  if(!boundary.supported)return finish("extra-boundary-unresolved",false);
  std::map<std::string,std::string> kinds;std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects){kinds[o.id]=o.kind;objects[o.id]=&o;}
  std::map<std::string,std::vector<std::string>> actual_down;std::map<std::string,double> first;std::map<std::string,const judgment::Object*> first_object;std::set<std::string> ambiguous_first;
  for(const auto &h:old.at("judgmentHits")){std::string c=h.at("contact"),source=h.at("source");auto k=kinds.at(source);
    if(k=="tap"||k=="sky")actual_down[c].push_back(source);
    if(k=="arc"||k=="hold"){double t=h.at("timeMs");if(!first.count(c)||t<first[c]){first[c]=t;first_object[c]=objects.at(source);ambiguous_first.erase(c);}else if(t==first[c]&&first_object[c]!=objects.at(source))ambiguous_first.insert(c);}
  }
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  bool compact=options.value("compactTiming",json::object()).value("enabled",false),prefer_lateness=options.value("preferEarlierControl",json::object()).value("enabled",false);
  const bool two_hand=options.value("twoHandOverlap",json::object()).value("enabled",false);
  auto prepared=input;std::vector<Recipe> choices;
  for(std::size_t i=0;i<input.at("contacts").size();++i){const auto &c=input.at("contacts").at(i);std::string id=c.at("id");
    if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
    if(actual_down[id].size()!=1||!first.count(id)||ambiguous_first.count(id)||c.at("endMs").get<double>()<first[id]+phase+dwell+eps)continue;
    double start=c.at("startMs"),gap=first[id]-start;if(gap<=4*phase+dwell+eps||gap>=6*phase+3*dwell-eps)continue;
    prepared["contacts"][i]["pressSource"]=actual_down[id].front();
    std::string fresh=id+"-compact-control";while(std::any_of(input.at("contacts").begin(),input.at("contacts").end(),[&](const json &x){return x.at("id")==fresh;}))fresh+="-next";
    double down=first[id]-(compact?phase:2*phase+dwell),up=start+(compact?phase+dwell:2*phase+dwell);
    if(two_hand&&options.at("twoHandOverlap").value("sourceHeadEntry",json::object()).value("enabled",false))down=first_object.at(id)->time;
    if(two_hand)up=std::max(up,down+dwell);
    choices.push_back({i,gap,up,down,fresh});
  }
  // The same eligible contacts/order/budget are used by both timing cells.
  std::stable_sort(choices.begin(),choices.end(),[&](const auto &a,const auto &b){return input.at("contacts").at(a.index).at("startMs").template get<double>()<input.at("contacts").at(b.index).at("startMs").template get<double>();});
  auto make=[&](const Recipe &recipe,double us,double ds){
    auto p=split(prepared,recipe,us,ds);p.erase("compactCarryRegionBudgetExceeded");p.erase("compactCarryPrefixPlacementUnresolved");const auto &original=input.at("contacts").at(recipe.index);std::string id=original.at("id");const auto &o=*first_object.at(id);
    double down=recipe.down+ds,hit=first.at(id),join=hit+phase+dwell;json path=json::array({json{{"timeMs",down},{"point",s.target(o,down)}}});
    if(down<hit-eps)path.push_back({{"timeMs",hit},{"point",s.target(o,hit)}});
    path.push_back({{"timeMs",join},{"point",at(original,join)}});
    for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>join)path.push_back(k);
    p["contacts"].back()["path"]=std::move(path);p["contacts"].back()["method"]="source-derived-compact-controller-entry";
    if(two_hand){
      double a=original.at("startMs"),b=original.at("endMs");std::set<std::size_t> region{recipe.index};bool changed=true;
      while(changed){changed=false;for(std::size_t i=0;i<input.at("contacts").size();++i){const auto &c=input.at("contacts").at(i);
        if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
        double lo=c.at("startMs"),hi=c.at("endMs");if(lo<b-eps&&hi>a+eps&&region.insert(i).second){a=std::min(a,lo);b=std::max(b,hi);changed=true;}
      }if(region.size()>options.value("twoHandOverlap",json::object()).value("maximumRegionContacts",128u)){p["compactCarryRegionBudgetExceeded"]=true;return p;}}
      // Fixed full original busy component; actual replay, not this assignment,
      // decides whether the proposed two-hand calendar is admissible.
      for(auto i:region)if(i!=recipe.index){auto &c=p["contacts"][i];c["finger"]=c.at("finger")=="L.index"?"R.index":"L.index";}
      auto &prefix=p["contacts"][recipe.index];Point point=original.at("path").front().at("point");
      if(options.at("twoHandOverlap").value("prefixPlacement",json::object()).value("enabled",false)){
        auto selected=color_free_prefix_point(s,*objects.at(actual_down[id].front()),point,original.at("startMs"),recipe.up+phase);
        if(!selected){p["compactCarryPrefixPlacementUnresolved"]=true;return p;}point=*selected;
        p["compactPrefixPlacement"]={{"method","stationary-prefix-color-rectangle-separation/1"},{"point",point},{"intervalMs",{original.at("startMs"),recipe.up+phase}},
          {"spatialProbes",9},{"maximumSubdivisionDepth",12},{"fullSourceAvailability",true},{"auxiliaryGeometryIncluded",true},{"necessityClaim",false}};
      }
      prefix["path"]=json::array({json{{"timeMs",original.at("startMs")},{"point",point}},json{{"timeMs",recipe.up+us},{"point",point}}});prefix["method"]="stationary-down-with-opposite-controller";
      p["contacts"].back()["finger"]=original.at("finger")=="L.index"?"R.index":"L.index";
      json names=json::array();for(auto i:region)names.push_back(input.at("contacts").at(i).at("id"));
      p["compactCarryRegion"]={{"contacts",names},{"spanMs",{a,b}},{"outsideContactsPinned",true},{"prefixHandPinned",true},{"globalRoleSearchApplied",false}};
    }
    return p;
  };
  auto baseline=optimize_index_roles(s,input);best=baseline;best["measurements"]=demands(s,best);
  double work_budget=std::min(demands(s,input).at("cost").at("total").get<double>(),best.at("measurements").at("cost").at("total").get<double>())*judgment::definition("execution").at("cost").at("burdenBudget").get<double>();
  double base_tail=best.at("measurements").at("tail2s"),tail_limit=base_tail+judgment::definition("execution").at("cost").at("nearTieFraction").get<double>()*std::max(1.,base_tail);
  auto old_hits=hits(old),old_risks=risks(old),old_issues=issue_signatures(old),old_ambiguities=ambiguity_signatures(old);
  auto valid=[&](const json &p,const json &r,const Recipe &recipe,double up,const std::set<std::string> &required){
    if(!includes(hits(r),required)||r.at("issues").size()>old.at("issues").size()||!includes(old_issues,issue_signatures(r))||!includes(old_risks,risks(r))||!includes(old_ambiguities,ambiguity_signatures(r))||r.at("physicalContactPeak").get<int>()>old.at("physicalContactPeak").get<int>())return false;
    std::string prefix=input.at("contacts").at(recipe.index).at("id");
    for(const auto &e:r.at("timelineAudit").at("dye"))if(e.at("kind")=="cooldown-start"&&e.value("contact",std::string())==prefix&&std::abs(e.at("timeMs").get<double>()-up)<eps)return false;
    return preserves_extra_boundary(s,boundary,p,r);
  };
  int attempts=0;bool applied=false;
  for(const auto &recipe:choices){if(attempts++>=settings.value("maximumNominalProposals",2))break;
    auto candidate=make(recipe,0,0);if(candidate.value("compactCarryRegionBudgetExceeded",false)){audit.push_back({{"prefix",input.at("contacts").at(recipe.index).at("id")},{"status","region-search-budget-exhausted"}});continue;}
    if(candidate.value("compactCarryPrefixPlacementUnresolved",false)){audit.push_back({{"prefix",input.at("contacts").at(recipe.index).at("id")},{"status","prefix-color-clearance-unproven"}});continue;}
    candidate["report"]=check(s,candidate);if(!two_hand)candidate=optimize_index_roles(s,candidate);candidate["measurements"]=demands(s,candidate);
    auto nominal=hits(candidate.at("report"));double work=candidate.at("measurements").at("cost").at("total"),tail=candidate.at("measurements").at("tail2s"),lateness=continuous_lateness(s,candidate.at("report"));
    double old_work=best.at("measurements").at("cost").at("total"),old_lateness=continuous_lateness(s,best.at("report"));
    bool improvement=nominal.size()>hits(best.at("report")).size()||(prefer_lateness&&lateness<old_lateness-eps)||((!prefer_lateness||std::abs(lateness-old_lateness)<=eps)&&work<old_work-eps);
    if(two_hand&&nominal.size()==hits(best.at("report")).size()&&(!prefer_lateness||std::abs(lateness-old_lateness)<=eps)){
      double e=candidate.at("measurements").at("ergonomics").at("baseIndexSideExposureCoordinateSquaredSeconds"),old_e=best.at("measurements").at("ergonomics").at("baseIndexSideExposureCoordinateSquaredSeconds");
      improvement=e<old_e-eps||(std::abs(e-old_e)<=eps&&work<old_work-eps);
    }
    json witness={{"prefix",input.at("contacts").at(recipe.index).at("id")},{"suffix",recipe.fresh},{"actualDiscreteSource",actual_down[input.at("contacts").at(recipe.index).at("id")].front()},{"twoHandOverlap",two_hand},
      {"gapMs",recipe.gap},{"releaseMs",recipe.up},{"entryMs",recipe.down},{"W",work},{"fixedWorkBudget",work_budget},{"tail2s",tail},{"fixedTailLimit",tail_limit},{"continuousLatenessSeconds",lateness},{"phaseVariants",json::array()}};
    if(!improvement||work>work_budget+eps||tail>tail_limit+eps||!valid(candidate,candidate.at("report"),recipe,recipe.up,old_hits)){witness["status"]="nominal-or-objective-rejected";audit.push_back(std::move(witness));continue;}
    std::map<std::string,json> roles;for(const auto &c:candidate.at("contacts"))roles[c.at("id")]=c.at("finger");bool robust=true;
    for(double us:endpoint_shifts(phase)){OuterNominalReplay outer_probe(us!=0);if(!robust)break;for(double ds:endpoint_shifts(phase)){OuterNominalReplay outer_probe(ds!=0);
      auto variant=make(recipe,us,ds);for(auto &c:variant["contacts"])c["finger"]=roles.at(c.at("id"));auto r=check(s,variant);bool passed=valid(variant,r,recipe,recipe.up+us,nominal);
      witness["phaseVariants"].push_back({{"upShiftMs",us},{"entryShiftMs",ds},{"preservesActualLedgerAndBoundary",passed},{"hits",r.at("judgmentHits").size()},{"errors",r.at("counts").at("error")},{"risks",r.at("counts").at("risk")}});
      if(!passed){robust=false;break;}
    }}
    witness["status"]=robust?"replay-admissible":"final-role-phase-rejected";audit.push_back(std::move(witness));if(robust){best=std::move(candidate);applied=true;}
  }
  if(best.at("contacts")!=input.at("contacts"))best.erase("roleAlternativeClaims");
  auto result=finish(applied?"improved":"roles-baseline",applied);result["entryOptimization"]["nominalProposals"]=std::min(attempts,settings.value("maximumNominalProposals",2));
  result["entryOptimization"]["partialParentDiagnostic"]=partial;result["entryOptimization"]["frozenExtraBoundary"]=extra_boundary_audit(boundary);return result;
}
}
judgment::Point input_interior(const judgment::Object &o,judgment::Point target){
  const auto &margin=judgment::definition("techniques").at("margin");
  double multiplier=judgment::definition("execution").at("search").at("discretePlacement").at("interiorMarginMultiplier");
  double inset_x=1.9/8.5*margin.at("spatialRadiusFraction").get<double>()*multiplier,inset_y=2.5/8.5*margin.at("spatialRadiusFraction").get<double>()*multiplier;
  double radius=o.kind=="tap"?.25:1.9/8.5*o.width;
  target[0]=std::clamp(target[0],o.point[0]-radius+inset_x,o.point[0]+radius-inset_x);
  if(o.kind=="tap")target[1]=std::clamp(target[1],o.point[1],(1+4.5*.4)/8.5-inset_y);
  else target[1]=std::clamp(target[1],o.point[1]-2.5/8.5+inset_y,o.point[1]+2.5/8.5-inset_y);
  return target;
}
std::vector<judgment::Point> input_entry_points(const judgment::Object &o,judgment::Point original,judgment::Point target){
  auto projected=input_interior(o,target);std::vector<judgment::Point> out;
  for(double xf:{0.,.5,1.})for(double yf:{0.,1.}){
    judgment::Point q{original[0]+xf*(projected[0]-original[0]),original[1]+yf*(projected[1]-original[1])};
    auto near=[&](judgment::Point p){return std::hypot(q[0]-p[0],q[1]-p[1])<=1e-7;};
    if(!near(original)&&std::none_of(out.begin(),out.end(),near))out.push_back(q);
  }
  return out;
}
json optimize_deferred_entry(const judgment::Source &s,const json &input){
  const auto settings=judgment::definition("execution").at("search").value("entryOptimization",json::object());
  auto skip=[&](const char *reason){auto p=input;auto e=input.value("entryOptimization",json::object());
    if(e.empty())e={{"method","deferred-entry-then-index-roles/1"},{"status","skipped"},{"appliedSplits",0},{"globalOptimalityClaim",false}};
    e["lastAttemptStatus"]="skipped";e["skipReason"]=reason;p["entryOptimization"]=std::move(e);return p;};
  if(!settings.value("enabled",false))return skip("disabled-by-rule");
  if(settings.value("shortCarry",json::object()).value("enabled",false))return optimize_compact_carry(s,input,settings);
  if(input.value("pathLegalization",json::object()).value("appliedDetours",0)>0||input.value("handoffOptimization",json::object()).value("appliedHandoffs",0)>0)return skip("one-structural-phase-lineage-limit");
  if(input.value("entryOptimization",json::object()).value("appliedSplits",0)>0)return skip("one-split-lineage-limit");
  if(!s.issues.empty()||input.at("report").at("status")!="valid"||!input.at("report").at("timelineAudit").at("ambiguities").empty())return skip("requires-complete-unambiguous-parent");
  FrozenExtraBoundary boundary;
  for(const auto &c:input.at("contacts"))if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"){
    if(!settings.value("frozenCertifiedExtras",json::object()).value("enabled",false))return skip("whole-two-index-scope-only");
    boundary=freeze_extra_boundary(s,input);if(!boundary.supported)return skip("extra-finger-necessity-or-boundary-unresolved");break;
  }
  const auto &old=input.at("report");auto old_hits=hits(old),old_risks=risks(old);if(old_hits.size()!=s.ticks.size())return skip("incomplete-source-ledger");
  std::map<std::string,std::string> kinds;for(const auto &o:s.objects)kinds[o.id]=o.kind;
  std::map<std::string,double> first;
  for(const auto &h:old.at("judgmentHits"))if(kinds.at(h.at("source"))=="arc"||kinds.at(h.at("source"))=="hold"){
    std::string id=h.at("contact");double t=h.at("timeMs");if(!first.count(id)||t<first.at(id))first[id]=t;
  }
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  std::vector<Recipe> choices;
  for(std::size_t i=0;i<input.at("contacts").size();++i){const auto &c=input.at("contacts").at(i);std::string id=c.at("id");
    if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
    if(c.at("pressSource").is_null()||!first.count(id))continue;
    double gap=first.at(id)-c.at("startMs").get<double>();if(gap<6*phase+3*dwell-eps)continue;
    std::string fresh=id+"-deferred-entry";
    while(std::any_of(input.at("contacts").begin(),input.at("contacts").end(),[&](const json &x){return x.at("id")==fresh;}))fresh+="-next";
    choices.push_back({i,gap,c.at("startMs").get<double>()+2*phase+dwell,first.at(id)-2*phase-dwell,fresh});
  }
  std::stable_sort(choices.begin(),choices.end(),[](const Recipe &a,const Recipe &b){return a.gap!=b.gap?a.gap>b.gap:a.index>b.index;});
  auto baseline=optimize_index_roles(s,input),best=baseline;best["measurements"]=demands(s,best);
  double initial_work=demands(s,input).at("cost").at("total"),budget=initial_work*judgment::definition("execution").at("cost").at("burdenBudget").get<double>();
  double near=judgment::definition("execution").at("cost").at("nearTieFraction");json audit=json::array();int attempts=0;bool applied=false;
  auto valid=[&](const json &p,const json &r,const Recipe &recipe,double up){
    if(r.at("status")!="valid"||hits(r)!=old_hits||!includes(old_risks,risks(r))||!r.at("timelineAudit").at("ambiguities").empty()||r.at("physicalContactPeak").get<int>()>old.at("physicalContactPeak").get<int>())return false;
    std::string prefix=input.at("contacts").at(recipe.index).at("id");
    for(const auto &e:r.at("timelineAudit").at("dye"))if(e.at("kind")=="cooldown-start"&&e.value("contact",std::string())==prefix&&std::abs(e.at("timeMs").get<double>()-up)<eps)return false;
    return preserves_extra_boundary(s,boundary,p,r);
  };
  for(const auto &recipe:choices){
    if(attempts++>=settings.value("maximumNominalProposals",2))break;
    auto candidate=split(input,recipe,0,0);candidate["report"]=check(s,candidate);candidate=optimize_index_roles(s,candidate);candidate["measurements"]=demands(s,candidate);
    double work=candidate.at("measurements").at("cost").at("total"),tail=candidate.at("measurements").at("tail2s"),old_work=best.at("measurements").at("cost").at("total"),old_tail=best.at("measurements").at("tail2s"),tolerance=near*std::max(1.,old_tail);
    json witness={{"prefix",input.at("contacts").at(recipe.index).at("id")},{"suffix",recipe.fresh},{"gapMs",recipe.gap},{"releaseMs",recipe.up},{"entryMs",recipe.down},{"W",work},{"tail2s",tail},{"phaseVariants",json::array()}};
    bool improves=work<=budget+eps&&(tail<old_tail-tolerance||(std::abs(tail-old_tail)<=tolerance&&work<old_work-eps));
    if(!improves||!valid(candidate,candidate.at("report"),recipe,recipe.up)){witness["status"]="nominal-or-objective-rejected";audit.push_back(std::move(witness));continue;}
    std::map<std::string,json> roles;for(const auto &c:candidate.at("contacts"))roles[c.at("id")]=c.at("finger");bool robust=true;
    for(double us:endpoint_shifts(phase)){OuterNominalReplay outer_probe(us!=0);if(!robust)break;for(double ds:endpoint_shifts(phase)){OuterNominalReplay outer_probe(ds!=0);
      auto variant=split(input,recipe,us,ds);for(auto &c:variant["contacts"])c["finger"]=roles.at(c.at("id"));auto report=check(s,variant);bool passed=valid(variant,report,recipe,recipe.up+us);
      witness["phaseVariants"].push_back({{"upShiftMs",us},{"entryShiftMs",ds},{"valid",passed},{"hits",report.at("judgmentHits").size()},{"errors",report.at("counts").at("error")},{"risks",report.at("counts").at("risk")}});
      if(!passed){robust=false;break;}
    }}
    witness["status"]=robust?"replay-admissible":"final-role-phase-rejected";audit.push_back(std::move(witness));
    if(robust){best=std::move(candidate);applied=true;}
  }
  if(best.at("contacts")!=input.at("contacts"))best.erase("roleAlternativeClaims");
  best["entryOptimization"]={{"method","deferred-entry-then-index-roles/1"},{"status",applied?"improved":"roles-baseline"},{"appliedSplits",applied?1:0},{"initialW",initial_work},{"fixedWorkBudget",budget},{"baselineW",baseline.at("measurements").at("cost").at("total")},{"baselineTail2s",baseline.at("measurements").at("tail2s")},{"audit",audit},{"globalOptimalityClaim",false},{"evidenceScope","Historical search audit; later check independently replays current nominal contacts; this metadata never authorizes extra fingers or certifies necessity"}};if(boundary.hasExtras)best["entryOptimization"]["frozenExtraBoundary"]=extra_boundary_audit(boundary);return best;
}
}
