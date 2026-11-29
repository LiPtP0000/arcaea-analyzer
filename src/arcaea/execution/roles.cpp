#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <limits>
#include <numeric>
#include <optional>
#include <set>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
struct Episode {std::size_t original;int owner;double start,end,travel;judgment::Point entry,exit;std::array<double,2> side;};
struct Choice {int component;bool flip;std::shared_ptr<Choice> previous;};
struct State {std::array<int,2> last{-1,-1};double work=0,side=0;int changes=0,crossed=0,entry_crossings=0;ColorRoleScore color;std::map<int,int> last_color_hand;std::shared_ptr<Choice> trace;};
double distance(judgment::Point p,judgment::Point q){return compat::hypot(p[0]-q[0],p[1]-q[1]);}
bool index_contact(const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";}
judgment::Point position(const json &c,double t){
  const auto &path=c.at("path");auto k=std::upper_bound(path.begin(),path.end(),t,[](double t,const json &p){return t<p.at("timeMs").get<double>();});
  if(k==path.begin())return k->at("point").get<judgment::Point>();
  if(k==path.end())return path.back().at("point").get<judgment::Point>();
  auto a=std::prev(k);double u=(t-a->at("timeMs").get<double>())/(k->at("timeMs").get<double>()-a->at("timeMs").get<double>());
  auto p=a->at("point").get<judgment::Point>(),q=k->at("point").get<judgment::Point>();return {p[0]+u*(q[0]-p[0]),p[1]+u*(q[1]-p[1])};
}
struct HandGeometry {double coordination=0,exposure=0,peak=0;};
// Integrate simultaneous same-hand finger pairs over their actual paths.
// No anthropometric cap: these are non-regression measures, not game laws.
HandGeometry hand_geometry(const json &plan){
  std::vector<const json*> contacts;for(const auto &c:plan.at("contacts"))contacts.push_back(&c);
  std::stable_sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  std::vector<const json*> active;HandGeometry out;
  for(auto c:contacts){double start=c->at("startMs");active.erase(std::remove_if(active.begin(),active.end(),[&](auto a){return a->at("endMs").template get<double>()<=start;}),active.end());
    for(auto a:active){if(a->at("finger").template get<std::string>()[0]!=c->at("finger").template get<std::string>()[0])continue;
      double end=std::min(a->at("endMs").template get<double>(),c->at("endMs").template get<double>());if(end<=start)continue;
      out.coordination+=(end-start)/1000.;std::vector<double> knots{start,end};
      for(auto p:{a,c})for(const auto &k:p->at("path")){double t=k.at("timeMs");if(t>start&&t<end)knots.push_back(t);}
      std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
      judgment::Point previous{};double previous_time=start;
      for(std::size_t i=0;i<knots.size();++i){double t=knots[i];auto x=position(*a,t),y=position(*c,t);judgment::Point d{x[0]-y[0],x[1]-y[1]};double square=d[0]*d[0]+d[1]*d[1];out.peak=std::max(out.peak,std::sqrt(square));
        if(i)out.exposure+=(t-previous_time)/3000.*(previous[0]*previous[0]+previous[1]*previous[1]+previous[0]*d[0]+previous[1]*d[1]+square);
        previous=d;previous_time=t;
      }
    }active.push_back(c);
  }return out;
}
json geometry_json(const HandGeometry &g){return {{"sameHandPairSeconds",g.coordination},{"squaredSpanCoordinateSeconds",g.exposure},{"peakSpanCoordinates",g.peak}};}
json extra_consumption(const json &report,const std::set<std::string> &extras){json out=json::array();for(const auto &h:report.at("judgmentHits"))if(extras.count(h.at("contact")))out.push_back(h);return out;}
json extra_dye_events(const json &report,const std::set<std::string> &extras){json out=json::array();for(const auto &e:report.at("timelineAudit").at("dye"))if(e.contains("contact")&&extras.count(e.at("contact")))out.push_back(e);return out;}
double positive_square_integral(double a,double b,double dt){
  if(a<=0&&b<=0)return 0;
  if(a>=0&&b>=0)return dt*(a*a+a*b+b*b)/3;
  // The midline root divides one linear segment into positive/negative parts.
  if(a>0)return dt*a/(a-b)*a*a/3;
  return dt*b/(b-a)*b*b/3;
}
double side_exposure(const json &c,int hand,double midline){double value=0;const auto &path=c.at("path");
  for(std::size_t k=1;k<path.size();++k){double a=path[k-1].at("point").at(0).get<double>()-midline,b=path[k].at("point").at(0).get<double>()-midline;
    value+=positive_square_integral(hand==0?a:-a,hand==0?b:-b,(path[k].at("timeMs").get<double>()-path[k-1].at("timeMs").get<double>())/1000.);
  }return value;
}
double crossing_exposure(const json &plan,double *measured_seconds=nullptr){
  if(measured_seconds)*measured_seconds=0;
  std::array<std::vector<const json*>,2> contacts;
  for(const auto &c:plan.at("contacts"))if(index_contact(c))contacts[c.at("finger")=="L.index"?0:1].push_back(&c);
  for(auto &cs:contacts)std::stable_sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  if(contacts[0].empty()||contacts[1].empty())return 0;
  std::array<json,2> tracks{json{{"path",json::array()}},json{{"path",json::array()}}};
  for(int hand=0;hand<2;++hand)for(auto c:contacts[hand])for(const auto &k:c->at("path"))tracks[hand]["path"].push_back(k);
  double start=std::max(contacts[0].front()->at("startMs").get<double>(),contacts[1].front()->at("startMs").get<double>());
  double end=std::min(contacts[0].back()->at("endMs").get<double>(),contacts[1].back()->at("endMs").get<double>());
  if(start>=end)return 0;if(measured_seconds)*measured_seconds=(end-start)/1000.;std::vector<double> knots{start,end};
  for(const auto &track:tracks)for(const auto &k:track.at("path")){double t=k.at("timeMs");if(t>start&&t<end)knots.push_back(t);}
  std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end()),knots.end());double value=0,a=0,previous=start;
  for(std::size_t i=0;i<knots.size();++i){double t=knots[i],b=position(tracks[0],t)[0]-position(tracks[1],t)[0];if(i)value+=positive_square_integral(a,b,(t-previous)/1000.);a=b;previous=t;}
  return value;
}
}
std::optional<double> feasible_role_tail_minimum(const std::vector<std::pair<double,double>> &work_tail,double budget){
  std::optional<double> result;
  for(auto [work,tail]:work_tail)if(work<=budget+eps&&(!result||tail<*result))result=tail;
  return result;
}
json execution_ergonomics(const json &plan){
  const double midline=judgment::definition("execution").at("cost").at("handMidlineX");
  double side=0,travel=0,moving=0,speed=0;bool timed=true;
  for(const auto &c:plan.at("contacts")){
    if(index_contact(c))side+=side_exposure(c,c.at("finger")=="L.index"?0:1,midline);
    const auto &path=c.at("path");for(std::size_t k=1;k<path.size();++k){double d=distance(path[k-1].at("point").get<judgment::Point>(),path[k].at("point").get<judgment::Point>()),dt=(path[k].at("timeMs").get<double>()-path[k-1].at("timeMs").get<double>())/1000.;travel+=d;
      if(d>eps){if(dt>0){moving+=dt;speed=std::max(speed,d/dt);}else timed=false;}
    }
  }
  // Malformed plans retain their E002/E003/E005 diagnostics. Do not attempt
  // geometric interpolation through invalid zero-time or empty paths.
  bool valid_paths=true;
  if(plan.contains("report"))for(const auto &e:plan.at("report").at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E005")valid_paths=false;
  double transfer_distance=0,transfer_seconds=0,transfer_speed=0;bool timed_transfers=true;
  std::map<std::string,std::vector<const json*>> by_finger;for(const auto &c:plan.at("contacts"))by_finger[c.at("finger")].push_back(&c);
  for(auto &[finger,cs]:by_finger){std::stable_sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
    for(std::size_t i=1;i<cs.size();++i){if(cs[i-1]->at("path").empty()||cs[i]->at("path").empty())continue;double d=distance(cs[i-1]->at("path").back().at("point").get<judgment::Point>(),cs[i]->at("path").front().at("point").get<judgment::Point>()),dt=(cs[i]->at("startMs").template get<double>()-cs[i-1]->at("endMs").template get<double>())/1000.;transfer_distance+=d;transfer_seconds+=std::max(0.,dt);if(d>eps){if(dt>0)transfer_speed=std::max(transfer_speed,d/dt);else timed_transfers=false;}}
  }
  double crossing_seconds=0,crossing=valid_paths?crossing_exposure(plan,&crossing_seconds):0;
  auto result=json{{"format","execution-ergonomics/1"},{"baseIndexSideExposureCoordinateSquaredSeconds",side},{"contactTravelCoordinates",travel},{"inContactMotionSeconds",moving},{"peakInContactSpeedCoordinatesPerSecond",timed?json(speed):json(nullptr)},{"contactMotion",measure_contact_motion(plan)},{"sameHandGeometry",valid_paths?geometry_json(hand_geometry(plan)):json(nullptr)},
    {"estimatedIndexCrossingCoordinateSquaredSeconds",valid_paths?json(crossing):json(nullptr)},{"estimatedIndexCrossingMeasuredEnvelopeSeconds",valid_paths?json(crossing_seconds):json(nullptr)},
    {"freeTransferDistanceCoordinates",transfer_distance},{"availableTransferSeconds",transfer_seconds},{"estimatedPeakTransferSpeedCoordinatesPerSecond",timed_transfers?json(transfer_speed):json(nullptr)},
    {"airMotionModel","Linear interpolation from actual release to next entry; crossing measured only within both observed hand envelopes; not a physical input or legality witness"},
    {"units","Analyzer coordinates and seconds; path segment speed=distance/dt; side exposure=integral positive signed midline distance squared dt"},{"legalityThreshold",nullptr}};
  return result;
}
FrozenExtraBoundary freeze_extra_boundary(const judgment::Source &s,const json &input,bool allow_unresolved_diagnostic){
  FrozenExtraBoundary b;
  for(const auto &c:input.at("contacts"))if(!index_contact(c)){b.hasExtras=true;b.ids.insert(c.at("id"));b.contacts[c.at("id").get<std::string>()]=c;}
  if(!b.hasExtras)return b;
  if(!s.issues.empty()){b.supported=false;return b;}
  auto checked=input;checked["report"]=check(s,input);const auto &report=checked.at("report");
  for(const auto &e:report.at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E004"||e.at("rule")=="E005"){b.supported=false;return b;}
  b.necessity=finger_necessity(s);b.policy=finger_policy(s,checked,b.necessity);b.supported=b.policy.at("fingerScopeSupported");
  if(!b.supported&&allow_unresolved_diagnostic&&!b.policy.at("accepted").get<bool>()){b.diagnosticOnly=true;b.supported=true;}
  if(!b.supported)return b;
  b.consumption=extra_consumption(report,b.ids);
  for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))if(b.ids.count(p.at("contact")))b.physicalConsumption.push_back(p);
  b.dye=extra_dye_events(report,b.ids);b.geometry=geometry_json(hand_geometry(checked));return b;
}
// These ledgers identify actual events by their complete row, not by their
// position in a contacts vector. Sorting retains multiplicity and every field.
bool same_boundary_rows(json a,json b){
  auto less=[](const json &x,const json &y){return x.dump()<y.dump();};
  std::sort(a.begin(),a.end(),less);std::sort(b.begin(),b.end(),less);return a==b;
}
// Segment summaries describe all base contacts as well as extras. They are
// exported diagnostics; frozen-extra admission compares the unchanged policy
// fields and the separate exact extra-contact/input/dye/geometry ledgers.
bool same_admission_policy(json a,json b){a.erase("multiFingerSegments");b.erase("multiFingerSegments");return a==b;}
bool preserves_extra_boundary(const judgment::Source &s,const FrozenExtraBoundary &b,const json &plan,const json &report,bool require_nonincreasing_geometry){
  if(!b.hasExtras)return true;if(!b.supported)return false;
  for(const auto &e:report.at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E004"||e.at("rule")=="E005")return false;
  json contacts=json::object();for(const auto &c:plan.at("contacts"))if(!index_contact(c))contacts[c.at("id").get<std::string>()]=c;
  if(contacts!=b.contacts||!same_boundary_rows(extra_consumption(report,b.ids),b.consumption)||extra_dye_events(report,b.ids)!=b.dye)return false;
  json physical=json::array();for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))if(b.ids.count(p.at("contact")))physical.push_back(p);
  if(!same_boundary_rows(physical,b.physicalConsumption))return false;
  auto checked=plan;checked["report"]=report;auto policy=finger_policy(s,checked,b.necessity);
  if(b.diagnosticOnly){if(!same_admission_policy(policy,b.policy))return false;}
  else if(!policy.at("fingerScopeSupported").get<bool>()||!same_boundary_rows(policy.at("extraEpisodes"),b.policy.at("extraEpisodes")))return false;
  if(require_nonincreasing_geometry){const auto g=geometry_json(hand_geometry(checked));for(auto it=g.begin();it!=g.end();++it)if(it.value().get<double>()>b.geometry.at(it.key()).get<double>()+eps)return false;}
  return true;
}
json extra_boundary_comparison(const judgment::Source &s,const FrozenExtraBoundary &b,const json &plan,const json &report){
  if(!b.hasExtras)return {{"hasExtras",false}};
  json contacts=json::object(),physical=json::array();
  for(const auto &c:plan.at("contacts"))if(!index_contact(c))contacts[c.at("id").get<std::string>()]=c;
  for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))if(b.ids.count(p.at("contact")))physical.push_back(p);
  auto checked=plan;checked["report"]=report;auto policy=finger_policy(s,checked,b.necessity);
  json result={{"contacts",contacts==b.contacts},{"consumption",same_boundary_rows(extra_consumption(report,b.ids),b.consumption)},{"physical",same_boundary_rows(physical,b.physicalConsumption)},{"dye",extra_dye_events(report,b.ids)==b.dye},{"policy",same_admission_policy(policy,b.policy)},{"scope",policy.at("fingerScopeSupported")},{"extraEpisodes",same_boundary_rows(policy.at("extraEpisodes"),b.policy.at("extraEpisodes"))}};
  if(!result.at("extraEpisodes").get<bool>()){result["episodesBefore"]=b.policy.at("extraEpisodes");result["episodesAfter"]=policy.at("extraEpisodes");}
  return result;
}
json extra_boundary_audit(const FrozenExtraBoundary &b){return {{"method",b.diagnosticOnly?"unresolved-extra-frozen-diagnostic-boundary/3":"source-certified-frozen-extra-boundary/3"},{"diagnosticOnly",b.diagnosticOnly},{"contacts",b.ids},{"actualConsumption",b.consumption},{"actualPhysicalConsumptions",b.physicalConsumption},{"actualDyeEvents",b.dye},{"extraEpisodes",b.policy.value("extraEpisodes",json::array())},{"geometryBefore",b.geometry},{"variantPolicy","Every final-role endpoint replay preserves contacts,actual consumption and all extra acquisition/gray/protection/cooldown events; rechecks Source applicability/quota and nonincreasing same-hand pair time/span exposure/peak. Diagnostic policy stays exactly equal and unaccepted."},{"historicalSearchEvidenceOnly",true}};}
json optimize_index_roles(const judgment::Source &s,const json &input){
  const auto settings=judgment::definition("execution").at("search").value("roleOptimization",json::object());
  auto original=input;auto skip=[&](const char *reason){original["roleOptimization"]={{"method","common-idle-role-beam/1"},{"status","skipped"},{"reason",reason}};return original;};
  if(!settings.value("enabled",true))return skip("disabled-by-rule");
  if(!s.issues.empty())return skip("unsupported-source");
  const bool orientation=settings.value("globalOrientation",json::object()).value("enabled",false);
  const bool sustained=orientation&&settings.value("globalOrientation",json::object()).value("sustainedPosture",json::object()).value("enabled",false);
  const bool color_requested=orientation&&settings.value("globalOrientation",json::object()).value("colorContinuity",json::object()).value("enabled",false);
  const bool air_orientation=orientation&&settings.value("globalOrientation",json::object()).value("airCrossing",json::object()).value("enabled",false);
  const bool anchor_first=settings.value("anchorFirstComponent",true)&&!orientation;
  const double midline_x=judgment::definition("execution").at("cost").at("handMidlineX");
  std::set<std::string> extras;for(const auto &c:input.at("contacts"))if(!index_contact(c))extras.insert(c.at("id"));
  const bool frozen_extras=!extras.empty();const auto frozen=settings.value("frozenCertifiedExtras",json::object());
  std::optional<Necessity> necessity;json original_policy,consumption;HandGeometry initial_geometry;bool diagnostic_extra=false;
  if(frozen_extras){
    if(!frozen.value("enabled",false))return skip("extra-finger-scope-is-preserved");
    necessity=finger_necessity(s);original_policy=finger_policy(s,input,*necessity);
    if(!original_policy.at("fingerScopeSupported").get<bool>()){
      if(!frozen.value("diagnosticOnly",json::object()).value("enabled",false))return skip("extra-finger-necessity-unresolved");
      if(original_policy.at("accepted").get<bool>())return skip("inconsistent-fresh-extra-policy");
      diagnostic_extra=true;
    }
    consumption=extra_consumption(input.at("report"),extras);
  }
  for(const auto &e:input.at("report").at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E004"||e.at("rule")=="E005")return skip("invalid-physical-path-or-finger-timeline");
  if(input.at("contacts").empty())return skip("empty-plan");
  const auto observed_color_model=color_requested?color_role_model(s,input,input.at("report")):ColorRoleModel{};
  const bool color_continuity=color_requested&&!observed_color_model.preferred.empty();
  const auto color_model=color_continuity?observed_color_model:ColorRoleModel{};
  if(frozen_extras)initial_geometry=hand_geometry(input);
  auto geometry_allowed=[&](const json &p){if(!frozen_extras)return true;auto g=hand_geometry(p);return g.coordination<=initial_geometry.coordination+eps&&g.exposure<=initial_geometry.exposure+eps&&g.peak<=initial_geometry.peak+eps;};
  std::vector<Episode> episodes;
  for(std::size_t i=0;i<input.at("contacts").size();++i){const auto &c=input.at("contacts").at(i);if(!index_contact(c))continue;const auto &path=c.at("path");double travel=0;
    for(std::size_t k=1;k<path.size();++k)travel+=distance(path[k-1].at("point").get<judgment::Point>(),path[k].at("point").get<judgment::Point>());
    episodes.push_back({i,c.at("finger")=="L.index"?0:1,c.at("startMs"),c.at("endMs"),travel,path.front().at("point").get<judgment::Point>(),path.back().at("point").get<judgment::Point>(),{side_exposure(c,0,midline_x),side_exposure(c,1,midline_x)}});
  }
  if(episodes.empty())return skip("no-base-index-episodes");
  auto total_side=[&](const json &p){double value=0;for(const auto &e:episodes)value+=e.side[p.at("contacts").at(e.original).at("finger")=="L.index"?0:1];return value;};
  auto entry_crossing=[&](const Episode &e,int owner,int previous_other){if(previous_other<0)return 0;const auto &other=episodes[std::size_t(previous_other)];auto p=e.start<other.end?position(input.at("contacts").at(other.original),e.start):other.exit;
    return (owner==0?e.entry[0]>p[0]+eps:p[0]>e.entry[0]+eps)?1:0;};
  std::stable_sort(episodes.begin(),episodes.end(),[](const auto &a,const auto &b){return a.start<b.start;});
  std::vector<bool> cuts(episodes.size(),false);double end=-1e30;
  std::map<std::string,std::size_t> contact_position;
  for(std::size_t i=0;i<episodes.size();++i){end=std::max(end,episodes[i].end);
    cuts[i]=i+1<episodes.size()&&end<episodes[i+1].start-eps;
    contact_position[input.at("contacts").at(episodes[i].original).at("id")]=i;
  }
  // No-roll packets remain one component even when Pure-window timing leaves
  // a small physical gap. Closure includes chains of adjacent nominal times.
  std::map<std::string,std::size_t> source_index;for(std::size_t i=0;i<s.objects.size();++i)source_index[s.objects[i].id]=i;
  std::vector<std::pair<double,std::size_t>> downs;
  for(const auto &h:input.at("report").at("judgmentHits")){const auto &o=s.objects[source_index.at(h.at("source"))];
    if((o.kind=="tap"||o.kind=="sky")&&contact_position.count(h.at("contact")))downs.push_back({o.time,contact_position.at(h.at("contact"))});
  }
  std::sort(downs.begin(),downs.end());double packet=judgment::definition("techniques").at("taxonomy").at("packetMs");
  for(std::size_t i=1;i<downs.size();++i)if(downs[i].first-downs[i-1].first<=packet){
    auto a=std::min(downs[i].second,downs[i-1].second),b=std::max(downs[i].second,downs[i-1].second);
    for(auto k=a;k<b;++k)cuts[k]=false;
  }
  std::vector<std::vector<std::size_t>> components(1);
  for(std::size_t i=0;i<episodes.size();++i){components.back().push_back(i);if(cuts[i])components.emplace_back();}
  std::vector<std::size_t> component_of(episodes.size());
  for(std::size_t ci=0;ci<components.size();++ci)for(auto ei:components[ci])component_of[ei]=ci;
  std::vector<std::vector<const ColorRoleEvent*>> component_colors(components.size());
  for(const auto &e:color_model.events)component_colors[component_of[contact_position.at(e.contact)]].push_back(&e);
  auto color_score_owners=[&](const std::vector<int> &owners){return color_model.score([&](const std::string &id){return owners[contact_position.at(id)];});};
  std::vector<std::array<int,2>> crossed(components.size(),{0,0});
  for(std::size_t i=0;i<downs.size();){std::size_t end=i+1;while(end<downs.size()&&downs[end].first<=downs[i].first+packet)++end;
    for(auto a=i;a<end;++a)for(auto b=a+1;b<end;++b){const auto &x=episodes[downs[a].second],&y=episodes[downs[b].second];
      if(x.owner==y.owner)continue;
      for(int flip=0;flip<2;++flip){double left=(x.owner^flip)==0?x.entry[0]:y.entry[0],right=(x.owner^flip)==1?x.entry[0]:y.entry[0];
        if(left>right+eps)++crossed[component_of[downs[a].second]][flip];
      }
    }i=end;
  }
  bool posture_ties=settings.value("preferUncrossedChords",false);
  const auto &cost=judgment::definition("execution").at("cost");
  double reference=cost.at("repeatReferenceSeconds"),minimum=cost.at("minimumTransferSeconds"),offset=cost.at("movementTimeOffsetSeconds");
  double moving_repeat_weight=cost.value("movingRepeatWeight",0.),moving_repeat_deadzone=cost.value("movingRepeatDeadzone",0.);
  double reach=cost.at("entryReachWeight"),midline=cost.at("handMidlineX");
  auto work=[&](const Episode &e,int owner,int last){
    const Episode *before=last<0?nullptr:&episodes[std::size_t(last)];
    double dt=(e.start-(before?before->start:-1e9))/1000.;
    double r=std::pow(reference/std::max(minimum,dt),2.);
    double value=1+e.travel+profile_repeat(r,dt);
    if(before){
      double dist=distance(before->exit,e.entry);
      value+=profile_moving_repeat(moving_repeat_weight*std::max(0.,r-1.)*std::max(0.,dist-moving_repeat_deadzone));
      value+=dist/std::sqrt(std::max(minimum,(e.start-before->end)/1000)+offset);
    }
    value+=reach*std::pow(std::max(0.,(owner==0?1.:-1.)*(e.entry[0]-midline)),2.);return value;
  };
  int width=std::clamp(settings.value("beamWidth",32),2,64),per_pair=std::clamp(settings.value("perLastPair",2),1,4);
  std::vector<State> beam(1);std::size_t searched=0;
  for(std::size_t ci=0;ci<components.size();++ci){std::vector<State> next;
    for(const auto &state:beam)for(bool flip:{false,true}){
      if(ci==0&&flip&&anchor_first)continue;
      auto candidate=state;
      for(auto ei:components[ci]){const auto &e=episodes[ei];int owner=e.owner^int(flip);candidate.work+=work(e,owner,candidate.last[owner]);candidate.side+=e.side[owner];candidate.entry_crossings+=entry_crossing(e,owner,candidate.last[owner^1]);candidate.last[owner]=int(ei);}
      for(auto event:component_colors[ci]){int owner=episodes[contact_position.at(event->contact)].owner^int(flip);auto preferred=color_model.preferred.find(event->color);
        if(preferred!=color_model.preferred.end()&&preferred->second!=owner)++candidate.color.convention;
        auto last=candidate.last_color_hand.find(event->color);if(last!=candidate.last_color_hand.end()&&last->second!=owner)++candidate.color.handovers;
        candidate.last_color_hand[event->color]=owner;
      }
      candidate.crossed+=crossed[ci][int(flip)];
      candidate.changes+=flip;candidate.trace=std::make_shared<Choice>(Choice{int(ci),flip,state.trace});next.push_back(std::move(candidate));++searched;
    }
    std::stable_sort(next.begin(),next.end(),[](const auto &a,const auto &b){return a.work!=b.work?a.work<b.work:a.changes<b.changes;});
    std::map<std::array<int,2>,int> counts;beam.clear();
    if(!orientation){for(auto &state:next)if(int(beam.size())<width&&counts[state.last]++<per_pair)beam.push_back(std::move(state));}
    else {
      std::set<const Choice*> retained;
      // Equal total width. Keep both workload and sustained-posture histories;
      // neither proposal rank replaces the fixed final objective.
      for(const auto &state:next)if(int(beam.size())<width/2&&counts[state.last]<((air_orientation||color_continuity)?std::max(1,per_pair/2):per_pair)){++counts[state.last];retained.insert(state.trace.get());beam.push_back(state);}
      std::stable_sort(next.begin(),next.end(),[&](const auto &a,const auto &b){if(color_continuity&&!(a.color==b.color))return a.color<b.color;if(air_orientation&&a.entry_crossings!=b.entry_crossings)return a.entry_crossings<b.entry_crossings;return a.side!=b.side?a.side<b.side:a.work!=b.work?a.work<b.work:a.changes<b.changes;});
      for(const auto &state:next)if(int(beam.size())<width&&!retained.count(state.trace.get())&&counts[state.last]<per_pair){++counts[state.last];beam.push_back(state);}
    }
  }
  struct Final {json plan;double work,tail;int crossed;double side,air;ColorRoleScore color;};
  std::vector<Final> finals;auto measured=demands(s,original);
  int original_crossed=0;for(auto count:crossed)original_crossed+=count[0];
  finals.push_back({original,measured.at("cost").at("total"),measured.at("tail2s"),original_crossed,total_side(original),measured.at("ergonomics").at("estimatedIndexCrossingCoordinateSquaredSeconds"),color_model.score(original)});
  std::size_t final_slots=0;
  for(const auto &state:beam){if(air_orientation&&final_slots++>=std::size_t(width-1))break;std::vector<bool> flipped(components.size());for(auto c=state.trace;c;c=c->previous)flipped[std::size_t(c->component)]=c->flip;
    auto candidate=input;
    for(std::size_t ci=0;ci<components.size();++ci)if(flipped[ci])for(auto ei:components[ci]){
      const auto &e=episodes[ei];candidate["contacts"][e.original]["finger"]=e.owner==0?"R.index":"L.index";
    }
    if(!geometry_allowed(candidate))continue;
    auto m=demands(s,candidate);auto color=color_model.score(candidate);finals.push_back({std::move(candidate),m.at("cost").at("total"),m.at("tail2s"),state.crossed,state.side,m.at("ergonomics").at("estimatedIndexCrossingCoordinateSquaredSeconds"),color});
  }
  if(air_orientation){
    // Reserve one of the same final beam slots for the complete opposite
    // orientation; proposal pruning must not erase this global topology.
    auto candidate=input;int opposite_crossed=0;for(auto x:crossed)opposite_crossed+=x[1];
    for(auto &c:candidate["contacts"])if(index_contact(c))c["finger"]=c.at("finger")=="L.index"?"R.index":"L.index";
    if(geometry_allowed(candidate)){auto m=demands(s,candidate);double side=total_side(candidate);auto color=color_model.score(candidate);finals.push_back({std::move(candidate),m.at("cost").at("total"),m.at("tail2s"),opposite_crossed,side,m.at("ergonomics").at("estimatedIndexCrossingCoordinateSquaredSeconds"),color});}
  }
  double minimum_work=finals.front().work;
  for(const auto &f:finals)minimum_work=std::min(minimum_work,f.work);
  if(input.contains("search")&&input.at("search").contains("objective"))minimum_work=std::min(minimum_work,input.at("search").at("objective").at("minimumCandidateBurden").get<double>());
  double budget=minimum_work*cost.at("burdenBudget").get<double>();std::optional<std::size_t> selected;
  std::vector<std::pair<double,double>> work_tail;for(const auto &f:finals)work_tail.push_back({f.work,f.tail});
  double orientation_min_tail=feasible_role_tail_minimum(work_tail,budget).value_or(std::numeric_limits<double>::infinity());
  const double orientation_tail_limit=orientation_min_tail+cost.at("nearTieFraction").get<double>()*std::max(1.,orientation_min_tail);
  for(std::size_t i=0;i<finals.size();++i){const auto &f=finals[i];if(f.work>budget+eps)continue;
    if(orientation&&f.tail>orientation_tail_limit+eps)continue;
    if(!selected){selected=i;continue;}const auto &best=finals[*selected];double tolerance=cost.at("nearTieFraction").get<double>()*std::max(1.,best.tail);
    if(orientation){if(color_continuity&&!(f.color==best.color)){if(f.color<best.color)selected=i;continue;}if(air_orientation&&std::abs(f.air-best.air)>eps){if(f.air<best.air)selected=i;continue;}if(f.side<best.side-eps||(std::abs(f.side-best.side)<=eps&&(f.crossed<best.crossed||(f.crossed==best.crossed&&f.work<best.work-eps))))selected=i;continue;}
    bool near=std::abs(f.tail-best.tail)<=tolerance;
    bool posture_better=posture_ties&&f.crossed<best.crossed;
    bool same_posture=!posture_ties||f.crossed==best.crossed;
    if(f.tail<best.tail-tolerance||(near&&(posture_better||(same_posture&&f.work<best.work-eps))))selected=i;
  }
  if(!selected)return skip("no-role-candidate-inside-global-burden-budget");
  auto best=std::move(finals[*selected].plan);int selected_crossed=finals[*selected].crossed;json posture_polish=json::array();
  const double reference_tail=finals[*selected].tail;
  const double tail_limit=orientation?orientation_tail_limit:reference_tail+cost.at("nearTieFraction").get<double>()*std::max(1.,reference_tail);
  int posture_proposals=0,posture_limit=std::clamp(settings.value("maximumPostureProposals",32),0,64);
  struct PostureProposal {std::size_t component;double gain;int packet_gain;ColorRoleScore color;};
  std::vector<PostureProposal> posture_candidates;
  std::vector<int> posture_owners;for(const auto &e:episodes)posture_owners.push_back(best.at("contacts").at(e.original).at("finger")=="L.index"?0:1);
  const auto posture_color=color_score_owners(posture_owners);
  if(posture_ties)for(std::size_t ci=0;ci<components.size();++ci){
    if(ci==0&&anchor_first)continue;
    auto first=episodes[components[ci].front()].original;
    int flip=best.at("contacts").at(first).at("finger")!=input.at("contacts").at(first).at("finger");
    double gain=0;for(auto ei:components[ci]){const auto &e=episodes[ei];int owner=e.owner^flip;gain+=e.side[owner]-e.side[owner^1];}
    int packet_gain=crossed[ci][flip]-crossed[ci][flip^1];
    auto color=posture_color;
    if(color_continuity){auto owners=posture_owners;for(auto ei:components[ci])owners[ei]^=1;color=color_score_owners(owners);}
    if(packet_gain<=0&&(!sustained||gain<=eps)&&(!color_continuity||!(color<posture_color)))continue;
    posture_candidates.push_back({ci,gain,packet_gain,color});
  }
  if(sustained||color_continuity)std::stable_sort(posture_candidates.begin(),posture_candidates.end(),[&](const auto &a,const auto &b){if(color_continuity&&!(a.color==b.color))return a.color<b.color;return a.gain!=b.gain?a.gain>b.gain:a.packet_gain!=b.packet_gain?a.packet_gain>b.packet_gain:a.component<b.component;});
  for(const auto &proposal:posture_candidates){
    if(posture_proposals>=posture_limit)break;
    auto ci=proposal.component;auto first=episodes[components[ci].front()].original;
    int flip=best.at("contacts").at(first).at("finger")!=input.at("contacts").at(first).at("finger");
    ++posture_proposals;auto candidate=best;
    for(auto ei:components[ci]){auto &c=candidate["contacts"][episodes[ei].original];c["finger"]=c.at("finger")=="L.index"?"R.index":"L.index";}
    if(!geometry_allowed(candidate))continue;
    if(orientation){auto old_color=color_model.score(best),new_color=color_model.score(candidate);if(color_continuity&&old_color<new_color)continue;
      if(!color_continuity||old_color==new_color){double old_air=air_orientation?crossing_exposure(best):0,new_air=air_orientation?crossing_exposure(candidate):0;
        if(new_air>old_air+eps||(std::abs(new_air-old_air)<=eps&&total_side(candidate)>total_side(best)+eps))continue;}}
    auto measured=demands(s,candidate);double work=measured.at("cost").at("total"),tail=measured.at("tail2s");
    if(work>budget+eps||tail>tail_limit+eps)continue;
    posture_polish.push_back({{"component",ci},{"crossedBefore",crossed[ci][flip]},{"crossedAfter",crossed[ci][flip^1]},{"work",work},{"tail",tail},
      {"sideExposureBefore",total_side(best)},{"sideExposureAfter",total_side(candidate)}});
    selected_crossed+=crossed[ci][flip^1]-crossed[ci][flip];best=std::move(candidate);
    minimum_work=std::min(minimum_work,work);budget=minimum_work*cost.at("burdenBudget").get<double>();
  }
  json joint_audit=json::object();
  const auto joint=settings.value("adjacentWindows",json::object());
  if(joint.value("enabled",false)){
    struct PreviewEvent {double time,part;std::size_t episode;bool head;};
    struct Window {std::size_t a,b;double work,tail;int crossed;double side;int pose;ColorRoleScore color;};
    std::size_t event_limit=std::clamp(joint.value("maximumPreviewEvents",131072),1,262144);
    std::vector<PreviewEvent> events;
    for(std::size_t ei=0;ei<episodes.size();++ei){
      if(events.size()>event_limit)break;
      const auto &e=episodes[ei];events.push_back({e.start,0,ei,true});
      const auto &path=best.at("contacts").at(e.original).at("path");
      for(std::size_t k=1;k<path.size();++k){double part=distance(path[k-1].at("point").get<judgment::Point>(),path[k].at("point").get<judgment::Point>());
        if(part>0)events.push_back({path[k].at("timeMs"),part,ei,false});
        if(events.size()>event_limit)break;
      }
    }
    std::stable_sort(events.begin(),events.end(),[](const auto &a,const auto &b){return a.time<b.time;});
    int exact_limit=std::clamp(joint.value("maximumExactProposals",32),0,64),round_limit=std::clamp(joint.value("maximumRounds",2),1,4);
    std::size_t window_limit=std::clamp(joint.value("maximumPreviewWindows",4096),1,8192);
    int max_length=std::clamp(joint.value("maximumWindowLength",4),2,4);
    int max_samples=std::clamp(joint.value("maximumPreviewSamples",2048),32,8192);
    joint_audit={{"method","adjacent-common-idle-role-windows/1"},{"accepted",json::array()},{"rounds",json::array()},{"previewWindows",0},{"exactProposals",0},{"replayRejected",0},
      {"previewPurpose","Proposal ranking only; unchanged demands and full replay decide admission"},{"maximumWindowLength",max_length},
      {"previewEventCount",events.size()},{"previewEventLimit",event_limit},{"previewEventsTruncated",events.size()>event_limit}};
    const auto feedback=joint.value("feedbackRegions",json::object());
    const bool carry_feedback=feedback.value("enabled",false)&&feedback.value("carryAcceptedState",false);
    const bool retain_alternatives=joint.value("retainReplayPassingAlternatives",false);
    if(feedback.value("enabled",false))joint_audit["feedbackRegions"]={{"method","temporal-positive-posture-seeds/1"},{"reservedWindows",json::array()},
      {"budgetPolicy","At most half existing exact slots per round; no extra proposals"},{"carryAcceptedState",carry_feedback},{"necessityEvidence",false}};
    if(retain_alternatives)joint_audit["replayPassingAlternatives"]=json::array();
    if(events.size()>event_limit)joint_audit["status"]="preview-event-budget-exhausted";
    else if(events.empty()||exact_limit==0)joint_audit["status"]="no-proposals";
    else {
      double step=100*std::max(1.,std::ceil((events.back().time+100-events.front().time)/(100*(max_samples-1))));
      std::vector<double> samples;for(double time=events.front().time;time<=events.back().time+100;time+=step)samples.push_back(time);
      joint_audit["previewStepMs"]=step;joint_audit["previewSamples"]=samples.size();
      // best.measurements can predate a posture flip; measure the actual plan.
      const double initial_joint_tail=demands(s,best).at("tail2s");
      const double joint_tail_limit=orientation?orientation_tail_limit:initial_joint_tail+cost.at("nearTieFraction").get<double>()*std::max(1.,initial_joint_tail);
      int exact_count=0,preview_count=0,replay_rejected=0;
      for(int round=0;round<round_limit&&exact_count<exact_limit;++round){
        std::vector<int> base_owner(episodes.size()),base_previous(episodes.size()),candidate_owner(episodes.size());
        std::vector<double> base_head(episodes.size()),candidate_head(episodes.size());std::array<int,2> previous{-1,-1};
        for(std::size_t ei=0;ei<episodes.size();++ei){const auto &e=episodes[ei];int owner=best.at("contacts").at(e.original).at("finger")=="L.index"?0:1;
          base_owner[ei]=owner;base_previous[ei]=previous[owner];base_head[ei]=work(e,owner,previous[owner])-e.travel;previous[owner]=int(ei);
        }
        std::size_t first_component=anchor_first?1:0,total=0;
        for(int length=2;length<=max_length;++length)if(components.size()>=first_component+std::size_t(length))total+=components.size()-first_component-length+1;
        std::size_t count=std::min(total,window_limit);std::vector<Window> ranked;ranked.reserve(count);std::vector<double> pressures;pressures.reserve(samples.size());
        for(std::size_t slot=0;slot<count;++slot){
          std::size_t ordinal=count==1?0:slot*(total-1)/(count-1),a=0,b=0;
          for(int length=2;length<=max_length;++length){std::size_t block=components.size()>=first_component+std::size_t(length)?components.size()-first_component-length+1:0;
            if(ordinal<block){a=first_component+ordinal;b=a+length;break;}ordinal-=block;
          }
          previous={-1,-1};double candidate_work=0,candidate_side=0;int candidate_pose=0;
          for(std::size_t ei=0;ei<episodes.size();++ei){const auto &e=episodes[ei];bool flipped=component_of[ei]>=a&&component_of[ei]<b;int owner=base_owner[ei]^int(flipped);
            candidate_owner[ei]=owner;
            candidate_head[ei]=owner==base_owner[ei]&&previous[owner]==base_previous[ei]?base_head[ei]:work(e,owner,previous[owner])-e.travel;
            candidate_work+=candidate_head[ei]+e.travel;candidate_pose+=entry_crossing(e,owner,previous[owner^1]);previous[owner]=int(ei);
            candidate_side+=e.side[owner];
          }
          // Preview sums intentionally have a different accumulation order.
          // They rank proposals only. Never use them for the final work gate.
          if(candidate_work>budget+std::max(eps,1e-9*std::abs(budget)))continue;
          std::array<double,2> loads{};std::size_t entered=0,expired=0;pressures.clear();
          auto amount=[&](const PreviewEvent &e){return e.head?candidate_head[e.episode]:e.part;};
          for(double time:samples){
            while(entered<events.size()&&events[entered].time<=time){const auto &e=events[entered++];loads[candidate_owner[e.episode]]+=amount(e);}
            while(expired<entered&&events[expired].time<=time-2000){const auto &e=events[expired++];loads[candidate_owner[e.episode]]-=amount(e);}
            double pressure=std::max(loads[0],loads[1])/2;if(pressure>eps)pressures.push_back(pressure);
          }
          std::sort(pressures.rbegin(),pressures.rend());std::size_t tail_count=std::max<std::size_t>(1,std::ceil(pressures.size()*.1));
          double tail=pressures.empty()?0:std::accumulate(pressures.begin(),pressures.begin()+tail_count,0.)/tail_count;
          int posture=selected_crossed;
          for(auto ci=a;ci<b;++ci){auto ei=components[ci].front();int flip=base_owner[ei]^episodes[ei].owner;posture+=crossed[ci][flip^1]-crossed[ci][flip];}
          ranked.push_back({a,b,candidate_work,tail,posture,candidate_side,candidate_pose,color_score_owners(candidate_owner)});++preview_count;
        }
        std::stable_sort(ranked.begin(),ranked.end(),[&](const auto &a,const auto &b){if(color_continuity&&!(a.color==b.color))return a.color<b.color;if(air_orientation&&a.pose!=b.pose)return a.pose<b.pose;if(orientation&&a.side!=b.side)return a.side<b.side;return a.tail!=b.tail?a.tail<b.tail:a.work!=b.work?a.work<b.work:a.a!=b.a?a.a<b.a:a.b<b.b;});
        auto current=demands(s,best);double current_work=current.at("cost").at("total"),current_tail=current.at("tail2s");
        std::optional<json> improved;std::optional<Window> accepted_window;double accepted_work=current_work,accepted_tail=current_tail,accepted_side=total_side(best),accepted_air=air_orientation?crossing_exposure(best):0;int accepted_crossed=selected_crossed;
        auto accepted_color=color_model.score(best);
        int per_round=(exact_limit+round_limit-1)/round_limit,round_exact_start=exact_count;
        std::set<std::pair<std::size_t,std::size_t>> reserved_windows;
        std::optional<std::size_t> incumbent_alternative;
        if(feedback.value("enabled",false)&&per_round>=2){
          const int strata=std::clamp(feedback.value("maximumStrata",8),1,8);
          const double current_side=total_side(best);
          std::set<std::size_t> chosen;std::vector<Window> ordered;ordered.reserve(ranked.size());
          for(int stratum=0;stratum<strata&&int(ordered.size())<per_round/2;++stratum){
            const std::size_t available=components.size()-first_component;
            auto lo=first_component+available*stratum/strata,hi=first_component+available*(stratum+1)/strata;
            std::optional<std::size_t> seed;double gain=0;
            for(auto ci=lo;ci<hi;++ci){double candidate_gain=0;
              for(auto ei:components[ci])candidate_gain+=episodes[ei].side[base_owner[ei]]-episodes[ei].side[base_owner[ei]^1];
              if(candidate_gain>eps){seed=ci;gain=candidate_gain;break;}
            }
            if(!seed)continue;
            for(std::size_t index=0;index<ranked.size();++index){const auto &window=ranked[index];
              if(window.a!=*seed||window.side>=current_side-eps||!chosen.insert(index).second)continue;
              ordered.push_back(window);
              reserved_windows.insert({window.a,window.b});
              joint_audit["feedbackRegions"]["reservedWindows"].push_back({{"round",round},{"stratum",stratum},{"seedComponent",*seed},
                {"firstComponent",window.a},{"endComponentExclusive",window.b},{"originalGlobalRank",index},
                {"seedSideGainCoordinateSquaredSeconds",gain},{"regionSideGainCoordinateSquaredSeconds",current_side-window.side}});
              break;
            }
          }
          if(carry_feedback){
            // Spend the same slots on global proposals first, then feed the
            // current complete checked incumbent into each reserved region.
            auto reserved=std::move(ordered);ordered.clear();ordered.reserve(ranked.size());
            std::vector<Window> global;global.reserve(ranked.size()-reserved.size());
            for(std::size_t index=0;index<ranked.size();++index)if(!chosen.count(index))global.push_back(ranked[index]);
            auto quota=std::min(global.size(),std::size_t(per_round)-reserved.size());
            ordered.insert(ordered.end(),global.begin(),global.begin()+quota);
            ordered.insert(ordered.end(),reserved.begin(),reserved.end());
            ordered.insert(ordered.end(),global.begin()+quota,global.end());
          }else for(std::size_t index=0;index<ranked.size();++index)if(!chosen.count(index))ordered.push_back(ranked[index]);
          ranked=std::move(ordered);
        }
        for(std::size_t pi=0;pi<ranked.size()&&int(pi)<per_round&&exact_count<exact_limit;++pi){const auto &proposal=ranked[pi];++exact_count;
          const bool composed=carry_feedback&&reserved_windows.count({proposal.a,proposal.b})&&improved.has_value();
          const auto parent_alternative=incumbent_alternative;
          auto candidate=composed?*improved:best;
          for(auto ci=proposal.a;ci<proposal.b;++ci)for(auto ei:components[ci]){auto &c=candidate["contacts"][episodes[ei].original];c["finger"]=c.at("finger")=="L.index"?"R.index":"L.index";}
          if(!geometry_allowed(candidate))continue;
          auto actual=demands(s,candidate);double actual_work=actual.at("cost").at("total"),actual_tail=actual.at("tail2s");
          auto actual_report=check(s,candidate);
          if(actual_report.at("judgmentHits")!=input.at("report").at("judgmentHits")||actual_report.at("issues")!=input.at("report").at("issues")||
             actual_report.at("warnings")!=input.at("report").at("warnings")||actual_report.at("timelineAudit")!=input.at("report").at("timelineAudit")){
            ++replay_rejected;continue;
          }
          candidate["report"]=std::move(actual_report);
          if(carry_feedback&&frozen_extras){
            auto policy=finger_policy(s,candidate,*necessity);
            bool preserved=diagnostic_extra?same_admission_policy(policy,original_policy):
              (policy.at("fingerScopeSupported").get<bool>()&&policy.at("extraEpisodes")==original_policy.at("extraEpisodes"));
            if(!preserved){++replay_rejected;continue;}
          }
          if(actual_work>budget+eps||actual_tail>joint_tail_limit+eps)continue;
          double actual_side=proposal.side;int actual_crossed=proposal.crossed;
          if(carry_feedback){
            actual_side=total_side(candidate);actual_crossed=0;
            for(std::size_t ci=0;ci<components.size();++ci){auto ei=components[ci].front();
              int flip=(candidate.at("contacts").at(episodes[ei].original).at("finger")=="L.index"?0:1)^episodes[ei].owner;
              actual_crossed+=crossed[ci][flip];
            }
          }
          std::optional<std::size_t> retained_index;
          if(retain_alternatives){
            json changes=json::array();for(std::size_t i=0;i<input.at("contacts").size();++i){
              const auto &before=input.at("contacts").at(i),&after=candidate.at("contacts").at(i);
              if(before.at("finger")!=after.at("finger"))changes.push_back({{"contact",before.at("id")},{"finger",after.at("finger")}});
            }
            retained_index=joint_audit.at("replayPassingAlternatives").size();
            json retained={{"round",round},{"firstComponent",proposal.a},{"endComponentExclusive",proposal.b},
              {"fingerChangesFromInput",changes},{"W",actual_work},{"tail2s",actual_tail},
              {"independentPolicyAndWholePoolSelectionRequired",true},{"bAccepted",false}};
            if(carry_feedback){retained["composedOnCheckedIncumbent"]=composed;
              retained["parentAlternativeIndex"]=composed&&parent_alternative?json(*parent_alternative):json(nullptr);
              retained["actualSideExposureCoordinateSquaredSeconds"]=actual_side;retained["actualCrossedPackets"]=actual_crossed;
              retained["fullTimelineAndFrozenPolicyReplayed"]=true;}
            joint_audit["replayPassingAlternatives"].push_back(std::move(retained));
          }
          double tolerance=cost.at("nearTieFraction").get<double>()*std::max(1.,accepted_tail);bool near=std::abs(actual_tail-accepted_tail)<=tolerance;
          bool posture_better=posture_ties&&actual_crossed<accepted_crossed,same_posture=!posture_ties||actual_crossed==accepted_crossed;
          bool wins=orientation?(actual_side<accepted_side-eps||(std::abs(actual_side-accepted_side)<=eps&&(actual_crossed<accepted_crossed||(actual_crossed==accepted_crossed&&actual_work<accepted_work-eps)))):
            (actual_tail<accepted_tail-tolerance||(near&&(posture_better||(same_posture&&actual_work<accepted_work-eps))));
          double actual_air=air_orientation?actual.at("ergonomics").at("estimatedIndexCrossingCoordinateSquaredSeconds").get<double>():0;
          if(air_orientation&&std::abs(actual_air-accepted_air)>eps)wins=actual_air<accepted_air;
          auto actual_color=color_model.score(candidate);if(color_continuity&&!(actual_color==accepted_color))wins=actual_color<accepted_color;
          if(wins){
            candidate["measurements"]=std::move(actual);improved=std::move(candidate);accepted_window=proposal;
            accepted_work=actual_work;accepted_tail=actual_tail;accepted_crossed=actual_crossed;accepted_side=actual_side;accepted_air=actual_air;
            accepted_color=actual_color;incumbent_alternative=retained_index;
          }
        }
        joint_audit["rounds"].push_back({{"round",round},{"totalWindows",total},{"uniformlySampledWindows",count},
          {"pressurePreviews",ranked.size()},{"exactProposals",exact_count-round_exact_start},{"unscoredWindowsDueBudget",total-count}});
        if(!improved)break;
        const auto &chosen=*accepted_window;
        joint_audit["accepted"].push_back({{"round",round},{"firstComponent",chosen.a},{"endComponentExclusive",chosen.b},
          {"previewWork",chosen.work},{"previewTail",chosen.tail},{"workBefore",current_work},{"tailBefore",current_tail},
          {"workAfter",accepted_work},{"tailAfter",accepted_tail},{"crossedBefore",selected_crossed},{"crossedAfter",accepted_crossed}});
        best=std::move(*improved);selected_crossed=accepted_crossed;minimum_work=std::min(minimum_work,accepted_work);budget=minimum_work*cost.at("burdenBudget").get<double>();
      }
      joint_audit["previewWindows"]=preview_count;joint_audit["exactProposals"]=exact_count;joint_audit["fixedTailLimit"]=joint_tail_limit;
      joint_audit["replayRejected"]=replay_rejected;
      joint_audit["status"]=joint_audit.at("accepted").empty()?"unchanged":"reassigned";
    }
  }

  auto report=check(s,best);
  if(report.at("judgmentHits")!=input.at("report").at("judgmentHits")||report.at("issues")!=input.at("report").at("issues")||
     report.at("warnings")!=input.at("report").at("warnings")||report.at("timelineAudit")!=input.at("report").at("timelineAudit"))return skip("independent-replay-changed");
  if(frozen_extras){
    for(std::size_t i=0;i<input.at("contacts").size();++i)if(!index_contact(input.at("contacts").at(i))&&best.at("contacts").at(i)!=input.at("contacts").at(i))return skip("frozen-extra-contact-changed");
    if(extra_consumption(report,extras)!=consumption)return skip("frozen-extra-consumption-changed");
    best["report"]=report;auto policy=finger_policy(s,best,*necessity);
    bool policy_preserved=diagnostic_extra?same_admission_policy(policy,original_policy):
      (policy.at("fingerScopeSupported").get<bool>()&&policy.at("extraEpisodes")==original_policy.at("extraEpisodes"));
    if(!policy_preserved||!geometry_allowed(best))return skip("frozen-extra-scope-or-geometry-changed");
  }
  best["report"]=std::move(report);best["measurements"]=demands(s,best);json assignments=json::array();
  for(std::size_t i=0;i<input.at("contacts").size();++i)if(input.at("contacts").at(i).at("finger")!=best.at("contacts").at(i).at("finger"))
    assignments.push_back({{"contact",best.at("contacts").at(i).at("id")},{"before",input.at("contacts").at(i).at("finger")},{"after",best.at("contacts").at(i).at("finger")}});
  best["roleOptimization"]={{"method","common-idle-role-beam/1"},{"status",assignments.empty()?"unchanged":"reassigned"},
    {"components",components.size()},{"beamWidth",width},{"states",searched},{"workBefore",finals.front().work},{"workAfter",best.at("measurements").at("cost").at("total")},
    {"tailBefore",finals.front().tail},{"tailAfter",best.at("measurements").at("tail2s")},{"burdenBudget",cost.at("burdenBudget")},
    {"minimumCandidateBurden",minimum_work},{"assignments",assignments},{"inputsPathsAndDyeUnchanged",true},{"firstComponentAnchored",anchor_first},{"globalOptimalityClaim",false}};
  best["roleOptimization"]["crossedPacketsBefore"]=original_crossed;
  best["roleOptimization"]["crossedPacketsAfter"]=selected_crossed;
  best["roleOptimization"]["preferUncrossedChordsWithinTailTie"]=posture_ties;
  best["roleOptimization"]["posturePolish"]=posture_polish;
  best["roleOptimization"]["postureProposals"]=posture_proposals;
  best["roleOptimization"]["postureTailLimit"]=tail_limit;
  if(sustained)best["roleOptimization"]["sustainedPosture"]={{"method","whole-idle-component-side-proposals/1"},{"candidateComponents",posture_candidates.size()},
    {"maximumExactProposals",posture_limit},{"exactProposals",posture_proposals},{"additionalSearchPass",false},{"gainUnit","analyzer-coordinate-squared-seconds"},
    {"ranking","existing integrated side-exposure reduction, crossed-packet reduction, canonical component order"},{"legalityOrNecessityClaim",false}};
  if(orientation)best["roleOptimization"]["globalOrientation"]={{"method","global-work-and-side-exposure-frontier/1"},{"exposureBefore",total_side(input)},{"exposureAfter",total_side(best)},{"exposureUnit","analyzer-coordinate-squared-seconds"},{"fixedTailLimit",orientation_tail_limit},{"minimumFinalistTail",orientation_min_tail},{"beamWidth",width},{"originalFirstOrientationPreserved",false},{"objective","unchanged replay and scope; fixed W budget; fixed minimum-tail band; side exposure, crossed packets, W"}};
  if(color_continuity){best["roleOptimization"]["globalOrientation"]["colorContinuity"]={{"before",color_model.serialize(input)},{"after",color_model.serialize(best)},
      {"objective","Within unchanged replay/scope/W/fixed-tail gates: known initial-color convention disagreements, same-color handovers, side exposure, crossed packets, W"},
      {"stateBoundary","Actual acquisition roles and previous role per color carried through the full common-idle component beam"},{"beamWidth",width},{"legalityOrNecessityClaim",false}};
    best["roleOptimization"]["globalOrientation"]["objective"]="unchanged replay/scope; fixed W and feasible minimum-tail band; color convention, color handovers, side exposure, crossed packets, W";}
  if(color_requested&&!color_continuity)best["roleOptimization"]["globalOrientation"]["colorContinuity"]={{"status","unresolved-initial-orientation"},
    {"before",observed_color_model.serialize(input)},{"after",observed_color_model.serialize(best)},
    {"usedBySearch",false},{"fallback","unchanged global-side frontier; no unknown anchor is filled"},{"legalityOrNecessityClaim",false}};
  if(air_orientation)best["roleOptimization"]["globalOrientation"]["airCrossing"]={{"enabled",true},{"estimatedExposureBefore",crossing_exposure(input)},{"estimatedExposureAfter",crossing_exposure(best)},{"objective","Within fixed replay/scope/W/tail gates: exact estimated air crossing, side exposure, fresh-packet crossings, W"},{"proposalRanking","Latest known opposite-index pose at actual entries; full path interpolation only for exact admission"},{"physicalInputOrNecessityClaim",false}};
  if(frozen_extras)best["roleOptimization"]["frozenExtras"]={{"method",diagnostic_extra?"unresolved-extra-frozen-diagnostic-base-index-graph/1":"source-certified-frozen-extra-base-index-graph/1"},{"contacts",extras},{"actualConsumption",consumption},{"extraEpisodes",original_policy.at("extraEpisodes")},
    {"contactsExactlyPreserved",true},{"actualConsumptionExactlyPreserved",true},{"necessityAndQuotaRechecked",true},{"geometryBefore",geometry_json(initial_geometry)},{"geometryAfter",geometry_json(hand_geometry(best))},{"geometryAdmission","No increase in same-hand overlap seconds, exact squared-span exposure or peak span; ergonomic gate, not game legality"}};
  if(diagnostic_extra){best["roleOptimization"]["diagnosticOnly"]=true;best["roleOptimization"]["bAccepted"]=false;
    best["roleOptimization"]["frozenExtras"]["scopeRemainsUnresolved"]=true;
    best["roleOptimization"]["frozenExtras"]["completeFingerPolicyExactlyPreserved"]=true;
    best["roleOptimization"]["frozenExtras"]["meaning"]="Existing unproved extras are frozen diagnostics, never authorized or repurposed; complete independently derived fingerPolicy remains unchanged and unaccepted";
  }
  if(!joint_audit.empty())best["roleOptimization"]["adjacentWindows"]=joint_audit;
  if(best.contains("search")&&best.at("search").contains("objective"))best["search"]["objective"]["minimumCandidateBurden"]=minimum_work;
  return best;
}
}
