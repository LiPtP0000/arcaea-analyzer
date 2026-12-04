
#include "arcaea/model/predictor.hpp"
#include "arcaea/demands/spatial.hpp"
#include "arcaea/judgment/geometry.hpp"
#include "arcaea/demands/rates.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

namespace arcaea::risk {
namespace {
using Pair = std::array<double, 2>;
double norm(geometry::Point p) { return compat::hypot(p[0], p[1]); }
double overlap(double a, double b, double c, double d) {
  return std::max(0., std::min(b, d) - std::max(a, c));
}
double mean(const std::vector<double> &v) {
  return std::accumulate(v.begin(), v.end(), 0.) / std::max(std::size_t(1), v.size());
}
std::array<std::vector<Pair>,4> active_arc_moments(const json &ledger,const std::vector<double> &edges,bool precision=false) {
  std::size_t n=edges.empty()?0:edges.size()-1;std::array<std::vector<Pair>,4> result;
  for(auto &values:result)values.resize(n);
  std::array<std::map<double,std::array<double,4>>,2> events;
  if(precision&&ledger.at("motionPrecision").size()!=ledger.at("motion").size())throw std::invalid_argument("Arc precision does not match motion");
  std::size_t motion_index=0;
  for(const auto &motion:ledger.at("motion")) {
    double a=motion.at(0),b=motion.at(1),speed=motion.at(3),turn=motion.at(4);int hand=motion.at(2);
    if(precision) {
      double pressure=ledger.at("motionPrecision").at(motion_index);
      if(!std::isfinite(pressure)||pressure<0||pressure>1)throw std::invalid_argument("Invalid Arc tolerance pressure");
      speed*=1+.5*pressure;
    }
    ++motion_index;
    if(!std::isfinite(a)||!std::isfinite(b)||!std::isfinite(speed)||!std::isfinite(turn)||b<a||speed<0||turn<0||hand<0||hand>1)
      throw std::invalid_argument("Invalid active Arc motion");
    std::array<double,4> value{speed,turn,speed*turn,1};
    for(int k=0;k<4;++k){events[hand][a][k]+=value[k];events[hand][b][k]-=value[k];}
  }
  for(int hand=0;hand<2;++hand) {
    std::array<double,4> state{};
    for(auto it=events[hand].begin();it!=events[hand].end();++it) {
      for(int k=0;k<4;++k)state[k]+=it->second[k];
      auto next=std::next(it);if(next==events[hand].end()||state[3]<=0)continue;
      double a=it->first,b=next->first;
      auto first=std::max(std::ptrdiff_t(0),std::upper_bound(edges.begin(),edges.end(),a)-edges.begin()-1);
      for(std::size_t frame=first;frame<n&&edges[frame]<b;++frame) {
        double seconds=overlap(edges[frame],edges[frame+1],a,b)/1000;
        for(int k=0;k<3;++k)result[k][frame][hand]+=seconds*std::max(0.,state[k]);
        result[3][frame][hand]+=seconds;
      }
    }
    for(std::size_t i=0;i<n;++i)if(result[3][i][hand]>1e-12)
      for(int k=0;k<3;++k)result[k][i][hand]/=result[3][i][hand];
  }
  return result;
}
// Equal interval sequences, including phase-shifted regular alternation, have zero
// independence cost. Differences in rate alone do not make two regular streams hard.
double independence(const std::array<std::vector<double>, 2> &times) {
  std::array<std::vector<double>, 2> gaps;
  for (int h = 0; h < 2; ++h)
    for (std::size_t i = 1; i < times[h].size(); ++i) {
      double d = times[h][i] - times[h][i - 1];
      if (d > 2 && d < 1000) gaps[h].push_back(d);
    }
  if (gaps[0].size() < 2 || gaps[1].size() < 2) return 0;
  Pair m{mean(gaps[0]), mean(gaps[1])}, cv{};
  for (int h = 0; h < 2; ++h) {
    double variance = 0;
    for (double d : gaps[h]) variance += (d / m[h] - 1) * (d / m[h] - 1);
    cv[h] = std::sqrt(variance / gaps[h].size());
  }
  double irregular = std::max(cv[0], cv[1]);
  if (irregular < .05) return 0;
  // Distinguish synchronous copies from independent patterns using nearest phase.
  double phase_error = 0;
  for (double t : times[0]) {
    double nearest = 1;
    for (double u : times[1]) nearest = std::min(nearest, std::abs(t-u)/std::max(m[0],m[1]));
    phase_error += std::min(.5, nearest);
  }
  return std::min(2., std::abs(cv[0]-cv[1]) + irregular * phase_error / times[0].size());
}
}

json measure(const control::Context &ctx, const json &e, const json &hw,
             const json &reading, const json &multi, const json &endurance,
             const json &rhythm) {
  const auto all_aim = physical::aim(ctx, e, false, true).at("aim");
  // An Arc entry is a tracking/acquisition task. It does not require a fresh
  // down merely because the AFF starts another Arc while a finger stays down.
  // Keep the classified contact plan intact; count discrete presses separately.
  std::vector<execution::Click> discrete;
  for(const auto &c:e.at("contactEvents")) {
    if(c.at("finger").is_null()||c.at("finger").get<int>()<0)continue;
    // contactEvents already contains actual joint-plan entries. A continuous
    // source continuation is one episode, so no time-gap heuristic suppresses
    // genuine new downs.
    execution::Click event;event.time=c.at("time");event.x=c.at("x");event.y=c.at("y");
    event.finger=c.at("finger");event.assisted=c.value("assisted",false);event.forced=c.value("forced",false);
    discrete.push_back(event);
  }
  std::stable_sort(discrete.begin(),discrete.end(),[](const auto &a,const auto &b){return a.time<b.time;});
  json press_actions=json::array();
  for(const auto &a:rates::motor_actions(discrete))press_actions.push_back({{"time",a.time},{"hand",a.hand==0?"L":"R"}});
  const auto view = rates::view(ctx.chart.parsed);
  std::vector<std::array<double,3>> anchors;
  for (auto &a : rhythm.at("pattern").at("tempo").at("anchors"))
    anchors.push_back({a.at("time"), a.at("bpm"), a.at("beat")});
  auto beat = [&](double t) {
    auto it=std::upper_bound(anchors.begin(), anchors.end(), t,
                            [](double x, const auto &a){return x<a[0];});
    const auto &a=it==anchors.begin()?anchors.front():*std::prev(it);
    return a[2]+(t-a[0])*a[1]/60000;
  };
  std::vector<double> note_times;
  for (auto &c : ctx.chart.clicks) note_times.push_back(c.time);
  for (auto &h : ctx.chart.holds) note_times.push_back(h.time);
  std::sort(note_times.begin(),note_times.end());
  note_times.erase(std::unique(note_times.begin(),note_times.end(),
                              [](double a,double b){return b-a<=2;}),note_times.end());
  // Geometric path measurements are integrated once, before windowing. Angular
  // variation uses radians, so subdividing a path does not invent turn difficulty.
  struct Motion { double a,b,speed,turn; int hand; double pressure; };
  std::vector<Motion> motions;
  json arc_corners=json::array(),motion_precision=json::array();
  std::map<std::string,std::vector<const json*>> tolerance_by_source;
  for(const auto &unit:ctx.tolerance.at("units"))tolerance_by_source[unit.at("source").get<std::string>()].push_back(&unit);
  for (auto &p : ctx.sessions) {
    if (!p.verified || p.finger<0 || p.path.size()<2) continue;
    for(const auto &corner:geometry::path_corners(rates::project_path(view,p.path)))arc_corners.push_back({corner.time,p.finger%2,corner.weight});
    std::vector<const json*> tolerance_units;
    for(int member:p.members)for(const auto *unit:tolerance_by_source[ctx.chart.chains.at(member).id])tolerance_units.push_back(unit);
    geometry::Point previous_velocity{}; bool have=false;
    for (double a=p.start; a<p.end; a+=20) {
      double b=std::min(a+20,p.end), dt=(b-a)/1000;
      auto x=rates::project(view,geometry::path_position(p.path,a),a);
      auto y=rates::project(view,geometry::path_position(p.path,b),b);
      geometry::Point velocity{(y[0]-x[0])/dt,(y[1]-x[1])/dt};
      double angle=0, n=norm(velocity)*norm(previous_velocity);
      if (have && n>1e-12)
        angle=std::acos(std::clamp((velocity[0]*previous_velocity[0]+
                                 velocity[1]*previous_velocity[1])/n,-1.,1.));
      double pressure=0,time=(a+b)/2;
      for(const auto *unit:tolerance_units)if(unit->at("start").get<double>()<=time&&unit->at("end").get<double>()>=time)pressure=std::max(pressure,unit->at("pressure").get<double>());
      motions.push_back({a,b,norm(velocity),angle/dt,p.finger%2,pressure});
      if (norm(velocity)>1e-8) {previous_velocity=velocity;have=true;}
    }
  }
  json rows=json::array();
  std::size_t n=std::max(std::size_t(1),std::size_t(std::ceil((ctx.chart.end-ctx.chart.start)/250.)));
  for (std::size_t i=0; i<n; ++i) {
    double t=ctx.chart.start+i*250, end=std::min(ctx.chart.end,t+250),
           dt=std::max(0.,end-t)/1000, lo=end-2000;
    bool last=i+1==n;
    auto inside=[&](double z,double a){return z>=a && (z<end || (last&&z==end));};
    Pair rate{}, presses{}, occupied{}, aim_bits{}, aim_pressure{}, aim_count{},
         movement{}, arc_speed{}, arc_turn{}, arc_window{}, arc_seconds{},cross{},coord{}, work{};
    std::array<std::vector<double>,2> hand_times;
    for (auto &a : press_actions) {
      if(a.at("hand").is_null()) continue;
      int h=a.at("hand")=="L"?0:1; double time=a.at("time");
      if(inside(time,lo)) {rate[h]+=.5;hand_times[h].push_back(time);}
      if(inside(time,t)) presses[h]+=1;
    }
    if(i<endurance.at("series").size())
      occupied=endurance.at("series").at(i).at("occupiedFingers").get<Pair>();
    for(auto &a : all_aim) {
      if(a.at("hand").is_null()) continue;
      int h=a.at("hand")=="L"?0:1;double bits=a.at("bits"), gap=a.at("dt");
      if(inside(a.at("time"),t)) {
        aim_bits[h]+=bits;aim_pressure[h]+=gap>0?bits*.2/gap:0;aim_count[h]+=1;
      }
      if(inside(a.at("time"),lo))movement[h]+=a.at("distance").get<double>()/.25/2;
    }
    for(int h=0;h<2;++h) if(aim_count[h]>0) {
      aim_bits[h]/=aim_count[h];aim_pressure[h]/=aim_count[h];
    }
    for(auto &a : motions) {
      double fraction=overlap(lo,end,a.a,a.b)/2000;
      arc_window[a.hand]+=a.speed*fraction;
      double current=dt>0?overlap(t,end,a.a,a.b)/1000/dt:0;
      arc_speed[a.hand]+=a.speed*current;arc_turn[a.hand]+=a.turn*current;
    }
    for(const auto &p:ctx.sessions)if(p.verified&&p.finger>=0)
      arc_seconds[p.finger%2]=std::max(arc_seconds[p.finger%2],overlap(t,end,p.start,p.end)/1000);
    // Explicit crossing and role changes; ordinary fast L/R alternation is absent.
    for(auto &a : hw.at("events")) if(inside(a.at("time"),lo) && !a.at("assisted").get<bool>()) {
      int h=a.at("hand")=="L"?0:1;
      if(a.at("crossed").get<bool>())cross[h]+=.5;
      coord[h]+=(a.at("crossWeight").get<double>() +
                 (a.at("fastLayoutSwitch").get<bool>()?.5:0) +
                 (a.at("layerSwitch").get<bool>()&&a.at("fastRepeat").get<bool>()?.5:0))/2;
    }
    double independent=independence(hand_times);
    for(int h=0;h<2;++h) coord[h]+=independent;
    double metrical=0, variation=0, rhythm_count=0;std::vector<int> tokens,phrases;int phrase=0;
    for(std::size_t j=1;j<note_times.size();++j) {
      double time=note_times[j], gap=time-note_times[j-1];
      if(!inside(time,end-4000))continue;
      if(gap<=10 || gap>=1000){++phrase;continue;}
      double b=beat(time)-beat(note_times[j-1]);if(!(b>0))continue;
      double lg=std::log2(b), residual=std::max(0.,std::abs(lg-std::round(lg))-2/gap/std::log(2.));
      metrical+=std::min(1.,residual/.4);
      tokens.push_back(int(std::floor(lg*12+.5)));phrases.push_back(phrase);++rhythm_count;
    }
    auto entropy=[](const std::map<int,int> &counts) {
      double total=0,value=0;for(auto [k,n]:counts)total+=n;
      for(auto [k,n]:counts){double p=n/total;value-=p*std::log2(p);}return value;
    };
    std::map<int,int> counts;std::map<int,std::map<int,int>> first;
    std::map<std::pair<int,int>,std::map<int,int>> contexts;
    for(std::size_t j=0;j<tokens.size();++j){
      ++counts[tokens[j]];
      if(j>=1&&phrases[j-1]==phrases[j])++first[tokens[j-1]][tokens[j]];
      if(j>=2&&phrases[j-2]==phrases[j])++contexts[{tokens[j-2],tokens[j-1]}][tokens[j]];
    }
    variation=entropy(counts);double support=0,conditional=0;
    for(const auto &[key,next]:contexts){double n=0;for(auto [token,count]:next)n+=count;if(n>=3){support+=n;conditional+=n*entropy(next);}}
    if(support>0)variation+=conditional/support;
    double histogram=variation;variation=0;int predictions=0;
    auto context_size=[](const std::map<int,int> &values){int n=0;for(auto [key,value]:values)n+=value;return n;};
    for(std::size_t j=1;j<tokens.size();++j)if(phrases[j-1]==phrases[j]) {
      const std::map<int,int> *selected=&counts;
      if(context_size(first.at(tokens[j-1]))>=3)selected=&first.at(tokens[j-1]);
      if(j>=2&&phrases[j-2]==phrases[j]) {
        const auto &context=contexts.at({tokens[j-2],tokens[j-1]});
        if(context_size(context)>=3)selected=&context;
      }
      variation+=entropy(*selected);++predictions;
    }
    if(predictions)variation/=predictions;
    if(rhythm_count>0)metrical/=rhythm_count;
    double extra=0, independence_load=0, posture=0, mass=0, independent_onsets=0;
    for(auto &a : multi.at("starts")) if(inside(a.at("time"),t)) {
      extra+=a.at("extra").get<double>();mass+=1;
      posture+=a.at("extra").get<double>()*(std::log2(1+a.at("sameHandSpread").get<double>()/.5)+a.at("roleSwitches").get<double>());
    }
    for(auto &a : multi.at("localSamples")) {
      double a0=a.at("time"), d=overlap(t,end,a0,a0+a.at("seconds").get<double>()*1000)/1000;
      if(d<=0)continue;
      extra+=d*a.at("extra").get<double>();mass+=d;
      independence_load+=d*a.at("extra").get<double>()*a.at("independent").get<double>();
      posture+=d*a.at("extra").get<double>()*std::log2(1+a.at("spread").get<double>()/.5);
    }
    for(auto &a : multi.at("anchoredOnsets")) if(inside(a.at("time"),t)) {
      // The moving finger's normal aim/rate costs are already in other axes.
      // This term describes the extra constraint from its stationary partner.
      independence_load+=1;
      independent_onsets+=1;
    }
    if(mass>0) {extra/=mass;independence_load/=mass;posture/=mass;independent_onsets/=mass;}
    double lead=0, sv=0, count=0;
    for(auto &a : reading.at("visual").at("perNote")) if(inside(a.at("time"),lo)) {
      // Slow scroll by itself has no cost. Late recognition and prediction error do.
      lead+=std::max(0.,1-a.at("clearLeadMs").get<double>()/500);
      sv+=a.at("svError").get<double>();++count;
    }
    if(count>0){lead/=count;sv/=count;}
    if(std::abs(sv)<1e-10)sv=0;
    Pair exposure{};std::array<std::array<double,8>,2> axis_exposure{};
    for(int h=0;h<2;++h) {
      exposure[h]=presses[h]+dt*std::min(1.,occupied[h]);
      work[h]=exposure[h]>0?rate[h]+movement[h]+arc_window[h]/.25+cross[h]+occupied[h]+std::max(0.,occupied[h]-1):0;
      if(presses[h]==0)coord[h]=0;
      axis_exposure[h]={presses[h],exposure[h],aim_count[h],arc_seconds[h],presses[h],exposure[h],mass>0?exposure[h]:0,presses[h]+arc_seconds[h]};
    }
    rows.push_back({{"time",t},{"end",end},{"exposure",exposure},{"rate",rate},
      {"presses",presses},{"occupied",occupied},{"aimCount",aim_count},
      {"axisExposure",axis_exposure},
      {"movement",movement},{"cross",cross},{"aimDistance",aim_bits},{"aimPressure",aim_pressure},
      {"arcSpeed",arc_speed},{"arcTurn",arc_turn},{"coordination",coord},
      {"rhythm",{metrical,variation}},{"rhythmHistogram",histogram},{"multi",{extra,independence_load,posture}},
      {"multiActivation",independent_onsets},{"reading",{lead,sv}},{"work",work}});
  }
  json contacts=json::array(),all_contacts=json::array(),transfers=json::array(),aim_acquisitions=json::array(),motion=json::array(),visual=json::array(),cross_events=json::array(),contact_events=json::array(),routes=json::array();
  for(const auto &r:e.at("contactEvents"))
    contact_events.push_back({r.at("time"),r.at("finger"),r.at("kind"),r.at("x"),r.at("y")});
  for(const auto &r:e.at("scoringRoutes"))
    routes.push_back({r.at("time"),r.at("end"),r.at("finger"),r.at("kind")});
  for(const auto &r:press_actions)
    contacts.push_back({r.at("time"),r.at("hand")=="L"?0:1});
  for(const auto &r:e.at("contactActions"))if(!r.at("hand").is_null())
    all_contacts.push_back({r.at("time"),r.at("hand")=="L"?0:1});
  for(const auto &r:all_aim)if(!r.at("hand").is_null()&&r.at("time").get<double>()>=ctx.chart.start&&r.at("time").get<double>()<=ctx.chart.end) {
    transfers.push_back({r.at("time"),r.at("hand")=="L"?0:1,r.at("bits"),
       r.at("dt").get<double>()>0?.2*r.at("bits").get<double>()/r.at("dt").get<double>():0.,r.at("distance")});
    int type=r.at("targetType")=="ground"?0:r.at("targetType")=="sky"?1:2;
    aim_acquisitions.push_back({r.at("time"),r.at("hand")=="L"?0:1,r.at("distance"),r.at("dt"),r.at("width"),r.at("precisionWeight"),type,r.at("centreDistance")});
  }
  for(const auto &r:motions) {motion.push_back({r.a,r.b,r.hand,r.speed,r.turn});motion_precision.push_back(r.pressure);}
  for(const auto &r:reading.at("visual").at("perNote"))
    visual.push_back({r.at("time"),r.at("kind")=="arc"?1:0,r.at("clearLeadMs"),r.at("svError"),r.at("occludedFraction"),r.at("visibleMs")});
  for(const auto &r:hw.at("events"))if(r.at("crossed").get<bool>()&&!r.at("assisted").get<bool>())
    cross_events.push_back({r.at("time"),r.at("hand")=="L"?0:1});
  return {{"version",facts_version},{"rows",rows},{"requiresMultiFinger",multi.at("requiresMultiFinger")},
          {"ledger",{{"contacts",contacts},{"allContacts",all_contacts},{"transfers",transfers},{"aimAcquisitions",aim_acquisitions},{"motion",motion},{"motionPrecision",motion_precision},{"arcCorners",arc_corners},
                     {"reading",visual},{"readingSpatial",reading.at("visual").at("spatialSymbols")},{"cross",cross_events},{"onsets",note_times},{"tempo",rhythm.at("pattern").at("tempo").at("anchors")},
                     {"contactEvents",contact_events},{"routes",routes},
                     {"multiStarts",multi.at("starts")},{"multiSamples",multi.at("localSamples")},{"multiAnchored",multi.at("anchoredOnsets")}}},
          {"exposureUnit","one classified press or one sustained hand-control second"},
          {"settings",{{"stepMs",250},{"windowMs",2000},{"rhythmWindowMs",4000},
                       {"movementReference",.25},{"aimTimeReferenceSeconds",.2},{"freshArcTouchRestMs",2000},
                       {"workDriver","press-displacement-cross-occupation/bout-end"}}}};
}

bool has_measurements(const json &record,const json &bundle) {
  if(!record.contains("risk")||record.at("risk").value("version","")!=facts_version)return false;
  const auto &facts=record.at("risk"),&f=bundle.at("predictor").at("riskModel").at("formulas");
  std::vector<std::string> required{"contacts","transfers","reading"};
  if(f.value("readingSpatialWeight",0.)>0)required.push_back("readingSpatial");
  auto rhythm=f.value("rhythmWindowMode",std::string("window-4s"));
  if(rhythm=="notes-32"||rhythm=="phrase-32"){required.push_back("onsets");required.push_back("tempo");}
  auto aim=f.value("aimWidthMode",std::string("shared"));
  if(aim=="target-width"||aim=="centred-target"||aim=="precision-width")required.push_back("aimAcquisitions");
  if(f.value("arcControlMode",std::string("angular-rate"))=="normal-acceleration"||f.value("arcTimeMode",std::string("frame"))=="active-control")required.push_back("motion");
  if(f.value("arcControlMode",std::string("angular-rate"))=="geometric-turns") {required.push_back("motion");required.push_back("motionPrecision");required.push_back("arcCorners");}
  if(bundle.at("predictor").at("riskModel").at("total").value("taskExposureMode",std::string("unified"))=="typed")required.push_back("motion");
  if(f.value("workWindowMode",std::string("active-only"))!="active-only")required.push_back("motion");
  auto multi_mode=f.value("multiControlMode",std::string("relative-ratio"));
  if(multi_mode=="independent-rate"||multi_mode=="paired-independent-rate") {required.push_back("multiSamples");required.push_back("multiAnchored");}
  if(f.value("coordinationMode",std::string("variation"))!="variation"||f.value("coordJointWeight",0.)>0)required.push_back("contactEvents");
  for(auto orientation:{0,1}) {
    auto rows=orientation?"mirrorRows":"rows",ledger=orientation?"mirrorLedger":"ledger";
    if(!facts.contains(rows)){if(!orientation)return false;continue;}
    if(facts.at(rows).empty())continue;
    if(!facts.contains(ledger))return false;
    for(const auto &key:required)if(!facts.at(ledger).contains(key))return false;
    if(multi_mode=="paired-independent-rate")for(const auto &sample:facts.at(ledger).at("multiSamples"))if(!sample.contains("independentRate"))return false;
    if(f.value("readingLeadMode",std::string("late-clear"))=="recognition-budget")for(const auto &row:facts.at(ledger).at("reading"))if(row.size()<6)return false;
    if(aim=="centred-target")for(const auto &row:facts.at(ledger).at("aimAcquisitions"))if(row.size()<8)return false;
  }
  return true;
}

json score(const json &record,const json &bundle,bool include_series) {
  if(!has_measurements(record,bundle))throw std::invalid_argument("Risk measurements are incomplete; re-extract the AFF with the selected measurement policy");
  const auto &facts=record.at("risk"),&m=bundle.at("predictor").at("riskModel"),
             &f=m.at("formulas"),&total=m.at("total"),&pars=m.at("parameters");
  std::string curvature_mode=total.value("curvatureMode",std::string("shared"));
  if(curvature_mode!="shared"&&curvature_mode!="per-axis")throw std::invalid_argument("Unknown mechanism curvature");
  bool per_axis=curvature_mode=="per-axis",independent_density=total.value("densityCurvature",std::string("linear"))=="independent";
  std::string multi_response=total.value("multiResponse",std::string("power"));
  if(multi_response!="power"&&multi_response!="presence-severity")throw std::invalid_argument("Unknown multi-finger cost response");
  bool presence=multi_response=="presence-severity";
  std::string mechanism_response=total.value("mechanismResponse",std::string("power"));
  if(mechanism_response!="power"&&mechanism_response!="anchored-hinge"&&mechanism_response!="shifted-power"&&mechanism_response!="linear-tail-power"&&mechanism_response!="anchor-spline")throw std::invalid_argument("Unknown mechanism response");
  if(presence&&(!per_axis||mechanism_response!="power"||total.value("normalization",std::string("linear"))!="linear"))throw std::invalid_argument("Presence/severity requires per-axis power response in linear human units");
  bool hinge=mechanism_response=="anchored-hinge",shifted=mechanism_response=="shifted-power",tail=mechanism_response=="linear-tail-power",spline=mechanism_response=="anchor-spline";
  std::array<bool,8> finite_slope{};
  for(const auto &axis:total.value("finiteSlopeAxes",json::array())) {
    auto it=std::find(axes.begin(),axes.end(),axis.get<std::string>());
    if(it==axes.end()||*it=="endurance"||!per_axis||mechanism_response!="power"||presence)throw std::invalid_argument("Invalid finite-slope axis");
    auto k=std::size_t(it-axes.begin());if(finite_slope[k])throw std::invalid_argument("Duplicate finite-slope axis");finite_slope[k]=true;
  }
  if(facts.at("version")!=facts_version || pars.size()!=std::size_t((spline?34:per_axis?20:14)+int(independent_density)))
    throw std::invalid_argument("Risk facts or parameter count mismatch; re-extract AFF");
  std::array<double,8> weights{},refs{},scales{};scales.fill(1);
  for(std::size_t k=0;k<8;++k) {
    weights[k]=pars.at(k);refs[k]=m.at("reference").at(axes[k]);
    if(record.contains("riskAxisScales"))scales[k]=record.at("riskAxisScales").at(k);
    if(!std::isfinite(weights[k])||weights[k]<0||!std::isfinite(refs[k])||refs[k]<=0||
       !std::isfinite(scales[k])||scales[k]<0)throw std::invalid_argument("Invalid risk unit/weight");
  }
  auto coupling=total.value("fatigueCoupling",std::string("risk-mixture"));
  if(coupling!="risk-mixture"&&coupling!="local-load")throw std::invalid_argument("Unknown fatigue coupling");
  bool local_load=coupling=="local-load";
  auto task_mode=total.value("taskExposureMode",std::string("unified"));
  if(task_mode!="unified"&&task_mode!="typed"&&task_mode!="arc-control")throw std::invalid_argument("Unknown task exposure mode");
  bool typed=task_mode=="typed";
  double basic_task_cost=total.value("basicTaskCost",0.);
  if(!std::isfinite(basic_task_cost)||basic_task_cost<0)throw std::invalid_argument("Invalid basic task cost");
  if(!local_load&&weights[1]>1)throw std::invalid_argument("Fatigue risk mixture must remain between fresh and loaded risk");
  double compound=pars.at(8),exponent=pars.at(9),a=pars.at(10),b=pars.at(11),
         tau=f.at("fatigueTauSeconds"),fresh=f.at("freshWindowSeconds"),
         movement_weight=f.value("workMovementWeight",1.),constraint_weight=f.value("workConstraintWeight",1.),
         arc_work_weight=f.value("workArcWeight",movement_weight),curvature=pars.at(13);
  if(!std::isfinite(compound)||compound<0||!std::isfinite(exponent)||exponent<=0||
     !std::isfinite(a)||a<=0||!std::isfinite(b)||b<=0||tau<=0||fresh<0||
     !std::isfinite(pars.at(12).get<double>())||pars.at(12).get<double>()<=0||
     !std::isfinite(movement_weight)||movement_weight<0||!std::isfinite(constraint_weight)||constraint_weight<0||
     !std::isfinite(arc_work_weight)||arc_work_weight<0||!std::isfinite(curvature)||curvature<=0)
    throw std::invalid_argument("Invalid risk conversion");
  constexpr std::array<bool,8> physical{true,false,true,true,false,true,true,false};
  std::vector<const json*> branches{&facts.at("rows")};
  if(facts.contains("mirrorRows"))branches.push_back(&facts.at("mirrorRows"));
  std::array<double,8> intensity{},burden{},single{},allocation{},normalized{},fresh_derivative{},loaded_derivative{};
  std::string aggregation=total.value("riskAggregation",std::string("sum"));
  if(total.value("riskCombination",std::string("local-compound"))!="local-compound")throw std::invalid_argument("The requested risk combination is not implemented by the AFF presentation scorer");
  if(aggregation!="sum"&&aggregation!="exposure-mean")throw std::invalid_argument("Unknown risk aggregation");
  double exposure_normalization_power=total.value("exposureNormalizationPower",0.);
  if(!std::isfinite(exposure_normalization_power)||exposure_normalization_power<0||exposure_normalization_power>1||(exposure_normalization_power>0&&aggregation!="sum"))throw std::invalid_argument("Invalid exposure normalization power");
  std::string density_curvature=total.value("densityCurvature",std::string("linear"));
  if(density_curvature!="linear"&&density_curvature!="shared"&&density_curvature!="independent")throw std::invalid_argument("Unknown density curvature");
  if(independent_density&&(!per_axis||mechanism_response!="power"||!std::isfinite(pars.at(20).get<double>())||pars.at(20).get<double>()<=0))throw std::invalid_argument("Invalid independent density response");
  if((hinge||shifted||tail||spline)&&(!per_axis||density_curvature!="linear"))throw std::invalid_argument("Anchored response requires per-axis shapes and linear density");
  std::string cognitive_curvature=total.value("cognitiveCurvature",std::string("shared"));
  if(cognitive_curvature!="shared"&&cognitive_curvature!="linear")throw std::invalid_argument("Unknown cognitive curvature");
  if(per_axis&&cognitive_curvature!="shared")throw std::invalid_argument("Conflicting mechanism curvature");
  std::array<double,8> response_curvatures;response_curvatures.fill(curvature);
  if(per_axis&&!spline)for(int k=2;k<8;++k)response_curvatures[k]=pars.at(12+k);
  for(double value:response_curvatures)if(!std::isfinite(value)||value<=0)throw std::invalid_argument("Invalid mechanism curvature");
  if(spline)for(std::size_t k=13;k<pars.size();++k)if(!std::isfinite(pars.at(k).get<double>())||pars.at(k).get<double>()<=0)throw std::invalid_argument("Invalid response slope ratio");
  std::string endurance_summary=f.value("enduranceSummary",std::string("rms"));
  if(endurance_summary!="rms"&&endurance_summary!="peak")throw std::invalid_argument("Unknown endurance intensity");
  std::string endurance_readout=f.value("enduranceReadout",std::string("work"));
  if(endurance_readout!="work"&&endurance_readout!="physical"&&endurance_readout!="state")throw std::invalid_argument("Unknown endurance readout");
  std::string fatigue_normalization=total.value("fatigueNormalization",std::string("raw"));
  if(fatigue_normalization!="raw"&&fatigue_normalization!="reference")throw std::invalid_argument("Unknown fatigue normalization");
  if(fatigue_normalization=="reference"&&endurance_readout!="state")throw std::invalid_argument("Reference fatigue normalization requires an independent state readout");
  std::string fatigue_response=f.value("fatigueResponse",std::string("absolute"));
  if(fatigue_response!="absolute"&&fatigue_response!="relative")throw std::invalid_argument("Unknown fatigue response");
  std::string arc_mode=f.value("arcControlMode",std::string("angular-rate")),
              reading_mode=f.value("readingLeadMode",std::string("late-clear")),
              dynamics=f.value("fatigueDynamics",std::string("single")),
              multi_mode=f.value("multiControlMode",std::string("relative-ratio")),
              aim_mode=f.value("aimWidthMode",std::string("shared")),
              coord_mode=f.value("coordinationMode",std::string("variation"));
  if(arc_mode!="angular-rate"&&arc_mode!="normal-acceleration"&&arc_mode!="geometric-turns")throw std::invalid_argument("Unknown arc control mode");
  std::string arc_time=f.value("arcTimeMode",std::string("frame"));
  if(arc_time!="frame"&&arc_time!="active-control")throw std::invalid_argument("Unknown Arc control time");
  if(arc_mode=="geometric-turns"&&arc_time!="active-control")throw std::invalid_argument("Geometric Arc turns require active control time");
  if(reading_mode!="late-clear"&&reading_mode!="occlusion-union"&&reading_mode!="recognition-budget")throw std::invalid_argument("Unknown reading lead mode");
  double reading_spatial_weight=f.value("readingSpatialWeight",0.);
  if(!std::isfinite(reading_spatial_weight)||reading_spatial_weight<0)throw std::invalid_argument("Invalid spatial reading weight");
  double reading_memory=f.value("readingMemoryCredit",0.);
  if(!std::isfinite(reading_memory)||reading_memory<0||reading_memory>1)throw std::invalid_argument("Invalid recognition memory credit");
  double reading_threshold=f.value("readingThreshold",0.);
  if(!std::isfinite(reading_threshold)||reading_threshold<0)throw std::invalid_argument("Invalid reading threshold");
  std::string reading_threshold_mode=f.value("readingThresholdMode",std::string("window"));
  if(reading_threshold_mode!="window"&&reading_threshold_mode!="event")throw std::invalid_argument("Unknown recognition threshold mode");
  if(dynamics!="single"&&dynamics!="asymmetric")throw std::invalid_argument("Unknown fatigue dynamics");
  std::string fatigue_activation=f.value("fatigueActivation",std::string("load-threshold"));
  if(fatigue_activation!="load-threshold"&&fatigue_activation!="state-reserve")throw std::invalid_argument("Unknown fatigue activation");
  double fatigue_exponent=f.value("fatigueLoadExponent",2.);
  if(fatigue_exponent!=1&&fatigue_exponent!=2)throw std::invalid_argument("Fatigue load exponent must be one or two");
  std::string fatigue_driver=f.value("fatigueDriver",std::string("excess-power"));
  if(fatigue_driver!="excess-power"&&fatigue_driver!="excess-fraction"&&fatigue_driver!="saturating-power")throw std::invalid_argument("Unknown fatigue driver");
  if((fatigue_driver=="excess-fraction"||fatigue_driver=="saturating-power")&&(fatigue_activation!="load-threshold"||fatigue_response!="absolute"))throw std::invalid_argument("Fractional workload uses a direct bounded state");
  std::string work_window=f.value("workWindowMode",std::string("active-only"));
  if(work_window!="active-only"&&work_window!="continuous-estimate"&&work_window!="task-continuous")throw std::invalid_argument("Unknown work-window mode");
  std::string grace_mode=f.value("fatigueGraceMode",std::string("lag"));
  if(grace_mode!="lag"&&grace_mode!="capacity")throw std::invalid_argument("Unknown fatigue grace mode");
  double grace_reserve=0;
  if(grace_mode=="capacity") {
    if((fatigue_driver!="excess-fraction"&&fatigue_driver!="saturating-power")||fatigue_response!="absolute")throw std::invalid_argument("Capacity grace requires a bounded workload and direct state");
    grace_reserve=-std::expm1(-fresh/tau);fresh=0;
  }
  if(multi_mode!="relative-ratio"&&multi_mode!="independent-rate"&&multi_mode!="paired-independent-rate")throw std::invalid_argument("Unknown multi control mode");
  if(aim_mode!="shared"&&aim_mode!="target-width"&&aim_mode!="centred-target"&&aim_mode!="precision-width")throw std::invalid_argument("Unknown acquisition width mode");
  std::string aim_precision=f.value("aimPrecisionMode",std::string("projected"));
  if(aim_precision!="projected"&&aim_precision!="target-type")throw std::invalid_argument("Unknown acquisition precision mode");
  std::string aim_response=f.value("aimResponse",std::string("raw"));
  if(aim_response!="raw"&&aim_response!="deadline"&&aim_response!="capacity-ratio")throw std::invalid_argument("Unknown aim response");
  double aim_capacity=f.value("aimCapacity",0.);
  if(aim_response!="raw"&&(!std::isfinite(aim_capacity)||aim_capacity<0))throw std::invalid_argument("Invalid aim capacity");
  bool split_multi=f.contains("multiAnchoredWeight");double anchored_weight=f.value("multiAnchoredWeight",0.);
  if(split_multi&&((multi_mode!="independent-rate"&&multi_mode!="paired-independent-rate")||!std::isfinite(anchored_weight)||anchored_weight<0))throw std::invalid_argument("Invalid separate anchored control weight");
  if(coord_mode!="variation"&&coord_mode!="hand-patterns")throw std::invalid_argument("Unknown hand pattern mode");
  double recovery=f.value("fatigueRecoverySeconds",tau);
  if(dynamics=="asymmetric"&&(!std::isfinite(recovery)||recovery<=0||recovery>tau))
    throw std::invalid_argument("Recovery must be no slower than loading");
  double r0=0,r1=0,base_risk=0,base_allocation=0,exposure_sum=0,raw_exposure_sum=0;
  json hotspots=json::array(),series=json::array();
  for(std::size_t orientation=0;orientation<branches.size();++orientation) {
    const auto &rows=*branches[orientation];std::size_t n=rows.size();
    for(const auto &r:rows) {
      double start=r.at("time"),end=r.at("end");
      if(!std::isfinite(start)||!std::isfinite(end)||end<start)throw std::invalid_argument("Invalid risk time interval");
      for(auto key:{"exposure","presses","rate","occupied","aimDistance","aimPressure","aimCount",
                    "movement","cross","arcSpeed","arcTurn","coordination","rhythm","multi","reading","work"})
        for(const auto &entry:r.at(key)) {
          double value=entry;if(!std::isfinite(value)||value<0)throw std::invalid_argument("Invalid risk facts");
        }
      for(const auto &hand:r.at("axisExposure"))for(const auto &entry:hand) {
        double value=entry;if(!std::isfinite(value)||value<0)throw std::invalid_argument("Invalid mechanism opportunity");
      }
    }
    std::vector<Pair> driver(n),powers(n),states(n+1),hazards(n+1),rates(n);std::vector<double> edges(n+1);
    if(n)edges[0]=rows.at(0).at("time");
    for(std::size_t i=0;i<n;++i)edges[i+1]=rows.at(i).at("end");
    std::vector<Pair> arc_work_window(n);
    if(n&&work_window!="active-only") {
      for(const auto &event:facts.at(orientation?"mirrorLedger":"ledger").at("motion")) {
        double start=std::max(edges.front(),event.at(0).get<double>()),end=event.at(1),speed=event.at(3);int hand=event.at(2);
        if(!std::isfinite(start)||!std::isfinite(end)||!std::isfinite(speed)||speed<0||hand<0||hand>1)throw std::invalid_argument("Invalid work motion ledger");
        if(end<=start)continue;
        auto first=std::max(std::ptrdiff_t(0),std::upper_bound(edges.begin(),edges.end(),start)-edges.begin()-1);
        for(std::size_t frame=first;frame<n&&edges[frame+1]-2000<end;++frame)
          arc_work_window[frame][hand]+=speed*overlap(edges[frame+1]-2000,edges[frame+1],start,end)/2000/.25;
      }
    }
    for(std::size_t i=0;i<n;++i) {
      const auto &r=rows.at(i);edges[i+1]=r.at("end");
      double seconds=(edges[i+1]-edges[i])/1000;
      for(int h=0;h<2;++h) {
        double rate=r.at("rate").at(h),move=r.at("movement").at(h),held=r.at("occupied").at(h),
               constraint=r.at("cross").at(h).get<double>()+held+std::max(0.,held-1),
               arc=work_window!="active-only"?arc_work_window[i][h]:std::max(0.,r.at("work").at(h).get<double>()-rate-move-constraint),
               power=(work_window=="continuous-estimate"||(work_window=="task-continuous"?r.at("exposure").at(0).get<double>()+r.at("exposure").at(1).get<double>()>0:r.at("exposure").at(h).get<double>()>0))?rate+movement_weight*move+arc_work_weight*arc+constraint_weight*constraint:0,
               reference=f.at("workReference"),threshold=fatigue_activation=="state-reserve"?0:f.at("fatigueThreshold").get<double>();
        powers[i][h]=power;
        double u=power<=reference*threshold?0:std::max(0.,power/reference-threshold);
        driver[i][h]=fatigue_driver=="saturating-power"?(power>0?std::pow(power/(power+reference*threshold),2):0):fatigue_driver=="excess-fraction"?(power>0?std::max(0.,power-reference*threshold)/power:0):std::pow(u,fatigue_exponent);
        rates[i][h]=1/(dynamics=="asymmetric"&&driver[i][h]<states[i][h]?recovery:tau);
        double decay=std::exp(-seconds*rates[i][h]);
        states[i+1][h]=states[i][h]*decay+driver[i][h]*(1-decay);
        hazards[i+1][h]=hazards[i][h]+seconds*rates[i][h];
      }
    }
    std::array<double,8> opportunity_sum{},squares{};double fatigue_peak=0;
    std::vector<Pair> aim_values(n),aim_counts(n);
    std::vector<Pair> burst_values(n),burst_counts(n);
    std::string burst_mode=f.value("burstRateMode",std::string("window-2s"));
    if(burst_mode!="window-2s"&&burst_mode!="supported-press"&&burst_mode!="weighted-support")throw std::invalid_argument("Unknown burst cadence");
    if((burst_mode=="supported-press"||burst_mode=="weighted-support")&&n) {
      const auto &contacts=facts.at(orientation?"mirrorLedger":"ledger").at("contacts");
      std::array<std::vector<double>,2> times;
      for(const auto &event:contacts) {
        double time=event.at(0);int hand=event.at(1);
        if(!std::isfinite(time)||time<edges[0]||time>edges.back()||hand<0||hand>1)
          throw std::invalid_argument("Invalid press ledger");
        times[hand].push_back(time);
      }
      for(int hand=0;hand<2;++hand) {
        auto &t=times[hand];std::sort(t.begin(),t.end());std::vector<double> cadence(t.size());
        bool weighted=burst_mode=="weighted-support";
        for(std::size_t i=0;i+(weighted?1:3)<t.size();++i)for(std::size_t j=i+1;j<t.size();++j) {
          double span=t[j]-t[i];if(span>1000||t[j]-t[j-1]>500)break;
          if(!weighted&&j-i<3)continue;
          double rate=(j-i)*1000/std::max(150.,span);
          double value=weighted?std::min(1.,double(j-i)/3)*std::pow(std::max(0.,rate-f.at("burstThreshold").get<double>()),f.at("burstExponent").get<double>()):rate;
          for(std::size_t k=i;k<=j;++k)cadence[k]=std::max(cadence[k],value);
        }
        for(std::size_t i=0;i<t.size();++i) {
          auto index=std::min(n-1,std::size_t(std::upper_bound(edges.begin(),edges.end(),t[i])-edges.begin()-1));
          burst_values[index][hand]+=weighted?cadence[i]:std::pow(std::max(0.,cadence[i]-f.at("burstThreshold").get<double>()),f.at("burstExponent").get<double>());
          burst_counts[index][hand]+=1;
        }
      }
    }
    if(facts.contains(orientation?"mirrorLedger":"ledger")&&n) {
      for(const auto &event:facts.at(orientation?"mirrorLedger":"ledger").at(aim_mode!="shared"?"aimAcquisitions":"transfers")) {
        double time=event.at(0),bits=event.at(2),pressure=event.at(3);
        int hand=event.at(1);
        double ratio=bits>0?pressure/bits:0;
        if(aim_mode!="shared") {
          double distance=event.at(aim_mode=="centred-target"?7:2),dt=event.at(3),width=event.at(4),precision=event.at(5);int type=event.at(6);
          if(!std::isfinite(distance)||!std::isfinite(dt)||!std::isfinite(width)||!std::isfinite(precision)||
             distance<0||dt<0||width<=0||precision<=0||type<0||type>2)throw std::invalid_argument("Invalid target acceptance width");
          double actual_width=width*(type==0?.4:1.);
          if(aim_precision=="target-type")precision=type==0?1.:type==1?.98:.96;
          bits=precision*std::log2(1+distance/actual_width);
          if(aim_mode=="precision-width")bits*=1+f.value("aimPrecisionWeight",0.)*std::max(0.,std::log2(.5/actual_width));
          ratio=dt>0?.2/dt:0;pressure=bits*ratio;
        }
        if(!std::isfinite(time)||!std::isfinite(bits)||!std::isfinite(pressure)||bits<0||pressure<0||hand<0||hand>1||time<edges[0]||time>edges.back())
          throw std::invalid_argument("Invalid acquisition ledger");
        auto index=std::min(n-1,std::size_t(std::upper_bound(edges.begin(),edges.end(),time)-edges.begin()-1));
        if(aim_response=="deadline")bits=std::max(0.,bits-(ratio>0?.2*aim_capacity/ratio:0));
        if(aim_response=="capacity-ratio") {
          double capacity=ratio>0?.2*aim_capacity/ratio:0;
          bits=bits+capacity>0?bits*bits/(bits+capacity):0;
        }
        aim_values[index][hand]+=bits>0?bits*std::pow(ratio,f.at("aimTimeExponent").get<double>()):0;
        aim_counts[index][hand]+=1;
      }
    }
    std::vector<Pair> rhythm_values(n);
    std::string rhythm_mode=f.value("rhythmWindowMode",std::string("window-4s"));
    if((rhythm_mode=="notes-32"||rhythm_mode=="phrase-32")&&n)rhythm_values=note_rhythm(facts.at(orientation?"mirrorLedger":"ledger"),rows,rhythm_mode=="phrase-32");
    else if(rhythm_mode=="window-4s")for(std::size_t i=0;i<n;++i)
      rhythm_values[i]={rows.at(i).at("rhythm").at(0),rows.at(i).at("rhythm").at(1)};
    else if(rhythm_mode!="notes-32"&&rhythm_mode!="phrase-32")throw std::invalid_argument("Unknown rhythm window");
    std::vector<Pair> reading_values(n);std::vector<std::size_t> reading_counts(n);std::vector<double> spatial_values(n);
    if(reading_spatial_weight>0&&n) {
      std::vector<double> times,queries;std::vector<std::array<int64_t,4>> codes;
      for(const auto &event:facts.at(orientation?"mirrorLedger":"ledger").at("readingSpatial")) {
        times.push_back(event.at(0));codes.push_back({event.at(1),event.at(2),event.at(3),event.at(4)});
      }
      for(const auto &row:rows)queries.push_back(row.at("end"));
      spatial_values=spatial_profile(times,codes,queries);
    }
    std::vector<double> coord_tempo(n),coord_joint(n);
    if((coord_mode=="hand-patterns"||f.value("coordJointWeight",0.)>0)&&n) {
      std::array<std::vector<double>,2> clicks;
      for(const auto &event:facts.at(orientation?"mirrorLedger":"ledger").at("contactEvents")) {
        if(event.at(1).is_null()||event.at(1).get<int>()<0)continue;
        const auto &kind=event.at(2);if(kind!="ground"&&kind!="sky"&&kind!="hold")continue;
        clicks[event.at(1).get<int>()%2].push_back(event.at(0));
      }
      for(auto &times:clicks) {
        std::sort(times.begin(),times.end());std::vector<double> unique;
        for(double t:times)if(unique.empty()||t-unique.back()>2)unique.push_back(t);
        times=std::move(unique);
      }
      std::vector<double> joint_times;std::vector<int> joint_masks;
      if(f.value("coordJointWeight",0.)>0) {
        std::map<double,int> ordered;
        for(int hand=0;hand<2;++hand)for(double time:clicks[hand])ordered[time]|=1<<hand;
        for(auto [time,mask]:ordered) {
          if(!joint_times.empty()&&time-joint_times.back()<=2)joint_masks.back()|=mask;
          else {joint_times.push_back(time);joint_masks.push_back(mask);}
        }
      }
      for(std::size_t frame=0;frame<n;++frame) {
        if(f.value("coordJointWeight",0.)>0) {
          double end=edges[frame+1];auto lo=std::lower_bound(joint_times.begin(),joint_times.end(),std::max(edges.front(),end-2000));
          auto hi=frame+1==n?std::upper_bound(joint_times.begin(),joint_times.end(),end):std::lower_bound(joint_times.begin(),joint_times.end(),end);
          int both=0;for(auto it=lo;it!=hi;++it)both+=joint_masks[it-joint_times.begin()]==3;
          double fraction=hi>lo?double(both)/(hi-lo):0;coord_joint[frame]=4*fraction*(1-fraction);
        }
        if(coord_mode!="hand-patterns")continue;
        Pair means{};bool supported=true;
        for(int hand=0;hand<2;++hand) {
          const auto &times=clicks[hand];double end=edges[frame+1],sum=0;int count=0;
          auto lo=std::lower_bound(times.begin(),times.end(),std::max(edges.front(),end-2000));
          auto hi=frame+1==n?std::upper_bound(times.begin(),times.end(),end):std::lower_bound(times.begin(),times.end(),end);
          for(auto it=lo;it!=hi;++it)if(it!=lo) {double gap=*it-*std::prev(it);if(gap>2&&gap<1000){sum+=gap;++count;}}
          if(count<2){supported=false;break;}means[hand]=sum/count;
        }
        if(supported)coord_tempo[frame]=2*std::min(means[0],means[1])/(means[0]+means[1])*std::abs(std::log2(means[0]/means[1]));
      }
    }
    std::vector<double> multi_independent(n),multi_activation(n);
    if((multi_mode=="independent-rate"||multi_mode=="paired-independent-rate")&&n) {
      const auto &ledger=facts.at(orientation?"mirrorLedger":"ledger");
      for(const auto &sample:ledger.at("multiSamples")) {
        double start=sample.at("time"),seconds=sample.at("seconds"),extra=sample.at("extra"),
               independent=sample.at("independent"),rms=sample.at("rms"),end=start+seconds*1000;
        if(!std::isfinite(start)||!std::isfinite(seconds)||!std::isfinite(extra)||!std::isfinite(independent)||
           !std::isfinite(rms)||seconds<0||extra<0||independent<0||rms<0)throw std::invalid_argument("Invalid independent finger control");
        double demand=multi_mode=="paired-independent-rate"?sample.at("independentRate").get<double>():extra*independent*std::log2(1+rms/.5);
        if(!std::isfinite(demand)||demand<0)throw std::invalid_argument("Invalid same-pair finger control");
        auto first=std::max(std::ptrdiff_t(0),std::upper_bound(edges.begin(),edges.end(),start)-edges.begin()-1);
        for(std::size_t frame=first;frame<n&&edges[frame]<end;++frame) {
          double dt=edges[frame+1]-edges[frame];
          if(dt>0)multi_independent[frame]+=overlap(edges[frame],edges[frame+1],start,end)/dt*demand;
        }
      }
      std::vector<double> activation_times;
      for(const auto &event:ledger.at("multiAnchored")) {
        double time=event.at("time");if(!std::isfinite(time))throw std::invalid_argument("Invalid independent activation");
        if(time<edges.front()||time>edges.back())continue;
        activation_times.push_back(time);
      }
      std::sort(activation_times.begin(),activation_times.end());
      for(std::size_t frame=0;frame<n;++frame)if(rows.at(frame).at("multi").at(0).get<double>()>0) {
        double end=edges[frame+1];auto lo=std::lower_bound(activation_times.begin(),activation_times.end(),end-2000);
        auto hi=frame+1==n?std::upper_bound(activation_times.begin(),activation_times.end(),end):std::lower_bound(activation_times.begin(),activation_times.end(),end);
        multi_activation[frame]=double(hi-lo)/2;
        if(!split_multi)multi_independent[frame]+=f.value("multiActivationSeconds",.2)*multi_activation[frame];
      }
    }
    std::vector<Pair> arc_acceleration(n);
    if(arc_mode=="normal-acceleration"&&arc_time=="frame"&&n) {
      for(const auto &event:facts.at(orientation?"mirrorLedger":"ledger").at("motion")) {
        double start=event.at(0),end=event.at(1),speed=event.at(3),angular=event.at(4);int hand=event.at(2);
        if(!std::isfinite(start)||!std::isfinite(end)||!std::isfinite(speed)||!std::isfinite(angular)||
           end<start||speed<0||angular<0||hand<0||hand>1)throw std::invalid_argument("Invalid arc motion ledger");
        auto first=std::max(std::ptrdiff_t(0),std::upper_bound(edges.begin(),edges.end(),start)-edges.begin()-1);
        for(std::size_t frame=first;frame<n&&edges[frame]<end;++frame) {
          double dt=edges[frame+1]-edges[frame];
          if(dt>0)arc_acceleration[frame][hand]+=overlap(edges[frame],edges[frame+1],start,end)/dt*speed*angular;
        }
      }
    }
    std::array<std::vector<Pair>,4> active_motion;
    if((arc_time=="active-control"||typed)&&n)active_motion=active_arc_moments(facts.at(orientation?"mirrorLedger":"ledger"),edges,arc_mode=="geometric-turns");
    std::vector<Pair> geometric_turns(n);
    if(arc_mode=="geometric-turns"&&n)for(const auto &event:facts.at(orientation?"mirrorLedger":"ledger").at("arcCorners")) {
      double time=event.at(0),weight=event.at(2);int hand=event.at(1);
      if(!std::isfinite(time)||!std::isfinite(weight)||weight<0||hand<0||hand>1)throw std::invalid_argument("Invalid geometric Arc corner");
      for(std::size_t frame=0;frame<n;++frame)if(time>=edges[frame+1]-2000&&(time<edges[frame+1]||(frame+1==n&&time==edges[frame+1])))geometric_turns[frame][hand]+=weight/2;
    }
    if(facts.contains(orientation?"mirrorLedger":"ledger")) {
      const auto &events=facts.at(orientation?"mirrorLedger":"ledger").at("reading");
      std::vector<double> times;
      std::vector<Pair> prefix(1);
      times.reserve(events.size());prefix.reserve(events.size()+1);
      for(const auto &event:events) {
        double time=event.at(0),lead=event.at(2),sv=event.at(3);
        if(!std::isfinite(time)||!std::isfinite(lead)||!std::isfinite(sv)||lead<0||sv<0||
           (!times.empty()&&time<times.back()))throw std::invalid_argument("Invalid recognition ledger");
        double weight=event.at(1).get<int>()==1?f.value("readingArcWeight",1.):1.;
        double deficit=std::max(0.,1-lead/500);
        if(reading_mode=="occlusion-union"||reading_mode=="recognition-budget") {
          double occlusion=event.at(4);
          if(!std::isfinite(occlusion)||occlusion<0||occlusion>1)throw std::invalid_argument("Invalid occlusion fraction");
          if(reading_mode=="recognition-budget") {
            double visible=event.at(5);
            if(!std::isfinite(visible)||visible<0)throw std::invalid_argument("Invalid visible time");
            double clear=visible*(1-occlusion),effective=lead+reading_memory*std::max(0.,clear-lead);
            deficit=std::max(0.,1-effective/500);
          } else deficit=1-(1-deficit)*(1-occlusion);
        }
        times.push_back(time);
        double recognition=weight*deficit;
        if(reading_threshold_mode=="event")recognition=std::max(0.,recognition-reading_threshold);
        prefix.push_back({prefix.back()[0]+recognition,prefix.back()[1]+sv});
      }
      for(std::size_t i=0;i<n;++i) {
        double end=rows.at(i).at("end");
        auto lo=std::lower_bound(times.begin(),times.end(),end-2000)-times.begin();
        auto hi=(i+1==n?std::upper_bound(times.begin(),times.end(),end):std::lower_bound(times.begin(),times.end(),end))-times.begin();
        reading_counts[i]=hi-lo;
        if(hi>lo)for(int j=0;j<2;++j)reading_values[i][j]=(prefix[hi][j]-prefix[lo][j])/(hi-lo);
      }
    } else for(std::size_t i=0;i<n;++i)
      reading_values[i]={rows.at(i).at("reading").at(0),rows.at(i).at("reading").at(1)};
    for(std::size_t i=0;i<n;++i) {
      const auto &r=rows.at(i);double spot0=0,spot1=0;Pair hand_history{},hand_endurance{};
      for(int h=0;h<2;++h) {
        double raw_exposure=r.at("exposure").at(h),presses=r.at("presses").at(h);
        double history=0,cutoff=edges[i+1]-fresh*1000;
        if(cutoff>edges[0]) {
          auto j=std::min(n-1,std::size_t(std::upper_bound(edges.begin(),edges.end(),cutoff)-edges.begin()-1));
          double seconds=(cutoff-edges[j])/1000,decay=std::exp(-seconds*rates[j][h]);
          double retained=dynamics=="asymmetric"?std::exp(-(hazards[i+1][h]-hazards[j][h]-seconds*rates[j][h])):std::exp(-fresh/tau);
          history=(states[j][h]*decay+driver[j][h]*(1-decay))*retained;
        }
        if(grace_mode=="capacity")history=std::max(0.,(history-grace_reserve)/(1-grace_reserve));
        else if(fatigue_activation=="state-reserve") {
          double threshold=f.at("fatigueThreshold"),excess=std::max(0.,history-threshold);
          double denominator=history+driver[i][h]+threshold;
          history=fatigue_response=="relative"?(denominator>0?excess/denominator:0):excess;
        } else if(fatigue_response=="relative") {
          double threshold=f.at("fatigueThreshold");
          double denominator=history+driver[i][h]+std::pow(threshold,fatigue_exponent);
          history=denominator>0?history/denominator:0;
        }
        history*=scales[1];
        double normalized_history=history,history_derivative=history;
        if(fatigue_normalization=="reference") {
          normalized_history=history/refs[1];history_derivative=normalized_history;
        }
        double effective_history=normalized_history*(local_load?weights[1]:1),
               effective_history_derivative=history_derivative*(local_load?weights[1]:1);
        hand_history[h]=history;
        std::array<double,8> q{},terms{},loaded{},term_derivatives{};
        double rate=r.at("presses").at(h).get<double>()>0?r.at("rate").at(h).get<double>():0;
        q[0]=std::pow(std::max(0.,rate-f.at("burstThreshold").get<double>()),f.at("burstExponent").get<double>());
        if(burst_mode=="supported-press"||burst_mode=="weighted-support")q[0]=burst_counts[i][h]>0?burst_values[i][h]/burst_counts[i][h]:0;
        q[1]=history*powers[i][h]/f.at("workReference").get<double>();
        if(endurance_readout=="state")q[1]=history;
        q[2]=aim_counts[i][h]>0?aim_values[i][h]/aim_counts[i][h]:0;
        q[3]=r.at("arcSpeed").at(h).get<double>()+f.at("arcTurnWeight").get<double>()*
          (arc_mode=="normal-acceleration"?arc_acceleration[i][h]:r.at("arcTurn").at(h).get<double>());
        if(arc_time=="active-control")q[3]=active_motion[0][i][h]+f.at("arcTurnWeight").get<double>()*active_motion[arc_mode=="normal-acceleration"?2:1][i][h];
        if(arc_mode=="geometric-turns")q[3]=active_motion[0][i][h]+f.at("arcTurnWeight").get<double>()*(active_motion[3][i][h]>0?geometric_turns[i][h]:0);
        q[4]=presses>0?rhythm_values[i][0]+f.at("rhythmVariationWeight").get<double>()*rhythm_values[i][1]:0;
        double left_speed=r.at("arcSpeed").at(0),right_speed=r.at("arcSpeed").at(1),
               left_turn=r.at("arcTurn").at(0),right_turn=r.at("arcTurn").at(1),
               independent_motion=std::min(1.,left_speed/.5)*std::min(1.,right_speed/.5)*
                                  std::abs(left_turn-right_turn)/(left_turn+right_turn+1);
        q[5]=r.at("coordination").at(h).get<double>()+f.value("coordMotionWeight",0.)*independent_motion;
        if(presses>0)q[5]+=coord_tempo[i]+f.value("coordJointWeight",0.)*coord_joint[i];
        for(int j=0;j<3;++j)q[6]+=f.at("multiWeights").at(j).get<double>()*
          (j==1&&(multi_mode=="independent-rate"||multi_mode=="paired-independent-rate")?multi_independent[i]:r.at("multi").at(j).get<double>());
        if(split_multi)q[6]+=anchored_weight*multi_activation[i];
        double lead=reading_values[i][0],sv=reading_values[i][1];
        if(std::abs(sv)<1e-10)sv=0;
        double threshold=reading_threshold_mode=="event"&&facts.contains(orientation?"mirrorLedger":"ledger")?0:reading_threshold;
        q[7]=std::max(0.,lead-threshold)+f.at("readingSVWeight").get<double>()*sv+reading_spatial_weight*spatial_values[i]*(reading_counts[i]>0);
        if(endurance_readout=="physical") {
          double maximum=0;
          for(std::size_t k=0;k<8;++k)if(physical[k]) {
            double unit=f.at("fatigueChallengeReferences").at(axes[k]);
            if(!std::isfinite(unit)||unit<=0)throw std::invalid_argument("Invalid fatigue challenge unit");
            maximum=std::max(maximum,q[k]/unit);
          }
          double base=rate/f.at("fatigueDensityReference").get<double>()+
                      f.at("fatigueOccupationWeight").get<double>()*r.at("occupied").at(h).get<double>();
          q[1]=history*(base+maximum);
        }
        hand_endurance[h]=raw_exposure>0?q[1]:0;
        for(std::size_t k=0;k<8;++k) {
          if(k!=1)q[k]*=scales[k];
          if(!std::isfinite(q[k])||q[k]<0)throw std::invalid_argument("Invalid local risk measurement");
          double opportunity=r.at("axisExposure").at(h).at(k);
          if(k==3&&arc_time=="active-control")opportunity=active_motion[3][i][h];
          if(k==1&&opportunity>0)fatigue_peak=std::max(fatigue_peak,q[k]);
          opportunity_sum[k]+=opportunity;squares[k]+=opportunity*q[k]*q[k];
          burden[k]+=q[k]*raw_exposure/branches.size();
          double z=q[k]/refs[k],relative=z;
          if(total.value("normalization",std::string("linear"))=="log-unit") {
            relative=z/(1+z)/std::log(2.);z=std::log1p(z)/std::log(2.);
          }
          double response_curvature=cognitive_curvature=="linear"&&(k==4||k==7)?1:response_curvatures[k];
          bool shifted_here=shifted||finite_slope[k];
          bool linear_tail=tail&&z>1;
          double response=(hinge||linear_tail)?std::min(z,1.)+response_curvature*std::max(z-1.,0.):
            shifted_here?std::expm1(response_curvature*std::log1p(z))/std::expm1(response_curvature*std::log(2.)):std::pow(z,response_curvature);
          double spline_slope=0;
          if(spline&&k!=1) {
            int offset=13+3*(k==0?0:k-1);double s0=pars.at(offset),s2=pars.at(offset+1),s3=pars.at(offset+2),denominator=.05*s0+.95;
            response=(s0*std::min(z,.05)+std::clamp(z-.05,0.,.95)+s2*std::clamp(z-1.,0.,1.)+s3*std::max(z-2.,0.))/denominator;
            spline_slope=(z<.05?s0:z<1?1:z<2?s2:s3)/denominator;
          }
          if(presence&&k==6)response=z>0?(1+response_curvature*z)/(1+response_curvature):0;
          terms[k]=k==1?0:weights[k]*response;
          term_derivatives[k]=k==1||z==0?0:weights[k]*(presence&&k==6?response_curvature/(1+response_curvature):spline?spline_slope:(hinge||linear_tail)?(z<1?1:response_curvature):shifted_here?response_curvature*std::pow(1+z,response_curvature-1)/std::expm1(response_curvature*std::log(2.)):response_curvature*std::pow(z,response_curvature-1))*relative;
          loaded[k]=terms[k]*(physical[k]?1+effective_history:1);
        }
        auto accumulate_task=[&](double task_exposure,double control,double base,unsigned mask) {
        if(task_exposure<=0)return;
        double exposure=task_exposure+(pars.at(12).get<double>()-1)*control;
        exposure_sum+=exposure/branches.size();raw_exposure_sum+=task_exposure/branches.size();
        std::array<double,8> task_terms=terms,task_loaded=loaded;
        for(std::size_t k=0;k<8;++k) {
          if(!(mask&(1u<<k)))task_terms[k]=task_loaded[k]=0;
          single[k]+=exposure*std::pow(task_terms[k],exponent)/branches.size();
        }
        if(density_curvature!="linear")base=std::pow(base,independent_density?pars.at(20).get<double>():curvature);
        auto winner=std::size_t(std::max_element(task_terms.begin(),task_terms.end())-task_terms.begin());
        double maximum=task_terms[winner],sum=std::accumulate(task_terms.begin(),task_terms.end(),0.),
               clean=base+maximum+compound*(sum-maximum);
        auto loaded_winner=std::size_t(std::max_element(task_loaded.begin(),task_loaded.end())-task_loaded.begin());
        maximum=task_loaded[loaded_winner];sum=std::accumulate(task_loaded.begin(),task_loaded.end(),0.);
        double fatigued=base*(1+effective_history)+maximum+compound*(sum-maximum),
               risk0=exposure*std::pow(clean,exponent)/branches.size(),
               risk1=exposure*std::pow(fatigued,exponent)/branches.size();
        r0+=risk0;r1+=risk1;spot0+=risk0;spot1+=risk1;
        for(std::size_t k=0;k<8;++k) {
          if(k==1||!(mask&(1u<<k)))continue;
          if(clean>0)fresh_derivative[k]+=exponent*risk0/clean*term_derivatives[k]*(k==winner?1:compound);
          if(fatigued>0)loaded_derivative[k]+=exponent*risk1/fatigued*term_derivatives[k]*(physical[k]?1+effective_history:1)*(k==loaded_winner?1:compound);
        }
        if(fatigued>0) {
          double history_local=base*effective_history_derivative;
          for(std::size_t k=0;k<8;++k)if(physical[k])
            history_local+=task_terms[k]*effective_history_derivative*(k==loaded_winner?1:compound);
          loaded_derivative[1]+=exponent*risk1/fatigued*history_local;
        }
        base_risk+=exposure*std::pow(base,exponent)/branches.size();
        if(clean>0) {
          base_allocation+=risk0*base/clean;
          for(std::size_t k=0;k<8;++k)allocation[k]+=risk0*task_terms[k]*(k==winner?1:compound)/clean;
        }
        };
        double occupied_base=basic_task_cost+total.at("densityOccupationWeight").get<double>()*r.at("occupied").at(h).get<double>(),
               base=occupied_base+rate/total.at("densityRateReference").get<double>();
        if(typed) {
          double arc_seconds=active_motion[3][i][h],other=std::max(0.,raw_exposure-presses-arc_seconds);
          accumulate_task(presses,0,base,0b11110001); // burst, rhythm, coordination, multi, reading
          accumulate_task(arc_seconds,arc_seconds,occupied_base,0b11101000);
          accumulate_task(other,other,occupied_base,0b01100000);
          accumulate_task(aim_counts[i][h],0,0,0b00000100);
        } else if(task_mode=="arc-control") {
          double control=std::max(0.,raw_exposure-presses);
          accumulate_task(presses,0,base,0b11110111);
          accumulate_task(control,control,base,0xff);
        } else accumulate_task(raw_exposure,raw_exposure-presses,base,0xff);
      }
      if(orientation==0&&(spot0>0||spot1>0))hotspots.push_back({{"start",r.at("time")},{"end",r.at("end")},{"freshRisk",spot0},{"fatiguedRisk",spot1},{"increment",spot1-spot0}});
      if(orientation==0&&include_series) {
        double increment=std::max(0.,spot1-spot0)*(local_load?1:weights[1]);
        series.push_back({{"time",r.at("end")},{"power",powers[i]},
          {"history",hand_history},{"endurance",hand_endurance},{"intensity",std::max(hand_endurance[0],hand_endurance[1])},
          {"freshRisk",spot0},{"fatiguedRisk",spot0+increment},{"riskIncrement",increment}});
      }
    }
    for(std::size_t k=0;k<8;++k) {
      double value=opportunity_sum[k]>0?std::sqrt(squares[k]/opportunity_sum[k]):0;
      if(k==1&&endurance_summary=="peak")value=fatigue_peak;
      double z=value/refs[k];if(total.value("normalization",std::string("linear"))=="log-unit")z=std::log1p(z)/std::log(2.);
      intensity[k]+=value/branches.size();normalized[k]+=z/branches.size();
    }
  }
  double divisor=aggregation=="exposure-mean"?exposure_sum:raw_exposure_sum>0?std::pow(raw_exposure_sum,exposure_normalization_power):1.;
  if(divisor>0) {
    r0/=divisor;r1/=divisor;base_risk/=divisor;base_allocation/=divisor;
    for(std::size_t k=0;k<8;++k){single[k]/=divisor;allocation[k]/=divisor;fresh_derivative[k]/=divisor;loaded_derivative[k]/=divisor;}
    for(auto &spot:hotspots)for(auto key:{"freshRisk","fatiguedRisk","increment"})spot[key]=spot.at(key).get<double>()/divisor;
    for(auto &point:series)for(auto key:{"freshRisk","fatiguedRisk","riskIncrement"})point[key]=point.at(key).get<double>()/divisor;
  }
  double extra=std::max(0.,r1-r0),risk=local_load?r1:r0+weights[1]*extra;
  single[1]=allocation[1]=local_load?extra:weights[1]*extra;
  auto constant=[&](double value){return a*std::log1p(value/b);};
  double estimate=constant(risk),fresh_estimate=constant(r0),fresh_factor=r0>0?fresh_estimate/r0:0;
  json features=json::object(),z=json::object(),contributions=json::object(),
       singles=json::object(),equivalents=json::object(),burdens=json::object(),derivatives=json::object(),segments=json::array();
  for(std::size_t k=0;k<8;++k) {
    const auto &axis=axes[k];features[axis]=intensity[k];z[axis]=normalized[k];
    double contribution=k==1?estimate-fresh_estimate:allocation[k]*fresh_factor;
    contributions[axis]=contribution;singles[axis]=single[k];
    equivalents[axis]=constant(single[k]);burdens[axis]=burden[k];
    derivatives[axis]=a/(b+risk)*(local_load?loaded_derivative[k]:(1-weights[1])*fresh_derivative[k]+weights[1]*loaded_derivative[k]);
    segments.push_back({{"axis",axis},{"feature",axis},{"load",intensity[k]},
                       {"used",normalized[k]},{"slope",weights[k]},{"contribution",contribution}});
  }
  std::stable_sort(hotspots.begin(),hotspots.end(),[](auto &x,auto &y){return x.at("fatiguedRisk").template get<double>()>y.at("fatiguedRisk").template get<double>();});
  if(hotspots.size()>5)hotspots.erase(hotspots.begin()+5,hotspots.end());
  json out={{"format","arcaea-native-record-score/1"},{"modelVersion",bundle.at("modelVersion")},
    {"estimate",estimate},{"score",estimate},{"displayScore",std::min(10.,estimate)},
    {"raw",estimate},{"intercept",0},{"scaleAdjustment",0},{"scale",1},
    {"contributions",contributions},{"scoreOffset",base_allocation*fresh_factor},{"baseContribution",base_allocation*fresh_factor},
    {"segments",segments},{"z",z},{"features",features},{"burden",burdens},
    {"risk",risk},{"freshRisk",r0},{"fatigueExtraRisk",extra},{"fatigueCoupling",coupling},
    {"freshEstimate",constant(r0)},{"fatigueIncrement",local_load?extra:weights[1]*extra},
    {"estimateIncrement",estimate-constant(r0)},{"baseRisk",base_risk},{"baseEquivalent",constant(base_risk)},
    {"singleAxisRisk",singles},{"singleAxisEquivalent",equivalents},{"hotspots",hotspots},
    {"axisScaleDerivative",derivatives},
    {"attributionConvention","Fresh estimate allocated by fresh local costs; endurance equals the full-minus-fresh constant increment"}};
  if(include_series)out["riskSeries"]=std::move(series);
  return out;
}
}
