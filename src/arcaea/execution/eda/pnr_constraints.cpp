#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
namespace arcaea::schedule::eda::pnr_detail {
void intersect(WindowNode &n,Point low,Point high){for(int d=0;d<2;++d){n.low[d]=std::max(n.low[d],low[d]);n.high[d]=std::min(n.high[d],high[d]);}n.constrained=true;}
void preserve_exclusive_side(WindowNode &n,Point original,Point target){
  const double rx=1.9/8.5,ry=2.5/8.5;
  Point low{target[0]-rx,target[1]-ry},high{target[0]+rx,target[1]+ry};
  if(target[1]<=5.5/8.5&&target[1]+ry>=5.5/8.5)high[1]=1e30;
  int axis=-1;bool below=false;double clearance=0;
  for(int d=0;d<2;++d){
    double gap=low[d]-original[d];if(gap>clearance){axis=d;below=true;clearance=gap;}
    gap=original[d]-high[d];if(gap>clearance){axis=d;below=false;clearance=gap;}
  }
  if(axis>=0&&clearance>eps){const double guard=std::min(1e-5,clearance/2);
    if(below)n.high[axis]=std::min(n.high[axis],low[axis]-guard);
    else n.low[axis]=std::max(n.low[axis],high[axis]+guard);
    n.constrained=true;
  }
}
bool source_box(const Source &s,const judgment::Object &o,double t,double phase,WindowNode &node,bool stationary_box){
  const double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
  if(nominal_acceptance_only){
    const auto native=s.region(o,t);if(!native.active)return false;
    if(native.strict_ground){
      // Source's strict ground comparison excludes the 1e-12 numerical edge.
      // This representational guard is not a spatial robustness inset.
      intersect(node,{native.center[0]-native.radius_x+2e-12,-1e30},
        {native.center[0]+native.radius_x-2e-12,(1+4.5*.4)/8.5});
    }else intersect(node,{native.center[0]-native.radius_x,native.center[1]-native.radius_y},
      {native.center[0]+native.radius_x,native.clamp_low_sky&&native.center[1]+native.radius_y>=sky?1e30:native.center[1]+native.radius_y});
    return true;
  }
  static const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  static const double input_inset=judgment::definition("execution").at("search").at("discretePlacement").at("interiorMarginMultiplier");
  if(o.kind=="tap"||o.kind=="hold"){intersect(node,{o.point[0]-.25+input_inset*rx*fraction,-1e30},{o.point[0]+.25-input_inset*rx*fraction,(1+4.5*.4)/8.5-input_inset*ry*fraction});return true;}
  if(o.kind=="sky"){intersect(node,{o.point[0]-rx*o.width+rx*fraction,o.point[1]-ry+ry*fraction},{o.point[0]+rx*o.width-rx*fraction,o.point[1]<=sky&&o.point[1]+ry>=sky?1e30:o.point[1]+ry-ry*fraction});return true;}
  if(o.kind!="arc")return false;
  for(double dt:stationary_box?std::vector<double>{-phase,0.,phase}:std::vector<double>{0.})if(s.present(o,t+dt)){
    auto q=s.target(o,t+dt);intersect(node,{q[0]-rx+rx*fraction,q[1]-ry+ry*fraction},{q[0]+rx-rx*fraction,q[1]<=sky&&q[1]+ry>=sky?1e30:q[1]+ry-ry*fraction});
  }
  return true;
}
std::optional<Recipe> window_recipe(const Source &s,const json &p,const json &report,const json &region,std::size_t region_index,const std::string &family,const ConstraintMode &mode,int clock_variant,double phase,double speed_limit,const json &route,const std::map<std::string,const judgment::Object*> &objects,const std::map<std::string,const judgment::Tick*> &ticks,json &detail,std::map<std::string,json> *seen,std::string *system_key,bool tightened,const WindowCredits *shared_credits){
  const DrcOracle oracle(s);
  const double clock_sampling_phase=phase;
  if(nominal_acceptance_only)phase=0;
  const bool safe=mode.has(SafeBox);
  const bool all_present=mode.has(AllPresent);
  const bool exclusive=mode.has(Exclusive);
  const bool interleaved=mode.clock==ClockPolicy::Interleaved;
  const bool independent_arc=mode.clock==ClockPolicy::Independent;
  const bool keep_entries=exclusive||mode.has(PreserveEntry);
  const bool seed_only=mode.has(SeedContacts);
  const bool transit=mode.has(Transit);
  const bool y_escape=mode.has(YEscape);
  const bool relaxed=mode.relaxed();
  const bool release=relaxed&&mode.has(Release);
  const bool ta_clock=mode.has(TAClock)&&!nominal_acceptance_only;
  const judgment::Object *release_source=nullptr;
  std::vector<std::size_t> local_arcs;
  std::optional<WindowCredits> owned_credits;
  if(!shared_credits){owned_credits.emplace(report);shared_credits=&*owned_credits;}
  const auto &first_hits=shared_credits->first;
  const auto &last_scored=shared_credits->last;
  auto competing=[&](const Source &src,const judgment::Object &o,double actual,double knot){
    if(!src.present(o,actual))return false;
    if(all_present)return true;
    if(!src.color_released(o,actual))return true;
    // Released geometry cannot reacquire dye. A real simultaneous press may
    // cross the gray intersection; the continuing controller stays outside
    // the other hand's still-unscored corridor. Keep complete replay as the
    // authority for which contact actually earns each judgment.
    for(const auto &c:p.at("contacts"))if(c.at("finger")==region.at("finger")&&!c.at("pressSource").is_null()&&knot>=c.at("startMs").get<double>()&&knot<=c.at("startMs").get<double>()+phase+8)return false;
    auto it=last_scored.find(o.id);return it==last_scored.end()||actual<=it->second+phase;
  };
  // This wrapper is used only by fallback families. The nominal box and
  // primary family ordering intentionally remain unchanged.
  auto box=[&](const Source &src,const judgment::Object &o,double t,double ph,WindowNode &n,bool stationary=true){
    if(n.fixed)return true;
    if(!safe&&!(relaxed&&o.kind=="arc"))return source_box(src,o,t,ph,n,stationary);
    WindowNode bound;source_box(src,o,t,ph,bound,stationary);
    const double dx=nominal_acceptance_only?0.:ta_clock&&!tightened?1e-6:1.9/8.5*.1+1e-5,dy=nominal_acceptance_only?0.:ta_clock&&!tightened?1e-6:2.5/8.5*.1+1e-5;
    for(int d=0;d<2;++d){double inset=d?dy:dx;
      if(bound.high[d]-bound.low[d]<=2*inset)inset=std::max(0.,(bound.high[d]-bound.low[d])/4);
      bound.low[d]+=inset;bound.high[d]-=inset;
    }
    // In nominal search an opposite-color Source is not a geometric wall.
    // Acquisition depends on actual dye state; native witness proposals and
    // fresh replay handle it. Robust diagnostic families keep their insets.
    if(!nominal_acceptance_only&&o.kind=="arc"&&!exclusive){
      // The proposal Source already uses the canonical mirrored frame.
      // Choose the side occupied by the original physical knot, never a hand.
      for(auto oi:local_arcs){const auto &other=src.objects[oi];if(other.auxiliary||other.arc.color==o.arc.color)continue;
        double first_hit=1e30;if(ta_clock)if(auto it=first_hits.find(other.id);it!=first_hits.end())first_hit=it->second;
        const std::vector<double> box_offsets=(!tightened&&relaxed&&other.end-other.time<2*ph)?std::vector<double>{0.}:std::vector<double>{-ph,0.,ph};
        for(double dt:box_offsets)if(!src.color_released(other,t+dt)&&(tightened?competing(src,other,t+dt,t):(src.present(other,t+dt)&&(!ta_clock||t+dt<=first_hit)))){
          auto q=src.target(other,t+dt);double l=q[0]-1.9/8.5-dx,h=q[0]+1.9/8.5+dx;
          if(bound.low[0]<=std::min(bound.high[0],l)&&(src.target(o,t)[0]<q[0]||std::max(bound.low[0],h)>bound.high[0]))bound.high[0]=std::min(bound.high[0],l);
          else if(std::max(bound.low[0],h)<=bound.high[0])bound.low[0]=std::max(bound.low[0],h);
        }
      }
    }
    bool valid=true;for(int d=0;d<2;++d)valid&=std::max(n.low[d],bound.low[d])<=std::min(n.high[d],bound.high[d]);
    if(tightened||valid)intersect(n,bound.low,bound.high);else source_box(src,o,t,ph,n,stationary);
    return true;
  };
  detail["status"]="constructing";
  struct Timer{json &d;std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();~Timer(){d["seconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();}} timer{detail};
  auto reject=[&](const char *reason)->std::optional<Recipe>{detail["status"]="rejected";detail["reason"]=reason;detail["defect"]={{"kind","selected-clock-region"},{"scope","selected-proposal-only"},{"wholeChartImpossibility",false},{"clockVariant",clock_variant},{"reason",reason}};return {};};
  std::string finger=region.at("finger");if(route.is_null()||route.at("path").empty())return reject("no-finger-route");
  double a=std::max(region.at("startMs").get<double>(),route.at("path").front().at("timeMs").get<double>()),b=std::min(region.at("endMs").get<double>(),route.at("path").back().at("timeMs").get<double>());if(b<=a)return reject("no-physical-span");
  if(release){
    for(const auto &c:p.at("contacts"))if(c.at("finger")==finger&&c.at("endMs").get<double>()>=a&&c.at("endMs").get<double>()<=b){
      bool member=false;for(const auto &id:region.at("contacts"))member|=id==c.at("id");if(!member)continue;
      for(const auto &id:c.at("sources"))if(objects.count(id)){const auto &o=*objects.at(id);
        if(o.kind!="arc"||o.end-o.time>=2*phase||o.end-o.time<=0||!arc_hand_candidate_allowed(s,o,finger,(o.time+o.end)/2)||std::abs(o.end-c.at("endMs").get<double>())>eps)continue;
        const double middle=(o.time+o.end)/2;bool legal=false;for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))legal|=middle>=w[0]&&middle<=w[1];
        if(legal&&middle>a&&o.end+phase<=region.at("endMs").get<double>()+eps){b=o.end+phase;release_source=&o;break;}
      }
      if(release_source)break;
    }
    if(!release_source)return reject("no-short-terminal-source-window");
  }
  // Numerical event coincidences only shrink the editable interval inward.
  const auto &raw=route.at("path");auto ai=std::lower_bound(raw.begin(),raw.end(),a,[](const json &k,double t){return k.at("timeMs").get<double>()<t;});
  if(ai!=raw.end()&&ai->at("timeMs").get<double>()-a<=eps)a=ai->at("timeMs");
  auto bi=std::upper_bound(raw.begin(),raw.end(),b,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
  if(bi!=raw.begin()){--bi;if(b-bi->at("timeMs").get<double>()<=eps)b=bi->at("timeMs");}
  if(b<=a)return reject("no-physical-span");detail["startMs"]=a;detail["endMs"]=b;detail["spanMs"]=b-a;
  // Only the separation loops use this index. Source presence is affine
  // between timing knots, so a primitive envelope safely excludes arcs that
  // cannot be present at any local node or coherent phase sample, including
  // reversed/zero scroll. Preserve Source order and round the envelope outward.
  std::map<int,std::pair<double,double>> primitive_ranges;
  const double range_begin=a-phase-5,range_end=b+phase+5;
  for(auto oi:s.arc_objects){const auto &o=s.objects[oi];
    auto it=primitive_ranges.find(o.group);
    if(it==primitive_ranges.end()){
      double low=s.primitive(o.group,range_begin),high=s.primitive(o.group,range_end);if(low>high)std::swap(low,high);
      auto timing=s.timings.find(o.group);if(timing==s.timings.end())timing=s.timings.find(0);
      if(timing!=s.timings.end())for(const auto &k:timing->second)if(k.time>range_begin&&k.time<range_end){double value=s.primitive(o.group,k.time);low=std::min(low,value);high=std::max(high,value);}
      it=primitive_ranges.emplace(o.group,std::make_pair(low,high)).first;
    }
    auto [low,high]=it->second;double guard=eps*std::max({1.,std::abs(low),std::abs(high),std::abs(o.scroll_min),std::abs(o.scroll_max)});
    if(!std::isfinite(low)||!std::isfinite(high)||(o.scroll_max+guard>=low&&o.scroll_min-guard<=high))local_arcs.push_back(oi);
  }
  std::map<double,WindowNode> nodes;
  auto node=[&](double t)->WindowNode&{auto [i,inserted]=nodes.try_emplace(t);if(inserted){i->second.time=t;i->second.point=at(route,t);}return i->second;};
  auto &left=node(a),&right=node(b);
  if(a>route.at("path").front().at("timeMs").get<double>()){left.low=left.high=left.point;left.fixed=true;}
  if(!release&&b<route.at("path").back().at("timeMs").get<double>()){right.low=right.high=right.point;right.fixed=true;}
  if(release_source){right.point=at(route,b);right.low=right.high=right.point;right.constrained=true;}
  std::map<std::string,const json*> contacts;std::vector<std::pair<double,double>> dwells;
  for(const auto &c:p.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=b&&c.at("endMs").get<double>()>=a){
    bool authorized=false;for(const auto &id:region.at("contacts"))if(id==c.at("id"))authorized=true;
    if(seed_only&&region.contains("seedWindowMs")&&(c.at("endMs").get<double>()<region.at("seedWindowMs")[0].get<double>()||c.at("startMs").get<double>()>region.at("seedWindowMs")[1].get<double>()))authorized=false;
    double start=c.at("startMs"),end=c.at("endMs");node(std::clamp(start,a,b));if(!(release_source&&std::abs(end-release_source->end)<=eps))node(std::clamp(end,a,b));
    if(!authorized){for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>=a&&t<=b){auto &n=node(t);n.low=n.high=n.point;n.fixed=true;}}continue;}
    contacts[c.at("id")]=&c;
    if(transit&&!relaxed){
      for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>a&&t<b)node(t);}
      for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary||arc_hand_allowed(o,finger))continue;
        for(double edge:{o.time,o.end})for(double dt:nominal_acceptance_only?std::vector<double>{0.}:std::vector<double>{-phase-5,-phase,0.,phase,phase+5}){double t=edge+dt;if(t>a&&t<b&&t>=start&&t<=end&&!arc_hand_candidate_allowed(s,o,finger,t))node(t);}
      }
    }else if(transit&&relaxed){
      if(exclusive)for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>a&&t<b)node(t);}
      for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary||arc_hand_allowed(o,finger))continue;
        for(double edge:{o.time,o.end})for(double dt:(tightened||exclusive)?std::vector<double>{-phase-4,-phase,0.,phase,phase+4}:std::vector<double>{0.}){
          double t=edge+dt;if(t>a&&t<b&&t>=start&&t<=end&&!(release_source&&std::abs(t-release_source->end)<=eps)&&!arc_hand_candidate_allowed(s,o,finger,t))node(t);
        }
      }
    }
    if(keep_entries&&start>=a&&start<=b){
      // Keep an already admitted physical entry out of the edited probe
      // support. Smoothing a later transfer need not retime a healthy down.
      const double stop=std::min({start+8,end,b});
      node(stop);for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>start&&t<stop)node(t);}
      for(auto &[t,n]:nodes)if(t>=start&&t<=stop){n.low=n.high=at(c,t);n.point=n.low;n.fixed=true;}
    }
    if(!c.at("pressSource").is_null()){
      double stop=std::min(start+8,end);if(stop>=a&&start<=b){dwells.push_back({std::max(a,start),std::min(b,stop)});node(std::clamp(stop,a,b));}
      if(start>=a&&start<=b)box(s,*objects.at(c.at("pressSource")),start,phase,node(start));
    }
  }
  // A virtual point inside unobserved air cannot be stored in the plan.
  // If a transfer crosses the authorization boundary, freeze its real
  // contact endpoints so serialization cannot change motion outside scope.
  std::vector<const json*> ordered;for(const auto &c:p.at("contacts"))if(c.at("finger")==finger)ordered.push_back(&c);
  std::sort(ordered.begin(),ordered.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
  for(std::size_t i=1;i<ordered.size();++i){double lo=ordered[i-1]->at("endMs"),hi=ordered[i]->at("startMs");if(hi<=lo||hi<a||lo>b||(lo>=a&&hi<=b))continue;
    for(double t:{lo,hi})if((tightened||!safe||transit||ta_clock)&&t>=a&&t<=b&&!(release_source&&std::abs(t-release_source->end)<=eps)){auto &n=node(t);n.low=n.high=n.point;n.fixed=true;}
  }
  struct Incursion {double lo,hi,y_min;};
  std::vector<Incursion> outer_inc,inner_inc;
  double home_x=.5;
  if(y_escape){
    const double rx=1.9/8.5,ry=2.5/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
    const double dx_probe=rx*frac;
    double cross_sum=0;int cross_count=0;
    for(auto oi:s.arc_objects){const auto &own=s.objects[oi];if(own.auxiliary||!arc_hand_allowed(own,finger)||own.end<a||own.time>b)continue;
      for(auto oj:s.arc_objects){const auto &other=s.objects[oj];if(other.auxiliary||arc_hand_allowed(other,finger)||other.end<=own.time||other.time>=own.end)continue;
        double mid=(std::max(own.time,other.time)+std::min(own.end,other.end))/2;
        if(mid>=a&&mid<=b&&!arc_hand_candidate_allowed(s,other,finger,mid)){cross_sum+=(s.target(own,mid)[0]+s.target(other,mid)[0])/2;++cross_count;}
      }
    }
    if(!cross_count)return reject("no-opposite-crossing-arcs");
    const double x_cross=cross_sum/cross_count;
    const bool left_side=!finger.empty()&&finger[0]=='L';
    const double sep=clock_variant>0?1.+4.2*frac:1.+2.5*frac;
    home_x=left_side?x_cross-rx*sep:x_cross+rx*sep;
    auto collect_inc=[&](double thresh){
      std::vector<Incursion> raw_inc;
      for(auto oj:s.arc_objects){const auto &other=s.objects[oj];if(other.auxiliary||arc_hand_allowed(other,finger)||other.end<a||other.time>b)continue;
        double t0=1e100,t1=-1e100,ymin=1e100;const double span=std::max(0.,other.end-other.time);
        for(int k=0;k<=64;++k){double t=other.time+span*k/64.;if(arc_hand_candidate_allowed(s,other,finger,t))continue;auto q=s.target(other,t);
          if(std::abs(q[0]-home_x)<=thresh){t0=std::min(t0,t);t1=std::max(t1,t);ymin=std::min(ymin,q[1]);}
        }
        if(t0<=t1)raw_inc.push_back({t0,t1,ymin});
      }
      std::sort(raw_inc.begin(),raw_inc.end(),[](const Incursion &x,const Incursion &y){return x.lo<y.lo;});
      std::vector<Incursion> merged;
      for(const auto &in:raw_inc){
        if(!merged.empty()&&in.lo<=merged.back().hi+2.){merged.back().hi=std::max(merged.back().hi,in.hi);merged.back().y_min=std::min(merged.back().y_min,in.y_min);}
        else merged.push_back(in);
      }
      return merged;
    };
    outer_inc=collect_inc(rx+dx_probe);inner_inc=collect_inc(rx+1e-3);
    if(inner_inc.empty())return reject("no-opposite-incursion");
    (void)ry;
  }
  std::optional<double> route_mean;
  auto mean_x=[&]{if(!route_mean){double sum=0,count=0;for(const auto &k:route.at("path")){double t=k.at("timeMs");if(t>=a&&t<=b){sum+=k.at("point")[0].get<double>();++count;}}route_mean=count?sum/count:.5;}return *route_mean;};
  // Only credits inside this exact scoring interval can enter either loop.
  // Restore report order after the time lookup to retain all tie decisions.
  std::vector<std::size_t> local_credits;
  auto begin_credit=std::lower_bound(shared_credits->timeline.begin(),shared_credits->timeline.end(),a,[](const auto &h,double t){return h.first<t;});
  for(auto h=begin_credit;h!=shared_credits->timeline.end()&&h->first<=b;++h)local_credits.push_back(h->second);
  std::sort(local_credits.begin(),local_credits.end());
  std::vector<const json*> credited;
  for(auto i:local_credits){const auto &h=report.at("judgmentHits").at(i);if(contacts.count(h.at("contact")))credited.push_back(&h);}
  std::deque<json> routed_credits;
  // A rejected ECO replay may credit a colored arc to the other hand.
  // Route that obligation through its real same-color episode instead of
  // forcing the wrong acquisition back into the repair proposal.
  for(auto i:local_credits){const auto &h=report.at("judgmentHits").at(i);
    auto oi=objects.find(h.at("source"));if(oi==objects.end()||oi->second->kind!="arc"||!arc_hand_candidate_allowed(s,*oi->second,finger,h.at("timeMs")))continue;
    if(contacts.count(h.at("contact")))continue;
    for(const auto &[id,c]:contacts){double t=h.at("timeMs");if(t<c->at("startMs").get<double>()||t>c->at("endMs").get<double>()||t<a||t>b)continue;
      auto routed=h;routed["contact"]=id;routed_credits.push_back(std::move(routed));credited.push_back(&routed_credits.back());break;
    }
  }
  ArcClockPattern arc_clocks;
  if(independent_arc){std::vector<ArcClockDuty> duties;
    for(const auto *credit:credited){const auto &h=*credit;const auto &o=*objects.at(h.at("source"));if(o.kind!="arc"||!arc_hand_candidate_allowed(s,o,finger,h.at("timeMs")))continue;
      const auto &c=*contacts.at(h.at("contact"));ArcClockDuty duty;duty.judgment=h.at("judgment");duty.source=o.id;duty.preferred=h.at("timeMs");duty.preserveEntry=duty.preferred-c.at("startMs").get<double>()<=phase+8;
      for(auto w:s.windows(*ticks.at(duty.judgment))){double lo=std::max({a,c.at("startMs").get<double>(),w[0]}),hi=std::min({b,c.at("endMs").get<double>(),w[1]});if(!duty.preserveEntry&&hi-lo>=2*phase){lo+=phase;hi-=phase;}if(lo<=hi)duty.windows.push_back({lo,hi});}
      duties.push_back(std::move(duty));
    }
    auto patterns=independent_arc_clock_patterns(s,duties,clock_sampling_phase);detail["independentArcPatterns"]=patterns.size();
    if(clock_variant<0||std::size_t(clock_variant)>=patterns.size())return reject("no-independent-arc-clock-pattern");
    arc_clocks=std::move(patterns[clock_variant]);detail["independentArcClocks"]=arc_clocks;
  }
  for(const auto *credit:credited){const auto &h=*credit;
    auto ci=contacts.find(h.at("contact"));if(ci==contacts.end())continue;double old=h.at("timeMs");if(old<a||old>b)continue;
    const auto &o=*objects.at(h.at("source"));if(o.kind!="arc"&&o.kind!="hold")continue;
    if(o.kind=="arc"&&!arc_hand_candidate_allowed(s,o,finger,old))continue;
    auto tick=ticks.find(h.at("judgment"));if(tick==ticks.end())continue;
    double chosen=old,best=1e100;bool found=false;
    for(auto w:s.windows(*tick->second)){
      double lo=std::max({a,ci->second->at("startMs").get<double>(),w[0]}),hi=std::min({b,ci->second->at("endMs").get<double>(),w[1]});if(hi<lo)continue;
      const double actual_lo=lo,actual_hi=hi;
      if(hi-lo>=2*phase){lo+=phase;hi-=phase;}
      double t=clock_variant<0?lo:clock_variant>0?hi:relaxed?(lo+hi)/2:std::clamp(old,lo,hi);double score=std::abs(t-old);
      if(independent_arc&&o.kind=="arc"){
        auto clock=arc_clocks.find(h.at("judgment").get<std::string>());if(clock==arc_clocks.end()||clock->second<actual_lo||clock->second>actual_hi)continue;
        t=clock->second;score=std::abs(t-old);
      }else if(interleaved){
        // Coincident Hold/Arc calendars need separate scoring phases. A
        // single early/middle/late choice can make disjoint vertical cores
        // adjacent even though both full Source windows have real slack.
        const bool early=clock_variant==0||clock_variant==2;
        t=o.kind=="hold"?(early?lo:hi):clock_variant>=2?(early?hi:lo):lo+(hi-lo)*(early?.2:.8);
        if(o.kind=="arc"&&old-ci->second->at("startMs").get<double>()<=phase+8)t=std::clamp(old,actual_lo,actual_hi);
        score=std::abs(t-old);
      }else if(y_escape&&o.kind=="arc"){
        const double rx=1.9/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
        const double ta_r=rx*(1.-frac)-2e-3;
        double best_key=-1e100;
        for(int sample=0;sample<=64;++sample){double probe=lo+(hi-lo)*sample/64.;
          double clear=1e100;for(const auto &in:inner_inc){if(probe>=in.lo&&probe<=in.hi)clear=std::min(clear,-std::min(probe-in.lo,in.hi-probe));else clear=std::min(clear,probe<in.lo?in.lo-probe:probe-in.hi);}
          bool isolated=(o.end-o.time>=2*phase)||(!s.present(o,probe-phase)&&!s.present(o,probe+phase));
          double dist=std::abs(s.target(o,probe)[0]-home_x);
          bool in_ta=dist<=ta_r;
          double key=(clear>=6.5?1000.:(clear>0.?500.+clear*60.:clear*100.))+(in_ta?300.:0.)+(isolated?200.:0.)+std::min(clear,12.)*6.-dist*40.;
          if(key>best_key+eps){best_key=key;t=probe;}
        }score=-best_key;
      }else if(relaxed&&o.kind=="arc"&&clock_variant==0){
        double mean=mean_x();
        if(!release&&ci->second->at("endMs").get<double>()-old<=2*phase)mean=at(*ci->second,ci->second->at("endMs"))[0];
        if(old-ci->second->at("startMs").get<double>()<=2*phase)mean=at(*ci->second,ci->second->at("startMs"))[0];
        double best_x=1e100;
        for(int sample=0;sample<=16;++sample){double probe=lo+(hi-lo)*sample/16.;double deviation=std::abs(s.target(o,probe)[0]-mean);
          if(ta_clock)for(double dt:{-phase,phase})if(s.present(o,probe+dt))deviation+=.05;
          if(deviation<best_x-eps){best_x=deviation;t=probe;}
        }score=best_x;
      }
      if(!arc_hand_candidate_allowed(s,o,finger,t))continue;
      if(score<best-eps){chosen=t;best=score;found=true;}
    }
    if(!found)return reject("no-source-window-inside-contact");
    bool moving=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1)&&mode.shape!=RouteShape::Stationary;
    if(y_escape&&o.kind=="arc"){
      auto &n=node(chosen);source_box(s,o,chosen,0,n,false);
      const double ry=2.5/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
      n.low[1]=std::max(n.low[1],s.target(o,chosen)[1]-ry*(1.-frac)+1.5e-3);
      const bool left_side=!finger.empty()&&finger[0]=='L';
      const double hx_lo=left_side?home_x-.005:home_x,hx_hi=left_side?home_x:home_x+.005;
      if(n.low[0]<=hx_hi&&n.high[0]>=hx_lo){n.low[0]=std::max(n.low[0],hx_lo);n.high[0]=std::min(n.high[0],hx_hi);}
    }else box(s,o,chosen,phase,node(chosen),!moving||(exclusive&&ta_clock&&!independent_arc));
    if(safe&&!y_escape&&o.kind=="arc"&&(old-ci->second->at("startMs").get<double>()<=phase+5||ci->second->at("endMs").get<double>()-old<=phase+5)){
      auto &n=node(chosen);for(double dt:{-phase,phase}){
        const double probe=std::clamp(chosen+dt,o.time,o.end);
        WindowNode boundary;source_box(s,o,probe,0,boundary,false);
        Point low=n.low,high=n.high;bool valid=true;for(int d=0;d<2;++d){low[d]=std::max(low[d],boundary.low[d]);high[d]=std::min(high[d],boundary.high[d]);valid&=low[d]<=high[d];}
        if(valid)intersect(n,low,high);
      }
    }
    if(moving&&ta_clock)for(double t:{ci->second->at("startMs").get<double>(),ci->second->at("endMs").get<double>()})if(t>=a&&t<=b&&s.present(o,t)){
      bool scores=false;for(auto w:s.windows(*tick->second))scores|=t>=w[0]&&t<=w[1];
      if(scores)box(s,o,t,0,node(t),false);
    }
    if(moving&&(!relaxed||ta_clock))for(double t:{a,b})if(t>=ci->second->at("startMs").get<double>()&&t<=ci->second->at("endMs").get<double>()&&std::abs(t-chosen)<=phase+eps&&t>=o.time&&t<=o.end&&s.present(o,t))box(s,o,t,phase,node(t),false);
    if(moving&&(!relaxed||ta_clock))for(double dt:{-phase,phase}){
      double t=std::clamp(chosen+dt,std::max(a,ci->second->at("startMs").get<double>()),std::min(b,ci->second->at("endMs").get<double>()));
      if(t>a+eps&&t<b-eps&&s.present(o,t))box(s,o,t,phase,node(t),false);
    }
  }
  if(safe){
    for(const auto &[id,c]:contacts){
      const double start=c->at("startMs");
      if(start>=a&&start<=b&&c->at("pressSource").is_null()){
        auto &n=node(start);
        for(const auto &o:s.objects)if((o.kind=="tap"||o.kind=="sky")&&!o.auxiliary){
          bool active=false;for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))active|=start>=w[0]-phase&&start<=w[1]+phase;
          if(!active)continue;
          const double radius=o.kind=="sky"?1.9/8.5*o.width:.25;
          const double inset=nominal_acceptance_only?2e-12:1.9/8.5*.1+1e-6;
          if(n.point[0]<o.point[0]&&n.low[0]<=o.point[0]-radius-inset)n.high[0]=std::min(n.high[0],o.point[0]-radius-inset);
          else if(n.point[0]>o.point[0]&&n.high[0]>=o.point[0]+radius+inset)n.low[0]=std::max(n.low[0],o.point[0]+radius+inset);
        }
      }
      if(!transit){
      const json *first=nullptr,*last=nullptr;
      if(auto hit=shared_credits->contacts.find(id);hit!=shared_credits->contacts.end()){first=hit->second.first;last=hit->second.second;}
      if(first&&first->at("timeMs").get<double>()-c->at("startMs").get<double>()>2*phase){
        auto q=at(*c,first->at("timeMs"));for(auto &[t,n]:nodes)if(!n.fixed&&t>=c->at("startMs").get<double>()&&t<first->at("timeMs").get<double>()){auto target=q;for(int d=0;d<2;++d)target[d]=std::clamp(target[d],n.low[d],n.high[d]);n.low=n.high=target;n.constrained=true;}
      }
      if(last&&c->at("endMs").get<double>()-last->at("timeMs").get<double>()>2*phase){
        auto q=at(*c,last->at("timeMs"));for(auto &[t,n]:nodes)if(!n.fixed&&t<=c->at("endMs").get<double>()&&t>last->at("timeMs").get<double>()){auto target=q;for(int d=0;d<2;++d)target[d]=std::clamp(target[d],n.low[d],n.high[d]);n.low=n.high=target;n.constrained=true;}
      }
      }
    }
    if(y_escape){
      const double ry=2.5/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
      const double dy_probe=ry*frac;
      const bool left_side=!finger.empty()&&finger[0]=='L';
      const double hx_lo=left_side?home_x-.005:home_x,hx_hi=left_side?home_x:home_x+.005;
      auto apply_escape=[&](const std::vector<Incursion> &incs,double y_margin){
        for(const auto &in:incs){
          if(in.hi<=a+12.||in.lo>=b-12.)continue;
          double t0=std::max(a+12.,in.lo),t1=std::min(b-12.,in.hi);
          if(t1<t0)continue;
          for(double t:{t0,t1}){
            auto &n=node(t);if(n.fixed||n.constrained)continue;
            n.high[1]=std::min(n.high[1],in.y_min-y_margin);
            n.low[0]=std::max(n.low[0],hx_lo);n.high[0]=std::min(n.high[0],hx_hi);
          }
        }
      };
      apply_escape(outer_inc,ry+1.5e-3);
      apply_escape(inner_inc,ry+dy_probe+4e-3);
      for(const auto &in:inner_inc){
        for(double t:{in.lo-5.9,in.hi+5.9}){
          if(t<=a+12.||t>=b-12.)continue;
          bool blocked=false;for(const auto &other_in:outer_inc)blocked|=t>=other_in.lo&&t<=other_in.hi;
          if(blocked)continue;
          auto &n=node(t);if(n.fixed)continue;
          n.low[1]=std::max(n.low[1],in.y_min-ry*(1.-frac)+1.5e-3);
          n.low[0]=std::max(n.low[0],hx_lo);n.high[0]=std::min(n.high[0],hx_hi);
        }
      }
    }else if(exclusive){
      for(auto &[t,n]:nodes)if(!n.fixed)for(const auto &[id,c]:contacts){
        if(t<c->at("startMs").get<double>()||t>c->at("endMs").get<double>())continue;
        for(auto oi:local_arcs){const auto &other=s.objects[oi];
          if(other.auxiliary||arc_hand_candidate_allowed(s,other,finger,t)||!s.present(other,t))continue;
          auto passage=oracle.passage_decision(oi,at(route,t),t,finger);
          if(passage.geometry_forbidden)preserve_exclusive_side(n,at(route,t),s.target(other,t));
        }
      }
    }else for(auto &[t,n]:nodes)if(!n.fixed&&(tightened||!ta_clock||!n.constrained))for(const auto &[id,c]:contacts){
      if(t<c->at("startMs").get<double>()||t>c->at("endMs").get<double>())continue;
      double preferred=n.point[0],sum=0;int active=0;
      if(transit&&relaxed&&!n.constrained){preferred=finger.empty()||finger[0]=='L'?0.:1.;}
      else{
        for(auto oi:local_arcs){const auto &own=s.objects[oi];if(!own.auxiliary&&arc_hand_candidate_allowed(s,own,finger,t)&&s.present(own,t)){sum+=s.target(own,t)[0];++active;}}
        if(active)preferred=sum/active;
      }
      for(auto oi:local_arcs){const auto &other=s.objects[oi];if(other.auxiliary||arc_hand_allowed(other,finger))continue;
        const std::vector<double> offsets=(nominal_acceptance_only||(!tightened&&relaxed&&other.end-other.time<2*phase))?std::vector<double>{0.}:std::vector<double>{-phase-5,-phase,0.,phase,phase+5};
        for(double dt:offsets)if(oracle.passage_decision(oi,n.point,t+dt,finger).geometry_forbidden&&(tightened?competing(s,other,t+dt,t):s.present(other,t+dt))){
          auto q=s.target(other,t+dt);const double dx=1.9/8.5+(transit?.025:1.9/8.5*.1),dy=2.5/8.5+(transit?.025:2.5/8.5*.1);
          // Preserve the original separation axis in the canonical frame.
          if(n.point[1]<q[1]-2.5/8.5&&n.low[1]<=q[1]-dy)n.high[1]=std::min(n.high[1],q[1]-dy);
          else if(n.point[1]>q[1]+2.5/8.5&&n.high[1]>=q[1]+dy)n.low[1]=std::max(n.low[1],q[1]+dy);
          else if(n.low[0]<=q[0]-dx&&(preferred<q[0]||n.high[0]<q[0]+dx))n.high[0]=std::min(n.high[0],q[0]-dx);
          else if(n.high[0]>=q[0]+dx)n.low[0]=std::max(n.low[0],q[0]+dx);
        }
      }
    }
  }
  // Preserve an already observed native acquisition as one proposal family.
  // These pointwise anchors come from the fresh physical ledger, not labels
  // or static Source walls. Unanchored clock families remain available.
  if(nominal_acceptance_only&&region.value("preserveNativeAcquisitions",false)){
    std::size_t anchors=0;
    for(const auto &event:report.at("timelineAudit").at("dye")){
      if(event.value("kind",std::string())!="acquire"||!event.contains("source")||
         !contacts.count(event.at("contact"))||!objects.count(event.at("source")))continue;
      const double t=event.at("timeMs");if(t<a||t>b)continue;
      const auto &own=*objects.at(event.at("source"));if(own.kind!="arc")continue;
      auto &n=node(t);source_box(s,own,t,0,n,true);const auto original=at(route,t);
      for(auto oi:local_arcs){const auto &other=s.objects[oi];
        if(other.auxiliary||other.arc.color==own.arc.color||!s.present(other,t)||s.color_released(other,t))continue;
        if(!s.region(other,t).contains(original))preserve_exclusive_side(n,original,s.target(other,t));
      }
      ++anchors;
    }
    detail["nativeAcquisitionAnchors"]={{"count",anchors},{"scope","selected-proposal-only"},{"signoffIssued",false}};
  }
  // A fresh ambiguity witness can select an acquisition-side proposal at
  // that exact clock. This is not a Source keepout: other clocks and all
  // ordinary passage decisions retain their native meaning. Replay decides.
  if(nominal_acceptance_only)for(const auto &event:report.at("timelineAudit").at("ambiguities")){
    if(!event.contains("timeMs")||event.value("contact",std::string()).empty()||!contacts.count(event.at("contact")))continue;
    const double t=event.at("timeMs");if(t<a||t>b)continue;
    const judgment::Object *own=nullptr;std::vector<const judgment::Object*> other;
    for(const auto &id:event.value("sources",json::array()))if(objects.count(id)){
      const auto *o=objects.at(id);if(o->kind!="arc"||!s.present(*o,t))continue;
      if(arc_hand_allowed(*o,finger))own=o;else other.push_back(o);
    }
    if(!own||other.empty())continue;
    auto &n=node(t);source_box(s,*own,t,0,n,true);
    for(const auto *o:other){
      const auto region=s.region(*o,t);const double guard=1e-6;
      Point low{region.center[0]-region.radius_x,region.center[1]-region.radius_y};
      Point high{region.center[0]+region.radius_x,region.clamp_low_sky&&region.center[1]+region.radius_y>=5.5/8.5?1e30:region.center[1]+region.radius_y};
      int axis=-1;bool below=false;double distance=1e100;
      for(int d=0;d<2;++d){
        if(n.low[d]<=low[d]-guard){double delta=std::abs(n.point[d]-std::min(n.high[d],low[d]-guard));if(delta<distance){axis=d;below=true;distance=delta;}}
        if(n.high[d]>=high[d]+guard){double delta=std::abs(n.point[d]-std::max(n.low[d],high[d]+guard));if(delta<distance){axis=d;below=false;distance=delta;}}
      }
      if(axis<0)return reject("no-selected-acquisition-side");
      if(below)n.high[axis]=std::min(n.high[axis],low[axis]-guard);else n.low[axis]=std::max(n.low[axis],high[axis]+guard);
      detail["nativeAcquisitionWitnesses"].push_back({{"timeMs",t},{"avoidSource",o->id},{"scope","selected-proposal-only"},{"axis",axis}});
    }
  }
  // Rejected actual replays may expose the next acquisition in the same
  // local transaction. They refine proposals only, never the native rules.
  for(const auto &event:region.value("nativeAcquisitionFeedback",json::array())){
    if(!contacts.count(event.at("contact"))||!objects.count(event.at("source")))continue;
    const double t=event.at("timeMs");if(t<a||t>b)continue;
    const auto &o=*objects.at(event.at("source"));const auto bound=s.region(o,t);if(!bound.active)continue;
    auto &n=node(t);const double guard=1e-6;
    Point low{bound.center[0]-bound.radius_x,bound.center[1]-bound.radius_y};
    Point high{bound.center[0]+bound.radius_x,bound.clamp_low_sky&&bound.center[1]+bound.radius_y>=5.5/8.5?1e30:bound.center[1]+bound.radius_y};
    int axis=-1;bool below=false;double distance=1e100;
    for(int d=0;d<2;++d){
      if(n.low[d]<=low[d]-guard){double delta=std::abs(n.point[d]-std::min(n.high[d],low[d]-guard));if(delta<distance){axis=d;below=true;distance=delta;}}
      if(n.high[d]>=high[d]+guard){double delta=std::abs(n.point[d]-std::max(n.low[d],high[d]+guard));if(delta<distance){axis=d;below=false;distance=delta;}}
    }
    if(axis<0)return reject("no-selected-replay-acquisition-side");
    if(below)n.high[axis]=std::min(n.high[axis],low[axis]-guard);else n.low[axis]=std::max(n.low[axis],high[axis]+guard);
    detail["nativeAcquisitionWitnesses"].push_back({{"timeMs",t},{"avoidSource",o.id},{"scope","rejected-native-replay-proposal-only"},{"axis",axis}});
  }
  detail["constraintSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-timer.start).count();
  json clocks=json::array();for(const auto &[t,n]:nodes)clocks.push_back(t);detail["nodeClocks"]=clocks;
  json constraints=json::array();for(const auto &[t,n]:nodes)constraints.push_back({t,n.low,n.high,n.fixed});
  const auto key=json({constraints,safe&&tightened}).dump();if(system_key)*system_key=key;
  if(seen&&mode.shape!=RouteShape::Stationary)if(auto it=seen->find(key);it!=seen->end()){
    detail["duplicateSelectedClocks"]=true;
    if(it->second.value("reason",std::string())=="unreachable-selected-clock-boxes"){
      for(const char *key:{"minimumRequiredPeakSpeed","peakSpeedLimit","peakBoundWitness","infeasibilityScope"})detail[key]=it->second.at(key);
      return reject("unreachable-selected-clock-boxes");
    }return reject("duplicate-selected-clocks");
  }
  std::vector<WindowNode> v;for(const auto &[t,n]:nodes)v.push_back(n);
  std::vector<std::size_t> parent(v.size());for(std::size_t i=0;i<v.size();++i)parent[i]=i;
  auto root=[&](std::size_t i){while(parent[i]!=i)i=parent[i];return i;};
  for(auto [lo,hi]:dwells){std::size_t first=v.size();for(std::size_t i=0;i<v.size();++i)if(v[i].time>=lo&&v[i].time<=hi){if(first==v.size())first=i;else parent[root(i)]=root(first);}}
  struct Group {std::size_t first,last;Point low,high,q;};std::vector<Group> groups;
  for(std::size_t i=0;i<v.size();++i){if(i==0||root(i)!=root(i-1))groups.push_back({i,i,v[i].low,v[i].high,v[i].point});else{auto &g=groups.back();g.last=i;for(int d=0;d<2;++d){g.low[d]=std::max(g.low[d],v[i].low[d]);g.high[d]=std::min(g.high[d],v[i].high[d]);}}
  }
  bool conflict=false;
  for(auto &g:groups)for(int d=0;d<2;++d){if(g.low[d]>g.high[d]){conflict=true;detail["conflictingGroup"]=json{{"startMs",v[g.first].time},{"endMs",v[g.last].time},{"low",g.low},{"high",g.high}};}else g.q[d]=std::clamp(g.q[d],g.low[d],g.high[d]);}
  // A necessary bound for THIS chosen-clock box problem, not a proof that
  // the Source or chart is infeasible. Real down dwells provide no movement
  // time. Any path between two rectangles needs at least their separation.
  std::vector<long double> movement_time(groups.size(),0);
  for(std::size_t i=1;i<groups.size();++i)movement_time[i]=movement_time[i-1]+static_cast<long double>(v[groups[i].first].time)-v[groups[i-1].last].time;
  const bool camera_motion=!motion_projection_description().at("keys").empty();
  // Each rectangle endpoint has one immutable projected clock. The pair
  // scan used to project it again for every partner (quadratic camera work).
  struct ProjectedBox {Point entry_low,entry_high,exit_low,exit_high;bool fixed=true;};
  std::vector<ProjectedBox> projected;projected.reserve(groups.size());
  for(const auto &g:groups){
    ProjectedBox box{screen_motion_point(g.low,v[g.first].time),screen_motion_point(g.high,v[g.first].time),
      screen_motion_point(g.low,v[g.last].time),screen_motion_point(g.high,v[g.last].time)};
    if(seed_only)for(std::size_t k=g.first;k<=g.last;++k)box.fixed&=v[k].fixed;
    projected.push_back(box);
  }
  double required_peak=0;std::size_t from=0,to=0;Point required_delta{};
  const auto bound_started=std::chrono::steady_clock::now();
  for(std::size_t i=0;i<groups.size();++i)for(std::size_t j=i+1;j<groups.size();++j){
    if(seed_only&&projected[i].fixed&&projected[j].fixed)continue;
    // Invalid intersections cannot serve as speed-bound premises. A bound
    // using two remaining valid groups is still independently necessary.
    if(groups[i].low[0]>groups[i].high[0]||groups[i].low[1]>groups[i].high[1]||groups[j].low[0]>groups[j].high[0]||groups[j].low[1]>groups[j].high[1])continue;
    const double ti=v[groups[i].last].time,tj=v[groups[j].first].time;
    const auto &ilow=projected[i].exit_low,&ihigh=projected[i].exit_high;
    const auto &jlow=projected[j].entry_low,&jhigh=projected[j].entry_high;
    Point delta{};for(int d=0;d<2;++d)delta[d]=std::max({0.,jlow[d]-ihigh[d],ilow[d]-jhigh[d]});
    // A world-stationary down dwell can move on screen while the camera
    // changes. Use full elapsed time for a conservative screen-space bound;
    // subtracting that dwell would make an invalid infeasibility premise.
    double available=camera_motion?tj-ti:static_cast<double>(movement_time[j]-movement_time[i]);if(available<=0)continue;
    double minimum_distance=compat::hypot(delta[0],delta[1]);
    // Round the pruning premise outward. This only leaves more candidates
    // for the unchanged exact motion review; it never relaxes acceptance.
    double bound=std::max(0.,minimum_distance-eps*std::max(1.,minimum_distance))*1000/(available+eps*std::max(1.,available));
    if(bound>required_peak){required_peak=bound;from=i;to=j;required_delta=delta;}
  }
  detail["speedBoundSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-bound_started).count();
  detail["minimumRequiredPeakSpeed"]=required_peak;detail["peakSpeedLimit"]=speed_limit;
  if(required_peak>speed_limit+eps){
    detail["peakBoundWitness"]={{"fromMs",v[groups[from].last].time},{"toMs",v[groups[to].first].time},{"availableMovementMs",camera_motion?v[groups[to].first].time-v[groups[from].last].time:static_cast<double>(movement_time[to]-movement_time[from])},{"minimumDisplacement",required_delta},{"fromLow",groups[from].low},{"fromHigh",groups[from].high},{"toLow",groups[to].low},{"toHigh",groups[to].high}};
    detail["pruningRoundingGuard"]=eps;
    detail["infeasibilityScope"]="Selected scoring clocks, existing box margins, fixed context and real down dwells only; no whole-Source or game infeasibility claim";
    return reject("unreachable-selected-clock-boxes");
  }
  if(conflict)return reject("source-window-candidate-boxes-conflict");
  if(mode.shape==RouteShape::Stationary){
    Point low{-1e30,-1e30},high{1e30,1e30};double first=b,last=a;bool any=false;
    for(const auto &n:v)if(n.constrained&&!n.fixed){any=true;first=std::min(first,n.time);last=std::max(last,n.time);for(int d=0;d<2;++d){low[d]=std::max(low[d],n.low[d]);high[d]=std::min(high[d],n.high[d]);}}
    if(!any){first=a+(b-a)/3;last=b-(b-a)/3;}
    if(low[0]>high[0]||low[1]>high[1])return reject("no-common-stationary-placement");
    auto x=at(route,a),y=at(route,b);Point target{std::clamp((x[0]+y[0])/2,low[0],high[0]),std::clamp((x[1]+y[1])/2,low[1],high[1])};
    for(auto &g:groups){double t=(v[g.first].time+v[g.last].time)/2;auto q=target;
      if(t<first&&left.fixed&&first>a){double f=(t-a)/(first-a);q={x[0]+f*(target[0]-x[0]),x[1]+f*(target[1]-x[1])};}
      if(t>last&&right.fixed&&b>last){double f=(t-last)/(b-last);q={target[0]+f*(y[0]-target[0]),target[1]+f*(y[1]-target[1])};}
      for(int d=0;d<2;++d)g.q[d]=std::clamp(q[d],g.low[d],g.high[d]);
    }
  }else{
    // Convex box-constrained Dirichlet energy, with each physical down dwell
    // represented by one variable. Fixed iterations affect proposals only.
    for(int pass=0;pass<96;++pass){repair_checkpoint();for(int reverse:{0,1})for(std::size_t j=0;j<groups.size();++j){std::size_t i=reverse?groups.size()-1-j:j;auto &g=groups[i];double weight=0;Point q{0,0};
      if(i){double w=1/(v[g.first].time-v[groups[i-1].last].time);weight+=w;for(int d=0;d<2;++d)q[d]+=w*groups[i-1].q[d];}
      if(i+1<groups.size()){double w=1/(v[groups[i+1].first].time-v[g.last].time);weight+=w;for(int d=0;d<2;++d)q[d]+=w*groups[i+1].q[d];}
      if(weight)for(int d=0;d<2;++d)g.q[d]=std::clamp(q[d]/weight,g.low[d],g.high[d]);
    }}
  }
  if(safe&&tightened){
    bool fast=false;for(std::size_t i=1;i<groups.size();++i){
      fast|=screen_speed_excess(groups[i-1].q,v[groups[i-1].last].time,groups[i].q,v[groups[i].first].time,speed_limit)>eps;
    }
    if(fast){
      // Energy minimization alone can leave a short seam just above the
      // speed ruler. Project against the actual adjacent speed discs while
      // retaining every inset box and fixed boundary. Exact motion review
      // and the complete replay/probe gates still decide admission.
      detail["speedDiscProjection"]=true;
      for(int pass=0;pass<192;++pass){repair_checkpoint();for(int reverse:{0,1})for(std::size_t j=0;j<groups.size();++j){const auto i=reverse?groups.size()-1-j:j;auto &g=groups[i];
        for(int side:{-1,1}){if((side<0&&i==0)||(side>0&&i+1==groups.size()))continue;const auto k=side<0?i-1:i+1;const auto &neighbor=groups[k];
          const double dt=side<0?v[g.first].time-v[neighbor.last].time:v[neighbor.first].time-v[g.last].time;
          const double time=side<0?v[g.first].time:v[g.last].time;
          const double other_time=side<0?v[neighbor.last].time:v[neighbor.first].time;
          auto here=screen_motion_point(g.q,time),there=screen_motion_point(neighbor.q,other_time);
          const double radius=speed_limit*.995*dt/1000,length=distance(here,there);
          if(length>radius&&length>0){
            const auto origin=screen_motion_point({0,0},time),unit=screen_motion_point({1,1},time);
            for(int axis=0;axis<2;++axis)g.q[axis]=(there[axis]+(here[axis]-there[axis])*radius/length-origin[axis])/(unit[axis]-origin[axis]);
          }
          for(int axis=0;axis<2;++axis)g.q[axis]=std::clamp(g.q[axis],g.low[axis],g.high[axis]);
        }
      }}
    }
  }
  for(const auto &g:groups){bool fixed=false;for(std::size_t i=g.first;i<=g.last;++i)fixed|=v[i].fixed;for(std::size_t i=g.first;i<=g.last;++i){v[i].point=g.q;v[i].fixed=fixed;}}
  json fitted=json::array();for(const auto &n:v)fitted.push_back({{"timeMs",n.time},{"point",n.point}});json fitted_route={{"path",fitted}};
  auto local_plan=[&](const json &path){return json{{"contacts",{{{"id","local-window"},{"finger",finger},{"startMs",a},{"endMs",b},{"path",path}}}}};};
  auto candidate_review=review_route_motion(local_plan(fitted));
  if(seed_only){double lo=b,hi=a;for(const auto &[id,c]:contacts){lo=std::min(lo,c->at("startMs").get<double>());hi=std::max(hi,c->at("endMs").get<double>());}candidate_review=review_route_motion(clipped_route(fitted_route,finger,std::max(a,lo),std::min(b,hi)));}
  json old_path=clipped_route(route,finger,a,b).at("contacts")[0].at("path");
  if(!candidate_review.at("yellowLineClear").get<bool>()){
    const auto old_review=review_route_motion(local_plan(old_path));
    const bool witness_proposal=detail.contains("nativeAcquisitionWitnesses")&&
      candidate_review.at("yellowRegionCount").get<int>()<=old_review.at("yellowRegionCount").get<int>()&&
      candidate_review.at("invalidRouteConditions").get<int>()<=old_review.at("invalidRouteConditions").get<int>();
    detail["peakSpeed"]=candidate_review.at("route").at("peakSpeed");
    detail["beforeYellowCount"]=old_review.at("yellowRegionCount");detail["afterYellowCount"]=candidate_review.at("yellowRegionCount");
    if(!witness_proposal)return reject("continuous-window-yellow-remains");
    detail["nativeDefectProposalOnly"]=true; // Full ECO non-regression still applies.
  }
  double gain=measure_route_motion(local_plan(old_path)).at("motionDemand").get<double>()-measure_route_motion(local_plan(fitted)).at("motionDemand").get<double>();if(gain<=eps&&!mode.has(EcoSafety))return reject("no-local-motion-reduction");
  Recipe out;out.mode=mode;out.mode.tightened=tightened;out.family=tightened?"tightened-"+family:family;out.first=region_index;out.time=a;out.end_time=b;out.targets={region_index};out.gain=gain;
  for(const auto &[id,ptr]:contacts){const auto &c=*ptr;double lo=std::max(a,c.at("startMs").get<double>()),hi=release_source&&std::abs(c.at("endMs").get<double>()-release_source->end)<=eps?b:std::min(b,c.at("endMs").get<double>());if(hi<=lo)continue;json path={{{"timeMs",lo},{"point",at(fitted_route,lo)}}};
    for(const auto &k:fitted)if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);
    path.push_back({{"timeMs",hi},{"point",at(fitted_route,hi)}});auto fixed_at=[&](double t){auto i=std::lower_bound(v.begin(),v.end(),t,[](const WindowNode &n,double x){return n.time<x;});return i!=v.end()&&i->time==t&&i->fixed;};out.edits.push_back({id,out.family,lo,hi,path,fixed_at(lo),fixed_at(hi)});
  }
  if(out.edits.empty())return reject("no-authorized-contact");detail["status"]="physically-clearing-proposal";detail["fittedNodes"]=v.size();detail["downDwells"]=dwells.size();detail["localMotionReduction"]=gain;out.id=out.edits.front().id;for(auto &edit:out.edits)edit.mode=out.mode;return out;
}
}
