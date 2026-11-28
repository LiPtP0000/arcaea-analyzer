
#include "arcaea/demands/aggregate.hpp"
#include "arcaea/judgment/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

namespace arcaea::local {
double aggregate(const std::vector<double> &v, const std::vector<double> &seconds) {
  if (v.size()!=seconds.size()) throw std::invalid_argument("Local duration mismatch");
  std::vector<std::size_t> order; double total=0, peak=0;
  for(std::size_t i=0;i<v.size();++i) {
    if(!std::isfinite(v[i]) || v[i]<0 || !std::isfinite(seconds[i]) || seconds[i]<0)
      throw std::invalid_argument("Invalid local measurement");
    if(seconds[i]>0) {order.push_back(i);total+=seconds[i];peak=std::max(peak,v[i]);}
  }
  if(total==0) return 0;
  std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){return v[a]>v[b];});
  double need=.1*total, used=0, sum=0;
  for(auto i:order) {double take=std::min(seconds[i],need-used);if(take<=0)break;sum+=take*v[i];used+=take;}
  return .5*(peak+sum/need);
}
json measure(const control::Context &ctx, const json &e, const json &hw,
             const json &reading, const json &multi, const json &endurance, const json &rhythm) {
  json rows=json::array(); std::vector<double> seconds;
  std::array<std::vector<double>,8> values;
  const auto &notes=reading.at("visual").at("perNote");
  std::vector<double> times;
  for(auto &a:e.at("contactActions")) if(!a.value("special",false))times.push_back(a.at("time"));
  std::sort(times.begin(),times.end()); times.erase(std::unique(times.begin(),times.end()),times.end());
  // Reuse accepted musical-tempo anchors, rather than interpreting visual SV
  // events as changes in the beat grid. Lookups are logarithmic in anchor count.
  std::vector<std::array<double,3>> anchors;
  for(auto &a:rhythm.at("pattern").at("tempo").at("anchors"))
    anchors.push_back({a.at("time"),a.at("bpm"),a.at("beat")});
  auto beat=[&](double t) {
    auto it=std::upper_bound(anchors.begin(),anchors.end(),t,[](double time,const auto &a){return time<a[0];});
    const auto &a=it==anchors.begin()?anchors.front():*std::prev(it);
    return a[2]+(t-a[0])*a[1]/60000;
  };
  for(auto &s:endurance.at("series")) {
    double t=s.at("time"), end=s.at("end"), lo=end-2000;
    std::array<double,8> x{}; double count=0, slow=0, sv=0, occ=0, aim=0, leftAim=0, leftArc=0;
    std::array<std::vector<double>,2> hand;
    for(auto &a:e.at("contactActions"))
      if(!a.at("hand").is_null() && !a.value("special",false) && a.at("time").get<double>()>=lo && a.at("time").get<double>()<end)
        hand[a.at("hand")=="L"?0:1].push_back(a.at("time"));
    double rate=std::max(s.at("actionRate").at(0).get<double>(),s.at("actionRate").at(1).get<double>());
    double move=s.at("movement").at(0).get<double>()+s.at("movement").at(1).get<double>();
    x[0]=rate*(1+std::log1p(move));
    for(auto &a:hw.at("aim")) if(a.at("time").get<double>()>=lo && a.at("time").get<double>()<end)
      {double value=a.at("bits").get<double>()/2;aim+=value;if(a.at("hand")=="L")leftAim+=value;}
    x[2]=aim;
    for(auto &p:ctx.sessions) {
      double a=std::max(lo,p.start),b=std::min(end,p.end);
      if(!p.verified || p.finger<0 || b<=a || p.path.size()<2)continue;
      auto prev=geometry::path_position(p.path,a); double length=0,turn=0;std::array<double,2> old{};
      for(double z=a;z<b;z+=20) {
        auto next=geometry::path_position(p.path,std::min(b,z+20));std::array<double,2> d{next[0]-prev[0],next[1]-prev[1]};
        length+=compat::hypot(d[0],d[1]);double n=compat::hypot(d[0],d[1])*compat::hypot(old[0],old[1]);
        if(n>1e-12)turn+=std::max(0.,1-(d[0]*old[0]+d[1]*old[1])/n);
        prev=next;old=d;
      }
      double value=length/2+.1*turn;x[3]+=value;if(p.finger%2==0)leftArc+=value;
    }
    std::vector<int> gaps;double irregular=0;int ng=0;
    for(std::size_t i=1;i<times.size();++i)if(times[i]>=end-4000 && times[i]<end && times[i]-times[i-1]<1000) {
      double gap=times[i]-times[i-1], b=beat(times[i])-beat(times[i-1]);if(b<=0 || gap<=10)continue;
      double lg=std::log2(b),r=std::max(0.,std::abs(lg-std::round(lg))-2/gap/std::log(2.));
      irregular+=std::min(1.,r/.4);++ng;gaps.push_back(int(std::round(lg*12)));
    }
    std::map<std::pair<int,int>,std::map<int,int>> contexts;
    for(std::size_t i=2;i<gaps.size();++i)++contexts[{gaps[i-2],gaps[i-1]}][gaps[i]];
    double entropy=0, support=0;
    for(auto &[k,counts]:contexts){int n=0;for(auto [v,c]:counts)n+=c;if(n<4)continue;
      double h=0;for(auto [v,c]:counts){double p=double(c)/n;h-=p*std::log2(p);}entropy+=h*n;support+=n;}
    x[4]=(ng?irregular/ng:0)+(support?entropy/support:0);
    for(auto &a:hw.at("events"))if(a.at("time").get<double>()>=lo && a.at("time").get<double>()<end)
      x[5]+=a.at("weight").get<double>()/2;
    std::array<double,2> means{},cvs{};bool enough=true;
    for(int h=0;h<2;++h){if(hand[h].size()<3){enough=false;continue;}double sum=0,square=0;
      for(std::size_t i=1;i<hand[h].size();++i){double d=hand[h][i]-hand[h][i-1];sum+=d;square+=d*d;}
      means[h]=sum/(hand[h].size()-1);cvs[h]=means[h]>0?std::sqrt(std::max(0.,square/(hand[h].size()-1)-means[h]*means[h]))/means[h]:0;
    }
    if(enough && means[0]>0 && means[1]>0)x[5]+=std::abs(std::log2(means[0]/means[1]))+.5*std::abs(cvs[0]-cvs[1]);
    bool multi_active=false;
    for(auto &a:multi.at("starts"))if(a.at("time").get<double>()>=lo && a.at("time").get<double>()<end) {
      x[6]+=a.at("value").get<double>()/2;
      if(a.at("time").get<double>()>=t)multi_active=true;
    }
    for(auto &a:multi.at("localSamples")) {
      double a0=a.at("time"),b0=a0+a.at("seconds").get<double>()*1000;
      double overlap=std::max(0.,std::min(end,b0)-std::max(lo,a0))/2000;
      x[6]+=overlap*(a.at("extra").get<double>()+a.at("demand").get<double>());
      if(std::min(end,b0)>std::max(t,a0))multi_active=true;
    }
    for(auto &a:multi.at("localAnchored"))if(a.at("time").get<double>()>=lo && a.at("time").get<double>()<end)x[6]+=a.at("intensity").get<double>()/8;
    for(auto &p:notes)if(p.at("time").get<double>()>=lo && p.at("time").get<double>()<end){
      ++count;slow+=std::max(0.,std::log(.75/std::max(.05,p.at("speed").get<double>())));sv+=p.at("svError").get<double>();
      if(p.at("occludedFraction").get<double>()>0)occ+=std::max(0.,1-p.at("clearLeadMs").get<double>()/500);
    }
    // No inverse-difficulty or unconditional diversity offset.
    x[7]=count?(slow/.0738+sv/.0753+occ/.0448)/count:0;
    auto power=s.at("load").get<std::array<double,2>>();double peak=endurance.at("powerPeak");
    for(int h=0;h<2;++h)x[1]=std::max(x[1],peak>0?s.at("ratios").at("30").at(h).get<double>()*power[h]/peak:0);
    // Endurance excludes special clicks from ordinary action rate. A frame
    // containing only mandatory multi contacts is still playable, not rest.
    bool active=s.at("active").get<bool>() || multi_active;seconds.push_back(active?(end-t)/1000:0);
    for(std::size_t a=0;a<8;++a)values[a].push_back(x[a]);
    std::array<double,8> shares{};shares.fill((power[0]+power[1])>0?power[0]/(power[0]+power[1]):.5);
    if(x[2]>0)shares[2]=leftAim/x[2];
    if(x[3]>0)shares[3]=leftArc/x[3];
    rows.push_back({{"handShares",shares},{"time",t},{"end",end},{"active",active},{"loads",x},{"power",power},
                   {"contactPower",s.at("actionRate")},{"fatigue",s.at("ratios")}});
  }
  json features=json::object();for(std::size_t i=0;i<8;++i)features[axes[i]]=i==1?endurance.at("score").get<double>():aggregate(values[i],seconds);
  return {{"version",version},{"stepMs",250},{"rows",rows},{"features",features},
          {"unitsStatus","provisional-until-human-anchor-confirmation"}};
}

json score(const json &record,const json &bundle) {
  if(!record.contains("local") || record.at("local").at("version")!=version)throw std::invalid_argument("Local record required; re-extract AFF");
  const auto &m=bundle.at("predictor").at("localModel");
  int exponent=m.at("exponent"),tau=m.at("tauSeconds");
  if((exponent!=1&&exponent!=4)||(tau!=12&&tau!=30&&tau!=60))throw std::invalid_argument("Unsupported local model");
  const auto &pars=bundle.at("predictor").at("lowModel").at("parameters");
  if(pars.size()!=9)throw std::invalid_argument("Invalid local parameter count");
  std::array<double,8> weights{};for(std::size_t i=0;i<8;++i)weights[i]=pars.at(i+1);double gamma=weights[1];
  if(!std::isfinite(gamma)||gamma<0)throw std::invalid_argument("Invalid fatigue coefficient");
  for(double w:weights)if(!std::isfinite(w)||w<0)throw std::invalid_argument("Invalid axis weight");
  json contributions=json::object(),z=json::object(),segments=json::array(),hotspots=json::array();
  for(auto &a:axes){contributions[a]=0.;z[a]=0.;}
  double fresh=0,loaded=0;
  std::vector<const json*> orientations{&record.at("local").at("rows")};
  if(record.at("local").contains("mirrorRows"))orientations.push_back(&record.at("local").at("mirrorRows"));
  for(auto rows:orientations) {
    std::vector<double> a,b,durations;std::array<std::vector<double>,8> attribution,normalized;
    for(auto &r:*rows) {
      auto x=r.at("loads").get<std::array<double,8>>();
      auto ratio=r.at("fatigue").at(std::to_string(tau)).get<std::array<double,2>>();
      auto handShares=r.at("handShares").get<std::array<double,8>>();
      for(double value:ratio)if(!std::isfinite(value)||value<0)throw std::invalid_argument("Invalid local fatigue ratio");
      for(double value:handShares)if(!std::isfinite(value)||value<0||value>1)throw std::invalid_argument("Invalid local hand share");
      double start=r.at("time"),end=r.at("end");
      if(!std::isfinite(start)||!std::isfinite(end)||end<start)throw std::invalid_argument("Invalid local interval");
      double base=0,fatigued=0;std::array<double,8> terms{};
      for(std::size_t i=0;i<8;++i) {
        double ref=m.at("reference").at(axes[i]);
        if(!std::isfinite(x[i])||x[i]<0||!std::isfinite(ref)||ref<=0)throw std::invalid_argument("Invalid local load/reference");
        double v=std::log1p(x[i])/std::log1p(ref);normalized[i].push_back(v);
        if(i==1)continue;
        terms[i]=weights[i]*v;base+=std::pow(terms[i],exponent);
        double extra=handShares[i]*ratio[0]+(1-handShares[i])*ratio[1];
        double factor=(i!=4&&i!=7)?1+gamma*extra:1;
        fatigued+=std::pow(terms[i]*factor,exponent);
      }
      base=std::pow(base,1./exponent);fatigued=std::pow(fatigued,1./exponent);
      a.push_back(base);b.push_back(fatigued);durations.push_back(r.at("active").get<bool>()?(r.at("end").get<double>()-r.at("time").get<double>())/1000:0);
      for(std::size_t i=0;i<8;++i)attribution[i].push_back(base>0?std::pow(terms[i],exponent)/std::pow(base,exponent-1):0);
    }
    double n=orientations.size(),f=aggregate(a,durations),l=aggregate(b,durations);fresh+=f/n;loaded+=l/n;
    // Euler allocation in normalized coordinates. Integrate using the same
    // peak/tail selection as the clean aggregation, never per-axis maxima.
    double peak=0,total=std::accumulate(durations.begin(),durations.end(),0.);
    for(std::size_t j=0;j<a.size();++j)if(durations[j]>0)peak=std::max(peak,a[j]);
    std::vector<std::size_t> order(a.size());std::iota(order.begin(),order.end(),0);
    std::stable_sort(order.begin(),order.end(),[&](auto i,auto j){return a[i]>a[j];});
    double ties=0;for(std::size_t j=0;j<a.size();++j)if(durations[j]>0&&a[j]==peak)ties+=durations[j];
    double remaining=.1*total;
    for(auto j:order)if(durations[j]>0){
      double take=std::min(durations[j],remaining);remaining-=take;
      double share=.5*(ties>0&&a[j]==peak?durations[j]/ties:0)+.5*(total>0?take/(.1*total):0);
      for(std::size_t i=0;i<8;++i)contributions[axes[i]]=contributions[axes[i]].get<double>()+share*attribution[i][j]/n;
    }
    for(std::size_t i=0;i<8;++i)z[axes[i]]=z[axes[i]].get<double>()+aggregate(normalized[i],durations)/n;
    if(rows==orientations.front()) {
      std::vector<std::size_t> ranked=order;std::stable_sort(ranked.begin(),ranked.end(),[&](auto i,auto j){return b[i]>b[j];});
      for(auto j:ranked)if(durations[j]>0&&hotspots.size()<5)hotspots.push_back({{"start",rows->at(j).at("time")},{"end",rows->at(j).at("end")},{"fresh",a[j]},{"fatigued",b[j]},{"increment",b[j]-a[j]}});
    }
  }
  contributions["endurance"]=std::max(0.,loaded-fresh);
  double intercept=pars.at(0);if(!std::isfinite(intercept))throw std::invalid_argument("Invalid local intercept");
  double raw=intercept+loaded,estimate=std::max(7.,raw);
  for(std::size_t i=0;i<8;++i)segments.push_back({{"axis",axes[i]},{"feature",axes[i]},{"load",z[axes[i]]},{"used",z[axes[i]]},{"slope",i==1?gamma:weights[i]},{"contribution",contributions[axes[i]]}});
  return {{"format","arcaea-native-record-score/1"},{"modelVersion",bundle.at("modelVersion")},
          {"estimate",estimate},{"score",estimate},{"displayScore",std::min(10.,estimate)},
          {"raw",raw},{"intercept",intercept},{"contributions",contributions},{"scoreOffset",estimate-loaded},
          {"scaleAdjustment",estimate-raw},{"scale",raw>=7?1:0},{"segments",segments},{"z",z},
          {"freshEstimate",std::max(7.,intercept+fresh)},{"fatigueIncrement",loaded-fresh},
          {"estimateIncrement",estimate-std::max(7.,intercept+fresh)},{"hotspots",hotspots},
          {"attributionConvention","Clean Euler allocation plus the fatigue on/off difference; not causal shares"}};
}
}
