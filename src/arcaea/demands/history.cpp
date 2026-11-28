
// Label-free integration of the explicit two-time-constant fatigue formula.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
extern "C" int arcaea_risk_history(const double *power,const double *edges,std::int64_t n,
    double reference,double threshold,double loading,double recovery,double fresh,double exponent,int fractional,double *out) {
  if(exponent!=1&&exponent!=2)return 4;
  if(n<0||!std::isfinite(reference)||!std::isfinite(threshold)||!std::isfinite(loading)||!std::isfinite(recovery)||!std::isfinite(fresh)||reference<=0||threshold<0||loading<=0||recovery<=0||recovery>loading||fresh<0)return 1;
  using Pair=std::array<double,2>;
  std::vector<Pair> driver(n),states(n+1),hazard(n+1),rates(n);
  for(std::int64_t i=0;i<n;++i) {
    double seconds=(edges[i+1]-edges[i])/1000;
    if(!std::isfinite(seconds)||seconds<0)return 2;
    for(int h=0;h<2;++h) {
      double p=power[2*i+h];if(!std::isfinite(p)||p<0)return 3;
      double excess=p<=reference*threshold?0:std::max(0.,p/reference-threshold);
      driver[i][h]=fractional==2?(p>0?std::pow(p/(p+reference*threshold),2):0):fractional?(p>0?std::max(0.,p-reference*threshold)/p:0):std::pow(excess,exponent);
      rates[i][h]=1/(driver[i][h]>=states[i][h]?loading:recovery);
      double decay=std::exp(-rates[i][h]*seconds);
      states[i+1][h]=states[i][h]*decay+driver[i][h]*(1-decay);
      hazard[i+1][h]=hazard[i][h]+rates[i][h]*seconds;
    }
  }
  for(std::int64_t i=0;i<n;++i) {
    double cutoff=edges[i+1]-fresh*1000;
    for(int h=0;h<2;++h)out[2*i+h]=0;
    if(cutoff<=edges[0])continue;
    auto j=std::min(n-1,std::int64_t(std::upper_bound(edges,edges+n+1,cutoff)-edges-1));
    double seconds=(cutoff-edges[j])/1000;
    for(int h=0;h<2;++h) {
      double decay=std::exp(-rates[j][h]*seconds);
      double before=states[j][h]*decay+driver[j][h]*(1-decay);
      out[2*i+h]=before*std::exp(-(hazard[i+1][h]-hazard[j][h]-rates[j][h]*seconds));
    }
  }
  return 0;
}
