
#include "arcaea/model/predictor.hpp"
#include "arcaea/demands/spatial.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <cstdint>

namespace arcaea::risk {
namespace {
double entropy(const std::map<int,int> &counts) {
  double total=0,result=0;for(auto [key,n]:counts)total+=n;
  for(auto [key,n]:counts){double p=n/total;result-=p*std::log2(p);}return result;
}
int count(const std::map<int,int> &counts) {
  int result=0;for(auto [key,n]:counts)result+=n;return result;
}
}

extern "C" int arcaea_risk_rhythm(const double *onsets,std::int64_t notes,
    const double *anchors,std::int64_t tempos,const double *queries,std::int64_t frames,
    int include_last,int phrase,double *output) {
  if(notes<0||tempos<0||frames<0)return 1;
  try {
    arcaea::json ledger={{"onsets",arcaea::json::array()},{"tempo",arcaea::json::array()}},rows=arcaea::json::array();
    for(std::int64_t i=0;i<notes;++i)ledger["onsets"].push_back(onsets[i]);
    for(std::int64_t i=0;i<tempos;++i)ledger["tempo"].push_back({{"time",anchors[3*i]},{"bpm",anchors[3*i+1]},{"beat",anchors[3*i+2]}});
    for(std::int64_t i=0;i<frames;++i) {
      if(!std::isfinite(queries[i]))return 2;
      rows.push_back({{"end",queries[i]}});
    }
    if(!include_last&&frames)rows.push_back({{"end",queries[frames-1]+1}});
    auto values=arcaea::risk::note_rhythm(ledger,rows,phrase!=0);
    for(std::int64_t i=0;i<frames;++i)for(int k=0;k<2;++k)output[2*i+k]=values[i][k];
    return 0;
  } catch(...) {return 3;}
}
std::vector<std::array<double,2>> note_rhythm(const json &ledger,const json &rows,bool reset_phrase) {
  std::vector<std::array<double,2>> result(rows.size());
  auto notes=ledger.at("onsets").get<std::vector<double>>();
  if(notes.size()<2)return result;
  std::vector<std::array<double,3>> anchors;
  for(const auto &a:ledger.at("tempo")) {
    double time=a.at("time"),bpm=a.at("bpm"),beat=a.at("beat");
    if(!std::isfinite(time)||!std::isfinite(bpm)||!std::isfinite(beat)||bpm<=0||
       (!anchors.empty()&&time<anchors.back()[0]))throw std::invalid_argument("Invalid musical tempo");
    anchors.push_back({time,bpm,beat});
  }
  if(anchors.empty())throw std::invalid_argument("Missing musical tempo");
  std::vector<double> beats;
  for(std::size_t i=0;i<notes.size();++i) {
    double t=notes[i];
    if(!std::isfinite(t)||(i&&t<notes[i-1]))throw std::invalid_argument("Invalid musical onsets");
    auto it=std::upper_bound(anchors.begin(),anchors.end(),t,[](double time,const auto &a){return time<a[0];});
    const auto &a=it==anchors.begin()?anchors.front():*std::prev(it);
    beats.push_back(a[2]+(t-a[0])*a[1]/60000);
  }
  std::vector<bool> long_gap(notes.size());
  if(reset_phrase)for(std::size_t j=1;j<notes.size();++j) {
    std::vector<double> previous;
    for(std::size_t k=j>32?j-32:1;k<j;++k)if(notes[k]-notes[k-1]>10)previous.push_back(notes[k]-notes[k-1]);
    if(!previous.empty()) {
      std::sort(previous.begin(),previous.end());std::size_t m=previous.size()/2;
      double median=previous.size()%2?previous[m]:(previous[m-1]+previous[m])/2;
      long_gap[j]=notes[j]-notes[j-1]>=4*median;
    }
  }
  for(std::size_t frame=0;frame<rows.size();++frame) {
    double end=rows.at(frame).at("end");
    auto hi=(frame+1==rows.size()?std::upper_bound(notes.begin(),notes.end(),end):std::lower_bound(notes.begin(),notes.end(),end))-notes.begin();
    std::vector<int> tokens,phrases;int phrase=0;double metrical=0;
    for(auto j=std::max(decltype(hi)(1),hi-32);j<hi;++j) {
      double gap=notes[j]-notes[j-1],b=beats[j]-beats[j-1];
      if(gap<=10||b<=0||(reset_phrase?long_gap[j]:b>=2)){++phrase;if(reset_phrase){tokens.clear();phrases.clear();metrical=0;}continue;}
      double lg=std::log2(b),residual=std::max(0.,std::abs(lg-std::floor(lg+.5))-2/gap/std::log(2.));
      metrical+=std::min(1.,residual/.4);tokens.push_back(int(std::floor(lg*12+.5)));phrases.push_back(phrase);
    }
    if(reset_phrase) {
      std::map<int,int> selected;for(int token:tokens)++selected[token];
      for(int order=std::min(8,int(tokens.size())-1);order>=1;--order) {
        std::map<int,int> following;int support=0;
        for(std::size_t j=order;j<tokens.size();++j)
          if(std::equal(tokens.begin()+j-order,tokens.begin()+j,tokens.end()-1-order))
            {++following[tokens[j]];++support;}
        if(support>=2){selected=std::move(following);break;}
      }
      result[frame]={tokens.empty()?0:metrical/tokens.size(),tokens.size()>1?entropy(selected):0};
      continue;
    }
    std::map<int,int> counts;std::map<int,std::map<int,int>> first;
    std::map<std::pair<int,int>,std::map<int,int>> second;
    for(std::size_t j=0;j<tokens.size();++j) {
      ++counts[tokens[j]];
      if(j&&phrases[j-1]==phrases[j])++first[tokens[j-1]][tokens[j]];
      if(j>=2&&phrases[j-2]==phrases[j])++second[{tokens[j-2],tokens[j-1]}][tokens[j]];
    }
    double variation=0;int predictions=0;
    for(std::size_t j=1;j<tokens.size();++j)if(phrases[j-1]==phrases[j]) {
      const auto *selected=&counts;
      if(count(first[tokens[j-1]])>=3)selected=&first[tokens[j-1]];
      if(j>=2&&phrases[j-2]==phrases[j]&&count(second[{tokens[j-2],tokens[j-1]}])>=3)selected=&second[{tokens[j-2],tokens[j-1]}];
      variation+=entropy(*selected);++predictions;
    }
    result[frame]={tokens.empty()?0:metrical/tokens.size(),predictions?variation/predictions:0};
  }
  return result;
}
}

extern "C" int arcaea_risk_spatial(const double *times,const int64_t *codes,int64_t notes,const double *queries,int64_t frames,int include_last,double *output) {
  if(notes<0||frames<0)return 1;
  try {
    std::vector<double> t,q;std::vector<std::array<int64_t,4>> values;
    for(int64_t i=0;i<notes;++i) {if(!std::isfinite(times[i]))return 2;t.push_back(times[i]);values.push_back({codes[4*i],codes[4*i+1],codes[4*i+2],codes[4*i+3]});}
    for(int64_t i=0;i<frames;++i) {if(!std::isfinite(queries[i]))return 2;q.push_back(queries[i]);}
    auto result=arcaea::risk::spatial_profile(t,values,q,include_last!=0);std::copy(result.begin(),result.end(),output);return 0;
  } catch(...) {return 3;}
}
