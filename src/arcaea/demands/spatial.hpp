#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <vector>

namespace arcaea::risk {
// Spatial labels have no timing-gap or movement-distance terms. A bijective
// relabelling (including a horizontal mirror) preserves conditional entropy.
inline std::vector<double> spatial_profile(const std::vector<double> &times,
    const std::vector<std::array<int64_t,4>> &symbols,
    const std::vector<double> &queries,bool include_last=true) {
  if(times.size()!=symbols.size()||!std::is_sorted(times.begin(),times.end()))
    throw std::invalid_argument("Invalid spatial sequence");
  std::vector<double> result(queries.size());
  for(std::size_t i=0;i<queries.size();++i) {
    auto hi=include_last&&i+1==queries.size()?std::upper_bound(times.begin(),times.end(),queries[i]):std::lower_bound(times.begin(),times.end(),queries[i]);
    std::size_t end=hi-times.begin(),begin=end>32?end-32:0;
    if(end-begin<3)continue;
    double n=end-begin-1;
    for(int channel=0;channel<4;++channel) {
      std::map<int64_t,int> context;
      std::map<std::pair<int64_t,int64_t>,int> joint;
      for(std::size_t j=begin;j+1<end;++j) {
        auto left=symbols[j][channel],right=symbols[j+1][channel];
        ++context[left];++joint[{left,right}];
      }
      for(const auto &[pair,count]:joint)
        result[i]-=count/n*std::log2(double(count)/context[pair.first])/4;
    }
  }
  return result;
}
}
