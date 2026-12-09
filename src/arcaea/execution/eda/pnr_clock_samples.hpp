#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

namespace arcaea::schedule::eda::global_detail {

// Short overlaps and single-source routes stay inline. Long chained
// contacts retain every clock in the spill buffer.
class ClockSamples {
  std::array<double,48> local{};
  std::size_t used=0;
  std::vector<double> spill;
public:
  void push_back(double clock){
    if(spill.empty()){
      if(used<local.size()){
        local[used++]=clock;
        return;
      }
      spill.reserve(2*local.size());
      spill.insert(spill.end(),local.data(),local.data()+used);
    }
    spill.push_back(clock);
    ++used;
  }

  const double *begin() const {return spill.empty()?local.data():spill.data();}
  const double *end() const {return begin()+used;}
  std::size_t size() const {return used;}
  double front() const {return *begin();}
  double operator[](std::size_t index) const {return begin()[index];}

  template<class SameClock>
  void sort_unique(SameClock same){
    auto *first=spill.empty()?local.data():spill.data();
    std::sort(first,first+used);
    used=std::unique(first,first+used,same)-first;
    if(!spill.empty())spill.resize(used);
  }
};

} // namespace arcaea::schedule::eda::global_detail
