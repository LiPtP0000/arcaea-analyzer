#pragma once

#include "arcaea/judgment/source.hpp"
#include <map>
#include <string_view>

namespace arcaea::schedule::eda::eco_pnr_detail {

class EcoOperatorAudit {
  struct Counts {std::size_t calls=0,proposals=0,commits=0;};
  std::map<std::string_view,Counts> counts_;
  inline static thread_local EcoOperatorAudit *active_=nullptr;
  EcoOperatorAudit *previous_=active_;
  friend class EcoOperatorScope;
public:
  explicit EcoOperatorAudit(bool enabled){active_=enabled?this:nullptr;}
  ~EcoOperatorAudit(){active_=previous_;}
  bool enabled() const {return active_==this;}
  void proposal(std::string_view name){if(enabled())++counts_[name].proposals;}
  void commit(std::string_view name){if(enabled())++counts_[name].commits;}

  json report() const {
    json rows=json::object();
    for(const auto &[name,value]:counts_)
      rows[std::string(name)]={{"calls",value.calls},{"proposals",value.proposals},{"commits",value.commits}};
    return rows;
  }
};

// The scope covers a generator and its synchronous candidate callbacks.
// Deferred writes retain the operator name when they leave this scope.
class EcoOperatorScope {
  inline static thread_local std::string_view current_;
  std::string_view previous_=current_;
public:
  explicit EcoOperatorScope(std::string_view name){
    if(auto *audit=EcoOperatorAudit::active_){
      current_=name;
      ++audit->counts_[name].calls;
    }
  }
  ~EcoOperatorScope(){current_=previous_;}
  static std::string_view name(std::string_view fallback){
    return current_.empty()?fallback:current_;
  }
};

} // namespace arcaea::schedule::eda::eco_pnr_detail
