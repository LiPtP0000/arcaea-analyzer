#pragma once

#include "arcaea/judgment/source.hpp"

#include <optional>
#include <tuple>

namespace arcaea::schedule::eda {

bool dual_red_clear(const json &signoff);
using YellowRouteRank=std::tuple<std::size_t,std::size_t,std::size_t,double>;
YellowRouteRank yellow_route_rank(const json &signoff);

// The retained route carries fresh, independent proof for both views.
class RedClearCheckpoint {
public:
  explicit RedClearCheckpoint(std::string path={});
  bool observe(const json &layout,const json &signoff);
  std::size_t updates() const {return updates_;}
  void restore(json &layout) const;
  json progress() const;

private:
  std::string path_;
  std::optional<json> best_;
  YellowRouteRank rank_{};
  std::size_t updates_=0;
  bool saved_=false;
};

}
