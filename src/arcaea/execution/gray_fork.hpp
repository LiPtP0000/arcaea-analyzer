#pragma once
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include <algorithm>
#include <cmath>
#include <optional>

namespace arcaea::schedule {
// Two opposite Arc judgments can be credited to one index while dye is
// released. As their paths separate, approach the two exterior hitboxes
// together so each index can acquire its own color on the common timeline.
inline std::optional<json> paired_gray_fork(const judgment::Source &s,
    const json &plan,const json &witness,const judgment::Object &branch,
    const json &consumer,double phase,double down_shift=0) {
  const double t=witness.at("timeMs");
  if(branch.arc.color!=0&&branch.arc.color!=1)return {};
  if(consumer.at("finger")!=required_arc_hand(1-int(branch.arc.color))+".index")return {};
  const auto &contacts=plan.at("contacts");
  auto owner=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){
    return c.at("finger")==required_arc_hand(int(branch.arc.color))+".index"&&
           c.at("startMs").get<double>()<=t&&c.at("endMs").get<double>()>=t;
  });
  const bool borrow_idle=owner==contacts.end()||owner->at("endMs").get<double>()<=t+phase;
  if(!borrow_idle&&down_shift!=0)return {};
  for(const auto &hit:plan.at("report").at("judgmentHits")){
    if(hit.at("contact")!=consumer.at("id")||!hit.value("nativeColorReleased",false)||
       std::abs(hit.at("timeMs").get<double>()-t)>1e-7)continue;
    auto peer=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==hit.at("source");});
    if(peer==s.objects.end()||peer->kind!="arc"||peer->arc.color!=1-branch.arc.color)continue;
    const double begin=std::max({branch.time,peer->time,t-2*phase});
    const double end=borrow_idle?std::min(branch.end,peer->end):std::min({branch.end,peer->end,t+3*phase});
    if(begin>=end)continue;
    const double look=std::min(end,t+phase);
    auto target=s.target(branch,look),other=s.target(*peer,look);
    const int axis=std::abs(target[0]-other[0])>=std::abs(target[1]-other[1])?0:1;
    const double delta=target[axis]-other[axis];
    if(std::abs(delta)<1e-7)continue;
    const double sign=delta>0?1.:-1.;
    const double radius=axis?2.5/8.5:1.9/8.5;
    const double clearance=radius*(1+judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>())+1e-4;
    auto outside=[&](const judgment::Object &own,const judgment::Object &rival,double direction,double clock){
        auto q=s.target(own,clock),opposite=s.target(rival,clock);
        q[axis]=direction*std::max(direction*q[axis],direction*opposite[axis]+clearance);
        return q;
    };
    auto separate=[&](const json &c,const judgment::Object &own,const judgment::Object &rival,double direction){
      return stage2_util::overlay_fn(c,begin,end,[&](double clock){return outside(own,rival,direction,clock);},(borrow_idle?4:5)*phase);
    };
    auto candidate=plan;
    if(borrow_idle){
      const std::string finger=required_arc_hand(int(branch.arc.color))+".index";
      double down=t+down_shift,up=end;
      const double transfer=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
      for(const auto &c:contacts)if(c.at("finger")==finger){
        double a=c.at("startMs"),b=c.at("endMs");
        if(b<=t+phase)down=std::max(down,b+transfer);
        else if(a>t)up=std::min(up,a-transfer);
        else return {};
      }
      if(up<=down)return {};
      std::string id=consumer.at("id").get<std::string>()+"-fork-"+branch.id;
      if(std::any_of(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==id;}))return {};
      json path=json::array();
      const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
      for(double clock=down;clock<up;clock+=step)
        stage2_util::push_knot(path,clock,outside(branch,*peer,sign,clock));
      stage2_util::push_knot(path,up,outside(branch,*peer,sign,up));
      candidate["contacts"].push_back({{"id",id},{"finger",finger},{"sources",json::array({branch.id})},
        {"startMs",down},{"endMs",up},{"path",std::move(path)},{"pressSource",nullptr}});
    }else candidate["contacts"][owner-contacts.begin()]=separate(*owner,branch,*peer,sign);
    auto incumbent=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==consumer.at("id");});
    candidate["contacts"][incumbent-contacts.begin()]=separate(consumer,*peer,branch,-sign);
    return candidate;
  }
  return {};
}
}
