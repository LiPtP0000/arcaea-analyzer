#include "arcaea/execution/eda/drc_oracle.hpp"
#include <stdexcept>

namespace arcaea::schedule::eda {
bool DrcOracle::passage(std::size_t object,judgment::Point point,double time) const {
  return design_.source().accepts(design_.objects().at(object),point,time);
}
bool DrcOracle::native_eligibility(std::size_t tick,const TimelineContactView &contact,
                                  const TimelineFrameView &frame) const {
  if(&frame.source!=&design_.source())throw std::invalid_argument("Observer Source mismatch");
  const auto &t=design_.ticks().at(tick);
  const auto &o=design_.objects().at(t.object);
  // Discrete consumption is assigned by the timeline packet matcher; a box
  // intersection alone cannot predict which actual down consumes the object.
  if(o.kind=="tap"||o.kind=="sky")return false;
  bool window=false;
  for(auto w:design_.source().windows(t))
    if(frame.time>=w[0]-1e-7&&frame.time<=w[1]+1e-7)window=true;
  if(!window||!passage(t.object,contact.position,frame.time))return false;
  if(o.kind=="hold"&&!frame.hold_started.at(t.object))return false;
  return o.kind!="arc"||frame.released_colors.count(int(o.arc.color))||contact.color==int(o.arc.color);
}
NativeObservation DrcOracle::observe(const std::vector<const json*> &contacts) const {
  NativeObservation result;
  class Observer final: public TimelineObserver {
    const DrcOracle &oracle;
    NativeObservation &output;
  public:
    Observer(const DrcOracle &o,NativeObservation &r):oracle(o),output(r) {}
    void on_frame(const TimelineFrameView &frame) override {
      ++output.frames;
      for(std::size_t i=0;i<frame.source.ticks.size();++i)
        for(const auto &c:frame.contacts)if(oracle.native_eligibility(i,c,frame)){
          const auto &o=frame.source.objects[frame.source.ticks[i].object];
          output.support.push_back({i,frame.time,c.record.at("id"),c.record.at("finger"),
            o.kind=="arc"&&frame.released_colors.count(int(o.arc.color))!=0});
        }
    }
  } observer(*this,result);
  result.report=replay_timeline_observed(design_.source(),contacts,observer);
  return result;
}
}
