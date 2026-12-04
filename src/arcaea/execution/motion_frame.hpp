#pragma once
#include "arcaea/judgment/source.hpp"
#include "arcaea/demands/rates.hpp"

namespace arcaea::schedule {
// Camera state comes exclusively from the normalized AFF Source, never from
// caller-supplied execution metadata. Nested/mirrored replays restore the frame.
class MotionFrame {
  rates::View view_;
  const rates::View *previous_;
  const judgment::Source *previous_source_;
  bool previous_projected_;
public:
  explicit MotionFrame(const judgment::Source &);
  ~MotionFrame();
  MotionFrame(const MotionFrame &)=delete;
  MotionFrame &operator=(const MotionFrame &)=delete;
};
judgment::Point screen_motion_point(judgment::Point,double time);
json screen_motion_path(const json &path);
json motion_projection_description();
// Same physical proposal ruler as the final route meter, including camera
// transitions between the two authored endpoints.
double screen_speed_excess(judgment::Point,double,judgment::Point,double,double trigger,bool free_transfer=false);
}
