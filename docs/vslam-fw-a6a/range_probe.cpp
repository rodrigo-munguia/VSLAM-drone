#include <cassert>
#include <limits>
#include "range_frame_association.hpp"

int main()
{
  using namespace localslam;
  for (const double value : {3., 6., 10., 20., 30., 50.}) {
    RangeFrameAssociationState laser{};
    assert(note_downward_range(laser, value, 1000, 0.1, 150.));
    double frame_range = 0.;
    assert(associate_depth_to_frame(laser, frame_range, 1032, false) == "sonar");
    assert(frame_range == value);
    assert(range_permits_undelayed_init(frame_range, 0.5));
    RangeFrameAssociationState sonar{};
    assert(note_downward_range(sonar, value, 1000) == (value < 6.));
  }
  for (const double value : {0.09, 0.1, 150., std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    RangeFrameAssociationState laser{};
    assert(!note_downward_range(laser, value, 1000, 0.1, 150.));
    double frame_range = 0.;
    assert(associate_depth_to_frame(laser, frame_range, 1032, false).empty());
    assert(!range_permits_undelayed_init(frame_range, 0.5));
  }
}
