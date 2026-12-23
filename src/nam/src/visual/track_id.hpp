#ifndef NAM_VISUAL_TRACK_ID_HPP
#define NAM_VISUAL_TRACK_ID_HPP

// Visual track identity, free of OpenCV so nam_core may refer to it.

#include <cstdint>

namespace nam
{
namespace visual
{

// Caller-stable feature identity. Not an EKF LandmarkId.
using FeatureTrackId = std::uint64_t;

// Stable candidate identity (distinct from LandmarkId).
using TrackId = FeatureTrackId;

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_TRACK_ID_HPP
