#include "ekf_visual_shared_orb.hpp"

#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

namespace localslam {

SharedOrbMode shared_orb_mode_from_env()
{
  const char * v = std::getenv("LSLAM_SHARED_ORB");
  if (v == nullptr || v[0] == '\0' || std::strcmp(v, "orb1000") == 0 ||
      std::strcmp(v, "ORB1000") == 0 || std::strcmp(v, "b3") == 0 ||
      std::strcmp(v, "B3") == 0) {
    return SharedOrbMode::Orb1000;
  }
  if (std::strcmp(v, "0") == 0 || std::strcmp(v, "off") == 0 ||
      std::strcmp(v, "f0") == 0) {
    return SharedOrbMode::Off;
  }
  if (std::strcmp(v, "f1") == 0 || std::strcmp(v, "F1") == 0) {
    throw std::invalid_argument(
      "LSLAM_SHARED_ORB=f1 retired after I4-CLOSE; use unset/orb1000 "
      "(shared ORB1000 default) or f0 (independent ORB fallback)");
  }
  throw std::invalid_argument(
    std::string("LSLAM_SHARED_ORB unsupported value '") + v +
    "' (use unset/orb1000 or f0/off)");
}

const char * shared_orb_mode_label(SharedOrbMode mode)
{
  switch (mode) {
    case SharedOrbMode::Off:
      return "f0";
    case SharedOrbMode::Orb1000:
    default:
      return "orb1000";
  }
}

}  // namespace localslam
