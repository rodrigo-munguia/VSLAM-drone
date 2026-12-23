#ifndef VMT_MARKER_IDENTITY_HPP
#define VMT_MARKER_IDENTITY_HPP

// Marker identity for independent track indexing (VMT-IMPL-A6a).
// Operational assumption: unique physical identity within the environment.
// No multi-hypothesis association for shared decoded IDs.

#include <cstdint>
#include <functional>

namespace vmt
{

struct MarkerIdentity
{
  // OpenCV predefined dictionary id (e.g. cv::aruco::DICT_4X4_50), or a
  // family tag for non-ArUco future technologies. Initial tech: ArUco only.
  int dictionary_id = 0;
  int marker_id = -1;

  bool valid() const { return marker_id >= 0; }
};

inline bool operator==(const MarkerIdentity & a, const MarkerIdentity & b)
{
  return a.dictionary_id == b.dictionary_id && a.marker_id == b.marker_id;
}

inline bool operator!=(const MarkerIdentity & a, const MarkerIdentity & b)
{
  return !(a == b);
}

inline bool operator<(const MarkerIdentity & a, const MarkerIdentity & b)
{
  if (a.dictionary_id != b.dictionary_id) {
    return a.dictionary_id < b.dictionary_id;
  }
  return a.marker_id < b.marker_id;
}

}  // namespace vmt

namespace std
{

template<>
struct hash<vmt::MarkerIdentity>
{
  std::size_t operator()(const vmt::MarkerIdentity & id) const noexcept
  {
    // Simple mix of dictionary + marker id.
    const auto h1 = std::hash<int>{}(id.dictionary_id);
    const auto h2 = std::hash<int>{}(id.marker_id);
    return h1 ^ (h2 + 0x9e3779b9 + (h1 << 6) + (h1 >> 2));
  }
};

}  // namespace std

#endif  // VMT_MARKER_IDENTITY_HPP
