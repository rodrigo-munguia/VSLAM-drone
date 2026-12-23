#include "synthetic_rng.hpp"

#include <cmath>

namespace nam
{
namespace synthetic
{

SplitMix64::SplitMix64(uint64_t seed)
: state_(seed)
{
}

uint64_t SplitMix64::next_u64()
{
  uint64_t z = (state_ += 0x9e3779b97f4a7c15ULL);
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
  return z ^ (z >> 31);
}

double SplitMix64::uniform01()
{
  return (next_u64() >> 11) * (1.0 / 9007199254740992.0);
}

double SplitMix64::normal01()
{
  double u1 = uniform01();
  double u2 = uniform01();
  if (u1 < 1e-15) {
    u1 = 1e-15;
  }
  return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
}

uint64_t derive_stream_seed(uint64_t master, const char * label)
{
  uint64_t h = master;
  for (const char * p = label; *p; ++p) {
    h = h * 1315423911ULL + static_cast<uint64_t>(*p);
  }
  return h ^ master;
}

}  // namespace synthetic
}  // namespace nam