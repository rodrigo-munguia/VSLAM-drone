#ifndef NAM_TEST_SYNTHETIC_RNG_HPP
#define NAM_TEST_SYNTHETIC_RNG_HPP

#include <cstdint>

namespace nam
{
namespace synthetic
{

class SplitMix64
{
public:
  explicit SplitMix64(uint64_t seed);

  uint64_t next_u64();
  double uniform01();
  double normal01();

private:
  uint64_t state_;
};

uint64_t derive_stream_seed(uint64_t master, const char * label);

}  // namespace synthetic
}  // namespace nam

#endif