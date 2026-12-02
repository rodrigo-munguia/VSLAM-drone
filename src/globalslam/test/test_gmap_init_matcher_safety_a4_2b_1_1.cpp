#include <gtest/gtest.h>

#include <opencv2/features2d.hpp>

#include <initializer_list>
#include <vector>

void matchFeatures2b(
  const cv::Mat & query, const cv::Mat & target, std::vector<cv::DMatch> & good_matches);

namespace
{

constexpr int matcher_seed = 42;

cv::Mat at_hamming_distance(const cv::Mat & descriptor, int bits)
{
  auto result = descriptor.clone();
  for (int bit = 0; bit < bits; ++bit) {
    result.at<unsigned char>(0, bit / 8) ^= 1U << (bit % 8);
  }
  return result;
}

struct Fixture
{
  cv::Mat query;
  cv::Mat target;
  cv::RNG rng{708};

  void add_query(std::initializer_list<int> target_distances)
  {
    cv::Mat descriptor(1, 32, CV_8UC1);
    rng.fill(descriptor, cv::RNG::UNIFORM, 0, 256);
    query.push_back(descriptor);
    for (int distance : target_distances) {
      target.push_back(at_hamming_distance(descriptor, distance));
    }
  }

  std::vector<std::vector<cv::DMatch>> neighbors() const
  {
    cv::setRNGSeed(matcher_seed);
    cv::FlannBasedMatcher matcher(cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2));
    std::vector<std::vector<cv::DMatch>> matches;
    matcher.knnMatch(query, target, matches, 2);
    return matches;
  }

  void expect_appended_matches(const std::vector<cv::DMatch> & expected) const
  {
    const cv::DMatch existing{99, 42, 7, 2.f};
    std::vector<cv::DMatch> actual{existing};
    cv::setRNGSeed(matcher_seed);
    matchFeatures2b(query, target, actual);
    ASSERT_EQ(actual.size(), expected.size() + 1);
    expect_match(actual.front(), existing);
    for (std::size_t i = 0; i < expected.size(); ++i) {
      expect_match(actual[i + 1], expected[i]);
    }
  }

  static void expect_match(const cv::DMatch & actual, const cv::DMatch & expected)
  {
    EXPECT_EQ(actual.queryIdx, expected.queryIdx);
    EXPECT_EQ(actual.trainIdx, expected.trainIdx);
    EXPECT_EQ(actual.imgIdx, expected.imgIdx);
    EXPECT_EQ(actual.distance, expected.distance);
  }
};

TEST(GmapInitMatcherSafety, CompletePairsPreserveLegacyMatchesAndStrictBoundary)
{
  Fixture fixture;
  fixture.add_query({14, 20});
  fixture.add_query({15, 20});
  fixture.add_query({16, 20});
  fixture.add_query({0, 1});
  const auto neighbors = fixture.neighbors();
  ASSERT_EQ(neighbors.size(), 4u);
  for (const auto & pair : neighbors) {
    ASSERT_EQ(pair.size(), 2u);
  }
  EXPECT_LT(neighbors[0][0].distance, neighbors[0][1].distance * 0.75);
  EXPECT_EQ(neighbors[1][0].distance, neighbors[1][1].distance * 0.75);
  EXPECT_GT(neighbors[2][0].distance, neighbors[2][1].distance * 0.75);
  EXPECT_LT(neighbors[3][0].distance, neighbors[3][1].distance * 0.75);
  fixture.expect_appended_matches({neighbors[0][0], neighbors[3][0]});
}

TEST(GmapInitMatcherSafety, MixedOpenCvRowsSkipZeroAndOneNeighbor)
{
  Fixture fixture;
  fixture.add_query({0, 1});
  fixture.add_query({});
  fixture.add_query({0});
  fixture.add_query({0, 1});
  const auto neighbors = fixture.neighbors();
  ASSERT_EQ(neighbors.size(), 4u);
  ASSERT_EQ(neighbors[0].size(), 2u);
  EXPECT_TRUE(neighbors[1].empty());
  EXPECT_EQ(neighbors[2].size(), 1u);
  ASSERT_EQ(neighbors[3].size(), 2u);
  fixture.expect_appended_matches({neighbors[0][0], neighbors[3][0]});
}

}  // namespace
