#include <gtest/gtest.h>

#include "gmap_adaptive_shadow.hpp"

using namespace gmap_adaptive_shadow;

TEST(AdaptiveShadowPolicy, ClassifiesFourOutcomesAndReasons)
{
  const Evidence graph{10, 2, 4, 1, 2, true, true, 0, true, 0, 0};
  const Evidence mapping{.2, -.1, 4, 1, 4.1, true, true, 0, true, 12, 10};
  const Evidence redundant{0, 0, 1, 1, 1, true, true, 2, true, 0, 0, true, true};
  auto unavailable = redundant;
  unavailable.complete_feasibility = false;
  EXPECT_EQ(recommend(graph).category, Category::Graph);
  EXPECT_STREQ(recommend(graph).reason, "directional_support_no_verified_cross_factors");
  EXPECT_EQ(recommend(mapping).category, Category::Consolidation);
  EXPECT_STREQ(recommend(mapping).reason, "conflict_free_novel_mapping");
  EXPECT_EQ(recommend(redundant).category, Category::NoOp);
  EXPECT_STREQ(recommend(redundant).reason, "identical_supported_geometry_no_novel_pairs");
  EXPECT_EQ(recommend(unavailable).category, Category::Undetermined);
  EXPECT_STREQ(recommend(unavailable).reason, "incomplete_feasibility");
}

TEST(AdaptiveShadowPolicy, SignificanceGainAndFullFitAloneDoNotAuthorizeGraph)
{
  const Evidence poor_gain{45, -2, 4, .1, 5, true, true, 0, true, 2, 0};
  const Evidence weak_fit{15, 2, 4, 1, 2, false, true, 0, true, 2, 0};
  const Evidence existing_cross{15, 2, 4, 1, 2, true, true, 3, true, 2, 0};
  EXPECT_EQ(recommend(poor_gain).category, Category::Undetermined);
  EXPECT_EQ(recommend(weak_fit).category, Category::Undetermined);
  EXPECT_EQ(recommend(existing_cross).category, Category::Undetermined);
}
