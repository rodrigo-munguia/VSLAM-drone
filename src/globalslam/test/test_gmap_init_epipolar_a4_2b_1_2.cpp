#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <iomanip>

#include "gmap.hpp"
#include "gmap_init_epipolar.hpp"
#include "gmap_landmark_identity.hpp"

struct GmapConsolidationTestAccess
{
  static auto init(GMAP & map) { return map.Init_new_map_points(); }
};

namespace
{

constexpr double focal = 200;
constexpr double center_x = 200;
constexpr double center_y = 120;
constexpr double baseline = 0.6;
constexpr int seed = 219;

parameters test_parameters()
{
  parameters par{};
  par.Init_number_candidate_points_per_kf = 120;
  par.Mono_cam_img_cols = 400;
  par.Mono_cam_img_rows = 240;
  par.Mono_cam_distortions = {0, 0, 0, 0, 0};
  par.Mono_cam_cc_u = center_x;
  par.Mono_cam_cc_v = center_y;
  par.Mono_cam_fc_u = par.Mono_cam_fc_v = focal;
  par.Init_min_depth_to_consider = 0.2;
  par.Init_birth_reproj_gate_enable = true;
  par.Init_birth_reproj_max_rms_px = 1;
  par.Delete_min_kf_matched_for_keep_anchor = 2;
  par.BA_max_n_previous_kf_for_search_matches = 1;
  return par;
}

KEYFRAME keyframe(uint64_t id, double x)
{
  KEYFRAME frame{};
  frame.keyframe_id = id;
  frame.session_id[0] = 1;
  frame.epoch_id = 1;
  frame.Rn2c.eye();
  frame.Rn2r.eye();
  frame.Rr2c.eye();
  frame.t_c2r.zeros();
  frame.r_N = frame.t_c2n = {x, 0, 0};
  return frame;
}

cv::Point2f projection(const cv::Point3f & point, double camera_x)
{
  return {static_cast<float>(focal * (point.x - camera_x) / point.z + center_x),
    static_cast<float>(focal * point.y / point.z + center_y)};
}

std::vector<cv::Point3f> scene_points(std::size_t count)
{
  std::vector<cv::Point3f> points{
    {-1, -.8f, 4}, {.5f, -.6f, 5}, {1.2f, .5f, 6}, {-.7f, .3f, 7},
    {.4f, .8f, 8}, {-.4f, .15f, 5}, {.2f, -.3f, 4.5f}};
  cv::RNG rng(127);
  for (std::size_t i = points.size(); i < count; ++i) {
    const auto x = rng.uniform(-1.8f, 1.8f);
    const auto y = rng.uniform(-1.2f, 1.2f);
    const auto z = rng.uniform(4.f, 8.f);
    points.emplace_back(x, y, z);
  }
  points.resize(count);
  return points;
}

struct Pairs
{
  std::vector<cv::Point2f> previous;
  std::vector<cv::Point2f> current;
};

Pairs paired_pixels(const std::vector<cv::Point3f> & points)
{
  Pairs pairs;
  for (const auto & point : points) {
    pairs.previous.push_back(projection(point, 0));
    pairs.current.push_back(projection(point, baseline));
  }
  return pairs;
}

GLOBAL_MAP matched_keyframes(const Pairs & pairs)
{
  GLOBAL_MAP map{};
  map.KeyFDATA = {keyframe(10, 0), keyframe(20, baseline)};
  map.Vgraph.zeros(2, 2);
  auto & previous = map.KeyFDATA[0];
  auto & current = map.KeyFDATA[1];
  cv::RNG rng(702);
  for (std::size_t i = 0; i < pairs.previous.size(); ++i) {
    cv::Mat descriptor(1, 32, CV_8UC1);
    rng.fill(descriptor, cv::RNG::UNIFORM, 0, 256);
    previous.Descriptors_all.push_back(descriptor);
    previous.keyPoints_all.emplace_back(pairs.previous[i], 31);
    // Supply a distinct runner-up so each true correspondence passes the ratio.
    current.Descriptors_all.push_back(descriptor);
    descriptor.at<unsigned char>(0, 0) ^= 1;
    current.Descriptors_all.push_back(descriptor);
    current.keyPoints_all.emplace_back(pairs.current[i], 31);
    current.keyPoints_all.emplace_back(pairs.current[i] + cv::Point2f(1, 1), 31);
  }
  return map;
}

TEST(GmapInitEpipolar, EmptyAndInsufficientPairsProduceNoInliers)
{
  for (std::size_t count : {0u, 1u, 4u, 6u}) {
    const auto pairs = paired_pixels(scene_points(count));
    EXPECT_TRUE(gmap_init_epipolar::inlier_mask(pairs.previous, pairs.current).empty())
      << count;
  }
  const auto pairs = paired_pixels(scene_points(8));
  auto shorter = pairs.current;
  shorter.pop_back();
  EXPECT_TRUE(gmap_init_epipolar::inlier_mask(pairs.previous, shorter).empty());
}

TEST(GmapInitEpipolar, SevenPairsRemainEligible)
{
  const auto pairs = paired_pixels(scene_points(7));
  const auto mask = gmap_init_epipolar::inlier_mask(pairs.previous, pairs.current);
  ASSERT_EQ(mask.total(), 7u);
  EXPECT_EQ(cv::countNonZero(mask), 7);
}

TEST(GmapInitEpipolar, EmptyEstimateWithPopulatedMaskProducesNoBirths)
{
  Pairs line;
  for (int i = 0; i < 15; ++i) {
    line.previous.emplace_back(20 + i, 40);
    line.current.emplace_back(17 + i, 40);
  }
  cv::Mat status;
  EXPECT_TRUE(cv::findFundamentalMat(
    line.previous, line.current, cv::FM_RANSAC, 3, 0.99, status).empty());
  ASSERT_EQ(status.total(), 15u);
  EXPECT_TRUE(gmap_init_epipolar::inlier_mask(line.previous, line.current).empty());

  auto par = test_parameters();
  auto seed_map = matched_keyframes(line);
  GMAP map(par);
  map.Set_GlobalMap(seed_map);
  cv::setRNGSeed(seed);
  EXPECT_TRUE(GmapConsolidationTestAccess::init(map).empty());
  EXPECT_TRUE(map.Authoritative_map().AnchorsDATA.empty());
  EXPECT_EQ(map.Authoritative_map().next_landmark_id, 1u);
}

TEST(GmapInitEpipolar, ValidInputPreservesInliersAndLandmarkBirths)
{
  const auto points = scene_points(24);
  auto pairs = paired_pixels(points);
  constexpr std::size_t outlier = 18;
  pairs.current[outlier].y += 45;
  cv::Mat expected;
  cv::setRNGSeed(seed);
  ASSERT_FALSE(cv::findFundamentalMat(
    pairs.previous, pairs.current, cv::FM_RANSAC, 3, 0.99, expected).empty());
  ASSERT_EQ(expected.total(), points.size());
  EXPECT_EQ(cv::countNonZero(expected), 23);
  EXPECT_EQ(expected.at<unsigned char>(outlier), 0);

  auto par = test_parameters();
  auto seed_map = matched_keyframes(pairs);
  GMAP map(par);
  map.Set_GlobalMap(seed_map);
  cv::setRNGSeed(seed);
  const auto births = GmapConsolidationTestAccess::init(map);
  const auto & global = map.Authoritative_map();
  const auto & previous = global.KeyFDATA[0];
  const auto & current = global.KeyFDATA[1];
  ASSERT_EQ(births.size(), 23u);
  ASSERT_EQ(births.size(), global.AnchorsDATA.size());
  ASSERT_EQ(births.size(), previous.Matched_landmark_ids.size());
  ASSERT_EQ(births.size(), current.Matched_landmark_ids.size());
  ASSERT_EQ(births.size(), previous.UV_Matched_points.size());
  ASSERT_EQ(births.size(), current.UV_Matched_points.size());
  EXPECT_EQ(global.next_landmark_id, 24u);

  std::ofstream snapshot;
  if (const char * path = std::getenv("GSLAM_INIT_BIRTH_SNAPSHOT")) {
    snapshot.open(path);
    ASSERT_TRUE(snapshot.is_open());
    snapshot << std::setprecision(17)
             << "order,inlier_row,landmark,storage,x,y,z,previous_u,previous_v,current_u,current_v,observers\n";
  }
  std::size_t birth = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (expected.at<unsigned char>(i) == 0) {
      continue;
    }
    const auto & anchor = global.AnchorsDATA[birth];
    EXPECT_EQ(anchor.id.value, birth + 1);
    EXPECT_EQ(births[birth], static_cast<int64_t>(birth));
    std::size_t storage = 0;
    ASSERT_TRUE(gmap_landmark_id::resolve_landmark_index(global, anchor.id, storage));
    EXPECT_EQ(storage, birth);
    EXPECT_EQ(previous.Matched_landmark_ids[birth], anchor.id);
    EXPECT_EQ(current.Matched_landmark_ids[birth], anchor.id);
    EXPECT_EQ(previous.UV_Matched_points[birth], cv::Point2d(pairs.previous[i]));
    EXPECT_EQ(current.UV_Matched_points[birth], cv::Point2d(pairs.current[i]));
    EXPECT_EQ(anchor.n_kf_matched, 2);
    EXPECT_NEAR(anchor.AnchorState[0], points[i].x, .02);
    EXPECT_NEAR(anchor.AnchorState[1], points[i].y, .02);
    EXPECT_NEAR(anchor.AnchorState[2], points[i].z, .02);
    if (snapshot.is_open()) {
      snapshot << birth << ',' << i << ',' << anchor.id.value << ',' << storage << ','
               << anchor.AnchorState[0] << ',' << anchor.AnchorState[1] << ',' << anchor.AnchorState[2]
               << ',' << previous.UV_Matched_points[birth].x << ',' << previous.UV_Matched_points[birth].y
               << ',' << current.UV_Matched_points[birth].x << ',' << current.UV_Matched_points[birth].y
               << ',' << anchor.n_kf_matched << '\n';
    }
    ++birth;
  }
}

TEST(GmapInitEpipolar, OrdinaryUpdateContinuesFromEmptyAttemptToValidBirths)
{
  auto par = test_parameters();
  GMAP map(par);
  auto blank = keyframe(10, -.36);
  auto reference = keyframe(20, 0);
  auto shifted = keyframe(40, .36);
  blank.frame = cv::Mat::zeros(par.Mono_cam_img_rows, par.Mono_cam_img_cols, CV_8UC1);
  reference.frame = blank.frame.clone();
  shifted.frame = blank.frame.clone();
  cv::RNG rng(1797);
  rng.fill(reference.frame, cv::RNG::UNIFORM, 0, 256);
  reference.frame.colRange(12, reference.frame.cols).copyTo(
    shifted.frame.colRange(0, shifted.frame.cols - 12));

  map.Add_Kf(blank);
  ASSERT_NO_THROW(map.Update());
  EXPECT_EQ(map.Take_newly_admitted_keyframe_ids(), (std::vector<uint64_t>{10}));
  map.Add_Kf(reference);
  cv::setRNGSeed(seed);
  ASSERT_NO_THROW(map.Update());
  EXPECT_EQ(map.Take_newly_admitted_keyframe_ids(), (std::vector<uint64_t>{20}));
  const auto & global = map.Authoritative_map();
  ASSERT_EQ(global.KeyFDATA.size(), 2u);
  EXPECT_EQ(global.Vgraph.n_rows, 2u);
  EXPECT_EQ(arma::accu(global.Vgraph), 0);
  EXPECT_EQ(global.next_landmark_id, 1u);
  EXPECT_TRUE(global.AnchorsDATA.empty());

  map.Add_Kf(shifted);
  cv::setRNGSeed(seed);
  ASSERT_NO_THROW(map.Update());
  EXPECT_EQ(map.Take_newly_admitted_keyframe_ids(), (std::vector<uint64_t>{40}));
  ASSERT_EQ(global.KeyFDATA.size(), 3u);
  ASSERT_GT(global.AnchorsDATA.size(), 7u);
  EXPECT_EQ(global.next_landmark_id, global.AnchorsDATA.size() + 1);
  EXPECT_TRUE(global.KeyFDATA[0].Matched_landmark_ids.empty());
  EXPECT_EQ(global.KeyFDATA[1].Matched_landmark_ids, global.KeyFDATA[2].Matched_landmark_ids);
  EXPECT_EQ(global.Vgraph(1, 2), global.AnchorsDATA.size());
}

}  // namespace
