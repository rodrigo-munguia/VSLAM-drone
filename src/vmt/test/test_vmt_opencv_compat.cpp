// Compile-time / link-time OpenCV capability checks for VMT scaffolding.
// Does not implement marker detection or PnP localization algorithms.

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <vector>

TEST(VmtOpenCvCompat, VersionAndArucoDictionary)
{
  EXPECT_GE(CV_VERSION_MAJOR, 4);
  cv::Ptr<cv::aruco::Dictionary> dict =
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  ASSERT_FALSE(dict.empty());
}

TEST(VmtOpenCvCompat, SolvePnPGenericIppeSquare)
{
  // Marker-local IPPE Square object points (side L = 1), centre-frame order.
  const float half = 0.5f;
  std::vector<cv::Point3f> object_points{
    {-half, half, 0.f},
    {half, half, 0.f},
    {half, -half, 0.f},
    {-half, -half, 0.f}};

  // Synthetic image corners for a fronto-parallel marker (API exercise only).
  std::vector<cv::Point2f> image_points{
    {220.f, 140.f},
    {420.f, 140.f},
    {420.f, 340.f},
    {220.f, 340.f}};

  cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) << 500, 0, 320, 0, 500, 240, 0, 0, 1);
  cv::Mat dist_coeffs = cv::Mat::zeros(5, 1, CV_64F);

  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;
  const int n = cv::solvePnPGeneric(
    object_points, image_points, camera_matrix, dist_coeffs, rvecs, tvecs,
    false, cv::SOLVEPNP_IPPE_SQUARE);

  EXPECT_GE(n, 1);
  EXPECT_EQ(static_cast<int>(rvecs.size()), n);
  EXPECT_EQ(static_cast<int>(tvecs.size()), n);
  ASSERT_FALSE(rvecs.empty());
  EXPECT_EQ(rvecs.front().total(), 3u);
  EXPECT_EQ(tvecs.front().total(), 3u);
}

TEST(VmtOpenCvCompat, ProjectPointsJacobian)
{
  std::vector<cv::Point3f> object_points{
    {-0.5f, 0.5f, 0.f},
    {0.5f, 0.5f, 0.f},
    {0.5f, -0.5f, 0.f},
    {-0.5f, -0.5f, 0.f}};

  cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F);
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) << 500, 0, 320, 0, 500, 240, 0, 0, 1);
  cv::Mat dist_coeffs = cv::Mat::zeros(5, 1, CV_64F);

  std::vector<cv::Point2f> image_points;
  cv::Mat jacobian;
  cv::projectPoints(
    object_points, rvec, tvec, camera_matrix, dist_coeffs, image_points,
    jacobian);

  EXPECT_EQ(image_points.size(), object_points.size());
  // OpenCV returns an 8 x 15 Jacobian for 4 points (2 rows per point; rvec,
  // tvec, focal, principal point, distortion parameters).
  EXPECT_EQ(jacobian.rows, 8);
  EXPECT_GE(jacobian.cols, 6);
}
