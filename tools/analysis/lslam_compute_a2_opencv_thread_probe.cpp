// Minimal probe: which env vars affect cv::getNumThreads() with the same OpenCV as LocalSLAM.
#include <opencv2/core.hpp>
#include <opencv2/core/utility.hpp>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>

static double bench_ms()
{
  cv::setUseOptimized(true);
  cv::Mat a(2048, 2048, CV_32F);
  cv::Mat b(2048, 2048, CV_32F);
  cv::Mat c;
  cv::randu(a, 0, 1);
  cv::randu(b, 0, 1);
  const auto t0 = std::chrono::steady_clock::now();
  cv::gemm(a, b, 1.0, cv::noArray(), 0.0, c);
  const auto t1 = std::chrono::steady_clock::now();
  return std::chrono::duration<double, std::milli>(t1 - t0).count();
}

int main()
{
  const char *tbb = std::getenv("TBB_NUM_THREADS");
  const char *ocv = std::getenv("OPENCV_NUM_THREADS");
  std::cout << "env TBB_NUM_THREADS="
            << (tbb ? tbb : "(unset)")
            << " OPENCV_NUM_THREADS="
            << (ocv ? ocv : "(unset)") << "\n";
  std::cout << "cv::getNumThreads()=" << cv::getNumThreads() << "\n";
  std::cout << "cv::getNumberOfCPUs()=" << cv::getNumberOfCPUs() << "\n";
  const double ms = bench_ms();
  std::cout << "gemm_2048x2048_ms=" << ms << "\n";
  return 0;
}