#pragma once
// One-shot LocalSLAM numerical backend startup diagnostics (PERF-I2-CLOSE).

#include <rclcpp/rclcpp.hpp>
#include <string>

namespace localslam {

struct BlasRuntimeInfo {
  std::string requested;   // auto|openblas|system|(unset)
  std::string effective;   // openblas|netlib|unknown
  std::string openblas_config;  // empty if not OpenBLAS
  int openblas_threads{-1};     // -1 if N/A
  int openblas_parallel{-1};    // -1 if N/A; 0=seq 1=pthread 2=openmp
  bool fallback{false};
  std::string maps_hint;  // short path snippet from /proc/self/maps
};

/** Inspect process maps / OpenBLAS symbols. Safe before or after Armadillo use. */
BlasRuntimeInfo inspect_blas_runtime();

/** Log once at LocalSLAM init; does not change backend. */
void report_blas_runtime(const rclcpp::Logger & logger);

}  // namespace localslam
