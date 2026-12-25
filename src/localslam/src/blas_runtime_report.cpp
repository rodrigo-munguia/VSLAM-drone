#include "blas_runtime_report.hpp"

#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <fstream>
#include <string>

namespace localslam {
namespace {

const char * env_or_empty(const char * k)
{
  const char * v = std::getenv(k);
  return (v != nullptr) ? v : "";
}

bool maps_mentions(const std::string & maps, const char * needle)
{
  return maps.find(needle) != std::string::npos;
}

std::string read_maps()
{
  std::ifstream f("/proc/self/maps");
  if (!f.is_open()) {
    return {};
  }
  return std::string(
    (std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

std::string maps_path_hint(const std::string & maps, const char * key)
{
  const auto pos = maps.find(key);
  if (pos == std::string::npos) {
    return {};
  }
  // Walk back to path start (space-separated last field).
  auto line_end = maps.find('\n', pos);
  if (line_end == std::string::npos) {
    line_end = maps.size();
  }
  auto line_start = maps.rfind('\n', pos);
  line_start = (line_start == std::string::npos) ? 0 : line_start + 1;
  const std::string line = maps.substr(line_start, line_end - line_start);
  const auto sp = line.rfind(' ');
  if (sp == std::string::npos) {
    return line;
  }
  return line.substr(sp + 1);
}

}  // namespace

BlasRuntimeInfo inspect_blas_runtime()
{
  BlasRuntimeInfo info;
  info.requested = env_or_empty("LSLAM_BLAS_REQUESTED");
  if (info.requested.empty()) {
    info.requested = env_or_empty("LSLAM_BLAS_BACKEND");
  }
  if (info.requested.empty()) {
    info.requested = "(unset)";
  }
  info.fallback = std::strcmp(env_or_empty("LSLAM_BLAS_FALLBACK"), "1") == 0;

  const std::string maps = read_maps();
  if (maps_mentions(maps, "libopenblas") || maps_mentions(maps, "openblas-pthread") ||
      maps_mentions(maps, "openblas-openmp") || maps_mentions(maps, "openblas-serial")) {
    info.effective = "openblas";
    info.maps_hint = maps_path_hint(maps, "libopenblas");
    if (info.maps_hint.empty()) {
      info.maps_hint = maps_path_hint(maps, "openblas");
    }
  } else if (maps_mentions(maps, "/blas/libblas") || maps_mentions(maps, "/lapack/liblapack")) {
    info.effective = "netlib";
    info.maps_hint = maps_path_hint(maps, "/blas/libblas");
    if (info.maps_hint.empty()) {
      info.maps_hint = maps_path_hint(maps, "libblas");
    }
  } else if (maps_mentions(maps, "libblas")) {
    info.effective = "unknown";
    info.maps_hint = maps_path_hint(maps, "libblas");
  } else {
    info.effective = "unknown";
  }

  // OpenBLAS runtime API (optional).
  void * cfg = dlsym(RTLD_DEFAULT, "openblas_get_config");
  void * gn = dlsym(RTLD_DEFAULT, "openblas_get_num_threads");
  void * gp = dlsym(RTLD_DEFAULT, "openblas_get_parallel");
  if (cfg != nullptr) {
    using cfg_fn = char * (*)();
    char * c = reinterpret_cast<cfg_fn>(cfg)();
    if (c != nullptr) {
      info.openblas_config = c;
    }
    if (info.effective == "unknown") {
      info.effective = "openblas";
    }
  }
  if (gn != nullptr) {
    using gn_fn = int (*)();
    info.openblas_threads = reinterpret_cast<gn_fn>(gn)();
  }
  if (gp != nullptr) {
    using gp_fn = int (*)();
    info.openblas_parallel = reinterpret_cast<gp_fn>(gp)();
  }

  const char * declared = env_or_empty("LSLAM_BLAS_EFFECTIVE");
  if (info.effective == "unknown" && declared[0] != '\0') {
    info.effective = declared;
  }

  return info;
}

void report_blas_runtime(const rclcpp::Logger & logger)
{
  static bool done = false;
  if (done) {
    return;
  }
  done = true;

  const BlasRuntimeInfo info = inspect_blas_runtime();
  RCLCPP_INFO(
    logger,
    "Numerical backend: requested=%s effective=%s fallback=%d "
    "openblas_threads=%d openblas_parallel=%d maps=%s",
    info.requested.c_str(),
    info.effective.c_str(),
    info.fallback ? 1 : 0,
    info.openblas_threads,
    info.openblas_parallel,
    info.maps_hint.empty() ? "(n/a)" : info.maps_hint.c_str());
  if (!info.openblas_config.empty()) {
    RCLCPP_INFO(logger, "OpenBLAS config: %s", info.openblas_config.c_str());
  }
  if (info.fallback) {
    RCLCPP_WARN(
      logger,
      "OpenBLAS was preferred (auto) but unavailable; using system BLAS/LAPACK.");
  }
  if (info.effective == "openblas" && info.openblas_threads > 1) {
    RCLCPP_WARN(
      logger,
      "OpenBLAS reports %d threads; production policy expects 1 "
      "(set OPENBLAS_NUM_THREADS=1 before process start).",
      info.openblas_threads);
  }
}

}  // namespace localslam
