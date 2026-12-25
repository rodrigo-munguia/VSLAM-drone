#pragma once
// LSLAM-PERF-I2: optional nonvisual stage timing (disabled by default).
// Env: LSLAM_STAGE_PROFILE=1
// Path: LSLAM_STAGE_PROFILE_PATH (default /tmp/lslam_stage_profile.csv)

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace localslam {
namespace stage_profile {

inline bool env_truthy(const char * v)
{
  return v != nullptr &&
         (std::strcmp(v, "1") == 0 || std::strcmp(v, "true") == 0 ||
          std::strcmp(v, "yes") == 0);
}

inline bool enabled()
{
  static int cached = -1;
  if (cached < 0) {
    cached = env_truthy(std::getenv("LSLAM_STAGE_PROFILE")) ? 1 : 0;
  }
  return cached == 1;
}

inline const char * path()
{
  static std::string p;
  if (p.empty()) {
    const char * v = std::getenv("LSLAM_STAGE_PROFILE_PATH");
    p = (v != nullptr && v[0] != '\0') ? v : "/tmp/lslam_stage_profile.csv";
  }
  return p.c_str();
}

inline double ms_since(std::chrono::steady_clock::time_point t0)
{
  return std::chrono::duration<double, std::milli>(
           std::chrono::steady_clock::now() - t0)
    .count();
}

inline double mono_ms_now()
{
  return std::chrono::duration<double, std::milli>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

struct Row {
  double mono_ms{0};
  const char * stage{""};
  double ms{0};
  int x_len{0};
  int substeps{0};
};

inline std::mutex & mu()
{
  static std::mutex m;
  return m;
}

inline std::vector<Row> & buf()
{
  static std::vector<Row> v;
  return v;
}

inline void note(const char * stage, double ms, int x_len = 0, int substeps = 0)
{
  if (!enabled()) {
    return;
  }
  Row r;
  r.mono_ms = mono_ms_now();
  r.stage = stage;
  r.ms = ms;
  r.x_len = x_len;
  r.substeps = substeps;
  std::lock_guard<std::mutex> lock(mu());
  buf().push_back(r);
}

inline void flush()
{
  if (!enabled()) {
    return;
  }
  std::vector<Row> rows;
  {
    std::lock_guard<std::mutex> lock(mu());
    rows.swap(buf());
  }
  if (rows.empty()) {
    return;
  }
  static bool header = false;
  std::ofstream f(path(), std::ios::app);
  if (!f.is_open()) {
    return;
  }
  if (!header) {
    f.seekp(0, std::ios::end);
    if (f.tellp() == 0) {
      f << "mono_ms,stage,ms,x_len,substeps\n";
    }
    header = true;
  }
  for (const auto & r : rows) {
    f << r.mono_ms << ',' << r.stage << ',' << r.ms << ',' << r.x_len << ','
      << r.substeps << '\n';
  }
}

struct Scoped {
  const char * stage;
  int x_len;
  int substeps;
  std::chrono::steady_clock::time_point t0;
  explicit Scoped(const char * s, int xl = 0, int ss = 0)
  : stage(s), x_len(xl), substeps(ss), t0(std::chrono::steady_clock::now())
  {
  }
  ~Scoped()
  {
    if (enabled()) {
      note(stage, ms_since(t0), x_len, substeps);
    }
  }
};

}  // namespace stage_profile
}  // namespace localslam
