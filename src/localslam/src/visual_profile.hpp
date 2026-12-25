#pragma once
// LSLAM-PERF-W1: disabled-by-default visual-stage profiling.
// Env: LSLAM_VISUAL_PROFILE=1 (also accepts UAV_SLAM_VISUAL_PROFILE=1).
// Rows are buffered under a mutex and flushed periodically — no per-frame
// fstream on the EKF worker. No EKF math changes. Reversible diagnostic.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace localslam {
namespace visual_profile {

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
    cached = (env_truthy(std::getenv("LSLAM_VISUAL_PROFILE")) ||
              env_truthy(std::getenv("UAV_SLAM_VISUAL_PROFILE")))
               ? 1
               : 0;
  }
  return cached == 1;
}

inline const char * path()
{
  static std::string p;
  if (p.empty()) {
    const char * v = std::getenv("LSLAM_VISUAL_PROFILE_PATH");
    if (v == nullptr || v[0] == '\0') {
      v = std::getenv("UAV_SLAM_VISUAL_PROFILE_PATH");
    }
    p = (v != nullptr && v[0] != '\0') ? v : "/tmp/lslam_visual_profile.csv";
  }
  return p.c_str();
}

inline const char * counters_path()
{
  static std::string p;
  if (p.empty()) {
    const char * v = std::getenv("LSLAM_DATABUFFER_PROFILE_PATH");
    if (v == nullptr || v[0] == '\0') {
      v = std::getenv("UAV_SLAM_DATABUFFER_PROFILE_PATH");
    }
    p = (v != nullptr && v[0] != '\0') ? v : "/tmp/lslam_databuffer_profile.csv";
  }
  return p.c_str();
}

inline const char * convert_path()
{
  static std::string p;
  if (p.empty()) {
    const char * v = std::getenv("LSLAM_CONVERT_PROFILE_PATH");
    p = (v != nullptr && v[0] != '\0') ? v : "/tmp/lslam_convert_profile.csv";
  }
  return p.c_str();
}

inline double ms_since(std::chrono::steady_clock::time_point t0)
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double, std::milli>(clock::now() - t0).count();
}

inline double mono_ms_now()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double, std::milli>(clock::now().time_since_epoch())
    .count();
}

struct StageRow {
  double mono_ms{0};
  double delete_ms{0};
  double detect_init_ms{0};
  double init_ms{0};
  double detect_match_ms{0};
  double match_ms{0};
  double correct_ms{0};
  double total_ms{0};
  int n_matches{0};
  int accepted{0};
  int n_feats{0};
  int n_anchors{0};
  int x_len{0};
  int img_w{0};
  int img_h{0};
  // PERF-I1a/I1c optional RANSAC / batch timers (0 when unused / WO path).
  double ransac_hyp_ms{0};
  double ransac_hyp_matrix_ms{0};
  int ransac_hyps{0};
  double li_batch_ms{0};
  double rescue_ms{0};
  double hi_batch_ms{0};
  int n_li{0};
  int n_hi{0};
  // LSLAM-PERF-I4c optional ORB extract accounting (0 when unused).
  int shared_orb_extract{0};   // 1 if this frame ran shared ORB extract
  int match_orb_path{0};       // 0=none, 1=F1-T subset, 2=indep ORB1000, 3=B3 full pool
  int n_match_cands{0};
  int n_orb_extract{0};        // keypoints from shared/independent extract when noted
  int n_init_excl{0};          // init candidates after Remove_close (shared path)
};

struct ConvertRow {
  double mono_ms{0};
  double convert_ms{0};
  int img_w{0};
  int img_h{0};
};

inline std::mutex & buf_mu()
{
  static std::mutex m;
  return m;
}

inline std::vector<StageRow> & stage_buf()
{
  static std::vector<StageRow> v;
  return v;
}

inline std::vector<ConvertRow> & convert_buf()
{
  static std::vector<ConvertRow> v;
  return v;
}

// Nested timings filled by helpers before write_stage_row.
inline thread_local double tls_detect_init_ms = 0.0;
inline thread_local double tls_detect_match_ms = 0.0;
inline thread_local double tls_ransac_hyp_ms = 0.0;
inline thread_local double tls_ransac_hyp_matrix_ms = 0.0;
inline thread_local int tls_ransac_hyps = 0;
inline thread_local double tls_li_batch_ms = 0.0;
inline thread_local double tls_rescue_ms = 0.0;
inline thread_local double tls_hi_batch_ms = 0.0;
inline thread_local int tls_n_li = 0;
inline thread_local int tls_n_hi = 0;
inline thread_local int tls_shared_orb_extract = 0;
inline thread_local int tls_match_orb_path = 0;
inline thread_local int tls_n_match_cands = 0;
inline thread_local int tls_n_orb_extract = 0;
inline thread_local int tls_n_init_excl = 0;

inline void note_detect_init_ms(double ms)
{
  tls_detect_init_ms = ms;
}

inline void note_detect_match_ms(double ms)
{
  tls_detect_match_ms = ms;
}

inline void note_shared_orb_extract(bool ran)
{
  if (ran) {
    tls_shared_orb_extract = 1;
  }
}

inline void note_match_orb_path(int path, int n_cands)
{
  tls_match_orb_path = path;
  tls_n_match_cands = n_cands;
}

inline void note_orb_extract_count(int n)
{
  tls_n_orb_extract = n;
}

inline void note_init_excl_count(int n)
{
  tls_n_init_excl = n;
}

inline void note_ransac_hyp(double hyp_ms, double hyp_matrix_ms, int hyps)
{
  tls_ransac_hyp_ms = hyp_ms;
  tls_ransac_hyp_matrix_ms = hyp_matrix_ms;
  tls_ransac_hyps = hyps;
}

inline void note_li_batch(double ms, int n_obs)
{
  tls_li_batch_ms = ms;
  tls_n_li = n_obs;
}

inline void note_rescue(double ms)
{
  tls_rescue_ms = ms;
}

inline void note_hi_batch(double ms, int n_obs)
{
  tls_hi_batch_ms = ms;
  tls_n_hi = n_obs;
}

inline void write_stage_row(
  double delete_ms, double init_ms, double match_ms, double correct_ms, double total_ms,
  int n_matches, int accepted, int n_feats, int n_anchors, int x_len, int img_w, int img_h)
{
  if (!enabled()) {
    return;
  }
  StageRow r;
  r.mono_ms = mono_ms_now();
  r.delete_ms = delete_ms;
  r.detect_init_ms = tls_detect_init_ms;
  r.init_ms = init_ms;
  r.detect_match_ms = tls_detect_match_ms;
  r.match_ms = match_ms;
  r.correct_ms = correct_ms;
  r.total_ms = total_ms;
  r.n_matches = n_matches;
  r.accepted = accepted;
  r.n_feats = n_feats;
  r.n_anchors = n_anchors;
  r.x_len = x_len;
  r.img_w = img_w;
  r.img_h = img_h;
  r.ransac_hyp_ms = tls_ransac_hyp_ms;
  r.ransac_hyp_matrix_ms = tls_ransac_hyp_matrix_ms;
  r.ransac_hyps = tls_ransac_hyps;
  r.li_batch_ms = tls_li_batch_ms;
  r.rescue_ms = tls_rescue_ms;
  r.hi_batch_ms = tls_hi_batch_ms;
  r.n_li = tls_n_li;
  r.n_hi = tls_n_hi;
  r.shared_orb_extract = tls_shared_orb_extract;
  r.match_orb_path = tls_match_orb_path;
  r.n_match_cands = tls_n_match_cands;
  r.n_orb_extract = tls_n_orb_extract;
  r.n_init_excl = tls_n_init_excl;
  tls_detect_init_ms = 0.0;
  tls_detect_match_ms = 0.0;
  tls_ransac_hyp_ms = 0.0;
  tls_ransac_hyp_matrix_ms = 0.0;
  tls_ransac_hyps = 0;
  tls_li_batch_ms = 0.0;
  tls_rescue_ms = 0.0;
  tls_hi_batch_ms = 0.0;
  tls_n_li = 0;
  tls_n_hi = 0;
  tls_shared_orb_extract = 0;
  tls_match_orb_path = 0;
  tls_n_match_cands = 0;
  tls_n_orb_extract = 0;
  tls_n_init_excl = 0;
  std::lock_guard<std::mutex> lock(buf_mu());
  stage_buf().push_back(r);
}

inline void write_convert_row(double convert_ms, int img_w, int img_h)
{
  if (!enabled()) {
    return;
  }
  ConvertRow r;
  r.mono_ms = mono_ms_now();
  r.convert_ms = convert_ms;
  r.img_w = img_w;
  r.img_h = img_h;
  std::lock_guard<std::mutex> lock(buf_mu());
  convert_buf().push_back(r);
}

inline void write_databuffer_row(
  uint64_t enqueued, uint64_t overwritten, uint64_t consumed, uint64_t callback_rx)
{
  if (!enabled()) {
    return;
  }
  static std::mutex mu;
  static bool header_done = false;
  std::lock_guard<std::mutex> lock(mu);
  std::ofstream f(counters_path(), std::ios::app);
  if (!f.is_open()) {
    return;
  }
  if (!header_done) {
    f.seekp(0, std::ios::end);
    if (f.tellp() == 0) {
      f << "mono_ms,enqueued,overwritten,consumed,callback_rx\n";
    }
    header_done = true;
  }
  f << mono_ms_now() << ',' << enqueued << ',' << overwritten << ',' << consumed << ','
    << callback_rx << '\n';
}

inline void flush_pending()
{
  if (!enabled()) {
    return;
  }
  std::vector<StageRow> stages;
  std::vector<ConvertRow> converts;
  {
    std::lock_guard<std::mutex> lock(buf_mu());
    stages.swap(stage_buf());
    converts.swap(convert_buf());
  }
  if (!stages.empty()) {
    static bool stage_header = false;
    std::ofstream f(path(), std::ios::app);
    if (f.is_open()) {
      if (!stage_header) {
        f.seekp(0, std::ios::end);
        if (f.tellp() == 0) {
          f << "mono_ms,delete_ms,detect_init_ms,init_ms,detect_match_ms,match_ms,"
               "correct_ms,total_ms,n_matches,accepted,n_feats,n_anchors,x_len,img_w,img_h,"
               "ransac_hyp_ms,ransac_hyp_matrix_ms,ransac_hyps,"
               "li_batch_ms,rescue_ms,hi_batch_ms,n_li,n_hi,"
               "shared_orb_extract,match_orb_path,n_match_cands,n_orb_extract,n_init_excl\n";
        }
        stage_header = true;
      }
      for (const auto & r : stages) {
        f << r.mono_ms << ',' << r.delete_ms << ',' << r.detect_init_ms << ',' << r.init_ms
          << ',' << r.detect_match_ms << ',' << r.match_ms << ',' << r.correct_ms << ','
          << r.total_ms << ',' << r.n_matches << ',' << r.accepted << ',' << r.n_feats << ','
          << r.n_anchors << ',' << r.x_len << ',' << r.img_w << ',' << r.img_h << ','
          << r.ransac_hyp_ms << ',' << r.ransac_hyp_matrix_ms << ',' << r.ransac_hyps << ','
          << r.li_batch_ms << ',' << r.rescue_ms << ',' << r.hi_batch_ms << ',' << r.n_li
          << ',' << r.n_hi << ',' << r.shared_orb_extract << ',' << r.match_orb_path << ','
          << r.n_match_cands << ',' << r.n_orb_extract << ',' << r.n_init_excl << '\n';
      }
    }
  }
  if (!converts.empty()) {
    static bool convert_header = false;
    std::ofstream f(convert_path(), std::ios::app);
    if (f.is_open()) {
      if (!convert_header) {
        f.seekp(0, std::ios::end);
        if (f.tellp() == 0) {
          f << "mono_ms,convert_ms,img_w,img_h\n";
        }
        convert_header = true;
      }
      for (const auto & r : converts) {
        f << r.mono_ms << ',' << r.convert_ms << ',' << r.img_w << ',' << r.img_h << '\n';
      }
    }
  }
}

}  // namespace visual_profile
}  // namespace localslam
