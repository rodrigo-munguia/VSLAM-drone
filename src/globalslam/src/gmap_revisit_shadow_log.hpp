#ifndef GMAP_REVISIT_SHADOW_LOG_HPP
#define GMAP_REVISIT_SHADOW_LOG_HPP

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "gmap_loop_proposal.hpp"

namespace gmap_revisit_shadow
{

inline const char * directory() noexcept
{
  const char * dir = std::getenv("GSLAM_REVISIT_SHADOW_DIR");
  return dir && *dir ? dir : nullptr;
}

inline bool calibration_enabled() noexcept
{
  const char * value = std::getenv("GSLAM_CALIBRATION_TRACE");
  return value && value[0] == '1' && value[1] == '\0';
}

inline void json(std::ostream & out, const std::string & value)
{
  out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') {
      out << '\\' << c;
    } else if (c < 32) {
      constexpr char hex[] = "0123456789abcdef";
      out << "\\u00" << hex[c >> 4] << hex[c & 15];
    } else {
      out << c;
    }
  }
  out << '"';
}

inline void json(std::ostream & out, const char * value) { json(out, std::string(value)); }
inline void json(std::ostream & out, bool value) { out << (value ? "true" : "false"); }

template<typename T, std::enable_if_t<std::is_arithmetic_v<T>, int> = 0>
void json(std::ostream & out, T value)
{
  if constexpr (std::is_floating_point_v<T>) {
    if (!std::isfinite(value)) {
      out << "null";
      return;
    }
  }
  out << value;
}

template<typename T>
void json(std::ostream & out, const std::vector<T> & values)
{
  out << '[';
  const char * separator = "";
  for (const auto & value : values) {
    out << separator;
    json(out, value);
    separator = ",";
  }
  out << ']';
}

template<typename T>
void json(std::ostream & out, const std::optional<T> & value)
{
  if (value) { json(out, *value); } else { out << "null"; }
}

struct Object
{
  explicit Object(std::ostream & stream) : out(stream) { out << '{'; }
  ~Object() { out << '}'; }
  Object(const Object &) = delete;
  Object & operator=(const Object &) = delete;
  std::ostream & field(const char * key)
  {
    out << separator << '"' << key << "\":";
    separator = ",";
    return out;
  }
  template<typename T>
  void put(const char * key, const T & value) { json(field(key), value); }
  std::ostream & out;
  const char * separator{""};
};

inline std::atomic<uint64_t> dropped_records{0};

inline void append_record(const char * dir, const std::string & bytes)
{
  static std::mutex mutex;
  std::lock_guard<std::mutex> lock(mutex);
  std::ofstream out(std::string(dir) + "/revisit_shadow.jsonl", std::ios::app);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out << bytes << '\n';
  out.flush();
}

template<typename Render>
double log(const char * stage, Render render, bool fallback_stderr = false, double * output_us = nullptr) noexcept
{
  const char * dir = directory();
  if (!dir && !fallback_stderr) { return 0; }
  const auto start = std::chrono::steady_clock::now();
  try {
    std::ostringstream line;
    line.imbue(std::locale::classic());
    line << std::setprecision(17);
    {
      Object record(line);
      record.put("schema", 1);
      record.put("stage", stage);
      record.put("steady_ns", std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
      record.put("dropped_records", dropped_records.load());
      render(record);
    }
    // Serialize each record outside the writer mutex. No map lock is acquired here.
    const auto bytes = line.str();
    const auto output_start = std::chrono::steady_clock::now();
    if (dir) { append_record(dir, bytes); }
    else { std::fprintf(stderr, "%s\n", bytes.c_str()); }
    if (output_us) {
      *output_us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - output_start).count();
    }
  } catch (...) {
    ++dropped_records;
    std::fputs("GSLAM revisit shadow: dropped diagnostic record\n", stderr);
  }
  return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
}

inline void provenance(Object & record, const gmap_loop::LoopProposal & prop)
{
  record.put("proposal", prop.proposal_id);
  record.put("closing", prop.closing_keyframe_id);
  record.put("historical", prop.matched_historical_keyframe_id);
  record.put("reference", prop.pose_graph_ref_keyframe_id);
  record.put("map_lifetime", prop.map_lifetime);
  record.put("correction_epoch", prop.correction_epoch);
  record.put("query_generation", prop.closing_query_generation);
}

}  // namespace gmap_revisit_shadow

#endif
