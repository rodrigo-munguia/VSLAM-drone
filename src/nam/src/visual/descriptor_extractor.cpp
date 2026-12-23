#include "visual/descriptor_extractor.hpp"

#include <cmath>
#include <limits>

namespace nam
{
namespace visual
{

bool DescriptorExtractorConfig::is_valid() const
{
  return std::isfinite(patch_size_px) && patch_size_px > 0.0f &&
         border_margin_px >= 0 && nfeatures > 0 &&
         std::isfinite(scale_factor) && scale_factor > 1.0f &&
         nlevels >= 1 && edge_threshold > 0 && first_level >= 0 &&
         (wta_k == 2 || wta_k == 3 || wta_k == 4) &&
         patch_size > 0 && fast_threshold > 0;
}

const char * to_string(DescriptorExtractStatus s)
{
  switch (s) {
    case DescriptorExtractStatus::Ok: return "Ok";
    case DescriptorExtractStatus::InvalidImage: return "InvalidImage";
    case DescriptorExtractStatus::InvalidConfig: return "InvalidConfig";
    case DescriptorExtractStatus::EmptyRequest: return "EmptyRequest";
    case DescriptorExtractStatus::AllRejected: return "AllRejected";
  }
  return "Unknown";
}

const char * to_string(DescriptorType t)
{
  switch (t) {
    case DescriptorType::Orb256: return "Orb256";
  }
  return "Unknown";
}

int hamming_distance(
  const std::vector<std::uint8_t> & a,
  const std::vector<std::uint8_t> & b)
{
  if (a.size() != b.size() || a.empty()) {
    return std::numeric_limits<int>::max();
  }
  int d = 0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    std::uint8_t x = static_cast<std::uint8_t>(a[i] ^ b[i]);
    while (x) {
      ++d;
      x = static_cast<std::uint8_t>(x & (x - 1));
    }
  }
  return d;
}

DescriptorExtractResult extract_orb_at_locations(
  const cv::Mat & image_gray,
  const std::vector<SuppliedKeypoint> & request,
  const DescriptorExtractorConfig & config)
{
  DescriptorExtractResult out;
  out.descriptors.resize(request.size());
  for (std::size_t i = 0; i < request.size(); ++i) {
    out.descriptors[i].tag = request[i].tag;
    out.descriptors[i].u = request[i].u;
    out.descriptors[i].v = request[i].v;
    out.descriptors[i].valid = false;
  }

  if (!config.is_valid()) {
    out.status = DescriptorExtractStatus::InvalidConfig;
    return out;
  }
  if (request.empty()) {
    out.status = DescriptorExtractStatus::EmptyRequest;
    return out;
  }
  if (image_gray.empty() || image_gray.type() != CV_8UC1 ||
      image_gray.cols < 1 || image_gray.rows < 1)
  {
    out.status = DescriptorExtractStatus::InvalidImage;
    return out;
  }

  const int margin = std::max(config.border_margin_px, config.patch_size / 2);
  std::vector<cv::KeyPoint> kps;
  kps.reserve(request.size());
  std::vector<std::size_t> map_idx;
  map_idx.reserve(request.size());

  for (std::size_t i = 0; i < request.size(); ++i) {
    const auto & r = request[i];
    if (!std::isfinite(r.u) || !std::isfinite(r.v)) {
      ++out.rejected_border;
      continue;
    }
    if (r.u < margin || r.v < margin ||
        r.u >= static_cast<double>(image_gray.cols - margin) ||
        r.v >= static_cast<double>(image_gray.rows - margin))
    {
      ++out.rejected_border;
      continue;
    }
    cv::KeyPoint kp;
    kp.pt = cv::Point2f(static_cast<float>(r.u), static_cast<float>(r.v));
    kp.size = config.patch_size_px;
    kp.octave = 0;
    kp.response = 0.0f;
    kp.class_id = static_cast<int>(i);
    if (config.orientation == DescriptorOrientPolicy::Upright) {
      kp.angle = 0.0f;
    } else {
      kp.angle = -1.0f;  // ORB::compute estimates orientation
    }
    kps.push_back(kp);
    map_idx.push_back(i);
  }

  if (kps.empty()) {
    out.status = DescriptorExtractStatus::AllRejected;
    return out;
  }

  cv::Ptr<cv::ORB> orb = cv::ORB::create(
    config.nfeatures,
    config.scale_factor,
    config.nlevels,
    config.edge_threshold,
    config.first_level,
    config.wta_k,
    cv::ORB::HARRIS_SCORE,
    config.patch_size,
    config.fast_threshold);

  cv::Mat desc;
  // compute may remove keypoints that fail internal checks; class_id preserves
  // association back to the original request index.
  orb->compute(image_gray, kps, desc);

  if (desc.empty() || kps.empty()) {
    out.rejected_by_opencv = map_idx.size();
    out.status = DescriptorExtractStatus::AllRejected;
    return out;
  }

  const int desc_cols = desc.cols;
  const int expected = (config.wta_k == 2) ? 32 : desc_cols;
  (void)expected;

  for (std::size_t k = 0; k < kps.size(); ++k) {
    const int req_i = kps[k].class_id;
    if (req_i < 0 || static_cast<std::size_t>(req_i) >= request.size()) {
      ++out.rejected_by_opencv;
      continue;
    }
    if (k >= static_cast<std::size_t>(desc.rows)) {
      ++out.rejected_by_opencv;
      continue;
    }
    ExtractedDescriptor & ed = out.descriptors[static_cast<std::size_t>(req_i)];
    ed.tag = request[static_cast<std::size_t>(req_i)].tag;
    ed.u = kps[k].pt.x;
    ed.v = kps[k].pt.y;
    ed.angle_deg = kps[k].angle;
    ed.size_px = kps[k].size;
    ed.octave = kps[k].octave;
    ed.bytes.resize(static_cast<std::size_t>(desc_cols));
    const uchar * row = desc.ptr<uchar>(static_cast<int>(k));
    std::copy(row, row + desc_cols, ed.bytes.begin());
    ed.valid = true;
    ++out.valid_count;
  }

  const std::size_t attempted = map_idx.size();
  out.rejected_by_opencv =
    (attempted > out.valid_count) ? (attempted - out.valid_count) : 0;

  out.status = (out.valid_count > 0)
    ? DescriptorExtractStatus::Ok
    : DescriptorExtractStatus::AllRejected;
  return out;
}

}  // namespace visual
}  // namespace nam
