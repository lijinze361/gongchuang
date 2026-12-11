#include "vision_pkg/safety_detector.hpp"

#include <algorithm>
#include <cstdint>
#include <opencv2/imgproc.hpp>

namespace vision_pkg {
namespace {

constexpr int frame_edge_margin = 3;
constexpr int bridge_kernel_size = 35;
constexpr double strong_area_ratio = 0.20;
constexpr double strong_min_area = 80.0;
constexpr int weak_min_area = 30;

cv::Mat hsv_mask(const cv::Mat &hsv, const HsvRange &range) {
  const auto [h_min, s_min, v_min, h_max, s_max, v_max] = range;
  cv::Mat mask;
  if (h_min <= h_max) {
    cv::inRange(hsv, cv::Scalar(h_min, s_min, v_min), cv::Scalar(h_max, s_max, v_max), mask);
    return mask;
  }
  // 色相跨过 H=0 时，先筛 S/V，再扣掉两段之间的色相。
  cv::Mat hue, middle;
  cv::inRange(hsv, cv::Scalar(0, s_min, v_min), cv::Scalar(179, s_max, v_max), mask);
  cv::extractChannel(hsv, hue, 0);
  cv::inRange(hue, cv::Scalar(h_max + 1), cv::Scalar(h_min - 1), middle);
  cv::subtract(mask, middle, mask);
  return mask;
}

// 按紫色总面积划分强/弱色块，用大核膨胀连通保留与强色块相连的区域。
cv::Mat filter_strong_weak(const cv::Mat &purple) {
  cv::Mat labels, stats, centroids;
  const int num_labels = cv::connectedComponentsWithStats(purple, labels, stats, centroids, 8, CV_32S);
  if (num_labels <= 1) return {};

  int total_purple = 0;
  for (int i = 1; i < num_labels; ++i) total_purple += stats.at<int>(i, cv::CC_STAT_AREA);
  const double strong_thresh = std::max(strong_min_area, strong_area_ratio * total_purple);

  std::vector<uint8_t> is_strong(num_labels, 0);
  std::vector<uint8_t> is_cand(num_labels, 0);
  bool has_strong = false;
  for (int i = 1; i < num_labels; ++i) {
    const int area = stats.at<int>(i, cv::CC_STAT_AREA);
    if (area >= strong_thresh) {
      is_strong[i] = 1;
      is_cand[i] = 1;
      has_strong = true;
    } else if (area >= weak_min_area) {
      is_cand[i] = 1;
    }
  }
  if (!has_strong) return {};

  cv::Mat strong_mask = cv::Mat::zeros(purple.size(), CV_8UC1);
  cv::Mat candidate_mask = cv::Mat::zeros(purple.size(), CV_8UC1);
  for (int r = 0; r < labels.rows; ++r) {
    const int *lp = labels.ptr<int>(r);
    uint8_t *sp = strong_mask.ptr<uint8_t>(r);
    uint8_t *cp = candidate_mask.ptr<uint8_t>(r);
    for (int c = 0; c < labels.cols; ++c) {
      const int id = lp[c];
      if (id <= 0) continue;
      if (is_strong[id]) sp[c] = 255;
      if (is_cand[id]) cp[c] = 255;
    }
  }

  static const auto bridge_kernel =
      cv::getStructuringElement(cv::MORPH_RECT, {bridge_kernel_size, bridge_kernel_size});
  cv::Mat bridged, b_labels;
  cv::dilate(candidate_mask, bridged, bridge_kernel);
  const int b_num = cv::connectedComponents(bridged, b_labels, 8, CV_32S);

  std::vector<uint8_t> valid_group(b_num, 0);
  for (int r = 0; r < b_labels.rows; ++r) {
    const int *bp = b_labels.ptr<int>(r);
    const uint8_t *sp = strong_mask.ptr<uint8_t>(r);
    for (int c = 0; c < b_labels.cols; ++c) {
      if (sp[c] && bp[c] > 0) valid_group[bp[c]] = 1;
    }
  }

  cv::Mat keep_mask = cv::Mat::zeros(purple.size(), CV_8UC1);
  for (int r = 0; r < b_labels.rows; ++r) {
    const int *bp = b_labels.ptr<int>(r);
    const uint8_t *cp = candidate_mask.ptr<uint8_t>(r);
    uint8_t *kp = keep_mask.ptr<uint8_t>(r);
    for (int c = 0; c < b_labels.cols; ++c) {
      if (cp[c] && valid_group[bp[c]]) kp[c] = 255;
    }
  }
  return keep_mask;
}

std::vector<cv::Point> find_hull(const cv::Mat &mask) {
  if (mask.empty()) return {};
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (contours.empty()) return {};

  std::vector<cv::Point> points;
  for (const auto &contour : contours) {
    points.insert(points.end(), contour.begin(), contour.end());
  }
  if (points.size() < 3) return {};
  std::vector<cv::Point> hull;
  cv::convexHull(points, hull);
  return hull;
}

std::vector<cv::Point> fit_quad(const std::vector<cv::Point> &polygon) {
  if (polygon.size() < 4) return {};
  if (polygon.size() == 4) return cv::isContourConvex(polygon) ? polygon : std::vector<cv::Point>{};
  const double perimeter = cv::arcLength(polygon, true);
  std::vector<cv::Point> quad;
  for (double tol : {0.005, 0.008, 0.012, 0.018, 0.025, 0.035}) {
    cv::approxPolyDP(polygon, quad, tol * perimeter, true);
    if (quad.size() == 4) {
      return cv::isContourConvex(quad) ? quad : std::vector<cv::Point>{};
    }
  }
  std::vector<cv::Point> hull;
  cv::convexHull(polygon, hull);
  while (hull.size() > 4) {
    const auto tri_area = [&](std::size_t i) {
      const auto &prev = hull[(i + hull.size() - 1) % hull.size()];
      const auto &next = hull[(i + 1) % hull.size()];
      return std::abs((hull[i] - prev).cross(next - hull[i]));
    };
    std::size_t best = 0;
    for (std::size_t i = 1; i < hull.size(); ++i) {
      if (tri_area(i) < tri_area(best)) best = i;
    }
    hull.erase(hull.begin() + static_cast<std::ptrdiff_t>(best));
  }
  return hull.size() == 4 && cv::isContourConvex(hull) ? hull : std::vector<cv::Point>{};
}

bool check_quad_ratio(const std::vector<cv::Point> &quad, double match_ratio) {
  if (quad.size() != 4) return false;
  std::array<double, 4> lengths{};
  for (int i = 0; i < 4; ++i) {
    lengths[i] = cv::norm(quad[(i + 1) % 4] - quad[i]);
    if (lengths[i] <= 1e-6) return false;
  }
  if (match_ratio <= 0.0) return true;
  const double r0 = std::max(lengths[0], lengths[2]) / std::min(lengths[0], lengths[2]);
  const double r1 = std::max(lengths[1], lengths[3]) / std::min(lengths[1], lengths[3]);
  return std::max(r0, r1) <= match_ratio;
}

}  // namespace

bool valid_hsv(const HsvRange &range) {
  const auto [h_min, s_min, v_min, h_max, s_max, v_max] = range;
  return h_min >= 0 && h_min <= 179 && h_max >= 0 && h_max <= 179 &&
         s_min >= 0 && s_min <= s_max && s_max <= 255 &&
         v_min >= 0 && v_min <= v_max && v_max <= 255;
}

cv::Rect SafetyDetector::ground_roi(cv::Size size) {
  const int y = static_cast<int>(2LL * size.height / 3);
  return {0, y, size.width, size.height - y};
}

double SafetyDetector::check_ground(const cv::Mat &image, const HsvRange &range, cv::Mat *preview_mask) const {
  const auto crop = image(ground_roi(image.size()));
  cv::Mat small, hsv;
  cv::resize(crop, small, {std::max(1, crop.cols / 2), std::max(1, crop.rows / 2)}, 0, 0, cv::INTER_AREA);
  cv::cvtColor(small, hsv, cv::COLOR_BGR2HSV);
  const auto mask = hsv_mask(hsv, range);
  if (preview_mask) *preview_mask = mask;
  return static_cast<double>(cv::countNonZero(mask)) / mask.total();
}

Safety SafetyDetector::detect(const cv::Mat &image, const HsvRange &range, SafetyDebug *debug,
                              double min_safety, double match_ratio) const {
  Safety safety;
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  const auto purple = hsv_mask(hsv, range);
  if (debug) *debug = {};
  const auto keep = filter_strong_weak(purple);
  const auto hull = find_hull(keep);
  const auto roi = hull.empty() ? cv::Rect{} : cv::boundingRect(hull);
  const double area = hull.empty() ? 0.0 : cv::contourArea(hull);
  if (debug && !keep.empty()) {
    debug->roi = roi.empty() ? cv::boundingRect(keep) : roi;
    if (!debug->roi.empty()) debug->purple = keep(debug->roi);
    debug->area = area;
  }
  const double area_limit = min_safety > 0.0 ? min_safety : std::max(650., image.total() * .001);
  if (hull.empty() || area < area_limit) return safety;

  cv::approxPolyDP(hull, safety.polygon, .004 * cv::arcLength(hull, true), true);
  const auto margin = std::min({roi.x, roi.y, image.cols - roi.br().x, image.rows - roi.br().y});
  safety.status.detected = true;
  safety.status.full = margin >= frame_edge_margin;
  safety.status.ok = safety.status.full &&
                     check_quad_ratio(fit_quad(safety.polygon), match_ratio);
  return safety;
}

}  // namespace vision_pkg
