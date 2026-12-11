#pragma once

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace vision_pkg {

using HsvRange = std::array<int, 6>;
inline constexpr HsvRange default_hsv{125, 100, 25, 155, 255, 255};
inline constexpr HsvRange default_red_hsv{155, 70, 35, 2, 255, 255};
inline constexpr HsvRange default_blue_hsv{98, 22, 35, 145, 150, 255};
inline constexpr std::array<const char *, 3> hsv_names{"purple", "red", "blue"};
inline constexpr std::array<HsvRange, 3> hsv_defaults{default_hsv, default_red_hsv, default_blue_hsv};
inline constexpr double default_min_safety = 2800.0;
inline constexpr double default_match_ratio = 5.0;

bool valid_hsv(const HsvRange &range);

struct Safety {
  std::string flag{"safety"};
  struct Status {
    bool detected{false};
    bool full{false};
    bool ok{false};
  } status;
  std::vector<cv::Point> polygon;
};

struct SafetyDebug {
  cv::Rect roi;
  cv::Mat purple;
  double area{0.0};
};

class SafetyDetector {
public:
  static cv::Rect ground_roi(cv::Size size);
  double check_ground(const cv::Mat &image, const HsvRange &range, cv::Mat *preview_mask = nullptr) const;
  Safety detect(const cv::Mat &image, const HsvRange &range = default_hsv, SafetyDebug *debug = nullptr,
                double min_safety = default_min_safety, double match_ratio = default_match_ratio) const;
};

}  // namespace vision_pkg
