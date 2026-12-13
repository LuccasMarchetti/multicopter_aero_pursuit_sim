#pragma once

#include <opencv2/core.hpp>
#include <opencv2/video/tracking.hpp>

#include <string>

namespace aero_pursuit::perception
{

enum class DnnTarget { kCpu, kOpenCL, kOpenCLFp16 };

DnnTarget parseDnnTarget(const std::string & name);

/// Wraps OpenCV's ViTTrack (cv::TrackerVit: class-agnostic, the target is whatever is in the
/// initial ROI; transformer, ~0.7 MB) with:
///  - a single network load (reused for every new ROI);
///  - warm-up on the OpenCL backend and automatic fallback to CPU;
///  - confirmation by N consecutive frames above the score threshold.
class VitTracker
{
public:
  enum class Status { kInactive, kLost, kConfirming, kConfirmed };

  struct Params
  {
    std::string model_path;      ///< ONNX network (object_tracking_vittrack_2023sep.onnx)
    DnnTarget target = DnnTarget::kOpenCL;
    float score_threshold = 0.35f;
    int min_consecutive_frames = 5;
  };

  struct Result
  {
    Status status = Status::kInactive;
    cv::Rect box;
    float score = 0.0f;
  };

  explicit VitTracker(const Params & params);

  void setScoreThreshold(float t) {params_.score_threshold = t;}
  void setMinConsecutiveFrames(int n) {params_.min_consecutive_frames = n;}

  void start(const cv::Mat & bgr, const cv::Rect & box);
  void stop() {active_ = false;}
  bool active() const {return active_;}

  Result update(const cv::Mat & bgr);

  /// Description of the backend actually in use (for logging).
  std::string backendDescription() const {return "vit / " + backend_;}

private:
  cv::Ptr<cv::TrackerVit> create(DnnTarget target);
  void warmUp();

  Params params_;
  cv::Ptr<cv::TrackerVit> tracker_;
  std::string backend_;
  cv::Rect box_;
  bool active_ = false;
  int consecutive_ = 0;
};

}  // namespace aero_pursuit::perception
