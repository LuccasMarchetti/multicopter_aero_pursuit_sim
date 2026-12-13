#include "aero_pursuit/perception/vit_tracker.hpp"

#include <gtest/gtest.h>

#include <filesystem>

using namespace aero_pursuit::perception;

// Ensures the official model loads and runs on the local OpenCV DNN (no ONNX Runtime).
TEST(VitTracker, OfficialModelRunsOnCpu)
{
  const std::string model = std::string(AERO_PURSUIT_MODEL_DIR) +
    "/object_tracking_vittrack_2023sep.onnx";
  if (!std::filesystem::exists(model)) {
    GTEST_SKIP() << "Modelo ausente (rode models/download_models.sh): " << model;
  }

  VitTracker::Params params;
  params.model_path = model;
  params.target = DnnTarget::kCpu;
  params.min_consecutive_frames = 1;
  VitTracker tracker(params);
  EXPECT_EQ(tracker.backendDescription(), "vit / CPU");

  cv::Mat img(480, 640, CV_8UC3, cv::Scalar::all(127));
  img(cv::Rect(300, 200, 60, 60)).setTo(cv::Scalar(0, 0, 255));
  tracker.start(img, cv::Rect(300, 200, 60, 60));
  const auto r = tracker.update(img);
  EXPECT_EQ(r.status, VitTracker::Status::kConfirmed);
  EXPECT_LT(std::abs(r.box.x - 300), 10);
}
