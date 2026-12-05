// Native regression for the conversion used by aruco_ros/single.
#include "aruco_ros/aruco_ros_utils.hpp"
#include <stdexcept>

int main() {
  sensor_msgs::msg::CameraInfo info;
  info.width = 640;
  info.height = 480;
  info.k = {392.2401123046875, 0, 316.96319580078125,
            0, 391.2635803222656, 232.68211364746094, 0, 0, 1};
  info.d = {-0.05265325307846069, 0.05638236552476883,
            -0.000012428402442310471, 0.0004881253116764128, -0.018550096079707146};
  for (int length : {5, 4}) {
    info.d.resize(length);
    auto raw = aruco_ros::rosCameraInfo2ArucoCamParams(info, false);
    for (int i = 0; i < 9; ++i)
      if (raw.CameraMatrix.at<float>(i / 3, i % 3) != static_cast<float>(info.k[i]))
        throw std::runtime_error("Raw K mismatch");
    if (raw.Distorsion.total() != info.d.size())
      throw std::runtime_error("Raw D length mismatch");
    for (int i = 0; i < length; ++i)
      if (raw.Distorsion.at<float>(i, 0) != static_cast<float>(info.d[i]))
        throw std::runtime_error("Raw D mismatch");
  }
  info.p = {380, 0, 320, -12, 0, 381, 240, 0, 0, 0, 1, 0};
  auto rectified = aruco_ros::rosCameraInfo2ArucoCamParams(info, true);
  if (rectified.CameraMatrix.at<float>(0, 0) != 380 ||
      rectified.ExtrinsicMatrix.at<double>(0, 0) != -12 ||
      cv::countNonZero(rectified.Distorsion) != 0)
    throw std::runtime_error("Rectified projection mismatch");
}
