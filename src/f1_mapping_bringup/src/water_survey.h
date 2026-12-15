#pragma once

#include <memory>
#include <string>
#include "lake_pose.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace f1_mapping {

// Lives on the same single-threaded executor as the fusion frontend. The
// write_state callback freezes the two layers at the same observation cut.
class WaterSurvey {
 public:
  WaterSurvey(rclcpp::Node& node, LakePose& lake, tf2_ros::Buffer& tf);
  ~WaterSurvey();
  void Save(const std::string& snapshot, const std::string& destination) const;
  bool Updating(const rclcpp::Time& now) const;
  bool CapacityExceeded() const;
  size_t Observations() const;
 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace f1_mapping
