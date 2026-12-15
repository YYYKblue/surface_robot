#pragma once

#include <cstdint>
#include <vector>
#include "cartographer/transform/rigid_transform.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "opencv2/core.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace f1_mapping {

// The independent water layer is accumulated in the axes of the first
// registration. Its transform to the current map follows the optimized datum.
class WaterGrid {
 public:
  using Scan = sensor_msgs::msg::LaserScan;
  using Grid = nav_msgs::msg::OccupancyGrid;
  using Pose = cartographer::transform::Rigid2d;
  static constexpr int8_t kInferred = 10;  // Only on /f1/water_map.
  explicit WaterGrid(double resolution, double radius);
  bool Observe(const Scan& scan, const Scan& previous, const Pose& sensor,
               const Grid* shoreline, const Pose& map_from_grid);
  Grid Render(const Grid& shoreline, const Pose& map_from_grid) const;
  double radius() const { return radius_; }
  size_t observations() const { return observations_; }

 private:
  enum Evidence : uint8_t { Unknown, Inferred, Measured, Occupied };
  void Grow(const cv::Rect& bounds);
  double resolution_, radius_;
  size_t observations_ = 0;
  cv::Rect extent_;
  cv::Mat1b cells_;
};

}  // namespace f1_mapping
