#include <cmath>
#include <limits>
#include <stdexcept>
#include <gtest/gtest.h>
#include "water_grid.h"

namespace {
using Water = f1_mapping::WaterGrid;
using Scan = Water::Scan;
using Pose = Water::Pose;
using Grid = Water::Grid;
constexpr float empty = std::numeric_limits<float>::infinity();
constexpr float invalid = std::numeric_limits<float>::quiet_NaN();

Scan Sweep(int ms, int n = 360, float value = empty) {
  Scan s;
  s.header.stamp.sec = 1;
  s.header.stamp.nanosec = 1000000*ms;
  s.header.frame_id = "pavo2s_frame";
  s.angle_min = -M_PI;
  s.angle_increment = 2*M_PI/n;
  s.angle_max = s.angle_min + (n-1)*s.angle_increment;
  s.range_min = .1;
  s.range_max = 100.;
  s.ranges.assign(n, value);
  return s;
}

Grid Shore() {
  Grid grid;
  grid.header.frame_id = "map";
  grid.info.resolution = .1;
  grid.info.width = grid.info.height = 100;
  grid.info.origin.position.x = grid.info.origin.position.y = -5.;
  grid.info.origin.orientation.w = 1.;
  grid.data.assign(10000, -1);
  return grid;
}

int Cell(const Grid& grid, double x, double y) {
  const auto& g = grid.info;
  const int col = std::floor((x-g.origin.position.x)/g.resolution);
  const int row = std::floor((y-g.origin.position.y)/g.resolution);
  if (col < 0 || row < 0 || col >= int(g.width) || row >= int(g.height)) return -2;
  return grid.data.at(row*g.width+col);
}

const Pose sensor({.05, .05}, 0.);
const Pose id = Pose::Identity();

TEST(WaterGrid, RequiresFreshOrderedHealthySamplesAndRealMisses) {
  Water w(.1, 3.);
  for (auto value : {0.f, invalid, -empty, .05f, 101.f}) {
    EXPECT_FALSE(w.Observe(Sweep(40, 360, value), Sweep(20, 360, value), sensor, nullptr, id));
  }
  EXPECT_FALSE(w.Observe(Sweep(20), Sweep(20), sensor, nullptr, id));
  EXPECT_FALSE(w.Observe(Sweep(20), Sweep(40), sensor, nullptr, id));
  EXPECT_FALSE(w.Observe(Sweep(221), Sweep(120), sensor, nullptr, id));
  EXPECT_FALSE(w.Observe(Sweep(40), Sweep(20, 360, 0.), sensor, nullptr, id));
  EXPECT_FALSE(w.Observe(Sweep(40), Sweep(20, 180), sensor, nullptr, id));
  EXPECT_FALSE(w.Observe(Sweep(40, 2), Sweep(20, 2), sensor, nullptr, id));
  auto s = Sweep(40);
  s.angle_increment = 1e-32;
  EXPECT_FALSE(w.Observe(s, Sweep(20), sensor, nullptr, id));
  s = Sweep(40);
  s.header.frame_id = "base_link";
  EXPECT_FALSE(w.Observe(s, Sweep(20), sensor, nullptr, id));
  EXPECT_EQ(w.observations(), 0u);
}

TEST(WaterGrid, AcceptsRoundedLastAngleButRejectsDifferentBeamGrid) {
  Water w(.1, 3.);
  auto a = Sweep(20, 4500);
  auto b = a;
  b.header.stamp.nanosec = 40000000;
  b.angle_max = std::nextafter(a.angle_max, 0.f);
  EXPECT_TRUE(w.Observe(b, a, sensor, nullptr, id));
  b.angle_max = a.angle_max + .0001f;
  EXPECT_FALSE(w.Observe(b, a, sensor, nullptr, id));
  b.angle_max = a.angle_max;
  b.angle_increment = std::nextafter(a.angle_increment, 0.f);
  EXPECT_FALSE(w.Observe(b, a, sensor, nullptr, id));
  b.angle_increment = a.angle_increment;
  b.angle_min = std::nextafter(a.angle_min, 0.f);
  EXPECT_FALSE(w.Observe(b, a, sensor, nullptr, id));
  EXPECT_EQ(w.observations(), 1u);
}

TEST(WaterGrid, FullPavoSweepIsBoundedAndNeverErasesShore) {
  Water w(.1, 3.);
  Grid shore = Shore();
  shore.data[50*100+60] = 100;
  shore.data[50*100+40] = 0;
  ASSERT_TRUE(w.Observe(Sweep(40, 4500), Sweep(20, 4500), sensor, &shore, id));
  auto map = w.Render(shore, id);
  EXPECT_EQ(Cell(map, .55, .05), 10);
  EXPECT_EQ(Cell(map, 1.05, .05), 100);
  EXPECT_EQ(Cell(map, 2.05, .05), -1);
  EXPECT_EQ(Cell(map, -.95, .05), 0);
  EXPECT_EQ(Cell(map, -2.85, .05), 10);
  EXPECT_EQ(Cell(map, .05, 2.95), 10);
  EXPECT_EQ(Cell(map, .05, -2.85), 10);
  EXPECT_EQ(Cell(map, 2.25, 2.25), -1);
  EXPECT_EQ(Cell(map, 3.15, .05), -1);
}

TEST(WaterGrid, IsolatedFirstReturnRepeatedContactAndInvalidSector) {
  Water w(.1, 3.);
  auto a = Sweep(20), b = Sweep(40), c = Sweep(60);
  b.ranges[180] = c.ranges[180] = 1.;
  for (int i = 75; i < 105; ++i) b.ranges[i] = c.ranges[i] = invalid;
  ASSERT_TRUE(w.Observe(b, a, sensor, nullptr, id));
  auto first = w.Render(Shore(), id);
  EXPECT_EQ(Cell(first, .55, .05), 0);
  EXPECT_EQ(Cell(first, 1.05, .05), -1);
  EXPECT_EQ(Cell(first, 2.05, .05), -1);
  EXPECT_EQ(Cell(first, .05, -1.05), -1);
  ASSERT_TRUE(w.Observe(c, b, sensor, nullptr, id));
  ASSERT_TRUE(w.Observe(Sweep(100), Sweep(80), sensor, nullptr, id));
  auto map = w.Render(Shore(), id);
  EXPECT_EQ(Cell(map, .55, .05), 0);
  EXPECT_EQ(Cell(map, 1.05, .05), 100);
  EXPECT_EQ(Cell(map, 2.05, .05), -1);
  EXPECT_EQ(Cell(map, .05, -1.05), 10);
}

TEST(WaterGrid, SupportsRotationGrowthAndFiniteLimits) {
  Water w(.1, 1.);
  auto a = Sweep(20), b = Sweep(40);
  a.ranges[180] = b.ranges[180] = 1.5;
  ASSERT_TRUE(w.Observe(b, a, sensor, nullptr, id));
  for (double x : {-36., 500.})
    ASSERT_TRUE(w.Observe(b, a, Pose({x+.05,.05}, 0.), nullptr, id));
  auto map = w.Render(Shore(), id);
  EXPECT_EQ(Cell(map, -36.15, .05), 10);
  EXPECT_EQ(Cell(map, 500.15, .05), 0);  // Along the measured +X beam.
  EXPECT_EQ(Cell(map, 500.05, .15), 10);
  EXPECT_EQ(Cell(map, 1.55, .05), 100);
  EXPECT_THROW(w.Observe(b, a, Pose({5000., .05}, 0.), nullptr, id), std::length_error);
  EXPECT_EQ(w.observations(), 3u);
  Water close(.1, 1.);
  ASSERT_TRUE(close.Observe(b, a, sensor, nullptr, id));
  for (int i = 1; i < 40; ++i) {
    Pose rotated({1.11, 2.07}, .1*i);
    auto moved = close.Render(Shore(), rotated);
    auto contact = rotated * Eigen::Vector2d(1.55, .05);
    EXPECT_EQ(Cell(moved, contact.x(), contact.y()), 100);
  }
}
}  // namespace
