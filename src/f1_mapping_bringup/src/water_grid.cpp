#include "water_grid.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "rclcpp/time.hpp"
#include "opencv2/imgproc.hpp"

namespace f1_mapping {
namespace {
void CheckExtent(const cv::Rect& r) {
  if (r.width <= 0 || r.height <= 0 || r.width > 16384 || r.height > 16384 ||
      int64_t(r.width) * r.height > 16777216)
    throw std::length_error("water map too large, increase resolution or split the survey");
}

cv::Point Cell(Eigen::Vector2d p, double pitch) {
  return {int(std::floor(p.x() / pitch)), int(std::floor(p.y() / pitch))};
}

bool ValidPair(const WaterGrid::Scan& s, const WaterGrid::Scan& prev) {
  if (s.header.stamp.sec < 0 || prev.header.stamp.sec < 0 ||
      s.header.stamp.nanosec >= 1000000000u || prev.header.stamp.nanosec >= 1000000000u ||
      (prev.header.stamp.sec == 0 && prev.header.stamp.nanosec == 0)) return false;
  const double dt = (rclcpp::Time(s.header.stamp) - rclcpp::Time(prev.header.stamp)).seconds();
  const auto n = s.ranges.size();
  // The beam indices use angle_min and angle_increment. An ARM fused
  // multiply-add can round the redundant float32 angle_max differently.
  // Accept sub-microradian endpoint noise only for an identical beam grid.
  const double last_angle = double(s.angle_min) + (double(n) - 1.) * s.angle_increment;
  // A few isolated samples cannot certify a whole sector. Accept both the
  // installed full circle and partial fields of view, never extrapolate gaps.
  return s.header.frame_id == "pavo2s_frame" && s.header.frame_id == prev.header.frame_id &&
      n >= 90 && n <= 65536 && prev.ranges.size() == n && dt > 0. && dt <= .10 &&
      std::isfinite(s.angle_min) && std::abs(s.angle_min) <= 2*M_PI &&
      s.angle_min == prev.angle_min && s.angle_increment == prev.angle_increment &&
      std::abs(s.angle_max - prev.angle_max) <= 1.e-6 && s.angle_increment <= M_PI/90. &&
      n * s.angle_increment >= M_PI/2 - .001 &&
      (n-1) * s.angle_increment <= 2*M_PI + .001 &&
      std::abs(last_angle - s.angle_max) < .001 && std::abs(last_angle - prev.angle_max) < .001 &&
      s.range_min == prev.range_min && s.range_max == prev.range_max &&
      s.range_min > 0 && s.range_max > s.range_min && s.range_max <= 100.;
}
}  // namespace

WaterGrid::WaterGrid(double resolution, double radius)
    : resolution_(resolution), radius_(radius) {
  if (!(resolution >= .01 && resolution <= .5 && radius > 0 && radius <= 30.))
    throw std::invalid_argument("invalid water grid resolution or inference radius");
}

void WaterGrid::Grow(const cv::Rect& bounds) {
  if ((extent_ & bounds) == bounds) return;
  const auto block = [](int n) { return int(std::ceil(n / 128.)) * 128; };
  cv::Rect grown = extent_ | bounds;
  const int x = -block(-grown.x), y = -block(-grown.y);
  grown = {x, y, block(grown.br().x-x), block(grown.br().y-y)};
  CheckExtent(grown);
  cv::Mat1b cells(grown.size(), uint8_t(Unknown));
  if (!cells_.empty()) cells_.copyTo(cells(cv::Rect(extent_.tl()-grown.tl(), extent_.size())));
  extent_ = grown;
  cells_ = std::move(cells);
}

bool WaterGrid::Observe(const Scan& s, const Scan& prev, const Pose& sensor,
                         const Grid* shore, const Pose& map_from_grid) {
  if (!ValidPair(s, prev) || !std::isfinite(sensor.rotation().angle()) || !sensor.translation().allFinite() ||
      sensor.translation().cwiseAbs().maxCoeff() > 1e6 || !map_from_grid.translation().allFinite() ||
      !std::isfinite(map_from_grid.rotation().angle())) return false;
  const auto n = s.ranges.size();
  const auto centre = sensor.translation();
  const double yaw = std::remainder(sensor.rotation().angle() + s.angle_min, 2*M_PI);
  const double limit = std::min(radius_, double(s.range_max));
  const auto index = [&](double length, double a) {
    return Cell(centre + length * Eigen::Vector2d(std::cos(a), std::sin(a)), resolution_);
  };
  const cv::Point start = Cell(centre, resolution_);
  cv::Rect bounds(start, cv::Size(1, 1));
  std::vector<cv::Point> ends;
  std::vector<uint8_t> misses(n, 0);
  std::vector<bool> hits;
  bool inferred = false;
  for (size_t i = 0; i < n; ++i) {
    const double r = s.ranges[i];
    if (r == std::numeric_limits<double>::infinity() && prev.ranges[i] == r) {
      misses[i] = 1;
      inferred = true;
    } else if (r >= s.range_min && r <= s.range_max) {
      const auto p = index(std::min(r, 30.), yaw + i*s.angle_increment);
      // A filtered-out or isolated echo blocks its own beam. Accumulate
      // persistent contact only on repeated measurements to avoid glints.
      const bool hit = r <= 30. && prev.ranges[i] >= s.range_min &&
          prev.ranges[i] <= s.range_max && std::abs(prev.ranges[i] - r) <= .15 + .015*r;
      if (!ends.empty() && p == ends.back() && hit == hits.back()) continue;
      ends.push_back(p);
      hits.push_back(hit);
      bounds |= cv::Rect(p, cv::Size(1, 1));
    }
  }
  if (!inferred && ends.empty()) return false;
  const int k = int(std::ceil(limit / resolution_)) + 1;
  if (inferred) bounds |= cv::Rect(start.x-k, start.y-k, 2*k+1, 2*k+1);
  Grow(bounds);
  const auto at = [&](cv::Point p) -> uint8_t& { return cells_(p - extent_.tl()); };
  for (size_t i = 0; i < ends.size(); ++i) if (hits[i]) at(ends[i]) = Occupied;
  for (const auto& end : ends) {
    cv::LineIterator line(cells_, start-extent_.tl(), end-extent_.tl(), 8);
    for (int j = 1; j < line.count; ++j, ++line) {
      if (**line == Occupied) break;
      **line = Measured;
    }
  }

  if (inferred) {
    // Test cell centres in the disk. A missing or masked direction stays unknown.
    const double inc = s.angle_increment;
    const bool full = std::abs(n*inc - 2*M_PI) < inc*.5;
    const auto bin = [&](double a) {
      int i = int(std::round(std::fmod(a-yaw + 4*M_PI, 2*M_PI)/inc));
      if (i == int(n) && full) i = 0;
      return i;
    };
    std::vector<double> clear_to(n, limit);
    Eigen::Vector2d offset = (Eigen::Vector2d(start.x+.5, start.y+.5) * resolution_) - centre;
    const bool check_shore = shore && shore->header.frame_id == "map" &&
        std::abs(shore->info.resolution - resolution_) < 1e-6 &&
        shore->data.size() == size_t(shore->info.width)*shore->info.height;
    const Eigen::Vector2d origin = check_shore ? Eigen::Vector2d(shore->info.origin.position.x,
        shore->info.origin.position.y) : Eigen::Vector2d::Zero();
    const auto block = [&](const Eigen::Vector2d& v, double d) {
      const double a = std::atan2(v.y(), v.x());
      const double half = std::atan2(.71*resolution_, std::max(0., d-.71*resolution_));
      const int steps = std::min(int(n), int(std::ceil(half/inc)));
      for (int j = -steps; j <= steps; ++j) {
        const int b = bin(a+j*inc);
        if (b >= 0 && b < int(n)) clear_to[b] = std::min(clear_to[b], d-.71*resolution_);
      }
    };
    // A single return is not a persistent obstacle yet. Protect its cell
    // and shadow from adjacent no-echo beams during this observation.
    for (size_t i = 0; i < ends.size(); ++i) if (!hits[i]) {
      const auto delta = ends[i] - start;
      const Eigen::Vector2d v = offset + resolution_*Eigen::Vector2d(delta.x, delta.y);
      if (v.norm() <= limit + resolution_) block(v, v.norm());
    }
    // An older observed wall casts a shadow even if the next sweep is empty.
    for (int y = -k; y <= k; ++y) for (int x = -k; x <= k; ++x) {
      const auto p = start + cv::Point(x,y);
      const Eigen::Vector2d v = offset + resolution_*Eigen::Vector2d(x,y);
      const double d = v.norm();
      if (d > limit + resolution_) continue;
      bool blocked = at(p) == Occupied;
      if (!blocked && check_shore) {
        const auto q = Cell(map_from_grid*(centre+v)-origin, shore->info.resolution);
        if (q.x >= 0 && q.x < int(shore->info.width) && q.y >= 0 && q.y < int(shore->info.height))
          blocked = shore->data[q.y*shore->info.width + q.x] >= 65;
      }
      if (blocked) block(v, d);
    }
    for (int y = -k; y <= k; ++y) for (int x = -k; x <= k; ++x) {
      auto& cell = at(start + cv::Point(x,y));
      if (cell != Unknown) continue;
      const double dx = offset.x() + x*resolution_, dy = offset.y() + y*resolution_;
      const int i = bin(std::atan2(dy, dx));
      if (i >= 0 && i < int(n) && misses[i] && std::hypot(dx, dy) <= clear_to[i])
        cell = Inferred;
    }
  }
  ++observations_;
  return true;
}

WaterGrid::Grid WaterGrid::Render(const Grid& shore, const Pose& map_from_grid) const {
  if (!shore.info.width || !shore.info.height || shore.header.frame_id != "map" ||
      shore.data.size() != size_t(shore.info.width)*shore.info.height ||
      !std::isfinite(shore.info.resolution) || std::abs(shore.info.resolution - resolution_) > 1e-6 ||
      !map_from_grid.translation().allFinite() || !std::isfinite(map_from_grid.rotation().angle()))
    throw std::invalid_argument("invalid shoreline grid or resolution");
  const Eigen::Vector2d o(shore.info.origin.position.x, shore.info.origin.position.y);
  if (!o.allFinite() || o.cwiseAbs().maxCoeff() > 1e6 ||
      map_from_grid.translation().cwiseAbs().maxCoeff() > 1e6)
    throw std::invalid_argument("invalid water projection");
  cv::Rect output(0, 0, shore.info.width, shore.info.height);
  if (!cells_.empty()) {
    for (int x : {extent_.x, extent_.br().x}) for (int y : {extent_.y, extent_.br().y})
      output |= cv::Rect(Cell(map_from_grid*(resolution_ * Eigen::Vector2d(x,y))-o, resolution_), cv::Size(1,1));
  }
  CheckExtent(output);
  cv::Mat1b values(output.size(), uint8_t(Unknown));
  if (!cells_.empty()) {
    const auto rot = map_from_grid.rotation().toRotationMatrix();
    const Eigen::Vector2d shift = (map_from_grid*(resolution_*Eigen::Vector2d(
        extent_.x+.5, extent_.y+.5))-o)/resolution_ - Eigen::Vector2d(output.x+.5,output.y+.5);
    cv::Matx23d warp(rot(0,0), rot(0,1), shift.x(), rot(1,0), rot(1,1), shift.y());
    cv::warpAffine(cells_, values, warp, values.size(), cv::INTER_NEAREST);
    // Inverse nearest-neighbour sampling can drop an isolated occupied
    // pixel after a graph rotation. Also project occupied centres forward.
    if (std::abs(rot(1,0)) > 1e-9) {
      for (int y = 0; y < cells_.rows; ++y) {
        const auto* row = cells_.ptr<uint8_t>(y);
        for (int x = 0; x < cells_.cols; ++x) if (row[x] == Occupied) {
          const Eigen::Vector2d q = rot * Eigen::Vector2d(x,y) + shift;
          values(cvRound(q.y()), cvRound(q.x())) = Occupied;
        }
      }
    }
  }
  for (unsigned y = 0; y < shore.info.height; ++y) {
    auto* row = values.ptr<uint8_t>(int(y)-output.y) - output.x;
    for (unsigned x = 0; x < shore.info.width; ++x) {
      const int value = shore.data[y*shore.info.width + x];
      if (value >= 65) row[x] = Occupied;
      else if (value >= 0 && value < 20 && row[x] != Occupied) row[x] = Measured;
    }
  }
  Grid out;
  out.header = shore.header;
  out.info = shore.info;
  out.info.width = output.width;
  out.info.height = output.height;
  out.info.origin.position.x += resolution_ * output.x;
  out.info.origin.position.y += resolution_ * output.y;
  out.data.resize(values.total());
  constexpr int8_t palette[] = {-1, kInferred, 0, 100};
  for (size_t i = 0; i < out.data.size(); ++i) out.data[i] = palette[values.data[i]];
  return out;
}
}  // namespace f1_mapping
