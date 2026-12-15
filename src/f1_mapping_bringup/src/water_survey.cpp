#include "water_survey.h"
#include "water_grid.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/submap_painter.h"
#include "cartographer_ros/msg_conversion.h"
#include "cartographer_ros/time_conversion.h"

namespace f1_mapping {
namespace fs = std::filesystem;
namespace ct = cartographer::transform;
namespace cm = cartographer::mapping;
namespace io = cartographer::io;
namespace cc = cartographer::common;
using Scan = WaterGrid::Scan;
using Grid = WaterGrid::Grid;
using Pose = WaterGrid::Pose;

namespace {
// Read the actual serialized graph. An optimization can complete between two
// live callbacks, so do not combine a cached /map with a newer pbstream.
std::unique_ptr<Grid> FrozenShore(const std::string& path, int trajectory, double resolution,
                                  Pose* map_from_enu, std::string* datum) {
  io::ProtoStreamReader file(path);
  io::ProtoStreamDeserializer reader(&file);
  for (const auto& marker : reader.pose_graph().landmark_poses()) {
    if (marker.landmark_id().rfind("f1_gga_v2:", 0) != 0) continue;
    if (!datum->empty()) throw std::runtime_error("ambiguous outdoor datum");
    *datum = marker.landmark_id();
  }
  std::map<cm::SubmapId, ct::Rigid3d> poses;
  for (const auto& tr : reader.pose_graph().trajectory()) {
    for (const auto& sm : tr.submap())
      poses[{tr.trajectory_id(), sm.submap_index()}] = ct::ToRigid3(sm.pose());
  }
  bool registered = false;
  cm::ValueConversionTables tables;
  std::map<cm::SubmapId, io::SubmapSlice> slices;
  cm::proto::SerializedData data;
  while (reader.ReadNextSerializedData(&data)) {
    if (data.has_trajectory_data() && data.trajectory_data().trajectory_id() == trajectory &&
        data.trajectory_data().has_fixed_frame_origin_in_map()) {
      *map_from_enu = ct::Project2D(ct::ToRigid3(data.trajectory_data().fixed_frame_origin_in_map()));
      registered = true;
    } else if (data.has_submap() && data.submap().has_submap_2d()) {
      const auto& id = data.submap().submap_id();
      const cm::SubmapId key{id.trajectory_id(), id.submap_index()};
      io::FillSubmapSlice(poses.at(key), data.submap(), &slices[key], &tables);
    }
  }
  if (!file.eof() || !registered || datum->empty() || slices.empty())
    throw std::runtime_error("outdoor snapshot lacks a registered shore");
  return cartographer_ros::CreateOccupancyGridMsg(io::PaintSubmapSlices(slices, resolution),
                                                   resolution, "map", rclcpp::Time(0));
}

void WriteLayer(const std::string& destination, const Grid& grid, const WaterGrid& water,
                const Pose& map_from_enu, const std::string& datum, bool capacity_exceeded) {
  const auto stem = fs::path(destination).replace_extension("").string() + ".water";
  const std::string image = fs::path(stem + ".pgm").filename();
  const auto& info = grid.info;
  auto write = [&](const char* ext, auto encode) {
    const std::string file = stem + ext;
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(file + ".tmp", std::ios::binary | std::ios::trunc);
    out << std::setprecision(17);
    encode(out);
    out.close();
    fs::rename(file + ".tmp", file);
  };
  write(".pgm", [&](std::ostream& stream) {
    stream << "P5\n" << info.width << ' ' << info.height << "\n255\n";
    std::string row(info.width, 0);
    for (unsigned y = info.height; y > 0; --y) {
      for (unsigned x = 0; x < info.width; ++x) {
        const int v = grid.data[(y-1)*info.width + x];
        row[x] = char(v < 0 ? 205 : v == WaterGrid::kInferred ? 230 : v == 0 ? 254 : 0);
      }
      stream.write(row.data(), row.size());
    }
  });
  write(".meta.json", [&](std::ostream& stream) {
    stream << R"({"version":1,"mode":"outdoor","frame_id":"map","inferred_pixel":230)"
           << R"(,"width":)" << info.width << R"(,"height":)" << info.height
           << R"(,"datum":)" << std::quoted(datum)
           << R"(,"resolution":)" << info.resolution
           << R"(,"origin":[)" << info.origin.position.x << ',' << info.origin.position.y << ",0]"
           << R"(,"observations":)" << water.observations()
           << R"(,"water_capacity_exceeded":)" << (capacity_exceeded ? "true" : "false")
           << R"(,"no_echo_radius_m":)" << water.radius()
           << R"(,"map_from_enu":[)" << map_from_enu.translation().x() << ','
           << map_from_enu.translation().y() << ',' << map_from_enu.rotation().angle() << "]}\n";
  });
  write(".yaml", [&](std::ostream& stream) {
    stream << "image: " << std::quoted(image) << "\nresolution: " << info.resolution
           << "\norigin: [" << info.origin.position.x << ", " << info.origin.position.y
           << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
  });
}
}  // namespace

class WaterSurvey::Impl {
 public:
  Impl(rclcpp::Node& node, LakePose& lake, tf2_ros::Buffer& tf)
      : node_(node), lake_(lake), tf_(tf),
        resolution_(node.declare_parameter("water_resolution", .05)),
        water_(resolution_, node.declare_parameter("no_echo_radius_m", 3.)) {
    cv::setNumThreads(1);
    const auto grid_qos = rclcpp::QoS(1).transient_local();
    output_ = node.create_publisher<Grid>("/f1/water_map", grid_qos);
    shoreline_ = node.create_subscription<Grid>("/map", grid_qos, [this](Grid::ConstSharedPtr msg) {
      if (msg->header.frame_id == "map" && msg->info.width && msg->info.height) {
        shore_ = std::move(msg);
        dirty_ = true;
      }
    });
    scan_ = node.create_subscription<Scan>("water_scan", rclcpp::SensorDataQoS().keep_last(3),
        [this](Scan::ConstSharedPtr s) {
          try { Observe(*s); }
          catch (const std::length_error& error) {
            ReportLimit(error);
          }
          catch (const std::exception& error) {
            RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", error.what());
          }
          previous_ = std::move(s);
        });
    timer_ = node.create_wall_timer(std::chrono::seconds(1), [this] {
      if (!dirty_ || !shore_) return;
      try {
        auto msg = water_.Render(*shore_, MapFromGrid());
        msg.header.stamp = node_.now();
        output_->publish(msg);
        dirty_ = false;
      } catch (const std::length_error& error) {
        ReportLimit(error);
      } catch (const std::exception& error) {
        RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", error.what());
      }
    });
  }

  void ReportLimit(const std::length_error& error) {
    capacity_exceeded_ = true;
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", error.what());
  }

  Pose MapFromGrid() const {
    return grid_from_enu_ ? lake_.map_from_enu * grid_from_enu_->inverse() : Pose::Identity();
  }

  void Observe(const Scan& scan) {
    if (!previous_ || !lake_.registered || lake_.trajectory < 0) return;
    const auto stamp = rclcpp::Time(scan.header.stamp);
    const double age = (node_.now() - stamp).seconds();
    if (age < -.05 || age > .25 || (last_ && (stamp - *last_).seconds() < .095)) return;
    auto t = cartographer_ros::FromRos(stamp);
    // The last matching return can be a few ms after the first beam.
    if (lake_.scan_time && *lake_.scan_time > t && *lake_.scan_time - t <= cc::FromSeconds(.04))
      t = *lake_.scan_time;
    const auto ant = lake_.Estimate(t);
    if (!ant || !lake_.PositionFresh(cartographer_ros::FromRos(node_.now()))) return;
    if (!mount_) mount_ = ct::Project2D(cartographer_ros::ToRigid3d(
        tf_.lookupTransform("gnss_ant1", "pavo2s_frame", tf2::TimePointZero)));
    if (!grid_from_enu_) grid_from_enu_ = lake_.map_from_enu;
    const Pose sensor = *grid_from_enu_ * lake_.local_from_enu.inverse() * ct::Project2D(*ant) * *mount_;
    if (water_.Observe(scan, *previous_, sensor, shore_.get(), MapFromGrid())) {
      last_ = stamp;
      dirty_ = true;
    }
  }

  rclcpp::Node& node_;
  LakePose& lake_;
  tf2_ros::Buffer& tf_;
  double resolution_;
  WaterGrid water_;
  std::optional<Pose> grid_from_enu_, mount_;
  std::optional<rclcpp::Time> last_;
  bool dirty_ = false;
  bool capacity_exceeded_ = false;
  Scan::ConstSharedPtr previous_;
  Grid::ConstSharedPtr shore_;
  rclcpp::Subscription<Grid>::SharedPtr shoreline_;
  rclcpp::Subscription<Scan>::SharedPtr scan_;
  rclcpp::Publisher<Grid>::SharedPtr output_;
  rclcpp::TimerBase::SharedPtr timer_;
};

WaterSurvey::WaterSurvey(rclcpp::Node& node, LakePose& lake, tf2_ros::Buffer& tf)
    : impl_(std::make_unique<Impl>(node, lake, tf)) {}
WaterSurvey::~WaterSurvey() = default;
size_t WaterSurvey::Observations() const { return impl_->water_.observations(); }
bool WaterSurvey::CapacityExceeded() const { return impl_->capacity_exceeded_; }
bool WaterSurvey::Updating(const rclcpp::Time& now) const {
  if (!impl_->last_) return false;
  const auto age = (now - *impl_->last_).seconds();
  return age >= 0 && age <= .5;
}
void WaterSurvey::Save(const std::string& snapshot, const std::string& destination) const {
  if (!impl_->grid_from_enu_ || !Observations())
    throw std::runtime_error("no aligned outdoor scans, check RTK, IMU and /pavo2_scan/water");
  Pose final;
  std::string datum;
  auto shore = FrozenShore(snapshot, impl_->lake_.trajectory, impl_->resolution_, &final, &datum);
  try {
    WriteLayer(destination, impl_->water_.Render(*shore, final * impl_->grid_from_enu_->inverse()),
               impl_->water_, final, datum, CapacityExceeded());
  } catch (const std::length_error& error) {
    impl_->ReportLimit(error);
    throw;
  }
}
}  // namespace f1_mapping
