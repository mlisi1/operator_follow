// ROS 2 node: VLP16 PointCloud2 -> operator candidates (operator_follow_msgs/OperatorCandidateArray)
// plus RViz markers. All logic is in detector.hpp.
#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "operator_follow_msgs/msg/operator_candidate_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "reflective_cluster_detector/detector.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

using operator_follow_msgs::msg::OperatorCandidate;
using operator_follow_msgs::msg::OperatorCandidateArray;

class ReflectiveClusterDetector : public rclcpp::Node {
 public:
  ReflectiveClusterDetector() : Node("reflective_cluster_detector") {
    base_frame_ = declare_parameter("base_frame", "base_link");
    odom_frame_ = declare_parameter("odom_frame", "odom");
    lidar_height_override_ = declare_parameter("lidar_height", -1.0);  // <0: from TF and robot_ground_z
    auto& P = P_;
    P.robot_ground_z = declare_parameter("ground.robot_ground_z", -0.40);
    P.ground_azimuth_bin_deg = declare_parameter("ground.azimuth_bin_deg", P.ground_azimuth_bin_deg);
    P.ground_max_slope_deg = declare_parameter("ground.max_slope_deg", P.ground_max_slope_deg);
    P.ground_max_step = declare_parameter("ground.max_step", P.ground_max_step);
    P.ground_group_dr = declare_parameter("ground.group_dr", P.ground_group_dr);
    P.min_hag = declare_parameter("ground.min_height", P.min_hag);
    P.max_hag = declare_parameter("ground.max_height", P.max_hag);
    P.min_range = declare_parameter("range.min", P.min_range);
    P.max_range = declare_parameter("range.max", P.max_range);
    P.cluster_cell = declare_parameter("cluster.cell", P.cluster_cell);
    P.min_cluster_points = declare_parameter("cluster.min_points", P.min_cluster_points);
    P.split_width = declare_parameter("cluster.split_width", P.split_width);
    P.split_gap = declare_parameter("cluster.split_gap", P.split_gap);
    P.max_elevation_deg = declare_parameter("sensor.max_elevation_deg", P.max_elevation_deg);
    P.min_elevation_deg = declare_parameter("sensor.min_elevation_deg", P.min_elevation_deg);
    P.ring_spacing_deg = declare_parameter("sensor.ring_spacing_deg", P.ring_spacing_deg);
    P.reflective_threshold = declare_parameter("reflective.threshold", P.reflective_threshold);
    P.min_reflective_points = declare_parameter("reflective.min_points", P.min_reflective_points);
    P.band_merge = declare_parameter("reflective.band_merge", P.band_merge);
    P.band_min_height = declare_parameter("reflective.band_min_height", P.band_min_height);
    P.band_max_height = declare_parameter("reflective.band_max_height", P.band_max_height);
    P.min_height = declare_parameter("person.min_height", P.min_height);
    P.max_height = declare_parameter("person.max_height", P.max_height);
    P.min_width = declare_parameter("person.min_width", P.min_width);
    P.max_width = declare_parameter("person.max_width", P.max_width);
    P.max_depth = declare_parameter("person.max_depth", P.max_depth);
    P.max_bottom = declare_parameter("person.max_bottom", P.max_bottom);
    P.sign_min_height = declare_parameter("reject.sign_min_height", P.sign_min_height);
    P.max_person_reflective_fraction =
        declare_parameter("reject.max_person_reflective_fraction", P.max_person_reflective_fraction);
    P.fraction_min_rings = declare_parameter("reject.fraction_min_rings", P.fraction_min_rings);
    P.car_min_length = declare_parameter("reject.car_min_length", P.car_min_length);
    memory_ = rcd::StaticReflectorMemory(declare_parameter("static_memory.cell", 0.5),
                                         declare_parameter("static_memory.max_gap", 1.5),
                                         declare_parameter("static_memory.forget", 5.0));

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pub_ = create_publisher<OperatorCandidateArray>("~/candidates", 10);
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", 10);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        declare_parameter("input_topic", "/velodyne_points"), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onCloud(m); });
  }

 private:
  static tf2::Transform toTf(const geometry_msgs::msg::TransformStamped& t) {
    const auto& q = t.transform.rotation;
    const auto& v = t.transform.translation;
    return tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(v.x, v.y, v.z));
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    const auto wall0 = std::chrono::steady_clock::now();
    tf2::Transform base_T_lidar = tf2::Transform::getIdentity();
    try {
      base_T_lidar = toTf(tf_buffer_->lookupTransform(base_frame_, msg->header.frame_id, tf2::TimePointZero));
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no %s->%s: %s", base_frame_.c_str(),
                           msg->header.frame_id.c_str(), e.what());
      return;
    }
    P_.lidar_height = lidar_height_override_ > 0 ? lidar_height_override_
                                                 : base_T_lidar.getOrigin().z() - P_.robot_ground_z;

    bool has_ring = false;
    for (const auto& f : msg->fields) has_ring |= (f.name == "ring");
    std::vector<rcd::Point> pts;
    pts.reserve(msg->width * msg->height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), iz(*msg, "z"), ii(*msg, "intensity");
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<uint16_t>> ir;
    if (has_ring) ir = std::make_unique<sensor_msgs::PointCloud2ConstIterator<uint16_t>>(*msg, "ring");
    for (; ix != ix.end(); ++ix, ++iy, ++iz, ++ii) {
      uint16_t ring = 0;
      if (ir) { ring = **ir; ++(*ir); }
      if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
      tf2::Vector3 p = base_T_lidar * tf2::Vector3(*ix, *iy, *iz);
      pts.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()), *ii, ring});
    }

    rcd::DetectorOutput out = rcd::detect(pts, P_);

    // static-reflector memory in odom (skipped, static_seconds = -1, if odom is not available)
    const double t = rclcpp::Time(msg->header.stamp).seconds();
    bool have_odom = false;
    tf2::Transform odom_T_base = tf2::Transform::getIdentity();
    try {
      odom_T_base = toTf(tf_buffer_->lookupTransform(odom_frame_, base_frame_, msg->header.stamp,
                                                     rclcpp::Duration::from_seconds(0.05)));
      have_odom = true;
    } catch (const tf2::TransformException&) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no %s->%s at scan stamp: static memory off",
                           odom_frame_.c_str(), base_frame_.c_str());
    }
    auto toOdom = [&](double x, double y) {
      tf2::Vector3 p = odom_T_base * tf2::Vector3(x, y, 0.0);
      return std::make_pair(p.x(), p.y());
    };
    std::vector<std::vector<std::pair<double, double>>> refl_odom(out.candidates.size());
    if (have_odom) {
      for (size_t i = 0; i < out.candidates.size(); ++i)
        for (int k : out.candidates[i].reflective_idx) refl_odom[i].push_back(toOdom(pts[k].x, pts[k].y));
    }

    OperatorCandidateArray arr;
    arr.header.stamp = msg->header.stamp;
    arr.header.frame_id = base_frame_;
    for (size_t i = 0; i < out.candidates.size(); ++i) {
      const auto& c = out.candidates[i];
      OperatorCandidate o;
      o.position.x = c.x; o.position.y = c.y; o.position.z = c.ground_z;
      o.range = c.range; o.height = c.height; o.bottom = c.bottom; o.width = c.width; o.depth = c.depth;
      o.n_points = c.n_points; o.n_reflective = c.n_reflective; o.n_reflective_rings = c.n_reflective_rings;
      o.reflective_fraction = c.reflective_fraction;
      for (const auto& b : c.bands) o.band_heights.push_back(b.height);
      o.max_intensity = c.max_intensity;
      o.geometry_score = c.geometry_score; o.reflective_score = c.reflective_score;
      o.flags = c.flags;
      o.static_seconds = !have_odom ? -1.0
                         : refl_odom[i].empty() ? 0.0
                                                : memory_.staticSeconds(t, refl_odom[i]);
      arr.candidates.push_back(o);
    }
    if (have_odom) {
      for (const auto& r : refl_odom) memory_.add(t, r);
      memory_.prune(t);
    }
    arr.processing_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall0).count();
    pub_->publish(arr);
    publishMarkers(arr);
  }

  void publishMarkers(const OperatorCandidateArray& arr) {
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clear);
    int id = 0;
    for (const auto& c : arr.candidates) {
      const bool person = c.flags & OperatorCandidate::FLAG_GEOMETRY_OK;
      const bool refl = c.flags & OperatorCandidate::FLAG_HAS_REFLECTOR;
      visualization_msgs::msg::Marker m;
      m.header = arr.header;
      m.ns = "candidates";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.pose.position.x = c.position.x; m.pose.position.y = c.position.y;
      m.pose.position.z = c.position.z + c.height / 2;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = std::max(0.3f, c.width);
      m.scale.z = std::max(0.1f, c.height);
      // green: person + reflector; yellow: person-shaped only; red: reflector on a non-person
      m.color.a = 0.5;
      if (person && refl) { m.color.g = 1.0; }
      else if (person) { m.color.r = 1.0; m.color.g = 1.0; m.color.a = 0.25; }
      else { m.color.r = 1.0; }
      ma.markers.push_back(m);
    }
    pub_markers_->publish(ma);
  }

  rcd::Params P_;
  rcd::StaticReflectorMemory memory_;
  std::string base_frame_, odom_frame_;
  double lidar_height_override_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<OperatorCandidateArray>::SharedPtr pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ReflectiveClusterDetector>());
  rclcpp::shutdown();
  return 0;
}
