// One D456 aligned depth + colour -> OperatorCandidateArray (FLAG_FROM_DEPTH) + CandidateColors, same stamp.
// One instance per camera (node names front_depth, back_depth); defaults are the back camera.
// Logic in depth_person.hpp. Publishes detections only; never any motion command.
#include <zlib.h>
#include <chrono>
#include <cstring>
#include <deque>
#include <opencv2/imgcodecs.hpp>
#include "operator_follow_msgs/msg/candidate_colors.hpp"
#include "operator_follow_msgs/msg/operator_candidate_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "depth_person_detector/depth_person.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "hivis_color_detector/color_input.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
using operator_follow_msgs::msg::CandidateColors; using operator_follow_msgs::msg::OperatorCandidate;
using operator_follow_msgs::msg::OperatorCandidateArray; using sensor_msgs::msg::CompressedImage;

// The bags' ".../image_raw/zstd" topic: uint32 height, uint32 width, uint32 step, uint32 ?, '16UC1', then gzip.
static cv::Mat decodeBagDepth(const std::vector<uint8_t>& d) {
  size_t i = 0; while (i + 2 < d.size() && !(d[i] == 0x1f && d[i + 1] == 0x8b && d[i + 2] == 0x08)) ++i;
  if (i + 2 >= d.size() || i < 8) return {};
  uint32_t h, w; std::memcpy(&h, d.data(), 4); std::memcpy(&w, d.data() + 4, 4);
  if (h == 0 || w == 0 || h > 4096 || w > 4096) return {};
  cv::Mat z(int(h), int(w), CV_16UC1);
  z_stream s{}; if (inflateInit2(&s, 16 + MAX_WBITS) != Z_OK) return {};
  s.next_in = const_cast<Bytef*>(d.data() + i); s.avail_in = uInt(d.size() - i);
  s.next_out = z.data; s.avail_out = uInt(z.total() * 2);
  const int r = inflate(&s, Z_FINISH); inflateEnd(&s);
  return (r == Z_STREAM_END || s.avail_out == 0) ? z : cv::Mat();
}

class Node : public rclcpp::Node {
 public:
  Node() : rclcpp::Node("back_depth") {
    auto i = [&](const std::string& n, int& v) { v = static_cast<int>(declare_parameter(n, v)); };
    auto d = [&](const std::string& n, double& v) { v = declare_parameter(n, v); };
    i("step", P_.step); d("az_min", P_.az_min); d("az_max", P_.az_max); d("min_range", P_.min_range); d("max_range", P_.max_range);
    d("ground_z", P_.ground_z); d("ground_search", P_.ground_search); d("min_h", P_.min_h); d("max_h", P_.max_h);
    d("cell", P_.cell); i("min_points", P_.min_points); d("person_h_min", P_.person_h_min); d("person_h_max", P_.person_h_max);
    d("max_bottom", P_.max_bottom); d("width_min", P_.width_min); d("width_max", P_.width_max); d("depth_max", P_.depth_max);
    d("truncated_h_min", P_.truncated_h_min); d("torso_lo", P_.torso_lo); d("near_mask", P_.near_mask); i("near_grow", P_.near_grow); d("torso_hi", P_.torso_hi);
    auto& C = P_.color;
    i("yellow.h0", C.y_h0); i("yellow.h1", C.y_h1); i("yellow.s", C.y_s); i("yellow.v", C.y_v); d("yellow.min_area", C.min_area_yellow);
    i("orange.h0", C.o_h0); i("orange.h1", C.o_h1); i("orange.s", C.o_s); i("orange.v", C.o_v); d("orange.min_area", C.min_area_orange);
    cam_ = {-0.306, 0.073, 0.278, -1.0, 180, 0.8, 645.26, 644.35, 648.24, 373.17, -0.0552, 0.0654, -0.0003, 0.0006, -0.0207, 1280, 720};
    d("camera.tx", cam_.tx); d("camera.ty", cam_.ty); d("camera.tz", cam_.tz); d("camera.pitch_deg", cam_.pitch_deg);
    d("camera.yaw_deg", cam_.yaw_deg); d("camera.yaw_fix_deg", cam_.yaw_fix_deg);
    d("camera.k1", cam_.k1); d("camera.k2", cam_.k2); d("camera.k3", cam_.k3); d("camera.fx", cam_.fx); d("camera.fy", cam_.fy); d("camera.cx", cam_.cx); d("camera.cy", cam_.cy);
    period_ = declare_parameter("min_period", 0.09); max_dt_ = declare_parameter("max_image_dt", 0.05);
    wait_ = declare_parameter("max_wait", 0.15); frame_ = declare_parameter("frame_id", std::string("base_link"));
    pub_c_ = create_publisher<OperatorCandidateArray>("~/candidates", 10);
    pub_k_ = create_publisher<CandidateColors>("~/colors", 10);
    // optional obstacle cloud for Nav2's obstacle costmaps (standalone following); off by default
    obstacles_ = declare_parameter("obstacles.enabled", false);
    i("obstacles.step", O_.step); d("obstacles.min_range", O_.min_range); d("obstacles.max_range", O_.max_range);
    d("obstacles.min_h", O_.min_h); d("obstacles.max_h", O_.max_h);
    if (obstacles_) pub_o_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/obstacles", rclcpp::SensorDataQoS());
    const auto cfmt = declare_parameter("color_format", std::string("compressed"));  // compressed | raw (see color_input.hpp)
    sub_rgb_ = hcd::subscribeColor(this, declare_parameter("color_topic", std::string("/back_camera/camera/color/image_raw") + (cfmt == "raw" ? "" : "/compressed")),
      cfmt, [this](hcd::ColorImage m) { rgb_.push_back(std::move(m)); while (rgb_.size() > 15) rgb_.pop_front(); drain(); });
    const auto fmt = declare_parameter("depth_format", std::string("bag_gzip"));  // bag_gzip | raw
    if (fmt == "raw")
      sub_raw_ = create_subscription<sensor_msgs::msg::Image>(declare_parameter("depth_topic", std::string("/back_camera/camera/aligned_depth_to_color/image_raw")),
        rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Image::ConstSharedPtr m) {
          if (m->encoding != "16UC1" && m->encoding != "mono16") return;
          cv::Mat z(int(m->height), int(m->width), CV_16UC1, const_cast<uint8_t*>(m->data.data()), m->step);
          push(m->header, z.clone()); });
    else
      sub_bag_ = create_subscription<CompressedImage>(declare_parameter("depth_topic", std::string("/back_camera/camera/aligned_depth_to_color/image_raw/zstd")),
        rclcpp::SensorDataQoS(), [this](CompressedImage::ConstSharedPtr m) {
          const double t = sec(m->header.stamp);
          if (t - last_ < period_ && t >= last_) return;  // rate limit before the costly decode
          cv::Mat z = decodeBagDepth(m->data);
          if (z.empty()) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "depth decode failed"); return; }
          push(m->header, z); });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { drain(); });
  }

 private:
  struct Job { std_msgs::msg::Header h; cv::Mat z; std::chrono::steady_clock::time_point arrived; };
  static double sec(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }
  void push(const std_msgs::msg::Header& h, cv::Mat z) {
    const double t = sec(h.stamp);
    if (t - last_ < period_ && t >= last_) return;
    last_ = t; q_.push_back({h, z, std::chrono::steady_clock::now()}); while (q_.size() > 5) q_.pop_front(); drain();
  }
  void drain() {
    while (!q_.empty()) {
      const double t = sec(q_.front().h.stamp);
      const bool late = std::chrono::duration<double>(std::chrono::steady_clock::now() - q_.front().arrived).count() > wait_;
      if (!late && (rgb_.empty() || sec(rgb_.back().header.stamp) < t)) return;  // wait a little for the colour image
      auto j = q_.front(); q_.pop_front(); process(j);
    }
  }
  void process(const Job& j) {
    const auto w0 = std::chrono::steady_clock::now();
    const double t = sec(j.h.stamp);
    const hcd::ColorImage* b = nullptr; double bd = max_dt_;
    for (auto& m : rgb_) { const double e = std::abs(sec(m.header.stamp) - t); if (e <= bd) { bd = e; b = &m; } }
    cv::Mat im; if (b) im = hcd::decodeHalf(*b);
    hcd::Camera c = cam_; c.width = j.z.cols; c.height = j.z.rows;
    if (j.z.cols != cam_.width) { const double s = double(j.z.cols) / cam_.width; c.fx *= s; c.fy *= s; c.cx *= s; c.cy *= s; }
    double ground = P_.ground_z;
    const auto ks = dpd::detect(j.z, im, c, P_, &ground);
    if (obstacles_) publishObstacles(j.h, dpd::obstaclePoints(j.z, c, O_, ground));
    OperatorCandidateArray a; a.header = j.h; a.header.frame_id = frame_;
    CandidateColors k; k.header = a.header;
    for (const auto& q : ks) {
      OperatorCandidate o;
      o.position.x = q.x; o.position.y = q.y; o.position.z = q.ground; o.range = q.range; o.height = q.height; o.bottom = q.bottom;
      o.width = q.width; o.depth = q.depth; o.n_points = q.n; o.geometry_score = q.geometry;
      o.flags = OperatorCandidate::FLAG_FROM_DEPTH | (q.geometry ? OperatorCandidate::FLAG_GEOMETRY_OK : 0) |
                (q.top_truncated ? OperatorCandidate::FLAG_TOP_TRUNCATED : 0);
      a.candidates.push_back(o); k.color.push_back(q.color); k.area.push_back(q.color_area);
    }
    a.processing_ms = k.processing_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
    pub_c_->publish(a); pub_k_->publish(k);
  }
  void publishObstacles(const std_msgs::msg::Header& h, const std::vector<dpd::P3>& pts) {
    sensor_msgs::msg::PointCloud2 m; m.header = h; m.header.frame_id = frame_;
    sensor_msgs::PointCloud2Modifier mod(m); mod.setPointCloud2FieldsByString(1, "xyz"); mod.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> x(m, "x"), y(m, "y"), z(m, "z");
    for (const auto& p : pts) { *x = p.x; *y = p.y; *z = p.z; ++x; ++y; ++z; }
    pub_o_->publish(m);
  }
  dpd::Params P_; dpd::ObstacleParams O_; bool obstacles_ = false; hcd::Camera cam_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_o_; double period_, max_dt_, wait_, last_ = -1e9; std::string frame_;
  std::deque<hcd::ColorImage> rgb_; std::deque<Job> q_;
  rclcpp::Publisher<OperatorCandidateArray>::SharedPtr pub_c_; rclcpp::Publisher<CandidateColors>::SharedPtr pub_k_;
  rclcpp::SubscriptionBase::SharedPtr sub_rgb_; rclcpp::Subscription<CompressedImage>::SharedPtr sub_bag_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_raw_; rclcpp::TimerBase::SharedPtr timer_;
};
int main(int c, char** v) { rclcpp::init(c, v); rclcpp::spin(std::make_shared<Node>()); rclcpp::shutdown(); }
