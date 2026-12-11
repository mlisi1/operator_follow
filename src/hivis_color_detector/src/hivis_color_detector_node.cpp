// Candidates + colour images (compressed or raw, see color_input.hpp) -> CandidateColors. Logic in color.hpp.
#include <chrono>
#include <deque>
#include <map>
#include <opencv2/imgcodecs.hpp>
#include "hivis_color_detector/color.hpp"
#include "hivis_color_detector/color_input.hpp"
#include "operator_follow_msgs/msg/candidate_colors.hpp"
#include "operator_follow_msgs/msg/operator_candidate_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
using operator_follow_msgs::msg::CandidateColors; using operator_follow_msgs::msg::OperatorCandidateArray;
using sensor_msgs::msg::CompressedImage;
class Node : public rclcpp::Node {
  struct Cam { hcd::Camera c; std::deque<hcd::ColorImage> im; rclcpp::SubscriptionBase::SharedPtr sub; };
 public:
  Node() : rclcpp::Node("hivis_color_detector") {
    auto i = [&](const char* n, int& v) { v = static_cast<int>(declare_parameter(n, v)); };
    auto d = [&](const std::string& n, double& v) { v = declare_parameter(n, v); };
    i("yellow.h0", P_.y_h0); i("yellow.h1", P_.y_h1); i("yellow.s", P_.y_s); i("yellow.v", P_.y_v); d("yellow.min_area", P_.min_area_yellow);
    i("orange.h0", P_.o_h0); i("orange.h1", P_.o_h1); i("orange.s", P_.o_s); i("orange.v", P_.o_v); d("orange.min_area", P_.min_area_orange);
    d("half_width", P_.half_width); d("z_min", P_.z_min); d("z_max", P_.z_max); d("share_dist", P_.share_dist); d("share_depth", P_.share_depth);
    d("max_range", P_.max_range); d("ground_z", P_.ground_z);
    max_dt_ = declare_parameter("max_image_dt", 0.06); wait_ = declare_parameter("max_wait", 0.15);
    hcd::Camera f{0.336, -0.045, 0.278, -3.3, 0, 1.2, 647.51, 646.58, 647.42, 361.89, -0.0555, 0.0651, 0.0002, 0.0013, -0.021, 1280, 720};
    hcd::Camera k{-0.306, 0.073, 0.278, -1.0, 180, 0.8, 645.26, 644.35, 648.24, 373.17, -0.0552, 0.0654, -0.0003, 0.0006, -0.0207, 1280, 720};
    const std::string fmt = declare_parameter("color_format", std::string("compressed"));  // compressed | raw
    int n = 0;
    for (auto* c : {&f, &k}) {
      const std::string name = n ? "back" : "front"; d(name + ".yaw_fix_deg", c->yaw_fix_deg); d(name + ".pitch_deg", c->pitch_deg);
      d(name + ".tx", c->tx); d(name + ".ty", c->ty); d(name + ".tz", c->tz);  // colour optical centre in base_link [m]
      cam_[n].c = *c;
      const std::string def = "/" + name + "_camera/camera/color/image_raw" + (fmt == "raw" ? "" : "/compressed");
      cam_[n].sub = hcd::subscribeColor(this, declare_parameter(name + ".topic", def), fmt,
        [this, n](hcd::ColorImage m) { auto& q = cam_[n].im; q.push_back(std::move(m)); while (q.size() > 15) q.pop_front(); drain(); });
      ++n;
    }
    pub_ = create_publisher<CandidateColors>("~/colors", 10);
    sub_ = create_subscription<OperatorCandidateArray>(declare_parameter("candidates_topic", "/reflective_cluster_detector/candidates"), 20,
      [this](OperatorCandidateArray::ConstSharedPtr m) { q_.push_back({m, std::chrono::steady_clock::now()}); drain(); });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { drain(); });
  }
 private:
  static double sec(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }
  void drain() {
    while (!q_.empty()) {
      const double t = sec(q_.front().first->header.stamp);
      bool ready = std::chrono::duration<double>(std::chrono::steady_clock::now() - q_.front().second).count() > wait_;
      if (!ready) { ready = true; for (auto& c : cam_) if (c.im.empty() || sec(c.im.back().header.stamp) < t) ready = false; }
      if (!ready) return;
      auto m = q_.front().first; q_.pop_front(); process(*m, t);
    }
  }
  void process(const OperatorCandidateArray& m, double t) {
    const auto w0 = std::chrono::steady_clock::now();
    std::vector<hcd::Cand> cs;
    for (auto& o : m.candidates) cs.push_back({o.position.x, o.position.y, (o.flags & 1) != 0});
    CandidateColors out; out.header = m.header; out.color.assign(cs.size(), 0); out.area.assign(cs.size(), 0);
    if (!cs.empty()) for (auto& c : cam_) {
      const hcd::ColorImage* b = nullptr; double bd = max_dt_;
      for (auto& i : c.im) { const double e = std::abs(sec(i.header.stamp) - t); if (e <= bd) { bd = e; b = &i; } }
      if (!b) continue;
      cv::Mat im = hcd::decodeHalf(*b);
      if (im.empty()) continue;
      std::vector<char> seen; auto r = hcd::classify(im, c.c, cs, P_, seen);
      for (size_t i = 0; i < cs.size(); ++i) if (seen[i] && r[i].color) { out.color[i] = r[i].color; out.area[i] = r[i].area; }
    }
    out.processing_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
    pub_->publish(out);
  }
  hcd::Params P_; Cam cam_[2]; double max_dt_, wait_;
  std::deque<std::pair<OperatorCandidateArray::ConstSharedPtr, std::chrono::steady_clock::time_point>> q_;
  rclcpp::Publisher<CandidateColors>::SharedPtr pub_; rclcpp::Subscription<OperatorCandidateArray>::SharedPtr sub_; rclcpp::TimerBase::SharedPtr timer_;
};
int main(int c, char** v) { rclcpp::init(c, v); rclcpp::spin(std::make_shared<Node>()); rclcpp::shutdown(); }
