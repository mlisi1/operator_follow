// ROS 2 node around tracker.hpp. Publishes the operator pose and state; never any motion command.
#include <deque>
#include <map>
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "operator_follow_msgs/msg/candidate_colors.hpp"
#include "operator_follow_msgs/msg/follower_state.hpp"
#include "operator_follow_msgs/msg/operator_candidate_array.hpp"
#include "operator_follow_msgs/msg/hivis_person_array.hpp"
#include "operator_tracker/people.hpp"
#include "operator_tracker/tracker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
using operator_follow_msgs::msg::OperatorCandidate;
using operator_follow_msgs::msg::OperatorCandidateArray;
using operator_follow_msgs::msg::FollowerState;
using visualization_msgs::msg::Marker;

class OperatorTrackerNode : public rclcpp::Node {
 public:
  OperatorTrackerNode() : Node("operator_tracker") {
    opt::Params P;
    auto d = [&](const char* n, double& v) { v = declare_parameter(n, v); };
    auto i = [&](const char* n, int& v) { v = static_cast<int>(declare_parameter(n, v)); };
    d("accel_std", P.accel_std); d("meas_std", P.meas_std); d("gate_sigma", P.gate_sigma);
    d("gate_min", P.gate_min); d("gate_max", P.gate_max); d("max_speed", P.max_speed);
    d("merge_dist", P.merge_dist); d("track_forget", P.track_forget); d("max_range", P.max_range);
    d("static_age", P.static_age); d("static_radius", P.static_radius);
    d("static_reflector.age", P.static_reflector_age); d("static_reflector.move", P.static_reflector_move);
    d("zone.x_min", P.zone_x_min); d("zone.x_max", P.zone_x_max);
    d("zone.y_min", P.zone_y_min); d("zone.y_max", P.zone_y_max);
    d("lock.seconds", P.lock_seconds); d("lock.timeout", P.lock_timeout);
    i("lock.min_tape", P.lock_min_tape); d("lock.min_motion", P.lock_min_motion);
    P.lock_still_ok = declare_parameter("lock.still_ok", P.lock_still_ok); d("lock.still_h_min", P.lock_still_h_min); d("lock.still_h_max", P.lock_still_h_max);
    d("tape_timeout", P.tape_timeout); d("color_only_max", P.color_only_max); i("color_bad_scans", P.color_bad_scans); d("lost_stop", P.lost_stop); d("goal_max_unseen", P.goal_max_unseen); d("coast_after", P.coast_after); d("coast_tau", P.coast_tau); d("drop_lock", P.drop_lock);
    d("resume_seconds", P.resume_seconds); d("reacquire_radius", P.reacquire_radius);
    d("resume.min_x", P.resume_min_x); P.resume_by_color = declare_parameter("resume.by_color", P.resume_by_color); i("resume.color_mature_hits", P.color_mature_hits);
    d("height_tol", P.height_tol); d("ring_spacing", P.ring_spacing);
    i("height_bad_scans", P.height_bad_scans); d("input_timeout", P.input_timeout);
    d("pose_jump_speed", P.pose_jump_speed);
    imu_x_ = declare_parameter("imu_x", 0.222); imu_y_ = declare_parameter("imu_y", 0.026);
    ground_z_ = declare_parameter("robot_ground_z", -0.40);
    k_ = opt::Tracker(P);
    opt::PeopleParams Q;  // tracking of every hi-vis person (people.hpp)
    d("people.accel_std", Q.accel_std); d("people.meas_std", Q.meas_std); d("people.meas_per_m", Q.meas_per_m);
    d("people.gate_sigma", Q.gate_sigma); d("people.gate_min", Q.gate_min); d("people.gate_max", Q.gate_max);
    d("people.max_speed", Q.max_speed); d("people.max_range", Q.max_range); d("people.merge_dist", Q.merge_dist);
    d("people.gain", Q.gain); d("people.loss", Q.loss); d("people.cap", Q.cap);
    d("people.confirm", Q.confirm); d("people.unconfirm", Q.unconfirm); d("people.cue_timeout", Q.cue_timeout);
    i("people.min_tape", Q.min_tape); i("people.min_shape", Q.min_shape); d("people.min_motion", Q.min_motion);
    d("people.keep", Q.keep); d("people.keep_unconfirmed", Q.keep_unconfirmed);
    d("people.coast_after", Q.coast_after); d("people.coast_tau", Q.coast_tau); d("people.max_vel_var", Q.max_vel_var);
    d("people.fixture_cell", Q.fixture_cell); d("people.fixture_age", Q.fixture_age); i("people.fixture_hits", Q.fixture_hits);
    d("people.fixture_forget", Q.fixture_forget); Q.fixtures = declare_parameter("people.fixtures", Q.fixtures);
    people_ = opt::PeopleTracker(Q);
    pub_pose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("~/operator_pose", 10);
    // ground velocity of the operator (odom-frame track velocity rotated into base_link; not relative to the robot)
    pub_vel_ = create_publisher<geometry_msgs::msg::TwistStamped>("~/operator_velocity", 10);
    pub_state_ = create_publisher<FollowerState>("~/state", rclcpp::QoS(1).transient_local());
    pub_people_ = create_publisher<operator_follow_msgs::msg::HivisPersonArray>("~/people", 10);
    pub_mark_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", 10);
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        declare_parameter("odom_topic", "/glim_ros/odom"), 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto& q = m->pose.pose.orientation;
          const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
          const double c = std::cos(yaw), s = std::sin(yaw);
          const double t = rclcpp::Time(m->header.stamp).seconds();
          if (!od_.empty() && t <= od_.back().first) { if (t < od_.back().first - 1.0) { od_.clear(); q_.clear(); } else return; }
          // the imu_link offset applies only when the odometry tracks the IMU (/glim_ros/odom); none for base_link
          // (e.g. the new stack's /glim_ros/odometry/local)
          const bool base = m->child_frame_id == "base_link";
          const double ix = base ? 0.0 : imu_x_, iy = base ? 0.0 : imu_y_;
          od_.push_back({t, {m->pose.pose.position.x - c * ix + s * iy, m->pose.pose.position.y - s * ix - c * iy, yaw}});
          while (od_.size() > 100) od_.pop_front();
          drain();
        });
    sub_ = create_subscription<OperatorCandidateArray>(
        declare_parameter("candidates_topic", "/reflective_cluster_detector/candidates"), 20,
        [this](OperatorCandidateArray::ConstSharedPtr m) { q_.push_back(m); while (q_.size() > 20) q_.pop_front(); drain(); });
    use_color_ = declare_parameter("use_color", true);
    color_wait_ = declare_parameter("color_wait", 0.30);
    sub_color_ = create_subscription<operator_follow_msgs::msg::CandidateColors>(
        declare_parameter("colors_topic", "/hivis_color_detector/colors"), 20,
        [this](operator_follow_msgs::msg::CandidateColors::ConstSharedPtr m) {
          colors_[rclcpp::Time(m->header.stamp).nanoseconds()] = m;
          while (colors_.size() > 30) colors_.erase(colors_.begin());
          drain(); });
    // depth people (front and back D456): may keep a track alive, never add tape (see depth_person_detector)
    use_depth_ = declare_parameter("use_depth", true); depth_dt_ = declare_parameter("depth.max_dt", 0.10);
    depth_dedup_ = declare_parameter("depth.dedup_dist", 0.80);
    depth_need_color_ = declare_parameter("depth.require_color", true);
    const auto ct = declare_parameter("depth.candidates_topics", std::vector<std::string>{"/front_depth/candidates", "/back_depth/candidates"});
    const auto kt = declare_parameter("depth.colors_topics", std::vector<std::string>{"/front_depth/colors", "/back_depth/colors"});
    depth_.resize(std::min(ct.size(), kt.size()));
    for (size_t i = 0; i < depth_.size(); ++i) {
      depth_[i].sub = create_subscription<OperatorCandidateArray>(ct[i], 20, [this, i](OperatorCandidateArray::ConstSharedPtr m) {
        auto& q = depth_[i].q; q.push_back(m); while (q.size() > 20) q.pop_front(); });
      depth_[i].sub_col = create_subscription<operator_follow_msgs::msg::CandidateColors>(kt[i], 20,
        [this, i](operator_follow_msgs::msg::CandidateColors::ConstSharedPtr m) {
          auto& c = depth_[i].col; c[rclcpp::Time(m->header.stamp).nanoseconds()] = m; while (c.size() > 30) c.erase(c.begin()); });
    }
    srv_lock_ = create_service<std_srvs::srv::Trigger>("~/lock", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr r) {
      r->success = k_.requestLock(now().seconds());
      r->message = r->success ? "stand in the zone" : "only possible in IDLE"; publishState(); });
    srv_rel_ = create_service<std_srvs::srv::Trigger>("~/release", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr r) {
      k_.release(now().seconds(), "released by request"); r->success = true; publishState(); });
    timer_ = create_timer(std::chrono::milliseconds(100), [this] { drain(); k_.tick(now().seconds()); publishState(); });
  }

 private:
  bool poseAt(double t, opt::Pose2& p) const {
    for (size_t j = 0; j < od_.size(); ++j) {
      if (std::abs(od_[j].first - t) < 0.01) { p = od_[j].second; return true; }
      if (j && od_[j - 1].first <= t && t <= od_[j].first && od_[j].first - od_[j - 1].first < 0.3) {
        const auto &a = od_[j - 1], &b = od_[j];
        const double w = (t - a.first) / (b.first - a.first);
        const double dy = std::remainder(b.second.yaw - a.second.yaw, 2 * M_PI);
        p = {a.second.x + w * (b.second.x - a.second.x), a.second.y + w * (b.second.y - a.second.y), a.second.yaw + w * dy};
        return true;
      }
    }
    return false;
  }
  void drain() {
    while (!q_.empty()) {
      const double t = rclcpp::Time(q_.front()->header.stamp).seconds();
      opt::Pose2 p;
      if (!poseAt(t, p)) {
        if (!od_.empty() && od_.back().first > t) { q_.pop_front(); continue; }  // no pose will come for it
        return;
      }
      const auto ci = colors_.find(rclcpp::Time(q_.front()->header.stamp).nanoseconds());
      const bool have_color = use_color_ && ci != colors_.end() && ci->second->color.size() == q_.front()->candidates.size();
      if (use_color_ && !have_color && now().seconds() - t < color_wait_) return;  // wait a little for the colours
      auto m = q_.front(); q_.pop_front();
      std::vector<opt::Obs> v;
      const double c = std::cos(p.yaw), s = std::sin(p.yaw);
      for (const auto& o : m->candidates) {
        opt::Obs b;
        b.x = p.x + c * o.position.x - s * o.position.y; b.y = p.y + s * o.position.x + c * o.position.y;
        b.range = o.range; b.height = o.height;
        if (have_color) b.color = ci->second->color[&o - m->candidates.data()];
        b.geometry = o.flags & OperatorCandidate::FLAG_GEOMETRY_OK;
        b.tape = (o.flags & OperatorCandidate::FLAG_HAS_REFLECTOR) &&
                 !(o.flags & (OperatorCandidate::FLAG_SIGN_LIKE | OperatorCandidate::FLAG_CAR_LIKE));
        b.height_ok = !(o.flags & (OperatorCandidate::FLAG_TOP_TRUNCATED | OperatorCandidate::FLAG_BOTTOM_HIDDEN |
                                   OperatorCandidate::FLAG_FROM_DEPTH));
        v.push_back(b);
      }
      if (use_depth_) addDepth(t, p, v);
      k_.update(t, p, v);
      people_.update(t, v);
      robot_ = p;
      operator_follow_msgs::msg::HivisPersonArray pa; pa.header = m->header;
      for (const auto& q : people_.people()) {
        if (!q.status) continue;
        operator_follow_msgs::msg::HivisPerson h; h.id = q.id; h.status = q.status; h.color = q.color();
        toBase(q.x, q.y, h.position.x, h.position.y); h.position.z = ground_z_;
        h.velocity.x = c * q.vx + s * q.vy; h.velocity.y = -s * q.vx + c * q.vy;
        h.variance = q.p; h.age_unseen = t - q.t_seen; pa.people.push_back(h);
      }
      pub_people_->publish(pa);
      publishState();
      const auto* L = k_.locked();
      if (L && k_.goalValid(t)) {  // no pose while the operator is unseen: never chase a prediction
        geometry_msgs::msg::PoseWithCovarianceStamped o;
        o.header = m->header; o.pose.pose.orientation.w = 1;
        toBase(L->x, L->y, o.pose.pose.position.x, o.pose.pose.position.y);
        o.pose.pose.position.z = ground_z_;
        o.pose.covariance[0] = o.pose.covariance[7] = L->P[0][0];
        pub_pose_->publish(o);
        geometry_msgs::msg::TwistStamped w; w.header = m->header; w.header.frame_id = "base_link";
        const double cr = std::cos(robot_.yaw), sr = std::sin(robot_.yaw);
        w.twist.linear.x = cr * L->vx + sr * L->vy; w.twist.linear.y = -sr * L->vx + cr * L->vy;
        pub_vel_->publish(w);
      }
      markers(m->header);
    }
  }
  // Depth candidates of each camera nearest in time (within depth.max_dt), moved with the robot pose, without those
  // a lidar or an earlier depth candidate already explains (within depth.dedup_dist: same person, would give two
  // observations of one and a false AMBIGUOUS stop).
  void addDepth(double t, const opt::Pose2& p, std::vector<opt::Obs>& v) {
    for (auto& src : depth_) {
      OperatorCandidateArray::ConstSharedPtr best; double bd = depth_dt_;
      for (auto& r : src.q) { const double e = std::abs(rclcpp::Time(r->header.stamp).seconds() - t); if (e <= bd) { bd = e; best = r; } }
      if (!best) continue;
      opt::Pose2 q; if (!poseAt(rclcpp::Time(best->header.stamp).seconds(), q)) q = p;
      const auto ci = src.col.find(rclcpp::Time(best->header.stamp).nanoseconds());
      const bool col = ci != src.col.end() && ci->second->color.size() == best->candidates.size();
      const size_t n_before = v.size();
      for (size_t i = 0; i < best->candidates.size(); ++i) {
        const auto& o = best->candidates[i];
        if (!(o.flags & OperatorCandidate::FLAG_GEOMETRY_OK)) continue;
        opt::Obs b;
        b.x = q.x + std::cos(q.yaw) * o.position.x - std::sin(q.yaw) * o.position.y;
        b.y = q.y + std::sin(q.yaw) * o.position.x + std::cos(q.yaw) * o.position.y;
        bool dup = false;
        for (size_t j = 0; j < n_before; ++j) if (std::hypot(v[j].x - b.x, v[j].y - b.y) < depth_dedup_) dup = true;
        if (dup) continue;
        b.range = std::hypot(b.x - p.x, b.y - p.y); b.height = o.height; b.geometry = true; b.tape = false; b.height_ok = false;
        if (col) b.color = ci->second->color[i];
        if (depth_need_color_ && !b.color) continue;  // plain shapes: fences, vans, posts -> false stops
        v.push_back(b);
      }
    }
  }
  void toBase(double x, double y, double& bx, double& by) const {
    const double c = std::cos(robot_.yaw), s = std::sin(robot_.yaw), dx = x - robot_.x, dy = y - robot_.y;
    bx = c * dx + s * dy; by = -s * dx + c * dy;
  }
  void publishState() {
    for (; logged_ < k_.log.size(); ++logged_) {
      const auto& e = k_.log[logged_];
      RCLCPP_INFO(get_logger(), "[%.2f] %s -> %s: %s", e.t, opt::name(e.from), opt::name(e.to), e.reason.c_str());
    }
    FollowerState s;
    s.header.stamp = now(); s.header.frame_id = "base_link"; s.state = k_.state(); s.reason = k_.reason();
    s.since = rclcpp::Time(static_cast<int64_t>(k_.since() * 1e9));
    pub_state_->publish(s);
  }
  void markers(const std_msgs::msg::Header& h) {
    visualization_msgs::msg::MarkerArray a;
    auto mk = [&](const char* ns, int id, int type, float r, float g, float b, float al) {
      Marker m; m.header.frame_id = h.frame_id; m.ns = ns; m.id = id; m.type = type; m.pose.orientation.w = 1;
      m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = al; return m; };
    Marker clr; clr.action = Marker::DELETEALL; a.markers.push_back(clr);
    const auto s = k_.state();
    float r = .6f, g = .6f, b = .6f;
    if (s == opt::FOLLOWING) { r = 0; g = 1; b = 0; } else if (s == opt::LOCKING) { r = .2f; g = .6f; b = 1; }
    else if (s != opt::IDLE) { r = 1; g = .3f; b = 0; }
    for (const auto& q : people_.people()) {
      if (!q.status) continue;
      const int cl = q.color(); const bool sure = q.status == opt::CONFIRMED;
      auto m = mk("people", q.id, Marker::CYLINDER, 1.f, cl == 1 ? 1.f : .45f, cl ? 0.f : .9f, sure ? .65f : .2f);
      toBase(q.x, q.y, m.pose.position.x, m.pose.position.y);
      m.pose.position.z = ground_z_ + .9; m.scale.x = m.scale.y = .5; m.scale.z = 1.8; a.markers.push_back(m);
      auto l = mk("labels", q.id, Marker::TEXT_VIEW_FACING, 1, 1, 1, 1); l.pose = m.pose; l.pose.position.z = ground_z_ + 2.2; l.scale.z = .4;
      l.text = "#" + std::to_string(q.id) + (sure ? "" : " ?"); a.markers.push_back(l);
    }
    if (const auto* t = k_.locked()) {
      auto m = mk("operator", 0, Marker::CYLINDER, r, g, b, .7f);
      toBase(t->x, t->y, m.pose.position.x, m.pose.position.y);
      m.pose.position.z = ground_z_ + 1; m.scale.x = m.scale.y = .75; m.scale.z = 2; a.markers.push_back(m);
      if (s == opt::FOLLOWING) trail_.push_back({t->x, t->y});
      while (trail_.size() > 150) trail_.pop_front();
    }
    if (!k_.locked()) trail_.clear();
    auto tr = mk("trail", 0, Marker::LINE_STRIP, 0, 1, 0, .9f); tr.scale.x = .08;
    for (auto& q : trail_) { geometry_msgs::msg::Point p; toBase(q.first, q.second, p.x, p.y); p.z = ground_z_ + .05; tr.points.push_back(p); }
    if (tr.points.size() > 1) a.markers.push_back(tr);
    const auto& P = k_.params();
    if (s == opt::LOCKING || s == opt::IDLE) {
      auto z = mk("zone", 0, Marker::CUBE, .2f, .6f, 1, .25f);
      z.pose.position.x = (P.zone_x_min + P.zone_x_max) / 2; z.pose.position.y = (P.zone_y_min + P.zone_y_max) / 2;
      z.pose.position.z = ground_z_; z.scale.x = P.zone_x_max - P.zone_x_min; z.scale.y = P.zone_y_max - P.zone_y_min; z.scale.z = .03;
      a.markers.push_back(z);
    }
    auto tx = mk("state", 0, Marker::TEXT_VIEW_FACING, r, g, b, 1); tx.pose.position.z = 3; tx.scale.z = .7;
    tx.text = std::string(opt::name(s)) + "\n" + k_.reason(); a.markers.push_back(tx);
    pub_mark_->publish(a);
  }
  opt::Tracker k_;
  opt::PeopleTracker people_;
  rclcpp::Publisher<operator_follow_msgs::msg::HivisPersonArray>::SharedPtr pub_people_;
  opt::Pose2 robot_;
  std::deque<std::pair<double, opt::Pose2>> od_;
  std::deque<OperatorCandidateArray::ConstSharedPtr> q_;
  std::deque<std::pair<double, double>> trail_;
  std::map<int64_t, operator_follow_msgs::msg::CandidateColors::ConstSharedPtr> colors_;
  rclcpp::Subscription<operator_follow_msgs::msg::CandidateColors>::SharedPtr sub_color_;
  bool use_color_; double color_wait_;
  struct DepthSource {
    std::deque<OperatorCandidateArray::ConstSharedPtr> q;
    std::map<int64_t, operator_follow_msgs::msg::CandidateColors::ConstSharedPtr> col;
    rclcpp::Subscription<OperatorCandidateArray>::SharedPtr sub;
    rclcpp::Subscription<operator_follow_msgs::msg::CandidateColors>::SharedPtr sub_col;
  };
  bool use_depth_, depth_need_color_; double depth_dt_, depth_dedup_; std::vector<DepthSource> depth_;
  double imu_x_, imu_y_, ground_z_; size_t logged_ = 0;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_vel_;
  rclcpp::Publisher<FollowerState>::SharedPtr pub_state_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_mark_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<OperatorCandidateArray>::SharedPtr sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_lock_, srv_rel_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int c, char** v) { rclcpp::init(c, v); rclcpp::spin(std::make_shared<OperatorTrackerNode>()); rclcpp::shutdown(); }
