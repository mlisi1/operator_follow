// follow_goal_updater_node: turns the locked operator into a Nav2 goal (M4). Replay / simulation only.
//
// Modes (parameter `mode`): standalone (default) follows the operator on the straight line, with obstacle avoidance
// left to Nav2's obstacle costmaps; corridor puts the goal on curb_test's corridor and follows curb_test's reference
// side (its canonical /road_edge/reference_side topic). The two packages stay separate nodes: any balance between them is made higher up.
//
// In:  operator_tracker ~/state, ~/operator_pose, ~/operator_velocity (base_link); corridor mode only: the road edges
//      of curb_test's edge tracker (robot frame) and its reference side; a Nav2 costmap (nav_msgs/OccupancyGrid) for lethal / unknown cells;
//      cmd_vel_in (Nav2's controller output).
// Out: goal_update (PoseStamped, global frame) for the follow-point behavior tree, speed_limit (nav2 SpeedLimit),
//      ~/markers, ~/status, and cmd_vel_gated: the controller command after the hard gate (zero unless FOLLOWING,
//      speed <= operator + margin, never closing below the standoff). The gate also publishes zero by itself (watchdog,
//      cmd_rate) while its input is older than cmd_in_timeout or the state is not FOLLOWING, at once when the state
//      leaves FOLLOWING, and before shutdown: a base without a command timeout never keeps a stale nonzero command. The gated output is a relative topic that
//      nothing on the robot listens to by default: this package never drives the real robot.
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include "follow_goal_updater/follow_goal.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "operator_follow_msgs/msg/follower_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"
#ifdef HAVE_ROAD_EDGE_MSGS
#include "road_edge_msgs/msg/road_edges.hpp"
#endif

using operator_follow_msgs::msg::FollowerState;

class FollowGoalUpdater : public rclcpp::Node {
 public:
  FollowGoalUpdater() : Node("follow_goal_updater") {
    auto d = [this](const std::string& n, double v) { return declare_parameter<double>(n, v); };
    P_.follow_dist = d("follow_dist", P_.follow_dist); P_.standoff = d("standoff", P_.standoff);
    P_.edge_offset = d("edge_offset", P_.edge_offset); P_.min_edge_conf = d("min_edge_conf", P_.min_edge_conf);
    P_.corridor_back = d("corridor.back", P_.corridor_back); P_.corridor_ahead = d("corridor.ahead", P_.corridor_ahead);
    P_.corridor_step = d("corridor.step", P_.corridor_step); P_.hold_band = d("hold_band", P_.hold_band);
    P_.safe_step = d("safe_step", P_.safe_step); P_.unknown_unsafe = declare_parameter<bool>("unknown_unsafe", P_.unknown_unsafe);
    P_.speed_margin = d("speed.margin", P_.speed_margin); P_.max_speed = d("speed.max", P_.max_speed);
    P_.min_speed = d("speed.min", P_.min_speed); P_.gate_lookahead = d("gate.lookahead", P_.gate_lookahead);
    const auto mode = declare_parameter<std::string>("mode", "standalone");
    if (mode != "standalone" && mode != "corridor") throw std::invalid_argument("mode must be 'standalone' or 'corridor', got '" + mode + "'");
    P_.use_corridor = mode == "corridor";
    // operator behind the robot: turn toward them or hold; the user chooses, the default depends on the mode
    auto behind = declare_parameter<std::string>("operator_behind", "");
    if (behind.empty()) behind = P_.use_corridor ? "hold" : "turn";
    if (behind != "turn" && behind != "hold") throw std::invalid_argument("operator_behind must be 'turn', 'hold' or empty, got '" + behind + "'");
    P_.turn_to_operator = behind == "turn";
    side_ = declare_parameter<std::string>("reference_side", "right");
    global_frame_ = declare_parameter<std::string>("global_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    op_timeout_ = d("operator_timeout", 0.5); edge_timeout_ = d("edge_timeout", 0.6);
    lethal_min_ = declare_parameter<int>("costmap.lethal_min", 99);
    border_ = d("costmap.border_margin", 1.0);
    stamped_ = declare_parameter<bool>("cmd_vel_stamped", true);                    // input type (Nav2 controller)
    out_stamped_ = declare_parameter<bool>("cmd_vel_out_stamped", stamped_);        // output type (e.g. false: a base taking Twist)
    in_timeout_ = d("cmd_in_timeout", 0.25);
    const double cmd_rate = d("cmd_rate", 20.0);
    const double rate = d("rate", 5.0);
    const std::string tr = declare_parameter<std::string>("tracker_ns", "/operator_tracker");

    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    pub_goal_ = create_publisher<geometry_msgs::msg::PoseStamped>("goal_update", 10);
    pub_lim_ = create_publisher<nav2_msgs::msg::SpeedLimit>("speed_limit", 10);
    pub_mark_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", 10);
    pub_status_ = create_publisher<std_msgs::msg::String>("~/status", 10);
    sub_state_ = create_subscription<FollowerState>(tr + "/state", rclcpp::QoS(1).transient_local(),
        [this](FollowerState::ConstSharedPtr m) {
          const bool was = following(); state_ = m->state;
          if (was && !following()) { RCLCPP_INFO(get_logger(), "left FOLLOWING: zero command"); publishCmd(0, 0); } });
    sub_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(tr + "/operator_pose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) { op_ = m; });
    sub_vel_ = create_subscription<geometry_msgs::msg::TwistStamped>(tr + "/operator_velocity", 10,
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) { op_speed_ = std::hypot(m->twist.linear.x, m->twist.linear.y); });
    // curb_test owns the reference side: follow its canonical topic (same QoS), never set it here
    const auto side_topic = declare_parameter<std::string>("reference_side_topic", "/road_edge/reference_side");
    if (P_.use_corridor)
      sub_side_ = create_subscription<std_msgs::msg::String>(side_topic, rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr m) {
        if (m->data == "left" || m->data == "right") { if (m->data != side_) RCLCPP_INFO(get_logger(), "reference side: %s", m->data.c_str()); side_ = m->data; }
        else RCLCPP_WARN(get_logger(), "reference_side must be 'left' or 'right', got '%s'", m->data.c_str()); });
    sub_cost_ = create_subscription<nav_msgs::msg::OccupancyGrid>(declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap"),
        rclcpp::QoS(1).transient_local(), [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { cost_ = m; });
    const auto edges_topic = declare_parameter<std::string>("edges_topic", "/edge_tracker/edges");
#ifdef HAVE_ROAD_EDGE_MSGS
    if (P_.use_corridor)
      sub_edges_ = create_subscription<road_edge_msgs::msg::RoadEdges>(edges_topic, 10,
          [this](road_edge_msgs::msg::RoadEdges::ConstSharedPtr m) { edges_ = m; });
#else
    if (P_.use_corridor) RCLCPP_WARN(get_logger(), "built without road_edge_msgs: no corridor, straight-line goals only");
#endif
    RCLCPP_INFO(get_logger(), "mode: %s, operator behind: %s", mode.c_str(), behind.c_str());
    if (out_stamped_) pub_cmd_s_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel_gated", 10);
    else pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_gated", 10);
    if (stamped_)
      sub_cmd_s_ = create_subscription<geometry_msgs::msg::TwistStamped>("cmd_vel_in", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
        onCmd(m->twist.linear.x, m->twist.angular.z); });
    else
      sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>("cmd_vel_in", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        onCmd(m->linear.x, m->angular.z); });
    RCLCPP_INFO(get_logger(), "cmd_vel_in %s -> cmd_vel_gated %s; zero after %.2f s without input", stamped_ ? "TwistStamped" : "Twist",
                out_stamped_ ? "TwistStamped" : "Twist", in_timeout_);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { tick(); });
    watchdog_ = create_wall_timer(std::chrono::duration<double>(1.0 / cmd_rate), [this] { watchdog(); });
  }

  // Zero command, published a few times so a reliable subscriber gets it even if one is lost. Called before shutdown.
  void stop() { for (int i = 0; i < 3; ++i) publishCmd(0, 0); }

 private:
  bool following() const { return state_ == FollowerState::FOLLOWING; }
  // |age|: a stamp from the future (clock mix-up, e.g. sim time without /clock) is not fresh either
  bool opFresh() const { return op_ && std::abs((now() - rclcpp::Time(op_->header.stamp)).seconds()) < op_timeout_; }
  fgu::P2 opPos() const { return {op_->pose.pose.position.x, op_->pose.pose.position.y}; }

  fgu::Edge edge() const {
    fgu::Edge e;
#ifdef HAVE_ROAD_EDGE_MSGS
    if (!P_.use_corridor || !edges_ || std::abs((now() - rclcpp::Time(edges_->header.stamp)).seconds()) > edge_timeout_) return e;
    const auto& r = side_ == "left" ? edges_->left : edges_->right;
    e.valid = r.valid; e.conf = r.confidence; e.a = r.a; e.b = r.b; e.c = r.c; e.side = side_ == "left" ? 0 : 1;
#endif
    return e;
  }

  // Robot-frame point -> costmap cell. Outside the map or no costmap: UNKNOWN.
  fgu::CostFn costFn() {
    if (!cost_) return [](double, double) { return fgu::UNKNOWN; };
    geometry_msgs::msg::TransformStamped T;
    try { T = tf_->lookupTransform(cost_->header.frame_id, base_frame_, tf2::TimePointZero); }
    catch (const tf2::TransformException&) { return [](double, double) { return fgu::UNKNOWN; }; }
    const auto& q = T.transform.rotation; const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    const double tx = T.transform.translation.x, ty = T.transform.translation.y, c = std::cos(yaw), s = std::sin(yaw);
    auto g = cost_; const int lm = lethal_min_; const int b = static_cast<int>(std::ceil(border_ / cost_->info.resolution));
    return [g, tx, ty, c, s, lm, b](double x, double y) {
      const double wx = tx + c * x - s * y, wy = ty + s * x + c * y, r = g->info.resolution;
      const int ix = static_cast<int>(std::floor((wx - g->info.origin.position.x) / r)), iy = static_cast<int>(std::floor((wy - g->info.origin.position.y) / r));
      // near the border counts as outside: the rolling costmap moves before Nav2 plans, and a goal outside its bounds
      // makes the planner abort the whole follow task
      if (ix < b || iy < b || ix >= static_cast<int>(g->info.width) - b || iy >= static_cast<int>(g->info.height) - b) return fgu::UNKNOWN;
      const int v = g->data[iy * g->info.width + ix];
      return v < 0 ? fgu::UNKNOWN : v >= lm ? fgu::UNSAFE : fgu::SAFE; };
  }

  void publishCmd(double vx, double wz) {
    if (out_stamped_) {
      geometry_msgs::msg::TwistStamped o; o.header.stamp = now(); o.header.frame_id = base_frame_;
      o.twist.linear.x = vx; o.twist.angular.z = wz; pub_cmd_s_->publish(o);
    } else {
      geometry_msgs::msg::Twist o; o.linear.x = vx; o.angular.z = wz; pub_cmd_->publish(o);
    }
  }

  void onCmd(double vx, double wz) {
    last_in_ = now(); have_in_ = true;
    const auto c = gateCmd(vx, wz);
    publishCmd(c.vx, c.wz);
  }

  // Zero while the controller is silent or the state is not FOLLOWING (the controller may stop publishing at any time).
  void watchdog() {
    const bool stale = !have_in_ || std::abs((now() - last_in_).seconds()) > in_timeout_;
    if (stale && following() && !last_stale_) RCLCPP_WARN(get_logger(), "no cmd_vel_in for %.2f s: zero command", in_timeout_);
    last_stale_ = stale;
    if (stale || !following()) publishCmd(0, 0);
  }

  fgu::Cmd gateCmd(double vx, double wz) {
    const bool fresh = opFresh();
    const auto c = fgu::gate(vx, wz, following(), fresh, goal_.hold, fresh ? opPos() : fgu::P2{0, 0}, goal_.speed_limit, P_);
    if (c.why != last_why_) { RCLCPP_INFO(get_logger(), "gate: %s", c.why.empty() ? "pass" : c.why.c_str()); last_why_ = c.why; }
    return c;
  }

  void tick() {
    std_msgs::msg::String st;
    if (!following() || !opFresh()) {
      goal_ = fgu::Goal(); goal_.reason = !following() ? "not FOLLOWING" : "operator pose not fresh";
    } else {
      goal_ = fgu::computeGoal(opPos(), op_speed_, edge(), costFn(), P_);
    }
    st.data = (goal_.hold ? "hold: " : "goal: ") + goal_.reason; pub_status_->publish(st);
    if (st.data != last_status_) { RCLCPP_INFO(get_logger(), "%s", st.data.c_str()); last_status_ = st.data; }
    nav2_msgs::msg::SpeedLimit lim; lim.header.stamp = now(); lim.header.frame_id = base_frame_;
    lim.percentage = false; lim.speed_limit = goal_.hold ? 0.01 : goal_.speed_limit;  // 0 means "no limit" in Nav2
    pub_lim_->publish(lim);
    if (goal_.hold) { markers(); return; }  // no new goal: the gate stops the base; Nav2 keeps the last goal
    geometry_msgs::msg::TransformStamped T;
    try { T = tf_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero); }
    catch (const tf2::TransformException& ex) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no TF: %s", ex.what()); return; }
    const auto& q = T.transform.rotation; const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    const double c = std::cos(yaw), s = std::sin(yaw);
    geometry_msgs::msg::PoseStamped p; p.header.stamp = now(); p.header.frame_id = global_frame_;
    p.pose.position.x = T.transform.translation.x + c * goal_.x - s * goal_.y;
    p.pose.position.y = T.transform.translation.y + s * goal_.x + c * goal_.y;
    p.pose.orientation.z = std::sin((yaw + goal_.yaw) / 2); p.pose.orientation.w = std::cos((yaw + goal_.yaw) / 2);
    pub_goal_->publish(p);
    markers();
  }

  void markers() {
    visualization_msgs::msg::MarkerArray a;
    visualization_msgs::msg::Marker m; m.header.frame_id = base_frame_; m.header.stamp = now(); m.ns = "follow_goal"; m.id = 0;
    m.type = visualization_msgs::msg::Marker::ARROW; m.action = goal_.hold ? 2 : 0;  // DELETE when holding
    m.pose.position.x = goal_.x; m.pose.position.y = goal_.y; m.pose.orientation.z = std::sin(goal_.yaw / 2); m.pose.orientation.w = std::cos(goal_.yaw / 2);
    m.scale.x = 0.8; m.scale.y = m.scale.z = 0.15; m.color.a = 1; m.color.g = 0.8; m.color.b = 1; a.markers.push_back(m);
    visualization_msgs::msg::Marker r = m; r.id = 1; r.type = visualization_msgs::msg::Marker::CYLINDER; r.action = opFresh() ? 0 : 2;
    if (opFresh()) { r.pose.position.x = opPos().x; r.pose.position.y = opPos().y; }
    r.pose.orientation.z = 0; r.pose.orientation.w = 1;
    r.scale.x = r.scale.y = 2 * P_.standoff; r.scale.z = 0.02; r.color.r = 1; r.color.g = 0.2; r.color.b = 0.2; r.color.a = 0.35; a.markers.push_back(r);
    const auto L = fgu::corridor(edge(), P_);
    visualization_msgs::msg::Marker l = m; l.id = 2; l.type = visualization_msgs::msg::Marker::LINE_STRIP; l.action = L.size() >= 2 ? 0 : 2;
    l.pose = geometry_msgs::msg::Pose(); l.pose.orientation.w = 1; l.scale.x = 0.05; l.color.r = 0.2; l.color.g = 1; l.color.b = 0.2;
    for (const auto& p : L) { geometry_msgs::msg::Point q; q.x = p.x; q.y = p.y; l.points.push_back(q); }
    a.markers.push_back(l);
    pub_mark_->publish(a);
  }

  fgu::Params P_; fgu::Goal goal_;
  std::string side_, global_frame_, base_frame_, last_why_ = "?", last_status_;
  double border_ = 1.0, op_timeout_, edge_timeout_, op_speed_ = 0; int lethal_min_; bool stamped_, out_stamped_, have_in_ = false, last_stale_ = true;
  double in_timeout_ = 0.25; rclcpp::Time last_in_{0, 0, RCL_ROS_TIME}; uint8_t state_ = FollowerState::IDLE;
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr op_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr cost_;
#ifdef HAVE_ROAD_EDGE_MSGS
  road_edge_msgs::msg::RoadEdges::ConstSharedPtr edges_;
  rclcpp::Subscription<road_edge_msgs::msg::RoadEdges>::SharedPtr sub_edges_;
#endif
  std::unique_ptr<tf2_ros::Buffer> tf_; std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_goal_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr pub_lim_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_mark_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_s_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Subscription<FollowerState>::SharedPtr sub_state_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_vel_, sub_cmd_s_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_side_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_cost_;
  rclcpp::TimerBase::SharedPtr timer_, watchdog_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FollowGoalUpdater>();
  // Ctrl-C / SIGTERM: a zero command goes out before the context shuts down
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback([node] { node->stop(); });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
