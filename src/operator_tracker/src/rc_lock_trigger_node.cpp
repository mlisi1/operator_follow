// RC switch (default SWD) -> /operator_tracker/lock. Subscribe-only on the base's topics.
// Positional switch: one lock request per flip away from the resting position; back to rest only re-arms.
// Built only when bunker_msgs is found (the jo-zotac image builds it from source).
//
// Validity of a reading (jo-zotac, bunker_ros2 baaa034): /bunker_rc_state comes from a 50 Hz wall timer,
// so it keeps arriving with old values when the RC is off or lost. Its header.stamp is the age of the
// latest CAN frame (any kind): it catches a dead CAN feed, not a frozen RC frame. A frozen frame makes no
// edges; RC loss latches ERROR_RC_SIGNAL_LOSS in /bunker_status, which we require clear and fresh.
#include <chrono>
#include <memory>
#include <string>

#include <bunker_msgs/msg/bunker_rc_state.hpp>
#include <bunker_msgs/msg/bunker_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "operator_tracker/rc_trigger.hpp"

using bunker_msgs::msg::BunkerRCState;
using bunker_msgs::msg::BunkerStatus;
using std_srvs::srv::Trigger;
using namespace operator_tracker;

class RcLockTrigger : public rclcpp::Node {
public:
  RcLockTrigger() : Node("rc_lock_trigger") {
    sw_ = declare_parameter<std::string>("switch", "swd");                 // swa | swb | swc | swd
    max_age_ = declare_parameter<double>("max_stamp_age", 0.5);           // CAN feed older than this: invalid [s]
    RcTriggerParams p;
    p.rest_value = declare_parameter<int>("rest_value", 0);               // resting position: 0 up, 1 middle, 2 down
    p.debounce = declare_parameter<double>("debounce", 0.3);
    trig_ = RcSwitchTrigger(p);
    if (sw_ == "swb") RCLCPP_WARN(get_logger(), "swb selects CAN/RC driving on the Bunker: do not use it for the lock");
    lock_ = create_client<Trigger>(declare_parameter<std::string>("lock_service", "/operator_tracker/lock"));
    status_sub_ = create_subscription<BunkerStatus>(
        declare_parameter<std::string>("status_topic", "/bunker_status"), 10,
        [this](BunkerStatus::ConstSharedPtr m) { status_ = m; status_rx_ = now(); });
    rc_sub_ = create_subscription<BunkerRCState>(
        declare_parameter<std::string>("rc_topic", "/bunker_rc_state"), 10,
        [this](BunkerRCState::ConstSharedPtr m) { rc_rx_ = now(); onRc(*m); });
    // No RC messages at all: say so (wrong topic, base driver down, bunker_msgs mismatch).
    watch_ = create_wall_timer(std::chrono::seconds(2), [this] {
      if ((now() - rc_rx_).seconds() > 2.0)
        RCLCPP_WARN(get_logger(), "no %s for 2 s: the switch can't lock", rc_sub_->get_topic_name());
    });
    RCLCPP_INFO(get_logger(), "RC lock trigger on %s: rest position %s; flip away from it = lock, back to rest = re-arm",
                sw_.c_str(), pos(p.rest_value));
  }

private:
  static const char* pos(int v) { return v == 0 ? "up" : v == 1 ? "middle" : v == 2 ? "down" : "?"; }

  int value(const BunkerRCState& m) const {
    if (sw_ == "swa") return m.swa;
    if (sw_ == "swb") return m.swb;
    if (sw_ == "swc") return m.swc;
    return m.swd;
  }

  void onRc(const BunkerRCState& m) {
    const rclcpp::Time t = now();
    std::string why;
    if ((t - rclcpp::Time(m.header.stamp, t.get_clock_type())).seconds() > max_age_) why = "CAN feed stale";
    else if (!status_ || (t - status_rx_).seconds() > max_age_) why = "no fresh /bunker_status";
    else if (status_->error_code & BunkerStatus::ERROR_RC_SIGNAL_LOSS) why = "RC signal loss";
    const bool valid = why.empty();
    if (int(valid) != last_valid_) {
      if (valid) RCLCPP_INFO(get_logger(), "RC reading valid: flips of %s now count", sw_.c_str());
      else RCLCPP_WARN(get_logger(), "RC reading invalid (%s): flips ignored", why.c_str());
      last_valid_ = valid;
    }
    const RcEvent e = trig_.update(t.seconds(), value(m), valid);
    if (trig_.changed())
      RCLCPP_INFO(get_logger(), "%s %s%s", sw_.c_str(), pos(trig_.stable()),
                  e == RcEvent::Lock ? ": lock request" : trig_.armed() ? ": at rest, armed" : ": away from rest, "
                                                                                              "flip back to rest to arm");
    if (e == RcEvent::Lock) call(lock_, "lock");
  }

  void call(const rclcpp::Client<Trigger>::SharedPtr& c, const char* what) {
    if (!c->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "%s flip: service %s not available", what, c->get_service_name());
      return;
    }
    RCLCPP_INFO(get_logger(), "%s flip -> %s", what, c->get_service_name());
    c->async_send_request(std::make_shared<Trigger::Request>(),
                          [this, what](rclcpp::Client<Trigger>::SharedFuture f) {
                            const auto r = f.get();
                            RCLCPP_INFO(get_logger(), "%s: %s (%s)", what, r->success ? "accepted" : "refused",
                                        r->message.c_str());
                          });
  }

  std::string sw_;
  double max_age_;
  RcSwitchTrigger trig_;
  int last_valid_ = -1;  // -1: nothing logged yet, so an invalid start is reported too
  BunkerStatus::ConstSharedPtr status_;
  rclcpp::Time status_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time rc_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Client<Trigger>::SharedPtr lock_;
  rclcpp::TimerBase::SharedPtr watch_;
  rclcpp::Subscription<BunkerStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<BunkerRCState>::SharedPtr rc_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RcLockTrigger>());
  rclcpp::shutdown();
  return 0;
}
