#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"

using namespace std::chrono_literals;

class RobotChase : public rclcpp::Node
{
public:
  RobotChase()
  : Node("robot_chase")
  {
    // TF2 buffer + listener (starts collecting transforms immediately)
    tf_buffer_  = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Publisher — Rick's velocity commands
    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/rick/cmd_vel", 10);

    // Control loop at 10 Hz
    timer_ = this->create_wall_timer(100ms, std::bind(&RobotChase::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Robot Chase started — Rick will chase Morty");
  }

private:
  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;

    // Look up Morty's position in Rick's coordinate frame
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform(
        "rick/base_link", "morty/base_link", tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "TF lookup failed: %s", ex.what());
      vel_pub_->publish(cmd);  // zero twist — stay still
      return;
    }

    // ── Compute errors ──────────────────────────────────────────────────
    const double dx = t.transform.translation.x;
    const double dy = t.transform.translation.y;

    const double error_distance = std::sqrt(dx * dx + dy * dy);
    const double error_yaw      = std::atan2(dy, dx);

    // ── Proportional control ────────────────────────────────────────────
    // Linear: drive toward Morty, but decelerate and stop at safe_distance.
    // Subtracting safe_distance makes linear.x → 0 as Rick reaches the keep-out zone.
    const double effective_dist = std::max(0.0, error_distance - kSafeDistance);
    cmd.linear.x  = kp_distance_ * effective_dist;
    cmd.angular.z = kp_yaw_      * error_yaw;

    // Clamp for safety
    cmd.linear.x  = std::min(cmd.linear.x, kMaxLinear);
    cmd.angular.z = std::clamp(cmd.angular.z, -kMaxAngular, kMaxAngular);

    vel_pub_->publish(cmd);
  }

  // ── Tuning ──────────────────────────────────────────────────────────────
  static constexpr double kp_distance_  = 0.5;    // linear gain
  static constexpr double kp_yaw_       = 1.0;    // angular gain
  static constexpr double kSafeDistance  = 0.5;    // m — stop-chase radius
  static constexpr double kMaxLinear     = 1.0;    // m/s clamp
  static constexpr double kMaxAngular    = 2.0;    // rad/s clamp

  // ── ROS 2 handles ──────────────────────────────────────────────────────
  std::unique_ptr<tf2_ros::Buffer>               tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener>    tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::TimerBase::SharedPtr                   timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotChase>());
  rclcpp::shutdown();
  return 0;
}
