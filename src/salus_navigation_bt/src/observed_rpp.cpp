// Copyright 2026 SALUS maintainers

// Expose controller evidence while preserving Nav2's command and recovery behavior.
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "salus_interfaces/msg/controller_path_event.hpp"

namespace salus_navigation_bt
{
class ObservedRpp
  : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
  using Event = salus_interfaces::msg::ControllerPathEvent;
  using Base = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    Base::configure(parent, std::move(name), std::move(tf), std::move(costmap));
    const auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("Controller node expired during evidence configuration");
    }
    clock_ = node->get_clock();
    publisher_ = node->create_publisher<Event>("/controller_server/path_events", rclcpp::QoS(10));
  }

  void activate() override
  {
    Base::activate();
    publisher_->on_activate();
  }

  void deactivate() override
  {
    publisher_->on_deactivate();
    Base::deactivate();
  }

  void cleanup() override
  {
    publisher_.reset();
    Base::cleanup();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    Base::setPlan(path);
    plan_event_.path_header = path.header;
    plan_event_.pose_count = static_cast<uint32_t>(path.poses.size());
    ++plan_event_.plan_sequence;
    last_preview_ns_ = 0;
    plan_event_.curvature = 0.;
    publish(Event::PLAN_RECEIVED);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal_checker) override
  {
    try {
      auto command = Base::computeVelocityCommands(pose, speed, goal_checker);
      const auto now_ns = clock_->now().nanoseconds();
      if (command.twist.linear.x > 0. && now_ns - last_preview_ns_ >= 200000000) {
        last_preview_ns_ = now_ns;
        plan_event_.curvature = command.twist.angular.z / command.twist.linear.x;
        publish(Event::COMMAND_PREVIEW);
      }
      return command;
    } catch (const nav2_core::PlannerException & error) {
      // Humble uses PlannerException for several failures, with no collision subtype.
      if (std::string_view(error.what()) ==
        "RegulatedPurePursuitController detected collision ahead!")
      {
        publish(Event::COLLISION_PREDICTED);
      }
      throw;
    }
  }

private:
  void publish(uint8_t kind)
  {
    plan_event_.stamp = clock_->now();
    plan_event_.kind = kind;
    publisher_->publish(plan_event_);
  }

  Event plan_event_;
  int64_t last_preview_ns_{0};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_lifecycle::LifecyclePublisher<Event>::SharedPtr publisher_;
};
}  // namespace salus_navigation_bt

PLUGINLIB_EXPORT_CLASS(salus_navigation_bt::ObservedRpp, nav2_core::Controller)
