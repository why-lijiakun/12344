#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/ros2_sport_client.h"  // Official Go2 sport API constants.
#include "g1/g1_loco_client.hpp"       // Official G1 loco API constants.
#include "geometry_msgs/msg/twist.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "unitree_api/msg/request.hpp"
#include "unitree_cmd_vel_bridge/command_watchdog.hpp"
#include "unitree_cmd_vel_bridge/motion_enable_gate.hpp"

using namespace std::chrono_literals;

namespace {

enum class RobotModel { kGo2, kG1, kA2 };

using unitree_cmd_vel_bridge::CommandWatchdog;
using unitree_cmd_vel_bridge::MotionEnableGate;
using unitree_cmd_vel_bridge::VelocityCommand;

std::string normalizeModelName(std::string model) {
  std::transform(model.begin(), model.end(), model.begin(),
                 [](unsigned char c) {
                   return static_cast<char>(std::tolower(c));
                 });
  return model;
}

RobotModel parseRobotModel(const std::string &model) {
  const auto normalized = normalizeModelName(model);
  if (normalized == "go2") {
    return RobotModel::kGo2;
  }
  if (normalized == "g1") {
    return RobotModel::kG1;
  }
  if (normalized == "a2") {
    return RobotModel::kA2;
  }
  throw std::invalid_argument("unsupported robot_model: " + model);
}

int64_t nextIdentityId() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

float clampAxis(float value, double max_abs_value) {
  if (max_abs_value <= 0.0) {
    return value;
  }
  const auto limit = static_cast<float>(std::fabs(max_abs_value));
  return std::clamp(value, -limit, limit);
}

}  // namespace

class CmdVelBridge : public rclcpp::Node {
 public:
  CmdVelBridge() : Node("unitree_cmd_vel_bridge") {
    declareParameters();
    loadParameters();
    motion_gate_.setEnabled(start_motion_enabled_);
    watchdog_ = std::make_unique<CommandWatchdog>(timeout_stop_publish_count_);

    request_publisher_ = this->create_publisher<unitree_api::msg::Request>(
        request_topic_, rclcpp::QoS(10));
    motion_enable_service_ = this->create_service<std_srvs::srv::SetBool>(
        motion_enable_service_name_,
        [this](
            const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
          setMotionEnabled(request, response);
        });

    last_msg_time_ = this->now();
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic_, 10,
        std::bind(&CmdVelBridge::cmdVelCallback, this, std::placeholders::_1));
    timer_ = this->create_wall_timer(
        std::chrono::duration<double>(timer_period_sec_),
        std::bind(&CmdVelBridge::timerCallback, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Unitree cmd_vel bridge started: robot_model=%s topic=%s motion_enabled=%s",
      robot_model_name_.c_str(), request_topic_.c_str(),
      motion_gate_.enabled() ? "true" : "false");
  }

  void publishStopBurst() {
    if (!send_stop_on_shutdown_) {
      return;
    }

    for (int i = 0; i < stop_publish_count_ && rclcpp::ok(); ++i) {
      sendVelocity(VelocityCommand{});
      rclcpp::sleep_for(20ms);
    }
  }

 private:
  void declareParameters() {
    this->declare_parameter("robot_model", "go2");
    this->declare_parameter("cmd_vel_topic", "/cmd_vel");
    this->declare_parameter("request_topic", "/api/sport/request");
    this->declare_parameter("motion_enable_service_name", "/cmd_vel_bridge/set_motion_enabled");
    this->declare_parameter("start_motion_enabled", true);
    this->declare_parameter("timer_period_sec", 0.05);
    this->declare_parameter("timeout_sec", 0.5);
    this->declare_parameter("send_stop_on_timeout", true);
    this->declare_parameter("timeout_stop_publish_count", 3);
    this->declare_parameter("send_stop_on_shutdown", true);
    this->declare_parameter("stop_publish_count", 3);
    this->declare_parameter("max_abs_vx", 0.0);
    this->declare_parameter("max_abs_vy", 0.0);
    this->declare_parameter("max_abs_vyaw", 0.0);
    this->declare_parameter("g1_velocity_duration_sec", 0.5);
  }

  void loadParameters() {
    robot_model_name_ = this->get_parameter("robot_model").as_string();
    robot_model_ = parseRobotModel(robot_model_name_);
    cmd_vel_topic_ = this->get_parameter("cmd_vel_topic").as_string();
    request_topic_ = this->get_parameter("request_topic").as_string();
    motion_enable_service_name_ =
        this->get_parameter("motion_enable_service_name").as_string();
    start_motion_enabled_ = this->get_parameter("start_motion_enabled").as_bool();
    timer_period_sec_ = this->get_parameter("timer_period_sec").as_double();
    timeout_sec_ = this->get_parameter("timeout_sec").as_double();
    send_stop_on_timeout_ =
        this->get_parameter("send_stop_on_timeout").as_bool();
    timeout_stop_publish_count_ = static_cast<int>(
        this->get_parameter("timeout_stop_publish_count").as_int());
    send_stop_on_shutdown_ =
        this->get_parameter("send_stop_on_shutdown").as_bool();
    stop_publish_count_ =
        static_cast<int>(this->get_parameter("stop_publish_count").as_int());
    max_abs_vx_ = this->get_parameter("max_abs_vx").as_double();
    max_abs_vy_ = this->get_parameter("max_abs_vy").as_double();
    max_abs_vyaw_ = this->get_parameter("max_abs_vyaw").as_double();
    g1_velocity_duration_sec_ =
        this->get_parameter("g1_velocity_duration_sec").as_double();

    if (timer_period_sec_ <= 0.0) {
      throw std::invalid_argument("timer_period_sec must be > 0");
    }
    if (timeout_sec_ <= 0.0) {
      throw std::invalid_argument("timeout_sec must be > 0");
    }
    if (stop_publish_count_ < 0) {
      throw std::invalid_argument("stop_publish_count must be >= 0");
    }
    if (timeout_stop_publish_count_ < 0) {
      throw std::invalid_argument("timeout_stop_publish_count must be >= 0");
    }
    if (g1_velocity_duration_sec_ <= 0.0) {
      throw std::invalid_argument("g1_velocity_duration_sec must be > 0");
    }
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!motion_gate_.enabled()) {
      return;
    }

    const VelocityCommand command{
        clampAxis(static_cast<float>(msg->linear.x), max_abs_vx_),
        clampAxis(static_cast<float>(msg->linear.y), max_abs_vy_),
        clampAxis(static_cast<float>(msg->angular.z), max_abs_vyaw_)};
    const bool revived = watchdog_->receiveCommand(command);
    last_msg_time_ = this->now();
    if (revived) {
      RCLCPP_INFO(this->get_logger(),
                  "cmd_vel resumed after watchdog timeout; publishing commands again");
    }
  }

  void timerCallback() {
    if (!motion_gate_.enabled()) {
      sendVelocity(VelocityCommand{});
      return;
    }

    const double elapsed_time = (this->now() - last_msg_time_).seconds();
    const bool timed_out = send_stop_on_timeout_ && elapsed_time > timeout_sec_;
    const auto output = watchdog_->tick(timed_out);

    if (output.entered_timeout) {
      if (timeout_stop_publish_count_ > 0) {
        RCLCPP_WARN(this->get_logger(),
                    "No cmd_vel for %.2fs, sending zero velocity burst and pausing until commands resume",
                    timeout_sec_);
      } else {
        RCLCPP_WARN(this->get_logger(),
                    "No cmd_vel for %.2fs, pausing until commands resume",
                    timeout_sec_);
      }
    }

    if (output.should_publish) {
      sendVelocity(output.command);
    }
  }

  void setMotionEnabled(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
    motion_gate_.setEnabled(request->data);
    if (!request->data) {
      for (int i = 0; i < stop_publish_count_ && rclcpp::ok(); ++i) {
        sendVelocity(VelocityCommand{});
        if (i + 1 < stop_publish_count_) {
          rclcpp::sleep_for(20ms);
        }
      }
    }
    response->success = true;
    response->message = request->data ?
      "motion output enabled" :
      "motion output disabled; zero velocity is being published";
    RCLCPP_WARN(
      this->get_logger(),
      "Bridge motion output changed to %s",
      request->data ? "enabled" : "disabled");
  }

  void sendVelocity(const VelocityCommand &command) {
    switch (robot_model_) {
      case RobotModel::kGo2:
        publishGo2Move(command);
        break;
      case RobotModel::kG1:
        publishG1Velocity(command);
        break;
      case RobotModel::kA2:
        publishGo2Move(command);
        break;
    }
  }

  void publishGo2Move(const VelocityCommand &command) {
    nlohmann::json parameter;
    parameter["x"] = command.vx;
    parameter["y"] = command.vy;
    parameter["z"] = command.vyaw;

    publishRequest(ROBOT_SPORT_API_ID_MOVE, parameter);
  }

  void publishG1Velocity(const VelocityCommand &command) {
    nlohmann::json parameter;
    parameter["velocity"] = std::vector<float>{command.vx, command.vy,
                                               command.vyaw};
    parameter["duration"] = g1_velocity_duration_sec_;

    publishRequest(ROBOT_API_ID_LOCO_SET_VELOCITY, parameter);
  }

  void publishRequest(int64_t api_id, const nlohmann::json &parameter) {
    unitree_api::msg::Request request;
    request.header.identity.id = nextIdentityId();
    request.header.identity.api_id = api_id;
    request.parameter = parameter.dump();
    request_publisher_->publish(request);
  }

  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr request_publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr motion_enable_service_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<CommandWatchdog> watchdog_;
  MotionEnableGate motion_gate_;
  rclcpp::Time last_msg_time_;

  std::string robot_model_name_;
  RobotModel robot_model_{RobotModel::kGo2};
  std::string cmd_vel_topic_;
  std::string request_topic_;
  std::string motion_enable_service_name_;
  bool start_motion_enabled_{true};
  double timer_period_sec_{0.05};
  double timeout_sec_{0.5};
  bool send_stop_on_timeout_{true};
  int timeout_stop_publish_count_{3};
  bool send_stop_on_shutdown_{true};
  int stop_publish_count_{3};
  double max_abs_vx_{0.0};
  double max_abs_vy_{0.0};
  double max_abs_vyaw_{0.0};
  double g1_velocity_duration_sec_{0.5};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CmdVelBridge>();
  rclcpp::spin(node);
  node->publishStopBurst();
  rclcpp::shutdown();
  return 0;
}
