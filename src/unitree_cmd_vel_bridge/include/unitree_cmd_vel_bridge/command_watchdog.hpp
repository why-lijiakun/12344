#pragma once

namespace unitree_cmd_vel_bridge
{

struct VelocityCommand
{
  float vx{0.0F};
  float vy{0.0F};
  float vyaw{0.0F};
};

struct WatchdogOutput
{
  bool should_publish{false};
  bool entered_timeout{false};
  VelocityCommand command{};
};

class CommandWatchdog
{
public:
  explicit CommandWatchdog(int timeout_stop_publish_count)
  : timeout_stop_publish_count_(timeout_stop_publish_count)
  {
  }

  bool receiveCommand(const VelocityCommand &command)
  {
    const bool was_timed_out = timed_out_;
    current_command_ = command;
    have_command_ = true;
    timed_out_ = false;
    timeout_stop_remaining_ = 0;
    return was_timed_out;
  }

  WatchdogOutput tick(bool timeout)
  {
    WatchdogOutput output;
    if (!have_command_) {
      return output;
    }

    if (timeout) {
      if (!timed_out_) {
        timed_out_ = true;
        current_command_ = VelocityCommand{};
        timeout_stop_remaining_ = timeout_stop_publish_count_;
        output.entered_timeout = true;
      }

      if (timeout_stop_remaining_ > 0) {
        --timeout_stop_remaining_;
        output.should_publish = true;
        output.command = VelocityCommand{};
      }
      return output;
    }

    output.should_publish = true;
    output.command = current_command_;
    return output;
  }

private:
  VelocityCommand current_command_;
  bool have_command_{false};
  bool timed_out_{false};
  int timeout_stop_publish_count_{3};
  int timeout_stop_remaining_{0};
};

}  // namespace unitree_cmd_vel_bridge
