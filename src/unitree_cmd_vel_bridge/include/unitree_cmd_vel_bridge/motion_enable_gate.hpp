#pragma once

#include <atomic>

namespace unitree_cmd_vel_bridge
{

class MotionEnableGate
{
public:
  explicit MotionEnableGate(bool enabled = true)
  : enabled_(enabled)
  {
  }

  void setEnabled(bool enabled)
  {
    enabled_.store(enabled, std::memory_order_release);
  }

  bool enabled() const
  {
    return enabled_.load(std::memory_order_acquire);
  }

private:
  std::atomic<bool> enabled_;
};

}  // namespace unitree_cmd_vel_bridge
