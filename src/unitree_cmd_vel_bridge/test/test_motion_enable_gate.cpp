#include "unitree_cmd_vel_bridge/motion_enable_gate.hpp"

#include <gtest/gtest.h>

namespace
{

using unitree_cmd_vel_bridge::MotionEnableGate;

TEST(MotionEnableGate, DefaultsToEnabled)
{
  MotionEnableGate gate;

  EXPECT_TRUE(gate.enabled());
}

TEST(MotionEnableGate, EnablesAndDisables)
{
  MotionEnableGate gate(false);

  gate.setEnabled(true);
  EXPECT_TRUE(gate.enabled());

  gate.setEnabled(false);
  EXPECT_FALSE(gate.enabled());
}

TEST(MotionEnableGate, InitialEnabledStateIsSupportedForTerminalLaunch)
{
  MotionEnableGate gate(true);

  EXPECT_TRUE(gate.enabled());
}

}  // namespace
