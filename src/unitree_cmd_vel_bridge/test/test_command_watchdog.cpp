#include "unitree_cmd_vel_bridge/command_watchdog.hpp"

#include <gtest/gtest.h>

namespace
{

using unitree_cmd_vel_bridge::CommandWatchdog;
using unitree_cmd_vel_bridge::VelocityCommand;

TEST(CommandWatchdog, StaysSilentBeforeFirstCommand)
{
  CommandWatchdog watchdog(2);

  const auto output = watchdog.tick(false);

  EXPECT_FALSE(output.should_publish);
  EXPECT_FALSE(output.entered_timeout);
}

TEST(CommandWatchdog, PublishesCommandUntilTimeout)
{
  CommandWatchdog watchdog(2);
  watchdog.receiveCommand(VelocityCommand{0.1F, 0.0F, 0.2F});

  const auto output = watchdog.tick(false);

  EXPECT_TRUE(output.should_publish);
  EXPECT_FALSE(output.entered_timeout);
  EXPECT_FLOAT_EQ(output.command.vx, 0.1F);
  EXPECT_FLOAT_EQ(output.command.vy, 0.0F);
  EXPECT_FLOAT_EQ(output.command.vyaw, 0.2F);
}

TEST(CommandWatchdog, SendsFiniteStopBurstThenPauses)
{
  CommandWatchdog watchdog(2);
  watchdog.receiveCommand(VelocityCommand{0.1F, 0.0F, 0.2F});

  const auto first_timeout = watchdog.tick(true);
  const auto second_timeout = watchdog.tick(true);
  const auto third_timeout = watchdog.tick(true);

  EXPECT_TRUE(first_timeout.entered_timeout);
  EXPECT_TRUE(first_timeout.should_publish);
  EXPECT_FLOAT_EQ(first_timeout.command.vx, 0.0F);
  EXPECT_FLOAT_EQ(first_timeout.command.vy, 0.0F);
  EXPECT_FLOAT_EQ(first_timeout.command.vyaw, 0.0F);

  EXPECT_FALSE(second_timeout.entered_timeout);
  EXPECT_TRUE(second_timeout.should_publish);
  EXPECT_FLOAT_EQ(second_timeout.command.vx, 0.0F);
  EXPECT_FLOAT_EQ(second_timeout.command.vy, 0.0F);
  EXPECT_FLOAT_EQ(second_timeout.command.vyaw, 0.0F);

  EXPECT_FALSE(third_timeout.entered_timeout);
  EXPECT_FALSE(third_timeout.should_publish);
}

TEST(CommandWatchdog, NewCommandRevivesAfterTimeout)
{
  CommandWatchdog watchdog(1);
  watchdog.receiveCommand(VelocityCommand{0.1F, 0.0F, 0.2F});
  watchdog.tick(true);
  watchdog.tick(true);

  const bool revived =
      watchdog.receiveCommand(VelocityCommand{0.2F, 0.0F, -0.1F});
  const auto output = watchdog.tick(false);

  EXPECT_TRUE(revived);
  EXPECT_TRUE(output.should_publish);
  EXPECT_FALSE(output.entered_timeout);
  EXPECT_FLOAT_EQ(output.command.vx, 0.2F);
  EXPECT_FLOAT_EQ(output.command.vy, 0.0F);
  EXPECT_FLOAT_EQ(output.command.vyaw, -0.1F);
}

TEST(CommandWatchdog, ZeroStopBurstCountPausesImmediately)
{
  CommandWatchdog watchdog(0);
  watchdog.receiveCommand(VelocityCommand{0.1F, 0.0F, 0.2F});

  const auto first_timeout = watchdog.tick(true);
  const auto second_timeout = watchdog.tick(true);

  EXPECT_TRUE(first_timeout.entered_timeout);
  EXPECT_FALSE(first_timeout.should_publish);
  EXPECT_FALSE(second_timeout.entered_timeout);
  EXPECT_FALSE(second_timeout.should_publish);
}

}  // namespace
