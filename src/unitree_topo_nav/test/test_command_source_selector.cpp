#include <gtest/gtest.h>

#include <limits>

#include "unitree_topo_nav/command_source_selector.hpp"

namespace unitree_topo_nav
{
namespace
{

TEST(CommandSourceSelector, SelectsFallbackCommandWhenNoProposalIsPresent)
{
  CommandSourceSelector selector;
  CommandSelectionRequest request;
  request.route_id = 11U;
  request.segment_index = 2U;
  request.fallback_command.vx = 0.20;
  request.fallback_command.vy = 0.0;
  request.fallback_command.wz = 0.10;

  const auto selected = selector.selectFallback(request);

  EXPECT_TRUE(selected.valid);
  EXPECT_EQ(CommandSource::kFallbackSegmentController, selected.source);
  EXPECT_EQ(11U, selected.route_id);
  EXPECT_EQ(2U, selected.segment_index);
  EXPECT_DOUBLE_EQ(0.20, selected.command.vx);
  EXPECT_DOUBLE_EQ(0.0, selected.command.vy);
  EXPECT_DOUBLE_EQ(0.10, selected.command.wz);
  EXPECT_EQ("fallback_segment_controller", selected.reason);
}

TEST(CommandSourceSelector, RejectsInvalidRouteOrSegmentIdentity)
{
  CommandSourceSelector selector;
  CommandSelectionRequest request;
  request.route_id = 0U;
  request.segment_index = 2U;

  auto selected = selector.selectFallback(request);
  EXPECT_FALSE(selected.valid);
  EXPECT_EQ(CommandSource::kNone, selected.source);
  EXPECT_EQ("invalid_route_context", selected.reason);

  request.route_id = 4U;
  request.segment_index = 0U;
  selected = selector.selectFallback(request);
  EXPECT_FALSE(selected.valid);
  EXPECT_EQ(CommandSource::kNone, selected.source);
  EXPECT_EQ("invalid_route_context", selected.reason);
}

TEST(CommandSourceSelector, RejectsInvalidFallbackCommand)
{
  CommandSourceSelector selector;
  CommandSelectionRequest request;
  request.route_id = 3U;
  request.segment_index = 1U;
  request.fallback_command.vx = std::numeric_limits<double>::quiet_NaN();

  const auto selected = selector.selectFallback(request);

  EXPECT_FALSE(selected.valid);
  EXPECT_EQ(CommandSource::kNone, selected.source);
  EXPECT_EQ("invalid_fallback_command", selected.reason);
}

}  // namespace
}  // namespace unitree_topo_nav
