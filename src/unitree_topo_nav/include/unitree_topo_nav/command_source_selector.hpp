#pragma once

#include <cstdint>
#include <string>

#include "unitree_topo_nav/segment_controller.hpp"

namespace unitree_topo_nav
{

enum class CommandSource
{
  kNone,
  kFallbackSegmentController,
};

struct CommandSelectionRequest
{
  std::uint64_t route_id{0U};
  std::uint32_t segment_index{0U};
  VelocityCommand fallback_command;
};

struct CommandSelection
{
  bool valid{false};
  CommandSource source{CommandSource::kNone};
  std::uint64_t route_id{0U};
  std::uint32_t segment_index{0U};
  VelocityCommand command;
  std::string reason;
};

class CommandSourceSelector
{
public:
  CommandSelection selectFallback(const CommandSelectionRequest & request) const;
};

}  // namespace unitree_topo_nav
