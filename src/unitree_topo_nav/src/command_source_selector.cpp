#include "unitree_topo_nav/command_source_selector.hpp"

#include <cmath>

namespace unitree_topo_nav
{
namespace
{

bool finiteCommand(const VelocityCommand & command)
{
  return std::isfinite(command.vx) && std::isfinite(command.vy) && std::isfinite(command.wz);
}

}  // namespace

CommandSelection CommandSourceSelector::selectFallback(
  const CommandSelectionRequest & request) const
{
  CommandSelection selected;
  selected.route_id = request.route_id;
  selected.segment_index = request.segment_index;

  if (request.route_id == 0U || request.segment_index == 0U) {
    selected.reason = "invalid_route_context";
    return selected;
  }
  if (!finiteCommand(request.fallback_command)) {
    selected.reason = "invalid_fallback_command";
    return selected;
  }

  selected.valid = true;
  selected.source = CommandSource::kFallbackSegmentController;
  selected.command = request.fallback_command;
  selected.reason = "fallback_segment_controller";
  return selected;
}

}  // namespace unitree_topo_nav
