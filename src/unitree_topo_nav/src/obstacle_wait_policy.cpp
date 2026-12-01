#include "unitree_topo_nav/obstacle_wait_policy.hpp"

namespace unitree_topo_nav
{

ObstacleWaitPolicy::ObstacleWaitPolicy(unsigned int max_wait_count)
: max_wait_count_(max_wait_count)
{
}

ObstacleDecision ObstacleWaitPolicy::update(bool obstacle_present)
{
  if (!obstacle_present) {
    wait_count_ = 0;
    return ObstacleDecision::kClear;
  }

  ++wait_count_;
  if (wait_count_ > max_wait_count_) {
    return ObstacleDecision::kFailed;
  }
  return ObstacleDecision::kWaiting;
}

unsigned int ObstacleWaitPolicy::waitCount() const
{
  return wait_count_;
}

}  // namespace unitree_topo_nav
