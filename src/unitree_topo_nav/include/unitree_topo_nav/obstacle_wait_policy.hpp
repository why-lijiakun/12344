#pragma once

namespace unitree_topo_nav
{

enum class ObstacleDecision
{
  kClear,
  kWaiting,
  kFailed,
};

class ObstacleWaitPolicy
{
 public:
  explicit ObstacleWaitPolicy(unsigned int max_wait_count);

  ObstacleDecision update(bool obstacle_present);
  unsigned int waitCount() const;

 private:
  unsigned int max_wait_count_{6};
  unsigned int wait_count_{0};
};

}  // namespace unitree_topo_nav
