#include "unitree_nav_safety/types.hpp"

#include <cmath>

namespace unitree_nav_safety
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

}  // namespace

double normalizeAngle(double angle)
{
  if (angle > kPi || angle < -kPi) {
    angle = std::fmod(angle, kTwoPi);
    if (angle > kPi) {
      angle -= kTwoPi;
    } else if (angle < -kPi) {
      angle += kTwoPi;
    }
  }

  return angle;
}

}  // namespace unitree_nav_safety
