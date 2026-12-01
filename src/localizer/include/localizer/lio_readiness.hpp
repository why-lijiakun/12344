#pragma once

#include <cstdint>
#include <string>

namespace localizer
{

struct LioReadinessConfig
{
  std::uint32_t minimum_consecutive_inputs{3U};
  double stale_timeout_sec{1.0};
};

struct LioReadinessStatus
{
  bool ready{false};
  bool initialized{false};
  std::uint32_t consecutive_valid_inputs{0U};
  std::uint32_t minimum_consecutive_inputs{0U};
  double input_age_sec{0.0};
  double stale_timeout_sec{0.0};
  std::string reason;
};

class LioReadinessTracker
{
public:
  explicit LioReadinessTracker(LioReadinessConfig config = {});

  void observe(
    std::uint64_t sequence,
    double source_stamp_sec,
    double steady_stamp_sec,
    bool valid,
    const std::string & invalid_reason = "");

  bool ready(double steady_now_sec) const;
  LioReadinessStatus status(double steady_now_sec) const;
  void reset();

private:
  LioReadinessConfig config_;
  bool initialized_{false};
  std::uint64_t last_sequence_{0U};
  double last_source_stamp_sec_{0.0};
  double last_steady_stamp_sec_{0.0};
  std::uint32_t consecutive_valid_inputs_{0U};
  std::string last_reject_reason_{"no synchronized cloud/odom input has been observed yet"};
};

}  // namespace localizer
