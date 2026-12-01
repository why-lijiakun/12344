#pragma once

#include <cstdint>
#include <mutex>
#include <optional>

namespace localizer
{

struct RelocalizationRequestSnapshot
{
  std::uint64_t request_id{0U};
  std::uint64_t map_generation{0U};
};

class RelocalizationRequestState
{
public:
  RelocalizationRequestSnapshot submit(std::uint64_t map_generation);
  std::optional<RelocalizationRequestSnapshot> snapshot() const;
  bool isCurrent(std::uint64_t request_id) const;
  bool completeIfCurrent(std::uint64_t request_id);

private:
  mutable std::mutex mutex_;
  std::uint64_t next_request_id_{1U};
  std::optional<RelocalizationRequestSnapshot> current_;
};

}  // namespace localizer
