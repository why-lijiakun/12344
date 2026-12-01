#include "localizer/relocalization_request_state.hpp"

#include <limits>

namespace localizer
{

RelocalizationRequestSnapshot RelocalizationRequestState::submit(
  std::uint64_t map_generation)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  RelocalizationRequestSnapshot request;
  request.request_id = next_request_id_;
  request.map_generation = map_generation;
  current_ = request;
  if (next_request_id_ < std::numeric_limits<std::uint64_t>::max()) {
    ++next_request_id_;
  }
  return request;
}

std::optional<RelocalizationRequestSnapshot>
RelocalizationRequestState::snapshot() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return current_;
}

bool RelocalizationRequestState::isCurrent(
  std::uint64_t request_id) const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return current_ && current_->request_id == request_id;
}

bool RelocalizationRequestState::completeIfCurrent(std::uint64_t request_id)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!current_ || current_->request_id != request_id) {
    return false;
  }
  current_.reset();
  return true;
}

}  // namespace localizer
