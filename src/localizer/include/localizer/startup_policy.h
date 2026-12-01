#pragma once

namespace localizer
{

  inline bool shouldRunAlignment(
    bool require_initial_pose,
    bool relocalize_requested,
    bool localize_success)
  {
    return !require_initial_pose || relocalize_requested || localize_success;
  }

  inline bool shouldPublishLocalizationTf(
    bool require_initial_pose,
    bool localize_success)
  {
    return !require_initial_pose || localize_success;
  }

  inline bool shouldPublishPreviewTf(
    bool require_initial_pose,
    bool publish_unlocalized_preview_tf,
    bool localize_success)
  {
    return require_initial_pose && publish_unlocalized_preview_tf && !localize_success;
  }

} // namespace localizer
