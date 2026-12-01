#include <gtest/gtest.h>

#include "localizer/relocalization_request_state.hpp"

TEST(RelocalizationRequestState, ObsoleteResultCannotClearNewerRequest)
{
  localizer::RelocalizationRequestState state;

  const auto first = state.submit(7U);
  const auto second = state.submit(7U);

  EXPECT_LT(first.request_id, second.request_id);
  EXPECT_FALSE(state.completeIfCurrent(first.request_id));

  const auto current = state.snapshot();
  ASSERT_TRUE(current.has_value());
  EXPECT_EQ(current->request_id, second.request_id);
  EXPECT_EQ(current->map_generation, 7U);
  EXPECT_TRUE(state.isCurrent(second.request_id));

  EXPECT_TRUE(state.completeIfCurrent(second.request_id));
  EXPECT_FALSE(state.snapshot().has_value());
}

TEST(RelocalizationRequestState, MapGenerationChangesDoNotObsoleteCurrentRequest)
{
  localizer::RelocalizationRequestState state;
  const auto request = state.submit(3U);

  EXPECT_TRUE(state.isCurrent(request.request_id));
  EXPECT_EQ(request.map_generation, 3U);
}
