#include <gtest/gtest.h>
#include "legged_rl_controller/core/observation_history.hpp"
namespace legged::core
{
TEST(History, ResetAndWrap) {
  ObservationHistory h(1, 3);
  float x = 1;
  h.reset(&x);
  float dst[3];
  h.copy_oldest_to_newest(dst);
  EXPECT_FLOAT_EQ(dst[0], 1);
  for (x = 2; x <= 5; ++x) {
    h.push(&x);
  }
  h.copy_oldest_to_newest(dst);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(dst[i], 3 + i);
  }
  h.copy_frame(0, dst);
  EXPECT_FLOAT_EQ(dst[0], 5);
  EXPECT_THROW(h.copy_frame(3, dst), std::out_of_range);
}
}
