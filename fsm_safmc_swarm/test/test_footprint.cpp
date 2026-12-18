#include <gtest/gtest.h>

#include "map_env/camera_footprint.h"

// The expected numbers are what Footprint.shrunk in scripts/core gives for the same wedge.
TEST(Footprint, ShrinksAsInPython) {
  const map_env::Footprint wedge{1.1, 1.7, 1.12, 0.83, 1.70, 1.31};
  const map_env::Footprint s = wedge.shrunk(20.0);
  const double want[] = {1.1316718427000252, 1.6683281572999746, 1.0291423393098813, 0.7650370943699099, 1.4931423393098813, 1.14903709436991};
  const double got[] = {s.near, s.far, s.near_left, s.near_right, s.far_left, s.far_right};
  for (int i = 0; i < 6; ++i) EXPECT_NEAR(got[i], want[i], 1e-12) << i;
  EXPECT_EQ(wedge.shrunk(0.0).near, wedge.near);
  EXPECT_THROW(wedge.shrunk(100.0), std::invalid_argument);
}
