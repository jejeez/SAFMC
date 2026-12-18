#include <gtest/gtest.h>

#include "explore_manage/supervisor.h"

using explore_manage::Health;
using explore_manage::Mode;
using explore_manage::Supervisor;
using explore_manage::SupervisorParams;

namespace {
Health good(double t) {
  Health h;
  h.t = t; h.odom = true; h.map = true; h.camera_age = 0.05; h.z = 0.5;
  return h;
}

Supervisor exploring() {
  Supervisor s{SupervisorParams{}};
  s.start();
  for (double t = 0.0; t <= 3.0; t += 0.1) s.update(good(t));
  return s;
}
}  // namespace

TEST(Supervisor, WaitsForEveryInput) {
  Supervisor s{SupervisorParams{}};
  Health h = good(0);
  h.camera_age = 1e9;
  EXPECT_EQ(s.update(h), Mode::BOOT);
  EXPECT_EQ(s.update(good(0.1)), Mode::WAIT_HOVER);
}

TEST(Supervisor, NeedsStartAndAStableHoverAtFlightHeight) {
  Supervisor s{SupervisorParams{}};
  for (double t = 0.0; t <= 5.0; t += 0.1) s.update(good(t));
  EXPECT_EQ(s.mode(), Mode::WAIT_HOVER);                 // still, but not started
  s.start();
  EXPECT_EQ(s.update(good(5.1)), Mode::EXPLORE);

  Supervisor low{SupervisorParams{}};
  low.start();
  for (double t = 0.0; t <= 5.0; t += 0.1) {
    Health h = good(t);
    h.z = 0.0;                                           // on the ground
    low.update(h);
  }
  EXPECT_EQ(low.mode(), Mode::WAIT_HOVER);

  Supervisor moving{SupervisorParams{}};
  moving.start();
  for (int i = 0; i <= 50; ++i) {
    Health h = good(0.1 * i);
    h.speed = (i % 15 == 0) ? 0.3 : 0.0;                 // never still for 2 s
    moving.update(h);
  }
  EXPECT_EQ(moving.mode(), Mode::WAIT_HOVER);
}

TEST(Supervisor, HoldsWhenTheCameraStopsAndGoesOnWhenItReturns) {
  Supervisor s = exploring();
  ASSERT_EQ(s.mode(), Mode::EXPLORE);
  Health h = good(4);
  h.camera_age = 1.0;
  EXPECT_EQ(s.update(h), Mode::EXPLORE);
  h.camera_age = 2.5;
  EXPECT_EQ(s.update(h), Mode::HOLD);
  EXPECT_EQ(s.update(good(5)), Mode::EXPLORE);
}

TEST(Supervisor, FaultStaysUntilStop) {
  Supervisor s = exploring();
  Health h = good(4);
  h.map = false;
  EXPECT_EQ(s.update(h), Mode::FAULT);
  EXPECT_EQ(s.update(good(5)), Mode::FAULT);
  s.stop();
  EXPECT_EQ(s.mode(), Mode::BOOT);
  EXPECT_FALSE(s.startRequested());
}

TEST(Supervisor, StopNeedsANewStartAndANewStableHover) {
  Supervisor s = exploring();
  s.stop();
  EXPECT_EQ(s.mode(), Mode::WAIT_HOVER);
  for (double t = 4.0; t <= 8.0; t += 0.1) s.update(good(t));
  EXPECT_EQ(s.mode(), Mode::WAIT_HOVER);
  s.start();
  EXPECT_EQ(s.update(good(8.1)), Mode::EXPLORE);
}
