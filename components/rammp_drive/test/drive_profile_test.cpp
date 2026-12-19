#include <doctest/doctest.h>

#include "rammp_drive/drive_profile.hpp"

using namespace rammp::drive;

TEST_CASE("a profile becomes a planner config the caller steps") {
  const auto c = to_planner_config(ChairProfiles::normal());
  CHECK(c.max_linear_velocity == doctest::Approx(0.75f));
  CHECK(c.max_angular_velocity == doctest::Approx(1.0f));
  CHECK(c.max_reverse_linear_velocity == doctest::Approx(0.4f));
  CHECK(c.max_centripetal_acceleration == doctest::Approx(0.5f));
  CHECK(c.driving_profile.max_linear_acceleration == doctest::Approx(0.3f));
  CHECK(c.driving_profile.max_linear_jerk == doctest::Approx(1.5f));
  CHECK(c.driving_profile.max_angular_jerk == doctest::Approx(5.0f));
  // stopping: trapezoidal, at the stopping accelerations
  CHECK(c.stopping_profile.max_linear_jerk == 0.0f);
  CHECK(c.stopping_profile.max_angular_jerk == 0.0f);
  CHECK(c.stopping_profile.max_linear_acceleration == doctest::Approx(0.6f));
  CHECK(c.stopping_profile.max_angular_acceleration == doctest::Approx(1.5f));
  CHECK_FALSE(c.auto_start);
  CHECK_FALSE(c.output_callback);
}

TEST_CASE("without stopping accelerations a profile stops at its driving ones") {
  const auto c = to_planner_config(ChairProfiles::high());
  CHECK(c.stopping_profile.max_linear_acceleration == doctest::Approx(2.0f));
  CHECK(c.stopping_profile.max_angular_acceleration == doctest::Approx(4.0f));
}

TEST_CASE("the MIB's profile values pick the chair's profiles") {
  CHECK(ChairProfiles::of(rammp::DriveProfile::LOW).max_linear_velocity_mps ==
        doctest::Approx(0.35f));
  CHECK(ChairProfiles::of(rammp::DriveProfile::NORMAL).max_linear_velocity_mps ==
        doctest::Approx(0.75f));
  CHECK(ChairProfiles::of(rammp::DriveProfile::HIGH).max_linear_velocity_mps ==
        doctest::Approx(1.0f));
  CHECK(ChairProfiles::of(static_cast<rammp::DriveProfile>(9)).max_linear_velocity_mps ==
        doctest::Approx(0.75f));
}
