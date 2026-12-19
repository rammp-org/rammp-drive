#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <optional>

#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"

#include "messages/joystick_message.hpp"

namespace rammp::drive {

/**
 * @brief The HMI joystick's drive input over RTPS, as the MIB takes it: the stick
 *        (XYTwist) and the drive request (DriveCommand).
 *
 * Each is kept with the time it arrived, so a stick that stops arriving (the
 * joystick lost, its link down) reads as centred after a timeout instead of
 * holding its last deflection.
 */
class HmiInput {
public:
  /// @brief The caller's clock, seconds.
  using clock_fn = std::function<double()>;

  /// @brief Configuration.
  struct Config {
    /// A stick not heard from for this long is gone. The HMI sends one every 33 ms;
    /// 0.7 s is the MIB's joystick_timeout, long enough to ride out the pauses a
    /// ROS 2 participant leaving the network causes (MIBconfig.hpp).
    double stick_timeout_s{0.7};
  };

  /**
   * @brief Register the subscribers. The participant must be started, and stopped
   *        before this is destroyed (its readers keep the callbacks until then).
   */
  HmiInput(espp::RtpsParticipant &participant, clock_fn now, const Config &config);

  /// @brief Whether both subscribers registered.
  bool is_valid() const { return valid_; }

  /// @brief The stick, or nothing if it is older than the timeout (or never came).
  std::optional<rammp::XYTwist> stick() const;

  /// @brief The latest drive request, if any has come.
  std::optional<rammp::DriveCommand> drive_command() const;

  /**
   * @brief A drive request that arrived since the last call, clearing it: the
   *        joystick resends its request, but a change is what the caller acts on.
   */
  std::optional<rammp::DriveCommand> take_drive_command();

protected:
  Config config_;
  clock_fn now_;
  mutable std::mutex mutex_;
  std::optional<rammp::XYTwist> stick_;
  double stick_s_{0.0};
  std::optional<rammp::DriveCommand> drive_command_;
  bool drive_command_new_{false};
  std::unique_ptr<espp::Subscriber<rammp::XYTwist>> stick_sub_;
  std::unique_ptr<espp::Subscriber<rammp::DriveCommand>> drive_command_sub_;
  bool valid_{false};
};

} // namespace rammp::drive
