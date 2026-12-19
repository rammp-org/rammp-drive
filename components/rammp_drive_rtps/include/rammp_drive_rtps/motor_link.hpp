#pragma once

#include <array>
#include <functional>
#include <memory>
#include <span>

#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"

#include "messages/motor_message.hpp"
#include "rammp_drive/motor_monitor.hpp"

namespace rammp::drive {

/**
 * @brief The MIB's side of the PACE RACER boards' topics, for some axes: a
 *        MotorCommand publisher each, and their MotorStates fed to a MotorMonitor.
 *
 * QoS as the MIB firmware: best effort both ways (the commands repeat at 20 Hz,
 * and a late state is worth less than the next one).
 */
class MotorLink {
public:
  /// @brief The caller's clock, seconds (the same one the MotorMonitor is asked with).
  using clock_fn = std::function<double()>;

  /**
   * @brief Register the endpoints. The participant must be started and outlive this.
   * @param participant The participant.
   * @param monitor Where the boards' states go; must outlive the participant's
   *        running (its readers keep the callbacks until it stops).
   * @param now The clock stamped on each state as it arrives.
   * @param axes The boards to talk to (e.g. DRIVE_LEFT and DRIVE_RIGHT).
   */
  MotorLink(espp::RtpsParticipant &participant, MotorMonitor &monitor, clock_fn now,
            std::span<const rammp::AxisId> axes);

  /// @brief Whether every endpoint registered.
  bool is_valid() const { return valid_; }

  /**
   * @brief Send a board its command.
   * @param id The board's axis (one this link was made for).
   * @param command The command.
   * @return False for an axis not on this link, or a failed send.
   */
  bool publish(rammp::AxisId id, const rammp::MotorCommand &command);

protected:
  struct Endpoints {
    std::unique_ptr<espp::Publisher<rammp::MotorCommand>> command;
    std::unique_ptr<espp::Subscriber<rammp::MotorState>> state;
  };
  std::array<Endpoints, rammp::kAxisCount> axes_{};
  bool valid_{true};
};

} // namespace rammp::drive
