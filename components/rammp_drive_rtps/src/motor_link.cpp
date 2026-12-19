#include "rammp_drive_rtps/motor_link.hpp"

namespace rammp::drive {

using Reliability = espp::RtpsParticipant::Reliability;

MotorLink::MotorLink(espp::RtpsParticipant &participant, MotorMonitor &monitor, clock_fn now,
                     std::span<const rammp::AxisId> axes) {
  for (const rammp::AxisId id : axes) {
    const size_t i = static_cast<size_t>(id);
    if (i >= rammp::kAxisCount) {
      valid_ = false;
      continue;
    }
    const rammp::AxisSpec &axis = rammp::kAxes[i];
    Endpoints &e = axes_[i];
    e.command = std::make_unique<espp::Publisher<rammp::MotorCommand>>(
        participant, espp::Publisher<rammp::MotorCommand>::Config{
                         .topic = axis.command.name,
                         .type_name = axis.command.type,
                         .reliability = Reliability::BEST_EFFORT});
    e.state = std::make_unique<espp::Subscriber<rammp::MotorState>>(
        participant, espp::Subscriber<rammp::MotorState>::Config{
                         .topic = axis.state.name,
                         .type_name = axis.state.type,
                         .reliability = Reliability::BEST_EFFORT,
                         .on_message = [&monitor, now](const rammp::MotorState &s) {
                           monitor.update(s, now());
                         }});
    valid_ = valid_ && e.command->is_valid() && e.state->is_valid();
  }
}

bool MotorLink::publish(rammp::AxisId id, const rammp::MotorCommand &command) {
  const size_t i = static_cast<size_t>(id);
  if (i >= rammp::kAxisCount || !axes_[i].command) {
    return false;
  }
  return axes_[i].command->publish(command);
}

} // namespace rammp::drive
