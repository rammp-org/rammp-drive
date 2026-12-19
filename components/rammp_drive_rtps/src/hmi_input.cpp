#include "rammp_drive_rtps/hmi_input.hpp"

namespace rammp::drive {

using Reliability = espp::RtpsParticipant::Reliability;

HmiInput::HmiInput(espp::RtpsParticipant &participant, clock_fn now, const Config &config)
    : config_(config)
    , now_(std::move(now)) {
  // Best effort, as the MIB: a default (reliable) ROS 2 publisher matches it too.
  stick_sub_ = std::make_unique<espp::Subscriber<rammp::XYTwist>>(
      participant, espp::Subscriber<rammp::XYTwist>::Config{
                       .topic = rammp::kJoystickXYTwist.name,
                       .type_name = rammp::kJoystickXYTwist.type,
                       .reliability = Reliability::BEST_EFFORT,
                       .on_message = [this](const rammp::XYTwist &s) {
                         std::lock_guard<std::mutex> lk(mutex_);
                         stick_ = s;
                         stick_s_ = now_();
                       }});
  drive_command_sub_ = std::make_unique<espp::Subscriber<rammp::DriveCommand>>(
      participant, espp::Subscriber<rammp::DriveCommand>::Config{
                       .topic = rammp::kDriveCommand.name,
                       .type_name = rammp::kDriveCommand.type,
                       .reliability = Reliability::BEST_EFFORT,
                       .on_message = [this](const rammp::DriveCommand &c) {
                         std::lock_guard<std::mutex> lk(mutex_);
                         drive_command_ = c;
                         drive_command_new_ = true;
                       }});
  valid_ = stick_sub_->is_valid() && drive_command_sub_->is_valid();
}

std::optional<rammp::XYTwist> HmiInput::stick() const {
  std::lock_guard<std::mutex> lk(mutex_);
  if (!stick_ || now_() - stick_s_ > config_.stick_timeout_s) {
    return std::nullopt;
  }
  return stick_;
}

std::optional<rammp::DriveCommand> HmiInput::drive_command() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return drive_command_;
}

std::optional<rammp::DriveCommand> HmiInput::take_drive_command() {
  std::lock_guard<std::mutex> lk(mutex_);
  if (!drive_command_new_) {
    return std::nullopt;
  }
  drive_command_new_ = false;
  return drive_command_;
}

} // namespace rammp::drive
