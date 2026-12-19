// hmi_stub: publish the HMI joystick's drive topics (DriveCommand and XYTwist) as
// the joystick does, from the command line: for scripted tests of drive_node or
// the MIB.
//
//   hmi_stub [--domain 46] [--enable] [--profile normal] [--stick X,Y] [--for S]
//
// --stick x,y: x +right, y +forward, -1..1. Repeat "--stick X,Y --for S" pairs
// for a sequence; the drive request is sent at 5 Hz, the stick at 30 Hz.

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"

#include "messages/joystick_message.hpp"

namespace {
std::atomic<bool> g_quit{false};
extern "C" void on_signal(int) { g_quit = true; }

struct Segment {
  float x{0.0f};
  float y{0.0f};
  double seconds{1.0};
};
} // namespace

int main(int argc, char **argv) {
  int domain = 46;
  std::string interface_address;
  rammp::DriveCommand drive{rammp::DriveRequest::DISABLE, rammp::DriveProfile::NORMAL, false};
  std::vector<Segment> segments;
  Segment pending{};
  bool have_stick = false;
  for (int i = 1; i < argc; i++) {
    const std::string_view a = argv[i];
    const bool has_value = i + 1 < argc;
    if (a == "--domain" && has_value) {
      domain = std::atoi(argv[++i]);
    } else if (a == "--interface" && has_value) {
      interface_address = argv[++i];
    } else if (a == "--enable") {
      drive.request = rammp::DriveRequest::ENABLE;
    } else if (a == "--profile" && has_value) {
      const std::string_view p = argv[++i];
      drive.profile = p == "low"    ? rammp::DriveProfile::LOW
                      : p == "high" ? rammp::DriveProfile::HIGH
                                    : rammp::DriveProfile::NORMAL;
    } else if (a == "--stick" && has_value) {
      char *end = nullptr;
      const char *text = argv[++i];
      pending.x = std::strtof(text, &end);
      if (end == text || *end != ',') {
        std::fprintf(stderr, "--stick X,Y\n");
        return 2;
      }
      const char *second = end + 1;
      pending.y = std::strtof(second, &end);
      if (end == second || *end != '\0') {
        std::fprintf(stderr, "--stick X,Y\n");
        return 2;
      }
      have_stick = true;
    } else if (a == "--for" && has_value) {
      pending.seconds = std::atof(argv[++i]);
      segments.push_back(pending);
      pending = {};
      have_stick = false;
    } else {
      std::printf("usage: hmi_stub [--domain N] [--enable] [--profile low|normal|high] "
                  "[--stick X,Y --for S]...\n");
      return a == "-h" || a == "--help" ? 0 : 2;
    }
  }
  if (have_stick || segments.empty()) {
    segments.push_back(pending);
  }
  if (domain == 0) {
    std::fprintf(stderr, "domain 0 is the robots': not from a test stub\n");
    return 2;
  }
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  espp::RtpsParticipant participant(
      {.domain_id = domain, .interface_address = interface_address});
  if (!participant.start()) {
    std::fprintf(stderr, "RTPS participant failed to start\n");
    return 1;
  }
  using Reliability = espp::RtpsParticipant::Reliability;
  espp::Publisher<rammp::XYTwist> stick_pub(
      participant, {.topic = rammp::kJoystickXYTwist.name,
                    .type_name = rammp::kJoystickXYTwist.type,
                    .reliability = Reliability::BEST_EFFORT});
  espp::Publisher<rammp::DriveCommand> drive_pub(
      participant, {.topic = rammp::kDriveCommand.name,
                    .type_name = rammp::kDriveCommand.type,
                    .reliability = Reliability::BEST_EFFORT});
  if (!stick_pub.is_valid() || !drive_pub.is_valid()) {
    std::fprintf(stderr, "RTPS endpoints failed to register\n");
    participant.stop();
    return 1;
  }

  constexpr auto kPeriod = std::chrono::milliseconds(33);
  auto next = std::chrono::steady_clock::now();
  int tick = 0;
  for (const auto &s : segments) {
    std::printf("hmi_stub: %s, stick (%+.2f, %+.2f) for %.1f s\n",
                drive.request == rammp::DriveRequest::ENABLE ? "ENABLE" : "DISABLE", s.x, s.y,
                s.seconds);
    std::fflush(stdout);
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration_cast<
                         std::chrono::steady_clock::duration>(std::chrono::duration<double>(s.seconds));
    while (!g_quit && std::chrono::steady_clock::now() < end) {
      next += kPeriod;
      if (tick++ % 6 == 0) {
        drive_pub.publish(drive);
      }
      stick_pub.publish({s.x, s.y, 0.0f, rammp::Buttons::NONE});
      std::this_thread::sleep_until(next);
    }
  }
  participant.stop();
  return 0;
}
