// fake_boards: RAMMP's two drive boards (PACE RACER, axes drive_left and drive_right),
// emulated on RTPS with simple wheels: a bench for drive_node or the MIB with no
// simulator and no chair. Each board runs pace_racer_sim's BoardEmulator (state
// machine, limits, 200 ms watchdog, faults) at 100 Hz and publishes its MotorState
// at 20 Hz; the base's pose is integrated from the wheels for the status line.
//
//   fake_boards [--domain 46] [--platform gen1|flatbot] [--interface ADDR]

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

#include "planar_odometry.hpp"
#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"

#include "messages/motor_message.hpp"
#include "pace_racer_sim/board_emulator.hpp"
#include "rammp_drive/platform.hpp"

namespace {

std::atomic<bool> g_quit{false};
extern "C" void on_signal(int) { g_quit = true; }

const char *state_name(rammp::BoardState s) {
  switch (s) {
  case rammp::BoardState::DISARMED:
    return "DISARMED";
  case rammp::BoardState::ARMED:
    return "ARMED";
  case rammp::BoardState::SAFE_STOPPING:
    return "SAFE_STOPPING";
  case rammp::BoardState::HOLDING:
    return "HOLDING";
  case rammp::BoardState::FAULT:
    return "FAULT";
  }
  return "?";
}

struct Board {
  rammp::sim::BoardEmulator emulator;
  rammp::sim::SimpleWheel wheel;
  std::unique_ptr<espp::Publisher<rammp::MotorState>> state_pub;
  std::unique_ptr<espp::Subscriber<rammp::MotorCommand>> command_sub;
};

} // namespace

int main(int argc, char **argv) {
  int domain = 46;
  std::string interface_address;
  std::string platform = "gen1";
  double status_period = 0.5;
  for (int i = 1; i < argc; i++) {
    const std::string_view a = argv[i];
    const bool has_value = i + 1 < argc;
    if (a == "--domain" && has_value) {
      domain = std::atoi(argv[++i]);
    } else if (a == "--interface" && has_value) {
      interface_address = argv[++i];
    } else if (a == "--platform" && has_value) {
      platform = argv[++i];
    } else if (a == "--status" && has_value) {
      status_period = std::atof(argv[++i]);
    } else {
      std::printf("usage: fake_boards [--domain N (46)] [--platform gen1|flatbot] "
                  "[--interface ADDR] [--status S]\n");
      return a == "-h" || a == "--help" ? 0 : 2;
    }
  }
  if (domain == 0) {
    std::fprintf(stderr, "domain 0 is the robots': fake boards there would answer the chair's MIB\n");
    return 2;
  }
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  const auto p = platform == "flatbot" ? rammp::drive::Platforms::flatbot()
                                       : rammp::drive::Platforms::rammp_gen1();
  rammp::sim::BoardEmulator::Config board_config{};
  if (platform == "flatbot") {
    // the flatbot profile (RACER-MOTOR-API.md): NineBot S, 60 rpm, 10 A, 120 rpm/s
    board_config.vel_ceiling_radps = 6.28f;
    board_config.torque_ceiling_nm = 6.0f;
    board_config.accel_ceiling_radps2 = 12.6f;
    board_config.kt_nm_per_a = 0.6f;
  }

  const auto t0 = std::chrono::steady_clock::now();
  auto now = [t0] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  };

  espp::RtpsParticipant participant(
      {.domain_id = domain, .interface_address = interface_address});
  if (!participant.start()) {
    std::fprintf(stderr, "RTPS participant failed to start\n");
    return 1;
  }

  std::mutex mutex;
  std::array<std::optional<Board>, 2> boards;
  const std::array<rammp::AxisId, 2> ids{rammp::AxisId::DRIVE_LEFT, rammp::AxisId::DRIVE_RIGHT};
  using Reliability = espp::RtpsParticipant::Reliability;
  for (size_t i = 0; i < ids.size(); i++) {
    auto cfg = board_config;
    cfg.axis = ids[i];
    boards[i].emplace(Board{rammp::sim::BoardEmulator(cfg), {}, nullptr, nullptr});
    const auto &axis = rammp::axis(ids[i]);
    boards[i]->state_pub = std::make_unique<espp::Publisher<rammp::MotorState>>(
        participant, espp::Publisher<rammp::MotorState>::Config{
                         .topic = axis.state.name,
                         .type_name = axis.state.type,
                         .reliability = Reliability::BEST_EFFORT});
    boards[i]->command_sub = std::make_unique<espp::Subscriber<rammp::MotorCommand>>(
        participant, espp::Subscriber<rammp::MotorCommand>::Config{
                         .topic = axis.command.name,
                         .type_name = axis.command.type,
                         .reliability = Reliability::BEST_EFFORT,
                         .on_message = [&, i](const rammp::MotorCommand &c) {
                           std::lock_guard<std::mutex> lk(mutex);
                           boards[i]->emulator.on_command(c, now());
                         }});
    if (!boards[i]->state_pub->is_valid() || !boards[i]->command_sub->is_valid()) {
      std::fprintf(stderr, "RTPS endpoints failed to register\n");
      participant.stop();
      return 1;
    }
  }
  std::printf("fake_boards: %s drive boards on domain %d\n", std::string(p.name).c_str(),
              domain);

  espp::DiffDriveOdometry odometry(p.kinematics);
  constexpr auto kTick = std::chrono::milliseconds(10);
  constexpr float kDt = 0.01f;
  auto next = std::chrono::steady_clock::now();
  int tick = 0;
  double last_status = -1e9;
  while (!g_quit) {
    next += kTick;
    const double t = now();
    std::array<rammp::MotorState, 2> states{};
    std::array<rammp::sim::BoardEmulator::Drive, 2> drives{};
    {
      std::lock_guard<std::mutex> lk(mutex);
      for (size_t i = 0; i < boards.size(); i++) {
        auto &b = *boards[i];
        drives[i] = b.emulator.update(t, kDt, b.wheel.position, b.wheel.velocity);
        b.wheel.step(drives[i], kDt);
        states[i] = b.emulator.state(t, b.wheel.position, b.wheel.velocity, b.wheel.torque);
      }
    }
    if (tick++ % 5 == 0) { // 20 Hz
      for (size_t i = 0; i < boards.size(); i++) {
        boards[i]->state_pub->publish(states[i]);
      }
    }
    const auto &pose = odometry.update(states[0].position, states[1].position);
    if (status_period > 0.0 && t - last_status >= status_period) {
      last_status = t;
      const auto v = odometry.velocity({states[0].velocity, states[1].velocity});
      auto describe = [](const rammp::MotorState &s, char *buf, size_t n) {
        if (s.state == rammp::BoardState::FAULT) {
          std::snprintf(buf, n, "FAULT(%u)", static_cast<unsigned>(s.fault_code));
        } else {
          std::snprintf(buf, n, "%s %+.2f", state_name(s.state), s.velocity);
        }
      };
      char l[40], r[40];
      describe(states[0], l, sizeof l);
      describe(states[1], r, sizeof r);
      std::printf("L %-18s R %-18s | v %+.2f m/s w %+.2f rad/s | x %+.2f y %+.2f yaw %+.1f deg\n",
                  l, r, v.vx, v.wz, pose.x, pose.y, pose.yaw * 180.0 / 3.14159265358979);
      std::fflush(stdout);
    }
    std::this_thread::sleep_until(next);
  }
  participant.stop();
  return 0;
}
