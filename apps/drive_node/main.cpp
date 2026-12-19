// drive_node: drive a RAMMP base from a stick over RTPS, as the MIB does.
//
// It publishes the PACE RACER drive boards' MotorCommands (rammp/mib/motor_command/
// drive_left|right) and reads their MotorStates, so it drives RAMMS's Gen1 (its
// RammsRtps motor bindings) or a bench of real boards. The stick is a PC's
// gamepad or the HMI joystick's XYTwist.
//
//   drive_node [--domain 46] [--input gamepad[:<name>]|hmi] [--profile normal] ...
//
// Gamepad: Start enables / disables the drive, B disables, Back clears the boards'
// faults, d-pad up / down change the profile, the left stick drives. With
// --deadman the right bumper must be held to move.
//
// Never on the robots' domain (0) unless --allow-domain-0: a second MIB there
// fights the chair's own.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "host_gamepad.hpp"
#include "rtps_participant.hpp"

#include "rammp_drive/drive_session.hpp"
#include "rammp_drive/stick.hpp"
#include "rammp_drive_rtps/hmi_input.hpp"
#include "rammp_drive_rtps/motor_link.hpp"

using namespace std::chrono_literals;
using rammp::drive::Demand;
using rammp::drive::DriveSession;

namespace {

std::atomic<bool> g_quit{false};
extern "C" void on_signal(int) { g_quit = true; }

struct Options {
  int domain{46};
  bool allow_domain_0{false};
  std::string interface_address;
  std::string interface_netmask;
  bool use_hmi{false};
  std::string gamepad;
  rammp::DriveProfile profile{rammp::DriveProfile::NORMAL};
  std::string platform{"gen1"};
  double rate_hz{20.0};
  double status_period_s{0.5};
  float dead_zone{0.12f};
  float exponent{1.5f};
  bool deadman{false};
  bool enable_at_start{false};
  bool list{false};
};

void usage() {
  std::printf(
      "usage: drive_node [options]\n"
      "  --domain N            DDS domain (default 46, RAMMS's; 0 needs --allow-domain-0)\n"
      "  --allow-domain-0      allow the robots' domain\n"
      "  --interface ADDR      IPv4 address of the interface to use (default: the first)\n"
      "  --netmask MASK        that interface's netmask\n"
      "  --input SRC           gamepad[:<id or name>] (default) or hmi (the joystick's topics)\n"
      "  --list                list the gamepads and exit\n"
      "  --profile P           low | normal | high (default normal)\n"
      "  --platform P          gen1 | flatbot (default gen1)\n"
      "  --rate HZ             command rate, 10..50 (default 20)\n"
      "  --dead-zone F         gamepad stick dead zone, 0..0.9 (default 0.12)\n"
      "  --expo F              gamepad response curve, 1 = linear (default 1.5)\n"
      "  --deadman             gamepad: hold the right bumper to move\n"
      "  --enable              start enabled (gamepad)\n"
      "  --status S            seconds between status lines, 0 = none (default 0.5)\n");
}

std::optional<rammp::DriveProfile> parse_profile(std::string_view s) {
  if (s == "low")
    return rammp::DriveProfile::LOW;
  if (s == "normal")
    return rammp::DriveProfile::NORMAL;
  if (s == "high")
    return rammp::DriveProfile::HIGH;
  return std::nullopt;
}

const char *profile_name(rammp::DriveProfile p) {
  switch (p) {
  case rammp::DriveProfile::LOW:
    return "LOW";
  case rammp::DriveProfile::HIGH:
    return "HIGH";
  default:
    return "NORMAL";
  }
}

const char *board_state_name(rammp::BoardState s) {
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

const char *rest_name(rammp::drive::DriveCommander::RestMode m) {
  using M = rammp::drive::DriveCommander::RestMode;
  return m == M::COASTING ? "coasting" : m == M::HOLDING ? "holding" : "driving";
}

bool parse(int argc, char **argv, Options &o) {
  for (int i = 1; i < argc; i++) {
    const std::string_view a = argv[i];
    auto value = [&]() -> std::optional<std::string_view> {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", argv[i]);
        return std::nullopt;
      }
      return std::string_view(argv[++i]);
    };
    if (a == "-h" || a == "--help") {
      usage();
      std::exit(0);
    } else if (a == "--domain") {
      auto v = value();
      if (!v)
        return false;
      o.domain = std::atoi(std::string(*v).c_str());
    } else if (a == "--allow-domain-0") {
      o.allow_domain_0 = true;
    } else if (a == "--interface") {
      auto v = value();
      if (!v)
        return false;
      o.interface_address = *v;
    } else if (a == "--netmask") {
      auto v = value();
      if (!v)
        return false;
      o.interface_netmask = *v;
    } else if (a == "--input") {
      auto v = value();
      if (!v)
        return false;
      if (*v == "hmi") {
        o.use_hmi = true;
      } else if (v->starts_with("gamepad")) {
        o.use_hmi = false;
        if (v->size() > 8 && (*v)[7] == ':')
          o.gamepad = v->substr(8);
      } else {
        std::fprintf(stderr, "--input: gamepad[:<name>] or hmi\n");
        return false;
      }
    } else if (a == "--list") {
      o.list = true;
    } else if (a == "--profile") {
      auto v = value();
      auto p = v ? parse_profile(*v) : std::nullopt;
      if (!p) {
        std::fprintf(stderr, "--profile: low, normal or high\n");
        return false;
      }
      o.profile = *p;
    } else if (a == "--platform") {
      auto v = value();
      if (!v || (*v != "gen1" && *v != "flatbot")) {
        std::fprintf(stderr, "--platform: gen1 or flatbot\n");
        return false;
      }
      o.platform = *v;
    } else if (a == "--rate") {
      auto v = value();
      if (!v)
        return false;
      o.rate_hz = std::atof(std::string(*v).c_str());
      if (o.rate_hz < 10.0 || o.rate_hz > 50.0) {
        std::fprintf(stderr, "--rate: 10..50 Hz (the boards' watchdog is 200 ms)\n");
        return false;
      }
    } else if (a == "--dead-zone") {
      auto v = value();
      if (!v)
        return false;
      o.dead_zone = static_cast<float>(std::atof(std::string(*v).c_str()));
    } else if (a == "--expo") {
      auto v = value();
      if (!v)
        return false;
      o.exponent = static_cast<float>(std::atof(std::string(*v).c_str()));
    } else if (a == "--deadman") {
      o.deadman = true;
    } else if (a == "--enable") {
      o.enable_at_start = true;
    } else if (a == "--status") {
      auto v = value();
      if (!v)
        return false;
      o.status_period_s = std::atof(std::string(*v).c_str());
    } else {
      std::fprintf(stderr, "unknown option %s\n", argv[i]);
      usage();
      return false;
    }
  }
  return true;
}

/// Button presses (rising edges) on a gamepad.
struct Edges {
  uint32_t last{0};
  uint32_t pressed{0};
  void update(const espp::GamepadState &s) {
    pressed = s.buttons & ~last;
    last = s.buttons;
  }
  bool operator()(espp::GamepadState::Button b) const {
    return (pressed >> static_cast<unsigned>(b)) & 1u;
  }
};

rammp::DriveProfile step_profile(rammp::DriveProfile p, int dir) {
  const int v = std::clamp(static_cast<int>(p) + dir, 0, 2);
  return static_cast<rammp::DriveProfile>(v);
}

} // namespace

int main(int argc, char **argv) {
  Options opt;
  if (!parse(argc, argv, opt)) {
    return 2;
  }
  if (opt.list) {
    const auto pads = espp::HostGamepad::list();
    std::printf("%zu controller(s)\n", pads.size());
    for (const auto &p : pads) {
      std::printf("  %-28s %s%s\n", p.id.c_str(), p.name.c_str(),
                  p.gamepad ? "" : " (joystick)");
    }
    return 0;
  }
  if (opt.domain == 0 && !opt.allow_domain_0) {
    std::fprintf(stderr, "domain 0 is the robots': a second MIB there fights the chair's own. "
                         "Pass --allow-domain-0 if you mean it.\n");
    return 2;
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  const auto t0 = std::chrono::steady_clock::now();
  auto now = [t0] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  };

  DriveSession::Config config{};
  config.base.platform = opt.platform == "flatbot" ? rammp::drive::Platforms::flatbot()
                                                   : rammp::drive::Platforms::rammp_gen1();
  config.base.profile = rammp::drive::ChairProfiles::of(opt.profile);
  DriveSession session(config);
  session.set_profile(opt.profile);

  espp::RtpsParticipant participant({.domain_id = opt.domain,
                                     .interface_address = opt.interface_address,
                                     .interface_netmask = opt.interface_netmask,
                                     .log_level = espp::Logger::Verbosity::WARN});
  if (!participant.start()) {
    std::fprintf(stderr, "RTPS participant failed to start (domain %d)\n", opt.domain);
    return 1;
  }

  const std::vector<rammp::AxisId> drive_axes{rammp::AxisId::DRIVE_LEFT,
                                              rammp::AxisId::DRIVE_RIGHT};
  rammp::drive::MotorLink motors(participant, session.monitor(), now, drive_axes);
  std::optional<rammp::drive::HmiInput> hmi;
  std::optional<espp::HostGamepad> pad;
  if (opt.use_hmi) {
    hmi.emplace(participant, now, rammp::drive::HmiInput::Config{});
  } else {
    pad.emplace(espp::HostGamepad::Config{.device = opt.gamepad});
  }
  if (!motors.is_valid() || (hmi && !hmi->is_valid())) {
    std::fprintf(stderr, "RTPS endpoints failed to register\n");
    participant.stop();
    return 1;
  }

  std::printf("drive_node: %s on domain %d, %s profile, input %s, %.0f Hz\n",
              std::string(config.base.platform.name).c_str(), opt.domain,
              profile_name(opt.profile), opt.use_hmi ? "hmi" : "gamepad", opt.rate_hz);
  if (pad) {
    std::printf("  Start: enable/disable  B: disable  Back: clear faults  d-pad: profile%s\n",
                opt.deadman ? "  RB: deadman" : "");
  }

  const rammp::drive::StickShaping shaping{.dead_zone = opt.dead_zone, .exponent = opt.exponent};
  const auto period = std::chrono::duration<double>(1.0 / opt.rate_hz);
  const float dt = static_cast<float>(period.count());
  auto next = std::chrono::steady_clock::now();
  double last_status = -1e9;
  bool was_connected = false;
  bool enable_pending = opt.enable_at_start;
  Edges edges;

  while (!g_quit) {
    next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::optional<Demand> demand;
    const double t = now();

    if (pad) {
      using B = espp::GamepadState::Button;
      pad->poll();
      const bool connected = pad->connected();
      if (connected != was_connected) {
        const auto d = pad->device();
        if (connected) {
          std::printf("gamepad connected: %s\n", d ? d->name.c_str() : "?");
        } else {
          std::printf("gamepad disconnected\n");
        }
        was_connected = connected;
        edges = {};
      }
      if (connected) {
        const auto s = pad->state();
        edges.update(s);
        if (edges(B::Start)) {
          session.enable(!session.enabled());
        }
        if (edges(B::East)) {
          session.enable(false);
        }
        if (enable_pending) {
          session.enable(true);
          enable_pending = false;
        }
        if (edges(B::Select)) {
          session.clear_faults();
          std::printf("clearing the drive boards' faults\n");
        }
        if (edges(B::Up) || edges(B::Down)) {
          const auto p = step_profile(session.profile(), edges(B::Up) ? 1 : -1);
          if (p != session.profile() && session.set_profile(p)) {
            std::printf("profile %s\n", profile_name(p));
          }
        }
        demand = rammp::drive::from_gamepad(s, shaping);
        if (opt.deadman && !s.pressed(B::R1)) {
          *demand = Demand{};
        }
      }
    } else {
      if (auto c = hmi->take_drive_command()) {
        const bool on = c->request == rammp::DriveRequest::ENABLE;
        if (on != session.enabled()) {
          session.enable(on);
        }
        if (c->profile != session.profile() && session.set_profile(c->profile)) {
          std::printf("profile %s\n", profile_name(c->profile));
        }
      }
      if (auto s = hmi->stick()) {
        demand = rammp::drive::from_xy_twist(*s);
      }
    }

    const bool was_enabled = session.enabled();
    const auto tick = session.tick(t, dt, demand);
    if (tick.input_lost) {
      std::printf("input lost: drive disabled\n");
    } else if (tick.enabled != was_enabled) {
      std::printf("drive %s\n", tick.enabled ? "ENABLED" : "disabled");
    }
    motors.publish(rammp::AxisId::DRIVE_LEFT, tick.commands.left);
    motors.publish(rammp::AxisId::DRIVE_RIGHT, tick.commands.right);

    if (opt.status_period_s > 0.0 && t - last_status >= opt.status_period_s) {
      last_status = t;
      auto board = [&](rammp::AxisId id, char *buf, size_t n) {
        auto a = session.monitor().axis(id);
        if (!a || !session.monitor().fresh(id, t)) {
          std::snprintf(buf, n, "--");
        } else if (a->state.state == rammp::BoardState::FAULT) {
          std::snprintf(buf, n, "FAULT(%u)", static_cast<unsigned>(a->state.fault_code));
        } else {
          std::snprintf(buf, n, "%s %+.2f", board_state_name(a->state.state), a->state.velocity);
        }
      };
      char l[48], r[48];
      board(rammp::AxisId::DRIVE_LEFT, l, sizeof l);
      board(rammp::AxisId::DRIVE_RIGHT, r, sizeof r);
      std::printf("%-8s %-6s v %+.2f m/s w %+.2f rad/s | cmd %+.2f %+.2f rad/s %s | L %s | R %s\n",
                  tick.enabled ? "ENABLED" : "idle", profile_name(session.profile()),
                  tick.motion.planned.vx, tick.motion.planned.wz, tick.commands.left.velocity,
                  tick.commands.right.velocity, rest_name(tick.commands.rest_mode), l, r);
      std::fflush(stdout);
    }
    std::this_thread::sleep_until(next);
  }

  // Leave the base held, not coasting until the boards' watchdog: SAFE_STOP for a moment.
  std::printf("stopping: SAFE_STOP to the drive boards\n");
  for (int i = 0; i < 6; i++) {
    const auto s = session.safe_stop();
    motors.publish(rammp::AxisId::DRIVE_LEFT, s.left);
    motors.publish(rammp::AxisId::DRIVE_RIGHT, s.right);
    std::this_thread::sleep_for(period);
  }
  participant.stop();
  return 0;
}
