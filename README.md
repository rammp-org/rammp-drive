# rammp-drive

Driving a RAMMP base from a stick, outside Unreal: the drive side of the MIB as
portable C++ on [espp](https://github.com/esp-cpp/espp), for a PC (against RAMMS
or a bench of real boards over RTPS) and for an ESP32 (ESP-IDF components).

```
stick (HMI XYTwist, or a PC gamepad)
  -> Demand (normalized, REP-103)                    stick.hpp
  -> espp::TrajectoryPlanner (the chair's profiles)  drive_profile.hpp, base_drive.hpp
  -> espp::DiffDriveKinematics (Gen1, flatbot)       platform.hpp
  -> MotorCommand per drive board (rest, torque cap) drive_commander.hpp
  -> rammp/mib/motor_command/drive_left|right        rammp_drive_rtps
<- rammp/drive_left|right/motor_state -> MotorMonitor (ready, faults, restarts)
```

```mermaid
flowchart LR
  subgraph input["Stick input"]
    gp["PC gamepad<br/>XInput, WinMM, evdev"]
    hmi["HMI joystick, or hmi_stub<br/>XYTwist + DriveCommand"]
  end
  subgraph node["drive_node: rammp-drive on espp"]
    map["Stick to Demand<br/>HostGamepad / HmiInput"]
    sess["DriveSession<br/>enable, input timeout,<br/>both boards ready"]
    base["BaseDrive<br/>espp TrajectoryPlanner<br/>+ DiffDriveKinematics"]
    cmdr["DriveCommander<br/>accel limit, torque cap,<br/>coast at rest, roll guard"]
    mon["MotorMonitor"]
    link["MotorLink"]
  end
  subgraph rtps["RTPS (domain 46 with RAMMS, 0 on the robot)"]
    cmd["rammp/mib/motor_command/drive_*<br/>MotorCommand, 20 Hz"]
    st["rammp/drive_*/motor_state<br/>MotorState, 20 Hz"]
  end
  subgraph ramms["RAMMS (Unreal 5.8), or the real PACE RACER boards"]
    boards["URammsMotorBoardsDriveMode<br/>2 x pace_racer_sim BoardEmulator"]
    servo["URammsRobotBaseComponent<br/>velocity servo, MuJoCo wheels"]
  end
  gp --> map
  hmi --> map
  hmi --> sess
  map --> base --> cmdr --> link --> cmd --> boards --> servo
  servo --> st
  boards --> st
  st --> mon --> sess
```

It is the MIB firmware's drive logic (RAMMP-mib-fw: `DriveController`,
`MibSystem::publish_motor_commands`, `MIBconfig.hpp`), with the kinematics and
planner from espp, so the same code runs on the MIB, a PC and in tests. The
wheel speeds match the MIB's `DifferentialDrive` to 2e-6 rad/s over 100 000
random twists on both bases.

## Components

| component | what | depends on |
| --- | --- | --- |
| `rammp_drive` | the logic: `DriveSession` (enable, input timeout, board readiness), `BaseDrive` (planner + kinematics), `DriveCommander` (the boards' commands: accel limit, inside-wheel torque cap, coast at rest with a roll guard, safe stop), `MotorMonitor`, profiles, platforms, stick mapping. No I/O. | espp `trajectory_planner`, `drive_kinematics`, `gamepad_map`; rammp-rtps messages |
| `rammp_drive_rtps` | its RTPS I/O: `MotorLink` (the boards' command and state topics), `HmiInput` (the HMI's `XYTwist` and `DriveCommand`) | `rammp_drive`, espp `rtps` |
| `pace_racer_sim` | a PACE RACER board's behaviour on the network (state machine, limits, 200 ms watchdog, faults, `docs/RACER-MOTOR-API.md`) for a simulator to put in front of a simulated wheel, and a simple wheel. Header-only on rammp-rtps's `motor_message.hpp` alone, so RAMMS can use it as is. | rammp-rtps messages |

Each is an ESP-IDF component too (`idf_component_register` when
`ESP_PLATFORM`); the host build uses CMake below.

## Apps (host)

| app | what |
| --- | --- |
| `drive_node` | drive a base from a PC gamepad (`--input gamepad[:name]`) or the HMI's topics (`--input hmi`). Start toggles the drive, B disables, Back clears the boards' faults, d-pad up/down change the profile, `--deadman` needs RB held. Refuses domain 0 (the robots') without `--allow-domain-0`. On exit it sends SAFE_STOP so the base is left held. |
| `fake_boards` | the two drive boards, emulated (`pace_racer_sim`) with simple wheels: a bench with no simulator and no chair. Prints the boards and the base's integrated pose. |
| `hmi_stub` | publish the HMI's drive topics from the command line, for scripted tests: `hmi_stub --enable --stick 0,1 --for 5 --stick 0,0 --for 2`. |

An end-to-end run on one machine:

```sh
fake_boards &                       # the boards
drive_node --input hmi &            # the MIB's drive
hmi_stub --enable --stick 0,1 --for 5 --stick -0.5,0 --for 2 --stick 0,0 --for 2
```

## With RAMMS

RAMMS's RAMMP Gen1 MuJoCo pawn has motor boards (`URammsMotorBoardsDriveMode`): it takes the drive boards' commands
and publishes their states on domain 46, with this repository's `pace_racer_sim` emulator (vendored in RAMMS at
`Source/Ramms/ThirdParty/pace_racer_sim`; keep the two in step) in front of its MuJoCo wheels. Start RTPS in RAMMS
(**Project Settings > Game > RAMMS Robot RTPS > Start RTPS**, or `-RammsRtps`), play, then:

```sh
drive_node                     # a gamepad: Start enables, the left stick drives
drive_node --input hmi         # or the HMI's topics (hmi_stub stands in for it)
```

The first command that arms the boards hands them the wheels (RAMMS's `motor_boards` drive mode). RAMMS's
`Scripts/rammp_gen1_mujoco/run_rammp_gen1_boards.sh` (with `RAMMP_DRIVE_BIN` pointing at this build's `apps`) checks
the loop: forward, a turn in place, and the wheels held when `drive_node` stops mid-drive.

Several RTPS processes on one machine each log a "could not bind socket to port 189xx" error while they look for a
free participant port (espp's port probing); it is harmless.

## Building (host)

Needs CMake 3.24+, a C++23 compiler and espp's PC library with the components
above (on espp's `rammp/integration` branch until they are merged into its main):

```sh
git submodule update --init external/rammp-rtps
# against an espp checkout (built here):
cmake -S . -B build -DRAMMP_DRIVE_ESPP_SOURCE=/path/to/espp
# or an installed espp:
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/espp-install
cmake --build build && ctest --test-dir build
```

With neither, CMake fetches espp at `RAMMP_DRIVE_ESPP_GIT_TAG` (its `rammp/integration` branch until the components
above are in espp's main; empty: do not fetch). doctest is fetched for
the tests (`-DFETCHCONTENT_SOURCE_DIR_DOCTEST=<dir>` to use a local one).

## Conventions

- Frames and units: REP-103 for the base (x forward, counter-clockwise turns
  positive), SI. Motor speeds are rad/s at the board's shaft, counter-clockwise
  looking at the wheel face from outside, so driving forward the left wheel is
  positive and the right one negative (the kinematics' `invert_right`).
- The HMI's stick is x right, y forward; `from_xy_twist()` is the one place it
  becomes the base's frame (x negated), as the MIB does.
- Times are the caller's clock in seconds, so tests and replays are deterministic.
