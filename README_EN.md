# mantis-sdk

![Linux](https://img.shields.io/badge/Linux-x86__64%20%7C%20ARM64-FCC624?logo=linux&logoColor=black) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) ![Rust](https://img.shields.io/badge/Rust-1.85%2B-000000?logo=rust&logoColor=white) ![CMake](https://img.shields.io/badge/CMake-3.16%2B-064F8C?logo=cmake&logoColor=white) ![License](https://img.shields.io/badge/License-AGPL--3.0--or--later-blue)

English | [中文](README.md)

The Linux device foundation for the Mantis robotic arm, including the `mantis-hardwared` serial daemon, a C++ device client library, the `mantisctl` command-line tool, and an analytical kinematics library.

Within the main Mantis system pipeline (`mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`, with `mantis-vision` centrally managing camera and media resources), this repository exclusively manages the arm's serial port, maintains the device state machine and safety protections, and provides stable local IPC and analytical forward/inverse kinematics interfaces to higher-level software (`mantis-ros2` or standalone C++/C/Rust applications). This repository can be built, tested, and used independently of all other components. It is intended for developers who need to control the Mantis robotic arm directly or develop custom higher-level systems.

## Table of Contents

- [Core Capabilities](#core-capabilities) — Overview of the daemon, C++ client library, `mantisctl`, and analytical kinematics library
- [Core Concepts](#core-concepts) — Layered serial daemon architecture and Link3 insertion amount
- [Environment and Dependencies](#environment-and-dependencies) — Operating system, build toolchain, and dependency packages
- [Build and Installation](#build-and-installation) — Local build artifacts, optional installation, and CMake options
- [Quick Start](#quick-start) — Simulation without hardware and steps for connecting a real arm
- [Verification and Testing](#verification-and-testing) — Automated tests, read-only checks, and categorized examples
- [Common Configuration and Interfaces](#common-configuration-and-interfaces) — `mantis-hardwared` arguments, `hardwared.yaml` thresholds, and `mantisctl` commands
- [Application Development](#application-development) — CMake integration, kinematics with Link3 insertion, and the device control lifecycle
- [FAQ and Troubleshooting](#faq-and-troubleshooting) — Directory permissions, serial port discovery, and offline test troubleshooting
- [Related Components](#related-components) — Other repositories in the Mantis system
- [License](#license) — Copyright and open-source license

## Core Capabilities

- **Serial daemon (`mantis-hardwared`, Rust)**: Opens the serial port exclusively at `115200 8N1` (`flock` + `TIOCEXCL`) and supports automatic discovery of a unique device under `/dev/serial/by-id`; maintains the device lifecycle state machine, arbitration of a single writer session lease (TTL), dual shoulder servo synchronization error protection, and temperature, voltage, and current protection. It provides a Protobuf IPC service over a Unix Domain Socket with same-UID verification (state updates at `1–100 Hz`).
- **C++ device client library (`libmantis_device`)**: Provides `mantis::Device` (supporting connection to an existing daemon or starting one on demand), a background state cache, non-blocking single-slot overwrite via `write()`, synchronous control and maintenance RPCs, and `mantis::protocol` encoding/decoding utilities for the firmware JSON-v1 protocol.
- **Command-line tool (`mantisctl`)**: Supports device information and configuration queries, real-time state subscriptions, fault reset, torque switching, gripper model switching, and low-level maintenance commands.
- **Analytical kinematics library (`libmantis_kinematics`, written in Rust with a C ABI)**: Has no third-party crate dependencies and provides 3-DOF analytical forward kinematics and all-solution inverse kinematics from `base_link → tool_0`, supporting both `140 mm` and `200 mm` Link3 variants.

## Core Concepts

### Serial Daemon (`mantis-hardwared`)

Communication between the host and the robotic arm is layered as follows:

```text
User application / mantisctl / mantis-ros2
        │  Local Unix Domain Socket (Protobuf IPC)
        ▼
  mantis-hardwared (serial daemon)
        │  USB serial (115200 8N1, exclusive access)
        ▼
  Robotic arm (onboard ESP32 firmware + servo bus)
```

- **Responsibilities and relationship to the arm**: The arm's onboard ESP32 firmware drives the servos and connects to the Linux host over USB serial. `mantis-hardwared` runs in the background on the host and exclusively manages this serial port; higher-level programs (examples, `mantisctl`, `mantis-ros2`, etc.) communicate with the daemon through a local Socket (`.sock`) instead of accessing `/dev/ttyUSB*` directly.
- **Purpose**:
  1. **Multiple-reader, single-writer arbitration**: Multiple read-only clients can subscribe to real-time state concurrently (for example, monitoring with `mantisctl watch` while running a control program), while the daemon centrally grants write control through a single session lease with a timeout (TTL), preventing serial port contention and command conflicts.
  2. **Disconnect protection and continuous monitoring**: If a client exits unexpectedly or disconnects, the daemon continues running in the background, can automatically trigger `hold` when the lease expires, and continuously monitors safety conditions such as feedback timeouts, dual shoulder synchronization error, temperature, voltage, and current.

### Link3 Insertion Amount (`link3_insertion_mm`)

- The third link (Link3) of the Mantis robotic arm uses a carbon fiber tube with a nominal length (`link3`) of `140 mm` or `200 mm`.
- During assembly, both ends of the tube are inserted into structural components to a certain depth, and individual arms may have millimeter-scale assembly differences. This length reduction is represented by `link3_insertion_mm` (in mm, default `0.0`).
- Kinematics and robot models consistently use **effective length = nominal length (`link3`) − insertion amount (`link3_insertion_mm`)**, ensuring that analytical forward/inverse kinematics (`libmantis_kinematics`) and URDF/MoveIt use the same actual geometric length.

## Environment and Dependencies

- **Operating system**: Linux.
- **Build toolchain**: CMake ≥ 3.16, a C/C++17 compiler, Rust ≥ 1.85, and Cargo.
- **System development packages** (Ubuntu example):

  ```bash
  sudo apt install build-essential cmake protobuf-compiler libprotobuf-dev nlohmann-json3-dev python3-protobuf curl
  ```

- **Install Rust ≥ 1.85** (the `rustc` version in Ubuntu's default package repositories is usually too old; install it using the official `rustup` installer, then reload the environment):

  ```bash
  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
  source "$HOME/.cargo/env"
  rustc --version   # Verify that the output is >= 1.85.0
  ```

- **Optional dependencies**: To run URDF kinematics cross-validation tests, install `xacro` and provide the source path for `mantis_description`.

## Build and Installation

### 1. Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

All artifacts are located in the `build/` directory of this repository. The main build artifacts are:

- `build/mantis-hardwared`: Serial daemon executable
- `build/mantisctl`: Command-line query and maintenance tool
- `build/libmantis_device.so`: C++ device client shared library
- `build/libmantis_kinematics.so` (a symbolic link to `libmantis_kinematics.so.1`): Analytical kinematics C ABI shared library
- `build/examples/<category>/`: 31 categorized example programs (generated when `MANTIS_BUILD_EXAMPLES=ON`)

### 2. Installation (Optional)

**Installation is not required** for local experimentation, running examples, or testing.

To install this SDK locally for use by `mantis-ros2` or external C/C++ projects through `find_package(mantis)`, run the following command (installing to the user directory `$HOME/.local` is recommended; it requires no `sudo` and leaves system directories untouched):

```bash
cmake --install build --prefix "$HOME/.local"
```

Installation creates the following under `<prefix>`:
- `bin/`: `mantis-hardwared`, `mantisctl`
- `lib/`: `libmantis_device.so`, `libmantis_kinematics.so` (and `libmantis_kinematics.so.1`)
- `include/mantis/`: `device.hpp`, `protocol.hpp`, `kinematics.h`, `hardware.pb.h`
- `lib/cmake/mantis/`: CMake configuration files for downstream `find_package(mantis 1.0 CONFIG REQUIRED)` calls
- `share/mantis-sdk/`: `proto/hardware.proto`, example configurations in `config/`, and `README.md`

> Downstream projects (such as `mantis-ros2`) can locate the installed SDK at build time using `-DCMAKE_PREFIX_PATH="$HOME/.local"` (or the `CMAKE_PREFIX_PATH` environment variable); if `RPATH` has not been set, use `LD_LIBRARY_PATH="$HOME/.local/lib:$LD_LIBRARY_PATH"` at runtime.

### Common CMake Options

| Option | Default | Description |
| --- | --- | --- |
| `MANTIS_BUILD_EXAMPLES` | `ON` | Whether to build the categorized example programs under `examples/` (output only to `build/examples/`, not installed by `install`) |
| `MANTIS_BUILD_KINEMATICS` | `ON` | Whether to build and install `libmantis_kinematics` (used by the `mantis-ros2` kinematics plugin and external users) |
| `BUILD_TESTING` | `ON` | Whether to build unit and integration tests |
| `MANTIS_DESCRIPTION_SOURCE` | `../mantis-ros2/src/mantis_description` | Optional; used for kinematics and URDF cross-validation tests |
| `MANTIS_XACRO_EXECUTABLE` | Automatically detected | Optional; specifies the path to the `xacro` executable |

Offline build tip: `kinematics` has no external dependencies and builds offline by default; to build `hardwared` fully offline, first run `cargo fetch --locked --manifest-path hardwared/Cargo.toml` with network access, then set `CARGO_NET_OFFLINE=true` when building.

## Quick Start

### Option 1: Simulation Without Hardware (Recommended for First-Time Users)

This repository includes the firmware simulator `tests/fake_firmware.py`, which allows the daemon and clients to run fully without a physical arm:

1. **Start the firmware simulator** (terminal 1; note the printed pseudo-terminal path, such as `/dev/pts/N`):

   ```bash
   python3 tests/fake_firmware.py
   ```

2. **Create a protected Socket directory and start `mantis-hardwared`** (terminal 2):

   The daemon requires the Socket's parent directory to be owned by the current user with permissions set to `0700` (`install -d -m 700` creates the directory and sets these permissions). Replace `/dev/pts/N` in the command with the actual path printed in terminal 1 (for example, `/dev/pts/4`):

   ```bash
   install -d -m 700 /tmp/mantis-sim
   ./build/mantis-hardwared \
     --serial /dev/pts/N \
     --socket /tmp/mantis-sim/hardware.sock \
     --hardware config/hardware.example.yaml \
     --config config/hardwared.yaml
   ```

3. **Query state using `mantisctl` or an example program** (terminal 3):

   ```bash
   ./build/mantisctl --socket /tmp/mantis-sim/hardware.sock info
   ./build/mantisctl --socket /tmp/mantis-sim/hardware.sock status
   ./build/mantisctl --socket /tmp/mantis-sim/hardware.sock watch 10
   ./build/examples/read/mantis_read_joint_state_once /tmp/mantis-sim/hardware.sock
   ```

   You can also directly run an offline kinematics example that requires no device or daemon connection:

   ```bash
   ./build/examples/kinematics/mantis_kinematics_fk
   ```

### Option 2: Connect a Real Robotic Arm

1. **Prepare the hardware configuration file**:

   Copy the example configuration and update it to match the actual hardware of your arm (do not directly modify `config/hardware.example.yaml` in the repository):

   ```bash
   cp config/hardware.example.yaml hardware.yaml
   ```

   Carefully check the following fields in `hardware.yaml`:
   - `simulation`: Set to `false` (real hardware mode).
   - `link3`: The nominal length of the third link, either `140` or `200` (in mm).
   - `link3_insertion_mm`: Tube insertion amount (in mm, default `0.0`; effective length = `link3 - link3_insertion_mm`).
   - `gripper`: `gripper_a` or `legacy_gripper`.
   - `camera`: `orbbec_astra_stereo_s_u3` (default) or `realsense_d405`.
   - `startup_ready_pose_enabled`: `true` or `false`; controls whether automatic movement to the ready pose is allowed during power-on initialization.

2. **Configure serial port access permissions (the `dialout` group)**:

   On Linux, USB serial ports allow read/write access only to `root` and members of the `dialout` group by default. Run `groups` to check whether `dialout` appears in the output; if it does not, add the current user to the group with the following command, then **log out and log back in** (or reboot) for the permissions to take effect:

   ```bash
   sudo usermod -aG dialout "$USER"
   ```

   After connecting the arm's USB cable, run `ls -l /dev/serial/by-id/` to find its persistent serial device path (more stable than `/dev/ttyUSB0`).

3. **Create a protected Socket parent directory**:

   `mantis-hardwared` provides its client interface through a local Unix Domain Socket (a `.sock` file). For security, the daemon strictly checks the Socket's parent directory: it must be owned by the current user and have permissions of exactly `0700` (accessible only to that user, preventing other users from connecting to control the arm); otherwise, the daemon refuses to start. Run:

   ```bash
   install -d -m 700 /run/user/$(id -u)/mantis
   ```

   The command consists of:
   - `install -d`: Creates the directory (similar to `mkdir -p`; if the directory already exists, ensures that its permissions meet the requirements).
   - `-m 700`: Sets directory permissions to `0700` (only the current user can read, write, and enter the directory).
   - `/run/user/$(id -u)/mantis`: A temporary runtime directory provided by Linux for the currently logged-in user (`$(id -u)` automatically expands to the user's UID, such as `1000`). It is stored in memory and cleared at shutdown, making it suitable for runtime communication files such as `.sock` files.

4. **Start the daemon**:

   If `--serial` is omitted and `/dev/serial/by-id/` contains exactly 1 serial device, it is discovered automatically; when multiple serial devices are present, specify the path explicitly:

   ```bash
   ./build/mantis-hardwared \
     --serial /dev/serial/by-id/<YOUR_DEVICE> \
     --socket /run/user/$(id -u)/mantis/hardware.sock \
     --hardware ./hardware.yaml \
     --config config/hardwared.yaml
   ```

   Once the daemon is running, read the device state from another terminal using `./build/mantisctl --socket /run/user/$(id -u)/mantis/hardware.sock status` or the example programs under `build/examples/`.

## Verification and Testing

- **Run the automated test suite** (including C++ protocol unit tests, Rust daemon unit tests, end-to-end serial-to-UDS integration tests based on `fake_firmware.py`, and kinematics C ABI/Rust tests):

  ```bash
  ctest --test-dir build --output-on-failure
  ```

- **Perform read-only checks on a running device** (omit `./build/` if the tool is installed on `PATH`):

  ```bash
  ./build/mantisctl --socket <SOCKET_PATH> info
  ./build/mantisctl --socket <SOCKET_PATH> config
  ./build/mantisctl --socket <SOCKET_PATH> status
  ./build/mantisctl --socket <SOCKET_PATH> faults
  ```

- **Run the included examples**:

  ```bash
  ./build/examples/read/mantis_read_joint_state_once <SOCKET_PATH>
  ./build/examples/kinematics/mantis_kinematics_fk
  ```

  See [examples/README_EN.md](examples/README_EN.md) for all 31 categorized examples, argument descriptions, control prerequisites, and pseudo-terminal simulation steps. Categorized targets are output to `build/examples/<category>/`; kinematics examples and Cartesian motion workflows are controlled by `MANTIS_BUILD_KINEMATICS`.

## Common Configuration and Interfaces

### `mantis-hardwared` Command-Line Arguments

| Argument | Default | Description |
| --- | --- | --- |
| `--serial PATH` | Automatic discovery | Serial device path; when omitted, `/dev/serial/by-id` must contain exactly 1 device |
| `--socket PATH` | `/run/tnca-mantis/hardware.sock` | UDS path; the parent directory must be owned by the current UID and have permissions of `0700` |
| `--hardware FILE` | `/etc/tnca-mantis/hardware.yaml` | Hardware specification file (`schema_version: 1`, `link3`, `link3_insertion_mm`, `gripper`, `camera`, `startup_ready_pose_enabled`, `simulation`) |
| `--config FILE` | Built-in defaults | Runtime protection threshold configuration (see `config/hardwared.yaml`) |

### Key `hardwared.yaml` Parameters

All fields must be configured under `schema_version: 1`; unknown fields are rejected:

- `state_timeout_ms` (default `1000`, range `50–5000`): Measured state timeout threshold.
- `diagnostic_period_ms` (default `2000`, range `500–2000`) and `diagnostic_timeout_ms` (default `5000`, range `1000–5000`): Diagnostic polling interval and timeout.
- `host_init_timeout_ms` (default `15000`, range `1000–60000`): Power-on host initialization timeout.
- `arrival_tolerance_rad` (default `0.02`), `stop_velocity_rad_s` (default `0.05`), and `stop_settle_ms` (default `100`): Criteria for determining target arrival and a settled stop.
- `shoulder_error_ticks` (default `40`): Maximum allowed synchronization error between the dual shoulder servos.
- `max_temperature_c`, `max_motor_current_a`, `min_supply_voltage_v`, `max_supply_voltage_v`, and `max_tracking_error_rad` (all default to `0`, meaning disabled): Optional safety thresholds.

### Common `mantisctl` Subcommands

- Read-only queries: `info`, `config`, `status`, `raw`, `faults`, `watch [HZ]` (default `10`, range `1–100`).
- Maintenance control (automatically acquires a `MAINTENANCE` session): `stop`, `reset`, `torque on|off`, `profile GRIPPER_A_V1|LEGACY_GRIPPER_V1`, `maintenance 'JSON'`.

## Application Development

### CMake Integration (Standalone External Projects)

After installation, import the SDK with `find_package` (if installed to a custom prefix, pass `-DCMAKE_PREFIX_PATH=<PREFIX>`):

```cmake
find_package(mantis 1.0 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE mantis::device mantis::kinematics)
```

Exported targets include `mantis::device`, `mantis::kinematics`, and the executable target `mantis::mantis-hardwared`; the installation also provides headers (`include/mantis/device.hpp`, `protocol.hpp`, `kinematics.h`, `hardware.pb.h`) and the protocol definition (`share/mantis-sdk/proto/hardware.proto`).

### Link3 Insertion Amount and Kinematics

`link3` represents the nominal length of `140`/`200` mm; `link3_insertion_mm` in the device configuration represents the tube insertion amount, defaults to `0.0`, and is subtracted from the nominal length to obtain the effective length. When using the SDK directly, call `mantis_kinematics_fk_with_insertion`, `mantis_kinematics_ik_all_with_insertion`, or `mantis_kinematics_ik_with_insertion`, with the nominal length and insertion amount as the first two arguments (both in mm); in Rust, use `Model::with_insertion(link3_mm, link3_insertion_mm)`. The existing FK/IK interfaces and `Model::new` are equivalent to using zero insertion, preserving C ABI compatibility. The caller supplies device geometry to the kinematics library, while `hardwared` continues to handle joint control.

### Key Points in the Device Control Lifecycle

1. Connect to the UDS using `mantis::Device::open(options)` (`OpenPolicy::ConnectOnly` or `OpenPolicy::StartIfMissing`).
2. Acquire a control session through `acquire(client, mode, ttl_ms)` (TTL range `100–5000 ms`, default `500 ms`); the caller must invoke `keep_alive()` periodically (the library does not renew the lease automatically).
3. Send targets for 4 joints through `write(q, deadline_mono_ns, speed_native, acceleration_native)`; this method performs a non-blocking single-slot overwrite, so checking `state().sent_sequence` and `last_write_result()` is recommended.
4. To switch control modes, follow the sequence `hold() → wait for state().hold_confirmed() → set_mode(expected, target)`. Resuming motion after a hold requires an explicit `reset_fault(nonce)` and waiting for the device to become ready; when finishing control, hold and call `release()`. Maintenance sessions must also be released when complete.
5. For cross-language integration, communicate over the UDS directly using `proto/hardware.proto` (`mantis.wire.v1.Envelope`) with a 4-byte big-endian length prefix; kinematics can also be accessed directly through the C ABI (`include/mantis/kinematics.h`) or the Rust crate `mantis-kinematics`.

## FAQ and Troubleshooting

- **`mantis-hardwared` reports unsafe directory permissions at startup**: The Socket's parent directory must be owned by the current user and have permissions of exactly `0700` (create it using `install -d -m 700 <DIR>`); the UDS also rejects connections across UIDs.
- **Startup fails when `--serial` is omitted**: Automatic discovery works only when `/dev/serial/by-id` contains exactly one serial device; specify `--serial` explicitly when multiple devices are present.
- **The serial port is in use**: `mantis-hardwared` uses `flock` and `TIOCEXCL` for exclusive serial access; before starting it, ensure that no other serial monitor or previous process is using the port.
- **The `hardwared` test in `ctest` fails in an offline environment**: `tests/CMakeLists.txt` enables `--offline` for the `hardwared` test; ensure that Cargo dependencies have been fetched into the local cache beforehand.

## Related Components

- `mantis-release`: Prebuilt Debian packages (`tnca-mantis`), release notes, and full-system installation guides
- `mantis-web-frontend`: Browser control frontend based on Vue 3 + Vite (real-time video, click-to-grasp, and jog control)
- `mantis-web-backend`: Browser-facing backend (`mantis-web` HTTP/WebSocket gateway and `mantis-video-gateway` WebRTC video gateway)
- `mantis-ros2-app`: Product control gRPC gateway (`mantis_control_gateway`), vision ROS 2 adapter, and application launch orchestration
- `mantis-ros2`: ROS 2 Humble robotic arm models, `ros2_control` hardware interfaces, MoveIt 2 planning, and real-time Servo
- `mantis-vision`: Camera capture daemon (`mantis-visiond`), depth-based localization, perception, and H.264 video encoding
- `mantis-firmware`: ESP32 low-level control firmware (servo bus driver, power-on self-tests, protection mechanisms, and serial/HTTP JSON protocols)

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).
