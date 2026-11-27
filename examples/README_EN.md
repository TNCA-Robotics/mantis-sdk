# Mantis C++ Examples

English | [中文](README.md)

This directory provides 31 categorized examples. Each `.cpp` file is a standalone C++17 program with a header describing its execution flow, output, and prerequisites. Run the build commands from the `mantis-sdk` root directory; example executables are located in `build/examples/<category>/`.

## Build

```bash
cmake -S . -B build
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

| CMake Option | Default | Purpose |
| --- | --- | --- |
| `MANTIS_BUILD_EXAMPLES` | `ON` | Build the categorized example programs |
| `MANTIS_BUILD_KINEMATICS` | `ON` | Build the kinematics library, kinematics examples, and Cartesian motion workflow |

CMake scans the category directories using `file(GLOB_RECURSE ... CONFIGURE_DEPENDS)`. Target names match the source filenames without `.cpp`, executables are placed in `build/examples/<category>/`, and `-Wall -Wextra -Wpedantic` is enabled for all examples. The `kinematics/` examples use the C ABI and link only against `mantis::kinematics`; the remaining examples link against `mantis::device`, with the Cartesian workflow also linking against `mantis::kinematics`.

## Arguments and Runtime Conventions

Online examples connect to `/run/tnca-mantis/hardware.sock` through `mantis::OpenOptions{}` by default; the first positional argument overrides the socket path. `mantis_maint_set_gripper_profile` and `mantis_maint_raw_json` require both the socket path and a second positional argument; explicitly pass `/run/tnca-mantis/hardware.sock` when using the default path. `mantis_maint_open_start_if_missing` also accepts the daemon path, hardware YAML, serial port, and runtime YAML, in that order. Offline examples can be run directly.

Programs return `0` on success and `1` for argument errors, RPC errors, stale feedback, or workflow arrival timeouts. Device examples report errors through an outermost `catch (const std::exception& e)`; kinematics examples check C ABI status codes. State and fault queries report the current device condition; a successful query does not mean the device is ready to move. Read loops, lease renewal, and Servo examples exit normally on `Ctrl+C` or `SIGTERM`; interrupted workflows return `1`. Control programs explicitly release sessions on normal completion, and the `Device` destructor attempts release on exceptions.

Set `$MANTIS_SOCKET` in the tables below to match your environment:

```bash
export MANTIS_SOCKET=/run/tnca-mantis/hardware.sock
```

## Example Index

The examples are grouped into 6 categories below. “Device connection required” means that a real arm or a simulated device provided by `fake_firmware.py`, together with a running `mantis-hardwared`, is required. “No device required” examples can run directly offline. Run each command in the tables from its corresponding `build/examples/<category>/` directory.

### Read-Only Queries (`read/`, Device Connection Required)

Executable directory: `cd build/examples/read`

| Source File | Function | Run Command |
| --- | --- | --- |
| [mantis_read_activation_status_once.cpp](read/mantis_read_activation_status_once.cpp) | Read activation status | `./mantis_read_activation_status_once "$MANTIS_SOCKET"` |
| [mantis_read_configuration_once.cpp](read/mantis_read_configuration_once.cpp) | Read specifications and gripper configuration match status | `./mantis_read_configuration_once "$MANTIS_SOCKET"` |
| [mantis_read_device_info_once.cpp](read/mantis_read_device_info_once.cpp) | Read firmware information, gripper models, and limits | `./mantis_read_device_info_once "$MANTIS_SOCKET"` |
| [mantis_read_diagnostic_loop.cpp](read/mantis_read_diagnostic_loop.cpp) | Read cached diagnostics at 2 Hz | `./mantis_read_diagnostic_loop "$MANTIS_SOCKET"` |
| [mantis_read_diagnostic_once.cpp](read/mantis_read_diagnostic_once.cpp) | Read diagnostics for five servos and the power supply | `./mantis_read_diagnostic_once "$MANTIS_SOCKET"` |
| [mantis_read_fault_once.cpp](read/mantis_read_fault_once.cpp) | Read fault context and fault_nonce | `./mantis_read_fault_once "$MANTIS_SOCKET"` |
| [mantis_read_joint_state_loop.cpp](read/mantis_read_joint_state_loop.cpp) | Read four-axis positions and velocities at 10 Hz | `./mantis_read_joint_state_loop "$MANTIS_SOCKET"` |
| [mantis_read_joint_state_once.cpp](read/mantis_read_joint_state_once.cpp) | Read four-axis positions and velocities once | `./mantis_read_joint_state_once "$MANTIS_SOCKET"` |
| [mantis_read_status_loop.cpp](read/mantis_read_status_loop.cpp) | Read phase and feedback freshness at 10 Hz | `./mantis_read_status_loop "$MANTIS_SOCKET"` |
| [mantis_read_status_once.cpp](read/mantis_read_status_once.cpp) | Read phase, session, and target transmission status | `./mantis_read_status_once "$MANTIS_SOCKET"` |

### Motion and Session Control (`control/`, Device Connection Required)

Executable directory: `cd build/examples/control`

| Source File | Function | Run Command |
| --- | --- | --- |
| [mantis_ctrl_gripper.cpp](control/mantis_ctrl_gripper.cpp) | Keep the first three axis targets and send a gripper target of 0.50 rad | `./mantis_ctrl_gripper "$MANTIS_SOCKET"` |
| [mantis_ctrl_hold.cpp](control/mantis_ctrl_hold.cpp) | Request a hold and wait for confirmation of a settled stop | `./mantis_ctrl_hold "$MANTIS_SOCKET"` |
| [mantis_ctrl_move_j.cpp](control/mantis_ctrl_move_j.cpp) | Send one target of {0.10, 0, 2.50, 0} rad | `./mantis_ctrl_move_j "$MANTIS_SOCKET"` |
| [mantis_ctrl_move_j_relative.cpp](control/mantis_ctrl_move_j_relative.cpp) | Send a target with only J1 increased by 0.02 rad from its measured position | `./mantis_ctrl_move_j_relative "$MANTIS_SOCKET"` |
| [mantis_ctrl_servo_stream.cpp](control/mantis_ctrl_servo_stream.cpp) | Send sinusoidal J1 targets at 50 Hz with an amplitude of 0.03 rad | `./mantis_ctrl_servo_stream "$MANTIS_SOCKET"` |
| [mantis_ctrl_session_keep_alive.cpp](control/mantis_ctrl_session_keep_alive.cpp) | Acquire a TRAJECTORY session and renew it periodically | `./mantis_ctrl_session_keep_alive "$MANTIS_SOCKET"` |
| [mantis_ctrl_switch_mode.cpp](control/mantis_ctrl_switch_mode.cpp) | Switch from TRAJECTORY to SERVO after hold confirmation | `./mantis_ctrl_switch_mode "$MANTIS_SOCKET"` |
| [mantis_ctrl_torque_disable.cpp](control/mantis_ctrl_torque_disable.cpp) | Release torque on all four axes using RELEASE | `./mantis_ctrl_torque_disable "$MANTIS_SOCKET"` |
| [mantis_ctrl_torque_enable.cpp](control/mantis_ctrl_torque_enable.cpp) | Enable torque on all four axes using HOLD_ACTUAL | `./mantis_ctrl_torque_enable "$MANTIS_SOCKET"` |

### Maintenance and Configuration (`maintenance/`, Device Connection Required)

Executable directory: `cd build/examples/maintenance`

| Source File | Function | Run Command |
| --- | --- | --- |
| [mantis_maint_open_start_if_missing.cpp](maintenance/mantis_maint_open_start_if_missing.cpp) | Start the daemon on demand and clean up the owned instance | `./mantis_maint_open_start_if_missing "$MANTIS_SOCKET"` |
| [mantis_maint_raw_json.cpp](maintenance/mantis_maint_raw_json.cpp) | Execute one allowlisted maintenance JSON command | `./mantis_maint_raw_json "$MANTIS_SOCKET" '{"T":409,"cmd":0}'` |
| [mantis_maint_reset_fault.cpp](maintenance/mantis_maint_reset_fault.cpp) | Reset faults using the current token | `./mantis_maint_reset_fault "$MANTIS_SOCKET"` |
| [mantis_maint_set_gripper_profile.cpp](maintenance/mantis_maint_set_gripper_profile.cpp) | Write the persistent gripper model | `./mantis_maint_set_gripper_profile "$MANTIS_SOCKET" GRIPPER_A_V1` |

### Offline Kinematics (`kinematics/`, No Device Required)

Executable directory: `cd build/examples/kinematics`

| Source File | Function | Run Command |
| --- | --- | --- |
| [mantis_kinematics_fk.cpp](kinematics/mantis_kinematics_fk.cpp) | Compute offline forward kinematics and the rotation matrix | `./mantis_kinematics_fk` |
| [mantis_kinematics_ik_all.cpp](kinematics/mantis_kinematics_ik_all.cpp) | Compute all discrete IK solutions and their count | `./mantis_kinematics_ik_all` |
| [mantis_kinematics_ik_nearest.cpp](kinematics/mantis_kinematics_ik_nearest.cpp) | Find the IK solution nearest the seed and verify it with FK | `./mantis_kinematics_ik_nearest` |
| [mantis_kinematics_info_and_limits.cpp](kinematics/mantis_kinematics_info_and_limits.cpp) | Query the ABI, both models, and three-axis limits | `./mantis_kinematics_info_and_limits` |

### Offline Protocol Utilities (`protocol/`, No Device Required)

Executable directory: `cd build/examples/protocol`

| Source File | Function | Run Command |
| --- | --- | --- |
| [mantis_protocol_codec.cpp](protocol/mantis_protocol_codec.cpp) | Encode targets, decode snapshots, and map results | `./mantis_protocol_codec` |
| [mantis_protocol_line_reader.cpp](protocol/mantis_protocol_line_reader.cpp) | Handle fragmented input and recover from oversized lines and invalid bytes | `./mantis_protocol_line_reader` |

### Combined Workflows (`workflow/`, Device Connection Required)

Executable directory: `cd build/examples/workflow`

| Source File | Function | Run Command |
| --- | --- | --- |
| [mantis_workflow_cartesian_move.cpp](workflow/mantis_workflow_cartesian_move.cpp) | Increase tool_0 position by 5 mm along the base_link Z direction | `./mantis_workflow_cartesian_move "$MANTIS_SOCKET"` |
| [mantis_workflow_pick_and_place_demo.cpp](workflow/mantis_workflow_pick_and_place_demo.cpp) | Demonstrate an eight-step unloaded pick-and-place sequence with Gripper-A | `./mantis_workflow_pick_and_place_demo "$MANTIS_SOCKET"` |

## Control and Maintenance Boundaries

- Before motion, the device must be `READY`, feedback and diagnostics must be fresh, torque must be enabled on all four axes, and the arm must be stationary. The daemon enforces control admission, target limits, and runtime protection. A real arm must be securely mounted, the workspace and entire motion path checked, and an emergency stop available.
- `write()` submits targets through a non-blocking single-slot overwrite. `mantis_ctrl_move_j`, `mantis_ctrl_move_j_relative`, and `mantis_ctrl_gripper` use a 5 s lease and a target deadline 4 s in the future. After submission, they wait 50 ms, check `last_write_result()`, the session ID, and `sent_sequence()`, then report that the target was sent and call `release()`. Releasing the session holds the current position, so successful transmission does not guarantee target arrival; see `workflow/` for arrival waiting.
- Both workflows use a 5 s lease, a 4 s validity period for each target, and a 3.5 s transmission and arrival timeout. Each iteration checks feedback and renews the lease approximately every 20 ms. Arrival requires a new sample after submission, the transmitted sequence number, joint errors of at most `0.015 rad`, and velocities of at most `0.05 rad/s`. Normal completion calls `hold()` and `release()`.
- The Servo example submits targets at approximately 50 Hz and calls `keep_alive()` each iteration, with targets valid for 500 ms. J1 has an amplitude of `0.03 rad` and a period of 4 s. The lease renewal example separately demonstrates a 1 s lease renewed every 250 ms. The motion examples use `speed_native=300` and `acceleration_native=20`, which are native servo parameters, not rad/s and rad/s².
- Holding leaves the device stopped. Before subsequent motion, the operator must confirm the conditions, reset faults, and wait for `READY`. Mode switching follows `hold()` → query `hold_confirmed()` → `set_mode(expected, target)`. The mode belongs to the session and ends when the session is released.
- The torque, reset, gripper configuration, and raw maintenance examples each call their corresponding API once, report the reason on failure, and exit. On `BUSY`, confirm that the current operation has finished before running again. Reset uses the freshly queried `fault_nonce`; recheck the cause if the fault changes. Securely support the arm and payload before releasing torque.
- The daemon checks raw maintenance commands against the allowlist in `hardwared/src/runtime.rs`: `T=200..208`, `220..231`, `401..410`, `107`, `108`, `109`, `112`, `501`, `502`, `506`, and `600..605`. Specific arguments, side effects, and model support are defined by the firmware. `T409,cmd=0` in the table selects the serial control source.
- The gripper configuration example writes the specified model and queries `restart_required`. Afterwards, query `stored_gripper_profile`, restart as required by the device, and check the host hardware YAML. For both `GRIPPER_A_V1` and `LEGACY_GRIPPER_V1`, `0 rad` means closed and increasing angles mean opening.
- The Cartesian workflow solves position-only inverse kinematics and executes joint targets; it does not guarantee a straight end-effector path, a fixed orientation, or obstacle avoidance. The nearest IK solution is limited to a `0.15 rad` change per axis, and the FK position residual after arrival must be at most `0.01 m`. The pick-and-place workflow uses eight unloaded waypoints, requires Gripper-A, and starts with the first three axes near `{0,0,2.618}` rad, within `0.10 rad` per axis. Contact with a workpiece may prevent the gripper from reaching the closed angle, so waypoint arrival does not indicate grasp success. Before actual grasping, reteach the waypoints and add contact, force, and collision handling.

## Pseudo-Terminal Simulation

### 1. Start the Firmware Fixture

Terminal 1:

```bash
python3 tests/fake_firmware.py
```

Note the printed `/dev/pts/N` path. The fixture provides gradual position feedback and the main handshake, hold, reset, torque, gripper configuration, and control-source commands to verify IPC, sequence numbers, and the lifecycle. It does not simulate physical collisions or gripping force; other maintenance commands may return `E_UNSUPPORTED`.

### 2. Start the Daemon

In terminal 2, create a directory accessible only to the current user and prepare a simulation configuration that explicitly disables startup pose motion:

```bash
install -d -m 700 /tmp/mantis-examples
cat > /tmp/mantis-examples/hardware.yaml <<'YAML'
schema_version: 1
link3: 200
gripper: gripper_a
camera: orbbec_astra_stereo_s_u3
startup_ready_pose_enabled: false
simulation: true
YAML
./build/mantis-hardwared \
  --serial /dev/pts/N \
  --socket /tmp/mantis-examples/hardware.sock \
  --hardware /tmp/mantis-examples/hardware.yaml \
  --config config/hardwared.yaml
```

### 3. Run the Examples

Terminal 3:

```bash
export MANTIS_SOCKET=/tmp/mantis-examples/hardware.sock
./build/examples/read/mantis_read_status_loop "$MANTIS_SOCKET"
```

After observing `READY`, `fresh=1`, and `diagnostics_fresh=1`, press `Ctrl+C` to stop the query. The fixture enables torque by default and starts at `{0,0,2.618,0}` rad. Continue with:

```bash
./build/examples/read/mantis_read_joint_state_once "$MANTIS_SOCKET"
./build/examples/read/mantis_read_diagnostic_once "$MANTIS_SOCKET"
./build/examples/maintenance/mantis_maint_raw_json "$MANTIS_SOCKET" '{"T":409,"cmd":0}'
./build/examples/workflow/mantis_workflow_pick_and_place_demo "$MANTIS_SOCKET"
```

After a position-control, lease-renewal, or hold example exits, the device is held. Before running motion again, explicitly reset it and observe its return to readiness:

```bash
./build/examples/maintenance/mantis_maint_reset_fault "$MANTIS_SOCKET"
./build/examples/read/mantis_read_status_loop "$MANTIS_SOCKET"
```

Once the state returns to `READY` and feedback is fresh, press `Ctrl+C`, then choose one control program to run separately, for example:

```bash
./build/examples/control/mantis_ctrl_move_j_relative "$MANTIS_SOCKET"
```

Use the same reset and observation steps before subsequently running `mantis_ctrl_servo_stream`, `mantis_ctrl_switch_mode`, or `mantis_workflow_cartesian_move`. Stop Servo with `Ctrl+C`; the mode-switching example only demonstrates the switching sequence. Changing the gripper configuration or releasing torque changes the prerequisites for subsequent control, so check configuration matching, restart requirements, and torque state as appropriate.

### 4. Run the On-Demand Startup Example

Stop the daemon in terminal 2 while keeping the firmware fixture in terminal 1 running, then run:

```bash
./build/examples/maintenance/mantis_maint_open_start_if_missing \
  /tmp/mantis-examples/hardware.sock \
  ./build/mantis-hardwared \
  /tmp/mantis-examples/hardware.yaml \
  /dev/pts/N \
  config/hardwared.yaml
```

The example first attempts to connect to an existing instance. If none exists, it starts its own daemon and waits up to 20 s for readiness; the SDK cleans up the owned child process on exit. The default configuration may enable startup pose motion, so inspect the hardware YAML before running on a real arm. Finally, press `Ctrl+C` to exit the firmware fixture.

## Offline Verification

```bash
for program in ./build/examples/kinematics/* ./build/examples/protocol/*; do
  "$program" || exit 1
done
```

The kinematics examples demonstrate both `140 mm` and `200 mm` Link3 variants; the nearest-solution IK example requires an FK verification residual of at most `1e-9 m`. The line-by-line protocol example expects 2 received lines and 2 discarded lines. When `MANTIS_BUILD_KINEMATICS` is disabled, run only the programs under `build/examples/protocol/`.
