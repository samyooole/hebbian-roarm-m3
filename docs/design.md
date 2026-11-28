# RoArm-M3 driver design for RUA

Status: RUA adapter and station integration. The transport, configuration,
JSON codec, driver handle, latest-state cache, preflight, enable and release
checks exist. RUA has a tagged driver configuration, a `Plant` adapter, a
`GuardedArm` adapter and station setup. The bench calibration is next. The bench
step is the first step that needs the physical arm. See
[the hardware contract](hardware-contract.md).

## Purpose

This document describes how to run RUA on the Waveshare RoArm-M3. It covers the
driver boundary, the safety model, the RUA changes, the robot model, the
calibration data and the test plan.

The short version: the RoArm-M3 is a different class of hardware from the
SO-101. The SO-101 driver talks to servo registers on a serial bus. The RoArm-M3
has an ESP32 controller that owns the servo bus and exposes a JSON command
protocol. RUA must talk to the ESP32, not to the servos.

## What the robot is

| Property | Value |
| --- | --- |
| Arm joints | Five: base, shoulder, elbow, wrist, roll |
| End joint | One gripper |
| Reach | About 1 m workspace diameter |
| Payload | 0.2 kg at 0.5 m from the base |
| Servos | ST3215 serial bus servos, 12-bit magnetic encoder, 4096 steps per revolution |
| Controller | ESP32-WROOM-32 on the General Driver Board for Robots |
| Host link | USB serial through CP2102, or UART, or WiFi HTTP |
| Stock serial rate | 115200 baud |
| Power | 7 to 12.6 V DC, 12 V 5 A recommended |
| Claimed repeatability | 0.088 degrees |

The arm uses five arm joints plus one gripper joint. The base turns 360
degrees. The shoulder, elbow and wrist each have about 180 degrees of travel.
The roll joint turns 360 degrees. The gripper has about 135 degrees of travel.

The vendor firmware moves all joints to a middle pose at power-on. The host
does not command this move and cannot prevent it.

## Why this driver is different

The SO-101 stack has three layers:

1. The `hebbian-so101` crate owns the Feetech bus, encoder units, preflight,
   torque state and recovery.
2. The RUA adapter in `server-core/src/so101/driver.rs` implements the `Plant`
   trait.
3. The guard in `server-core/src/guard.rs` uses a `GuardedArm` implementation
   for the same hardware type.

The RoArm-M3 collapses layers one and two. The ESP32 owns the servos. The host
gets joint angles, loads, torque switches and voltage through JSON. It does not
get raw encoder values, servo registers, temperatures or per-motor alarms.

The new driver is therefore a protocol client with a safety wrapper. It is not
a servo bus driver.

## Recommended boundary

Use the stock ESP32 JSON protocol over USB serial. Keep the stock firmware for
the first milestone.

The driver uses four command types:

| Purpose | Command | Notes |
| --- | --- | --- |
| Read state | `{"T":105}` | Returns joint angles, tool pose, loads, torque switches and voltage |
| Set all arm joints | `{"T":102,...}` | Sends base, shoulder, elbow, wrist, roll and gripper in radians |
| Set the gripper | `{"T":106,...}` | Sends the gripper angle only |
| Set torque | `{"T":210,"cmd":1}` or `{"T":210,"cmd":0}` | Applies to all joints together |

Do not use the vendor inverse kinematics commands (`T=103`, `T=104`, `T=1041`)
for normal control. RUA already owns inverse kinematics, trajectory planning,
collision checks and joint limits. Two planners in one control path make the
outcome hard to predict.

Use `T=102` for the arm joints and `T=106` for gripper-only moves. Use `T=105`
for feedback. Use `T=210` only for enable and release.

## Timing

The stock protocol is slow. The LeRobot RoArm-M3 plugin reports about 23 Hz of
state reads at 115200 baud on stock firmware. It reports about 42 Hz after a
firmware change to 1 Mbps. Each SDK call blocks for about 35 to 50 ms.

A 50 Hz control loop is not possible with the stock firmware. The first RUA
profile must use 20 Hz. A reflashed arm can use 30 Hz. RUA does not need 50 Hz
for inverse-kinematics moves, but lower rates change the tracking and settle
values in the profile.

The driver must not perform one blocking read and one blocking write in the RUA
control cycle. That pattern gives about 10 to 14 Hz. Use one I/O worker thread
per arm with one request in flight:

1. The worker polls `T=105` continuously.
2. The worker keeps the latest state with a receive timestamp.
3. `Plant::read_feedback_into` copies the latest state into the RUA buffers.
4. `Plant::command` posts the new joint goal to the worker and waits for the
   write to complete, not for the arm to arrive.
5. The worker sends `T=102` between state reads.
6. The goal queue has a depth of one. A new goal replaces an unsent old goal.

The state age must be part of the safety check. A state older than a configured
limit is a communication fault, not a valid measurement. Start with a 100 ms
limit at 20 Hz. Measure the real value on the arm.

The RUA control frequency, loop deadline, following lag and static margin must
come from measurements on the real arm. Do not copy the SO-101 values. The
vendor path limits the arm to roughly 30 degrees per second, which is about
0.52 rad/s. The SO-101 profile allows 2.5 rad/s.

The default speed and acceleration fields in `T=102` are a single scalar for
all joints. RUA has per-joint speed limits. The driver cannot express them in
the vendor protocol. Use small streamed steps with `spd=0` and `acc` set from
the profile, then measure the result. If the vendor ramp fights the RUA
trajectory, send a conservative scalar speed that matches the slowest joint.

Do not use WiFi HTTP for control. It adds variable latency and hides packet
loss.

### Control frequency versus feedback rate

The hidden servo bus does not set the host control frequency by itself. The
servos keep their own fast position loop inside the ESP32. The host does not
see that loop and does not tune it.

Three rates matter:

| Rate | Stock value | Limit |
| --- | --- | --- |
| Servo position loop | Not exposed | Internal to the ESP32 and the servos |
| Host feedback rate | About 23 Hz | 115200 baud and one request at a time |
| RUA outer loop | 20 Hz target | Feedback age of about 43 ms |

RUA can compute setpoints faster than the feedback rate, but that adds no new
information. A 50 Hz RUA loop on stock hardware acts on 43 ms old state. The
control loop then reports a precision that the hardware does not provide. Set
the outer loop near the feedback rate.

A naive driver that does one blocking read and one blocking write per cycle
runs at about 10 to 14 Hz. The worker thread design avoids that, but it does
not remove the feedback age. Command-to-motion latency adds more delay because
the firmware ramps each joint. The usable closed-loop bandwidth is therefore
lower than the outer loop rate. Tight tracking at 20 Hz is not realistic. Pick
and place at about 30 degrees per second is realistic.

A 1 Mbps firmware change raises the feedback rate to about 42 Hz. A 30 Hz outer
loop is then possible. A direct servo bus or a custom binary firmware can reach
50 to 100 Hz, but that is a hardware or firmware project, not a configuration
change.

The simulator must model the 43 ms state delay and the command ramp. A MuJoCo
model that runs at 500 Hz will hide the real limit and produce a controller
that is tuned for hardware that does not exist.

## Safety model

The stock firmware gives less safety information than the SO-101. The design
must state these limits in the profile and the user guide.

- Power-on pose: the arm moves to its middle pose at power-on. The operator
  must clear the workspace before power. RUA cannot hold the last pose across a
  power cycle.
- Torque control is all-joint. RUA can enable and release all joints together.
  It cannot hold one joint and release another.
- There is no temperature feedback. The driver leaves the temperature array
  empty. The servo must protect itself.
- There are no per-motor fault bits. The driver can report voltage and torque
  state. It can synthesize a fault when a torque switch disagrees with the
  command.
- The load values `tB` to `tR` are available for the five arm joints. The
  gripper load is not in the documented feedback. The unit is not documented in
  a form that maps to newton metres. Set the effort limits from a bench
  measurement, not from a guess.
- The stock kit has a power switch, not a safety-rated emergency stop. Any
  powered test must use a physical emergency stop on the 12 V supply.
- The ESP32 can reset without the host. A reset can drop torque or start the
  power-on pose. The driver must treat a sudden torque change, a voltage step
  or a missing state as a fault.

Enable sequence:

1. Read `T=105` and make sure that every torque switch is off.
2. Read again and make sure that the joints did not move beyond the preflight
   drift limit.
3. Send `T=210` with `cmd=1`.
4. Read `T=105` and make sure that every torque switch is on.
5. Read again and make sure that the joints did not move beyond the enable
   drift limit.

Release sequence:

1. Send `T=210` with `cmd=0`.
2. Read `T=105` and make sure that every torque switch is off.
3. Report a failure if the switches stay on. The arm can still be powered.

The guard uses the same serial port after the controller exits. It sends
`T=210` with `cmd=0`, reads `T=105`, and confirms that the torque switches are
off. The guard must not open the port while the controller owns it. One process
per serial port is a hard rule in the vendor and LeRobot notes. A second reader
corrupts the JSON stream.

## RUA changes

The new repository `hebbian-roarm-m3` holds the protocol client and its tests.
The RUA repository holds a thin adapter. The control loop, planner, inverse
kinematics, collision checks, station API and SDKs do not change for the first
milestone.

Changes in RUA:

1. Add a dependency on `hebbian-roarm-m3`, pinned by revision, as RUA does for
   `hebbian-so101`.
2. Add `server-core/src/roarm_m3/` with the `Plant` implementation, the
   `GuardedArm` implementation, the configuration builder and the discovery
   helpers.
3. Change the controller configuration contract from one `feetech` field to a
   tagged driver section. A second optional field will make the contract
   ambiguous. The tagged form is `driver.kind` plus driver fields. Regenerate
   the contracts and schemas with `uv run rua-dev contracts`.
4. Add `DriverKind::RoArmM3` and a `RoArmM3Settings` type to the profile
   loader.
5. Add a `PlantSelection::RoArmM3` branch to the station, plus the guard
   closure and the maintenance commands.
6. Add a profile and robot assets.
7. Add tests for the protocol, the profile, the guard and the controller.
8. Keep the learned policy out of the first milestone. The existing policy
   runtime is tied to five SO-101 joints, 50 Hz and a specific ONNX contract.
   A RoArm policy needs a separate observation and action contract.

The `Plant` trait already hides the hardware difference. The `Feedback` type
needs no new fields for the first milestone. The temperature and environment
arrays stay empty. The gripper angle is mapped into the URDF joint angle.

## Configuration shape

The profile needs a new driver section. The exact field names will follow the
existing style, but the content is:

| Setting | Purpose |
| --- | --- |
| `port` | Stable USB serial device path |
| `baud_rate` | 115200 for stock firmware, 1000000 for a reflashed arm |
| `state_timeout_seconds` | Oldest state the controller can act on |
| `command_timeout_seconds` | Time allowed for one serial write |
| `joint_signs` | Direction of each firmware joint in the URDF frame |
| `joint_offsets_radians` | Firmware zero to URDF zero for each joint |
| `gripper_closed_firmware_radians` | Firmware angle for a closed jaw |
| `gripper_open_firmware_radians` | Firmware angle for an open jaw |
| `min_voltage_volts` | Brownout floor |
| `max_voltage_volts` | Supply ceiling |
| `max_state_age_seconds` | Communication fault threshold |

The profile also carries the values that every RUA arm needs: control rate,
tracking limits, trajectory limits, motion limits, enable checks, guard timings,
surface guard, self-collision settings and effort limits.

The control rate starts at 20 Hz. The loop deadline starts at 0.25 s. The guard
heartbeat timeout starts at 1 s. The following lag starts high and is reduced
after measurement. The exact values need bench data.

## Existing MJCF models

Two public MuJoCo models exist. Both are Apache-2.0 for the model file.

| Source | Content | Status |
| --- | --- | --- |
| `metrox-eth/lerobot_robot_roarm_m3`, `sim/roarm_m3_gripper_b.xml` | Five arm joints, a seven-joint parallel-jaw gripper, position actuators and real arm geometry | The XML compiles only after the arm meshes and the gripper B meshes are present |
| `SamKo88927/roarm-mcp`, `model.py`, `build_mjcf()` | Five arm joints plus one gripper joint, built from boxes and cylinders | Compiles with no external assets |

The metrox model is the better visual and kinematic model. It uses the vendor
arm meshes, which `fetch_meshes.sh` downloads from the Waveshare ROS2 workspace.
The gripper body and lever meshes are not redistributed. They must be exported
from the Waveshare gripper STEP file. The model has no equality constraints, so
the gripper joints must be posed by the script, not by one actuator. The model
has a single dummy gripper joint as well, so it can serve a six-joint RUA plant
after the unused gripper B subtree is removed.

The roarm-mcp model is the faster starting point. It has no external assets, it
compiles immediately, and its joint set already matches the RUA shape of five
arm joints plus one gripper joint. It uses simple geometry, so it is useful for
controller and transport tests, not for visual fidelity. The author reports a
tool position match to the firmware within 3 mm at three poses on one arm.

I compiled both forms in a temporary checkout. The primitive model gives six
joints and six actuators. The metrox arm-only form, with the gripper B subtree
and its missing meshes removed, also gives six joints and six actuators.

The vendor ROS2 workspace has a xacro and a Gazebo model, not an MJCF. A direct
URDF to MJCF conversion is a third option if the RUA team wants one model that
comes from the vendor description.

For the first RUA simulation profile, use the primitive model. It tests the
plant contract, the joint order, the gripper mapping and the controller timing
without asset work. Use the metrox model for the gripper kinematics check after
the missing meshes are available.

## Robot model

The Waveshare ROS2 workspace has a RoArm-M3 xacro, meshes and a MoveIt
configuration. The LeRobot plugin has a MuJoCo model with a more exact
parallelogram gripper.

The first RUA model can use the Waveshare arm and a simple gripper. The model
must fix these issues:

1. Convert the xacro to a static URDF. RUA reads URDF files.
2. Replace the zero `effort` and `velocity` limits. RUA uses its own effort and
   speed settings, but a zero value in the file is still misleading.
3. Choose joint names. The vendor names are `base_link_to_link1`, and so on.
   Short names are easier to read in RUA profiles and traces. Rename them in
   the RUA model, or map them in the configuration builder.
4. Add a tool frame on the gripper. The vendor `hand_tcp` frame is fixed to
   `link5`, so it ignores the gripper joint. A grasp needs a frame on the
   gripper or the jaw.
5. Model both jaws, or document the one-jaw simplification. The vendor xacro
   uses one `gripper_link`. The real gripper is a parallel jaw mechanism.
6. Resolve the elbow range. The vendor URDF uses -1.0 to 2.95 rad. The wiki
   text uses 0 to 3.14 rad. Use the measured safe range.
7. Keep the base joint in the -pi to pi range. RUA uses finite joint limits.
   The base can turn several times, but multi-turn commands need a separate
   design.

The gripper angle has two conventions. The firmware uses about 3.14 rad for
closed and 1.08 rad for open. The vendor URDF uses 0 to 1.5 rad. The driver
must map one to the other with a fixed affine map, and the profile must store
the measured endpoints for the arm. The LeRobot notes give 115 degrees as an
open value on one rig, so the endpoints are not constant across arms.

## Calibration

The robot needs per-arm data:

- Serial port.
- Arm identifier. Use the ESP32 MAC if the firmware exposes it. Otherwise use
  a user label and the port.
- Joint signs and offsets between the firmware angle and the URDF angle.
- Gripper open and closed angles.
- Measured speed, following lag and static margin.
- Voltage limits.

RUA stores per-arm data outside the repository. The SO-101 pattern uses
`arms/<serial>/` with a setup file and a calibration file. The RoArm-M3 needs a
similar local directory. The shipped profile holds safe defaults. The local
file holds the measured values.

The factory calibration can be a good starting point because the servos use
magnetic encoders. It is not a substitute for a check on the actual arm. The
power-on pose is the firmware zero, and the URDF zero can differ.

## Tests and acceptance

Protocol tests:

- Line framing with partial reads and multiple messages in one read.
- Invalid JSON, missing fields, unknown fields and wrong types.
- Timeout and reconnect.
- One request in flight. No interleaved responses.
- Goal replacement. An old unsent goal is dropped.

Driver tests with a fake ESP32:

- Feedback mapping for all joints, loads, torque switches and voltage.
- Torque enable and release sequences.
- State age rejection.
- Gripper mapping.
- Fault on a torque switch mismatch.

RUA tests:

- Profile parsing and validation.
- `Plant` behavior with the no-physics stand-in.
- Guard takeover and release.
- Controller start, move, stop and fault paths.

Hardware acceptance:

- 20 Hz control with a state age under 100 ms at 115200 baud.
- 30 Hz control at 1 Mbps if the firmware is reflashed.
- Release confirmed within 1 s after a controller exit.
- No corrupted JSON over a one-hour run.
- Repeatability at a fixed pose.
- Tracking error over the full safe range.
- Voltage sag and servo heating under a load near the rated 0.2 kg.
- Gripper force and slip on the intended objects.

The 0.088 degree repeatability claim is a vendor value. Measure it on the arm.

## Milestones

| Milestone | Content | Estimate |
| --- | --- | --- |
| 1 | Protocol client, fake ESP32, framing and timeout tests | 3 to 5 days |
| 2 | RUA adapter, tagged configuration, profile, stand-in run | 1 week |
| 3 | Real arm joint control, enable, release and guard | 1 week |
| 4 | URDF, meshes, tool frame and calibration | 1 week |
| 5 | Timing improvement at 1 Mbps, if needed | 3 to 5 days |
| 6 | Learned policy contract and training | Separate project |

These estimates assume that the stock firmware stays in place for milestones 1
to 4.

## Risks

- Timing is the main risk. The stock protocol can be too slow for a responsive
  controller and a guard.
- The power-on pose is a hazard that the host cannot control.
- The opaque firmware hides servo faults and temperature.
- The vendor model and the real gripper do not match exactly.
- Firmware revisions can change the JSON fields.
- USB serial adapters and cables can corrupt the stream. The LeRobot notes
  report this problem at 1 Mbps.
- The arm has a low payload and a low speed. Do not reuse SO-101 limits.

## Open questions

1. Is the arm the RoArm-M3-S or the RoArm-M3-Pro? The Pro uses metal servo
   housings on most joints.
2. Which gripper variant is on the arm?
3. Is the firmware stock at 115200 baud, or already reflashed to 1 Mbps?
4. Is the arm in the photo the same unit? The photo shows a black arm with a
   driver board at the base. The RoArm-M3 matches that layout, but the model
   label is not readable.
5. Does the firmware expose a version or boot identifier? The driver needs a
   way to detect a reset.
6. What is the load unit for `tB` to `tR`? RUA needs it for effort limits.
7. Is a physical emergency stop available, or must one be added to the 12 V
   supply?
8. Is the first target inverse-kinematics control, or a learned policy?

## Sources

- [Waveshare RoArm-M3 wiki](https://www.waveshare.com/wiki/RoArm-M3)
- [RoArm-M3 JSON command reference](https://www.waveshare.com/wiki/RoArm-M3-S_JSON_Command_Meaning)
- [RoArm-M3 motion command reference](https://www.waveshare.com/wiki/RoArm-M3-S_Robotic_Arm_Control)
- [Waveshare ROS2 workspace](https://github.com/waveshareteam/roarm_ws)
- [Waveshare RoArm-M3 URDF](https://github.com/waveshareteam/roarm_ws/blob/ros2-humble/src/roarm_main/roarm_description/urdf/roarm_m3/roarm_m3.xacro)
- [LeRobot RoArm-M3 follower plugin](https://github.com/metrox-eth/lerobot_robot_roarm_m3)
- [RUA architecture](https://github.com/Hebbian-Robotics/rua/blob/main/docs/architecture.md)
