# RoArm-M3 hardware contract

Status: working note for the driver. No hardware measurements yet.

This note separates what the public sources state from what the arm must show.
The driver must not treat a source value as a measured value.

## When the real arm is needed

The physical arm is not needed for steps 1 to 7:

1. Crate skeleton.
2. JSON codec.
3. I/O worker.
4. Safety state machine.
5. RUA adapter.
6. Station factory and guard.
7. Fake-transport and replay tests.

The arm is needed at step 8, the bench run. The first hardware session must
answer the questions below before the driver enables torque.

A serial terminal can capture one `T=105` line before step 8. That capture is
useful, but it is not required to write the crate.

## Confirmed from public sources

| Item | Value | Source |
| --- | --- | --- |
| Arm joints | Base, shoulder, elbow, wrist pitch, wrist roll | Waveshare wiki |
| End joint | Gripper | Waveshare wiki |
| Servos | ST3215 serial bus servos, 4096 steps per turn | Waveshare wiki |
| Controller | ESP32-WROOM-32 on the General Driver Board | Waveshare wiki |
| Host link | USB serial through CP2102, or UART, or WiFi HTTP | Waveshare wiki |
| Stock serial rate | 115200 baud | Waveshare wiki |
| State read | `{"T":105}` | Waveshare wiki |
| All-joint command | `{"T":102,...}` | Waveshare wiki |
| Gripper command | `{"T":106,...}` | Waveshare wiki |
| Torque command | `{"T":210,"cmd":0}` or `{"T":210,"cmd":1}` | Waveshare wiki |
| Power | 7 to 12.6 V DC, 12 V 5 A recommended | Waveshare wiki |
| Payload | 0.2 kg at 0.5 m | Waveshare wiki |
| Feedback keys | `b`, `s`, `e`, `t`, `r`, `g`, `tB` to `tR`, `torswitchB` to `torswitchG`, `v` | Waveshare wiki |
| Gripper firmware range | About 3.14 rad closed, 1.08 rad open | Waveshare wiki |
| Boot behavior | All joints move to a middle pose at power-on | Waveshare wiki |

The stock bridge reports about 23 Hz of state reads at 115200 baud. Each SDK
call blocks for about 35 to 50 ms. A reflashed arm at 1 Mbps reports about
42 Hz. Those values come from the LeRobot follower notes, not from this arm.

## Must measure on this arm

- Exact firmware version and whether it acks `T=102`, `T=106` and `T=210`.
- Real state rate and command round-trip at 115200 baud.
- Whether `T=102` blocks, interpolates, or returns at once.
- Torque behavior. Does `T=210` apply to all joints? Does it return to the last
  goal or hold the measured pose?
- The power-on pose and its timing.
- Joint directions and zero offsets between firmware radians and the URDF.
- Safe joint limits. The wiki lists shoulder about ±1.57, elbow 0 to 3.14,
  wrist pitch ±1.57, roll ±3.14. The primitive model uses 0 to 2.95 for the
  elbow. Measure the real range.
- Gripper open and closed firmware angles on this gripper.
- Gripper force and whether the firmware reports a gripper load.
- The unit and range of `tB` to `tR`.
- Voltage at rest and under load.
- The USB adapter serial number, if any, and whether the ESP32 MAC is readable
  over serial.
- Behavior after an ESP32 reset or a USB disconnect.

## Command contract

Use only these commands for control:

```json
{"T":105}
{"T":102,"base":0,"shoulder":0,"elbow":1.57,"wrist":0,"roll":0,"hand":1.57,"spd":0,"acc":10}
{"T":106,"cmd":1.57,"spd":0,"acc":0}
{"T":210,"cmd":1}
```

Do not use `T=103`, `T=104`, `T=1041` or `T=123` for normal control. RUA owns
planning, inverse kinematics and joint limits.

One process owns the serial port. A second reader corrupts the JSON stream.

## Feedback contract

A state reply looks like this:

```json
{"T":1051,"x":344.93,"y":4.76,"z":206.99,"tit":0.0568,"b":0.0138,"s":0,"e":1.6153,"t":0.0123,"r":-0.0061,"g":3.1309,"tB":-44,"tS":0,"tE":128,"tT":48,"tR":32,"tG":-20,"torswitchB":1,"torswitchS":1,"torswitchE":1,"torswitchT":1,"torswitchR":1,"torswitchG":1,"v":1210}
```

The driver uses the joint angles, the loads, the torque switches and the
voltage. The `x`, `y`, `z` and `tit` values come from the vendor inverse
kinematics. Use them only as a sanity check.

The firmware reports positions, not velocities. The driver must estimate
velocities from timestamped samples. The estimate needs a low-pass filter and a
stale-sample guard.

## Safety contract

- Power-on moves the arm. Clear the workspace before power.
- Torque is all-joint. The driver cannot hold one joint and release another.
- There is no temperature feedback.
- There are no per-motor alarm bits.
- The stock kit has a power switch, not a safety-rated emergency stop. A
  physical stop on the 12 V supply is required for powered tests.
- A state older than the configured limit is a fault.
- A torque command without a matching `T=105` switch state is a fault.
- After an ESP32 reset, do not restore torque. Report a fault and wait for the
  operator.
- The guard must release all joints when the controller exits. Confirm the
  release with `T=105`.

## First hardware session

1. Put the arm on a clear table. Keep the payload off.
2. Power the arm and let the boot pose finish.
3. Connect USB. Confirm the port and 115200 baud.
4. Send `T=105` and record ten replies with timestamps.
5. Send `T=210,"cmd":0` and confirm every torque switch is off.
6. Move one joint by hand through its safe range and record the firmware angle.
7. Send small `T=102` goals with low speed and confirm the direction.
8. Record the gripper open and closed angles.
9. Send `T=210,"cmd":0` and confirm release.
10. Save the raw lines and the measured values.

Do not enable torque until the joint directions, limits and release path are
known.
