# hebbian-roarm-m3

Hardware driver for the Waveshare RoArm-M3, for use with RUA.

Status: RUA integration. The transport, configuration, JSON codec, driver
handle, latest-state cache, preflight, enable and release checks exist. RUA has
a tagged driver configuration, a `Plant` adapter, a `GuardedArm` adapter and
station setup. Bench calibration is next.

- [Driver design](docs/design.md)
- [Hardware contract](docs/hardware-contract.md)
- [Open questions](docs/design.md#open-questions)

The target robot is the RoArm-M3, a 5+1 degree-of-freedom desktop arm with an
ESP32 controller and ST3215 serial bus servos. The arm exposes JSON commands
over USB serial or Wi-Fi. It is not a raw servo bus like the SO-101.

The crate does not need the physical arm until the bench step. The simulator
and the fake transport cover the protocol, timing and safety tests before that.

```sh
cargo test
cargo clippy --all-targets
```

Sources:

- [Waveshare RoArm-M3 wiki](https://www.waveshare.com/wiki/RoArm-M3)
- [RoArm-M3 JSON command reference](https://www.waveshare.com/wiki/RoArm-M3-S_JSON_Command_Meaning)
- [RoArm-M3 motion command reference](https://www.waveshare.com/wiki/RoArm-M3-S_Robotic_Arm_Control)
- [Waveshare ROS2 workspace](https://github.com/waveshareteam/roarm_ws)
- [LeRobot RoArm-M3 follower plugin](https://github.com/metrox-eth/lerobot_robot_roarm_m3)
