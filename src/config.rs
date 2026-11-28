//! Per-arm serial settings, joint mapping and gripper mapping.

use std::time::Duration;

use crate::error::ConfigError;

/// Standard RoArm-M3 arm joint order, excluding the gripper.
pub const ARM_JOINT_NAMES: [&str; 5] = ["base", "shoulder", "elbow", "wrist_pitch", "wrist_roll"];

/// The stock firmware serial rate.
pub const DEFAULT_BAUD_RATE: u32 = 115_200;

/// One arm joint's mapping between the firmware angle and the URDF angle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointMapping {
    /// `1` or `-1`. The URDF angle is `sign * (firmware - offset)`.
    pub sign: i8,
    pub offset_radians: f64,
}

impl Default for JointMapping {
    fn default() -> Self {
        Self {
            sign: 1,
            offset_radians: 0.0,
        }
    }
}

impl JointMapping {
    #[must_use]
    pub fn to_urdf(&self, firmware_radians: f64) -> f64 {
        f64::from(self.sign) * (firmware_radians - self.offset_radians)
    }

    #[must_use]
    pub fn to_firmware(&self, urdf_radians: f64) -> f64 {
        f64::from(self.sign) * urdf_radians + self.offset_radians
    }
}

/// The gripper's mapping between the firmware angle and the URDF joint angle.
///
/// The stock firmware uses about `3.14` rad closed and `1.08` rad open. The
/// URDF uses `0` closed and `1.2` open. Both endpoints are per arm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GripperMapping {
    pub closed_firmware_radians: f64,
    pub open_firmware_radians: f64,
    pub closed_urdf_radians: f64,
    pub open_urdf_radians: f64,
}

impl Default for GripperMapping {
    fn default() -> Self {
        Self {
            closed_firmware_radians: std::f64::consts::PI,
            open_firmware_radians: 1.08,
            closed_urdf_radians: 0.0,
            open_urdf_radians: 1.2,
        }
    }
}

impl GripperMapping {
    #[must_use]
    pub fn firmware_span_radians(&self) -> f64 {
        self.open_firmware_radians - self.closed_firmware_radians
    }

    #[must_use]
    pub fn to_urdf(&self, firmware_radians: f64) -> f64 {
        self.closed_urdf_radians
            + (firmware_radians - self.closed_firmware_radians) / self.firmware_span_radians()
                * (self.open_urdf_radians - self.closed_urdf_radians)
    }

    #[must_use]
    pub fn to_firmware(&self, urdf_radians: f64) -> f64 {
        self.closed_firmware_radians
            + (urdf_radians - self.closed_urdf_radians)
                / (self.open_urdf_radians - self.closed_urdf_radians)
                * self.firmware_span_radians()
    }
}

/// One arm's hardware settings.
#[derive(Debug, Clone)]
pub struct RoArmM3Config {
    /// Stable USB serial device path.
    pub port: String,
    pub baud_rate: u32,
    /// Time allowed for one state reply.
    pub read_timeout: Duration,
    /// Time allowed for one command write.
    pub write_timeout: Duration,
    /// Oldest state the controller may act on.
    pub maximum_state_age: Duration,
    /// Time allowed for the arm to confirm a torque change.
    pub torque_confirm_timeout: Duration,
    /// Five arm joints in `ARM_JOINT_NAMES` order.
    pub joints: Vec<JointMapping>,
    pub gripper: GripperMapping,
    pub min_voltage_volts: f64,
    pub max_voltage_volts: f64,
}

impl RoArmM3Config {
    /// A stock-arm starting configuration. Measure the arm before using it on
    /// hardware.
    #[must_use]
    pub fn new(port: impl Into<String>) -> Self {
        Self {
            port: port.into(),
            baud_rate: DEFAULT_BAUD_RATE,
            read_timeout: Duration::from_millis(250),
            write_timeout: Duration::from_millis(100),
            maximum_state_age: Duration::from_millis(100),
            torque_confirm_timeout: Duration::from_secs(1),
            joints: vec![JointMapping::default(); ARM_JOINT_NAMES.len()],
            gripper: GripperMapping::default(),
            min_voltage_volts: 10.0,
            max_voltage_volts: 13.0,
        }
    }

    /// # Errors
    /// The port, rate, timeouts, joint count, joint mapping, gripper or voltage
    /// range cannot describe a usable arm.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.port.trim().is_empty() {
            return Err(ConfigError::EmptyPort);
        }
        if self.baud_rate == 0 {
            return Err(ConfigError::ZeroBaudRate);
        }
        if [
            self.read_timeout,
            self.write_timeout,
            self.maximum_state_age,
            self.torque_confirm_timeout,
        ]
        .iter()
        .any(Duration::is_zero)
        {
            return Err(ConfigError::ZeroTimeout);
        }
        if self.joints.len() != ARM_JOINT_NAMES.len() {
            return Err(ConfigError::JointCount {
                expected: ARM_JOINT_NAMES.len(),
                actual: self.joints.len(),
            });
        }
        for (index, joint) in self.joints.iter().enumerate() {
            if joint.sign != 1 && joint.sign != -1 {
                return Err(ConfigError::InvalidJointSign {
                    index,
                    sign: joint.sign,
                });
            }
            if !joint.offset_radians.is_finite() {
                return Err(ConfigError::NonFiniteJointOffset { index });
            }
        }
        let gripper = &self.gripper;
        if ![
            gripper.closed_firmware_radians,
            gripper.open_firmware_radians,
            gripper.closed_urdf_radians,
            gripper.open_urdf_radians,
        ]
        .iter()
        .all(|value| value.is_finite())
        {
            return Err(ConfigError::NonFiniteGripperMapping);
        }
        if gripper.firmware_span_radians().abs() <= f64::EPSILON
            || (gripper.open_urdf_radians - gripper.closed_urdf_radians).abs() <= f64::EPSILON
        {
            return Err(ConfigError::EmptyGripperRange);
        }
        if !(self.min_voltage_volts.is_finite()
            && self.max_voltage_volts.is_finite()
            && self.min_voltage_volts > 0.0
            && self.max_voltage_volts > 0.0)
        {
            return Err(ConfigError::NonFiniteVoltage);
        }
        if self.min_voltage_volts >= self.max_voltage_volts {
            return Err(ConfigError::EmptyVoltageRange);
        }
        Ok(())
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    reason = "Test assertions fail immediately on unexpected outcomes"
)]
mod tests {
    use super::*;

    #[test]
    fn the_stock_starting_configuration_is_valid() {
        RoArmM3Config::new("/dev/tty.usbserial-test")
            .validate()
            .unwrap();
    }

    #[test]
    fn joint_mapping_round_trips() {
        let mapping = JointMapping {
            sign: -1,
            offset_radians: 0.25,
        };
        let firmware = 0.7;
        let urdf = mapping.to_urdf(firmware);
        assert!((mapping.to_firmware(urdf) - firmware).abs() < 1e-12);
    }

    #[test]
    fn gripper_mapping_round_trips() {
        let mapping = GripperMapping::default();
        for urdf in [0.0, 0.6, 1.2] {
            let firmware = mapping.to_firmware(urdf);
            assert!((mapping.to_urdf(firmware) - urdf).abs() < 1e-12);
        }
    }

    #[test]
    fn invalid_configurations_are_refused() {
        let mut config = RoArmM3Config::new("");
        assert!(matches!(config.validate(), Err(ConfigError::EmptyPort)));
        config.port = "/dev/test".into();
        config.joints.pop();
        assert!(matches!(
            config.validate(),
            Err(ConfigError::JointCount { .. })
        ));
        config = RoArmM3Config::new("/dev/test");
        config.joints[0].sign = 2;
        assert!(matches!(
            config.validate(),
            Err(ConfigError::InvalidJointSign { .. })
        ));
        config = RoArmM3Config::new("/dev/test");
        config.gripper.open_firmware_radians = config.gripper.closed_firmware_radians;
        assert!(matches!(
            config.validate(),
            Err(ConfigError::EmptyGripperRange)
        ));
        config = RoArmM3Config::new("/dev/test");
        config.max_voltage_volts = config.min_voltage_volts;
        assert!(matches!(
            config.validate(),
            Err(ConfigError::EmptyVoltageRange)
        ));
    }
}
