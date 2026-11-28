//! JSON requests and replies for the stock ESP32 firmware.

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use crate::error::ProtocolError;

pub const FEEDBACK_REQUEST: u16 = 105;
pub const FEEDBACK_RESPONSE: u16 = 1051;
pub const JOINT_COMMAND: u16 = 102;
pub const GRIPPER_COMMAND: u16 = 106;
pub const TORQUE_COMMAND: u16 = 210;

/// One request line. The transport adds the newline.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(untagged)]
pub enum Request {
    Joints(JointGoal),
    Feedback(FeedbackRequest),
    Gripper(GripperGoal),
    Torque(TorqueCommand),
}

impl Request {
    /// # Errors
    /// The request cannot be serialized.
    pub fn to_json(&self) -> Result<String, ProtocolError> {
        Ok(serde_json::to_string(self)?)
    }
}

/// `{"T":105}`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct FeedbackRequest {
    #[serde(rename = "T")]
    pub command: u16,
}

impl FeedbackRequest {
    #[must_use]
    pub fn new() -> Self {
        Self {
            command: FEEDBACK_REQUEST,
        }
    }
}

impl Default for FeedbackRequest {
    fn default() -> Self {
        Self::new()
    }
}

/// `{"T":102,...}`. The six angles are base, shoulder, elbow, wrist, roll and
/// gripper in radians.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct JointGoal {
    #[serde(rename = "T")]
    pub command: u16,
    pub base: f64,
    pub shoulder: f64,
    pub elbow: f64,
    pub wrist: f64,
    pub roll: f64,
    pub hand: f64,
    pub spd: f64,
    pub acc: u8,
}

impl JointGoal {
    /// # Errors
    /// An angle or speed is not finite, the speed is negative, or the
    /// acceleration is above 254.
    pub fn new(
        joints: [f64; 6],
        speed_steps_per_second: f64,
        acceleration: u8,
    ) -> Result<Self, ProtocolError> {
        let [base, shoulder, elbow, wrist, roll, hand] = joints;
        for (field, value) in [
            ("base", base),
            ("shoulder", shoulder),
            ("elbow", elbow),
            ("wrist", wrist),
            ("roll", roll),
            ("hand", hand),
        ] {
            finite(field, value)?;
        }
        if !speed_steps_per_second.is_finite() || speed_steps_per_second < 0.0 {
            return Err(ProtocolError::InvalidSpeed);
        }
        if acceleration > 254 {
            return Err(ProtocolError::InvalidAcceleration(acceleration));
        }
        Ok(Self {
            command: JOINT_COMMAND,
            base,
            shoulder,
            elbow,
            wrist,
            roll,
            hand,
            spd: speed_steps_per_second,
            acc: acceleration,
        })
    }
}

/// `{"T":106,...}`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct GripperGoal {
    #[serde(rename = "T")]
    pub command: u16,
    pub cmd: f64,
    pub spd: f64,
    pub acc: u8,
}

impl GripperGoal {
    /// # Errors
    /// The angle or speed is not finite, the speed is negative, or the
    /// acceleration is above 254.
    pub fn new(
        angle_radians: f64,
        speed_steps_per_second: f64,
        acceleration: u8,
    ) -> Result<Self, ProtocolError> {
        finite("cmd", angle_radians)?;
        if !speed_steps_per_second.is_finite() || speed_steps_per_second < 0.0 {
            return Err(ProtocolError::InvalidSpeed);
        }
        if acceleration > 254 {
            return Err(ProtocolError::InvalidAcceleration(acceleration));
        }
        Ok(Self {
            command: GRIPPER_COMMAND,
            cmd: angle_radians,
            spd: speed_steps_per_second,
            acc: acceleration,
        })
    }
}

/// `{"T":210,"cmd":0}` or `{"T":210,"cmd":1}`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct TorqueCommand {
    #[serde(rename = "T")]
    pub command: u16,
    pub cmd: u8,
}

impl TorqueCommand {
    #[must_use]
    pub fn new(enabled: bool) -> Self {
        Self {
            command: TORQUE_COMMAND,
            cmd: u8::from(enabled),
        }
    }

    /// # Errors
    /// The command value is not 0 or 1.
    pub fn enabled(self) -> Result<bool, ProtocolError> {
        match self.cmd {
            0 => Ok(false),
            1 => Ok(true),
            other => Err(ProtocolError::InvalidTorqueCommand(other)),
        }
    }
}

/// A parsed reply line.
#[derive(Debug, Clone, PartialEq)]
pub enum Response {
    Feedback(FeedbackResponse),
    Ack(AckResponse),
}

impl Response {
    /// Parse one JSON line. A `T` of 1051 is feedback. Every other `T` is an
    /// acknowledgement until the bench run records the real ack values.
    ///
    /// # Errors
    /// The line is not JSON, has no `T`, has a `T` above 65535, or does not
    /// match its reply type.
    pub fn parse(line: &str) -> Result<Self, ProtocolError> {
        let value: Value = serde_json::from_str(line)?;
        let command = value
            .get("T")
            .and_then(Value::as_u64)
            .ok_or(ProtocolError::MissingCommand)?;
        let command = u16::try_from(command).map_err(|_| ProtocolError::InvalidCommand(command))?;
        if command == FEEDBACK_RESPONSE {
            Ok(Self::Feedback(serde_json::from_value(value)?))
        } else {
            Ok(Self::Ack(serde_json::from_value(value)?))
        }
    }
}

/// A reply with a `T` that is not feedback.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct AckResponse {
    #[serde(rename = "T")]
    pub command: u16,
    #[serde(flatten)]
    pub fields: Map<String, Value>,
}

/// `{"T":1051,...}`.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct FeedbackResponse {
    #[serde(rename = "T")]
    pub command: u16,
    #[serde(default)]
    pub x: Option<f64>,
    #[serde(default)]
    pub y: Option<f64>,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub tit: Option<f64>,
    #[serde(rename = "b")]
    pub base: f64,
    #[serde(rename = "s")]
    pub shoulder: f64,
    #[serde(rename = "e")]
    pub elbow: f64,
    #[serde(rename = "t")]
    pub wrist: f64,
    #[serde(rename = "r")]
    pub roll: f64,
    #[serde(rename = "g")]
    pub gripper: f64,
    #[serde(rename = "tB")]
    pub load_base: f64,
    #[serde(rename = "tS")]
    pub load_shoulder: f64,
    #[serde(rename = "tE")]
    pub load_elbow: f64,
    #[serde(rename = "tT")]
    pub load_wrist: f64,
    #[serde(rename = "tR")]
    pub load_roll: f64,
    #[serde(rename = "tG", default)]
    pub load_gripper: Option<f64>,
    #[serde(rename = "torswitchB")]
    pub torque_base: u8,
    #[serde(rename = "torswitchS")]
    pub torque_shoulder: u8,
    #[serde(rename = "torswitchE")]
    pub torque_elbow: u8,
    #[serde(rename = "torswitchT")]
    pub torque_wrist: u8,
    #[serde(rename = "torswitchR")]
    pub torque_roll: u8,
    #[serde(rename = "torswitchG")]
    pub torque_gripper: u8,
    #[serde(rename = "v")]
    pub voltage_centivolts: f64,
}

impl FeedbackResponse {
    /// The five arm angles in base-to-tool order.
    #[must_use]
    pub fn arm_joints(&self) -> [f64; 5] {
        [self.base, self.shoulder, self.elbow, self.wrist, self.roll]
    }

    /// The five arm loads in base-to-tool order.
    #[must_use]
    pub fn arm_loads(&self) -> [f64; 5] {
        [
            self.load_base,
            self.load_shoulder,
            self.load_elbow,
            self.load_wrist,
            self.load_roll,
        ]
    }

    /// Torque switches in base, shoulder, elbow, wrist, roll, gripper order.
    #[must_use]
    pub fn torque_switches(&self) -> [u8; 6] {
        [
            self.torque_base,
            self.torque_shoulder,
            self.torque_elbow,
            self.torque_wrist,
            self.torque_roll,
            self.torque_gripper,
        ]
    }

    #[must_use]
    pub fn voltage_volts(&self) -> f64 {
        self.voltage_centivolts / 100.0
    }

    /// # Errors
    /// The command type is not feedback, a number is not finite, a torque
    /// switch is not 0 or 1, or the voltage is not positive.
    pub fn validate(&self) -> Result<(), ProtocolError> {
        if self.command != FEEDBACK_RESPONSE {
            return Err(ProtocolError::UnexpectedCommand {
                expected: FEEDBACK_RESPONSE,
                actual: self.command,
            });
        }
        for (field, value) in [
            ("base", self.base),
            ("shoulder", self.shoulder),
            ("elbow", self.elbow),
            ("wrist", self.wrist),
            ("roll", self.roll),
            ("gripper", self.gripper),
            ("load_base", self.load_base),
            ("load_shoulder", self.load_shoulder),
            ("load_elbow", self.load_elbow),
            ("load_wrist", self.load_wrist),
            ("load_roll", self.load_roll),
            ("voltage_centivolts", self.voltage_centivolts),
        ] {
            finite(field, value)?;
        }
        for (field, value) in [
            ("x", self.x),
            ("y", self.y),
            ("z", self.z),
            ("tit", self.tit),
            ("load_gripper", self.load_gripper),
        ] {
            if let Some(value) = value {
                finite(field, value)?;
            }
        }
        for (joint, value) in [
            ("base", self.torque_base),
            ("shoulder", self.torque_shoulder),
            ("elbow", self.torque_elbow),
            ("wrist", self.torque_wrist),
            ("roll", self.torque_roll),
            ("gripper", self.torque_gripper),
        ] {
            if value > 1 {
                return Err(ProtocolError::InvalidTorqueSwitch { joint, value });
            }
        }
        if self.voltage_centivolts <= 0.0 {
            return Err(ProtocolError::InvalidVoltage(self.voltage_centivolts));
        }
        Ok(())
    }
}

fn finite(field: &'static str, value: f64) -> Result<(), ProtocolError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(ProtocolError::NonFinite { field })
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::float_cmp,
    reason = "Test assertions fail immediately on unexpected outcomes"
)]
mod tests {
    use super::*;

    const FEEDBACK_SAMPLE: &str = r#"{"T":1051,"x":344.9311553,"y":4.762362463,"z":206.9881693,"tit":0.056757289,"b":0.013805827,"s":0,"e":1.61528177,"t":0.012271846,"r":-0.006135923,"g":3.130854788,"tB":-44,"tS":0,"tE":128,"tT":48,"tR":32,"torswitchB":1,"torswitchS":1,"torswitchE":1,"torswitchT":1,"torswitchR":1,"torswitchG":1,"v":1210}"#;

    #[test]
    fn requests_serialize_with_numeric_command_tags() {
        assert_eq!(
            serde_json::to_value(Request::Feedback(FeedbackRequest::new())).unwrap(),
            serde_json::json!({"T": 105})
        );
        assert_eq!(
            serde_json::to_value(Request::Joints(
                JointGoal::new([0.0, 0.1, 1.57, 0.0, 0.0, 1.2], 0.0, 10).unwrap()
            ))
            .unwrap(),
            serde_json::json!({
                "T": 102,
                "base": 0.0,
                "shoulder": 0.1,
                "elbow": 1.57,
                "wrist": 0.0,
                "roll": 0.0,
                "hand": 1.2,
                "spd": 0.0,
                "acc": 10
            })
        );
        assert_eq!(
            serde_json::to_value(Request::Gripper(GripperGoal::new(1.57, 0.0, 0).unwrap()))
                .unwrap(),
            serde_json::json!({"T": 106, "cmd": 1.57, "spd": 0.0, "acc": 0})
        );
        assert_eq!(
            serde_json::to_value(Request::Torque(TorqueCommand::new(true))).unwrap(),
            serde_json::json!({"T": 210, "cmd": 1})
        );
    }

    #[test]
    fn the_feedback_sample_parses_and_validates() {
        let Response::Feedback(feedback) = Response::parse(FEEDBACK_SAMPLE).unwrap() else {
            panic!("expected feedback");
        };
        feedback.validate().unwrap();
        assert!((feedback.base - 0.013_805_827).abs() < 1e-12);
        assert!((feedback.elbow - 1.615_281_77).abs() < 1e-12);
        assert!((feedback.gripper - 3.130_854_788).abs() < 1e-9);
        assert_eq!(feedback.arm_joints()[2], feedback.elbow);
        assert_eq!(feedback.arm_loads()[2], 128.0);
        assert_eq!(feedback.torque_switches(), [1, 1, 1, 1, 1, 1]);
        assert!((feedback.voltage_volts() - 12.1).abs() < 1e-12);
        assert!(feedback.load_gripper.is_none());
    }

    #[test]
    fn an_optional_gripper_load_is_accepted() {
        let line = FEEDBACK_SAMPLE.replace("\"tG\":", "\"unused\":");
        let line = line.replace("\"torswitchB\"", "\"tG\":-20,\"torswitchB\"");
        let Response::Feedback(feedback) = Response::parse(&line).unwrap() else {
            panic!("expected feedback");
        };
        assert_eq!(feedback.load_gripper, Some(-20.0));
    }

    #[test]
    fn a_non_feedback_reply_is_an_acknowledgement() {
        let Response::Ack(ack) = Response::parse(r#"{"T":1021,"ok":1}"#).unwrap() else {
            panic!("expected an acknowledgement");
        };
        assert_eq!(ack.command, 1021);
        assert_eq!(ack.fields["ok"], 1);
    }

    #[test]
    fn malformed_and_untyped_replies_are_refused() {
        assert!(matches!(Response::parse("{]"), Err(ProtocolError::Json(_))));
        assert!(matches!(
            Response::parse(r#"{"value":1}"#),
            Err(ProtocolError::MissingCommand)
        ));
        assert!(matches!(
            Response::parse(r#"{"T":70000}"#),
            Err(ProtocolError::InvalidCommand(70000))
        ));
    }

    #[test]
    fn invalid_feedback_is_refused() {
        let line = FEEDBACK_SAMPLE.replace("\"torswitchB\":1", "\"torswitchB\":2");
        let Response::Feedback(feedback) = Response::parse(&line).unwrap() else {
            panic!("expected feedback");
        };
        assert!(matches!(
            feedback.validate(),
            Err(ProtocolError::InvalidTorqueSwitch {
                joint: "base",
                value: 2
            })
        ));
    }

    #[test]
    fn invalid_goals_are_refused() {
        assert!(matches!(
            JointGoal::new([f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0], 0.0, 0),
            Err(ProtocolError::NonFinite { field: "base" })
        ));
        assert!(matches!(
            JointGoal::new([0.0; 6], -1.0, 0),
            Err(ProtocolError::InvalidSpeed)
        ));
        assert!(matches!(
            JointGoal::new([0.0; 6], 0.0, 255),
            Err(ProtocolError::InvalidAcceleration(255))
        ));
        assert!(matches!(
            GripperGoal::new(f64::INFINITY, 0.0, 0),
            Err(ProtocolError::NonFinite { field: "cmd" })
        ));
    }

    #[test]
    fn torque_commands_round_trip() {
        assert!(TorqueCommand::new(true).enabled().unwrap());
        assert!(!TorqueCommand::new(false).enabled().unwrap());
        assert!(matches!(
            TorqueCommand {
                command: TORQUE_COMMAND,
                cmd: 2
            }
            .enabled(),
            Err(ProtocolError::InvalidTorqueCommand(2))
        ));
    }
}
