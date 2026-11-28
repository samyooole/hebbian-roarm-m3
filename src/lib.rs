//! Waveshare RoArm-M3 hardware access over the ESP32 JSON protocol.
//!
//! This crate owns the serial transport, the JSON request and response types,
//! the timing rules and the torque safety sequence. It does not own motion
//! planning, inverse kinematics, workspace checks or the RUA station.

#![doc = include_str!("../README.md")]

pub mod config;
pub mod driver;
pub mod error;
pub mod protocol;
pub mod transport;
mod worker;

pub use config::{ARM_JOINT_NAMES, DEFAULT_BAUD_RATE, GripperMapping, JointMapping, RoArmM3Config};
pub use driver::RoArmM3;
pub use error::{ConfigError, Error, ProtocolError, SafetyError, TransportError, WorkerError};
pub use protocol::{
    AckResponse, FEEDBACK_REQUEST, FEEDBACK_RESPONSE, FeedbackRequest, FeedbackResponse,
    GRIPPER_COMMAND, GripperGoal, JOINT_COMMAND, JointGoal, Request, Response, TORQUE_COMMAND,
    TorqueCommand,
};
pub use transport::{MockTransport, SerialTransport, Transport};
