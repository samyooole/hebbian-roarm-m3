//! Error types shared by the crate.

use std::time::Duration;

/// The arm configuration cannot describe a usable hardware connection.
#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("the serial port is empty")]
    EmptyPort,
    #[error("the baud rate must be positive")]
    ZeroBaudRate,
    #[error("read, write, state-age and torque-confirm timeouts must be positive")]
    ZeroTimeout,
    #[error("the arm needs {expected} joint mappings, not {actual}")]
    JointCount { expected: usize, actual: usize },
    #[error("joint {index} has sign {sign}; use 1 or -1")]
    InvalidJointSign { index: usize, sign: i8 },
    #[error("joint {index} has a non-finite offset")]
    NonFiniteJointOffset { index: usize },
    #[error("the gripper mapping has a non-finite endpoint")]
    NonFiniteGripperMapping,
    #[error("the gripper firmware or URDF range is empty")]
    EmptyGripperRange,
    #[error("the voltage limits must be positive and finite")]
    NonFiniteVoltage,
    #[error("the minimum voltage must be below the maximum")]
    EmptyVoltageRange,
}

/// A JSON request or reply does not match the protocol.
#[derive(Debug, thiserror::Error)]
pub enum ProtocolError {
    #[error("invalid JSON: {0}")]
    Json(#[from] serde_json::Error),
    #[error("the reply has no T field")]
    MissingCommand,
    #[error("the command type {0} does not fit in 16 bits")]
    InvalidCommand(u64),
    #[error("expected command {expected}, got {actual}")]
    UnexpectedCommand { expected: u16, actual: u16 },
    #[error("{field} is not finite")]
    NonFinite { field: &'static str },
    #[error("{joint} torque switch is {value}; use 0 or 1")]
    InvalidTorqueSwitch { joint: &'static str, value: u8 },
    #[error("voltage {0} is not positive")]
    InvalidVoltage(f64),
    #[error("speed must be finite and nonnegative")]
    InvalidSpeed,
    #[error("acceleration {0} is outside 0..=254")]
    InvalidAcceleration(u8),
    #[error("torque command {0} is not 0 or 1")]
    InvalidTorqueCommand(u8),
}

/// The serial transport failed or a reply did not arrive.
#[derive(Debug, thiserror::Error)]
pub enum TransportError {
    #[error("serial I/O failed: {0}")]
    Io(#[from] std::io::Error),
    #[error("serial port failed: {0}")]
    Serial(#[from] serialport::Error),
    #[error("timed out waiting for a reply")]
    Timeout,
    #[error("the reply exceeds the {limit}-byte line limit")]
    LineTooLong { limit: usize },
    #[error("the reply is not valid UTF-8")]
    InvalidUtf8,
    #[error("a command contains a line break")]
    EmbeddedLineBreak,
    #[error("the serial port is closed")]
    Closed,
}

/// The I/O worker or the state cache cannot serve the request.
#[derive(Debug, thiserror::Error)]
pub enum WorkerError {
    #[error(transparent)]
    Protocol(#[from] ProtocolError),
    #[error(transparent)]
    Transport(#[from] TransportError),
    #[error("the worker stopped")]
    Stopped,
    #[error("a newer goal replaced this one")]
    Superseded,
    #[error("the worker did not take the goal in time")]
    CommandTimeout,
    #[error("no state has arrived yet")]
    NoState,
    #[error("the latest state is {age:?} old")]
    StaleState { age: Duration },
    #[error("the last request failed: {0}")]
    Communication(String),
    #[error("expected feedback, got acknowledgement {0}")]
    UnexpectedAck(u16),
    #[error("could not start the I/O worker: {0}")]
    Spawn(std::io::Error),
}

/// The enable, release or preflight sequence cannot prove a safe state.
#[derive(Debug, thiserror::Error)]
pub enum SafetyError {
    #[error(transparent)]
    Worker(#[from] WorkerError),
    #[error("the arm already has torque on before enable")]
    TorqueAlreadyOn,
    #[error("voltage {voltage_volts} V is outside {minimum_volts}..{maximum_volts} V")]
    VoltageOutOfRange {
        voltage_volts: f64,
        minimum_volts: f64,
        maximum_volts: f64,
    },
    #[error("the arm did not confirm torque {enabled} within {timeout:?}")]
    TorqueNotConfirmed { enabled: bool, timeout: Duration },
    #[error("the arm moved {drift_radians} rad during enable; the limit is {limit_radians} rad")]
    Drift {
        drift_radians: f64,
        limit_radians: f64,
    },
    #[error(
        "the arm moved {drift_radians} rad during enable and the release failed: {release_error}"
    )]
    DriftWithReleaseFailure {
        drift_radians: f64,
        limit_radians: f64,
        release_error: String,
    },
    #[error("the arm did not confirm release; it may still be powered: {0}")]
    ReleaseNotConfirmed(String),
    #[error("the enable drift limit must be positive and finite")]
    InvalidDriftLimit,
}

/// A crate-level error.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Config(#[from] ConfigError),
    #[error(transparent)]
    Protocol(#[from] ProtocolError),
    #[error(transparent)]
    Transport(#[from] TransportError),
    #[error(transparent)]
    Worker(#[from] WorkerError),
    #[error(transparent)]
    Safety(#[from] SafetyError),
}
