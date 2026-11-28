//! Error types shared by the crate.

/// The arm configuration cannot describe a usable hardware connection.
#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("the serial port is empty")]
    EmptyPort,
    #[error("the baud rate must be positive")]
    ZeroBaudRate,
    #[error("read, write and state-age timeouts must be positive")]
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

/// A crate-level error.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Config(#[from] ConfigError),
    #[error(transparent)]
    Transport(#[from] TransportError),
}
