//! Serial and test transports for the JSON request and response lines.

use std::collections::VecDeque;
use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serialport::SerialPort;

use crate::error::TransportError;

/// The longest reply line the transport accepts.
pub const DEFAULT_MAXIMUM_LINE_BYTES: usize = 8 * 1024;

/// One request and one response at a time.
pub trait Transport: Send {
    /// Write one JSON value followed by a newline.
    ///
    /// # Errors
    /// The port is closed, the write fails, or the line contains a break.
    fn write_line(&mut self, line: &str) -> Result<(), TransportError>;

    /// Read one newline-terminated JSON line, without the newline.
    ///
    /// # Errors
    /// The timeout expires, the line is too long, the port is closed, or the
    /// bytes are not valid UTF-8.
    fn read_line(&mut self, timeout: Duration) -> Result<String, TransportError>;
}

/// A serial port that frames JSON lines.
pub struct SerialTransport {
    port: Box<dyn SerialPort>,
    buffer: Vec<u8>,
    maximum_line_bytes: usize,
}

impl SerialTransport {
    /// # Errors
    /// The port cannot be opened at the requested rate.
    pub fn open(path: &str, baud_rate: u32, timeout: Duration) -> Result<Self, TransportError> {
        let port = serialport::new(path, baud_rate).timeout(timeout).open()?;
        Ok(Self {
            port,
            buffer: Vec::new(),
            maximum_line_bytes: DEFAULT_MAXIMUM_LINE_BYTES,
        })
    }
}

impl Transport for SerialTransport {
    fn write_line(&mut self, line: &str) -> Result<(), TransportError> {
        if line.contains(['\n', '\r']) {
            return Err(TransportError::EmbeddedLineBreak);
        }
        self.port.write_all(line.as_bytes())?;
        self.port.write_all(b"\n")?;
        self.port.flush()?;
        Ok(())
    }

    fn read_line(&mut self, timeout: Duration) -> Result<String, TransportError> {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(line) = take_line(&mut self.buffer, self.maximum_line_bytes)? {
                return Ok(line);
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(TransportError::Timeout);
            }
            self.port.set_timeout(remaining)?;
            let mut chunk = [0_u8; 256];
            match self.port.read(&mut chunk) {
                Ok(0) => return Err(TransportError::Timeout),
                Ok(count) => self.buffer.extend_from_slice(&chunk[..count]),
                Err(error)
                    if matches!(
                        error.kind(),
                        std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                    ) =>
                {
                    return Err(TransportError::Timeout);
                }
                Err(error) => return Err(error.into()),
            }
        }
    }
}

fn take_line(
    buffer: &mut Vec<u8>,
    maximum_line_bytes: usize,
) -> Result<Option<String>, TransportError> {
    if let Some(position) = buffer.iter().position(|byte| *byte == b'\n') {
        let mut line: Vec<u8> = buffer.drain(..=position).collect();
        line.pop();
        if line.last() == Some(&b'\r') {
            line.pop();
        }
        return String::from_utf8(line)
            .map(Some)
            .map_err(|_| TransportError::InvalidUtf8);
    }
    if buffer.len() > maximum_line_bytes {
        return Err(TransportError::LineTooLong {
            limit: maximum_line_bytes,
        });
    }
    Ok(None)
}

/// A transport for tests. It returns queued lines and records every write.
#[derive(Debug, Clone, Default)]
pub struct MockTransport {
    state: Arc<Mutex<MockState>>,
}

#[derive(Debug, Default)]
struct MockState {
    responses: VecDeque<String>,
    writes: Vec<String>,
    closed: bool,
}

impl MockTransport {
    #[must_use]
    pub fn new(responses: impl IntoIterator<Item = impl Into<String>>) -> Self {
        let transport = Self::default();
        for response in responses {
            transport.push_response(response);
        }
        transport
    }

    pub fn push_response(&self, response: impl Into<String>) {
        self.state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .responses
            .push_back(response.into());
    }

    #[must_use]
    pub fn written_lines(&self) -> Vec<String> {
        self.state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .writes
            .clone()
    }

    #[must_use]
    pub fn remaining_responses(&self) -> usize {
        self.state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .responses
            .len()
    }

    pub fn close(&self) {
        self.state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .closed = true;
    }
}

impl Transport for MockTransport {
    fn write_line(&mut self, line: &str) -> Result<(), TransportError> {
        if line.contains(['\n', '\r']) {
            return Err(TransportError::EmbeddedLineBreak);
        }
        let mut state = self
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if state.closed {
            return Err(TransportError::Closed);
        }
        state.writes.push(line.to_owned());
        Ok(())
    }

    fn read_line(&mut self, _timeout: Duration) -> Result<String, TransportError> {
        let mut state = self
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if state.closed {
            return Err(TransportError::Closed);
        }
        state.responses.pop_front().ok_or(TransportError::Timeout)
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
    fn a_mock_transport_records_requests_and_returns_replies_in_order() {
        let mut transport = MockTransport::new(["{\"T\":1051}", "{\"T\":1051}"]);
        transport.write_line("{\"T\":105}").unwrap();
        assert_eq!(transport.read_line(Duration::ZERO).unwrap(), "{\"T\":1051}");
        assert_eq!(transport.read_line(Duration::ZERO).unwrap(), "{\"T\":1051}");
        assert!(matches!(
            transport.read_line(Duration::ZERO),
            Err(TransportError::Timeout)
        ));
        assert_eq!(transport.written_lines(), ["{\"T\":105}"]);
    }

    #[test]
    fn a_closed_mock_transport_refuses_io() {
        let mut transport = MockTransport::default();
        transport.close();
        assert!(matches!(
            transport.write_line("{}"),
            Err(TransportError::Closed)
        ));
        assert!(matches!(
            transport.read_line(Duration::ZERO),
            Err(TransportError::Closed)
        ));
    }

    #[test]
    fn line_framing_accepts_partial_reads_and_strips_carriage_returns() {
        let mut buffer = b"{\"T\":1051".to_vec();
        assert!(take_line(&mut buffer, 32).unwrap().is_none());
        buffer.extend_from_slice(b"}\r\n{\"T\":1051}");
        assert_eq!(
            take_line(&mut buffer, 32).unwrap().as_deref(),
            Some("{\"T\":1051}")
        );
        assert_eq!(buffer, b"{\"T\":1051}");
    }

    #[test]
    fn line_framing_refuses_an_overlong_line() {
        let mut buffer = vec![b'x'; 33];
        assert!(matches!(
            take_line(&mut buffer, 32),
            Err(TransportError::LineTooLong { limit: 32 })
        ));
    }

    #[test]
    fn a_request_cannot_inject_another_line() {
        let mut transport = MockTransport::default();
        assert!(matches!(
            transport.write_line("{\"T\":105}\n{\"T\":210}"),
            Err(TransportError::EmbeddedLineBreak)
        ));
    }
}
