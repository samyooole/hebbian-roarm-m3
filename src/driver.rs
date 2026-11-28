//! Public driver handle. It owns the worker thread and the latest-state cache.

use std::sync::mpsc::{RecvTimeoutError, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::config::RoArmM3Config;
use crate::error::{Error, WorkerError};
use crate::protocol::{FeedbackResponse, GripperGoal, JointGoal, Request, TorqueCommand};
use crate::transport::Transport;
use crate::worker::{Mailbox, Pending, Shared, Worker, lock};

/// A RoArm-M3 on a serial port.
pub struct RoArmM3 {
    mailbox: Arc<Mailbox>,
    shared: Arc<Mutex<Shared>>,
    join: Option<JoinHandle<()>>,
    maximum_state_age: Duration,
    command_timeout: Duration,
}

impl RoArmM3 {
    /// Open the port and start the I/O worker.
    ///
    /// # Errors
    /// The configuration is invalid or the worker thread cannot start.
    pub fn open<T: Transport + 'static>(
        config: RoArmM3Config,
        transport: T,
    ) -> Result<Self, Error> {
        config.validate()?;
        let mailbox = Arc::new(Mailbox::default());
        let shared = Arc::new(Mutex::new(Shared::default()));
        let worker = Worker::new(
            transport,
            Arc::clone(&mailbox),
            Arc::clone(&shared),
            config.read_timeout,
        );
        let join = thread::Builder::new()
            .name("roarm-m3-io".to_owned())
            .spawn(move || worker.run())
            .map_err(WorkerError::Spawn)?;
        Ok(Self {
            mailbox,
            shared,
            join: Some(join),
            maximum_state_age: config.maximum_state_age,
            command_timeout: config
                .read_timeout
                .saturating_mul(2)
                .saturating_add(config.write_timeout),
        })
    }

    /// The latest validated feedback, if it is not older than the configured
    /// limit.
    ///
    /// # Errors
    /// No state has arrived, the latest state is stale, or the worker is
    /// reporting a communication failure.
    pub fn read_feedback(&self) -> Result<FeedbackResponse, WorkerError> {
        let shared = lock(&self.shared);
        if let Some(latest) = &shared.latest {
            let age = latest.received_at.elapsed();
            if age <= self.maximum_state_age {
                return Ok(latest.feedback.clone());
            }
            return Err(WorkerError::StaleState { age });
        }
        if let Some(error) = &shared.last_error {
            return Err(WorkerError::Communication(error.clone()));
        }
        Err(WorkerError::NoState)
    }

    /// Post one request and wait until the worker has sent it and read its
    /// reply, or until a newer request replaces it.
    ///
    /// # Errors
    /// The worker stopped, a newer goal replaced this one, the wait timed out,
    /// or the request failed.
    pub fn command(&self, request: Request) -> Result<(), WorkerError> {
        let (reply, wait) = sync_channel(1);
        self.mailbox.post(Pending { request, reply })?;
        match wait.recv_timeout(self.command_timeout) {
            Ok(result) => result,
            Err(RecvTimeoutError::Disconnected) => Err(WorkerError::Superseded),
            Err(RecvTimeoutError::Timeout) => Err(WorkerError::CommandTimeout),
        }
    }

    /// # Errors
    /// The goal is invalid or the worker cannot send it.
    pub fn command_joints(
        &self,
        joints: [f64; 6],
        speed_steps_per_second: f64,
        acceleration: u8,
    ) -> Result<(), WorkerError> {
        let goal = JointGoal::new(joints, speed_steps_per_second, acceleration)?;
        self.command(Request::Joints(goal))
    }

    /// # Errors
    /// The goal is invalid or the worker cannot send it.
    pub fn command_gripper(
        &self,
        angle_radians: f64,
        speed_steps_per_second: f64,
        acceleration: u8,
    ) -> Result<(), WorkerError> {
        let goal = GripperGoal::new(angle_radians, speed_steps_per_second, acceleration)?;
        self.command(Request::Gripper(goal))
    }

    /// # Errors
    /// The worker cannot send the torque command.
    pub fn set_torque(&self, enabled: bool) -> Result<(), WorkerError> {
        self.command(Request::Torque(TorqueCommand::new(enabled)))
    }

    /// The time of the latest accepted state. This is useful for diagnostics.
    #[must_use]
    pub fn state_age(&self) -> Option<Duration> {
        lock(&self.shared)
            .latest
            .as_ref()
            .map(|latest| latest.received_at.elapsed())
    }
}

impl Drop for RoArmM3 {
    fn drop(&mut self) {
        self.mailbox.close();
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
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
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};
    use std::time::Instant;

    use super::*;
    use crate::error::TransportError;
    use crate::worker::lock;

    const FEEDBACK_SAMPLE: &str = r#"{"T":1051,"x":344.9311553,"y":4.762362463,"z":206.9881693,"tit":0.056757289,"b":0.013805827,"s":0,"e":1.61528177,"t":0.012271846,"r":-0.006135923,"g":3.130854788,"tB":-44,"tS":0,"tE":128,"tT":48,"tR":32,"torswitchB":1,"torswitchS":1,"torswitchE":1,"torswitchT":1,"torswitchR":1,"torswitchG":1,"v":1210}"#;

    #[derive(Clone, Default)]
    struct ReactiveTransport {
        state: Arc<Mutex<ReactiveState>>,
    }

    #[derive(Default)]
    struct ReactiveState {
        feedback: String,
        writes: Vec<String>,
        last_request: Option<String>,
        acknowledgements: VecDeque<String>,
        silent: bool,
    }

    impl ReactiveTransport {
        fn new(feedback: &str) -> Self {
            let transport = Self::default();
            lock(&transport.state).feedback = feedback.to_owned();
            transport
        }

        fn push_acknowledgement(&self, line: &str) {
            lock(&self.state)
                .acknowledgements
                .push_back(line.to_owned());
        }

        fn writes(&self) -> Vec<String> {
            lock(&self.state).writes.clone()
        }

        fn silence(&self) {
            lock(&self.state).silent = true;
        }
    }

    impl Transport for ReactiveTransport {
        fn write_line(&mut self, line: &str) -> Result<(), TransportError> {
            let mut state = lock(&self.state);
            state.writes.push(line.to_owned());
            state.last_request = Some(line.to_owned());
            Ok(())
        }

        fn read_line(&mut self, _timeout: Duration) -> Result<String, TransportError> {
            std::thread::sleep(Duration::from_millis(1));
            let mut state = lock(&self.state);
            if state.silent {
                return Err(TransportError::Timeout);
            }
            let last = state.last_request.clone().unwrap_or_default();
            if last.contains("\"T\":105") {
                return Ok(state.feedback.clone());
            }
            Ok(state
                .acknowledgements
                .pop_front()
                .unwrap_or_else(|| r#"{"T":0}"#.to_owned()))
        }
    }

    fn wait_for_feedback(arm: &RoArmM3) -> FeedbackResponse {
        let deadline = Instant::now() + Duration::from_secs(1);
        loop {
            match arm.read_feedback() {
                Ok(feedback) => return feedback,
                Err(error) if Instant::now() < deadline => {
                    let _ = error;
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(error) => panic!("{error}"),
            }
        }
    }

    #[test]
    fn the_worker_reads_and_validates_feedback() {
        let transport = ReactiveTransport::new(FEEDBACK_SAMPLE);
        let arm = RoArmM3::open(RoArmM3Config::new("/dev/fake"), transport.clone()).unwrap();
        let feedback = wait_for_feedback(&arm);
        assert!((feedback.elbow - 1.615_281_77).abs() < 1e-12);
        assert!(transport.writes().iter().any(|line| line == "{\"T\":105}"));
    }

    #[test]
    fn a_joint_command_is_written_after_the_worker_takes_it() {
        let transport = ReactiveTransport::new(FEEDBACK_SAMPLE);
        transport.push_acknowledgement(r#"{"T":1021}"#);
        let arm = RoArmM3::open(RoArmM3Config::new("/dev/fake"), transport.clone()).unwrap();
        wait_for_feedback(&arm);
        arm.command_joints([0.0, 0.1, 1.57, 0.0, 0.0, 1.2], 0.0, 10)
            .unwrap();
        let writes = transport.writes();
        assert!(writes.iter().any(|line| line.contains("\"T\":102")));
        assert!(writes.iter().any(|line| line.contains("\"spd\":0.0")));
    }

    #[test]
    fn a_torque_command_is_written() {
        let transport = ReactiveTransport::new(FEEDBACK_SAMPLE);
        transport.push_acknowledgement(r#"{"T":2101}"#);
        let arm = RoArmM3::open(RoArmM3Config::new("/dev/fake"), transport.clone()).unwrap();
        wait_for_feedback(&arm);
        arm.set_torque(true).unwrap();
        assert!(
            transport
                .writes()
                .iter()
                .any(|line| line == "{\"T\":210,\"cmd\":1}")
        );
    }

    #[test]
    fn old_state_is_refused() {
        let transport = ReactiveTransport::new(FEEDBACK_SAMPLE);
        let mut config = RoArmM3Config::new("/dev/fake");
        config.maximum_state_age = Duration::from_millis(5);
        let arm = RoArmM3::open(config, transport.clone()).unwrap();
        wait_for_feedback(&arm);
        transport.silence();
        std::thread::sleep(Duration::from_millis(20));
        assert!(matches!(
            arm.read_feedback(),
            Err(WorkerError::StaleState { .. })
        ));
    }

    #[test]
    fn dropping_the_driver_stops_the_worker() {
        let transport = ReactiveTransport::new(FEEDBACK_SAMPLE);
        let arm = RoArmM3::open(RoArmM3Config::new("/dev/fake"), transport).unwrap();
        wait_for_feedback(&arm);
        drop(arm);
    }
}
