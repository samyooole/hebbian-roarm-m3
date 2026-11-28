//! The single I/O thread and the latest-state cache.

use std::sync::mpsc::SyncSender;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use crate::error::WorkerError;
use crate::protocol::{FeedbackRequest, FeedbackResponse, Request, Response};
use crate::transport::Transport;

const ERROR_RETRY_DELAY: Duration = Duration::from_millis(10);
const FEEDBACK_POLL_DELAY: Duration = Duration::from_millis(1);

pub(crate) struct Latest {
    pub feedback: FeedbackResponse,
    pub received_at: Instant,
}

#[derive(Default)]
pub(crate) struct Shared {
    pub latest: Option<Latest>,
    pub last_error: Option<String>,
}

pub(crate) struct Pending {
    pub request: Request,
    pub reply: SyncSender<Result<(), WorkerError>>,
}

#[derive(Default)]
struct MailboxState {
    pending: Option<Pending>,
    closed: bool,
}

#[derive(Default)]
pub(crate) struct Mailbox {
    state: Mutex<MailboxState>,
}

impl Mailbox {
    pub(crate) fn post(&self, pending: Pending) -> Result<(), WorkerError> {
        let mut state = lock(&self.state);
        if state.closed {
            return Err(WorkerError::Stopped);
        }
        state.pending = Some(pending);
        Ok(())
    }

    pub(crate) fn take_pending(&self) -> Option<Pending> {
        lock(&self.state).pending.take()
    }

    pub(crate) fn is_closed(&self) -> bool {
        lock(&self.state).closed
    }

    pub(crate) fn close(&self) {
        let mut state = lock(&self.state);
        state.closed = true;
        state.pending = None;
    }
}

pub(crate) struct Worker<T> {
    transport: T,
    mailbox: Arc<Mailbox>,
    shared: Arc<Mutex<Shared>>,
    read_timeout: Duration,
}

impl<T: Transport> Worker<T> {
    pub(crate) fn new(
        transport: T,
        mailbox: Arc<Mailbox>,
        shared: Arc<Mutex<Shared>>,
        read_timeout: Duration,
    ) -> Self {
        Self {
            transport,
            mailbox,
            shared,
            read_timeout,
        }
    }

    pub(crate) fn run(mut self) {
        loop {
            if self.mailbox.is_closed() {
                return;
            }
            if let Some(pending) = self.mailbox.take_pending() {
                let result = self.request(&pending.request).map(|_| ());
                if let Err(error) = &result {
                    self.record_error(error);
                }
                let _ = pending.reply.send(result);
                if self.mailbox.is_closed() {
                    return;
                }
            }
            match self.request(&Request::Feedback(FeedbackRequest::new())) {
                Ok(Response::Feedback(feedback)) => match feedback.validate() {
                    Ok(()) => {
                        self.store(feedback);
                        std::thread::sleep(FEEDBACK_POLL_DELAY);
                    }
                    Err(error) => {
                        self.record_error(&WorkerError::from(error));
                        std::thread::sleep(ERROR_RETRY_DELAY);
                    }
                },
                Ok(Response::Ack(ack)) => {
                    self.record_error(&WorkerError::UnexpectedAck(ack.command));
                    std::thread::sleep(ERROR_RETRY_DELAY);
                }
                Err(error) => {
                    self.record_error(&error);
                    std::thread::sleep(ERROR_RETRY_DELAY);
                }
            }
        }
    }

    fn request(&mut self, request: &Request) -> Result<Response, WorkerError> {
        let line = request.to_json()?;
        self.transport.write_line(&line)?;
        let reply = self.transport.read_line(self.read_timeout)?;
        Ok(Response::parse(&reply)?)
    }

    fn store(&self, feedback: FeedbackResponse) {
        let mut shared = lock(&self.shared);
        shared.latest = Some(Latest {
            feedback,
            received_at: Instant::now(),
        });
        shared.last_error = None;
    }

    fn record_error(&self, error: &WorkerError) {
        lock(&self.shared).last_error = Some(error.to_string());
    }
}

pub(crate) fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}
