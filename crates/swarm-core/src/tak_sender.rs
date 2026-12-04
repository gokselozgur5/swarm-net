//! UDP and TCP Cursor-on-Target (CoT) sender for TAK integration.

use std::fmt;
use std::io;
use std::net::{SocketAddr, TcpStream, UdpSocket};
use std::time::Duration;

use crate::cot::CotEvent;

/// Transport protocol used by `TakSender`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TakTransport {
    Udp,
    Tcp,
}

/// Errors returned when sending CoT events to a TAK endpoint.
#[derive(Debug)]
pub enum TakSenderError {
    Io(io::Error),
    EmptyPayload,
}

impl fmt::Display for TakSenderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "TAK transport I/O error: {err}"),
            Self::EmptyPayload => write!(f, "CoT XML payload must not be empty"),
        }
    }
}

impl std::error::Error for TakSenderError {}

impl From<io::Error> for TakSenderError {
    fn from(err: io::Error) -> Self {
        Self::Io(err)
    }
}
