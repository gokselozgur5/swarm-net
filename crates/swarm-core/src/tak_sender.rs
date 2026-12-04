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

/// Sends CoT XML events over UDP or TCP to a TAK server.
#[derive(Debug, Clone)]
pub struct TakSender {
    target: SocketAddr,
    transport: TakTransport,
    timeout: Duration,
}

impl TakSender {
    /// Creates a new `TakSender` with a default 2-second timeout.
    pub fn new(target: SocketAddr, transport: TakTransport) -> Self {
        Self {
            target,
            transport,
            timeout: Duration::from_secs(2),
        }
    }

    /// Sets the TCP connect/write timeout.
    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Serializes and transmits a `CotEvent` using the configured transport.
    pub fn send_event(&self, event: &CotEvent) -> Result<usize, TakSenderError> {
        let xml = event.to_xml();
        self.send_xml(&xml)
    }

    /// Transmits a raw CoT XML payload using the configured transport.
    pub fn send_xml(&self, xml: &str) -> Result<usize, TakSenderError> {
        if xml.trim().is_empty() {
            return Err(TakSenderError::EmptyPayload);
        }
        match self.transport {
            TakTransport::Udp => self.send_udp(xml.as_bytes()),
            TakTransport::Tcp => self.send_tcp(xml.as_bytes()),
        }
    }

    fn send_udp(&self, payload: &[u8]) -> Result<usize, TakSenderError> {
        let bind_addr = if self.target.is_ipv4() { "0.0.0.0:0" } else { "[::]:0" };
        let socket = UdpSocket::bind(bind_addr)?;
        let sent = socket.send_to(payload, self.target)?;
        Ok(sent)
    }
}

impl TakSender {
    fn send_tcp(&self, payload: &[u8]) -> Result<usize, TakSenderError> {
        use std::io::Write;
        let mut stream = TcpStream::connect_timeout(&self.target, self.timeout)?;
        stream.set_write_timeout(Some(self.timeout))?;
        stream.write_all(payload)?;
        stream.flush()?;
        Ok(payload.len())
    }
}
