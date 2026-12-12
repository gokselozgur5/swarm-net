"""CoT transport senders for UDP, TCP, and TLS-secured TAK Server."""

from dataclasses import dataclass, field
import os
from pathlib import Path
import secrets
import socket
import ssl
import subprocess
import tempfile
from typing import Optional


@dataclass(frozen=True)
class TakSenderConfig:
    """Connection and TLS configuration for a TAK Server CoT sender."""

    host: str
    port: int
    protocol: str = "tcp"
    cert_file: Optional[str] = None
    key_file: Optional[str] = None
    p12_file: Optional[str] = None
    passphrase: Optional[str] = field(default=None, repr=False)
    ca_file: Optional[str] = None
    timeout: float = 5.0


def _load_p12_into_context(
    ctx: ssl.SSLContext, p12_path: str, passphrase: Optional[str], timeout: float
) -> None:
    """Convert a PKCS#12 bundle to temporary PEM and load it into SSLContext."""
    pw = passphrase or ""
    pem_password = secrets.token_urlsafe(32)
    with tempfile.NamedTemporaryFile(suffix=".pem") as pem_tmp:
        read_fd, write_fd = os.pipe()
        try:
            os.write(write_fd, f"{pem_password}\n".encode("utf-8"))
            os.close(write_fd)
            write_fd = -1
            subprocess.run(
                [
                    "openssl", "pkcs12", "-in", str(Path(p12_path)),
                    "-out", pem_tmp.name, "-passin", "stdin",
                    "-passout", f"fd:{read_fd}",
                ],
                input=f"{pw}\n".encode("utf-8"),
                check=True,
                capture_output=True,
                pass_fds=(read_fd,),
                timeout=timeout,
            )
        finally:
            if write_fd >= 0:
                os.close(write_fd)
            os.close(read_fd)
        ctx.load_cert_chain(certfile=pem_tmp.name, password=pem_password)


def build_ssl_context(cfg: TakSenderConfig) -> ssl.SSLContext:
    """Build an SSLContext from PEM cert/key or PKCS#12 credentials."""
    ctx = ssl.create_default_context(ssl.Purpose.SERVER_AUTH, cafile=cfg.ca_file)
    if cfg.p12_file:
        _load_p12_into_context(ctx, cfg.p12_file, cfg.passphrase, cfg.timeout)
    elif cfg.cert_file:
        ctx.load_cert_chain(
            certfile=cfg.cert_file,
            keyfile=cfg.key_file,
            password=cfg.passphrase,
        )
    return ctx


def _encode_payload(cot_xml: str | bytes) -> bytes:
    """Encode a CoT XML string or pass through raw bytes."""
    return cot_xml.encode("utf-8") if isinstance(cot_xml, str) else cot_xml


def send_cot_udp(
    cot_xml: str | bytes, host: str, port: int, timeout: float = 5.0
) -> int:
    """Send a CoT XML payload over UDP and return bytes transmitted."""
    data = _encode_payload(cot_xml)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout)
        return sock.sendto(data, (host, port))


def send_cot_tcp(
    cot_xml: str | bytes, host: str, port: int, timeout: float = 5.0
) -> int:
    """Send a CoT XML payload over plain TCP and return bytes transmitted."""
    data = _encode_payload(cot_xml)
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.sendall(data)
    return len(data)


def send_cot_tls(
    cot_xml: str | bytes, cfg: TakSenderConfig
) -> int:
    """Send a CoT XML payload over TLS-secured TCP and return bytes transmitted."""
    data = _encode_payload(cot_xml)
    ctx = build_ssl_context(cfg)
    with socket.create_connection((cfg.host, cfg.port), timeout=cfg.timeout) as raw:
        with ctx.wrap_socket(raw, server_hostname=cfg.host) as tls_sock:
            tls_sock.sendall(data)
    return len(data)


class TakSender:
    """Unified CoT sender dispatching across UDP, TCP, and TLS transports."""

    def __init__(self, cfg: TakSenderConfig) -> None:
        self.cfg = cfg
        self._ssl_context: Optional[ssl.SSLContext] = None
        self._stream: Optional[socket.socket] = None

    def close(self) -> None:
        """Close a cached TCP or TLS socket."""
        sock, self._stream = self._stream, None
        if sock is not None:
            sock.close()

    def _ssl(self) -> ssl.SSLContext:
        if self._ssl_context is None:
            self._ssl_context = build_ssl_context(self.cfg)
        return self._ssl_context

    def _open_stream(self) -> socket.socket:
        raw = socket.create_connection((self.cfg.host, self.cfg.port), timeout=self.cfg.timeout)
        if self.cfg.protocol.lower() == "tls":
            raw = self._ssl().wrap_socket(raw, server_hostname=self.cfg.host)
        self._stream = raw
        return raw

    def _send_stream(self, cot_xml: str | bytes) -> int:
        data = _encode_payload(cot_xml)
        sock = self._stream if self._stream is not None else self._open_stream()
        try:
            sock.sendall(data)
        except BrokenPipeError:
            self.close()
            self._open_stream().sendall(data)
        return len(data)

    def send(self, cot_xml: str | bytes) -> int:
        """Send a CoT XML payload using the configured transport protocol."""
        proto = self.cfg.protocol.lower()
        if proto == "udp":
            return send_cot_udp(cot_xml, self.cfg.host, self.cfg.port, self.cfg.timeout)
        if proto in ("tcp", "tls"):
            return self._send_stream(cot_xml)
        raise ValueError(f"Unsupported TAK protocol: {self.cfg.protocol}")
