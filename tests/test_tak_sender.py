"""Unit tests for UDP, TCP, and TLS CoT senders."""

import os
import socket
import subprocess
import threading
import unittest
from unittest.mock import MagicMock, patch

from swarm_net.tak_sender import TakSender, TakSenderConfig, build_ssl_context


class TestTakSender(unittest.TestCase):
    """Verify UDP, TCP, TLS, and error paths for TakSender."""

    def test_udp_sender_delivers_payload(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as srv:
            srv.bind(("127.0.0.1", 0))
            port = srv.getsockname()[1]
            sender = TakSender(TakSenderConfig(host="127.0.0.1", port=port, protocol="udp"))
            sent = sender.send("<event uid='u1'/>")
            data, _ = srv.recvfrom(1024)
            self.assertEqual(sent, len(data))
            self.assertEqual(data, b"<event uid='u1'/>")

    def test_tcp_sender_delivers_payload(self) -> None:
        received: list[bytes] = []
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
            srv.bind(("127.0.0.1", 0))
            srv.listen(1)
            port = srv.getsockname()[1]

            def accept_once() -> None:
                conn, _ = srv.accept()
                with conn:
                    received.append(conn.recv(1024))

            t = threading.Thread(target=accept_once, daemon=True)
            t.start()
            sender = TakSender(TakSenderConfig(host="127.0.0.1", port=port, protocol="tcp"))
            sent = sender.send("<event uid='t1'/>")
            t.join(timeout=2.0)
            self.assertEqual(sent, len(b"<event uid='t1'/>"))
            self.assertEqual(received, [b"<event uid='t1'/>"])

    @patch("swarm_net.tak_sender.socket.create_connection")
    @patch("swarm_net.tak_sender.build_ssl_context")
    def test_tls_sender_wraps_and_sends(self, mock_ctx: MagicMock, mock_conn: MagicMock) -> None:
        tls_sock = MagicMock()
        mock_ctx.return_value.wrap_socket.return_value.__enter__.return_value = tls_sock
        cfg = TakSenderConfig(host="tak.local", port=8089, protocol="tls", cert_file="c.pem")
        sent = TakSender(cfg).send("<event uid='s1'/>")
        self.assertEqual(sent, len(b"<event uid='s1'/>"))
        tls_sock.sendall.assert_called_once_with(b"<event uid='s1'/>")

    def test_unsupported_protocol_raises(self) -> None:
        with self.assertRaises(ValueError):
            TakSender(TakSenderConfig(host="127.0.0.1", port=8087, protocol="ws")).send("<e/>")

    def test_passphrase_redacted_in_repr_subprocess_and_exception(self) -> None:
        secret = "s3cr3t-p12-pw"
        pem_secret = "temp-pem-sentinel"
        cfg = TakSenderConfig(
            host="tak.local",
            port=8089,
            protocol="tls",
            p12_file="client.p12",
            passphrase=secret,
        )
        self.assertNotIn(secret, repr(cfg))

        with patch("swarm_net.tak_sender.ssl.create_default_context") as mock_ctx, patch(
            "swarm_net.tak_sender.subprocess.run"
        ) as mock_run, patch(
            "swarm_net.tak_sender.secrets.token_urlsafe", return_value=pem_secret
        ):
            mock_ctx.return_value = MagicMock()
            pem_out: dict[str, str] = {}

            def fail(cmd, *args, **kwargs):
                pem_out["path"] = cmd[cmd.index("-out") + 1]
                raise subprocess.CalledProcessError(1, cmd, stderr=b"pkcs12 failed")

            mock_run.side_effect = fail
            with self.assertRaises(subprocess.CalledProcessError) as err_ctx:
                build_ssl_context(cfg)
            shown = str(err_ctx.exception)
            cmd_args = [str(arg) for arg in mock_run.call_args.args[0]]
            for marker in (secret, pem_secret):
                self.assertNotIn(marker, shown)
                self.assertTrue(all(marker not in arg for arg in cmd_args))
            self.assertFalse(os.path.exists(pem_out["path"]))

    def test_p12_ssl_context_avoids_unencrypted_key_export(self) -> None:
        with patch("swarm_net.tak_sender.ssl.create_default_context") as mock_create, patch(
            "swarm_net.tak_sender.subprocess.run"
        ) as mock_run:
            mock_ctx = MagicMock()
            mock_create.return_value = mock_ctx
            mock_run.return_value = subprocess.CompletedProcess([], 0, b"", b"")
            cfg = TakSenderConfig(
                host="tak.local",
                port=8089,
                protocol="tls",
                p12_file="client.p12",
                passphrase="import-secret",
            )
            build_ssl_context(cfg)
            cmd = [str(arg) for arg in mock_run.call_args.args[0]]
            self.assertNotIn("-nodes", cmd)
            chain_kwargs = mock_ctx.load_cert_chain.call_args.kwargs
            password = chain_kwargs.get("password")
            self.assertTrue(password)
            self.assertNotIn("import-secret", " ".join(cmd))
            self.assertNotIn(str(password), " ".join(cmd))

    def test_pem_cert_chain_skips_openssl_pkcs12(self) -> None:
        with patch("swarm_net.tak_sender.ssl.create_default_context") as mock_create, patch(
            "swarm_net.tak_sender.subprocess.run"
        ) as mock_run:
            mock_ctx = MagicMock()
            mock_create.return_value = mock_ctx
            cfg = TakSenderConfig(
                host="tak.local",
                port=8089,
                protocol="tls",
                cert_file="client.pem",
                key_file="client.key",
                passphrase="pem-secret",
            )
            build_ssl_context(cfg)
            mock_run.assert_not_called()
            mock_ctx.load_cert_chain.assert_called_once_with(
                certfile="client.pem",
                keyfile="client.key",
                password="pem-secret",
            )

    @patch("swarm_net.tak_sender.socket.create_connection")
    @patch("swarm_net.tak_sender.build_ssl_context")
    def test_tls_reuses_context_and_socket(
        self, mock_ctx: MagicMock, mock_conn: MagicMock
    ) -> None:
        tls_sock = MagicMock()
        mock_ctx.return_value.wrap_socket.return_value = tls_sock
        cfg = TakSenderConfig(host="tak.local", port=8089, protocol="tls", cert_file="c.pem")
        sender = TakSender(cfg)
        sender.send("<event uid='a'/>")
        sender.send("<event uid='b'/>")
        mock_ctx.assert_called_once_with(cfg)
        mock_conn.assert_called_once_with(("tak.local", 8089), timeout=5.0)
        self.assertEqual(tls_sock.sendall.call_count, 2)

    def test_openssl_subprocess_uses_config_timeout(self) -> None:
        with patch("swarm_net.tak_sender.ssl.create_default_context") as mock_create, patch(
            "swarm_net.tak_sender.subprocess.run"
        ) as mock_run:
            mock_create.return_value = MagicMock()
            mock_run.return_value = subprocess.CompletedProcess([], 0, b"", b"")
            cfg = TakSenderConfig(
                host="tak.local", port=8089, p12_file="client.p12", timeout=2.5
            )
            build_ssl_context(cfg)
            self.assertEqual(mock_run.call_args.kwargs["timeout"], 2.5)

    @patch("swarm_net.tak_sender.socket.create_connection")
    @patch("swarm_net.tak_sender.build_ssl_context")
    def test_tls_reconnects_after_broken_pipe(
        self, mock_ctx: MagicMock, mock_conn: MagicMock
    ) -> None:
        first, second = MagicMock(), MagicMock()
        first.sendall.side_effect = BrokenPipeError()
        mock_ctx.return_value.wrap_socket.side_effect = [first, second]
        cfg = TakSenderConfig(host="tak.local", port=8089, protocol="tls", cert_file="c.pem")
        sent = TakSender(cfg).send("<event uid='r1'/>")
        self.assertEqual(sent, len(b"<event uid='r1'/>"))
        self.assertEqual(mock_conn.call_count, 2)
        second.sendall.assert_called_once_with(b"<event uid='r1'/>")
        first.close.assert_called_once()
