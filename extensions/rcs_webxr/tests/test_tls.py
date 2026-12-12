import datetime
import ipaddress
import socket
import ssl
import stat
import threading
from pathlib import Path

import pytest
from cryptography import x509
from rcs_webxr import tls

UTC = datetime.timezone.utc


def _names(path: Path) -> tuple[set[str], set[str]]:
    cert = x509.load_pem_x509_certificate(path.read_bytes())
    san = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
    return set(san.get_values_for_type(x509.DNSName)), {str(ip) for ip in san.get_values_for_type(x509.IPAddress)}


def _cert(path: Path) -> x509.Certificate:
    return x509.load_pem_x509_certificate(path.read_bytes())


def test_creates_certificate_with_requested_names(tmp_path: Path):
    files = tls.ensure_certificate(["10.1.2.3", "robot.local", "0.0.0.0"], tmp_path, include_local=False)
    assert files.cert == tmp_path / tls.CERT_FILE
    assert files.key == tmp_path / tls.KEY_FILE
    dns, ips = _names(files.cert)
    assert dns == {"localhost", "robot.local"}
    assert ips == {"127.0.0.1", "10.1.2.3"}
    assert stat.S_IMODE(files.key.stat().st_mode) == 0o600
    cert = _cert(files.cert)
    assert cert.subject == cert.issuer
    eku = cert.extensions.get_extension_for_class(x509.ExtendedKeyUsage).value
    assert x509.oid.ExtendedKeyUsageOID.SERVER_AUTH in eku


def test_includes_local_addresses_by_default(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(tls, "local_ipv4_addresses", lambda: ["192.168.5.7"])
    monkeypatch.setattr(tls.socket, "gethostname", lambda: "labpc")
    files = tls.ensure_certificate([], tmp_path)
    dns, ips = _names(files.cert)
    assert dns == {"localhost", "labpc"}
    assert ips == {"127.0.0.1", "192.168.5.7"}


def test_reuses_valid_certificate(tmp_path: Path):
    first = tls.ensure_certificate(["10.0.0.1"], tmp_path, include_local=False)
    cert_bytes = first.cert.read_bytes()
    key_bytes = first.key.read_bytes()
    second = tls.ensure_certificate(["10.0.0.1", "localhost"], tmp_path, include_local=False)
    assert second == first
    assert first.cert.read_bytes() == cert_bytes
    assert first.key.read_bytes() == key_bytes


def test_regenerates_for_new_name_and_keeps_old_names(tmp_path: Path):
    first = tls.ensure_certificate(["10.0.0.1"], tmp_path, include_local=False)
    old = first.cert.read_bytes()
    tls.ensure_certificate(["10.0.0.2", "Quest.Lab"], tmp_path, include_local=False)
    assert first.cert.read_bytes() != old
    dns, ips = _names(first.cert)
    assert ips == {"127.0.0.1", "10.0.0.1", "10.0.0.2"}
    assert dns == {"localhost", "quest.lab"}


def test_regenerates_expired_or_expiring_certificate(tmp_path: Path):
    start = datetime.datetime(2026, 1, 1, tzinfo=UTC)
    files = tls.ensure_certificate([], tmp_path, include_local=False, now=lambda: start)
    old = files.cert.read_bytes()
    later = start + tls.VALIDITY - tls.RENEW_BEFORE + datetime.timedelta(hours=1)
    tls.ensure_certificate([], tmp_path, include_local=False, now=lambda: start + datetime.timedelta(days=30))
    assert files.cert.read_bytes() == old
    tls.ensure_certificate([], tmp_path, include_local=False, now=lambda: later)
    assert files.cert.read_bytes() != old
    assert _cert(files.cert).not_valid_after_utc > later + datetime.timedelta(days=700)


def test_regenerates_certificate_not_yet_valid(tmp_path: Path):
    start = datetime.datetime(2030, 1, 1, tzinfo=UTC)
    files = tls.ensure_certificate([], tmp_path, include_local=False, now=lambda: start)
    old = files.cert.read_bytes()
    tls.ensure_certificate([], tmp_path, include_local=False, now=lambda: start - datetime.timedelta(days=1))
    assert files.cert.read_bytes() != old


def test_regenerates_unreadable_files(tmp_path: Path):
    files = tls.ensure_certificate([], tmp_path, include_local=False)
    files.cert.write_text("garbage")
    tls.ensure_certificate([], tmp_path, include_local=False)
    assert _cert(files.cert).subject.rfc4514_string() == f"CN={tls.COMMON_NAME}"


def test_regenerates_when_key_does_not_match(tmp_path: Path):
    a = tls.ensure_certificate([], tmp_path / "a", include_local=False)
    b = tls.ensure_certificate([], tmp_path / "b", include_local=False)
    b.key.write_bytes(a.key.read_bytes())
    old = b.cert.read_bytes()
    tls.ensure_certificate([], tmp_path / "b", include_local=False)
    assert b.cert.read_bytes() != old
    tls.server_ssl_context([], tmp_path / "b", include_local=False)  # loads, so key and cert match


def test_regenerates_certificate_without_names(tmp_path: Path):
    files = tls.ensure_certificate([], tmp_path, include_local=False)
    cert = _cert(files.cert)
    key = tls.serialization.load_pem_private_key(files.key.read_bytes(), password=None)
    bare = (
        x509.CertificateBuilder()
        .subject_name(cert.subject)
        .issuer_name(cert.issuer)
        .public_key(cert.public_key())
        .serial_number(1)
        .not_valid_before(cert.not_valid_before_utc)
        .not_valid_after(cert.not_valid_after_utc)
        .sign(key, tls.hashes.SHA256())  # type: ignore[arg-type]
    )
    files.cert.write_bytes(bare.public_bytes(tls.serialization.Encoding.PEM))
    tls.ensure_certificate([], tmp_path, include_local=False)
    assert _names(files.cert) == ({"localhost"}, {"127.0.0.1"})


def test_tightens_key_permissions(tmp_path: Path):
    files = tls.ensure_certificate([], tmp_path, include_local=False)
    files.key.chmod(0o644)
    tls.ensure_certificate([], tmp_path, include_local=False)
    assert stat.S_IMODE(files.key.stat().st_mode) == 0o600


def test_default_dir_honours_rcs_prefix(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv("RCS_PREFIX", str(tmp_path))
    assert tls.default_cert_dir() == tmp_path / "webxr"
    files = tls.ensure_certificate([], include_local=False)
    assert files.cert.parent == tmp_path / "webxr"
    monkeypatch.delenv("RCS_PREFIX")
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    assert tls.default_cert_dir() == tmp_path / "home" / ".rcs" / "webxr"


def test_certificate_names_skips_wildcards():
    dns, ips = tls.certificate_names(["::", "*", "[::1]", " Host.Example "], include_local=False)
    assert dns == {"localhost", "host.example"}
    assert ips == {ipaddress.ip_address("127.0.0.1"), ipaddress.ip_address("::1")}


def test_local_ipv4_addresses_are_ipv4_and_not_loopback():
    for addr in tls.local_ipv4_addresses():
        ip = ipaddress.ip_address(addr)
        assert ip.version == 4
        assert not ip.is_loopback


def test_local_ipv4_addresses_without_network(monkeypatch: pytest.MonkeyPatch):
    class NoNet:
        def __init__(self, *_args):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return False

        def connect(self, _addr):
            msg = "network unreachable"
            raise OSError(msg)

    def no_addrinfo(*_args, **_kwargs):
        msg = "no name"
        raise OSError(msg)

    monkeypatch.setattr(tls.socket, "socket", NoNet)
    monkeypatch.setattr(tls.socket, "getaddrinfo", no_addrinfo)
    assert tls.local_ipv4_addresses() == []


def test_ssl_context_serves_tls(tmp_path: Path):
    context = tls.server_ssl_context(["127.0.0.1"], tmp_path, include_local=False)
    files = tls.ensure_certificate(["127.0.0.1"], tmp_path, include_local=False)
    with socket.create_server(("127.0.0.1", 0)) as server:
        port = server.getsockname()[1]

        def accept() -> None:
            conn, _ = server.accept()
            with context.wrap_socket(conn, server_side=True) as tls_conn:
                tls_conn.sendall(b"ok")

        thread = threading.Thread(target=accept)
        thread.start()
        client_context = ssl.create_default_context(cafile=str(files.cert))
        with (
            socket.create_connection(("127.0.0.1", port)) as raw,
            client_context.wrap_socket(raw, server_hostname="127.0.0.1") as client,
        ):
            assert client.recv(2) == b"ok"
        thread.join(5)
        assert not thread.is_alive()
