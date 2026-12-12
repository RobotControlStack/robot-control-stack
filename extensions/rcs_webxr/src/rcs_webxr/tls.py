"""Self-signed TLS certificate for the WebXR server.

A browser only grants WebXR to pages from a secure context, so the server speaks HTTPS. On a lab network there
is no publicly trusted certificate for the robot PC, so the server creates a self-signed one and the headset
user accepts it once in the browser ("Advanced", "Proceed").

The certificate and its key are cached in ``$RCS_PREFIX/webxr`` (``~/.rcs/webxr`` if ``RCS_PREFIX`` is not set)
and reused while they are valid and cover the requested names, so the browser keeps trusting them across
restarts. The certificate's subject alternative names are ``localhost``, ``127.0.0.1``, the host name of the
machine, all its IPv4 addresses and the hosts the caller asks for. If a name is missing, the certificate is
about to expire or the files are unreadable, a new certificate is made; it keeps the names of the old one, so
a laptop that moves between networks does not get a new certificate (and a new browser warning) every time.
"""

import datetime
import ipaddress
import logging
import os
import socket
import ssl
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

__all__ = [
    "CERT_FILE",
    "KEY_FILE",
    "CertificateFiles",
    "certificate_names",
    "default_cert_dir",
    "ensure_certificate",
    "local_ipv4_addresses",
    "server_ssl_context",
]

logger = logging.getLogger(__name__)

CERT_FILE = "cert.pem"
KEY_FILE = "key.pem"
#: Validity of a new certificate. Browsers do not limit the lifetime of a certificate the user accepted by hand.
VALIDITY = datetime.timedelta(days=825)
#: A certificate that expires within this time is replaced.
RENEW_BEFORE = datetime.timedelta(days=7)
COMMON_NAME = "rcs_webxr self-signed"
_WILDCARD_HOSTS = frozenset({"", "0.0.0.0", "::", "*"})

Names = tuple[frozenset[str], frozenset[ipaddress.IPv4Address | ipaddress.IPv6Address]]


@dataclass(frozen=True, slots=True)
class CertificateFiles:
    """Paths of a certificate and its private key (PEM)."""

    cert: Path
    key: Path


def default_cert_dir() -> Path:
    """``$RCS_PREFIX/webxr``, or ``~/.rcs/webxr`` if ``RCS_PREFIX`` is not set (the prefix rcs uses)."""
    prefix = os.environ.get("RCS_PREFIX")
    base = Path(prefix).expanduser() if prefix else Path.home() / ".rcs"
    return base / "webxr"


def local_ipv4_addresses() -> list[str]:
    """IPv4 addresses of this machine, the one of the default route first; loopback addresses are left out.

    No packet is sent: connecting a UDP socket only selects the outgoing interface.
    """
    found: list[str] = []
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(("192.0.2.1", 9))  # TEST-NET-1, never routed to a real host
            found.append(sock.getsockname()[0])
    except OSError:
        pass
    try:
        infos = socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
    except OSError:
        infos = []
    for info in infos:
        found.append(str(info[4][0]))
    result: list[str] = []
    for addr in found:
        if addr not in result and not ipaddress.ip_address(addr).is_loopback and addr != "0.0.0.0":
            result.append(addr)
    return result


def certificate_names(hosts: Iterable[str] = (), *, include_local: bool = True) -> Names:
    """DNS names and IP addresses a certificate for ``hosts`` must cover.

    Always ``localhost`` and ``127.0.0.1``; with ``include_local`` also the host name and the IPv4 addresses of
    this machine. Wildcard bind addresses (``0.0.0.0``, ``::``) stand for the local addresses and are not added.
    """
    dns: set[str] = {"localhost"}
    ips: set[ipaddress.IPv4Address | ipaddress.IPv6Address] = {ipaddress.ip_address("127.0.0.1")}
    candidates = list(hosts)
    if include_local:
        candidates.extend(local_ipv4_addresses())
        hostname = socket.gethostname()
        if hostname:
            candidates.append(hostname)
    for candidate in candidates:
        host = candidate.strip().strip("[]")
        if host in _WILDCARD_HOSTS:
            continue
        try:
            ips.add(ipaddress.ip_address(host))
        except ValueError:
            dns.add(host.lower())
    return frozenset(dns), frozenset(ips)


def _read_names(cert: x509.Certificate) -> Names:
    try:
        san = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
    except x509.ExtensionNotFound:
        return frozenset(), frozenset()
    dns = frozenset(name.lower() for name in san.get_values_for_type(x509.DNSName))
    ips = frozenset(
        ip
        for ip in san.get_values_for_type(x509.IPAddress)
        if isinstance(ip, ipaddress.IPv4Address | ipaddress.IPv6Address)
    )
    return dns, ips


def _load_existing(files: CertificateFiles) -> tuple[x509.Certificate, ec.EllipticCurvePrivateKey] | None:
    try:
        cert = x509.load_pem_x509_certificate(files.cert.read_bytes())
        key = serialization.load_pem_private_key(files.key.read_bytes(), password=None)
    except (OSError, ValueError, TypeError) as e:
        if files.cert.exists() or files.key.exists():
            logger.warning("ignoring unreadable TLS certificate in %s: %s", files.cert.parent, e)
        return None
    if not isinstance(key, ec.EllipticCurvePrivateKey) or key.public_key() != cert.public_key():
        logger.warning("the TLS key in %s does not belong to the certificate; making a new one", files.key)
        return None
    return cert, key


def _write_private(path: Path, data: bytes, mode: int) -> None:
    """Writes ``data`` atomically to ``path`` with permissions ``mode``."""
    tmp = path.with_name(f".{path.name}.tmp")
    tmp.unlink(missing_ok=True)
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
        os.chmod(tmp, mode)  # the umask may have removed bits from the mode passed to open
        os.replace(tmp, path)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise


def _make_certificate(names: Names, now: datetime.datetime) -> tuple[bytes, bytes]:
    key = ec.generate_private_key(ec.SECP256R1())
    dns, ips = names
    subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, COMMON_NAME)])
    alt_names: list[x509.GeneralName] = [x509.DNSName(name) for name in sorted(dns)]
    alt_names += [x509.IPAddress(ip) for ip in sorted(ips, key=lambda ip: (ip.version, int(ip)))]
    cert = (
        x509.CertificateBuilder()
        .subject_name(subject)
        .issuer_name(subject)
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now - datetime.timedelta(minutes=5))
        .not_valid_after(now + VALIDITY)
        .add_extension(x509.SubjectAlternativeName(alt_names), critical=False)
        .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
        .add_extension(
            x509.KeyUsage(
                digital_signature=True,
                content_commitment=False,
                key_encipherment=False,
                data_encipherment=False,
                key_agreement=True,
                key_cert_sign=False,
                crl_sign=False,
                encipher_only=False,
                decipher_only=False,
            ),
            critical=True,
        )
        .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
        .sign(key, hashes.SHA256())
    )
    key_pem = key.private_bytes(
        serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()
    )
    return cert.public_bytes(serialization.Encoding.PEM), key_pem


def ensure_certificate(
    hosts: Iterable[str] = (),
    cert_dir: Path | str | None = None,
    *,
    include_local: bool = True,
    now: Callable[[], datetime.datetime] | None = None,
) -> CertificateFiles:
    """Returns a valid certificate for ``hosts`` (see :func:`certificate_names`), creating it if needed.

    ``cert_dir`` defaults to :func:`default_cert_dir`. The key file is only readable by the user (mode 0600).
    ``now`` replaces the clock, for tests.
    """
    directory = Path(cert_dir).expanduser() if cert_dir is not None else default_cert_dir()
    files = CertificateFiles(cert=directory / CERT_FILE, key=directory / KEY_FILE)
    current = (now or (lambda: datetime.datetime.now(datetime.timezone.utc)))()
    wanted_dns, wanted_ips = certificate_names(hosts, include_local=include_local)

    existing = _load_existing(files)
    if existing is not None:
        cert, _ = existing
        have_dns, have_ips = _read_names(cert)
        valid = cert.not_valid_before_utc <= current and current + RENEW_BEFORE < cert.not_valid_after_utc
        if valid and wanted_dns <= have_dns and wanted_ips <= have_ips:
            if files.key.stat().st_mode & 0o077:
                os.chmod(files.key, 0o600)
            return files
        if valid:
            # keep the names of the old certificate, so that switching networks back and forth does not
            # create a new certificate (and a new browser warning) every time
            wanted_dns |= have_dns
            wanted_ips |= have_ips
            reason = "it does not cover all requested names"
        else:
            reason = "it is expired or expires soon"
        logger.info("replacing the TLS certificate in %s: %s", directory, reason)

    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    cert_pem, key_pem = _make_certificate((wanted_dns, wanted_ips), current)
    _write_private(files.key, key_pem, 0o600)
    _write_private(files.cert, cert_pem, 0o644)
    names = sorted(wanted_dns) + sorted(str(ip) for ip in wanted_ips)
    logger.info("created a self-signed TLS certificate in %s for %s", directory, ", ".join(names))
    return files


def server_ssl_context(
    hosts: Iterable[str] = (), cert_dir: Path | str | None = None, *, include_local: bool = True
) -> ssl.SSLContext:
    """A server-side ``SSLContext`` with the certificate of :func:`ensure_certificate`."""
    files = ensure_certificate(hosts, cert_dir, include_local=include_local)
    context = ssl.create_default_context(ssl.Purpose.CLIENT_AUTH)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(files.cert, files.key)
    return context
