"""Base class of the XR devices, after SimPublisher's ``simpub.xr_device.xr_device.XRDevice``.

A device is the Python side of one headset: it attaches to the process-wide
:class:`~rcs_webxr.server.WebXRServer` (creating and starting it if it does not run yet), declares its device
name, which decides which browser may become the operator, and follows the operator connection of that name.
"""

import logging
import threading
import time
from collections.abc import Callable

from rcs_webxr.server import ClientInfo, WebXRServer, get_server

__all__ = ["XRDevice"]

logger = logging.getLogger(__name__)


class XRDevice:
    """A headset that connects to the WebXR server as operator under ``device_name``.

    Args:
        device_type: a label for logs, e.g. ``"Meta Quest 3"``.
        device_name: the name the browser page sends in ``hello`` (``RCSNode`` unless the URL says
            ``?device=...``); only a browser with this name can be the operator.
        server: the server to attach to; by default the process-wide one of :func:`rcs_webxr.server.get_server`.
        clock: monotonic clock in seconds, replaceable for tests.
    """

    type = "XRDevice"

    def __init__(
        self,
        device_type: str,
        device_name: str = "RCSNode",
        *,
        server: WebXRServer | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.device_type = device_type
        self.device_name = device_name
        self.server = server if server is not None else get_server()
        self.clock = clock
        self._lock = threading.RLock()
        self._running = True
        self._operator: ClientInfo | None = None
        self._connected_event = threading.Event()
        self.server.register_device(device_name)
        self._unsubscribe: list[Callable[[], None]] = [self.server.on_connection(self._on_connection)]
        # an operator that connected before this device existed
        operator = self.server.operator
        if operator is not None:
            self._on_connection(operator, True)

    def _subscribe(self, unsubscribe: Callable[[], None]) -> None:
        self._unsubscribe.append(unsubscribe)

    @property
    def connected(self) -> bool:
        """Whether a browser with this device name holds the operator role."""
        return self._connected_event.is_set()

    def wait_for_connection(self, timeout: float | None = None) -> bool:
        """Blocks until the operator browser is connected; returns ``False`` if ``timeout`` (s) passed first."""
        if not self._running:
            return False
        return self._connected_event.wait(timeout)

    def disconnect(self) -> None:
        """Detaches from the server: no more data, callbacks or operator; the server keeps running. Idempotent."""
        with self._lock:
            if not self._running:
                return
            self._running = False
            unsubscribe, self._unsubscribe = self._unsubscribe, []
            had_operator = self._operator is not None
            self._operator = None
            self._connected_event.clear()
        for remove in unsubscribe:
            remove()
        self.server.unregister_device(self.device_name)
        logger.info("%s %r detached from the server%s", self.device_type, self.device_name, _suffix(had_operator))
        self._operator_changed(None)

    def _is_operator(self, client: ClientInfo) -> bool:
        with self._lock:
            return self._running and self._operator is not None and self._operator.client_id == client.client_id

    def _on_connection(self, client: ClientInfo, connected: bool) -> None:
        if client.role != "operator" or client.device_name != self.device_name:
            return
        with self._lock:
            if not self._running:
                return
            if connected:
                if self._operator is not None and self._operator.client_id == client.client_id:
                    return
                self._operator = client
                self._connected_event.set()
            else:
                if self._operator is None or self._operator.client_id != client.client_id:
                    return
                self._operator = None
                self._connected_event.clear()
        if connected:
            logger.info("%s %r: operator connected (client %d)", self.device_type, self.device_name, client.client_id)
        else:
            logger.warning(
                "%s %r: operator disconnected (client %d)", self.device_type, self.device_name, client.client_id
            )
        self._operator_changed(client if connected else None)

    def _operator_changed(self, client: ClientInfo | None) -> None:
        """Called after the operator connected (``client``) or went away (``None``); for subclasses."""


def _suffix(had_operator: bool) -> str:
    return " and its operator" if had_operator else ""
