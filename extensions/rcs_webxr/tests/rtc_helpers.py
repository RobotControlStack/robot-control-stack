"""Helpers for the video tests: an aiortc receiver (the browser's end), test images and colour checks."""

import asyncio
import concurrent.futures
import threading
import time
from collections.abc import Coroutine
from typing import Any, TypeVar

import numpy as np
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from aiortc.mediastreams import MediaStreamError

T = TypeVar("T")

RED = (0, 0, 255)  # BGR
BLUE = (255, 0, 0)
GREEN = (0, 255, 0)
WHITE = (255, 255, 255)
TIMEOUT = 20.0  # s; the first H.264 frame over a fresh connection takes about 0.1 to 1 s


def solid(color: tuple[int, int, int], width: int = 64, height: int = 48) -> np.ndarray:
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[:] = color
    return image


def quadrants(width: int = 320, height: int = 240) -> np.ndarray:
    """Red, green, blue and white quadrants (BGR): large flat regions survive lossy coding."""
    image = np.zeros((height, width, 3), dtype=np.uint8)
    h, w = height // 2, width // 2
    image[:h, :w] = RED
    image[:h, w:] = GREEN
    image[h:, :w] = BLUE
    image[h:, w:] = WHITE
    return image


def mean_color(image: np.ndarray, rows: slice, cols: slice) -> np.ndarray:
    return image[rows, cols].reshape(-1, 3).mean(axis=0)


def assert_color(actual: np.ndarray, expected: tuple[int, int, int], tol: float = 30.0) -> None:
    assert np.all(np.abs(actual - np.asarray(expected)) < tol), f"{actual} is not {expected}"


def assert_quadrants(image: np.ndarray) -> None:
    """``image`` shows :func:`quadrants` (inner parts of each quadrant, away from coding artefacts at edges)."""
    h, w = image.shape[0] // 2, image.shape[1] // 2
    dh, dw = h // 6, w // 6
    assert_color(mean_color(image, slice(dh, h - dh), slice(dw, w - dw)), RED)
    assert_color(mean_color(image, slice(dh, h - dh), slice(w + dw, 2 * w - dw)), GREEN)
    assert_color(mean_color(image, slice(h + dh, 2 * h - dh), slice(dw, w - dw)), BLUE)
    assert_color(mean_color(image, slice(h + dh, 2 * h - dh), slice(w + dw, 2 * w - dw)), WHITE)


class LoopThread:
    """An asyncio event loop in a thread, for aiortc next to synchronous test code."""

    def __init__(self) -> None:
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, name="test-rtc-loop", daemon=True)
        self.thread.start()

    def run(self, coro: Coroutine[Any, Any, T], timeout: float = TIMEOUT) -> T:
        future = asyncio.run_coroutine_threadsafe(coro, self.loop)
        try:
            return future.result(timeout)
        except concurrent.futures.TimeoutError:
            future.cancel()
            raise

    def close(self) -> None:
        async def drain() -> None:
            tasks = [t for t in asyncio.all_tasks() if t is not asyncio.current_task()]
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            await asyncio.get_running_loop().shutdown_default_executor()

        self.run(drain())
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(5.0)
        self.loop.close()


def drop_codec(sdp: str, name: str) -> str:
    """``sdp`` without the payload types of codec ``name`` (and their RTX)."""
    lines = sdp.splitlines()
    drop = {line.split()[0].split(":")[1] for line in lines if line.startswith("a=rtpmap:") and f" {name}/" in line}
    drop |= {
        line.split()[0].split(":")[1]
        for line in lines
        if line.startswith("a=fmtp:") and any(f"apt={pt}" in line for pt in list(drop))
    }
    kept = []
    for line in lines:
        if line.startswith("m=video"):
            parts = line.split()
            kept.append(" ".join(parts[:3] + [pt for pt in parts[3:] if pt not in drop]))
        elif not (line.startswith(("a=rtpmap:", "a=fmtp:", "a=rtcp-fb:")) and line.split()[0].split(":")[1] in drop):
            kept.append(line)
    return "\r\n".join(kept) + "\r\n"


class Receiver:
    """The browser's end, with aiortc: answers offers and decodes the tracks, by mid."""

    def __init__(self, codecs: str = "any") -> None:
        self.pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))  # no STUN: localhost only
        self.codecs = codecs
        self.frames: dict[str, list[np.ndarray]] = {}
        self.tasks: list[asyncio.Task[None]] = []

        @self.pc.on("track")
        def on_track(track: Any) -> None:
            mid = next(t.mid for t in self.pc.getTransceivers() if t.receiver.track is track)
            assert mid is not None
            self.tasks.append(asyncio.ensure_future(self._read(mid, track)))

    async def _read(self, mid: str, track: Any) -> None:
        while True:
            try:
                frame = await track.recv()
            except MediaStreamError:
                return
            self.frames.setdefault(mid, []).append(frame.to_ndarray(format="bgr24"))

    async def answer(self, offer: str, *, strip_candidates: bool = False) -> tuple[str, list[str]]:
        await self.pc.setRemoteDescription(RTCSessionDescription(sdp=offer, type="offer"))
        await self.pc.setLocalDescription(await self.pc.createAnswer())
        assert self.pc.localDescription is not None
        sdp = self.pc.localDescription.sdp
        if self.codecs == "vp8":  # like a browser without H.264
            sdp = drop_codec(sdp, "H264")
        if not strip_candidates:
            return sdp, []
        lines = sdp.splitlines()
        candidates = [line[2:] for line in lines if line.startswith("a=candidate:")]
        kept = [line for line in lines if not line.startswith(("a=candidate:", "a=end-of-candidates"))]
        return "\r\n".join(kept) + "\r\n", candidates

    async def wait_frames(self, mid: str, count: int = 1, timeout: float = TIMEOUT) -> np.ndarray:
        deadline = time.monotonic() + timeout
        while len(self.frames.get(mid, [])) < count:
            assert time.monotonic() < deadline, f"no video on mid {mid}"
            await asyncio.sleep(0.02)
        return self.frames[mid][-1]

    async def close(self) -> None:
        await self.pc.close()
        for task in self.tasks:
            task.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)
