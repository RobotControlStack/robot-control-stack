import threading

import cv2
import numpy as np
import pytest
from rcs_usb_cam.camera import USBCameraConfig, USBCameraSet

# a 1x2 BGR image, a blue and a red pixel
BGR_FRAME = np.array([[[255, 0, 0], [0, 0, 255]]], dtype=np.uint8)


class FakeVideoCapture:
    def __init__(self, identifier):
        self.identifier = identifier
        self.set_calls: list[tuple[int, float]] = []
        self.released = False
        CAPTURES.append(self)

    def set(self, prop: int, value: float) -> bool:
        self.set_calls.append((prop, value))
        return True

    def get(self, prop: int) -> float:
        # the requested mode, unless DELIVERED overrides it for this device
        return DELIVERED.get(self.identifier, {}).get(prop, dict(self.set_calls).get(prop, 0.0))

    def isOpened(self) -> bool:
        return True

    def read(self) -> tuple[bool, np.ndarray]:
        return True, BGR_FRAME.copy()

    def release(self):
        self.released = True


CAPTURES: list[FakeVideoCapture] = []
# property values a device reports in place of the requested ones, by identifier
DELIVERED: dict[str, dict[int, float]] = {}


@pytest.fixture()
def fake_capture(monkeypatch):
    CAPTURES.clear()
    DELIVERED.clear()
    monkeypatch.setattr(cv2, "VideoCapture", FakeVideoCapture)
    return CAPTURES


def open_camera(fourcc: str | None = "MJPG") -> USBCameraSet:
    cfg = USBCameraConfig(identifier="/dev/video-fake", resolution_width=2, resolution_height=1, frame_rate=30)
    cfg.fourcc = fourcc
    camera = USBCameraSet(cameras={"cam": cfg})
    camera.open()
    return camera


def test_mjpg_is_requested_before_the_resolution(fake_capture):
    open_camera()
    props = [prop for prop, _ in fake_capture[0].set_calls]
    assert props == [cv2.CAP_PROP_FOURCC, cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT, cv2.CAP_PROP_FPS]
    assert fake_capture[0].set_calls[0][1] == cv2.VideoWriter.fourcc(*"MJPG")


def test_no_fourcc_keeps_the_driver_default(fake_capture):
    open_camera(fourcc=None)
    props = [prop for prop, _ in fake_capture[0].set_calls]
    assert cv2.CAP_PROP_FOURCC not in props
    assert props == [cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT, cv2.CAP_PROP_FPS]


@pytest.mark.usefixtures("fake_capture")
def test_frames_are_rgb():
    camera = open_camera()
    frame = camera.poll_frame("cam")
    np.testing.assert_array_equal(frame.camera.color.data, BGR_FRAME[:, :, ::-1])
    camera.close()


def test_close_waits_for_a_read_in_progress(fake_capture):
    camera = open_camera()
    cap = fake_capture[0]
    reading = threading.Event()
    finish_read = threading.Event()
    state = {"reading": False, "released_during_read": False}

    def slow_read():
        state["reading"] = True
        reading.set()
        finish_read.wait(5)
        state["reading"] = False
        return True, BGR_FRAME.copy()

    def release():
        state["released_during_read"] = state["reading"]

    cap.read = slow_read
    cap.release = release
    poller = threading.Thread(target=camera.poll_frame, args=("cam",))
    poller.start()
    assert reading.wait(5)
    closer = threading.Thread(target=camera.close)
    closer.start()
    closer.join(0.1)
    assert closer.is_alive()  # close() blocks until the read is done
    finish_read.set()
    closer.join(5)
    poller.join(5)
    assert not closer.is_alive()
    assert not poller.is_alive()
    assert state["released_during_read"] is False
    assert camera._captures == {}


@pytest.mark.usefixtures("fake_capture")
def test_poll_frame_after_close_raises():
    camera = open_camera()
    camera.close()
    with pytest.raises(RuntimeError, match="closed"):
        camera.poll_frame("cam")


def mode(width: float, height: float, fps: float) -> dict[int, float]:
    return {cv2.CAP_PROP_FRAME_WIDTH: width, cv2.CAP_PROP_FRAME_HEIGHT: height, cv2.CAP_PROP_FPS: fps}


def two_cameras() -> USBCameraSet:
    cameras = {
        name: USBCameraConfig(identifier=f"/dev/{name}", resolution_width=1280, resolution_height=720, frame_rate=30)
        for name in ("top", "wrist")
    }
    return USBCameraSet(cameras=cameras)


@pytest.mark.parametrize(
    ("delivered", "message"),
    [
        (mode(1920, 1080, 30), "Camera wrist delivers 1920x1080 at 30 fps, requested 1280x720 at 30 fps."),
        (mode(1280, 720, 5), "Camera wrist delivers 1280x720 at 5 fps, requested 1280x720 at 30 fps."),
        (mode(640, 480, 0), "Camera wrist delivers 640x480, requested 1280x720 at 30 fps."),
    ],
)
def test_other_mode_raises_and_releases_the_cameras(fake_capture, delivered, message):
    DELIVERED["/dev/wrist"] = delivered
    camera = two_cameras()
    with pytest.raises(RuntimeError, match=message):
        camera.open()
    assert [cap.identifier for cap in fake_capture] == ["/dev/top", "/dev/wrist"]
    assert all(cap.released for cap in fake_capture)
    assert camera._captures == {}


def test_requested_mode_opens(fake_capture):
    # drivers may report a fractional frame rate
    DELIVERED["/dev/wrist"] = mode(1280, 720, 29.97)
    camera = two_cameras()
    camera.open()
    assert set(camera._captures) == {"top", "wrist"}
    assert not any(cap.released for cap in fake_capture)
    camera.close()


def test_unknown_fps_is_not_checked(fake_capture):
    DELIVERED["/dev/wrist"] = mode(1280, 720, 0)
    camera = two_cameras()
    camera.open()
    assert set(camera._captures) == {"top", "wrist"}
    assert not any(cap.released for cap in fake_capture)
    camera.close()
