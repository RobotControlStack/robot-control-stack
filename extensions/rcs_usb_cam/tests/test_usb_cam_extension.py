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
        CAPTURES.append(self)

    def set(self, prop: int, value: float) -> bool:
        self.set_calls.append((prop, value))
        return True

    def isOpened(self) -> bool:
        return True

    def read(self) -> tuple[bool, np.ndarray]:
        return True, BGR_FRAME.copy()

    def release(self):
        pass


CAPTURES: list[FakeVideoCapture] = []


@pytest.fixture()
def fake_capture(monkeypatch):
    CAPTURES.clear()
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
