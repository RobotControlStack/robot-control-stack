import copy
import datetime
import logging
import threading
import typing

import cv2
import numpy as np
from rcs.camera.hw import (
    CalibrationStrategy,
    HardwareCamera,
    IdentityCalibrationStrategy,
)
from rcs.camera.interface import CameraFrame, DataFrame, Frame

from rcs import common

"""
A generic extension class for handling USB-connected cameras. 
Uses OpenCV to interface with the camera hardware, specifically using cv2.VideoCapture(id).
The ID can be both a single integer passed as a string, i.e. str(0), str(1), or the full /dev/ path, like /dev/video0.

"""


class USBCameraConfig(common.BaseCameraConfig):
    color_intrinsics: np.ndarray[tuple[typing.Literal[3], typing.Literal[4]], np.dtype[np.float64]] | None = None
    distortion_coeffs: np.ndarray[tuple[typing.Literal[5]], np.dtype[np.float64]] | None = None
    # pixel format requested from the camera, None keeps the driver default. Without MJPG many UVC cameras fall
    # back to uncompressed YUYV, which limits high resolutions to a few fps.
    fourcc: str | None = "MJPG"


class USBCameraSet(HardwareCamera):
    def __init__(
        self,
        cameras: dict[str, USBCameraConfig],
        calibration_strategy: dict[str, CalibrationStrategy] | None = None,
    ):
        self.cameras = cameras
        self.CALIBRATION_FRAME_SIZE = 30
        if calibration_strategy is None:
            calibration_strategy = {camera_name: IdentityCalibrationStrategy() for camera_name in cameras}
        for cam in self.cameras.values():
            if cam.color_intrinsics is None:
                cam.color_intrinsics = np.zeros((3, 4), dtype=np.float64)  # type: ignore
            if cam.distortion_coeffs is None:
                cam.distortion_coeffs = np.zeros((5,), dtype=np.float64)  # type: ignore
            if cam.resolution_height is None:
                cam.resolution_height = 480
            if cam.resolution_width is None:
                cam.resolution_width = 640
            if cam.frame_rate is None:
                cam.frame_rate = 30
        self.calibration_strategy = calibration_strategy
        self._camera_names = list(self.cameras.keys())
        self._captures: dict[str, cv2.VideoCapture] = {}
        # serializes cap.read() with cap.release(), freeing a capture during a read crashes OpenCV
        self._capture_lock = threading.Lock()
        self._logger = logging.getLogger(__name__)
        self._logger.info("USBCamera initialized with cameras: %s", self._camera_names)
        self._logger.info(
            "If the camera streams are not correct, try v4l2-ctl --list-devices to see the available cameras."
        )
        self._frame_buffer_lock: dict[str, threading.Lock] = {}
        self._frame_buffer: dict[str, list] = {}

    def open(self):
        for name, camera in self.cameras.items():
            self._frame_buffer_lock[name] = threading.Lock()
            self._frame_buffer[name] = []
            cap = cv2.VideoCapture(camera.identifier)
            # the format must be set before the resolution, otherwise V4L2 may ignore it
            if camera.fourcc is not None:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter.fourcc(*camera.fourcc))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, camera.resolution_width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, camera.resolution_height)
            cap.set(cv2.CAP_PROP_FPS, camera.frame_rate)

            if not cap.isOpened():
                self.close()
                err = f"Could not open camera {name} with id {camera.identifier}"
                raise RuntimeError(err)
            # V4L2 silently switches to the nearest mode the camera supports, the frames would then not match the
            # config and its intrinsics. Some drivers report 0 fps, then only the resolution is checked.
            width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            fps = round(cap.get(cv2.CAP_PROP_FPS))
            if (width, height) != (camera.resolution_width, camera.resolution_height) or (
                fps > 0 and fps != camera.frame_rate
            ):
                cap.release()
                self.close()
                delivered = f"{width}x{height}" + (f" at {fps} fps" if fps > 0 else "")
                requested = f"{camera.resolution_width}x{camera.resolution_height} at {camera.frame_rate} fps"
                err = f"Camera {name} delivers {delivered}, requested {requested}. Request a mode the camera supports."
                raise RuntimeError(err)
            self._captures[name] = cap

    @property
    def camera_names(self) -> list[str]:
        return self._camera_names

    def poll_frame(self, camera_name: str) -> Frame:
        timestamp = datetime.datetime.now().timestamp()
        with self._capture_lock:
            cap = self._captures.get(camera_name)
            if cap is None:
                err = f"Camera {camera_name} is closed"
                raise RuntimeError(err)
            ret, color_frame = cap.read()
        if not ret:
            err = f"Failed to read frame from camera {camera_name}"
            raise RuntimeError(err)
        # OpenCV delivers BGR, RCS cameras deliver RGB
        color_frame = cv2.cvtColor(color_frame, cv2.COLOR_BGR2RGB)
        with self._frame_buffer_lock[camera_name]:
            if len(self._frame_buffer[camera_name]) >= self.CALIBRATION_FRAME_SIZE:
                self._frame_buffer[camera_name].pop(0)
            self._frame_buffer[camera_name].append(copy.deepcopy(color_frame))
        color = DataFrame(
            data=color_frame,
            timestamp=timestamp,
            intrinsics=self.cameras[camera_name].color_intrinsics,
            extrinsics=self.calibration_strategy[camera_name].get_extrinsics(),
        )
        depth_frame = np.zeros(
            (self.cameras[camera_name].resolution_height, self.cameras[camera_name].resolution_width), dtype=np.uint16
        )
        depth = DataFrame(
            data=depth_frame,
            timestamp=timestamp,
            intrinsics=self.cameras[camera_name].color_intrinsics,
            extrinsics=self.calibration_strategy[camera_name].get_extrinsics(),
        )
        cf = CameraFrame(color=color, depth=depth)
        return Frame(camera=cf, avg_timestamp=timestamp)

    def close(self):
        with self._capture_lock:
            for cap in self._captures.values():
                cap.release()
            self._captures = {}

    def config(self, camera_name: str) -> USBCameraConfig:
        return self.cameras[camera_name]

    def calibrate(self) -> bool:
        for camera_name in self.cameras:
            color_intrinsics = self.cameras[camera_name].color_intrinsics
            assert color_intrinsics is not None, f"Color intrinsics for camera {camera_name} not found"
            if not self.calibration_strategy[camera_name].calibrate(
                intrinsics=color_intrinsics,
                samples=self._frame_buffer[camera_name],
                lock=self._frame_buffer_lock[camera_name],
            ):
                self._logger.warning(f"Calibration of camera {camera_name} failed.")
                return False
        self._logger.info("Calibration successful.")
        return True
