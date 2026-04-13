"""
Stable camera device resolution for ARES vision nodes.

Uses /dev/v4l/by-id/ symlinks to open cameras by serial number / USB identity
instead of volatile integer indices. Includes retry logic for boot scenarios
where USB devices may not be enumerated yet.
"""

import os
import time
import cv2


def resolve_camera_device(device: str, logger=None) -> str:
    """Resolve a /dev/v4l/by-id/ symlink to its real /dev/videoN path."""
    if not device.startswith('/dev/v4l/'):
        return device
    real = os.path.realpath(device)
    if logger:
        logger.info(f'Resolved {device} -> {real}')
    return real


def open_camera(device: str, width: int, height: int, fps: float,
                max_retries: int = 30, retry_interval: float = 2.0,
                logger=None) -> cv2.VideoCapture:
    """
    Open a camera with retries. Accepts either:
      - A device path string (e.g. '/dev/v4l/by-id/usb-...-video-index0')
      - An integer index (legacy, not recommended)

    Uses MJPEG format to minimize USB bandwidth (critical when multiple
    cameras share a single USB host controller on Raspberry Pi).

    Waits up to max_retries * retry_interval seconds for the device to appear,
    which handles boot scenarios where USB cameras enumerate after ROS starts.
    """
    for attempt in range(1, max_retries + 1):
        # Resolve symlink each attempt (device may appear mid-retry)
        if isinstance(device, str) and device.startswith('/dev/'):
            resolved = resolve_camera_device(device, logger)
            if not os.path.exists(resolved):
                if logger:
                    logger.warn(
                        f'Camera device {device} not found, '
                        f'retrying ({attempt}/{max_retries})...'
                    )
                time.sleep(retry_interval)
                continue
            cap = cv2.VideoCapture(resolved, cv2.CAP_V4L2)
        else:
            # Integer index fallback
            cap = cv2.VideoCapture(int(device), cv2.CAP_V4L2)

        if cap.isOpened():
            # Set MJPEG format FIRST — reduces USB bandwidth by ~10x vs YUYV,
            # required for 3 cameras on one USB controller
            fourcc = cv2.VideoWriter_fourcc(*'MJPG')
            cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            # Verify the camera is actually streaming
            ret, _ = cap.read()
            if ret:
                actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                actual_fps = cap.get(cv2.CAP_PROP_FPS)
                if logger:
                    logger.info(
                        f'Camera opened: {device} '
                        f'({actual_w}x{actual_h} @ {actual_fps:.1f}fps MJPEG)'
                    )
                return cap

        cap.release()
        if logger:
            logger.warn(
                f'Camera {device} failed to open, '
                f'retrying ({attempt}/{max_retries})...'
            )
        time.sleep(retry_interval)

    raise RuntimeError(
        f'Camera {device} unavailable after {max_retries} retries '
        f'({max_retries * retry_interval:.0f}s)'
    )
