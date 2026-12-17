"""
Runs on the LAPTOP: shows the Pi camera stream (rpi_camera_sender.py on the Pi) in a window.

Frames arrive on a background thread (8-byte big-endian length + JPEG, the same protocol as
rpi_camera_reader.py); only the newest one is kept. Call show() from the main loop: OpenCV
windows must be updated from the main thread. If the camera isn't streaming yet, it keeps
retrying in the background and teleop keeps working without video.
"""

import socket
import struct
import threading
import time

import cv2
import numpy as np

CAMERA_PORT = 8485
CAMERA_ROTATION_DEG = 180  # rotate the displayed image CLOCKWISE by this many degrees
WINDOW = "Hexapod camera"
RETRY_S = 2.0  # wait between connection attempts
_HEADER = struct.Struct(">Q")


def rotate_image(img, deg):
    """Rotate clockwise by deg. Multiples of 90 are exact; other angles grow the canvas (no cropping)."""
    deg = deg % 360
    if deg == 0:
        return img
    if deg == 90:
        return cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
    if deg == 180:
        return cv2.rotate(img, cv2.ROTATE_180)
    if deg == 270:
        return cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
    h, w = img.shape[:2]
    M = cv2.getRotationMatrix2D((w / 2, h / 2), -deg, 1.0)  # OpenCV's + is counter-clockwise
    cos, sin = abs(M[0, 0]), abs(M[0, 1])
    new_w, new_h = int(round(h * sin + w * cos)), int(round(h * cos + w * sin))
    M[0, 2] += new_w / 2 - w / 2
    M[1, 2] += new_h / 2 - h / 2
    return cv2.warpAffine(img, M, (new_w, new_h))


class CameraView:
    def __init__(self, ip, port=CAMERA_PORT, rotation_deg=CAMERA_ROTATION_DEG):
        self.ip = ip
        self.port = port
        self.rotation_deg = rotation_deg
        self._lock = threading.Lock()
        self._frame = None  # newest decoded + rotated frame not yet shown
        self._stop = threading.Event()
        self._sock = None
        self._window_open = False
        self._window_closed = False  # user closed the window -> stop showing

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()
        return self

    # ---- background thread -------------------------------------------------
    def _recv_exact(self, n):
        buf = bytearray()
        while len(buf) < n:
            try:
                chunk = self._sock.recv(n - len(buf))
            except socket.timeout:
                if self._stop.is_set():
                    raise ConnectionError("stopped")
                continue  # stream stalled: keep waiting (closing would end the Pi's sender)
            if not chunk:
                raise ConnectionError("stream ended")
            buf += chunk
        return bytes(buf)

    def _run(self):
        warned = False
        while not self._stop.is_set():
            try:
                self._sock = socket.create_connection((self.ip, self.port), timeout=3)
                self._sock.settimeout(1.0)
                print(f"\n[camera] connected to {self.ip}:{self.port}")
                warned = False
                while not self._stop.is_set():
                    (size,) = _HEADER.unpack(self._recv_exact(_HEADER.size))
                    jpeg = self._recv_exact(size)
                    frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        continue  # corrupt frame: skip it
                    frame = rotate_image(frame, self.rotation_deg)
                    with self._lock:
                        self._frame = frame
            except (OSError, ConnectionError, struct.error) as e:
                if not self._stop.is_set() and not warned:
                    print(f"\n[camera] no stream from {self.ip}:{self.port} ({e}); retrying every {RETRY_S:.0f}s")
                    warned = True
            finally:
                if self._sock:
                    self._sock.close()
                    self._sock = None
            self._stop.wait(RETRY_S)

    # ---- main thread -------------------------------------------------------
    def show(self):
        """Draw the newest frame (if any) and service the window. Call regularly from the main thread."""
        if self._window_closed:
            return
        with self._lock:
            frame, self._frame = self._frame, None
        if frame is not None:
            cv2.imshow(WINDOW, frame)
            self._window_open = True
        if self._window_open:
            cv2.waitKey(1)  # lets OpenCV process window events
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                print("\n[camera] window closed - video off (teleop keeps running)")
                self._window_closed = True
                self.close()

    def close(self):
        self._stop.set()
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass
        if self._window_open:
            cv2.destroyAllWindows()
            self._window_open = False


if __name__ == "__main__":
    # standalone viewer: python camera_view.py <pi ip> [rotation degrees]
    import sys

    view = CameraView(sys.argv[1], rotation_deg=float(sys.argv[2]) if len(sys.argv) > 2 else CAMERA_ROTATION_DEG).start()
    try:
        while True:
            view.show()
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        view.close()
