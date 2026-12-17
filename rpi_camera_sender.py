import socket
import struct
import time
import cv2
from picamera2 import Picamera2

# Network configuration
HOST = "0.0.0.0"  # Listen on all available network interfaces (works even if the Pi's IP changes)
PORT = 8485
MAX_FPS = 20      # cap the frame rate so the camera doesn't starve robot_setup.py of CPU
JPEG_QUALITY = 80 # 80 balances speed and clarity

# Initialize camera
picam2 = Picamera2()
config = picam2.create_video_configuration(
    main={"format": "RGB888", "size": (640, 480)}
)
picam2.configure(config)
picam2.start()

# Set up TCP socket
server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server_socket.bind((HOST, PORT))
server_socket.listen(1)


def stream_to(conn):
  """Send frames to one viewer until it disconnects."""
  next_frame = time.monotonic()
  while True:
    # Capture frame from Pi camera
    frame = picam2.capture_array()

    # Compress frame to JPEG
    _, encoded_frame = cv2.imencode(
        ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
    )
    data = encoded_frame.tobytes()

    # Send frame size (8-byte unsigned long long) followed by the frame bytes
    conn.sendall(struct.pack(">Q", len(data)) + data)

    next_frame += 1 / MAX_FPS
    time.sleep(max(0, next_frame - time.monotonic()))


try:
  # Serve one viewer at a time; when it disconnects, wait for the next one instead of exiting
  while True:
    print(f"Waiting for client connection on port {PORT}...")
    conn, addr = server_socket.accept()
    print(f"Connected to {addr}")
    try:
      stream_to(conn)
    except (BrokenPipeError, ConnectionResetError, OSError):
      print("Client disconnected.")
    finally:
      conn.close()
except KeyboardInterrupt:
  print("Stopping stream...")
finally:
  server_socket.close()
  picam2.stop()
