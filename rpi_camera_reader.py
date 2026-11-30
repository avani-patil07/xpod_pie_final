import socket
import struct
import cv2
import numpy as np

# Replace with your Raspberry Pi's IP address
PI_IP = "192.168.16.148"
PORT = 8485

client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
client_socket.connect((PI_IP, PORT))
print("Connected to Raspberry Pi!")

data = b""
payload_size = struct.calcsize(">Q")

try:
  while True:
    # 1. Read the 8-byte frame size header
    while len(data) < payload_size:
      packet = client_socket.recv(4096)
      if not packet:
        raise ConnectionError("Stream ended")
      data += packet

    packed_msg_size = data[:payload_size]
    data = data[payload_size:]
    msg_size = struct.unpack(">Q", packed_msg_size)[0]

    # 2. Read the exact number of bytes for the image frame
    while len(data) < msg_size:
      packet = client_socket.recv(4096)
      if not packet:
        raise ConnectionError("Stream ended")
      data += packet

    frame_data = data[:msg_size]
    data = data[msg_size:]

    # 3. Decode JPEG bytes back into an image and display it
    frame = cv2.imdecode(
        np.frombuffer(frame_data, dtype=np.uint8), cv2.IMREAD_COLOR
    )
    cv2.imshow("Raspberry Pi TCP Stream", frame)

    # Press 'q' to quit
    if cv2.waitKey(1) & 0xFF == ord("q"):
      break

except Exception as e:
  print(f"Disconnected: {e}")
finally:
  client_socket.close()
  cv2.destroyAllWindows()
