"""
Runs on the LAPTOP: reads keyboard / joystick (controller.py) and streams
[x, y, yaw, wave, lean_forward, lean_right, z, sit] to the Pi over UDP.
wave / sit are 1 while their key / button is held; the Pi acts on the 0 -> 1 edge
(sit toggles between sitting on the ground and standing).
lean_forward, lean_right, z are -1/0/1 while the lean / height inputs are held.
Also shows the Pi camera stream (start rpi_camera_sender.py on the Pi) unless --no-camera.
"""
import argparse
import time
import pygame
from controller import controller
from RasPi.wifi_communication import UDPNode
from RasPi.camera_view import CameraView, CAMERA_PORT, CAMERA_ROTATION_DEG

# 255.255.255.255 reaches every device on the network. If it doesn't (VPN, several adapters),
# use your subnet's broadcast address (e.g. 192.168.1.255) or the Pi's own IP.
TARGET_IP = '192.168.16.184'
SEND_PORT = 5001      # the Pi listens here
LISTEN_PORT = 5002    # the Pi's status messages arrive here
RATE_HZ = 50


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ip", default=TARGET_IP, help="where to send (127.0.0.1 for local testing)")
    parser.add_argument("--no-camera", action="store_true", help="don't show the camera stream")
    parser.add_argument("--cam-ip", default=None, help="camera stream address (default: same as --ip)")
    parser.add_argument("--cam-port", type=int, default=CAMERA_PORT)
    parser.add_argument("--cam-rotate", type=float, default=CAMERA_ROTATION_DEG,
                        help=f"rotate the displayed image clockwise, degrees (default {CAMERA_ROTATION_DEG})")
    args = parser.parse_args()
    target_ip = args.ip

    node = UDPNode(target_ip, SEND_PORT, LISTEN_PORT, "teleop",
                   on_message=lambda text, addr: print(f"\n[robot] {text}"))
    node.start_listening()

    camera = None
    if not args.no_camera:
        camera = CameraView(args.cam_ip or target_ip, args.cam_port, args.cam_rotate).start()

    ctl = controller()
    print(f"Input mode: {ctl.mode}. Sending to {target_ip}:{SEND_PORT}. Ctrl+C to quit.")
    if ctl.mode == "keyboard":
        print(f"w/s = forward/back, a/d = left/right, q/e = turn left/right, {ctl.wave_key} = wave")
        print("i/k = lean forward/back, j/l = lean left/right, up/down arrows = raise/lower body")
        print(f"{ctl.sit_key} = sit on the ground / stand up")
    else:
        print(f"joystick button {ctl.wave_button} = wave, D-pad = lean, "
              f"buttons {ctl.z_buttons['up']}/{ctl.z_buttons['down']} = raise/lower body, "
              f"button {ctl.sit_button} = sit / stand")

    next_tick = time.monotonic()
    try:
        while True:
            x, y, yaw = ctl.get_input()
            wave = int(ctl.wave_pressed())
            lean_fwd, lean_right, z = ctl.get_pose_input()
            sit = int(ctl.sit_pressed())
            node.broadcast(f"{x:.3f},{y:.3f},{yaw:.3f},{wave},{lean_fwd},{lean_right},{z},{sit}")
            if camera:
                camera.show()
            # fixed-rate loop: time spent drawing the camera comes out of the wait, not on top of it
            next_tick += 1 / RATE_HZ
            now = time.monotonic()
            if now - next_tick > 0.1:
                next_tick = now          # fell far behind (e.g. window dragged): don't burst to catch up
            time.sleep(max(0, next_tick - now))
    except KeyboardInterrupt:
        pass
    finally:
        if camera:
            camera.close()
        for _ in range(3):                       # UDP can drop packets: make sure the robot hears "stop"
            node.broadcast("0.000,0.000,0.000,0,0,0,0,0")
            time.sleep(0.02)
        pygame.quit()


if __name__ == "__main__":
    main()