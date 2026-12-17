import pygame
import sys
import time
import keyboard

class controller():
    """
    Class for taking input from the user
    """
    keyboard_associations = {"w":"+x", "a": "+y", "s":"-x", "d":"-y", "q":"+yaw", "e": "-yaw"}
    keyboard_max = 0.5
    wave_key = "f"          # keyboard key that triggers the wave
    wave_button = 1         # joystick button index that triggers the wave
    sit_key = "r"           # keyboard key that sits down on the ground / stands back up
    sit_button = 0          # joystick button index for the same
    # body pose: the body leans toward the direction held (I = forward, K = back, J = left, L = right)
    lean_keys = {"forward": "i", "back": "k", "left": "j", "right": "l"}
    z_keys = {"up": "up", "down": "down"}            # arrow keys raise / lower the body
    z_buttons = {"up": 2, "down": 3}                 # joystick buttons raise / lower the body
    lean_hat = 0                                     # joystick D-pad (hat) index used for leaning

    def __init__(self, debug=False):
        """
        Initialize the controller. If no joystick found, default to keyboard.
        """
        self._debug = debug
        pygame.joystick.init()
        pygame.init()
        joystick_count = pygame.joystick.get_count()
        self.mode = "joystick"
        if joystick_count == 0:
            if self._debug == True:
                print("Error: No joystick detected. Defaulting to keyboard mode")
            self.mode = "keyboard"
        else:
            if self._debug == True:
                print("Joystick detected. Continuing in joystick mode")
            # Initialize pygame and its joystick module
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()

    def get_input(self):
        pygame.event.pump()
        if self.mode == "joystick":
            input = self._get_joystick()
        else:
            input = self._get_keyboard()

        return input

    def _button(self, index):
        """Joystick button state as 0/1; 0 if the joystick has no such button."""
        if index >= self.joystick.get_numbuttons():
            return 0
        return int(self.joystick.get_button(index))

    def wave_pressed(self):
        """True while the wave key / button is held (call after get_input, which pumps events)."""
        if self.mode == "joystick":
            return bool(self._button(self.wave_button))
        return keyboard.is_pressed(self.wave_key)

    def sit_pressed(self):
        """True while the sit key / button is held (call after get_input, which pumps events)."""
        if self.mode == "joystick":
            return bool(self._button(self.sit_button))
        return keyboard.is_pressed(self.sit_key)

    def get_pose_input(self):
        """
        [lean_forward, lean_right, z], each -1, 0 or 1 (call after get_input, which pumps events).
        lean: the body leans toward the held direction. z: +1 raises the body, -1 lowers it.
        """
        if self.mode == "joystick":
            hx, hy = (0, 0)
            if self.lean_hat < self.joystick.get_numhats():
                hx, hy = self.joystick.get_hat(self.lean_hat)   # (right, up), each -1/0/1
            z = self._button(self.z_buttons["up"]) - self._button(self.z_buttons["down"])
            return [hy, hx, z]
        k = lambda name: int(keyboard.is_pressed(name))
        return [k(self.lean_keys["forward"]) - k(self.lean_keys["back"]),
                k(self.lean_keys["right"]) - k(self.lean_keys["left"]),
                k(self.z_keys["up"]) - k(self.z_keys["down"])]

    def _get_joystick(self):
        """Get current inputs from controller"""
        # Updates internal states
        pygame.event.pump()

        # Read different part of controller
        throttle = (- self.joystick.get_axis(3) + 1) / 2
        x = - self.joystick.get_axis(1) * throttle
        y = - self.joystick.get_axis(0) * throttle
        yaw = - self.joystick.get_axis(2) * throttle

        # Print the data to console
        if self._debug == True:
            print(f"x: {x:6.2f} | y: {y:6.2f} | CW-CCW: {yaw:6.2f} | Scalar: {throttle:6.2f}", end="\r")
        return [x, y, yaw]

    def _get_keyboard(self):
        """
        Get current inputs from keyboard based on key associations.
        Returns a dictionary mapping the action string to a boolean state (True if pressed).
        """
        # Efficiently sample the state of only the keys defined in your map
        inputs = {
            action: int(keyboard.is_pressed(key)) * self.keyboard_max
            for key, action in self.keyboard_associations.items()
        }
        x = inputs["+x"] - inputs["-x"]
        y = inputs["+y"] - inputs["-y"]
        yaw = inputs["+yaw"] - inputs["-yaw"]
        
        if self._debug == True:
            print(f"x: {x:6.2f} | y: {y:6.2f} | CW-CCW: {yaw:6.2f} | Scalar: {self.keyboard_max}", end="\r")

        return [x, y, yaw]



if __name__ == "__main__":
    robot_controller = controller()
    try:
        while True:
            # Sleep briefly to avoid maxing out your CPU
            results = robot_controller.get_input()
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\nExiting script.")
        pygame.quit()
