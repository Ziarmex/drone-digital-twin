"""
Global keyboard handler using pynput.
Provides current desired commands: pitch, roll, yaw_rate, altitude_target.
"""
import threading
from pynput import keyboard

class KeyboardHandler:
    """
    Listens for global key events and updates internal command state.
    Commands can be read as properties.
    """
    def __init__(self, initial_altitude=1.0, altitude_step=0.1,
                 max_angle=0.3, max_yaw_rate=1.0,
                 alt_min=0.5, alt_max=5.0):
        self.altitude_target = initial_altitude
        self.altitude_step = altitude_step
        self.max_angle = max_angle
        self.max_yaw_rate = max_yaw_rate
        self.alt_min = alt_min
        self.alt_max = alt_max

        self._pitch = 0.0
        self._roll = 0.0
        self._yaw_rate = 0.0

        self._keys_pressed = set()
        self._lock = threading.Lock()

        # Start listener
        self.listener = keyboard.Listener(on_press=self._on_press,
                                           on_release=self._on_release)
        self.listener.daemon = True
        self.listener.start()

    def _update_commands(self):
        """Recompute pitch, roll, yaw_rate from currently pressed keys."""
        with self._lock:
            # Pitch (up/down)
            up = 'up' in self._keys_pressed
            down = 'down' in self._keys_pressed
            if up and not down:
                pitch = self.max_angle
            elif down and not up:
                pitch = -self.max_angle
            else:
                pitch = 0.0

            # Roll (left/right)
            left = 'left' in self._keys_pressed
            right = 'right' in self._keys_pressed
            if left and not right:
                roll = -self.max_angle
            elif right and not left:
                roll = self.max_angle
            else:
                roll = 0.0

            # Yaw rate (numpad 4/6)
            yaw_left = 'numpad4' in self._keys_pressed
            yaw_right = 'numpad6' in self._keys_pressed
            if yaw_left and not yaw_right:
                yaw_rate = -self.max_yaw_rate
            elif yaw_right and not yaw_left:
                yaw_rate = self.max_yaw_rate
            else:
                yaw_rate = 0.0

            self._pitch = pitch
            self._roll = roll
            self._yaw_rate = yaw_rate

    def _on_press(self, key):
        try:
            # Arrow keys
            if key == keyboard.Key.up:
                with self._lock: self._keys_pressed.add('up')
            elif key == keyboard.Key.down:
                with self._lock: self._keys_pressed.add('down')
            elif key == keyboard.Key.left:
                with self._lock: self._keys_pressed.add('left')
            elif key == keyboard.Key.right:
                with self._lock: self._keys_pressed.add('right')

            # Numpad (by vk for Windows, fallback char)
            elif hasattr(key, 'vk'):
                if key.vk == 104:  # numpad 8
                    self.altitude_target = min(self.altitude_target + self.altitude_step, self.alt_max)
                    print(f"Target altitude: {self.altitude_target:.2f} m")
                elif key.vk == 98:   # numpad 2
                    self.altitude_target = max(self.altitude_target - self.altitude_step, self.alt_min)
                    print(f"Target altitude: {self.altitude_target:.2f} m")
                elif key.vk == 100:  # numpad 4
                    with self._lock: self._keys_pressed.add('numpad4')
                elif key.vk == 102:  # numpad 6
                    with self._lock: self._keys_pressed.add('numpad6')
            # Fallback char (if numlock on)
            elif hasattr(key, 'char') and key.char:
                char = key.char.lower()
                if char == '8':
                    self.altitude_target = min(self.altitude_target + self.altitude_step, self.alt_max)
                    print(f"Target altitude: {self.altitude_target:.2f} m")
                elif char == '2':
                    self.altitude_target = max(self.altitude_target - self.altitude_step, self.alt_min)
                    print(f"Target altitude: {self.altitude_target:.2f} m")
                elif char == '4':
                    with self._lock: self._keys_pressed.add('numpad4')
                elif char == '6':
                    with self._lock: self._keys_pressed.add('numpad6')

            # Space (emergency stop)
            elif key == keyboard.Key.space:
                with self._lock:
                    self._keys_pressed.clear()
                    self._pitch = 0.0
                    self._roll = 0.0
                    self._yaw_rate = 0.0
                print("Emergency stop - commands reset")
        except Exception as e:
            print(f"Key press error: {e}")

        self._update_commands()

    def _on_release(self, key):
        try:
            if key == keyboard.Key.up:
                with self._lock: self._keys_pressed.discard('up')
            elif key == keyboard.Key.down:
                with self._lock: self._keys_pressed.discard('down')
            elif key == keyboard.Key.left:
                with self._lock: self._keys_pressed.discard('left')
            elif key == keyboard.Key.right:
                with self._lock: self._keys_pressed.discard('right')
            elif hasattr(key, 'vk'):
                if key.vk == 100:   # numpad 4
                    with self._lock: self._keys_pressed.discard('numpad4')
                elif key.vk == 102:  # numpad 6
                    with self._lock: self._keys_pressed.discard('numpad6')
            elif hasattr(key, 'char') and key.char:
                char = key.char.lower()
                if char == '4':
                    with self._lock: self._keys_pressed.discard('numpad4')
                elif char == '6':
                    with self._lock: self._keys_pressed.discard('numpad6')
            # ESC to stop listener
            if key == keyboard.Key.esc:
                return False
        except Exception as e:
            print(f"Key release error: {e}")

        self._update_commands()

    @property
    def pitch(self):
        return self._pitch

    @property
    def roll(self):
        return self._roll

    @property
    def yaw_rate(self):
        return self._yaw_rate

    @property
    def altitude(self):
        return self.altitude_target

    def stop(self):
        """Stop the keyboard listener."""
        self.listener.stop()