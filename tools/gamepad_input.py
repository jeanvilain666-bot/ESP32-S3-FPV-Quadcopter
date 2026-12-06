"""
Zero-Dependency Windows USB-HID / RadioMaster EdgeTX / Xbox Gamepad Reader.

Supports:
  1) Standard USB-HID RC Transmitters via Windows `winmm.dll` (`joyGetPosEx`)
     — works out-of-the-box with RadioMaster Pocket / Boxer / TX16S in USB
     Joystick (HID) Mode (Mode-2 AETR mapping: Roll/Pitch/Throttle/Yaw + Aux).
  2) Xbox / XInput Gamepads via `xinput1_4.dll` (fallback `xinput1_3.dll`)
     — Mode-2 FPV sticks: Left Y = Throttle, Left X = Yaw, Right Y = Pitch,
       Right X = Roll; Start = Arm toggle, Y = Angle/Acro toggle, B = M2 Fail.

Also reusable inside Blender (`blender_wasd_fly.py`), `tools/hil_bridge.py`,
and UPBGE without installing `pygame` or `inputs`.
"""

from __future__ import annotations

import ctypes
from dataclasses import dataclass
import sys


@dataclass
class ControllerState:
    connected: bool = False
    device_name: str = "None"
    throttle: float = 0.0   # [0.0, 1.0]
    roll: float = 0.0       # [-1.0, 1.0] (+ right)
    pitch: float = 0.0      # [-1.0, 1.0] (+ nose up)
    yaw: float = 0.0        # [-1.0, 1.0] (+ CW)
    arm_switch: bool = False
    angle_mode: bool = True
    fail_trigger: bool = False
    reset_trigger: bool = False


class _JOYINFOEX(ctypes.Structure):
    _fields_ = [
        ("dwSize", ctypes.c_uint32),
        ("dwFlags", ctypes.c_uint32),
        ("dwXpos", ctypes.c_uint32),
        ("dwYpos", ctypes.c_uint32),
        ("dwZpos", ctypes.c_uint32),
        ("dwRpos", ctypes.c_uint32),
        ("dwUpos", ctypes.c_uint32),
        ("dwVpos", ctypes.c_uint32),
        ("dwButtons", ctypes.c_uint32),
        ("dwButtonNumber", ctypes.c_uint32),
        ("dwPOV", ctypes.c_uint32),
        ("dwReserved1", ctypes.c_uint32),
        ("dwReserved2", ctypes.c_uint32),
    ]


class _XINPUT_GAMEPAD(ctypes.Structure):
    _fields_ = [
        ("wButtons", ctypes.c_uint16),
        ("bLeftTrigger", ctypes.c_uint8),
        ("bRightTrigger", ctypes.c_uint8),
        ("sThumbLX", ctypes.c_int16),
        ("sThumbLY", ctypes.c_int16),
        ("sThumbRX", ctypes.c_int16),
        ("sThumbRY", ctypes.c_int16),
    ]


class _XINPUT_STATE(ctypes.Structure):
    _fields_ = [
        ("dwPacketNumber", ctypes.c_uint32),
        ("Gamepad", _XINPUT_GAMEPAD),
    ]


def _deadzone(v: float, dz: float = 0.06) -> float:
    if abs(v) < dz:
        return 0.0
    sign = 1.0 if v > 0.0 else -1.0
    return sign * (abs(v) - dz) / (1.0 - dz)


class FpvGamepadReader:
    """Polls connected RadioMaster USB-HID or XInput controllers in <0.1 ms."""

    def __init__(self, deadzone: float = 0.05):
        self.deadzone = deadzone
        self._winmm = None
        self._xinput = None
        self._prev_buttons = 0
        self._arm_latched = False
        self._angle_latched = True

        if sys.platform == "win32":
            try:
                self._winmm = ctypes.windll.winmm
            except OSError:
                self._winmm = None
            for dll_name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
                try:
                    self._xinput = getattr(ctypes.windll, dll_name)
                    break
                except OSError:
                    continue

    def poll(self) -> ControllerState:
        # 1) Try XInput (Xbox / standard PC gamepads)
        if self._xinput is not None:
            st = _XINPUT_STATE()
            if self._xinput.XInputGetState(0, ctypes.byref(st)) == 0:
                gp = st.Gamepad
                lx = _deadzone(gp.sThumbLX / 32767.0, self.deadzone)
                ly = _deadzone(gp.sThumbLY / 32767.0, self.deadzone)
                rx = _deadzone(gp.sThumbRX / 32767.0, self.deadzone)
                ry = _deadzone(gp.sThumbRY / 32767.0, self.deadzone)

                btns = gp.wButtons
                rising = btns & ~self._prev_buttons
                self._prev_buttons = btns

                if rising & 0x0010:  # Start -> Arm toggle
                    self._arm_latched = not self._arm_latched
                if rising & 0x8000:  # Y -> Angle/Acro toggle
                    self._angle_latched = not self._angle_latched

                # Throttle: blend Right Trigger [0..1] or Left Stick Y > 0
                thr = max(gp.bRightTrigger / 255.0, max(0.0, (ly + 1.0) * 0.5))
                return ControllerState(
                    connected=True,
                    device_name="XInput Gamepad (Mode-2)",
                    throttle=max(0.0, min(1.0, thr)),
                    roll=rx,
                    pitch=-ry,
                    yaw=lx,
                    arm_switch=self._arm_latched,
                    angle_mode=self._angle_latched,
                    fail_trigger=bool(rising & 0x2000),   # B button -> Inject M2 prop loss
                    reset_trigger=bool(rising & 0x0020),  # Back button -> Reset
                )

        # 2) Try Windows USB-HID Joystick (RadioMaster Pocket/Boxer/TX16S EdgeTX AETR!)
        if self._winmm is not None:
            info = _JOYINFOEX()
            info.dwSize = ctypes.sizeof(_JOYINFOEX)
            info.dwFlags = 0x000000FF  # JOY_RETURNALL
            for joy_id in range(4):
                if self._winmm.joyGetPosEx(joy_id, ctypes.byref(info)) == 0:
                    # Standard EdgeTX USB-HID AETR mapping (16-bit 0..65535):
                    # X = Roll (CH1), Y = Pitch (CH2), Z = Throttle (CH3), R = Yaw (CH4), U = Aux1(Arm), V = Aux2(Mode)
                    roll = _deadzone((info.dwXpos / 32767.5) - 1.0, self.deadzone)
                    pitch = _deadzone((info.dwYpos / 32767.5) - 1.0, self.deadzone)
                    thr = max(0.0, min(1.0, info.dwZpos / 65535.0))
                    yaw = _deadzone((info.dwRpos / 32767.5) - 1.0, self.deadzone)
                    arm_sw = (info.dwUpos > 42000) or bool(info.dwButtons & 0x01)
                    angle_sw = (info.dwVpos > 32768) or not bool(info.dwButtons & 0x02)
                    return ControllerState(
                        connected=True,
                        device_name=f"USB-HID Radio/Joystick #{joy_id} (AETR)",
                        throttle=thr,
                        roll=roll,
                        pitch=pitch,
                        yaw=yaw,
                        arm_switch=arm_sw,
                        angle_mode=angle_sw,
                        fail_trigger=bool(info.dwButtons & 0x04),
                        reset_trigger=bool(info.dwButtons & 0x08),
                    )

        return ControllerState(connected=False, device_name="None")


if __name__ == "__main__":
    reader = FpvGamepadReader()
    st = reader.poll()
    print(f"[Gamepad Self-Check] connected={st.connected} device='{st.device_name}'")
