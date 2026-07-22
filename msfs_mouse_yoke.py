"""Use the mouse as a virtual flight yoke in Microsoft Flight Simulator 2020.

The program exposes an Xbox 360 left stick through ``vgamepad``.  Mouse
movement relative to a captured neutral point becomes aileron and elevator
input, while a small Tkinter application displays state and edits the response
settings.  Settings are applied immediately and stored beside this script in
``msfs_mouse_yoke_config.json``. Named aircraft presets live in the same file,
so copying that one file backs up both the active setup and every preset.

Architecture
------------
``Config`` and the axis functions are deliberately free of hardware concerns,
which makes the response curve and settings persistence straightforward to
test. ``WindowsIntegration`` contains all direct Win32 calls. ``YokeController``
owns the virtual controller, global input listeners, worker threads, and shared
flight-control state. ``MouseYokeApp`` owns every Tk widget.

Threading model
---------------
Tkinter must only be accessed from the main thread. The pynput callbacks and
the two worker threads therefore update controller state under ``_lock`` and
post messages to ``events``. The UI drains that queue from ``_poll``. Never add
widget access to a listener or worker callback; add a UI event instead.

Safety invariants
-----------------
* The yoke can engage only while MSFS is the foreground window.
* Losing MSFS focus immediately disengages and sends a neutral stick position.
* Every normal and recoverable error shutdown attempts to neutralize the stick.
* Free-look freezes the last output instead of allowing camera movement to
  alter the flight controls.

Controls
--------
F8 toggles the yoke, Esc disengages it, right mouse temporarily enables MSFS
free-look, and Ctrl+Alt+End closes the application safely.
"""

from __future__ import annotations

import ctypes
import json
import math
import queue
import threading
import time
import tkinter as tk
from collections import deque
from ctypes import wintypes
from dataclasses import asdict, dataclass, fields
from datetime import datetime
from pathlib import Path
from tkinter import messagebox, ttk
from typing import Any, Final, Protocol


APP_TITLE: Final = "MSFS Mouse Yoke"
CONFIG_VERSION: Final = 2
# Keeping the file beside the script makes this portable as a standalone tool.
# Increment CONFIG_VERSION if the on-disk structure changes incompatibly.
CONFIG_PATH: Final = Path(__file__).with_name("msfs_mouse_yoke_config.json")


# ---------------------------------------------------------------------------
# Configuration and pure axis processing
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Config:
    """User-adjustable settings and their factory-default values.

    The dataclass is immutable so a worker always observes one coherent
    snapshot. The UI creates and swaps in a new instance when a control changes.
    """

    # Mouse pixels from neutral to full virtual-stick deflection.
    full_roll_pixels: int = 650
    full_pitch_pixels: int = 450
    # Fraction of the normalized axis ignored around its centre.
    deadzone: float = 0.025
    # Normalized input magnitude at which output reaches full deflection.
    outer_threshold: float = 1.0
    # Values above 1 provide finer movement near centre; 1 is linear.
    response_exponent: float = 1.65
    # Exponential moving-average coefficient. 1 means no smoothing.
    smoothing: float = 0.24
    mouse_down_is_pitch_up: bool = True
    output_rate_hz: int = 120
    focus_check_rate_hz: int = 10
    centre_pointer_on_engage: bool = True

    def validated(self) -> Config:
        """Return a range-constrained copy safe for calculations and loops.

        Validation occurs both after loading JSON and after reading UI controls.
        In particular, travel and rates can never become zero and cause a
        division error or a tight worker loop.
        """
        safe_deadzone = float(clamp_number(self.deadzone, 0.0, 0.25))
        # The gap guarantees a usable response range and avoids division by 0.
        safe_outer_threshold = float(
            clamp_number(self.outer_threshold, safe_deadzone + 0.05, 1.0)
        )
        return Config(
            full_roll_pixels=int(clamp_number(self.full_roll_pixels, 100, 2000)),
            full_pitch_pixels=int(clamp_number(self.full_pitch_pixels, 100, 2000)),
            deadzone=safe_deadzone,
            outer_threshold=safe_outer_threshold,
            response_exponent=float(clamp_number(self.response_exponent, 0.5, 3.0)),
            smoothing=float(clamp_number(self.smoothing, 0.01, 1.0)),
            mouse_down_is_pitch_up=bool(self.mouse_down_is_pitch_up),
            output_rate_hz=int(clamp_number(self.output_rate_hz, 30, 240)),
            focus_check_rate_hz=int(clamp_number(self.focus_check_rate_hz, 1, 30)),
            centre_pointer_on_engage=bool(self.centre_pointer_on_engage),
        )


DEFAULT_CONFIG: Final = Config()
CONFIG_FIELD_NAMES: Final = {field.name for field in fields(Config)}


def clamp_number(value: int | float, minimum: int | float, maximum: int | float) -> int | float:
    """Clamp a persisted numeric value, treating booleans/NaN as invalid."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return minimum
    if not math.isfinite(float(value)):
        return minimum
    return max(minimum, min(maximum, value))


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def apply_deadzone(value: float, deadzone: float) -> float:
    """Remove the centre deadzone and rescale the remaining range to 0..1."""
    safe_deadzone = clamp(deadzone, 0.0, 0.999)
    magnitude = abs(value)
    if magnitude <= safe_deadzone:
        return 0.0
    scaled = (magnitude - safe_deadzone) / (1.0 - safe_deadzone)
    return math.copysign(scaled, value)


def apply_response_curve(value: float, exponent: float) -> float:
    """Apply a signed power curve without losing the axis direction."""
    safe_exponent = max(0.01, exponent)
    return math.copysign(abs(value) ** safe_exponent, value)


def process_axis(raw_value: float, config: Config) -> float:
    """Apply deadzone, outer saturation, and response curve to one axis.

    The range between the inner deadzone and outer threshold is remapped to the
    complete 0..1 output range before applying the curve. This makes each
    control independent and predictable: deadzone changes the start point,
    outer threshold changes the full-deflection point, and curve changes only
    the shape between them.
    """
    safe = config.validated()
    value = clamp(raw_value, -1.0, 1.0)
    magnitude = abs(value)
    if magnitude <= safe.deadzone:
        return 0.0
    if magnitude >= safe.outer_threshold:
        return math.copysign(1.0, value)
    normalized = (magnitude - safe.deadzone) / (
        safe.outer_threshold - safe.deadzone
    )
    curved = normalized ** safe.response_exponent
    return math.copysign(clamp(curved, 0.0, 1.0), value)


def calculate_targets(
    x: int,
    y: int,
    centre_x: int,
    centre_y: int,
    config: Config,
) -> tuple[float, float]:
    """Convert an absolute pointer position to processed roll and pitch."""
    safe = config.validated()
    roll = process_axis((x - centre_x) / safe.full_roll_pixels, safe)
    pitch_raw = (y - centre_y) / safe.full_pitch_pixels
    if safe.mouse_down_is_pitch_up:
        pitch_raw = -pitch_raw
    return roll, process_axis(pitch_raw, safe)


def _config_from_mapping(values: object) -> Config:
    """Create a validated Config from known keys in an untrusted JSON value."""
    if not isinstance(values, dict):
        raise ValueError("a settings section is missing or invalid")
    known = {name: values[name] for name in CONFIG_FIELD_NAMES if name in values}
    return Config(**known).validated()


def load_config_bundle(
    path: Path = CONFIG_PATH,
) -> tuple[Config, dict[str, Config], str | None]:
    """Load active settings and named presets with v1 migration support.

    Missing files are expected on first launch and do not produce a warning.
    Unknown JSON fields are ignored for forward/backward tolerance.
    """
    if not path.exists():
        return DEFAULT_CONFIG, {}, None
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            raise ValueError("the settings document is not an object")
        version = document.get("version")
        if version not in (1, CONFIG_VERSION):
            raise ValueError("the settings version is unsupported")
        config = _config_from_mapping(document.get("settings"))
        presets: dict[str, Config] = {}
        if version == CONFIG_VERSION:
            raw_presets = document.get("presets", {})
            if not isinstance(raw_presets, dict):
                raise ValueError("the presets section is invalid")
            for raw_name, raw_settings in raw_presets.items():
                if isinstance(raw_name, str) and raw_name.strip():
                    presets[raw_name.strip()] = _config_from_mapping(raw_settings)
        return config, presets, None
    except (OSError, UnicodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
        return DEFAULT_CONFIG, {}, f"Settings could not be loaded ({exc}); defaults are in use."


def load_config(path: Path = CONFIG_PATH) -> tuple[Config, str | None]:
    """Compatibility helper returning only the active configuration."""
    config, _presets, warning = load_config_bundle(path)
    return config, warning


def load_guide_acknowledged(path: Path = CONFIG_PATH) -> bool:
    """Return whether the one-time MSFS calibration guide was acknowledged.

    This UI preference is deliberately kept outside ``Config`` so aircraft
    presets never copy or alter it. Missing and older settings files return
    False, causing the important guide to appear once after an upgrade.
    """
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            return False
        return document.get("msfs_setup_guide_acknowledged") is True
    except (OSError, UnicodeError, json.JSONDecodeError):
        return False


def save_config_bundle(
    config: Config,
    presets: dict[str, Config],
    path: Path = CONFIG_PATH,
    *,
    guide_acknowledged: bool | None = None,
) -> str | None:
    """Atomically persist active settings and all named presets."""
    if guide_acknowledged is None:
        guide_acknowledged = load_guide_acknowledged(path)
    document = {
        "version": CONFIG_VERSION,
        "settings": asdict(config.validated()),
        "presets": {
            name: asdict(preset.validated())
            for name, preset in sorted(presets.items(), key=lambda item: item[0].casefold())
        },
        # Application-level preference; intentionally not part of a preset.
        "msfs_setup_guide_acknowledged": guide_acknowledged,
    }
    # Replace only after the complete temporary file is written, so a crash
    # cannot normally leave a half-written primary settings file.
    temporary = path.with_suffix(path.suffix + ".tmp")
    try:
        temporary.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
        temporary.replace(path)
        return None
    except OSError as exc:
        try:
            temporary.unlink(missing_ok=True)
        except OSError:
            pass
        return f"Settings could not be saved: {exc}"


def save_config(config: Config, path: Path = CONFIG_PATH) -> str | None:
    """Compatibility helper that saves active settings without presets."""
    return save_config_bundle(config, {}, path)


# ---------------------------------------------------------------------------
# Windows foreground-window integration
# ---------------------------------------------------------------------------


class POINT(ctypes.Structure):
    _fields_ = [("x", wintypes.LONG), ("y", wintypes.LONG)]


class RECT(ctypes.Structure):
    _fields_ = [
        ("left", wintypes.LONG),
        ("top", wintypes.LONG),
        ("right", wintypes.LONG),
        ("bottom", wintypes.LONG),
    ]


class WindowsIntegration:
    """Small, non-raising facade over the Win32 calls needed by the utility.

    Process-name detection is authoritative. Window-title matching is retained
    as a fallback because Windows may deny access to another process's image.
    """
    PROCESS_QUERY_LIMITED_INFORMATION: Final = 0x1000
    ALLOWED_PROCESS_NAMES: Final = ("flightsimulator.exe",)
    ALLOWED_TITLE_FRAGMENTS: Final = ("microsoft flight simulator",)

    def __init__(self) -> None:
        self.user32 = ctypes.WinDLL("user32", use_last_error=True)
        self.kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._define_signatures()

    def _define_signatures(self) -> None:
        """Declare ctypes signatures to prevent pointer/handle truncation."""
        self.user32.GetForegroundWindow.argtypes = []
        self.user32.GetForegroundWindow.restype = wintypes.HWND
        self.user32.GetWindowTextLengthW.argtypes = [wintypes.HWND]
        self.user32.GetWindowTextLengthW.restype = ctypes.c_int
        self.user32.GetWindowTextW.argtypes = [wintypes.HWND, wintypes.LPWSTR, ctypes.c_int]
        self.user32.GetWindowTextW.restype = ctypes.c_int
        self.user32.GetWindowThreadProcessId.argtypes = [wintypes.HWND, ctypes.POINTER(wintypes.DWORD)]
        self.user32.GetWindowThreadProcessId.restype = wintypes.DWORD
        self.user32.GetClientRect.argtypes = [wintypes.HWND, ctypes.POINTER(RECT)]
        self.user32.GetClientRect.restype = wintypes.BOOL
        self.user32.ClientToScreen.argtypes = [wintypes.HWND, ctypes.POINTER(POINT)]
        self.user32.ClientToScreen.restype = wintypes.BOOL
        self.kernel32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
        self.kernel32.OpenProcess.restype = wintypes.HANDLE
        self.kernel32.QueryFullProcessImageNameW.argtypes = [
            wintypes.HANDLE,
            wintypes.DWORD,
            wintypes.LPWSTR,
            ctypes.POINTER(wintypes.DWORD),
        ]
        self.kernel32.QueryFullProcessImageNameW.restype = wintypes.BOOL
        self.kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
        self.kernel32.CloseHandle.restype = wintypes.BOOL

    def foreground_window(self) -> int:
        return int(self.user32.GetForegroundWindow() or 0)

    def window_title(self, hwnd: int) -> str:
        if not hwnd:
            return ""
        length = self.user32.GetWindowTextLengthW(hwnd)
        if length <= 0:
            return ""
        buffer = ctypes.create_unicode_buffer(length + 1)
        return buffer.value if self.user32.GetWindowTextW(hwnd, buffer, len(buffer)) else ""

    def process_name(self, hwnd: int) -> str:
        """Return the foreground executable basename, or empty on denial."""
        if not hwnd:
            return ""
        process_id = wintypes.DWORD()
        if not self.user32.GetWindowThreadProcessId(hwnd, ctypes.byref(process_id)):
            return ""
        handle = self.kernel32.OpenProcess(
            self.PROCESS_QUERY_LIMITED_INFORMATION, False, process_id.value
        )
        if not handle:
            return ""
        try:
            capacity = wintypes.DWORD(32768)
            buffer = ctypes.create_unicode_buffer(capacity.value)
            if not self.kernel32.QueryFullProcessImageNameW(
                handle, 0, buffer, ctypes.byref(capacity)
            ):
                return ""
            return Path(buffer.value).name.lower()
        finally:
            self.kernel32.CloseHandle(handle)

    def is_msfs_foreground(self) -> bool:
        """Whether the current foreground window can be identified as MSFS."""
        hwnd = self.foreground_window()
        if not hwnd:
            return False
        try:
            if self.process_name(hwnd) in self.ALLOWED_PROCESS_NAMES:
                return True
            title = self.window_title(hwnd).lower()
            return any(fragment in title for fragment in self.ALLOWED_TITLE_FRAGMENTS)
        except OSError:
            return False

    def foreground_client_centre(self) -> tuple[int, int] | None:
        """Return the foreground client-area centre in screen coordinates."""
        hwnd = self.foreground_window()
        if not hwnd:
            return None
        rect = RECT()
        if not self.user32.GetClientRect(hwnd, ctypes.byref(rect)):
            return None
        top_left = POINT(rect.left, rect.top)
        bottom_right = POINT(rect.right, rect.bottom)
        if not self.user32.ClientToScreen(hwnd, ctypes.byref(top_left)):
            return None
        if not self.user32.ClientToScreen(hwnd, ctypes.byref(bottom_right)):
            return None
        return ((top_left.x + bottom_right.x) // 2, (top_left.y + bottom_right.y) // 2)


# ---------------------------------------------------------------------------
# Thread-safe controller
# ---------------------------------------------------------------------------


class Gamepad(Protocol):
    """The portion of vgamepad's API used by this application."""

    def left_joystick_float(self, *, x_value_float: float, y_value_float: float) -> None: ...
    def update(self) -> None: ...


class MouseController(Protocol):
    """The portion of pynput's mouse controller used by this application."""

    position: tuple[int, int]


@dataclass(slots=True)
class RuntimeState:
    """Mutable control state shared by listeners, workers, and the UI.

    Access every field while holding ``YokeController._lock``. This is separate
    from ``Config`` because none of these transient values should be persisted.
    """

    active: bool = False
    right_button_held: bool = False
    msfs_foreground: bool = False
    controller_available: bool = False
    centre_x: int = 0
    centre_y: int = 0
    look_offset_x: int = 0
    look_offset_y: int = 0
    target_roll: float = 0.0
    target_pitch: float = 0.0
    smooth_roll: float = 0.0
    smooth_pitch: float = 0.0


@dataclass(frozen=True, slots=True)
class Snapshot:
    """Immutable subset of runtime state that is safe for the UI to consume."""

    active: bool
    right_button_held: bool
    msfs_foreground: bool
    controller_available: bool
    roll: float
    pitch: float


# Queue messages are intentionally simple: the first item identifies the event
# and the second carries its payload. Add handling in MouseYokeApp._poll when
# introducing a new event type.
UiEvent = tuple[str, object]


class YokeController:
    """Coordinate input listeners, virtual-stick output, and focus safety.

    Public methods may be called from either Tk callbacks or global keyboard
    callbacks. Shared configuration and runtime state are guarded by ``_lock``;
    slow OS calls and log delivery should stay outside that lock where possible.
    """

    def __init__(self, config: Config, events: queue.Queue[UiEvent]) -> None:
        self._config = config.validated()
        self._events = events
        self._windows = WindowsIntegration()
        self._state = RuntimeState()
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._shutdown_lock = threading.Lock()
        self._shutdown_started = False
        self._gamepad: Gamepad | None = None
        self._mouse: MouseController | None = None
        self._mouse_listener: Any = None
        self._keyboard_listener: Any = None
        self._threads: list[threading.Thread] = []
        self._pressed_keys: set[object] = set()
        self._keyboard: Any = None
        self._mouse_module: Any = None

    def log(self, message: str, level: str = "info") -> None:
        """Send a log entry to the UI without touching Tk from this thread."""
        self._events.put(("log", (level, message)))

    def get_config(self) -> Config:
        """Return the current immutable configuration snapshot."""
        with self._lock:
            return self._config

    def set_config(self, config: Config) -> None:
        """Atomically apply a validated configuration snapshot."""
        with self._lock:
            self._config = config.validated()

    def snapshot(self) -> Snapshot:
        """Copy displayable state while holding the lock only briefly."""
        with self._lock:
            state = self._state
            return Snapshot(
                state.active,
                state.right_button_held,
                state.msfs_foreground,
                state.controller_available,
                state.smooth_roll,
                state.smooth_pitch,
            )

    def start(self) -> bool:
        """Initialize hardware, input listeners, and worker threads.

        Hardware packages are imported here rather than at module import time.
        This permits pure configuration/axis tests on machines without ViGEm.
        A failed start leaves the UI open so it can show actionable diagnostics.
        """
        try:
            import vgamepad as vg
            from pynput import keyboard, mouse

            self._keyboard = keyboard
            self._mouse_module = mouse
            self._gamepad = vg.VX360Gamepad()
            self._mouse = mouse.Controller()
            self._send_neutral()
            with self._lock:
                self._state.controller_available = True
        except (ImportError, OSError, RuntimeError) as exc:
            self.log(
                "Virtual controller could not start. Install pynput, vgamepad, and the "
                f"ViGEmBus driver. Details: {exc}",
                "error",
            )
            return False

        self._mouse_listener = mouse.Listener(
            on_move=self._on_mouse_move,
            on_click=self._on_mouse_click,
        )
        self._keyboard_listener = keyboard.Listener(
            on_press=self._on_key_press,
            on_release=self._on_key_release,
        )
        self._threads = [
            threading.Thread(target=self._guarded_output_loop, name="gamepad-output", daemon=True),
            threading.Thread(target=self._guarded_focus_loop, name="focus-watch", daemon=True),
        ]
        try:
            for thread in self._threads:
                thread.start()
            self._mouse_listener.start()
            self._keyboard_listener.start()
        except (OSError, RuntimeError) as exc:
            self.log(f"Input listeners could not start: {exc}", "error")
            self.shutdown()
            return False
        self.log("Virtual Xbox controller and global hotkeys are ready.")
        return True

    def _guarded_output_loop(self) -> None:
        try:
            self._output_loop()
        except Exception as exc:
            self._worker_failed("gamepad output", exc)

    def _guarded_focus_loop(self) -> None:
        try:
            self._focus_loop()
        except Exception as exc:
            self._worker_failed("focus monitor", exc)

    def _worker_failed(self, worker: str, exc: Exception) -> None:
        """Disengage after an unexpected worker failure and request UI exit."""
        self.disengage(f"{worker} failed")
        self.log(f"The {worker} stopped unexpectedly: {type(exc).__name__}: {exc}", "error")
        self._events.put(("fatal", worker))

    def _send_neutral(self) -> None:
        """Synchronously command the virtual left stick to exact centre."""
        gamepad = self._gamepad
        if gamepad is None:
            return
        gamepad.left_joystick_float(x_value_float=0.0, y_value_float=0.0)
        gamepad.update()

    def engage(self) -> None:
        """Capture a neutral point and activate output if MSFS has focus."""
        if self._gamepad is None or self._mouse is None:
            self.log("Cannot engage because the virtual controller is unavailable.", "error")
            return
        if not self._windows.is_msfs_foreground():
            self.log("Engage ignored: MSFS must be the foreground window.", "warning")
            return
        config = self.get_config()
        try:
            if config.centre_pointer_on_engage:
                centre = self._windows.foreground_client_centre()
                if centre is not None:
                    self._mouse.position = centre
                    time.sleep(0.015)
            x, y = self._mouse.position
        except (OSError, RuntimeError) as exc:
            self.log(f"The mouse neutral point could not be read: {exc}", "error")
            return
        with self._lock:
            state = self._state
            state.centre_x, state.centre_y = int(x), int(y)
            state.target_roll = state.target_pitch = 0.0
            state.smooth_roll = state.smooth_pitch = 0.0
            state.active = True
        try:
            self._send_neutral()
        except (OSError, RuntimeError) as exc:
            self.log(f"The virtual controller rejected the engage command: {exc}", "error")
            self.disengage("controller error")
            return
        self.log(f"Mouse yoke engaged; neutral point is ({int(x)}, {int(y)}).")

    def disengage(self, reason: str | None = None) -> None:
        """Deactivate output and make a best-effort immediate neutral command."""
        with self._lock:
            was_active = self._state.active
            self._state.active = False
            self._state.right_button_held = False
            self._state.target_roll = self._state.target_pitch = 0.0
            self._state.smooth_roll = self._state.smooth_pitch = 0.0
        try:
            self._send_neutral()
        except (OSError, RuntimeError) as exc:
            self.log(f"Warning: the virtual stick could not be neutralized: {exc}", "error")
        if was_active:
            suffix = f" ({reason})" if reason else ""
            self.log(f"Mouse yoke disengaged{suffix}.")

    def toggle(self) -> None:
        """Toggle engagement; used by both F8 and the UI button."""
        if self.snapshot().active:
            self.disengage("F8")
        else:
            self.engage()

    def recenter(self) -> None:
        """Use the current pointer position as neutral while remaining active."""
        if self._mouse is None:
            self.log("Cannot recenter because mouse input is unavailable.", "error")
            return
        with self._lock:
            if not self._state.active:
                self.log("Recenter ignored: engage the mouse yoke first.", "warning")
                return
        try:
            x, y = self._mouse.position
        except (OSError, RuntimeError) as exc:
            self.log(f"The pointer position could not be read: {exc}", "error")
            return
        with self._lock:
            state = self._state
            state.centre_x, state.centre_y = int(x), int(y)
            state.target_roll = state.target_pitch = 0.0
            state.smooth_roll = state.smooth_pitch = 0.0
        try:
            self._send_neutral()
        except (OSError, RuntimeError) as exc:
            self.log(f"The virtual stick could not be neutralized: {exc}", "error")
            self.disengage("controller error")
            return
        self.log(f"Neutral point recentered at ({int(x)}, {int(y)}).")

    def _on_mouse_move(self, x: int, y: int, *_args: object) -> None:
        """Update targets only; actual gamepad I/O belongs to the output loop."""
        with self._lock:
            state = self._state
            if not state.active or state.right_button_held or not state.msfs_foreground:
                return
            config = self._config
            centre_x, centre_y = state.centre_x, state.centre_y
        roll, pitch = calculate_targets(int(x), int(y), centre_x, centre_y, config)
        with self._lock:
            if self._state.active and not self._state.right_button_held:
                self._state.target_roll, self._state.target_pitch = roll, pitch

    def _on_mouse_click(self, x: int, y: int, button: object, pressed: bool, *_args: object) -> None:
        """Freeze yoke output during MSFS right-button free-look.

        MSFS may hide, warp, or restore the pointer during camera movement. The
        offset captured on press lets us move the logical neutral point on
        release so the pre-look control displacement is preserved exactly.
        """
        if self._mouse_module is None or button != self._mouse_module.Button.right:
            return
        message: str | None = None
        with self._lock:
            state = self._state
            if not state.active:
                return
            if pressed:
                state.right_button_held = True
                state.look_offset_x = int(x) - state.centre_x
                state.look_offset_y = int(y) - state.centre_y
                message = "Free-look active; yoke output is frozen."
            elif state.right_button_held:
                state.centre_x = int(x) - state.look_offset_x
                state.centre_y = int(y) - state.look_offset_y
                state.right_button_held = False
                state.target_roll, state.target_pitch = calculate_targets(
                    int(x), int(y), state.centre_x, state.centre_y, self._config
                )
                message = "Free-look released; yoke position restored."
        if message:
            self.log(message)

    def _on_key_press(self, key: object) -> None:
        """Handle global hotkeys while suppressing key-repeat toggles."""
        keyboard = self._keyboard
        if keyboard is None:
            return
        with self._lock:
            first_press = key not in self._pressed_keys
            self._pressed_keys.add(key)
            ctrl_down = keyboard.Key.ctrl_l in self._pressed_keys or keyboard.Key.ctrl_r in self._pressed_keys
            alt_down = keyboard.Key.alt_l in self._pressed_keys or keyboard.Key.alt_r in self._pressed_keys
        if not first_press:
            return
        if key == keyboard.Key.f8:
            self.toggle()
        elif key == keyboard.Key.esc:
            if self.snapshot().active:
                self.disengage("Esc")
        elif key == keyboard.Key.end and ctrl_down and alt_down:
            self.log("Ctrl+Alt+End pressed; shutting down.")
            self._events.put(("request_close", None))

    def _on_key_release(self, key: object) -> None:
        with self._lock:
            self._pressed_keys.discard(key)

    def _output_loop(self) -> None:
        """Smooth target axes and publish them at the configured output rate."""
        while not self._stop.is_set():
            started = time.perf_counter()
            with self._lock:
                config = self._config
                active = self._state.active
                if active:
                    state = self._state
                    # This is an exponential moving average. Smoothing=1 snaps
                    # to the target; smaller coefficients approach it gradually.
                    state.smooth_roll += (state.target_roll - state.smooth_roll) * config.smoothing
                    state.smooth_pitch += (state.target_pitch - state.smooth_pitch) * config.smoothing
                    roll = clamp(state.smooth_roll, -1.0, 1.0)
                    pitch = clamp(state.smooth_pitch, -1.0, 1.0)
                else:
                    roll = pitch = 0.0
            if active and self._gamepad is not None:
                self._gamepad.left_joystick_float(x_value_float=roll, y_value_float=pitch)
                self._gamepad.update()
            interval = 1.0 / max(1, config.output_rate_hz)
            self._stop.wait(max(0.0, interval - (time.perf_counter() - started)))

    def _focus_loop(self) -> None:
        """Monitor foreground focus and enforce automatic disengagement."""
        previous: bool | None = None
        while not self._stop.is_set():
            is_foreground = self._windows.is_msfs_foreground()
            with self._lock:
                self._state.msfs_foreground = is_foreground
                active = self._state.active
                rate = self._config.focus_check_rate_hz
            if previous is not None and is_foreground != previous:
                self.log("MSFS is now foreground." if is_foreground else "MSFS is no longer foreground.")
            previous = is_foreground
            if active and not is_foreground:
                self.disengage("MSFS lost focus")
            self._stop.wait(1.0 / max(1, rate))

    def shutdown(self) -> None:
        """Neutralize and stop all background activity exactly once.

        Joins are bounded because OS-level input hooks must never prevent the UI
        from closing indefinitely. Daemon threads remain a final safety net.
        """
        with self._shutdown_lock:
            if self._shutdown_started:
                return
            self._shutdown_started = True
        self._stop.set()
        self.disengage("application closing")
        for listener in (self._mouse_listener, self._keyboard_listener):
            if listener is not None:
                try:
                    listener.stop()
                except (OSError, RuntimeError):
                    pass
        current = threading.current_thread()
        for thread in self._threads:
            if thread is not current and thread.is_alive():
                thread.join(timeout=1.0)
        for listener in (self._mouse_listener, self._keyboard_listener):
            if listener is not None and listener is not current:
                try:
                    listener.join(timeout=1.0)
                except (OSError, RuntimeError):
                    pass
        with self._lock:
            self._state.controller_available = False


# ---------------------------------------------------------------------------
# Tkinter user interface
# ---------------------------------------------------------------------------


class ToolTip:
    """Minimal hover tooltip used to explain settings without UI clutter."""

    def __init__(self, widget: tk.Widget, text: str) -> None:
        self.widget = widget
        self.text = text
        self.window: tk.Toplevel | None = None
        widget.bind("<Enter>", self._show, add="+")
        widget.bind("<Leave>", self._hide, add="+")

    def _show(self, _event: tk.Event[tk.Misc]) -> None:
        if self.window is not None:
            return
        self.window = tk.Toplevel(self.widget)
        self.window.wm_overrideredirect(True)
        self.window.wm_geometry(f"+{self.widget.winfo_rootx() + 16}+{self.widget.winfo_rooty() + 24}")
        ttk.Label(self.window, text=self.text, padding=6, wraplength=280).pack()

    def _hide(self, _event: tk.Event[tk.Misc]) -> None:
        if self.window is not None:
            self.window.destroy()
            self.window = None


class MouseYokeApp:
    """Build and update the Tkinter interface on the process's main thread."""

    POLL_MS: Final = 100
    GRAPH_MARGIN_LEFT: Final = 70
    GRAPH_MARGIN_RIGHT: Final = 24
    GRAPH_MARGIN_TOP: Final = 30
    GRAPH_MARGIN_BOTTOM: Final = 58

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title(APP_TITLE)
        self.root.geometry("940x920")
        self.root.minsize(780, 760)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.events: queue.Queue[UiEvent] = queue.Queue()
        self.config, self.presets, load_warning = load_config_bundle()
        self.guide_acknowledged = load_guide_acknowledged()
        self.controller = YokeController(self.config, self.events)
        self._closing = False
        self._save_after_id: str | None = None
        self._log_lines: deque[str] = deque(maxlen=200)
        self._slider_vars: dict[str, tk.DoubleVar] = {}
        self._value_labels: dict[str, ttk.Label] = {}
        self._bool_vars: dict[str, tk.BooleanVar] = {}
        self._graph_after_id: str | None = None
        self._graph_cursor_items: list[int] = []
        self._build_ui()
        # Populate controls only after every Tk variable/value label exists;
        # slider callbacks may otherwise observe a partially constructed form.
        self._set_controls_from_config(self.config)
        if load_warning:
            self._append_log("warning", load_warning)
        self.controller.start()
        self.root.after(self.POLL_MS, self._poll)
        if not self.guide_acknowledged:
            # Delay until the main window is visible so the modal has a clear
            # parent and does not appear behind Tk during startup.
            self.root.after(600, self._show_msfs_setup_guide)

    def _build_ui(self) -> None:
        """Construct status, command, settings, output, and log panels."""
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        outer = ttk.Frame(self.root, padding=14)
        outer.grid(sticky="nsew")
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(4, weight=1)

        status = ttk.LabelFrame(outer, text="Status", padding=10)
        status.grid(row=0, column=0, sticky="ew")
        for column in range(4):
            status.columnconfigure(column, weight=1)
        self.status_labels: dict[str, ttk.Label] = {}
        for column, (name, title) in enumerate(
            (("msfs", "MSFS Window"), ("yoke", "Mouse Yoke"), ("look", "Free-look"), ("controller", "Controller"))
        ):
            ttk.Label(status, text=title).grid(row=0, column=column)
            label = ttk.Label(status, text="Checking…", anchor="center", padding=5)
            label.grid(row=1, column=column, sticky="ew", padx=3)
            self.status_labels[name] = label

        controls = ttk.Frame(outer, padding=(0, 10))
        controls.grid(row=1, column=0, sticky="ew")
        self.engage_button = ttk.Button(controls, text="Engage", command=self._toggle)
        self.engage_button.pack(side="left", padx=(0, 6))
        ttk.Button(controls, text="Recenter", command=self.controller.recenter).pack(side="left", padx=6)
        ttk.Button(controls, text="Reset Defaults", command=self._reset_defaults).pack(side="left", padx=6)
        guide_button = ttk.Button(
            controls,
            text="MSFS Setup Guide",
            command=self._show_msfs_setup_guide,
        )
        guide_button.pack(side="left", padx=6)
        ToolTip(
            guide_button,
            "Open the required MSFS controller calibration baseline. Use it to prevent MSFS from applying a second response curve on top of this app.",
        )
        ttk.Button(controls, text="Exit", command=self.close).pack(side="right")

        content = ttk.Panedwindow(outer, orient="horizontal")
        content.grid(row=2, column=0, sticky="nsew")
        settings = ttk.LabelFrame(content, text="Configuration", padding=10)
        output = ttk.LabelFrame(content, text="Live Output", padding=10)
        content.add(settings, weight=3)
        content.add(output, weight=2)
        settings.columnconfigure(1, weight=1)

        slider_specs = (
            ("full_roll_pixels", "Roll travel", 100, 2000, 10, "px", "Horizontal distance from neutral used as the input range. Increase it for slower, less sensitive roll control; decrease it for faster roll response."),
            ("full_pitch_pixels", "Pitch travel", 100, 2000, 10, "px", "Vertical distance from neutral used as the input range. Increase it for slower, less sensitive pitch control; decrease it for faster pitch response."),
            ("deadzone", "Centre deadzone", 0.0, 0.25, 0.005, "", "Input around neutral that is ignored. Increase it to suppress pointer jitter or unintended drift; decrease it for earlier, more precise response near centre."),
            ("outer_threshold", "Outer threshold", 0.30, 1.0, 0.01, "", "Input level that produces full stick deflection. Lower it to reach maximum control with less mouse travel; raise it to preserve more usable travel before saturation."),
            ("response_exponent", "Response curve", 0.5, 3.0, 0.05, "", "Shapes response between the deadzone and outer threshold. 1.00 is linear; above 1 softens control near centre, while below 1 makes it more responsive near centre."),
            ("smoothing", "Response smoothing", 0.01, 1.0, 0.01, "", "Controls how quickly output catches up to the mouse. Increase toward 1.00 for immediate response; decrease for steadier but more delayed movement."),
            ("output_rate_hz", "Output rate", 30, 240, 1, "Hz", "How often the virtual stick is updated. Higher values may feel smoother but use slightly more CPU; 120 Hz is a good default."),
            ("focus_check_rate_hz", "Focus check rate", 1, 30, 1, "Hz", "How often the app checks that MSFS still has focus. Higher values disengage sooner after focus loss but perform more checks."),
        )
        for row, spec in enumerate(slider_specs):
            self._add_slider(settings, row, *spec)

        bool_row = len(slider_specs)
        for offset, (name, text, tip) in enumerate(
            (
                ("mouse_down_is_pitch_up", "Mouse down commands pitch up", "Enabled: moving the mouse down raises the nose, like pulling a physical yoke. Disabled: moving the mouse down lowers the nose."),
                ("centre_pointer_on_engage", "Centre pointer when engaging", "Enabled: engaging moves the pointer to the middle of MSFS before capturing neutral. Disabled: the current pointer position becomes neutral."),
            )
        ):
            variable = tk.BooleanVar()
            check = ttk.Checkbutton(settings, text=text, variable=variable, command=self._settings_changed)
            check.grid(row=bool_row + offset, column=0, columnspan=3, sticky="w", pady=4)
            ToolTip(check, tip)
            self._bool_vars[name] = variable

        preset_frame = ttk.LabelFrame(settings, text="Aircraft Presets", padding=8)
        preset_frame.grid(
            row=bool_row + len(self._bool_vars),
            column=0,
            columnspan=3,
            sticky="ew",
            pady=(10, 0),
        )
        preset_frame.columnconfigure(0, weight=1)
        self.preset_name = tk.StringVar()
        self.preset_combo = ttk.Combobox(
            preset_frame,
            textvariable=self.preset_name,
            values=self._preset_names(),
        )
        self.preset_combo.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 6))
        ToolTip(
            self.preset_combo,
            "Select an existing aircraft preset, or type a new descriptive name such as 'Cessna 172 - Cruise'.",
        )
        ttk.Button(preset_frame, text="Load", command=self._load_preset).grid(row=1, column=0, sticky="ew", padx=(0, 3))
        ttk.Button(preset_frame, text="Save", command=self._save_preset).grid(row=1, column=1, sticky="ew", padx=3)
        ttk.Button(preset_frame, text="Delete", command=self._delete_preset).grid(row=1, column=2, sticky="ew", padx=(3, 0))

        ttk.Label(output, text="Roll / Ailerons").pack(anchor="w")
        self.roll_meter = ttk.Progressbar(output, maximum=200, value=100)
        self.roll_meter.pack(fill="x", pady=(2, 2))
        self.roll_value = ttk.Label(output, text="0.000", anchor="center")
        self.roll_value.pack(fill="x", pady=(0, 12))
        ttk.Label(output, text="Pitch / Elevator").pack(anchor="w")
        self.pitch_meter = ttk.Progressbar(output, maximum=200, value=100)
        self.pitch_meter.pack(fill="x", pady=(2, 2))
        self.pitch_value = ttk.Label(output, text="0.000", anchor="center")
        self.pitch_value.pack(fill="x", pady=(0, 16))
        ttk.Separator(output).pack(fill="x", pady=5)
        ttk.Label(
            output,
            text="F8  Engage / disengage\nEsc  Disengage and centre\nRight mouse  Hold for free-look\nCtrl+Alt+End  Exit safely",
            justify="left",
        ).pack(anchor="w", pady=8)

        graph_frame = ttk.LabelFrame(
            outer,
            text="Normalized Response Curve — Input % versus Virtual Stick Output %",
            padding=8,
        )
        graph_frame.grid(row=3, column=0, sticky="nsew", pady=(10, 0))
        graph_frame.columnconfigure(0, weight=1)
        graph_frame.rowconfigure(0, weight=1)
        self.response_graph = tk.Canvas(
            graph_frame,
            height=270,
            background="#ffffff",
            highlightthickness=1,
            highlightbackground="#a0a0a0",
        )
        self.response_graph.grid(row=0, column=0, sticky="nsew")
        self.response_graph.bind("<Configure>", self._schedule_graph_redraw)
        self.response_graph.bind("<Motion>", self._show_graph_cursor)
        self.response_graph.bind("<Leave>", self._hide_graph_cursor)
        ToolTip(
            self.response_graph,
            "The horizontal axis is normalized mouse input and the vertical axis is virtual-stick output. Hover inside the graph for exact values.",
        )

        log_frame = ttk.LabelFrame(outer, text="Status Log", padding=8)
        log_frame.grid(row=4, column=0, sticky="nsew", pady=(10, 0))
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, height=10, wrap="word", state="disabled")
        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        self.log_text.grid(row=0, column=0, sticky="nsew")
        scrollbar.grid(row=0, column=1, sticky="ns")

    def _add_slider(
        self,
        parent: ttk.LabelFrame,
        row: int,
        name: str,
        title: str,
        minimum: float,
        maximum: float,
        resolution: float,
        suffix: str,
        tooltip: str,
    ) -> None:
        """Create one labelled, quantized slider with a live value readout."""
        label = ttk.Label(parent, text=title)
        label.grid(row=row, column=0, sticky="w", padx=(0, 8), pady=4)
        ToolTip(label, tooltip)
        variable = tk.DoubleVar()

        def changed(value: str, field_name: str = name, step: float = resolution, unit: str = suffix) -> None:
            # ttk.Scale is continuous, so snap its value to the setting's useful
            # precision before applying and saving it.
            numeric = round(float(value) / step) * step
            variable.set(numeric)
            if step >= 1:
                shown = f"{int(numeric)}"
            elif step >= 0.01:
                shown = f"{numeric:.2f}"
            else:
                shown = f"{numeric:.3f}"
            self._value_labels[field_name].configure(text=f"{shown} {unit}".strip())
            self._settings_changed()

        slider = ttk.Scale(parent, from_=minimum, to=maximum, variable=variable, command=changed)
        slider.grid(row=row, column=1, sticky="ew", pady=4)
        ToolTip(slider, tooltip)
        value_label = ttk.Label(parent, width=9, anchor="e")
        value_label.grid(row=row, column=2, sticky="e", padx=(8, 0))
        self._slider_vars[name] = variable
        self._value_labels[name] = value_label

    def _config_from_controls(self) -> Config:
        """Read all widgets into one validated immutable configuration."""
        return Config(
            full_roll_pixels=round(self._slider_vars["full_roll_pixels"].get()),
            full_pitch_pixels=round(self._slider_vars["full_pitch_pixels"].get()),
            deadzone=self._slider_vars["deadzone"].get(),
            outer_threshold=self._slider_vars["outer_threshold"].get(),
            response_exponent=self._slider_vars["response_exponent"].get(),
            smoothing=self._slider_vars["smoothing"].get(),
            mouse_down_is_pitch_up=self._bool_vars["mouse_down_is_pitch_up"].get(),
            output_rate_hz=round(self._slider_vars["output_rate_hz"].get()),
            focus_check_rate_hz=round(self._slider_vars["focus_check_rate_hz"].get()),
            centre_pointer_on_engage=self._bool_vars["centre_pointer_on_engage"].get(),
        ).validated()

    def _set_controls_from_config(self, config: Config) -> None:
        """Display a configuration, used at startup and for Reset Defaults."""
        for name, variable in self._slider_vars.items():
            variable.set(float(getattr(config, name)))
            value = getattr(config, name)
            if name in ("full_roll_pixels", "full_pitch_pixels"):
                shown = f"{value} px"
            elif name in ("output_rate_hz", "focus_check_rate_hz"):
                shown = f"{value} Hz"
            elif name == "deadzone":
                shown = f"{value:.3f}"
            else:
                shown = f"{value:.2f}"
            self._value_labels[name].configure(text=shown)
        for name, variable in self._bool_vars.items():
            variable.set(bool(getattr(config, name)))

    def _settings_changed(self) -> None:
        """Apply settings live and debounce automatic disk persistence."""
        if not self._slider_vars or not self._bool_vars:
            return
        self.config = self._config_from_controls()
        self.controller.set_config(self.config)
        self._schedule_graph_redraw()
        if self._save_after_id is not None:
            self.root.after_cancel(self._save_after_id)
        # Dragging a slider can emit many changes per second. Waiting briefly
        # prevents needless disk writes while still feeling instantaneous.
        self._save_after_id = self.root.after(400, self._save_settings)

    def _save_settings(self) -> None:
        self._save_after_id = None
        error = save_config_bundle(
            self.config,
            self.presets,
            guide_acknowledged=self.guide_acknowledged,
        )
        if error:
            self._append_log("error", error)

    def _show_msfs_setup_guide(self) -> None:
        """Show the required neutral MSFS controller-profile baseline."""
        if self._closing:
            return
        existing = self.root.children.get("msfs_setup_guide")
        if isinstance(existing, tk.Toplevel):
            existing.lift()
            existing.focus_force()
            return

        dialog = tk.Toplevel(self.root, name="msfs_setup_guide")
        dialog.title("MSFS Controller Setup Guide")
        dialog.transient(self.root)
        dialog.resizable(True, True)
        dialog.minsize(650, 560)
        dialog.geometry("720x650")
        dialog.columnconfigure(0, weight=1)
        dialog.rowconfigure(0, weight=1)

        body = ttk.Frame(dialog, padding=18)
        body.grid(sticky="nsew")
        body.columnconfigure(0, weight=1)

        ttk.Label(
            body,
            text="Required MSFS sensitivity baseline",
            font=("TkDefaultFont", 15, "bold"),
        ).grid(row=0, column=0, sticky="w")
        ttk.Label(
            body,
            text=(
                "MSFS can process the virtual Xbox stick a second time after this app. "
                "A non-linear MSFS profile compounds the app curve and can cause the "
                "very rapid acceleration often felt near the edge of the control range."
            ),
            wraplength=670,
            justify="left",
        ).grid(row=1, column=0, sticky="ew", pady=(8, 12))

        steps = (
            "1. Start this app so the virtual Xbox 360 controller exists.",
            "2. In MSFS, open Options → Controls Options.",
            "3. Select the virtual Xbox 360 controller created by this app.",
            "4. Open its Sensitivity settings and use the neutral baseline below.",
            "5. Save the MSFS controller preset, then tune aircraft response here.",
        )
        ttk.Label(
            body,
            text="\n".join(steps),
            justify="left",
            wraplength=670,
        ).grid(row=2, column=0, sticky="ew", pady=(0, 12))

        values = ttk.LabelFrame(body, text="Recommended MSFS values", padding=10)
        values.grid(row=3, column=0, sticky="ew")
        values.columnconfigure(0, weight=1)
        values.columnconfigure(1, weight=1)
        recommended = (
            ("Sensitivity +", "0%"),
            ("Sensitivity −", "0%"),
            ("Dead Zone", "0%"),
            ("Neutral", "0%"),
            ("Extremity Dead Zone", "0%"),
            ("Reactivity", "100%"),
        )
        for row, (setting, value) in enumerate(recommended):
            ttk.Label(values, text=setting).grid(row=row, column=0, sticky="w", padx=8, pady=3)
            ttk.Label(values, text=value, font=("TkDefaultFont", 10, "bold")).grid(
                row=row, column=1, sticky="e", padx=8, pady=3
            )

        ttk.Label(
            body,
            text=(
                "Why this matters: with MSFS neutral, the blue graph in this app is the "
                "actual virtual-stick curve sent to the simulator. The app's default "
                "Response Curve of 1.65 deliberately softens the centre and becomes "
                "progressively steeper toward the edges. Set it to 1.00 for a fully "
                "linear baseline before tuning an aircraft. Response Smoothing affects "
                "timing rather than the static curve."
            ),
            wraplength=670,
            justify="left",
        ).grid(row=4, column=0, sticky="ew", pady=(14, 8))
        ttk.Label(
            body,
            text=(
                "MSFS labels can vary slightly by simulator update. If an option is not "
                "shown, leave the available curve and deadzone controls at their neutral "
                "or linear values. Assistance settings and aircraft flight models may "
                "still affect how a given aircraft responds."
            ),
            wraplength=670,
            justify="left",
            foreground="#555555",
        ).grid(row=5, column=0, sticky="ew", pady=(0, 14))

        def acknowledge() -> None:
            self.guide_acknowledged = True
            self._save_settings()
            self._append_log("info", "MSFS controller setup guide acknowledged.")
            dialog.destroy()

        button_row = ttk.Frame(body)
        button_row.grid(row=6, column=0, sticky="e")
        ttk.Button(button_row, text="Close", command=dialog.destroy).pack(side="right", padx=(6, 0))
        ttk.Button(
            button_row,
            text="I have configured MSFS",
            command=acknowledge,
        ).pack(side="right")
        dialog.protocol("WM_DELETE_WINDOW", dialog.destroy)
        dialog.grab_set()
        dialog.focus_force()

    def _schedule_graph_redraw(self, _event: tk.Event[tk.Misc] | None = None) -> None:
        """Coalesce resize/slider events into one graph render."""
        if self._graph_after_id is not None:
            self.root.after_cancel(self._graph_after_id)
        self._graph_after_id = self.root.after(20, self._draw_response_graph)

    def _graph_bounds(self) -> tuple[float, float, float, float] | None:
        """Return the drawable plot rectangle, excluding labels and legend."""
        width = self.response_graph.winfo_width()
        height = self.response_graph.winfo_height()
        left = float(self.GRAPH_MARGIN_LEFT)
        right = float(width - self.GRAPH_MARGIN_RIGHT)
        top = float(self.GRAPH_MARGIN_TOP)
        bottom = float(height - self.GRAPH_MARGIN_BOTTOM)
        if right - left < 100 or bottom - top < 100:
            return None
        return left, top, right, bottom

    @staticmethod
    def _graph_x(value: float, left: float, right: float) -> float:
        """Map normalized input -1..1 onto canvas X coordinates."""
        return left + ((value + 1.0) / 2.0) * (right - left)

    @staticmethod
    def _graph_y(value: float, top: float, bottom: float) -> float:
        """Map normalized output -1..1 onto inverted canvas Y coordinates."""
        return bottom - ((value + 1.0) / 2.0) * (bottom - top)

    def _draw_response_graph(self) -> None:
        """Render a detailed, symmetric response graph for the active settings.

        The graph intentionally excludes pixel travel and temporal smoothing:
        travel converts physical pixels into normalized input, while smoothing
        changes how quickly output reaches the curve rather than the curve's
        static input/output relationship.
        """
        self._graph_after_id = None
        canvas = self.response_graph
        canvas.delete("all")
        self._graph_cursor_items.clear()
        bounds = self._graph_bounds()
        if bounds is None:
            return
        left, top, right, bottom = bounds
        config = self.config.validated()

        x_dead_left = self._graph_x(-config.deadzone, left, right)
        x_dead_right = self._graph_x(config.deadzone, left, right)
        x_outer_left = self._graph_x(-config.outer_threshold, left, right)
        x_outer_right = self._graph_x(config.outer_threshold, left, right)

        # Background bands make the three processing regions visible before
        # the curve itself is examined: saturated, usable, and ignored input.
        canvas.create_rectangle(left, top, x_outer_left, bottom, fill="#fff1dc", outline="")
        canvas.create_rectangle(x_outer_right, top, right, bottom, fill="#fff1dc", outline="")
        canvas.create_rectangle(x_dead_left, top, x_dead_right, bottom, fill="#e9ecef", outline="")

        # Minor grid every 10%; stronger major grid and labels every 25%.
        for index in range(-10, 11):
            value = index / 10.0
            x = self._graph_x(value, left, right)
            y = self._graph_y(value, top, bottom)
            canvas.create_line(x, top, x, bottom, fill="#e6e6e6", width=1)
            canvas.create_line(left, y, right, y, fill="#e6e6e6", width=1)
        for index in range(-4, 5):
            value = index / 4.0
            x = self._graph_x(value, left, right)
            y = self._graph_y(value, top, bottom)
            colour = "#777777" if value == 0 else "#c1c1c1"
            width = 2 if value == 0 else 1
            canvas.create_line(x, top, x, bottom, fill=colour, width=width)
            canvas.create_line(left, y, right, y, fill=colour, width=width)
            percentage = f"{round(value * 100):+d}%" if value else "0%"
            canvas.create_text(x, bottom + 16, text=percentage, fill="#333333", font=("TkDefaultFont", 8))
            canvas.create_text(left - 10, y, text=percentage, fill="#333333", anchor="e", font=("TkDefaultFont", 8))

        canvas.create_rectangle(left, top, right, bottom, outline="#555555", width=1)
        canvas.create_text((left + right) / 2, bottom + 38, text="NORMALIZED MOUSE INPUT", fill="#222222", font=("TkDefaultFont", 9, "bold"))
        canvas.create_text(16, (top + bottom) / 2, text="STICK OUTPUT", angle=90, fill="#222222", font=("TkDefaultFont", 9, "bold"))

        # Dashed boundaries provide exact visual references even when a shaded
        # region is narrow. Labels use percentages to match common simulator UI.
        for x, label, colour in (
            (x_dead_left, f"Deadzone ±{config.deadzone * 100:.1f}%", "#6c757d"),
            (x_dead_right, "", "#6c757d"),
            (x_outer_left, f"Outer ±{config.outer_threshold * 100:.0f}%", "#d17a00"),
            (x_outer_right, "", "#d17a00"),
        ):
            canvas.create_line(x, top, x, bottom, fill=colour, dash=(5, 3), width=1)
            if label:
                canvas.create_text(x + 4, top + 9, text=label, fill=colour, anchor="w", font=("TkDefaultFont", 8, "bold"))

        # One sample per horizontal pixel produces a smooth export-like curve;
        # markers every 5% make numeric comparison with other tools easier.
        plot_width = max(2, round(right - left))
        points: list[float] = []
        for pixel in range(plot_width + 1):
            input_value = -1.0 + (2.0 * pixel / plot_width)
            output_value = process_axis(input_value, config)
            points.extend(
                (
                    self._graph_x(input_value, left, right),
                    self._graph_y(output_value, top, bottom),
                )
            )
        canvas.create_line(*points, fill="#0067c0", width=3, smooth=False)
        for index in range(-20, 21):
            input_value = index / 20.0
            output_value = process_axis(input_value, config)
            x = self._graph_x(input_value, left, right)
            y = self._graph_y(output_value, top, bottom)
            canvas.create_oval(x - 2, y - 2, x + 2, y + 2, fill="#ffffff", outline="#0067c0", width=1)

        legend_y = bottom + 38
        canvas.create_rectangle(right - 292, legend_y - 9, right - 280, legend_y + 3, fill="#e9ecef", outline="#999999")
        canvas.create_text(right - 274, legend_y - 3, text="Deadzone", anchor="w", font=("TkDefaultFont", 8))
        canvas.create_rectangle(right - 205, legend_y - 9, right - 193, legend_y + 3, fill="#fff1dc", outline="#c68b42")
        canvas.create_text(right - 187, legend_y - 3, text="Saturated", anchor="w", font=("TkDefaultFont", 8))
        canvas.create_line(right - 105, legend_y - 3, right - 89, legend_y - 3, fill="#0067c0", width=3)
        canvas.create_text(right - 83, legend_y - 3, text=f"Curve {config.response_exponent:.2f}", anchor="w", font=("TkDefaultFont", 8))

    def _hide_graph_cursor(self, _event: tk.Event[tk.Misc] | None = None) -> None:
        """Remove the interactive crosshair and exact-value label."""
        for item in self._graph_cursor_items:
            self.response_graph.delete(item)
        self._graph_cursor_items.clear()

    def _show_graph_cursor(self, event: tk.Event[tk.Misc]) -> None:
        """Show exact input/output values at the pointer's graph position."""
        self._hide_graph_cursor()
        bounds = self._graph_bounds()
        if bounds is None:
            return
        left, top, right, bottom = bounds
        pointer_x = float(event.x)
        pointer_y = float(event.y)
        if not (left <= pointer_x <= right and top <= pointer_y <= bottom):
            return
        input_value = clamp(-1.0 + 2.0 * (pointer_x - left) / (right - left), -1.0, 1.0)
        output_value = process_axis(input_value, self.config)
        curve_y = self._graph_y(output_value, top, bottom)
        label_x = min(pointer_x + 10, right - 146)
        label_y = max(top + 8, curve_y - 30)
        canvas = self.response_graph
        self._graph_cursor_items = [
            canvas.create_line(pointer_x, top, pointer_x, bottom, fill="#8b2c83", dash=(3, 3), width=1),
            canvas.create_line(left, curve_y, right, curve_y, fill="#8b2c83", dash=(3, 3), width=1),
            canvas.create_oval(pointer_x - 4, curve_y - 4, pointer_x + 4, curve_y + 4, fill="#8b2c83", outline="#ffffff", width=1),
            canvas.create_rectangle(label_x, label_y, label_x + 140, label_y + 22, fill="#fffde7", outline="#8b2c83"),
            canvas.create_text(
                label_x + 6,
                label_y + 11,
                text=f"Input {input_value * 100:+6.1f}%  →  Output {output_value * 100:+6.1f}%",
                anchor="w",
                fill="#42133e",
                font=("TkFixedFont", 8, "bold"),
            ),
        ]

    def _preset_names(self) -> tuple[str, ...]:
        """Return preset names in a predictable case-insensitive order."""
        return tuple(sorted(self.presets, key=str.casefold))

    def _refresh_preset_list(self) -> None:
        """Synchronize the preset selector after a save or deletion."""
        self.preset_combo.configure(values=self._preset_names())

    def _clean_preset_name(self) -> str | None:
        """Validate the editable preset name and report mistakes in the UI."""
        name = " ".join(self.preset_name.get().split())
        if not name:
            self._append_log("warning", "Enter or select a preset name first.")
            return None
        if len(name) > 60:
            self._append_log("warning", "Preset names may contain at most 60 characters.")
            return None
        return name

    def _save_preset(self) -> None:
        """Store the current complete configuration under an aircraft name."""
        name = self._clean_preset_name()
        if name is None:
            return
        if name in self.presets and not messagebox.askyesno(
            APP_TITLE,
            f"Replace the existing preset '{name}' with the current settings?",
            parent=self.root,
        ):
            return
        self.config = self._config_from_controls()
        self.presets[name] = self.config
        self.preset_name.set(name)
        self._refresh_preset_list()
        self._save_settings()
        self._append_log("info", f"Preset '{name}' saved.")

    def _load_preset(self) -> None:
        """Apply a named preset immediately and make it the active setup."""
        name = self._clean_preset_name()
        if name is None:
            return
        preset = self.presets.get(name)
        if preset is None:
            self._append_log("warning", f"No preset named '{name}' exists.")
            return
        self.config = preset
        self._set_controls_from_config(preset)
        self.controller.set_config(preset)
        self._save_settings()
        self._append_log("info", f"Preset '{name}' loaded and applied.")

    def _delete_preset(self) -> None:
        """Delete a named preset without changing the currently active setup."""
        name = self._clean_preset_name()
        if name is None:
            return
        if name not in self.presets:
            self._append_log("warning", f"No preset named '{name}' exists.")
            return
        if not messagebox.askyesno(
            APP_TITLE,
            f"Delete preset '{name}'?",
            parent=self.root,
        ):
            return
        del self.presets[name]
        self.preset_name.set("")
        self._refresh_preset_list()
        self._save_settings()
        self._append_log("info", f"Preset '{name}' deleted.")

    def _reset_defaults(self) -> None:
        """Restore, apply, and immediately persist factory defaults."""
        self.config = DEFAULT_CONFIG
        self._set_controls_from_config(self.config)
        self.controller.set_config(self.config)
        self._save_settings()
        self._append_log("info", "Factory-default settings restored.")

    def _toggle(self) -> None:
        if self.controller.snapshot().active:
            self.controller.disengage("UI button")
        else:
            self.controller.engage()

    def _set_status(self, name: str, text: str, ok: bool | None) -> None:
        """Update one status indicator; None represents a neutral state."""
        colours = {True: "#167a35", False: "#a12828", None: "#6a6a6a"}
        self.status_labels[name].configure(text=text, foreground=colours[ok])

    def _poll(self) -> None:
        """Drain cross-thread events and refresh the live display.

        This scheduled callback is the only bridge from worker-owned state to
        Tk widgets, maintaining Tkinter's main-thread-only requirement.
        """
        if self._closing:
            return
        while True:
            try:
                event, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if event == "log":
                level, message = payload  # type: ignore[misc]
                self._append_log(str(level), str(message))
            elif event in ("request_close", "fatal"):
                self.close()
                return
        snapshot = self.controller.snapshot()
        self._set_status("msfs", "Foreground" if snapshot.msfs_foreground else "Not foreground", snapshot.msfs_foreground)
        self._set_status("yoke", "ACTIVE" if snapshot.active else "Inactive", snapshot.active)
        self._set_status("look", "Frozen" if snapshot.right_button_held else "Available", None if not snapshot.active else not snapshot.right_button_held)
        self._set_status("controller", "Ready" if snapshot.controller_available else "Unavailable", snapshot.controller_available)
        self.engage_button.configure(text="Disengage" if snapshot.active else "Engage")
        # Progress bars cannot display negative numbers. Shift the virtual-stick
        # range -1..+1 to 0..200 so value 100 visibly represents neutral.
        self.roll_meter.configure(value=(snapshot.roll + 1.0) * 100.0)
        self.pitch_meter.configure(value=(snapshot.pitch + 1.0) * 100.0)
        self.roll_value.configure(text=f"{snapshot.roll:+.3f}")
        self.pitch_value.configure(text=f"{snapshot.pitch:+.3f}")
        self.root.after(self.POLL_MS, self._poll)

    def _append_log(self, level: str, message: str) -> None:
        """Append an entry and redraw the bounded in-memory log."""
        line = f"{datetime.now():%H:%M:%S}  [{level.upper()}] {message}"
        self._log_lines.append(line)
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.insert("end", "\n".join(self._log_lines) + "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def close(self) -> None:
        """Persist settings, neutralize the controller, then destroy the UI."""
        if self._closing:
            return
        self._closing = True
        if self._save_after_id is not None:
            self.root.after_cancel(self._save_after_id)
            self._save_after_id = None
        self._save_settings()
        self.controller.shutdown()
        self.root.destroy()


def main() -> int:
    """Create the UI and provide a final defensive fatal-error boundary."""
    root = tk.Tk()
    app: MouseYokeApp | None = None
    try:
        app = MouseYokeApp(root)
        root.mainloop()
        return 0
    except Exception as exc:
        if app is not None:
            app.controller.shutdown()
        try:
            messagebox.showerror(
                APP_TITLE,
                f"A fatal error occurred:\n\n{type(exc).__name__}: {exc}",
                parent=root,
            )
        except tk.TclError:
            pass
        try:
            root.destroy()
        except tk.TclError:
            pass
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
