# MSFS Mouse Yoke

MSFS Mouse Yoke turns mouse movement into a configurable virtual Xbox 360 left stick for Microsoft Flight Simulator 2020. It is aimed at pilots who want analogue-style roll and pitch control without a physical joystick or yoke.

The application includes a native Windows interface, live control-state monitoring, a detailed response-curve graph, aircraft-specific presets, right-mouse free-look handling, and automatic safety disengagement when MSFS loses focus.

> [!IMPORTANT]
> This is an early community project. Test it somewhere safe before relying on it during an important flight, and keep an easy way to pause or close it.

## Features

- Mouse-controlled aileron and elevator axes through a virtual Xbox 360 controller.
- Adjustable roll and pitch travel, centre deadzone, outer threshold, response curve, and smoothing.
- Detailed normalized input/output graph with shaded processing regions and exact hover values.
- Named presets for different aircraft and control profiles.
- Live roll and pitch output meters.
- Clear MSFS focus, yoke, free-look, and virtual-controller status indicators.
- Automatic disengagement and neutralization when MSFS loses focus.
- Right-mouse free-look that freezes the current yoke output and restores it afterward.
- Automatically saved local settings.

## Requirements

- Windows 10 or Windows 11.
- Microsoft Flight Simulator 2020.
- Python 3.10 or newer.
- The [`pynput`](https://pynput.readthedocs.io/en/latest/) Python package for global mouse and keyboard input.
- The [`vgamepad`](https://github.com/yannbouteiller/vgamepad) Python package and its ViGEmBus virtual-controller driver.

The project uses Windows APIs directly and is not intended for Linux or macOS.

## Installation

### 1. Install Python

Install a current Python 3 release from [python.org](https://www.python.org/downloads/windows/). During installation, enable the option to add Python to `PATH` if it is offered.

Confirm the installation in PowerShell:

```powershell
py --version
```

### 2. Download the project

Either download the repository as a ZIP and extract it, or clone it:

```powershell
git clone https://github.com/vanbess/msfs-mouse-yoke.git
cd msfs-mouse-yoke
```

### 3. Create a virtual environment

Using a virtual environment keeps the project's dependencies separate from other Python software:

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
```

If PowerShell blocks activation, the environment can still be used by calling its Python executable directly in the commands below.

### 4. Install dependencies

With the environment activated:

```powershell
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Without activation:

```powershell
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

On Windows, installing `vgamepad` normally starts or supplies the ViGEmBus driver installation. Approve the driver installation if prompted. If the virtual controller remains unavailable, install ViGEmBus from its [official GitHub releases](https://github.com/ViGEm/ViGEmBus/releases/), then restart Windows.

## Microsoft Flight Simulator setup

MSFS should detect the virtual Xbox 360 controller and apply working left-stick bindings automatically. However, its default controller sensitivity profile may apply another response curve after this application's processing. Two curves, deadzones, or temporal filters compound one another and can cause unexpectedly rapid acceleration near full deflection or excessive lag around neutral.

The application displays an **MSFS Setup Guide** on first launch and keeps it available from the main toolbar. Before tuning aircraft presets, select the virtual Xbox controller under **Options → Controls Options → Sensitivity** and establish this neutral baseline:

| MSFS sensitivity setting | Recommended baseline |
| --- | --- |
| Sensitivity + | `0%` |
| Sensitivity − | `0%` |
| Dead Zone | `0%` |
| Neutral | `0%` |
| Extremity Dead Zone | `0%` |
| Reactivity | `100%` |

Save the resulting MSFS controller preset. Labels may vary slightly between simulator updates; leave any available curve and deadzone controls at their neutral or linear values.

With MSFS neutralized, the application's response graph accurately represents the virtual-stick curve delivered to the simulator. The default app Response Curve of `1.65` deliberately softens response around neutral and becomes steeper toward the edges. Use `1.00` when establishing a completely linear baseline.

If MSFS detects the virtual controller but the aircraft does not respond, create or edit its controller profile and check these bindings:

| Virtual controller input | MSFS action |
| --- | --- |
| Left Stick X Axis | Ailerons Axis |
| Left Stick Y Axis | Elevator Axis |

Manual axis binding is a troubleshooting step rather than part of the standard installation. Remove conflicting left-stick bindings from the same virtual-controller profile only if MSFS assigned controls that interfere with the yoke.

## Running the application

From the project directory, with the virtual environment activated:

```powershell
python msfs_mouse_yoke.py
```

Or run it without activation:

```powershell
.\.venv\Scripts\python.exe msfs_mouse_yoke.py
```

Bring MSFS to the foreground before engaging the yoke. Engagement is deliberately rejected while another window has focus.

### Controls

| Input | Action |
| --- | --- |
| `F8` | Engage or disengage the mouse yoke |
| `Esc` | Disengage and immediately centre the virtual stick |
| Hold right mouse | Use MSFS free-look while freezing yoke output |
| `Ctrl+Alt+End` | Neutralize the controller and close safely |

The same essential actions are available from the application window.

## Understanding the settings

All curve calculations are symmetrical around the neutral point. Hover over a setting in the application for a detailed explanation and watch the graph update while adjusting it.

| Setting | Effect |
| --- | --- |
| Roll travel | Horizontal mouse distance from neutral used as the input range. More pixels make roll less sensitive. |
| Pitch travel | Vertical mouse distance from neutral used as the input range. More pixels make pitch less sensitive. |
| Centre deadzone | Ignores small movements around neutral. Increase it to prevent jitter; decrease it for earlier response. |
| Outer threshold | Input level that produces full stick output. Lower values reach maximum deflection sooner. |
| Response curve | Shapes the usable range. `1.00` is linear, values above `1.00` soften response near neutral, and values below `1.00` increase response near neutral. |
| Response smoothing | Controls how quickly output catches the current mouse target. `1.00` is immediate; lower values add progressively more smoothing and delay. |
| Output rate | Frequency at which the virtual controller is updated. |
| Focus check rate | Frequency at which the application verifies that MSFS still has focus. |
| Mouse down commands pitch up | When enabled, moving the mouse down behaves like pulling back on a physical yoke. |
| Centre pointer when engaging | Moves the pointer to the middle of the MSFS client area before capturing neutral. |

### How the response pipeline works

1. Roll and pitch travel convert mouse displacement into normalized input.
2. Input inside the centre deadzone becomes zero.
3. The remaining range is rescaled between the deadzone and outer threshold.
4. The response curve shapes that usable range.
5. Input at or beyond the outer threshold becomes full deflection.
6. Smoothing controls how quickly the output approaches the calculated value over time.

The graph shows the static result of steps 2–5. Travel changes physical mouse distance rather than the normalized curve, while smoothing changes response over time, so neither changes the graph's shape.

## Aircraft presets

To save a setup for an aircraft:

1. Adjust and test the controls.
2. Enter a descriptive name such as `Cessna 172 - Cruise`.
3. Select **Save** in the Aircraft Presets section.

Select a preset and choose **Load** to apply every saved setting immediately. Presets can be replaced or deleted from the same panel.

Active settings and presets are stored in `msfs_mouse_yoke_config.json` beside the script. This file is intentionally excluded from Git because it contains each pilot's personal setup. Back it up separately if the presets are important to you.

## Troubleshooting

### Controller shows “Unavailable”

- Confirm the virtual environment is active and run `python -m pip install -r requirements.txt` again.
- Confirm ViGEmBus is installed.
- Restart Windows after installing or repairing the driver.
- Review the application's status log for the original startup error.

### F8 does not engage the yoke

MSFS must be the foreground window. Click inside MSFS and press `F8` again. The application status should show **MSFS Window: Foreground**.

### MSFS does not respond

- Confirm MSFS lists a virtual Xbox 360 controller.
- MSFS normally assigns a working Xbox profile automatically. If it did not, bind Left Stick X and Y to Ailerons Axis and Elevator Axis manually.
- Check that the yoke status reads **ACTIVE** and that the live output meters move.
- Check for conflicting MSFS controller bindings.

### Pitch moves in the wrong direction

Toggle **Mouse down commands pitch up**, then save or update the relevant aircraft preset.

## Testing

The pure response and settings tests do not require MSFS or a virtual controller:

```powershell
python -m unittest -v test_msfs_mouse_yoke.py
```

## Contributing

Bug reports, usability feedback, aircraft preset ideas, and pull requests are welcome. When reporting control behaviour, include the aircraft, relevant settings, expected result, and actual result.

## Acknowledgements

This project relies on [`vgamepad`](https://github.com/yannbouteiller/vgamepad), [ViGEmBus](https://github.com/ViGEm/ViGEmBus), and [`pynput`](https://pynput.readthedocs.io/en/latest/).
