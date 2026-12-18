# Omni Robot — Dual-Mode Control System

> **Project handoff / AI coding-agent guide**
>
> This README is the project context document for Antigravity or another coding assistant. Read it before changing code. Treat the existing source files as the source of truth; this document describes the current implementation and known limitations, not a guarantee that every planned feature is already implemented.

## 1. Project overview

This project controls a four-wheel omni-directional robot using:

- **Arduino Mega 2560** for real-time motor and ultrasonic-sensor control.
- **Four DM542 stepper-motor drivers** and four stepper motors, one per omni wheel.
- **Four HC-SR04 ultrasonic sensors** for front, right, back, and left obstacle detection.
- **A Windows laptop** running a local Node.js dashboard/backend.
- **A webcam and Python/OpenCV tracker** for the fish-direction automatic driving mode.

There are two driving modes:

1. **Manual mode:** WASD-style keyboard and dashboard controls. Movement is active while a key/button is held; releasing it requests STOP.
2. **Fish automatic mode:** a webcam detects an orange fish and selects a robot movement direction based on the detected fish head's position relative to the camera-frame centre.

The robot is designed to retain obstacle checks in both modes. The backend checks sensor readings before forwarding a command, and the Arduino firmware also checks the sensor corresponding to the current movement direction.

**Important:** this is a hobby/research robot control system. Ultrasonic sensing and software stops are not safety-rated. Keep a physical motor-power disconnect accessible and test with the wheels raised.

## 2. Architecture — understand this before editing

```text
                         WINDOWS LAPTOP
┌─────────────────────────────────────────────────────────────────┐
│                                                                 │
│  Browser dashboard                                              │
│  http://localhost:3000                                          │
│       │                                                         │
│       │ HTTP API                                                │
│       ▼                                                         │
│  Node.js / Express: server.js                                   │
│  - serves public/index.html                                     │
│  - owns the Arduino serial port (the ONLY process that should)  │
│  - spawns/stops fish_controller.py when switching modes in UI   │
│  - validates manual and automatic commands                      │
│  - checks sensor freshness / obstacle directions               │
│  - has a fish-command watchdog                                  │
│       ▲                                                         │
│       │ HTTP POST /api/auto-command                             │
│       │                                                         │
│  Python/OpenCV: fish_controller.py (auto-managed by server.js)  │
│  - reads webcam                                                 │
│  - detects orange fish and estimates head                       │
│  - maps head position to W/S/A/D/Q/E/Z/C/X                      │
│  - NEVER opens the Arduino COM port                             │
│                                                                 │
└───────────────────────────────┬─────────────────────────────────┘
                                │ USB serial, 9600 baud
                                ▼
                     Arduino Mega 2560 firmware
                     arduino/omni_robot_mega/omni_robot_mega.ino
                     - receives one-character commands
                     - drives four AccelStepper motors
                     - polls four ultrasonic sensors (non-blocking)
                     - emits non-blocking JSON sensor telemetry
                     - blocks/stops movement for obstacles, faults, or command timeout
```

### Critical serial-port ownership rule

**`server.js` is the sole owner of the Arduino USB serial connection.**

- The dashboard connects to the Arduino through the Node backend.
- `fish_controller.py` sends HTTP requests to the backend. It must not open `COM3`, `COM7`, or any other Arduino serial port directly.
- Do not run the original uploaded `fish.py` together with this system. The original script used direct serial access and can conflict with Node.
- Close Arduino IDE **Serial Monitor** and **Serial Plotter** before connecting from the dashboard. Closing Arduino IDE completely is the safest way to release the COM port.
- Do not start two copies of `server.js` at the same time.

A Windows error such as `Opening COM3: Access denied` usually means another process already has the port open, or the selected port is not available.

## 3. Repository layout

```text
omni_robot_dual_mode/
├── OMNI_ROBOT_README.md            # This project guide
├── README.txt                      # Earlier short setup notes
├── INSTALL_NOTES.txt               # Common Windows troubleshooting
├── .env                            # Local backend settings; do not commit secrets
├── package.json                    # Node.js dependencies and start command
├── start_windows.bat               # Starts the dashboard/backend
├── run_fish_mode.bat               # Creates Python venv, installs requirements, runs tracker
├── requirements.txt                # Python dependencies
├── server.js                       # Express API and only Arduino serial owner
├── fish_controller.py              # Adapted fish tracker; HTTP only, no COM access
├── public/
│   └── index.html                  # Dashboard UI, manual controls, mode switch, sensor display
└── arduino/
    └── omni_robot_mega/
        └── omni_robot_mega.ino     # Arduino Mega firmware
```

The original user-uploaded `fish.py` is the source from which the adapted tracker was derived. The adapted file in this project is `fish_controller.py`.

## 4. Hardware configuration

### 4.1 Motor and DM542 wiring

Each motor has its own DM542 driver.

| Wheel / motor | Physical position | STEP pin | DIR pin | Forward polarity |
|---|---|---:|---:|---:|
| Motor 1 | Front Right | 2 | 22 | `+1` |
| Motor 2 | Front Left | 3 | 24 | `-1` |
| Motor 3 | Back Left | 4 | 26 | `-1` |
| Motor 4 | Back Right | 5 | 28 | `+1` |

The firmware direction constants are:

```cpp
const int M1_FORWARD = 1;
const int M2_FORWARD = -1;
const int M3_FORWARD = -1;
const int M4_FORWARD = 1;
```

These polarity values were chosen to make the four wheels move in the intended direction in the current physical build. Do not change them casually. If motor wiring or wheel orientation changes, test and recalibrate with the wheels raised.

The Arduino uses the `AccelStepper` library in `DRIVER` mode. Current firmware settings:

- Maximum speed: `150` steps/second.
- Acceleration: `100` steps/second².
- Long movement target: `1,000,000` steps; STOP uses deceleration through `AccelStepper.stop()`.

`AccelStepper.stop()` is a controlled deceleration request, not a safety-rated emergency stop.

### 4.2 Ultrasonic sensor wiring

| Direction | Echo pin | Trigger pin |
|---|---:|---:|
| Front | 8 | 9 |
| Right | 6 | 7 |
| Left | 10 | 11 |
| Back | 12 | 13 |

The current obstacle threshold is **10 cm** in both the Arduino firmware and Node backend (`OBSTACLE_CM` in `.env`).

The firmware polls one sensor at a time using a non-blocking `micros()` state machine (so `AccelStepper::run()` is never stalled by `pulseIn()`). It waits 28 ms between sensor polls, uses a 2.5 ms echo-start timeout, and uses an 18 ms echo-duration timeout. JSON telemetry is buffered and drained via `Serial.availableForWrite()` so 9600-baud transmission never blocks motor stepping.

### 4.3 Power and test precautions

- The motor drivers are powered separately from the Arduino USB logic connection.
- The user has used two 12 V batteries in series for the motor supply. Verify the DM542 input-voltage rating and the exact wiring before applying power.
- Ensure common signal reference/ground requirements are satisfied according to the driver and Arduino wiring.
- Never connect motor supply voltage to Arduino logic pins.
- Test with all wheels lifted clear of the floor before putting the robot down.
- Keep a physical motor-power disconnect available.

## 5. Movement command protocol

The Node backend and Arduino firmware use these one-character commands:

| Command | Movement |
|---|---|
| `W` | Forward |
| `S` | Backward |
| `A` | Left |
| `D` | Right |
| `Q` | Front-left diagonal |
| `E` | Front-right diagonal |
| `Z` | Back-left diagonal |
| `C` | Back-right diagonal |
| `X` | Stop |

Current firmware motor patterns:

```cpp
// Forward
moveRobot(M1_FORWARD, M2_FORWARD, M3_FORWARD, M4_FORWARD);

// Backward
moveRobot(-M1_FORWARD, -M2_FORWARD, -M3_FORWARD, -M4_FORWARD);

// Left
moveRobot(M1_FORWARD, -M2_FORWARD, M3_FORWARD, -M4_FORWARD);

// Right
moveRobot(-M1_FORWARD, M2_FORWARD, -M3_FORWARD, M4_FORWARD);

// Front-left
moveRobot(M1_FORWARD, 0, M3_FORWARD, 0);

// Front-right
moveRobot(0, M2_FORWARD, 0, M4_FORWARD);

// Back-left
moveRobot(0, -M2_FORWARD, 0, -M4_FORWARD);

// Back-right
moveRobot(-M1_FORWARD, 0, -M3_FORWARD, 0);
```

The physical omni-wheel roller arrangement matters. If a direction is incorrect, calibrate the wheel patterns with wheels off the ground rather than guessing.

## 6. Obstacle-protection logic

The command-to-sensor blocking table is:

| Command | Sensor(s) that must be clear |
|---|---|
| `W` | Front |
| `S` | Back |
| `A` | Left |
| `D` | Right |
| `Q` | Front and Left |
| `E` | Front and Right |
| `Z` | Back and Left |
| `C` | Back and Right |
| `X` | Always allowed |

The Node backend rejects a movement command when the required sensor is blocked. It also treats telemetry older than 1.2 seconds as stale and rejects movement when telemetry is stale.

The Arduino independently checks the relevant sensor(s) before executing a command and checks the current movement repeatedly in its main loop. If a relevant obstacle is detected, it calls the stop routine.

### Ultrasonic failure and out-of-range handling

Both the Arduino firmware and Node backend share the following sensor policy:

- `-2.0` (uninitialized at boot, ECHO never rose after trigger, or ECHO stuck HIGH): treated as a **sensor fault / blocked** (fails closed).
- `0.0` to `< OBSTACLE_CM` (10 cm), `null`, or `NaN`: treated as **blocked**.
- `-1.0` (ECHO rose cleanly after trigger, no echo returned within 18 ms / > ~3 m): treated as **clear (out-of-range)** by default so open-space driving works. Set `FAIL_CLOSED_NO_ECHO=true` in `.env` if `-1.0` should also block movement in enclosed spaces.
- Stale telemetry (`>= 1.2 s` in `server.js`): treated as **blocked**.

The dashboard displays sensor values, marks blocked/fault/stale sensors visually, and disables affected directional buttons while keeping backend and Arduino enforcement as independent protection layers.

## 7. Manual mode

Manual control is available through the browser dashboard:

- Hold a movement button or keyboard key to move.
- Release the key/button to request `X` (STOP).
- `Escape` requests STOP.
- The dashboard's STOP controls request a stop.
- The UI is intended to retain hold-to-move behavior; do not change it to click-once/latching movement unless explicitly requested.

Keyboard mapping:

- `W`, `A`, `S`, `D`: forward, left, backward, right.
- `Q`, `E`, `Z`, `C`: diagonals.
- `Escape`: stop.

Manual requests go to `POST /api/control`. While a key or button is held in manual mode, the dashboard sends a 250 ms keepalive heartbeat; if the backend receives no manual heartbeat for 900 ms (e.g., tab crash or lost connection), or if the Arduino receives no command/keepalive for 1500 ms, movement automatically stops.

`POST /api/control` with `"command": "X"` and `POST /api/stop` are accepted in **both** Manual and Fish Automatic modes so the dashboard STOP controls always work. Non-stop manual movement commands remain rejected (`409`) in Fish Automatic mode.

## 8. Fish automatic mode

### 8.1 Detection method

`fish_controller.py` uses OpenCV to:

1. Read frames from the webcam.
2. Convert the frame to HSV.
3. Threshold the orange fish colour.
4. Apply morphological opening and closing.
5. Find connected components and discard blobs smaller than the minimum area.
6. Select the largest valid blob initially, then the closest valid centroid to the previous fish location.
7. Reject a candidate if it jumps too far from the previous position.
8. Use PCA to estimate the fish's long body axis.
9. Estimate the head as the wider end of the fish blob.
10. Calculate the head's position relative to the centre of the camera frame.
11. Convert that vector into one of eight directions, or STOP if the fish is near the centre.

### 8.2 Critical distinction: target position vs. body heading

The current algorithm does **not** simply drive in the direction the fish is facing. It estimates which end is the head, then uses the vector from the camera-frame centre to the detected head position to choose the robot command.

The dashboard's Fish Automatic panel shows a live camera preview with the green `HEAD` marker and target direction overlaid. The code assumes the fish's head is the wider end; if the assumption is wrong for the fish or camera view, the inferred head may be reversed.

The camera is mounted rotated 90° relative to the robot (`CAMERA_ROTATION_DEG = -90` in `fish_controller.py`), so image-left maps to robot forward (`W`), image-up to right (`D`), image-right to backward (`S`), and image-down to left (`A`). Adjust `CAMERA_ROTATION_DEG` if the camera mount changes.

### 8.3 Fish tracker settings

Current values in `fish_controller.py`:

| Setting | Current value | Meaning |
|---|---:|---|
| `CAMERA_INDEX` | `1` | Webcam device index; try `0` if camera does not open |
| `LOWER_HSV` | `[0, 70, 70]` | Lower orange HSV threshold |
| `UPPER_HSV` | `[30, 255, 255]` | Upper orange HSV threshold |
| `MIN_AREA` | `200` | Minimum connected-component area |
| `POSITION_THRESHOLD` | `30` px | Near-centre dead zone; command STOP |
| `MAX_FISH_JUMP` | `60` px | Rejects large centroid jumps |
| `NO_FISH_RESET_FRAMES` | `30` | Reset tracking after this many missing frames |
| `OBSTACLE_STOP_RETRY_SECONDS` | `0.20` | Throttle interval before retrying a blocked direction while keeping vision heartbeats alive |
| `CAMERA_ROTATION_DEG` | `-90` | Angle offset (degrees) aligning the mounted camera frame to robot forward |

The tracker requires two consecutive frames for a new non-stop direction to reduce command twitching. If no fish is detected, it requests STOP. Switch to Manual mode or click **Stop Tracker** to stop tracking; the tracker requests STOP when it exits.

### 8.4 Direction mapping

Image vector relative to frame centre (with default `CAMERA_ROTATION_DEG = -90`):

| Fish-head position in image | Robot command |
|---|---|
| Left | `W` (Forward) |
| Upper-left | `E` (Front-right) |
| Up | `D` (Right) |
| Upper-right | `C` (Back-right) |
| Right | `S` (Backward) |
| Lower-right | `Z` (Back-left) |
| Down | `A` (Left) |
| Lower-left | `Q` (Front-left) |
| Near centre / no fish | `X` (Stop) |

### 8.5 Fish-mode watchdog

The Python tracker sends commands to `POST /api/auto-command`. The backend records the time of the last vision command. If no fresh vision command arrives for approximately 1.5 seconds, the backend watchdog requests STOP.

The watchdog is a useful fallback if the Python process closes or stops sending requests. It is not a substitute for a physical emergency stop.

### 8.6 One mode at a time

- Select **2 · Fish Automatic** in the dashboard (`http://localhost:3000`); `server.js` automatically starts `fish_controller.py` (using `.venv` if present, or creating it on demand).
- Switch `Camera 0 / 1 / 2` and click **Restart Tracker** right in the dashboard if needed.
- Do not run the original `fish.py` script.
- To return to manual, select **1 · WASD Manual** in the dashboard; `server.js` automatically stops the Python tracker and releases the webcam. (Standalone `run_fish_mode.bat` remains available only if you want to debug the tracker separately.)

## 9. Software requirements

### Windows laptop

- Windows 10 or 11.
- Node.js 18 or newer; Node.js 20 LTS is recommended.
- npm (included with Node.js).
- Python 3.10 or newer.
- Arduino IDE.
- Arduino Mega 2560 USB driver as required by the board/USB interface.
- Webcam.

### Arduino libraries

- `AccelStepper` (install using Arduino IDE Library Manager).

### Node.js dependencies

Installed by `npm install` from `package.json`:

- `express`
- `serialport`
- `@serialport/parser-readline`
- `dotenv`

### Python dependencies

Installed from `requirements.txt`:

- `opencv-python`
- `numpy`
- `requests`
- `scipy`

The current adapted `fish_controller.py` imports OpenCV, NumPy, and Requests. SciPy is listed for compatibility with the earlier tracker workflow but is not imported in the current adapted file.

## 10. Installation and startup

### Step 1 — Install dependencies

Install Node.js 20 LTS, Python 3.10+, and Arduino IDE.

### Step 2 — Install Arduino library and upload firmware

1. Open Arduino IDE.
2. Install `AccelStepper` from Library Manager.
3. Open `arduino/omni_robot_mega/omni_robot_mega.ino`.
4. Select **Arduino Mega or Mega 2560** as the board.
5. Select the Arduino's COM port.
6. Upload the sketch.
7. Close Serial Monitor and Serial Plotter. For the cleanest connection, close Arduino IDE completely.

### Step 3 — Start the whole project (`npm start`)

Run in the project terminal:

```text
npm start
```

(Or double-click `start_windows.bat` on Windows, which runs `npm install` if needed, opens the browser, and runs `npm start`.)

Then open:

```text
http://localhost:3000
```

The current `.env` file is:

```env
HOST=127.0.0.1
PORT=3000
BAUD_RATE=9600
SERIAL_PORT=auto
OBSTACLE_CM=10
```

Note: `server.js` uses `HOST` (default `127.0.0.1`). Keep `HOST=127.0.0.1` for local-only access on the same laptop.

### Step 4 — Connect Arduino

1. Connect the Mega to the laptop by USB.
2. Ensure Arduino IDE Serial Monitor/Plotter and other serial applications are closed.
3. In the dashboard, refresh ports if needed.
4. Choose the correct COM port or Auto-detect.
5. Click Connect.
6. Wait for live ultrasonic sensor readings.
7. Test movement with the wheels raised.

Auto-detect searches for common Arduino/USB-serial identifiers and otherwise falls back to the first serial port. If it selects the wrong device, choose the COM port manually.

### Step 5 — Switch between Manual and Fish mode in the dashboard

1. In the dashboard (`http://localhost:3000`), select **2 · Fish Automatic**.
2. `server.js` automatically launches `fish_controller.py` (creating `.venv` and installing Python requirements on first use if needed).
3. View the live camera preview and tracking overlays in the dashboard's **Fish automatic driving** panel.
4. If the webcam fails to open, select `Camera 0` (or `2`) in the same panel and click **Restart Tracker**.
5. Select **1 · WASD Manual** or click **Stop Tracker** to stop tracking and resume WASD driving.

## 11. API reference

All endpoints are served by the local Node backend on port 3000.

| Method | Endpoint | Purpose |
|---|---|---|
| `GET` | `/api/ports` | List serial ports |
| `POST` | `/api/connect` | Open Arduino serial port; JSON body: `{"port":"COM3"}` or `{"port":"auto"}` |
| `POST` | `/api/disconnect` | Request stop and close serial port |
| `POST` | `/api/mode` | Set `{"mode":"manual"}` or `{"mode":"fish","cameraIndex":1}`; stops robot and auto-starts/stops `fish_controller.py` |
| `POST` | `/api/fish/restart` | Restart `fish_controller.py` (optional `{"cameraIndex":0}`) in Fish mode |
| `POST` | `/api/fish/stop` | Stop `fish_controller.py` without leaving the dashboard |
| `POST` | `/api/fish/frame` | Receive the tracker's latest JPEG preview frame |
| `GET` | `/api/fish/frame` | Return the latest fresh JPEG preview frame |
| `POST` | `/api/stop` | Request immediate STOP (`X`) in either mode |
| `POST` | `/api/control` | Manual movement command; JSON body: `{"command":"W"}` (`X` allowed in either mode) |
| `POST` | `/api/auto-command` | Fish-mode movement command; JSON body: `{"command":"W"}` |
| `GET` | `/api/status` | Return connection, mode, sensor and vision status |

Valid command values: `W`, `S`, `A`, `D`, `Q`, `E`, `Z`, `C`, `X`.

The Arduino serial baud rate is **9600**. Commands are sent as a character followed by a newline.

### Arduino telemetry format

The Arduino periodically emits one JSON object per line:

```json
{
  "front": 25.4,
  "right": 42.1,
  "back": -1.0,
  "left": 18.6,
  "movement": "W",
  "obstacle": false
}
```

A distance of `-1.0` indicates a clean out-of-range timeout (> ~3 m), while `-2.0` indicates a sensor fault (uninitialized, unplugged, or stuck ECHO). See Section 6 for how both are handled.

## 12. Troubleshooting

### `Opening COM3: Access denied`

1. Close Arduino IDE Serial Monitor.
2. Close Arduino IDE Serial Plotter.
3. Preferably close Arduino IDE completely.
4. Stop any other Python script or terminal program that might access the Arduino.
5. Ensure only one `server.js` dashboard instance is running.
6. Refresh the port list and select the actual Arduino COM port.
7. If needed, unplug and reconnect the USB cable, then check the port in Device Manager.
8. Restart the Node server after the other application has released the port.

Only one application should own the Arduino serial port at a time.

### Dashboard says Arduino disconnected

- Check USB cable and board power.
- Confirm the correct COM port.
- Close applications using the COM port.
- Check that the firmware uploaded successfully.
- Confirm `BAUD_RATE=9600`.

### Sensor data is stale

- Confirm the firmware is running on the Mega.
- Check sensor VCC, GND, TRIG, and ECHO wiring against the pin table.
- Check USB serial connection and baud rate.
- Check that the selected COM port is the Mega.
- Remember that the backend considers telemetry stale after 1.2 seconds.

### Camera does not open

- Change `CAMERA_INDEX = 1` to `CAMERA_INDEX = 0`.
- Close other apps using the webcam.
- Confirm Windows camera permissions.
- Ensure the Python virtual environment dependencies installed.

### Fish is not detected reliably

- Use adequate, consistent lighting.
- Keep the fish colour sufficiently distinct from the background.
- Adjust `LOWER_HSV`, `UPPER_HSV`, and `MIN_AREA` carefully.
- Inspect the segmentation mask window.
- Check the green `HEAD` marker; the algorithm assumes the wider end is the head.
- If the tracker loses the fish due to a large centroid jump, review `MAX_FISH_JUMP`.

### Fish mode does not move the robot

- Confirm the dashboard is in Fish Automatic mode.
- Confirm Arduino is connected and sensor telemetry is fresh.
- Confirm `fish_controller.py` is posting to `http://127.0.0.1:3000/api/auto-command`.
- Check whether an obstacle blocks the requested direction.
- Check the Node terminal for serial or server errors.

## 13. Known limitations and recommended review areas

These are important operational and review notes for future development:

1. **Out-of-range vs sensor fault:** `-2.0` (fault/unplugged) and `0..<10` cm always fail closed; `-1.0` (clean timeout > ~3 m) is treated as clear unless `FAIL_CLOSED_NO_ECHO=true` is set in `.env`.
2. **Manual & fish watchdogs:** Manual mode uses a 250 ms UI heartbeat / 900 ms backend timeout; Fish mode uses a 1500 ms backend watchdog; Arduino independently enforces a 1500 ms serial command/keepalive timeout while moving.
3. **Camera coordinate calibration:** current mapping assumes camera up = robot forward and maps fish-head location relative to image centre. Add configurable rotation/mirroring only if requested and test each direction.
4. **Head estimation:** wider-end-is-head is an assumption, not a universal fish-shape rule. Consider a configurable head-direction calibration or a more robust detector if needed.
5. **Physical safety:** software STOP and ultrasonic detection are not safety-rated. Never remove the physical motor-power disconnect or rely on the laptop as the only emergency stop.

## 14. Instructions for Antigravity / future coding agents

Before editing:

1. Read this README fully.
2. Inspect the actual source files, especially `server.js`, `public/index.html`, `fish_controller.py`, and `arduino/omni_robot_mega.ino`.
3. Treat the source code as authoritative if it differs from this README; update this README when behavior changes.
4. Preserve existing working hardware pin assignments unless the user explicitly asks to change them.
5. Preserve the user's manual hold-to-move / release-to-stop interaction.
6. Preserve the single-serial-owner architecture: **Node owns Arduino serial; Python communicates with Node over HTTP.**
7. Preserve the movement command protocol (`W/S/A/D/Q/E/Z/C/X`) unless all three layers (frontend, backend, firmware, and fish controller where applicable) are updated together.
8. Preserve obstacle protection in both backend and Arduino. Never rely only on disabled UI buttons for safety.
9. When changing a command or sensor rule, check the frontend, backend, Python controller, and Arduino firmware for consistency.
10. Do not silently change camera orientation assumptions, fish detection thresholds, wheel polarity, speed, acceleration, or pin assignments.
11. After changes, run relevant checks: Node syntax (`node --check server.js`), Python syntax (`python -m py_compile fish_controller.py`), and Arduino compilation/upload checks where the environment supports them.
12. Update this README with every meaningful change, including wiring, API behavior, safety rules, setup, and known limitations.
13. Provide complete updated files or a complete project archive when asked; the user prefers ready-to-run deliverables over isolated snippets.

### Suggested first task for a new coding agent

Perform a read-only audit first. Report:
- the current architecture and data flow;
- any mismatch between this README and actual source;
- safety/control bugs, especially the known limitations above;
- a prioritized change plan.

Do not rewrite the project before reporting the audit unless the user explicitly requests immediate implementation.
