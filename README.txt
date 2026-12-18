OMNI ROBOT - TWO DRIVING MODES (WINDOWS LAPTOP)
================================================

MODES
1) WASD MANUAL: hold W/A/S/D, Q/E/Z/C for diagonals; release to stop.
2) FISH AUTOMATIC: the camera detects the orange fish and sends the direction
   from the camera-frame centre toward the detected fish's HEAD. The vision
   program sends commands to the local Node server; only Node owns the Arduino
   USB serial connection.

IMPORTANT ARCHITECTURE CHANGE
Your uploaded fish.py opened COM7 directly. That would conflict with the
robot dashboard, which also needs the Arduino serial port. In this project,
fish_controller.py does NOT open COM7. It sends HTTP commands to localhost,
and server.js forwards them to the Arduino. Do not run the original fish.py
alongside this project.

FILES
- start_windows.bat              Starts local dashboard/backend
- run_fish_mode.bat              Installs Python packages and starts camera tracker
- server.js                      Local dashboard API and sole serial-port owner
- public/index.html               Dashboard with Manual/Fish mode switch
- fish_controller.py             Adapted fish detection and direction control
- arduino/omni_robot_mega/omni_robot_mega.ino  Arduino Mega firmware with ultrasonic protection
- .env                            Local laptop settings

SETUP
1. Install Node.js 20 LTS (18+ should work) and Python 3.10+.
2. Install Arduino IDE and the AccelStepper library (Sketch > Include Library >
   Manage Libraries, search for AccelStepper, install it).
3. Connect the Arduino Mega to the laptop by USB.
4. In Arduino IDE open arduino/omni_robot_mega/omni_robot_mega.ino, choose Board: Arduino Mega
   or Mega 2560, choose the correct COM port, and upload.
5. Close Arduino IDE Serial Monitor/Serial Plotter. Only one program can own
   the Arduino COM port at a time.
6. Run `npm start` in the project folder (or double-click start_windows.bat).
   Dashboard runs at http://localhost:3000.
7. Select the Arduino COM port in the dashboard (or leave Auto-detect) and
   click Connect. Wait for live ultrasonic readings.
8. Test WASD mode first with all wheels lifted clear of the floor.
9. To use fish mode, simply select "2 · Fish Automatic" in the dashboard at
   http://localhost:3000. The Node server automatically starts fish_controller.py
   and stops it when you switch back to "1 · WASD Manual" (no separate .bat
   file needed).
10. If the camera does not open, choose Camera 0 in the Fish Automatic panel on
    the dashboard and click Restart Tracker.
11. View the live camera preview and tracking overlays in the Fish Automatic
    panel. Switch back to "1 · WASD Manual" or click Stop Tracker to stop the
    tracker and resume WASD control.

FISH DETECTION NOTES
- Retains your HSV orange threshold [0,70,70] to [30,255,255], minimum blob
  area, connected-component selection, PCA body axis, and “wider end is head”
  assumption. Check the detected green HEAD marker in the dashboard preview.
- Uses the head's position relative to the image centre to choose one of eight
  movement directions, matching your submitted vector_to_command logic.
- Shows a live camera preview with the detected head and movement target overlaid.
- Requires two consecutive frames for a non-stop direction to reduce twitching.
- If the fish is not detected, the tracker requests STOP.
- Your submitted script calculated angle smoothing but did not use it for the
  movement command; the adapted version instead uses a short two-frame command
  confirmation. The submitted MAX_SPEED setting was unused and is not copied.

DIRECTION MAPPING (CAMERA_ROTATION_DEG = -90)
Image vector left -> W (forward); up -> D (right); right -> S (backward);
down -> A (left); diagonals Q/E/Z/C rotate accordingly. Adjust
CAMERA_ROTATION_DEG in fish_controller.py if the camera mount changes.

SAFETY
- Obstacle threshold is 10 cm. Front blocks W/Q/E; back blocks S/Z/C;
  left blocks A/Q/Z; right blocks D/E/C.
- The Node backend rejects blocked commands and fails closed when sensor
  telemetry is stale. The Arduino independently stops movement when an
  obstacle is detected in the current travel direction.
- Software obstacle sensing is not a safety-rated emergency stop. Keep a
  physical motor-power disconnect accessible and test with wheels raised.
- Verify wheel directions and diagonal roller behavior with wheels off the
  ground before putting the robot on the floor.
- The uploaded code's head detector assumes the fish's head is the wider end.
  If that assumption is wrong for your fish/camera view, the inferred heading
  may be reversed. Check the green HEAD marker in the camera window.
