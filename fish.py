import cv2
import numpy as np
import matplotlib.pyplot as plt
import serial
import time
from collections import deque
from scipy.signal import medfilt


# ============================================================
# SETTINGS
# ============================================================

CAMERA_INDEX = 1

# ------------------------------------------------------------
# Arduino
# ------------------------------------------------------------

ARDUINO_PORT = "COM7"
BAUD_RATE = 9600

# Set this to False if you want to test the vision system
# without connecting Arduino.
USE_ARDUINO = True


# ------------------------------------------------------------
# HSV threshold for orange fish
# ------------------------------------------------------------

LOWER_HSV = np.array([0, 70, 70])
UPPER_HSV = np.array([30, 255, 255])


# ------------------------------------------------------------
# Detection
# ------------------------------------------------------------

MIN_AREA = 200


# ------------------------------------------------------------
# CENTER / MOVEMENT THRESHOLDS
# ------------------------------------------------------------

# Distance in pixels from the center before movement begins.
POSITION_THRESHOLD = 30

# Small changes in angle are ignored.
ANGLE_THRESHOLD = 8

# Minimum change in position between frames.
MOVEMENT_THRESHOLD = 8


# ------------------------------------------------------------
# Maximum motor speed
# ------------------------------------------------------------

MAX_SPEED = 180


# ------------------------------------------------------------
# Angle graph history
# ------------------------------------------------------------

MAX_HISTORY = 200

# Maximum allowed fish displacement between frames (pixels).
# Jumps larger than this are treated as reflection detections
# and the frame is rejected.  Tune based on fish speed & FPS.
MAX_FISH_JUMP = 60

# After this many consecutive frames with no valid detection,
# last_fish_center is cleared so the fish can be reacquired
# from scratch when it re-enters the camera view.
NO_FISH_RESET_FRAMES = 30


# ============================================================
# CONNECT TO ARDUINO
# ============================================================

arduino = None

if USE_ARDUINO:

    try:

        arduino = serial.Serial(
            ARDUINO_PORT,
            BAUD_RATE,
            timeout=1
        )

        time.sleep(2)

        print("Arduino connected!")

    except Exception as e:

        print("Arduino connection failed:")
        print(e)

        print()
        print("Running vision system without Arduino.")

        arduino = None


# ============================================================
# OPEN CAMERA
# ============================================================

cap = cv2.VideoCapture(
    CAMERA_INDEX
)

if not cap.isOpened():

    raise RuntimeError(
        f"Could not open camera {CAMERA_INDEX}.\n"
        "Try CAMERA_INDEX = 0."
    )


cap.set(
    cv2.CAP_PROP_FRAME_WIDTH,
    640
)

cap.set(
    cv2.CAP_PROP_FRAME_HEIGHT,
    480
)


# ============================================================
# VARIABLES
# ============================================================

previous_head = None
previous_angle = None

# Last accepted fish centroid — used to reject reflections.
last_fish_center = None

# Counts consecutive frames where no valid fish was detected.
# Resets last_fish_center after prolonged absence so the fish
# can be reacquired when it re-enters the camera view.
frames_without_fish = 0

last_command = "STOP"

angle_history = deque(
    maxlen=MAX_HISTORY
)

time_history = deque(
    maxlen=MAX_HISTORY
)

start_time = time.time()


# ============================================================
# SEND COMMAND TO ARDUINO
# ============================================================

def send_command(command):

    global last_command

    # Don't repeatedly send the same command
    if command == last_command:
        return

    if arduino is not None:

        try:

            arduino.write(
                (command + "\n").encode()
            )

        except Exception as e:

            print(
                "Arduino write error:",
                e
            )

    last_command = command

    print(
        "MOTOR COMMAND:",
        command
    )


# ============================================================
# CALCULATE ANGLE DIFFERENCE
# ============================================================

def angle_difference(
    angle1,
    angle2
):

    difference = (
        angle1
        -
        angle2
    )

    difference = (
        difference + 180
    ) % 360 - 180

    return abs(difference)


# ============================================================
# HEAD/TAIL FLIP CORRECTION  (Step 1)
# Sudden ~180° jumps are caused by the camera swapping head
# and tail.  We detect them by threshold and flip back.
# ============================================================

FLIP_THRESHOLD = 120   # degrees — anything above this is a flip

def correct_head_tail_flips(angles):

    corrected = list(angles)

    for i in range(1, len(corrected)):

        diff = corrected[i] - corrected[i - 1]

        # Normalise difference to [-180, 180]
        diff = (diff + 180) % 360 - 180

        if abs(diff) > FLIP_THRESHOLD:

            # Rotate by 180° to undo the head/tail swap
            corrected[i] = corrected[i - 1] + (diff - np.sign(diff) * 180)
            corrected[i] = corrected[i] % 360

    return corrected


# ============================================================
# MEDIAN FILTER  (Step 2)
# Removes any residual short spikes after flip correction.
# kernel_size must be an odd number.
# ============================================================

MEDIAN_KERNEL = 5   # frames — increase for stronger smoothing

def smooth_angles(angles):

    if len(angles) < MEDIAN_KERNEL:
        return angles

    smoothed = medfilt(
        correct_head_tail_flips(angles),
        kernel_size=MEDIAN_KERNEL
    )

    return smoothed.tolist()


# ============================================================
# VECTOR -> MOVEMENT COMMAND
# ============================================================

def vector_to_command(
    dx,
    dy,
    magnitude
):

    # --------------------------------------------------------
    # No significant movement
    # --------------------------------------------------------

    if magnitude < POSITION_THRESHOLD:

        return "STOP"


    # --------------------------------------------------------
    # Normalize vector
    # --------------------------------------------------------

    angle = np.degrees(
        np.arctan2(
            dy,
            dx
        )
    )

    if angle < 0:

        angle += 360


    # --------------------------------------------------------
    # 8-direction movement
    # --------------------------------------------------------

    if 337.5 <= angle or angle < 22.5:

        return "RIGHT"


    elif 22.5 <= angle < 67.5:

        return "FORWARD_RIGHT"


    elif 67.5 <= angle < 112.5:

        return "FORWARD"


    elif 112.5 <= angle < 157.5:

        return "FORWARD_LEFT"


    elif 157.5 <= angle < 202.5:

        return "LEFT"


    elif 202.5 <= angle < 247.5:

        return "BACKWARD_LEFT"


    elif 247.5 <= angle < 292.5:

        return "BACKWARD"


    else:

        return "BACKWARD_RIGHT"


# ============================================================
# PROCESS FISH
# ============================================================

def process_frame(frame, last_fish_center=None):

    # --------------------------------------------------------
    # RGB
    # --------------------------------------------------------

    frame_rgb = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2RGB
    )


    # --------------------------------------------------------
    # HSV
    # --------------------------------------------------------

    hsv = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2HSV
    )

    mask = cv2.inRange(
        hsv,
        LOWER_HSV,
        UPPER_HSV
    )


    # --------------------------------------------------------
    # CLEAN MASK
    # --------------------------------------------------------

    kernel_open = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE,
        (5, 5)
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_OPEN,
        kernel_open
    )


    kernel_close = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE,
        (9, 9)
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        kernel_close
    )


    # --------------------------------------------------------
    # CONNECTED COMPONENTS
    # --------------------------------------------------------

    num_labels, labels, stats, centroids = (
        cv2.connectedComponentsWithStats(
            mask,
            connectivity=8
        )
    )


    if num_labels <= 1:

        return (
            frame_rgb,
            mask,
            None
        )


    # --------------------------------------------------------
    # PICK BEST BLOB
    # Since there is exactly ONE real fish, every other blob
    # is a reflection or noise.
    #
    # Strategy:
    #   - If we have a last known fish position → pick the
    #     blob whose centroid is CLOSEST to it (handles both
    #     separated and merged reflection scenarios).
    #   - First frame (no history yet) → fall back to largest.
    # --------------------------------------------------------

    valid_labels = [
        lbl for lbl in range(1, num_labels)
        if stats[lbl, cv2.CC_STAT_AREA] >= MIN_AREA
    ]

    if not valid_labels:

        return (
            frame_rgb,
            mask,
            None
        )


    if last_fish_center is not None and len(valid_labels) > 1:

        # Proximity selection — ignore blobs far from last position.
        largest_label = min(
            valid_labels,
            key=lambda lbl: np.linalg.norm(
                centroids[lbl] - np.array(last_fish_center)
            )
        )

    else:

        # No history yet — pick largest blob.
        largest_label = max(
            valid_labels,
            key=lambda lbl: stats[lbl, cv2.CC_STAT_AREA]
        )

    fish_area = stats[largest_label, cv2.CC_STAT_AREA]


    # --------------------------------------------------------
    # FISH MASK
    # --------------------------------------------------------

    fish_mask = np.zeros_like(
        mask
    )

    fish_mask[
        labels == largest_label
    ] = 255


    # --------------------------------------------------------
    # FISH PIXELS
    # --------------------------------------------------------

    ys, xs = np.where(
        fish_mask > 0
    )

    points = np.column_stack([
        xs,
        ys
    ]).astype(
        np.float32
    )


    if len(points) < 20:

        return (
            frame_rgb,
            fish_mask,
            None
        )


    # ========================================================
    # PCA
    # ========================================================

    mean, eigenvectors, eigenvalues = (
        cv2.PCACompute2(
            points,
            mean=None
        )
    )

    center = mean[0]

    axis = eigenvectors[0]

    axis = (
        axis
        /
        np.linalg.norm(axis)
    )


    perp = np.array([
        -axis[1],
        axis[0]
    ])


    # --------------------------------------------------------
    # PROJECT FISH PIXELS
    # --------------------------------------------------------

    relative = points - center

    longitudinal = (
        relative @ axis
    )

    transverse = (
        relative @ perp
    )


    # --------------------------------------------------------
    # FISH EXTREMES
    # --------------------------------------------------------

    min_pos = longitudinal.min()

    max_pos = longitudinal.max()

    fish_length = (
        max_pos - min_pos
    )


    if fish_length <= 0:

        return (
            frame_rgb,
            fish_mask,
            None
        )


    # ========================================================
    # HEAD / TAIL DETECTION
    # ========================================================

    edge_size = (
        fish_length * 0.15
    )


    left_pixels = transverse[
        longitudinal
        <=
        min_pos + edge_size
    ]

    right_pixels = transverse[
        longitudinal
        >=
        max_pos - edge_size
    ]


    if (
        len(left_pixels) < 5
        or
        len(right_pixels) < 5
    ):

        return (
            frame_rgb,
            fish_mask,
            None
        )


    left_width = (
        np.percentile(
            left_pixels,
            95
        )
        -
        np.percentile(
            left_pixels,
            5
        )
    )


    right_width = (
        np.percentile(
            right_pixels,
            95
        )
        -
        np.percentile(
            right_pixels,
            5
        )
    )


    # --------------------------------------------------------
    # WIDER END = HEAD
    # --------------------------------------------------------

    if left_width > right_width:

        head_position = min_pos

        tail_position = max_pos

    else:

        head_position = max_pos

        tail_position = min_pos


    # ========================================================
    # HEAD / TAIL COORDINATES
    # ========================================================

    head_point = (
        center
        +
        axis * head_position
    )

    tail_point = (
        center
        +
        axis * tail_position
    )


    head_point = tuple(
        np.round(
            head_point
        ).astype(int)
    )

    tail_point = tuple(
        np.round(
            tail_point
        ).astype(int)
    )


    # ========================================================
    # FISH ORIENTATION ANGLE
    # ========================================================

    orientation_dx = (
        head_point[0]
        -
        tail_point[0]
    )

    orientation_dy = (
        head_point[1]
        -
        tail_point[1]
    )


    orientation_angle = np.degrees(
        np.arctan2(
            -orientation_dy,
            orientation_dx
        )
    )


    if orientation_angle < 0:

        orientation_angle += 360


    # ========================================================
    # CENTER OF CAMERA
    # ========================================================

    height, width = frame.shape[:2]

    center_x = width // 2

    center_y = height // 2


    aquarium_center = (
        center_x,
        center_y
    )


    # ========================================================
    # HEAD POSITION VECTOR
    # ========================================================

    dx = (
        head_point[0]
        -
        center_x
    )

    # Invert Y because image coordinates
    # increase downward.

    dy = (
        center_y
        -
        head_point[1]
    )


    # --------------------------------------------------------
    # MAGNITUDE
    # --------------------------------------------------------

    magnitude = np.sqrt(
        dx * dx
        +
        dy * dy
    )


    # --------------------------------------------------------
    # VECTOR ANGLE
    # --------------------------------------------------------

    vector_angle = np.degrees(
        np.arctan2(
            dy,
            dx
        )
    )


    if vector_angle < 0:

        vector_angle += 360


    # ========================================================
    # RETURN DATA
    # ========================================================

    data = {

        "head": head_point,

        "tail": tail_point,

        "center": aquarium_center,

        "dx": dx,

        "dy": dy,

        "magnitude": magnitude,

        "vector_angle": vector_angle,

        "orientation_angle": orientation_angle,

        "fish_area": fish_area,

        # Centroid of the selected fish blob (image coordinates).
        "fish_centroid": (
            int(round(center[0])),
            int(round(center[1]))
        )
    }


    # ========================================================
    # DRAW RESULT
    # ========================================================

    result = frame.copy()


    # --------------------------------------------------------
    # Fish contour
    # --------------------------------------------------------

    contours, _ = cv2.findContours(
        fish_mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    cv2.drawContours(
        result,
        contours,
        -1,
        (0, 255, 0),
        2
    )


    # ========================================================
    # DRAW AQUARIUM CENTER
    # ========================================================

    cv2.circle(
        result,
        aquarium_center,
        8,
        (0, 255, 255),
        -1
    )


    cv2.circle(
        result,
        aquarium_center,
        12,
        (255, 255, 255),
        2
    )


    cv2.putText(
        result,
        "CENTER",
        (
            center_x + 10,
            center_y - 10
        ),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (0, 255, 255),
        2
    )


    # ========================================================
    # DRAW CENTER -> HEAD VECTOR
    # ========================================================

    cv2.arrowedLine(
        result,
        aquarium_center,
        head_point,
        (0, 255, 255),
        4,
        tipLength=0.12
    )


    # ========================================================
    # DRAW FISH TAIL -> HEAD
    # ========================================================

    cv2.arrowedLine(
        result,
        tail_point,
        head_point,
        (255, 0, 0),
        5,
        tipLength=0.30
    )


    # ========================================================
    # HEAD
    # ========================================================

    cv2.circle(
        result,
        head_point,
        9,
        (0, 255, 0),
        -1
    )


    cv2.putText(
        result,
        "HEAD",
        (
            head_point[0] + 8,
            head_point[1] - 10
        ),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 255, 0),
        2
    )


    # ========================================================
    # TAIL
    # ========================================================

    cv2.circle(
        result,
        tail_point,
        8,
        (255, 0, 0),
        -1
    )


    cv2.putText(
        result,
        "TAIL",
        (
            tail_point[0] + 8,
            tail_point[1] + 20
        ),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 0, 0),
        2
    )


    return (
        cv2.cvtColor(
            result,
            cv2.COLOR_BGR2RGB
        ),
        fish_mask,
        data
    )


# ============================================================
# MATPLOTLIB
# ============================================================

plt.ion()

fig, axes = plt.subplots(
    1,
    3,
    figsize=(17, 5)
)

fig.canvas.manager.set_window_title(
    "Smart Aquarium - Fish Vector Control"
)


running = True


def on_key(event):

    global running

    if event.key.lower() == "q":

        running = False


fig.canvas.mpl_connect(
    "key_press_event",
    on_key
)


# ============================================================
# MAIN LOOP
# ============================================================

print()
print("==============================================")
print(" SMART AQUARIUM - FISH VECTOR CONTROL")
print("==============================================")
print()
print("Camera started.")
print("Press Q in the Matplotlib window to stop.")
print()


while running:

    ret, frame = cap.read()


    if not ret:

        print(
            "Could not read camera frame."
        )

        break


    # --------------------------------------------------------
    # PROCESS
    # --------------------------------------------------------

    result, fish_mask, data = (
        process_frame(frame, last_fish_center)
    )


    # ========================================================
    # POSITION JUMP GUARD
    # Rejects frames where the fish teleported — this catches:
    #   • Separated reflection picked as fish (blob far away)
    #   • Merged reflection pulling the centroid unnaturally
    #
    # RE-ACQUISITION LOGIC
    # After NO_FISH_RESET_FRAMES consecutive misses, clear
    # last_fish_center so the next real detection is accepted
    # fresh regardless of how far the fish moved off-screen.
    # ========================================================

    if data is not None:

        fish_centroid = data["fish_centroid"]

        if last_fish_center is not None:

            jump = np.linalg.norm(
                np.array(fish_centroid)
                - np.array(last_fish_center)
            )

            if jump > MAX_FISH_JUMP:

                # Reject — treat frame as no detection
                data = None

        if data is not None:

            # Valid detection — update tracker and reset counter
            last_fish_center = fish_centroid
            frames_without_fish = 0

    if data is None:

        frames_without_fish += 1

        # Fish has been absent long enough — clear stale position
        # so the jump guard won't block re-acquisition.
        if frames_without_fish >= NO_FISH_RESET_FRAMES:

            last_fish_center = None


    # ========================================================
    # DEFAULT STATUS
    # ========================================================

    command = "STOP"


    # ========================================================
    # FISH DETECTED
    # ========================================================

    if data is not None:

        head = data["head"]

        dx = data["dx"]

        dy = data["dy"]

        magnitude = data["magnitude"]

        vector_angle = data["vector_angle"]

        orientation_angle = (
            data["orientation_angle"]
        )


        # ====================================================
        # DETERMINE WHETHER FISH SHOULD MOVE
        # ====================================================

        if magnitude < POSITION_THRESHOLD:

            command = "STOP"


        else:

            # ------------------------------------------------
            # Movement command based on position vector
            # ------------------------------------------------

            command = vector_to_command(
                dx,
                dy,
                magnitude
            )


        # ====================================================
        # PREVENT TINY DIRECTION CHANGES
        # ====================================================

        if (
            previous_angle is not None
            and
            command != "STOP"
        ):

            angle_change = angle_difference(
                vector_angle,
                previous_angle
            )

            if (
                angle_change
                <
                ANGLE_THRESHOLD
                and
                magnitude
                <
                POSITION_THRESHOLD + 15
            ):

                command = "STOP"


        previous_angle = vector_angle


        # ====================================================
        # SEND MOTOR COMMAND
        # ====================================================

        send_command(
            command
        )


        # ====================================================
        # SAVE ANGLE HISTORY
        # ====================================================

        current_time = (
            time.time()
            -
            start_time
        )

        time_history.append(
            current_time
        )

        angle_history.append(
            vector_angle
        )


    else:

        # ----------------------------------------------------
        # NO FISH
        # ----------------------------------------------------

        command = "STOP"

        send_command(
            "STOP"
        )


    # ========================================================
    # PANEL 1 — LIVE CAMERA
    # ========================================================

    axes[0].clear()

    axes[0].imshow(
        result
    )

    axes[0].set_title(
        "LIVE CAMERA"
    )

    axes[0].axis("off")


    # ========================================================
    # PANEL 2 — VECTOR INFORMATION
    # ========================================================

    axes[1].clear()

    axes[1].axis("off")


    if data is not None:

        dx = data["dx"]

        dy = data["dy"]

        magnitude = data["magnitude"]

        vector_angle = data["vector_angle"]

        orientation_angle = (
            data["orientation_angle"]
        )


        axes[1].text(
            0.05,
            0.90,
            "FISH VECTOR",
            fontsize=18,
            fontweight="bold"
        )


        axes[1].text(
            0.05,
            0.78,
            f"X: {dx:.1f} px",
            fontsize=14
        )


        axes[1].text(
            0.05,
            0.70,
            f"Y: {dy:.1f} px",
            fontsize=14
        )


        axes[1].text(
            0.05,
            0.62,
            f"Magnitude: {magnitude:.1f} px",
            fontsize=14
        )


        axes[1].text(
            0.05,
            0.54,
            f"Direction: {vector_angle:.1f}°",
            fontsize=14
        )


        axes[1].text(
            0.05,
            0.46,
            f"Fish heading: {orientation_angle:.1f}°",
            fontsize=14
        )


        axes[1].text(
            0.05,
            0.34,
            f"MOTOR: {command}",
            fontsize=16,
            fontweight="bold"
        )


        axes[1].text(
            0.05,
            0.24,
            (
                "CENTER = (0,0)\n"
                "Yellow vector = Center → Head\n"
                "Blue vector = Tail → Head"
            ),
            fontsize=11
        )


    else:

        axes[1].text(
            0.5,
            0.55,
            "FISH NOT DETECTED",
            ha="center",
            va="center",
            fontsize=16
        )


        axes[1].text(
            0.5,
            0.45,
            "MOTOR: STOP",
            ha="center",
            va="center",
            fontsize=14
        )


    # ========================================================
    # PANEL 3 — DIRECTION / MAGNITUDE OVER TIME
    # ========================================================

    axes[2].clear()


    if len(angle_history) > 0:

        smoothed_angles = smooth_angles(
            list(angle_history)
        )

        axes[2].plot(
            list(time_history),
            smoothed_angles,
            linewidth=2
        )


        axes[2].set_ylim(
            0,
            360
        )


        axes[2].set_yticks([
            0,
            45,
            90,
            135,
            180,
            225,
            270,
            315,
            360
        ])


        axes[2].set_xlabel(
            "Time (seconds)"
        )


        axes[2].set_ylabel(
            "Direction (degrees)"
        )


        axes[2].set_title(
            "Fish Direction Over Time"
        )


        axes[2].grid(
            True,
            alpha=0.3
        )


    # Always advance the x-axis using the real-time clock so
    # the graph keeps scrolling even when no fish is detected.
    current_time = time.time() - start_time

    axes[2].set_xlim(
        max(
            0,
            current_time - 20
        ),
        max(
            20,
            current_time
        )
    )


    if len(angle_history) == 0:

        axes[2].text(
            0.5,
            0.5,
            "Waiting for fish...",
            ha="center",
            va="center",
            transform=axes[2].transAxes
        )



    # ========================================================
    # UPDATE DISPLAY
    # ========================================================

    plt.tight_layout()

    fig.canvas.draw()

    fig.canvas.flush_events()

    plt.pause(
        0.001
    )


# ============================================================
# STOP EVERYTHING
# ============================================================

print()
print("Stopping aquarium...")


if arduino is not None:

    try:

        arduino.write(
            b"STOP\n"
        )

        time.sleep(
            0.2
        )

        arduino.close()

    except:
        pass


cap.release()

plt.ioff()

plt.close(
    "all"
)


print(
    "Camera and Arduino stopped."
)