import platform
import os
import sys
import time
import math
import threading

import cv2
import numpy as np
import requests


# ============================================================
# CONFIGURATION
# ============================================================

CAMERA_INDEX = int(os.environ.get("CAMERA_INDEX", "0"))

SERVER_URL = os.environ.get(
    "SERVER_URL",
    "http://127.0.0.1:3000/api/auto-command"
)
FRAME_URL = os.environ.get(
    "FRAME_URL",
    "http://127.0.0.1:3000/api/fish/frame"
)

LOWER_HSV = np.array([0, 70, 70], dtype=np.uint8)
UPPER_HSV = np.array([30, 255, 255], dtype=np.uint8)

MIN_AREA = 200
POSITION_THRESHOLD = 30
MAX_FISH_JUMP = 60
NO_FISH_RESET_FRAMES = 30

OBSTACLE_STOP_RETRY_SECONDS = 0.20
PREVIEW_INTERVAL_SECONDS = 0.12

CAMERA_ROTATION_DEG = int(
    os.environ.get("CAMERA_ROTATION_DEG", "-90")
)


# ============================================================
# DIRECTION MAPPING
# ============================================================

def vector_to_command(dx, dy, magnitude):

    if magnitude < POSITION_THRESHOLD:
        return "X"

    angle = (
        math.degrees(math.atan2(dy, dx))
        + CAMERA_ROTATION_DEG
    ) % 360

    if angle >= 337.5 or angle < 22.5:
        return "D"

    if angle < 67.5:
        return "E"

    if angle < 112.5:
        return "W"

    if angle < 157.5:
        return "Q"

    if angle < 202.5:
        return "A"

    if angle < 247.5:
        return "Z"

    if angle < 292.5:
        return "S"

    return "C"


# ============================================================
# FISH DETECTION
# ============================================================

def detect_fish(frame, previous_centroid):

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        hsv,
        LOWER_HSV,
        UPPER_HSV
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_OPEN,
        cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (5, 5)
        )
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (9, 9)
        )
    )

    count, labels, stats, centroids = (
        cv2.connectedComponentsWithStats(mask, 8)
    )

    candidates = [
        i for i in range(1, count)
        if stats[i, cv2.CC_STAT_AREA] >= MIN_AREA
    ]

    if not candidates:
        return mask, None, None

    if previous_centroid is not None:

        distances = [
            (
                i,
                np.linalg.norm(
                    centroids[i] - np.asarray(previous_centroid)
                )
            )
            for i in candidates
        ]

        label, distance = min(
            distances,
            key=lambda x: x[1]
        )

        if distance > MAX_FISH_JUMP:
            return mask, None, None

    else:

        label = max(
            candidates,
            key=lambda i: stats[i, cv2.CC_STAT_AREA]
        )

    fish_mask = np.zeros_like(mask)
    fish_mask[labels == label] = 255

    ys, xs = np.where(fish_mask > 0)

    if len(xs) < 20:
        return fish_mask, None, None

    points = np.column_stack((xs, ys)).astype(np.float32)

    mean, eigenvectors, _ = cv2.PCACompute2(
        points,
        mean=None
    )

    center = mean[0]

    axis = eigenvectors[0] / np.linalg.norm(eigenvectors[0])

    perp = np.array([-axis[1], axis[0]])

    relative = points - center

    longitudinal = relative @ axis
    transverse = relative @ perp

    fish_length = float(
        longitudinal.max() - longitudinal.min()
    )

    if fish_length <= 0:
        return fish_mask, None, None

    edge = fish_length * 0.15

    left = transverse[
        longitudinal <= longitudinal.min() + edge
    ]

    right = transverse[
        longitudinal >= longitudinal.max() - edge
    ]

    if len(left) < 5 or len(right) < 5:
        return fish_mask, None, None

    left_width = (
        np.percentile(left, 95)
        - np.percentile(left, 5)
    )

    right_width = (
        np.percentile(right, 95)
        - np.percentile(right, 5)
    )

    # Wider end is assumed to be the fish head.

    if left_width > right_width:
        head_pos = longitudinal.min()
        tail_pos = longitudinal.max()
    else:
        head_pos = longitudinal.max()
        tail_pos = longitudinal.min()

    head = center + axis * head_pos
    tail = center + axis * tail_pos

    head_pt = tuple(np.round(head).astype(int))
    tail_pt = tuple(np.round(tail).astype(int))

    h, w = frame.shape[:2]

    cx = w // 2
    cy = h // 2

    dx = float(head_pt[0] - cx)
    dy = float(cy - head_pt[1])

    magnitude = math.hypot(dx, dy)

    return fish_mask, {
        "head": head_pt,
        "tail": tail_pt,
        "center": (cx, cy),
        "dx": dx,
        "dy": dy,
        "magnitude": magnitude,
        "angle": math.degrees(
            math.atan2(dy, dx)
        ) % 360,
        "centroid": (
            float(center[0]),
            float(center[1])
        )
    }, (
        int(round(center[0])),
        int(round(center[1]))
    )


# ============================================================
# BACKEND COMMUNICATION
# ============================================================

def send_command(session, command):

    try:

        response = session.post(
            SERVER_URL,
            json={"command": command},
            timeout=0.35
        )

        if response.status_code == 423:
            return (
                "X",
                "blocked",
                "Blocked by obstacle / stale or faulty ultrasonic readings"
            )

        if response.status_code == 409:
            return (
                "X",
                "mode",
                "Dashboard is not in Fish Automatic mode"
            )

        if response.status_code == 503:
            return (
                "X",
                "serial",
                "Arduino is not connected in the dashboard"
            )

        response.raise_for_status()

        return command, "ok", ""

    except requests.RequestException as exc:

        return (
            "X",
            "error",
            f"Dashboard connection error: {exc}"
        )


# ============================================================
# MANAGED PROCESS STOP LISTENER
# ============================================================

def start_managed_stop_listener(stop_event):

    def _listen():

        try:

            for line in sys.stdin:

                if line.strip().upper() in (
                    "QUIT",
                    "EXIT",
                    "STOP_TRACKER"
                ):

                    stop_event.set()
                    return

        except Exception:
            pass

        stop_event.set()

    thread = threading.Thread(
        target=_listen,
        daemon=True
    )

    thread.start()


# ============================================================
# CAMERA INITIALIZATION
# ============================================================

def open_camera():

    print(
        f"Opening camera index: {CAMERA_INDEX}",
        flush=True
    )

    if platform.system() == "Windows":

        cap = cv2.VideoCapture(
            CAMERA_INDEX,
            cv2.CAP_DSHOW
        )

    else:

        camera_path = f"/dev/video{CAMERA_INDEX}"

        cap = cv2.VideoCapture(
            camera_path,
            cv2.CAP_V4L2
        )

        if cap.isOpened():

            cap.set(
                cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc(*"MJPG")
            )

    if not cap.isOpened():

        cap.release()

        raise RuntimeError(
            f"Could not open camera {CAMERA_INDEX}. "
            f"Check that the camera exists and is not being used "
            f"by another application."
        )

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    success, frame = cap.read()

    if not success or frame is None:

        cap.release()

        raise RuntimeError(
            f"Camera {CAMERA_INDEX} opened but failed to capture a frame."
        )

    print(
        f"Camera successfully opened: {frame.shape}",
        flush=True
    )

    return cap


# ============================================================
# MAIN TRACKER
# ============================================================

def main():

    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)

    managed = "--managed" in sys.argv

    stop_event = threading.Event()

    if managed:
        start_managed_stop_listener(stop_event)

    session = requests.Session()

    cap = None

    previous_centroid = None
    missing = 0
    read_failures = 0

    last_sent = None
    pending = None
    pending_count = 0

    last_send_time = 0.0
    last_preview_time = 0.0
    last_preview_error_time = 0.0

    blocked_cmd = None
    blocked_retry_at = 0.0

    last_message = ""
    last_log_time = 0.0

    status_banner = ""

    try:

        cap = open_camera()

        print(
            "Fish tracker started. Select Fish Automatic mode on the dashboard.",
            flush=True
        )

        print("Live camera preview is available in the dashboard.", flush=True)

        while not stop_event.is_set():

            ok, frame = cap.read()

            if not ok:

                read_failures += 1

                if read_failures == 1:

                    send_command(session, "X")

                    last_sent = "X"
                    last_send_time = time.time()

                if read_failures >= 5:

                    print(
                        "Could not read frames from the camera.",
                        flush=True
                    )

                    break

                time.sleep(0.02)
                continue

            read_failures = 0

            mask, data, centroid = detect_fish(
                frame,
                previous_centroid
            )

            if data is not None:

                previous_centroid = centroid
                missing = 0

            else:

                missing += 1

                if missing >= NO_FISH_RESET_FRAMES:
                    previous_centroid = None

            annotated = frame.copy()

            if data is not None:

                cv2.circle(
                    annotated,
                    data["center"],
                    7,
                    (0, 255, 255),
                    -1
                )

                cv2.arrowedLine(
                    annotated,
                    data["center"],
                    data["head"],
                    (0, 255, 255),
                    3,
                    tipLength=0.15
                )

                cv2.arrowedLine(
                    annotated,
                    data["tail"],
                    data["head"],
                    (255, 0, 0),
                    3,
                    tipLength=0.25
                )

                cv2.circle(
                    annotated,
                    data["head"],
                    8,
                    (0, 255, 0),
                    -1
                )

                cv2.putText(
                    annotated,
                    "HEAD",
                    (
                        data["head"][0] + 8,
                        data["head"][1] - 8
                    ),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2
                )

                command = vector_to_command(
                    data["dx"],
                    data["dy"],
                    data["magnitude"]
                )

            else:

                command = "X"

                cv2.putText(
                    annotated,
                    "FISH NOT DETECTED - STOP",
                    (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 0, 255),
                    2
                )

            # Require two consecutive frames for a new direction.

            if command == pending:

                pending_count += 1

            else:

                pending = command
                pending_count = 1

            now = time.time()

            if command == "X" or pending_count >= 2:

                if (
                    command == blocked_cmd
                    and now < blocked_retry_at
                ):

                    if now - last_send_time > 0.40:

                        actual, _, _ = send_command(
                            session,
                            "X"
                        )

                        last_sent = actual
                        last_send_time = time.time()

                elif (
                    command != last_sent
                    or now - last_send_time > 0.40
                ):

                    actual, status_kind, message = send_command(
                        session,
                        command
                    )

                    last_sent = actual
                    last_send_time = time.time()

                    if status_kind == "blocked":

                        blocked_cmd = command

                        blocked_retry_at = (
                            last_send_time
                            + OBSTACLE_STOP_RETRY_SECONDS
                        )

                    else:

                        blocked_cmd = None
                        blocked_retry_at = 0.0

                    status_banner = message

                    if message and (
                        message != last_message
                        or now - last_log_time > 1.5
                    ):

                        print(message, flush=True)

                        last_message = message
                        last_log_time = now

                    elif not message:

                        last_message = ""

            cv2.putText(
                annotated,
                f"TARGET: {command}",
                (15, 65),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 255),
                2
            )

            if status_banner:

                cv2.putText(
                    annotated,
                    status_banner[:55],
                    (15, 95),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 165, 255),
                    2
                )

            if now - last_preview_time >= PREVIEW_INTERVAL_SECONDS:
                encoded, jpeg = cv2.imencode(
                    ".jpg",
                    annotated,
                    [cv2.IMWRITE_JPEG_QUALITY, 75]
                )
                if not encoded:
                    raise RuntimeError("Could not encode the live camera preview.")

                try:
                    response = session.post(
                        FRAME_URL,
                        data=jpeg.tobytes(),
                        headers={"Content-Type": "image/jpeg"},
                        timeout=0.25
                    )
                    response.raise_for_status()
                    last_preview_error_time = 0.0
                except requests.RequestException as exc:
                    if now - last_preview_error_time >= 5.0:
                        print(f"Live preview upload failed: {exc}", flush=True)
                        last_preview_error_time = now

                last_preview_time = now

            if stop_event.is_set():
                break

    except KeyboardInterrupt:

        print("Tracker interrupted.", flush=True)

    except Exception as exc:

        print(
            f"FISH TRACKER ERROR: {exc}",
            flush=True
        )

        raise

    finally:

        # Always request STOP when tracker exits.

        try:

            session.post(
                SERVER_URL,
                json={"command": "X"},
                timeout=0.3
            )

        except requests.RequestException:
            pass

        if cap is not None:
            cap.release()

        session.close()

        print(
            "Fish tracker stopped; STOP command requested.",
            flush=True
        )


if __name__ == "__main__":
    main()