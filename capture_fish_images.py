from datetime import datetime
from pathlib import Path
import time

import cv2

CAMERA_INDEX = 1
CAPTURE_INTERVAL_SECONDS = 3.0


def main():
    output_dir = Path(__file__).resolve().parent / "fish_images"
    output_dir.mkdir(exist_ok=True)

    camera = cv2.VideoCapture(CAMERA_INDEX)
    if not camera.isOpened():
        print(f"Could not open camera {CAMERA_INDEX}. Check its index and connection.")
        return

    print(f"Saving images to: {output_dir}")
    print(f"Using camera index {CAMERA_INDEX}")
    print("Press q in the camera window to stop capturing.")
    next_capture = time.monotonic()

    try:
        while True:
            success, frame = camera.read()
            if not success:
                print(
                    f"Camera {CAMERA_INDEX} opened but returned no frame. "
                    "Check Windows camera permissions, close other camera apps, "
                    "and test the webcam in the Camera app."
                )
                break

            now = time.monotonic()
            if now >= next_capture:
                filename = datetime.now().strftime("%Y%m%d_%H%M%S_%f.jpg")
                image_path = output_dir / filename
                if cv2.imwrite(str(image_path), frame):
                    print(f"Saved {image_path.name}")
                else:
                    print(f"Could not save {image_path.name}")

                next_capture += CAPTURE_INTERVAL_SECONDS
                if next_capture <= now:
                    next_capture = now + CAPTURE_INTERVAL_SECONDS

            cv2.imshow("Fish image capture", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
