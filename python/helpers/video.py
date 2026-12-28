"""Makes one MP4 video of the numbered pictures that the Sensors window
recorded, for its button "Make a video". Robo-Sim runs it with its own
Python, which needs OpenCV (opencv-python).

    video.py FOLDER [FRAMES_PER_SECOND]

It writes FOLDER.mp4 next to the folder. It tells Robo-Sim how far it is
with lines of JSON on stdout, such as {"kind": "progress", "done": 25,
"of": 300}, and at the end {"kind": "done", "file": "..."}. Problems go to
stderr, one line each.
"""

import json
import os
import sys
from pathlib import Path

# OpenCV's warnings on the error output would read as a failure.
os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")


def tell(**head):
    """One line of JSON for Robo-Sim."""
    print(json.dumps(head), flush=True)


def fail(problem):
    """Tells Robo-Sim what went wrong, and ends."""
    print(problem, file=sys.stderr, flush=True)
    return 1


def main(argv):
    if len(argv) < 2:
        return fail("usage: video.py FOLDER [FRAMES_PER_SECOND]")
    folder = Path(argv[1])
    fps = float(argv[2]) if len(argv) > 2 else 10.0
    try:
        import cv2
    except ImportError:
        return fail("OpenCV is missing: install opencv-python into Robo-Sim's Python")
    frames = sorted(folder.glob("frame_*.png"))
    if not frames:
        return fail(f"there are no pictures in {folder}")
    first = cv2.imread(str(frames[0]))
    if first is None:
        return fail(f"{frames[0].name} cannot be read")
    height, width = first.shape[:2]
    video = folder.parent / (folder.name + ".mp4")
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
    if not writer.isOpened():
        return fail(f"{video} cannot be written")
    try:
        for done, frame in enumerate(frames, start=1):
            picture = cv2.imread(str(frame))
            if picture is None:
                continue
            # A camera may change its size while it is recorded.
            if picture.shape[:2] != (height, width):
                picture = cv2.resize(picture, (width, height))
            writer.write(picture)
            if done % 25 == 0:
                tell(kind="progress", done=done, of=len(frames))
    finally:
        writer.release()
    tell(kind="done", file=str(video))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
