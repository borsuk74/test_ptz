#!/usr/bin/env python3
"""Demo: use PTZCamera.detect_at() to aim the camera at an object located
by its approximate world-frame coordinates, then sweep across a range of
zoom levels looking for it.

The camera is assumed to sit at the world-frame origin (0, 0, 0); world
coordinates are in whatever length unit you like (meters is the natural
choice), measured from the camera. Axis convention (see ptz_camera.py):
at home (pan=0, tilt=0) the boresight points along world +X, +Y is to its
left, and +Z is up -- pass a custom `rotation` to PTZCamera if the camera's
home pose is mounted facing a different direction.

This demo sets the camera's home-pose rotation explicitly to identity:
optical axis (boresight) along world +X, sensor plane parallel to the
Y/Z plane (+Y left, +Z up) -- i.e. the camera looks straight down +X when
at pan=0, tilt=0. That happens to be PTZCamera's default too, but it is
passed explicitly here so the assumed mounting is spelled out rather than
left implicit.

Example
-------
  python3 onvif_test_command.py home   # first, mark current pose as home
  python3 test_detect_ptz_camera.py --x 5 --y -2 --z 1
      -> object is 5 units in front, 2 units to the right, 1 unit up:
         computes pan/tilt, rotates there, and sweeps zoom from -1.0 to
         0.5 (defaults) looking for it.
  python3 test_detect_ptz_camera.py --x 5 --y -2 --z 1 --dry-run
      -> same, but only prints the computed pan/tilt without moving.

After aiming, this steps through --zoom-steps absolute zoom levels between
--zoom-start and --zoom-stop (see PTZCamera.zoom_sweep()), printing each
level reached -- drop your own detection call into that loop (run_detect()
below) to actually check each frame for the object. Zoom is always driven
by AbsoluteMove, never ContinuousMove -- see ptz_camera.py's hardware
notes for why that matters on this camera -- so each step is a bounded,
verifiable move rather than an open-ended "zoom for N seconds" guess.

Pass --show-view to open a live preview window (reusing the GStreamer
pipeline from onvif_zoom_capture_images.py) while the move/sweep happens,
so you can watch the result. detect_at() and the zoom sweep run on a
background thread while the main thread pulls and displays frames; press
'q' in the preview window to close it early.
"""
import argparse
import sys
import threading
from pathlib import Path

import numpy as np

from ptz_camera import DEFAULT_SPEED, PTZCamera


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--x", type=float, required=True, help="Object world-frame X (forward), relative to camera")
    p.add_argument("--y", type=float, required=True, help="Object world-frame Y (left), relative to camera")
    p.add_argument("--z", type=float, required=True, help="Object world-frame Z (up), relative to camera")
    p.add_argument("--speed", type=float, default=DEFAULT_SPEED, help="Pan/tilt speed fraction 0..1 (default 0.5)")
    p.add_argument("--zoom-start", type=float, default=-1.0,
                   help="First absolute zoom level in the sweep (default -1.0)")
    p.add_argument("--zoom-stop", type=float, default=0.5,
                   help="Last absolute zoom level in the sweep (default 0.5)")
    p.add_argument("--zoom-steps", type=int, default=6,
                   help="Number of zoom levels to step through, inclusive of start/stop (default 6)")
    p.add_argument("--capture-frames", action="store_true",
                   help="Save a verification frame (sweep_NN_zoom_+-X.XXX.jpg) at each zoom step")
    p.add_argument("--dry-run", action="store_true", help="Print the computed move without sending any commands")
    p.add_argument("--show-view", action="store_true", help="Open a live preview window while the move/sweep runs")
    return p.parse_args()


def run_detect(camera, args):
    pan_deg, tilt_deg = camera.detect_at(
        args.x, args.y, args.z,
        speed=args.speed,
        dry_run=args.dry_run,
    )
    print(f"\ndetect_at({args.x}, {args.y}, {args.z}) -> pan={pan_deg:+.2f} deg, tilt={tilt_deg:+.2f} deg")

    if not args.dry_run:
        print(f"Sweeping zoom from {args.zoom_start} to {args.zoom_stop} "
              f"over {args.zoom_steps} step(s)...")

        capture = None
        if args.capture_frames:
            import cv2
            from onvif_zoom_capture_images import GstCapture
            # Open the RTSP/hardware-decode pipeline once and reuse it for
            # every step -- repeatedly creating/tearing down a fresh
            # pipeline per step (via camera.capture_image()) segfaults the
            # camera's hardware decoder (nvv4l2decoder) on this device.
            capture = GstCapture(camera.get_stream_uri())

        try:
            for i, zoom_level in enumerate(
                camera.zoom_sweep(args.zoom_start, args.zoom_stop, steps=args.zoom_steps)
            ):
                if capture is not None:
                    ok, frame = capture.read()
                    image_path = Path(f"sweep_{i:02d}_zoom_{zoom_level:+.3f}.jpg")
                    if ok:
                        cv2.imwrite(str(image_path), frame)
                        print(f"  step {i}: zoom={zoom_level:+.3f} -> {image_path}  (plug in detection here)")
                    else:
                        print(f"  step {i}: zoom={zoom_level:+.3f}  (failed to grab a frame)")
                else:
                    print(f"  step {i}: zoom={zoom_level:+.3f}  (plug in detection here)")
        finally:
            if capture is not None:
                capture.release()
    return pan_deg, tilt_deg


def run_with_preview(camera, args):
    import cv2
    from onvif_zoom_capture_images import GstCapture

    stream_uri = camera.get_stream_uri()
    cap = GstCapture(stream_uri)
    window = "PTZ Camera View"

    worker = threading.Thread(target=run_detect, args=(camera, args), daemon=True)
    worker.start()

    try:
        while worker.is_alive():
            ok, frame = cap.read()
            if ok:
                h, w = frame.shape[:2]
                preview_width = 960
                scale = preview_width / w
                preview = cv2.resize(frame, (preview_width, int(h * scale)), interpolation=cv2.INTER_AREA)
                cv2.imshow(window, preview)
            key = cv2.waitKey(30) & 0xFF
            if key == ord("q"):
                print("Preview closed by user (move/zoom sweep continues in background).")
                break
        # Generous upper bound: each zoom_sweep() step can take up to
        # set_zoom()'s own 15s settle timeout, plus room for the pan/tilt move.
        worker.join(timeout=args.zoom_steps * 15.0 + 30.0)
    finally:
        cap.release()
        cv2.destroyAllWindows()


def main():
    args = parse_args()

    # Optical axis along world +X, sensor parallel to the Y/Z plane.
    rotation = np.eye(3)
    camera = PTZCamera(rotation=rotation)

    if args.show_view:
        run_with_preview(camera, args)
    else:
        run_detect(camera, args)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        sys.exit(1)
