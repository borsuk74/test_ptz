#!/usr/bin/env python3
"""CLI wrapper around ptz_camera.PTZCamera: command the PTZ camera in
degrees relative to a session origin.

Workflow
--------
1. Manually position the camera (physically, or with `jog`) to wherever you
   want to call "pan=0, tilt=0".
2. Run:  python3 onvif_test_command.py home
   This does NOT move the camera -- it just marks the camera's *current*
   physical position as the (0, 0) origin for this session, by resetting a
   small local state file (.ptz_session_state.json next to this script).
3. Run:  python3 onvif_test_command.py goto --pan 30 --tilt -10
   Moves the camera to be 30 degrees right / 10 degrees down from the
   origin recorded in step 2 (absolute target, in degrees relative to home).
   Use `jog` instead of `goto` to move by a relative delta from wherever the
   camera is currently tracked to be.

See ptz_camera.py for the PTZCamera class (connection handling, calibration
constants, and move logic), and its module docstring for why this drives
the motors with timed ContinuousMove rather than Absolute/RelativeMove.
"""
import argparse
import sys

from ptz_camera import DEFAULT_SPEED, PTZCamera


def cmd_home(camera, args):
    camera.home()


def cmd_status(camera, args):
    camera.status()


def cmd_goto(camera, args):
    camera.goto(args.pan, args.tilt, speed=args.speed, zoom=args.zoom, dry_run=args.dry_run)


def cmd_jog(camera, args):
    camera.jog(args.dpan, args.dtilt, speed=args.speed, dry_run=args.dry_run)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser(
        "home", help="Mark the camera's current physical position as pan=0, tilt=0."
    ).set_defaults(func=cmd_home)

    sub.add_parser(
        "status", help="Show the tracked position relative to home."
    ).set_defaults(func=cmd_status)

    p_goto = sub.add_parser(
        "goto", help="Move to an absolute pan/tilt position in degrees relative to home."
    )
    p_goto.add_argument("--pan", type=float, required=True, help="Target pan, degrees relative to home")
    p_goto.add_argument("--tilt", type=float, required=True, help="Target tilt, degrees relative to home")
    p_goto.add_argument("--speed", type=float, default=DEFAULT_SPEED, help="Speed fraction 0..1 (default 0.5)")
    p_goto.add_argument("--zoom", type=float, default=None,
                         help="Absolute zoom position (camera-reported range, "
                              "see PTZCamera.get_zoom_limits; typically 0..1). If "
                              "given, zoom is set first, before the pan/tilt rotation starts.")
    p_goto.add_argument("--dry-run", action="store_true", help="Print the computed move without sending it")
    p_goto.set_defaults(func=cmd_goto)

    p_jog = sub.add_parser(
        "jog", help="Move by a relative delta (degrees) from the current tracked position."
    )
    p_jog.add_argument("--dpan", type=float, required=True, help="Pan delta, degrees")
    p_jog.add_argument("--dtilt", type=float, required=True, help="Tilt delta, degrees")
    p_jog.add_argument("--speed", type=float, default=DEFAULT_SPEED, help="Speed fraction 0..1 (default 0.5)")
    p_jog.add_argument("--dry-run", action="store_true", help="Print the computed move without sending it")
    p_jog.set_defaults(func=cmd_jog)

    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    camera = PTZCamera()
    args.func(camera, args)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        sys.exit(1)
