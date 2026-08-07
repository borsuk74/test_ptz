#!/usr/bin/env python3
"""Command the PTZ camera in degrees relative to a session origin.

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

Why this drives the motors with timed ContinuousMove, not Absolute/RelativeMove
---------------------------------------------------------------------------
This camera (ONVIF_ICAMERA JM800S5_AF) only exposes a single generic,
unit-less PanTilt position space ("PositionGenericSpace", range -1..1 on
each axis) -- there is no degree/spherical space. Testing directly against
the hardware (2026-08-02) showed:
  - GetStatus().Position.PanTilt never changes (stuck at -1,-1) regardless
    of real movement -- position feedback cannot be trusted at all.
  - RelativeMove and AbsoluteMove are both accepted by the SOAP server
    (no error) but produce NO physical movement whatsoever on this unit.
  - ContinuousMove (velocity) + Stop is the only primitive that actually
    moves the head, and was visually confirmed working on both axes.

So this script converts a degrees request into "run at velocity V for
duration T, then Stop", using the calibration constants below, and tracks
the resulting position itself in a local JSON ledger (never reading it back
from the camera, since GetStatus can't be trusted here).

Calibration (measured 2026-08-02, by eye -- rough, not a lab measurement)
---------------------------------------------------------------------------
  Pan:  full speed (velocity x=1.0) for 3.0s (commanded/sleep duration)
        moved approximately 90 degrees -> ~30 deg/sec at full speed.
  Tilt: full speed (velocity y=-1.0) for 1.5s moved approximately 20
        degrees -> ~13.3 deg/sec at full speed. (y=+1.0 produced no visible
        movement in testing, most likely because the head was already at
        its upper tilt end-stop at the time -- direction sign is otherwise
        assumed symmetric/untested for the +y direction.)

Each ContinuousMove+Stop pair costs two network round trips (~0.3-0.4s
observed total overhead beyond the commanded sleep duration), which the
motor spends actually moving. That overhead is baked into the calibration
above for moves of a similar (few-second) size, but will be a proportionally
larger source of error for very short/small moves. Recalibrate by editing
PAN_DEG_PER_SEC / TILT_DEG_PER_SEC below if `goto`/`jog` over- or
under-shoots in practice -- everything scales linearly off these two
numbers.
"""
import argparse
import json
import sys
import time
from pathlib import Path

from onvif import ONVIFCamera

CAMERA_IP = "192.168.1.167"
CAMERA_PORT = 80
USERNAME = "borsuk"
PASSWORD = "1234bork"

# Calibrated degrees/second at full ContinuousMove velocity (magnitude 1.0).
# See "Calibration" section in the module docstring. Adjust if goto/jog
# over- or under-shoots.
PAN_DEG_PER_SEC = 30.0
TILT_DEG_PER_SEC = 13.3

STATE_FILE = Path(__file__).parent / ".ptz_session_state.json"

DEFAULT_SPEED = 0.5  # fraction of max ContinuousMove velocity, 0..1

# Sanity cap: refuse to run a single-axis move longer than this many
# seconds (guards against a mistyped huge degree value driving the motor
# unattended for a long time).
MAX_MOVE_DURATION_SEC = 30.0


def load_state():
    if not STATE_FILE.exists():
        return None
    with STATE_FILE.open() as f:
        return json.load(f)


def save_state(pan_deg, tilt_deg):
    with STATE_FILE.open("w") as f:
        json.dump(
            {"pan_deg": pan_deg, "tilt_deg": tilt_deg, "camera_ip": CAMERA_IP},
            f,
        )


def require_state():
    state = load_state()
    if state is None:
        print(
            "No session origin set yet. Run `home` first to mark the "
            "camera's current physical position as pan=0, tilt=0.",
            file=sys.stderr,
        )
        sys.exit(1)
    return state


def connect():
    cam = ONVIFCamera(CAMERA_IP, CAMERA_PORT, USERNAME, PASSWORD)
    media = cam.create_media_service()
    profile = media.GetProfiles()[0]
    if not profile.PTZConfiguration:
        print("This profile has no PTZ configuration.", file=sys.stderr)
        sys.exit(1)
    ptz = cam.create_ptz_service()
    return ptz, profile


def cmd_home(args):
    save_state(0.0, 0.0)
    print(
        "Origin set: current physical position is now pan=0.0, tilt=0.0. "
        "(Camera was not moved.)"
    )


def cmd_status(args):
    state = require_state()
    print(f"Tracked position (relative to home): pan={state['pan_deg']:.2f} deg, "
          f"tilt={state['tilt_deg']:.2f} deg")
    print("(This is a locally-tracked estimate, not read from the camera -- "
          "see script docstring for why.)")

    try:
        ptz, profile = connect()
        raw = ptz.GetStatus({"ProfileToken": profile.token})
        print(f"\nRaw camera GetStatus (confirmed unreliable on this device): "
              f"{raw.Position}")
    except Exception as exc:
        print(f"(Could not fetch raw camera status: {exc})", file=sys.stderr)


def _move_one_axis(ptz, profile, vx, vy, duration):
    request = ptz.create_type("ContinuousMove")
    request.ProfileToken = profile.token
    request.Velocity = {"PanTilt": {"x": vx, "y": vy}, "Zoom": {"x": 0.0}}
    ptz.ContinuousMove(request)
    time.sleep(duration)
    ptz.Stop({"ProfileToken": profile.token})


def _do_move(delta_pan_deg, delta_tilt_deg, speed, dry_run):
    if not (0.0 < speed <= 1.0):
        print("ERROR: --speed must be in (0, 1].", file=sys.stderr)
        sys.exit(1)

    pan_duration = abs(delta_pan_deg) / (speed * PAN_DEG_PER_SEC) if delta_pan_deg else 0.0
    tilt_duration = abs(delta_tilt_deg) / (speed * TILT_DEG_PER_SEC) if delta_tilt_deg else 0.0

    for axis, duration in (("pan", pan_duration), ("tilt", tilt_duration)):
        if duration > MAX_MOVE_DURATION_SEC:
            print(
                f"ERROR: computed {axis} move duration ({duration:.1f}s) exceeds "
                f"the safety cap ({MAX_MOVE_DURATION_SEC}s). Split it into "
                f"smaller moves.",
                file=sys.stderr,
            )
            sys.exit(1)

    print(f"Delta: pan={delta_pan_deg:+.2f} deg (~{pan_duration:.2f}s), "
          f"tilt={delta_tilt_deg:+.2f} deg (~{tilt_duration:.2f}s), speed={speed}")

    if dry_run:
        print("(dry run, no command sent)")
        return

    ptz, profile = connect()

    if delta_pan_deg:
        vx = speed if delta_pan_deg > 0 else -speed
        _move_one_axis(ptz, profile, vx, 0.0, pan_duration)
    if delta_tilt_deg:
        vy = speed if delta_tilt_deg > 0 else -speed
        _move_one_axis(ptz, profile, 0.0, vy, tilt_duration)

    print("Move complete.")


def cmd_goto(args):
    state = require_state()
    target_pan = args.pan
    target_tilt = args.tilt
    delta_pan = target_pan - state["pan_deg"]
    delta_tilt = target_tilt - state["tilt_deg"]

    print(f"Current tracked position: pan={state['pan_deg']:.2f}, "
          f"tilt={state['tilt_deg']:.2f}")
    print(f"Target position: pan={target_pan:.2f}, tilt={target_tilt:.2f}")

    _do_move(delta_pan, delta_tilt, args.speed, args.dry_run)

    if not args.dry_run:
        save_state(target_pan, target_tilt)
        print(f"New tracked position: pan={target_pan:.2f}, tilt={target_tilt:.2f}")


def cmd_jog(args):
    state = require_state()
    print(f"Current tracked position: pan={state['pan_deg']:.2f}, "
          f"tilt={state['tilt_deg']:.2f}")

    _do_move(args.dpan, args.dtilt, args.speed, args.dry_run)

    if not args.dry_run:
        new_pan = state["pan_deg"] + args.dpan
        new_tilt = state["tilt_deg"] + args.dtilt
        save_state(new_pan, new_tilt)
        print(f"New tracked position: pan={new_pan:.2f}, tilt={new_tilt:.2f}")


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
    args.func(args)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        sys.exit(1)
