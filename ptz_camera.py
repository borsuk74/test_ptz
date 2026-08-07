#!/usr/bin/env python3
"""PTZCamera: an ONVIF pan/tilt/zoom camera fixed at the origin of a world
frame of reference, aimed by rotating pan/tilt and zooming in on command.

World frame
-----------
The camera's own position is always (0, 0, 0) -- everything else (the
objects it looks at) is expressed in the same world-frame coordinates
relative to the camera.

`rotation` is the 3x3 orthonormal matrix (camera-frame -> world-frame) of
the camera's *home* pose (pan=0, tilt=0, wherever `home()` was called).
Its columns are the camera's home-pose local axes, expressed in world
coordinates:
    column 0: forward (boresight direction at pan=0, tilt=0)
    column 1: left
    column 2: up
The default is the identity matrix: at home, the camera looks along
world +X, with +Y to its left and +Z up. Pass a different `rotation` if
the camera is mounted at an angle relative to whatever frame your object
coordinates are measured in (e.g. facing a different heading, or tilted).

detect_at(x, y, z) takes the approximate world-frame coordinates of an
object's center, computes the pan/tilt angles (relative to home) needed
to point the boresight at it, rotates there, and starts zooming in so it
can be seen better.

Hardware notes (ONVIF_ICAMERA JM800S5_AF, tested 2026-08-02/03)
-----------------------------------------------------------------
This camera only exposes a single generic, unit-less PanTilt position
space ("PositionGenericSpace", range -1..1 on each axis) -- there is no
degree/spherical space, and:
  - GetStatus().Position.PanTilt never changes (stuck at -1,-1) regardless
    of real movement -- pan/tilt position feedback cannot be trusted.
  - RelativeMove and AbsoluteMove for PanTilt are accepted by the SOAP
    server (no error) but produce NO physical movement on this unit.
  - ContinuousMove (velocity) + Stop is the only primitive that actually
    moves the pan/tilt head, confirmed working on both axes.
  - Zoom is different: AbsoluteMove + GetStatus().MoveStatus.Zoom feedback
    both work reliably *as long as zoom is always driven by AbsoluteMove*.
    Driving zoom with ContinuousMove + a bare Stop() (as an earlier version
    of this module did, for a "start zooming, stop later" model matching
    pan/tilt) was confirmed BROKEN: it desyncs the camera's internal
    absolute-zoom position tracking from the true physical lens position.
    GetStatus().MoveStatus.Zoom still reports IDLE and a subsequent
    AbsoluteMove to e.g. zmin still reports success/settles quickly, but
    the true physical zoom (visible in the camera's on-screen zoom-level
    overlay) can be far off (observed: commanded to zmin, i.e. nominally
    1x, actually sitting at 5x). Neither extra status polling nor a flat
    multi-second settle delay fixed this -- it isn't a timing/settle race,
    the tracked position itself is wrong, apparently for good until zoom
    is driven by AbsoluteMove again. Since pan/tilt speed is zoom-dependent
    (see below) and every pan/tilt move first normalizes zoom to zmin via
    AbsoluteMove (assuming that actually reaches zmin), this silently
    invalidated PAN_DEG_PER_SEC/TILT_DEG_PER_SEC for the next move,
    producing large, direction-dependent pan/tilt undershoot. Conclusion:
    always drive zoom with AbsoluteMove (see set_zoom(), zoom_sweep());
    never use ContinuousMove for zoom on this camera.

So pan/tilt moves are done by converting a degrees request into "run at
velocity V for duration T, then Stop", using the calibration constants
below, and the resulting position is tracked in a local JSON ledger
(never read back from the camera, since GetStatus can't be trusted here).

Calibration (pan re-measured 2026-08-03, by timing a full rotation --
supersedes two earlier, less accurate pan estimates)
---------------------------------------------------------------------------
  Pan:  full speed (velocity x=1.0), timed over one complete 360 degree
        rotation: 38.85s -> 360 / 38.85 = 9.266409 deg/sec at full speed.
  Tilt: full speed (velocity y=-1.0) for 1.5s moved approximately 20
        degrees -> ~13.3 deg/sec at full speed. (y=+1.0 produced no
        visible movement in testing, most likely because the head was
        already at its upper tilt end-stop -- direction sign is otherwise
        assumed symmetric/untested for the +y direction.)

Each ContinuousMove+Stop pair costs two network round trips (~0.3-0.4s
observed total overhead beyond the commanded sleep duration), baked into
the calibration above for moves of a similar (few-second) size. Recalibrate
by editing PAN_DEG_PER_SEC / TILT_DEG_PER_SEC below if moves over- or
under-shoot in practice -- everything scales linearly off these two
numbers.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from onvif import ONVIFCamera

CAMERA_IP = "192.168.1.169"
CAMERA_PORT = 80
USERNAME = "borsuk"
PASSWORD = "1234bork"

# Calibrated degrees/second at full ContinuousMove velocity (magnitude 1.0).
# See "Calibration" section in the module docstring. Adjust if moves
# over- or under-shoot.
PAN_DEG_PER_SEC = 2 * 360.0 / (38.2)  # = 9.266409 deg/sec, from a timed full rotation
TILT_DEG_PER_SEC = (7.0 * 90.0 / 39.0)*90/120

# Empirically-needed pause between the pan phase and the tilt phase of a
# combined move (see _do_move()): back-to-back ContinuousMove/Stop pairs
# with no gap let the first axis keep coasting into the second axis's move
# (confirmed: pan+tilt in one _do_move() call overshoots pan by ~2x; the
# same move split into two separate goto() calls -- which naturally have a
# gap between them -- lands correctly). Retune if moves still over/undershoot.
AXIS_SETTLE_SEC = 0.5

STATE_FILE = Path(__file__).parent / ".ptz_session_state.json"

# Where goto() saves a verification frame after an explicit `zoom` target is
# applied, once the pan/tilt move (always run at zoom normalized to its
# minimum -- see _do_move()) has finished (see capture_image() / goto()) --
# lets you confirm the zoom actually landed where requested.
ZOOM_CHECK_IMAGE = Path(__file__).parent / "test_image.jpg"

# Debug: verification frame saved right after zoom is normalized to zmin,
# just before a pan/tilt move starts -- lets you visually confirm (via the
# camera's on-screen zoom readout) that the lens is really at zmin.
PRE_MOVE_ZOOM_CHECK_IMAGE = Path(__file__).parent / "test_image_pre_move.jpg"

DEFAULT_SPEED = 0.5  # fraction of max ContinuousMove velocity, 0..1

# Sanity cap: refuse to run a single-axis move longer than this many
# seconds (guards against a mistyped huge degree value driving the motor
# unattended for a long time).
MAX_MOVE_DURATION_SEC = 60.0


class PTZCamera:
    """An ONVIF PTZ camera fixed at the world-frame origin.

    `rotation` is the 3x3 orthonormal camera-frame -> world-frame rotation
    matrix of the camera's home pose (pan=0, tilt=0) -- see module
    docstring for the axis convention. Session pan/tilt state (degrees
    relative to home) is persisted in `state_file` across process runs,
    mirroring how the camera was previously driven from the CLI script.
    """

    def __init__(
        self,
        host=CAMERA_IP,
        port=CAMERA_PORT,
        user=USERNAME,
        password=PASSWORD,
        rotation=None,
        state_file=STATE_FILE,
    ):
        self.host = host
        self.port = port
        self.user = user
        self.password = password
        self.position = np.zeros(3)
        self.rotation = np.eye(3) if rotation is None else np.asarray(rotation, dtype=float)
        self.state_file = Path(state_file)

        self._cam = None
        self._ptz = None
        self._profile = None
        self._zoom_limits = None

    # -- ONVIF connection -----------------------------------------------

    def connect(self):
        """Lazily connect and cache the ONVIF PTZ service + media profile."""
        if self._ptz is None:
            cam = ONVIFCamera(self.host, self.port, self.user, self.password)
            media = cam.create_media_service()
            profile = media.GetProfiles()[0]
            if not profile.PTZConfiguration:
                raise RuntimeError("This profile has no PTZ configuration.")
            self._cam = cam
            self._profile = profile
            self._ptz = cam.create_ptz_service()
        return self._ptz, self._profile

    def get_stream_uri(self):
        """RTSP stream URI for this camera's media profile (for live preview)."""
        self.connect()
        media = self._cam.create_media_service()
        req = media.create_type("GetStreamUri")
        req.ProfileToken = self._profile.token
        req.StreamSetup = {
            "Stream": "RTP-Unicast",
            "Transport": {"Protocol": "RTSP"},
        }
        return media.GetStreamUri(req).Uri

    # -- image capture ----------------------------------------------------

    def capture_image(self, path, timeout=5.0):
        """Grab a single frame from the camera's RTSP stream and save it to
        `path`. Used to visually verify camera state (e.g. zoom level)
        before/after a move -- see goto()."""
        import cv2
        from onvif_zoom_capture_images import GstCapture

        stream_uri = self.get_stream_uri()
        cap = GstCapture(stream_uri, pull_timeout=timeout)
        try:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("Failed to read a frame from the camera stream")
            cv2.imwrite(str(path), frame)
            print(f"Saved verification image to {path}")
        finally:
            cap.release()

    # -- session state (pan/tilt tracked in degrees relative to home) ---

    def load_state(self):
        if not self.state_file.exists():
            return None
        with self.state_file.open() as f:
            return json.load(f)

    def save_state(self, pan_deg, tilt_deg):
        with self.state_file.open("w") as f:
            json.dump(
                {"pan_deg": pan_deg, "tilt_deg": tilt_deg, "camera_ip": self.host},
                f,
            )

    def require_state(self):
        state = self.load_state()
        if state is None:
            raise RuntimeError(
                "No session origin set yet. Call home() first to mark the "
                "camera's current physical position as pan=0, tilt=0."
            )
        return state

    def home(self):
        """Mark the camera's current physical position as pan=0, tilt=0.

        Does NOT move the camera -- it only resets the local session ledger.
        """
        self.save_state(0.0, 0.0)
        print(
            "Origin set: current physical position is now pan=0.0, tilt=0.0. "
            "(Camera was not moved.)"
        )

    def status(self):
        """Print the locally tracked pan/tilt position, plus a best-effort
        raw GetStatus call (known unreliable for PanTilt on this camera)."""
        state = self.require_state()
        print(f"Tracked position (relative to home): pan={state['pan_deg']:.2f} deg, "
              f"tilt={state['tilt_deg']:.2f} deg")
        print("(This is a locally-tracked estimate, not read from the camera -- "
              "see module docstring for why.)")

        try:
            ptz, profile = self.connect()
            raw = ptz.GetStatus({"ProfileToken": profile.token})
            print(f"\nRaw camera GetStatus (confirmed unreliable on this device): "
                  f"{raw.Position}")
        except Exception as exc:
            print(f"(Could not fetch raw camera status: {exc})", file=sys.stderr)
        return state

    # -- low-level moves --------------------------------------------------

    def _move_one_axis(self, vx, vy, duration):
        ptz, profile = self.connect()
        request = ptz.create_type("ContinuousMove")
        request.ProfileToken = profile.token
        request.Velocity = {"PanTilt": {"x": vx, "y": vy}, "Zoom": {"x": 0.0}}

        t0 = time.time()
        ptz.ContinuousMove(request)
        t1 = time.time()
        time.sleep(duration)
        t2 = time.time()
        ptz.Stop({"ProfileToken": profile.token, "PanTilt": True, "Zoom": True})
        t3 = time.time()

        print(f"  [timing] vx={vx:+.3f} vy={vy:+.3f} commanded_duration={duration:.3f}s | "
              f"ContinuousMove call={t1 - t0:.3f}s, sleep={t2 - t1:.3f}s, Stop call={t3 - t2:.3f}s, "
              f"total_motor_on_estimate={t3 - t0:.3f}s")

    def _do_move(self, delta_pan_deg, delta_tilt_deg, speed=DEFAULT_SPEED, dry_run=False):
        if not (0.0 < speed <= 1.0):
            raise ValueError("speed must be in (0, 1].")

        pan_duration = abs(delta_pan_deg) / (speed * PAN_DEG_PER_SEC) if delta_pan_deg else 0.0
        tilt_duration = abs(delta_tilt_deg) / (speed * TILT_DEG_PER_SEC) if delta_tilt_deg else 0.0

        for axis, duration in (("pan", pan_duration), ("tilt", tilt_duration)):
            if duration > MAX_MOVE_DURATION_SEC:
                raise ValueError(
                    f"computed {axis} move duration ({duration:.1f}s) exceeds "
                    f"the safety cap ({MAX_MOVE_DURATION_SEC}s). Split it into "
                    f"smaller moves."
                )

        print(f"Delta: pan={delta_pan_deg:+.2f} deg (~{pan_duration:.2f}s), "
              f"tilt={delta_tilt_deg:+.2f} deg (~{tilt_duration:.2f}s), speed={speed}")

        if dry_run:
            print("(dry run, no command sent)")
            return

        if delta_pan_deg or delta_tilt_deg:
            zmin, _ = self.get_zoom_limits()
            print(f"Normalizing zoom to {zmin:.3f} before pan/tilt move "
                  f"(pan/tilt speed is zoom-dependent, see module docstring)...")
            self.set_zoom(zmin)
            self.capture_image(PRE_MOVE_ZOOM_CHECK_IMAGE)

        if delta_pan_deg:
            vx = speed if delta_pan_deg > 0 else -speed
            self._move_one_axis(vx, 0.0, pan_duration)
        if delta_pan_deg and delta_tilt_deg:
            # Let the pan axis actually come to rest before starting the tilt
            # phase -- see AXIS_SETTLE_SEC.
            time.sleep(AXIS_SETTLE_SEC)
        if delta_tilt_deg:
            vy = speed if delta_tilt_deg > 0 else -speed
            self._move_one_axis(0.0, vy, tilt_duration)

        print("Move complete.")

    def goto(self, pan_deg, tilt_deg, speed=DEFAULT_SPEED, zoom=None, dry_run=False):
        """Move to an absolute pan/tilt position, in degrees relative to home.

        The pan/tilt rotation always runs with zoom normalized to its
        minimum first (see _do_move()), since PAN_DEG_PER_SEC/TILT_DEG_PER_SEC
        are only valid at that zoom level (pan/tilt speed is zoom-dependent
        -- see module docstring). If `zoom` is given, it is applied *after*
        the rotation completes (see set_zoom() / get_zoom_limits() for its
        valid range), and a verification frame is then saved to
        ZOOM_CHECK_IMAGE (test_image.jpg) so the final zoom level can be
        visually confirmed.
        """
        state = self.require_state()
        delta_pan = pan_deg - state["pan_deg"]
        delta_tilt = tilt_deg - state["tilt_deg"]

        print(f"Current tracked position: pan={state['pan_deg']:.2f}, "
              f"tilt={state['tilt_deg']:.2f}")
        print(f"Target position: pan={pan_deg:.2f}, tilt={tilt_deg:.2f}")

        self._do_move(delta_pan, delta_tilt, speed, dry_run)

        if zoom is not None:
            self.set_zoom(zoom, dry_run=dry_run)
            if not dry_run:
                self.capture_image(ZOOM_CHECK_IMAGE)

        if not dry_run:
            self.save_state(pan_deg, tilt_deg)
            print(f"New tracked position: pan={pan_deg:.2f}, tilt={tilt_deg:.2f}")

    def jog(self, dpan_deg, dtilt_deg, speed=DEFAULT_SPEED, dry_run=False):
        """Move by a relative delta (degrees) from the current tracked position."""
        state = self.require_state()
        print(f"Current tracked position: pan={state['pan_deg']:.2f}, "
              f"tilt={state['tilt_deg']:.2f}")

        self._do_move(dpan_deg, dtilt_deg, speed, dry_run)

        if not dry_run:
            new_pan = state["pan_deg"] + dpan_deg
            new_tilt = state["tilt_deg"] + dtilt_deg
            self.save_state(new_pan, new_tilt)
            print(f"New tracked position: pan={new_pan:.2f}, tilt={new_tilt:.2f}")

    # -- zoom --------------------------------------------------------------

    def get_zoom_limits(self):
        """Camera-reported absolute zoom range (min, max), cached after the
        first call. Falls back to 0.0..1.0 if the camera doesn't report an
        AbsoluteZoomPositionSpace (same fallback used by
        onvif_zoom_capture_images.py's get_zoom_limits)."""
        if self._zoom_limits is None:
            ptz, profile = self.connect()
            options = ptz.GetConfigurationOptions(
                {"ConfigurationToken": profile.PTZConfiguration.token}
            )
            try:
                zrange = options.Spaces.AbsoluteZoomPositionSpace[0].XRange
                self._zoom_limits = (zrange.Min, zrange.Max)
            except (AttributeError, IndexError, TypeError):
                print("WARNING: could not read zoom range from camera, "
                      "defaulting to 0.0-1.0", file=sys.stderr)
                self._zoom_limits = (0.0, 1.0)
        return self._zoom_limits

    def set_zoom(self, zoom, timeout=15.0, dry_run=False):
        """Move to an absolute zoom position and wait for it to settle.
        Valid range is whatever the camera reports for
        AbsoluteZoomPositionSpace (see get_zoom_limits()), not necessarily
        0..1. Unlike pan/tilt, AbsoluteMove + GetStatus().MoveStatus
        feedback both work reliably for zoom on this camera (see module
        docstring), so this polls to completion rather than timing a sleep.
        """
        zmin, zmax = self.get_zoom_limits()
        if not (zmin <= zoom <= zmax):
            raise ValueError(f"zoom must be in [{zmin}, {zmax}].")

        print(f"Setting zoom to {zoom:.3f}...")
        if dry_run:
            print("(dry run, no command sent)")
            return

        ptz, profile = self.connect()
        status = ptz.GetStatus({"ProfileToken": profile.token})
        pan_tilt = status.Position.PanTilt

        request = ptz.create_type("AbsoluteMove")
        request.ProfileToken = profile.token
        request.Position = {
            "PanTilt": {"x": pan_tilt.x, "y": pan_tilt.y},
            "Zoom": {"x": zoom},
        }
        ptz.AbsoluteMove(request)

        deadline = time.time() + timeout
        while time.time() < deadline:
            status = ptz.GetStatus({"ProfileToken": profile.token})
            move_status = getattr(status.MoveStatus, "Zoom", None)
            if move_status is None or str(move_status).upper() == "IDLE":
                break
            time.sleep(0.3)
        else:
            print(f"WARNING: timed out waiting for zoom move to settle at {zoom:.3f}",
                  file=sys.stderr)

        print("Zoom complete.")

    def zoom_sweep(self, start, stop, steps=6, dry_run=False):
        """Step through `steps` absolute zoom positions from `start` to
        `stop` (inclusive), driving each step with set_zoom() (AbsoluteMove).

        Meant for "aim, then hunt for the object across a zoom range"
        workflows: point the camera first (see detect_at()/goto()), then
        pull frames and run detection between steps, e.g.:

            camera.goto(pan_deg, tilt_deg)
            for zoom_level in camera.zoom_sweep(-1.0, 0.5, steps=8):
                frame = ...grab a frame...
                if detector(frame):
                    break

        Uses AbsoluteMove exclusively (never ContinuousMove) -- see the
        module docstring's hardware notes for why: ContinuousMove-based
        zoom was found to desync the camera's internal zoom-position
        tracking from the true physical lens position, which then silently
        breaks the zoom-dependent pan/tilt speed calibration for the next
        pan/tilt move.
        """
        zmin, zmax = self.get_zoom_limits()
        if not (zmin <= start <= zmax):
            raise ValueError(f"start must be in [{zmin}, {zmax}].")
        if not (zmin <= stop <= zmax):
            raise ValueError(f"stop must be in [{zmin}, {zmax}].")
        if steps < 1:
            raise ValueError("steps must be >= 1.")

        for i in range(steps):
            z = start + (stop - start) * i / (steps - 1) if steps > 1 else start
            self.set_zoom(z, dry_run=dry_run)
            yield z

    # -- aiming at world-frame objects --------------------------------------

    def _pan_tilt_for_point(self, x, y, z):
        """Pan/tilt angles (degrees, relative to home) that point the
        boresight at world-frame point (x, y, z)."""
        v_world = np.array([x, y, z], dtype=float)
        if not np.any(v_world):
            raise ValueError("object coincides with the camera's own position; "
                              "direction to aim is undefined")

        # world -> camera-home frame: rotation is camera->world and orthonormal,
        # so its inverse is its transpose.
        forward, left, up = self.rotation.T @ v_world

        pan_deg = -math.degrees(math.atan2(left, forward))
        horizontal_dist = math.hypot(forward, left)
        tilt_deg = math.degrees(math.atan2(up, horizontal_dist))
        return pan_deg, tilt_deg

    def detect_at(self, x, y, z, speed=DEFAULT_SPEED, dry_run=False):
        """An object was detected around world-frame point (x, y, z) (roughly
        its center). Rotate to face it.

        Returns the (pan_deg, tilt_deg) target computed for the move. To
        then hunt for the object across a range of zoom levels, follow up
        with zoom_sweep() -- see its docstring for the pattern.
        """
        pan_deg, tilt_deg = self._pan_tilt_for_point(x, y, z)
        print(f"Object at world ({x:.3f}, {y:.3f}, {z:.3f}) -> "
              f"pan={pan_deg:+.2f} deg, tilt={tilt_deg:+.2f} deg")

        self.goto(pan_deg, tilt_deg, speed=speed, dry_run=dry_run)

        return pan_deg, tilt_deg
