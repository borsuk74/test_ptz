#!/usr/bin/env python3
"""
Step an ONVIF PTZ camera's optical zoom from min to max and capture
calibration images at each zoom level.

Controls (focus must be on the preview window):
    Enter -> capture current frame
    b     -> stop capturing at this zoom level, move to the next one
    q     -> quit immediately (aborts the outer zoom loop)

Images are stored as:
    <output-dir>/zoom_<index>_<value>/img_<counter>.jpg

Dependencies:
    pip install onvif-zeep opencv-python numpy
    apt install python3-gi gstreamer1.0-plugins-good  # for GStreamer hw decode
    (venv needs include-system-site-packages = true in pyvenv.cfg to see
    the system python3-gi / nvv4l2decoder GStreamer install)
"""
import argparse
import logging
import os
import time

import cv2
import numpy as np
from onvif import ONVIFCamera

import gi
gi.require_version("Gst", "1.0")
gi.require_version("GstApp", "1.0")
from gi.repository import Gst, GstApp

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
log = logging.getLogger("onvif_zoom_capture")

CAMERA_IP = "192.168.1.168"
CAMERA_PORT = 80
USERNAME = "borsuk"
PASSWORD = "1234bork"

Gst.init(None)


def build_gst_pipeline(stream_uri, sink_name="sink"):
    """GStreamer pipeline using hardware-accelerated decode (nvv4l2decoder),
    mirroring ~/bin/view-cam.sh. stream_uri is the RTSP URL returned by the
    camera's ONVIF GetStreamUri (it already embeds the auth the camera
    expects, e.g. ?username=...&password=... rather than user:pass@host)."""
    return (
        f"rtspsrc location=\"{stream_uri}\" protocols=tcp latency=200 "
        "! rtph265depay ! h265parse ! nvv4l2decoder "
        "! nvvidconv compute-hw=1 ! video/x-raw,format=BGR "
        f"! appsink name={sink_name} emit-signals=false sync=false drop=true max-buffers=1"
    )


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default=CAMERA_IP, help=f"Camera IP/hostname (default: {CAMERA_IP})")
    p.add_argument("--port", type=int, default=CAMERA_PORT, help=f"ONVIF service port (default: {CAMERA_PORT})")
    p.add_argument("--user", default=USERNAME, help="ONVIF username")
    p.add_argument("--password", default=PASSWORD, help="ONVIF password")
    p.add_argument("--output-dir", default="calibration_images", help="Root directory for captured images")
    p.add_argument("--steps", type=int, default=5, help="Number of zoom levels between min and max (default: 5)")
    p.add_argument("--zoom-step", type=float, default=None,
                    help="Zoom increment per level (normalized units, e.g. 0.25). "
                         "Overrides --steps when given.")
    p.add_argument("--zoom-min", type=float, default=None, help="Override reported zoom min (normalized 0..1)")
    p.add_argument("--zoom-max", type=float, default=None, help="Override reported zoom max (normalized 0..1)")
    p.add_argument("--profile-token", default=None, help="Media profile token to use (default: first profile)")
    p.add_argument("--move-timeout", type=float, default=15.0, help="Seconds to wait for zoom move to finish")
    return p.parse_args()


def connect(args):
    cam = ONVIFCamera(args.host, args.port, args.user, args.password)
    media = cam.create_media_service()
    ptz = cam.create_ptz_service()

    profiles = media.GetProfiles()
    if not profiles:
        raise RuntimeError("Camera reported no media profiles")

    if args.profile_token:
        profile = next((p for p in profiles if p.token == args.profile_token), None)
        if profile is None:
            raise RuntimeError(f"No profile with token {args.profile_token!r}")
    else:
        profile = profiles[0]

    log.info("Using media profile: %s (%s)", profile.Name, profile.token)
    return cam, media, ptz, profile


def get_zoom_limits(ptz, media, profile, args):
    if args.zoom_min is not None and args.zoom_max is not None:
        return args.zoom_min, args.zoom_max

    options = ptz.GetConfigurationOptions({"ConfigurationToken": profile.PTZConfiguration.token})
    try:
        zrange = options.Spaces.AbsoluteZoomPositionSpace[0].XRange
        zmin, zmax = zrange.Min, zrange.Max
    except (AttributeError, IndexError, TypeError):
        log.warning("Could not read zoom range from camera, defaulting to 0.0-1.0")
        zmin, zmax = 0.0, 1.0

    zmin = args.zoom_min if args.zoom_min is not None else zmin
    zmax = args.zoom_max if args.zoom_max is not None else zmax
    return zmin, zmax


def get_stream_uri(media, profile):
    req = media.create_type("GetStreamUri")
    req.ProfileToken = profile.token
    req.StreamSetup = {
        "Stream": "RTP-Unicast",
        "Transport": {"Protocol": "RTSP"},
    }
    uri = media.GetStreamUri(req).Uri
    log.info("Stream URI: %s", uri)
    return uri


class GstCapture:
    """cv2.VideoCapture-like wrapper around the hardware-decode pipeline
    from build_gst_pipeline(), pulling BGR frames from the named appsink."""

    def __init__(self, stream_uri, sink_name="sink", pull_timeout=2.0):
        self.pipeline_str = build_gst_pipeline(stream_uri, sink_name)
        log.info("GStreamer pipeline: %s", self.pipeline_str)
        self.pipeline = Gst.parse_launch(self.pipeline_str)
        self.sink = self.pipeline.get_by_name(sink_name)
        self.pull_timeout = int(pull_timeout * Gst.SECOND)

        self.pipeline.set_state(Gst.State.PLAYING)
        state = self.pipeline.get_state(10 * Gst.SECOND)
        if state[0] != Gst.StateChangeReturn.SUCCESS:
            raise RuntimeError(f"Could not start GStreamer pipeline (state change: {state})")

    def read(self):
        sample = self.sink.emit("try-pull-sample", self.pull_timeout)
        if sample is None:
            return False, None

        buf = sample.get_buffer()
        caps = sample.get_caps()
        structure = caps.get_structure(0)
        width = structure.get_value("width")
        height = structure.get_value("height")

        ok, mapinfo = buf.map(Gst.MapFlags.READ)
        if not ok:
            return False, None
        try:
            frame = np.frombuffer(mapinfo.data, dtype=np.uint8)
            frame = frame.reshape((height, width, 3)).copy()
        finally:
            buf.unmap(mapinfo)
        return True, frame

    def release(self):
        self.pipeline.set_state(Gst.State.NULL)


def move_zoom(ptz, profile, zoom_value, timeout):
    status = ptz.GetStatus({"ProfileToken": profile.token})
    pan_tilt = status.Position.PanTilt

    req = ptz.create_type("AbsoluteMove")
    req.ProfileToken = profile.token
    req.Position = {
        "PanTilt": {"x": pan_tilt.x, "y": pan_tilt.y},
        "Zoom": {"x": zoom_value},
    }
    ptz.AbsoluteMove(req)

    deadline = time.time() + timeout
    while time.time() < deadline:
        status = ptz.GetStatus({"ProfileToken": profile.token})
        move_status = getattr(status.MoveStatus, "Zoom", None)
        if move_status is None or str(move_status).upper() == "IDLE":
            return
        time.sleep(0.3)
    log.warning("Timed out waiting for zoom move to settle at %.3f", zoom_value)


def capture_loop(cap, out_dir, preview_width=960):
    """Show live preview, save frames on Enter. Returns 'b' or 'q' depending on exit key.

    Focus must be on the preview window for keypresses to register:
        Enter -> save the current full-resolution frame to out_dir
        b     -> stop capturing at this zoom level, move to the next one
        q     -> quit immediately
    """
    os.makedirs(out_dir, exist_ok=True)
    counter = 0
    window = "ONVIF Zoom Calibration Capture"

    while True:
        ok, frame = cap.read()
        if not ok:
            log.warning("Failed to read frame from stream")
            time.sleep(0.1)
            continue

        h, w = frame.shape[:2]
        scale = preview_width / w
        preview = cv2.resize(frame, (preview_width, int(h * scale)), interpolation=cv2.INTER_AREA)
        cv2.putText(preview, f"{out_dir}  |  captured: {counter}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(preview, "Enter=capture  b=next zoom  q=quit", (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imshow(window, preview)

        key = cv2.waitKey(30) & 0xFF
        if key in (13, 10):  # Enter
            counter += 1
            path = os.path.join(out_dir, f"img_{counter:03d}.jpg")
            cv2.imwrite(path, frame)
            log.info("Saved %s", path)
        elif key == ord("b"):
            return "b"
        elif key == ord("q"):
            return "q"


def main():
    args = parse_args()
    cam, media, ptz, profile = connect(args)
    zmin, zmax = get_zoom_limits(ptz, media, profile, args)

    if args.zoom_step is not None:
        if args.zoom_step <= 0:
            raise ValueError("--zoom-step must be positive")
        n = max(int(round((zmax - zmin) / args.zoom_step)) + 1, 1)
        zoom_values = [min(zmin + i * args.zoom_step, zmax) for i in range(n)]
        log.info("Zoom range: %.3f -> %.3f in steps of %.3f (%d levels)",
                  zmin, zmax, args.zoom_step, len(zoom_values))
    else:
        steps = max(args.steps, 1)
        zoom_values = [zmin] if steps == 1 else [
            zmin + (zmax - zmin) * i / (steps - 1) for i in range(steps)
        ]
        log.info("Zoom range: %.3f -> %.3f over %d steps", zmin, zmax, steps)

    stream_uri = get_stream_uri(media, profile)
    cap = GstCapture(stream_uri)

    try:
        for i, zoom in enumerate(zoom_values):
            log.info("Moving to zoom level %d/%d: %.3f", i + 1, len(zoom_values), zoom)
            move_zoom(ptz, profile, zoom, args.move_timeout)

            out_dir = os.path.join(args.output_dir, f"zoom_{i:02d}_{zoom:.3f}")
            result = capture_loop(cap, out_dir)
            if result == "q":
                log.info("Quit requested, stopping.")
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
