#!/usr/bin/env python3
"""Test ONVIF connectivity and basic PTZ control against the camera."""
import sys
import time

from onvif import ONVIFCamera

CAMERA_IP = "192.168.1.167"
CAMERA_PORT = 80
USERNAME = "borsuk"
PASSWORD = "1234bork"


def main():
    print(f"Connecting to ONVIF device at {CAMERA_IP}:{CAMERA_PORT} ...")
    cam = ONVIFCamera(CAMERA_IP, CAMERA_PORT, USERNAME, PASSWORD)

    # --- Device info ---
    devicemgmt = cam.create_devicemgmt_service()
    info = devicemgmt.GetDeviceInformation()
    print("\n=== Device Information ===")
    print(f"Manufacturer: {info.Manufacturer}")
    print(f"Model:        {info.Model}")
    print(f"Firmware:     {info.FirmwareVersion}")
    print(f"Serial:       {info.SerialNumber}")

    # --- Media profiles ---
    media = cam.create_media_service()
    profiles = media.GetProfiles()
    print(f"\n=== Media Profiles ({len(profiles)}) ===")
    for p in profiles:
        print(f"  - {p.Name!r} (token={p.token})")

    profile = profiles[0]
    stream_uri = media.GetStreamUri({
        "StreamSetup": {"Stream": "RTP-Unicast", "Transport": {"Protocol": "RTSP"}},
        "ProfileToken": profile.token,
    })
    print(f"\nRTSP stream URI: {stream_uri.Uri}")

    # --- PTZ capability check ---
    if not profile.PTZConfiguration:
        print("\nThis profile has no PTZ configuration; skipping PTZ test.")
        return

    ptz = cam.create_ptz_service()
    print("\n=== PTZ Test ===")
    status = ptz.GetStatus({"ProfileToken": profile.token})
    print(f"Current position: {status.Position}")

    print("Nudging camera right for 1s, then stopping...")
    request = ptz.create_type("ContinuousMove")
    request.ProfileToken = profile.token
    request.Velocity = {"PanTilt": {"x": 0.3, "y": 0.0}, "Zoom": {"x": 0.0}}
    ptz.ContinuousMove(request)
    time.sleep(1)
    ptz.Stop({"ProfileToken": profile.token})
    print("PTZ move + stop succeeded.")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        sys.exit(1)
