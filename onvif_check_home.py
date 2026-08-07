#!/usr/bin/env python3
"""Check whether the camera's PTZ node supports GotoHomePosition/SetHomePosition."""
import sys

from onvif import ONVIFCamera

CAMERA_IP = "192.168.1.167"
CAMERA_PORT = 80
USERNAME = "borsuk"
PASSWORD = "1234bork"


def main():
    cam = ONVIFCamera(CAMERA_IP, CAMERA_PORT, USERNAME, PASSWORD)

    media = cam.create_media_service()
    profile = media.GetProfiles()[0]
    print(f"Using profile: {profile.Name!r} (token={profile.token})")

    if not profile.PTZConfiguration:
        print("This profile has no PTZ configuration.")
        return

    ptz = cam.create_ptz_service()

    print("\n=== PTZ Nodes ===")
    nodes = ptz.GetNodes()
    for node in nodes:
        print(f"  Node token: {node.token}")
        print(f"  HomeSupported: {getattr(node, 'HomeSupported', 'unknown')}")

    print("\n=== PTZ Service Capabilities ===")
    try:
        caps = ptz.GetServiceCapabilities()
        print(caps)
    except Exception as e:
        print(f"GetServiceCapabilities failed: {e}")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        sys.exit(1)
