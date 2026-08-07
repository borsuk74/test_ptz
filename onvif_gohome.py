import time
from onvif import ONVIFCamera

# --- CONFIGURATION ---
# Replace with your camera's actual network details
IP_ADDRESS = "192.168.1.167"
PORT = 80  # Often 80, 8080, or 888
USER = "borsuk"
PASSWORD = "1234bork"

def move_to_absolute_zero():
    # Initialize the camera connection
    # Note: 'wsdl' path can point to local files if the camera lacks built-in access
    mycam = ONVIFCamera(IP_ADDRESS, PORT, USER, PASSWORD)

    # Create the PTZ media service client
    ptz_service = mycam.create_ptz_service()
    media_service = mycam.create_media_service()

    # Fetch the primary video stream profile token
    profiles = media_service.GetProfiles()
    profile = profiles[0]
    profile_token = profile.token

    print(f"Connected to camera. Using profile token: {profile_token}")

    if not profile.PTZConfiguration:
        print("This profile has no PTZ configuration; aborting.")
        return

    # Fetch the PTZ status to verify current setup
    status = ptz_service.GetStatus({'ProfileToken': profile_token})
    print(f"Current position before move: {status.Position}")

    # Determine the lowest optical zoom position from the camera's own
    # reported range instead of assuming 0.0 is the minimum.
    min_zoom = 0.0
    try:
        options = ptz_service.GetConfigurationOptions({
            'ConfigurationToken': profile.PTZConfiguration.token
        })
        zoom_space = options.Spaces.AbsoluteZoomPositionSpace[0]
        min_zoom = zoom_space.XRange.Min
        print(f"Lowest optical zoom position reported by camera: {min_zoom}")
    except Exception as e:
        print(f"Could not fetch zoom range, defaulting to {min_zoom} ({e})")

    # This camera's GetStatus PanTilt reading has no real position feedback
    # (it never changes) and GotoHomePosition faults despite HomeSupported
    # being advertised, so drive pan/tilt via AbsoluteMove with the position
    # space set explicitly -- confirmed to physically move the camera even
    # though the resulting status can't be used to verify it.
    pan_tilt_space_uri = None
    try:
        pan_tilt_space = options.Spaces.AbsolutePanTiltPositionSpace[0]
        pan_tilt_space_uri = pan_tilt_space.URI
        print(f"PanTilt absolute position space: {pan_tilt_space_uri}")
    except Exception as e:
        print(f"Could not fetch PanTilt position space, using default ({e})")

    request = ptz_service.create_type('AbsoluteMove')
    request.ProfileToken = profile_token
    request.Position = status.Position
    request.Position.PanTilt.x = 0.0  # Pan = 0
    request.Position.PanTilt.y = 0.0  # Tilt = 0
    if pan_tilt_space_uri:
        request.Position.PanTilt.space = pan_tilt_space_uri
    request.Position.Zoom.x = min_zoom  # Zoom = lowest optical zoom (widest view)
    request.Speed = {
        "PanTilt": {"x": 1.0, "y": 1.0},
        "Zoom": {"x": 1.0},
    }

    print("Moving PTZ camera to absolute (0,0) position with lowest optical zoom...")
    ptz_service.AbsoluteMove(request)

    # Poll until the camera reports it has stopped moving, instead of
    # blindly sleeping.
    for _ in range(20):
        time.sleep(0.5)
        status = ptz_service.GetStatus({'ProfileToken': profile_token})
        move_status = status.MoveStatus
        pan_tilt_idle = getattr(move_status, "PanTilt", "IDLE") == "IDLE"
        zoom_idle = getattr(move_status, "Zoom", "IDLE") == "IDLE"
        if pan_tilt_idle and zoom_idle:
            break

    print(f"Final position: {status.Position}")
    print(
        "Note: this camera's GetStatus PanTilt reading does not reflect "
        "real position (it never changes regardless of actual movement); "
        "only Zoom has live feedback. Verify pan/tilt visually."
    )
    print("Movement command successfully executed.")

if __name__ == "__main__":
    try:
        move_to_absolute_zero()
    except Exception as e:
        print(f"An error occurred: {e}")
