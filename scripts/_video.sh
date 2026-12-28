# shared: VIDEO = the wrist camera (unless given: VIDEO=/dev/video2 ./scripts/...), 30 pictures/s also in dim light.
# The /dev/videoN number can change; we look the wrist webcam up by its stable by-id name
# and pass the real device (usb_cam cannot follow the by-id symlink itself).
BYID="${CAM_BYID:-/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Webcam_Webcam-video-index0}"
if [ -z "$VIDEO" ]; then
  if [ -e "$BYID" ]; then
    VIDEO="$(readlink -f "$BYID")"
  else
    echo "!! wrist camera not found at $BYID (unplugged?). Devices:"; v4l2-ctl --list-devices 2>/dev/null || ls /dev/video*
    exit 1
  fi
fi
echo "wrist camera: $VIDEO"
# Keep the frame rate in dim light: stop auto-exposure from lowering the fps
# (the control name differs between kernels; unknown ones are ignored).
if command -v v4l2-ctl >/dev/null; then
  v4l2-ctl -d "$VIDEO" -c exposure_dynamic_framerate=0 2>/dev/null
  v4l2-ctl -d "$VIDEO" -c exposure_auto_priority=0 2>/dev/null
fi
