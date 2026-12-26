#!/usr/bin/env python3
"""Check that the cameras' live V4L2 controls match camera.yaml.

Reads the expected exposure and gain (and, with --all, white balance, focus
and the other image controls) for each camera from a flippy-config
camera.yaml, finds each camera's /dev/video* node by its USB serial number,
reads the controls the device is actually using with v4l2-ctl, and reports
any mismatch.

A camera whose startup exposure write failed keeps the exposure that auto
exposure picked, which can saturate the image while the configuration still
says otherwise. This script catches that.

Serial numbers come from world_launch.yaml (--world-launch), from the ROS
parameter server (/fryer_slot_occupancy_monitor/cameras/<cam>/serial_no), or
from --serial CAM=SERIAL.

Exit status: 0 if every control matches, 1 if any control differs, 2 if a
camera could not be found or read.

Examples:
  check_camera_controls.py --camera-yaml camera.yaml --world-launch world_launch.yaml
  check_camera_controls.py --camera-yaml camera.yaml --all
  check_camera_controls.py --camera-yaml camera.yaml --fix
"""

import argparse
import glob
import subprocess
import sys

import yaml

DEFAULT_CAMERAS = ["fryer_cam_1", "fryer_cam_2", "fryer_cam_3"]
SERIAL_PARAM_FORMAT = "/fryer_slot_occupancy_monitor/cameras/{}/serial_no"
AUTO_EXPOSURE_PARAM_FORMAT = "/fryer_slot_occupancy_monitor/cameras/{}/autoexposure"

# V4L2 auto_exposure menu values used by usb_cam.
AUTO_EXPOSURE_MANUAL = 1
AUTO_EXPOSURE_APERTURE_PRIORITY = 3

# camera.yaml key -> V4L2 control name, checked with --all.
EXTRA_CONTROLS = {
    "brightness": "brightness",
    "contrast": "contrast",
    "saturation": "saturation",
    "sharpness": "sharpness",
    "gamma": "gamma",
    "backlight_compensation": "backlight_compensation",
    "power_line_frequency": "power_line_frequency",
}

# usb_cam_node defaults, used when camera.yaml leaves these out.
DEFAULT_AUTO_WHITE_BALANCE = True
DEFAULT_AUTOFOCUS = False


def run(cmd):
    """Run a command and return (exit code, combined output)."""
    try:
        proc = subprocess.run(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
    except FileNotFoundError:
        return 127, f"{cmd[0]}: command not found"
    return proc.returncode, proc.stdout


def parse_v4l2_ctl_values(output):
    """Parse `v4l2-ctl -C a,b,c` output into {control: int}."""
    values = {}
    for line in output.splitlines():
        name, sep, rest = line.strip().partition(":")
        if not sep:
            continue
        try:
            values[name.strip()] = int(rest.strip())
        except ValueError:
            continue
    return values


def parse_udev_properties(output):
    """Parse `udevadm info -q property` output into a dict."""
    props = {}
    for line in output.splitlines():
        key, sep, value = line.partition("=")
        if sep:
            props[key.strip()] = value.strip()
    return props


def expected_controls(cam_config, autoexposure, check_all):
    """Build {v4l2 control: expected value} for one camera.

    Args:
        cam_config (dict): The camera's section of camera.yaml.
        autoexposure (bool): Whether the camera is meant to run on auto
            exposure, in which case the exposure level is not checked.
        check_all (bool): Also check the other image controls.

    Returns:
        dict: Expected values, in the order they should be written.
    """
    expected = {}
    if autoexposure:
        expected["auto_exposure"] = AUTO_EXPOSURE_APERTURE_PRIORITY
    else:
        expected["auto_exposure"] = AUTO_EXPOSURE_MANUAL
        if cam_config.get("exposure", -1) >= 0:
            expected["exposure_time_absolute"] = int(cam_config["exposure"])
    if cam_config.get("gain", -1) >= 0:
        expected["gain"] = int(cam_config["gain"])
    if check_all:
        for key, control in EXTRA_CONTROLS.items():
            if key in cam_config and cam_config[key] >= 0:
                expected[control] = int(cam_config[key])
        # Check an explicitly configured mode; temperature is only fixed
        # when automatic white balance is disabled.
        auto_white_balance = cam_config.get(
            "auto_white_balance", DEFAULT_AUTO_WHITE_BALANCE
        )
        if "auto_white_balance" in cam_config:
            expected["white_balance_automatic"] = int(bool(auto_white_balance))
        if not auto_white_balance:
            if cam_config.get("white_balance", -1) >= 0:
                expected["white_balance_temperature"] = int(
                    cam_config["white_balance"]
                )
        # The auto focus control is named differently across kernels
        # (focus_auto, focus_automatic_continuous), and v4l2-ctl gives up on
        # the whole read at an unknown control, so only the focus level is
        # checked.
        if (
            not cam_config.get("autofocus", DEFAULT_AUTOFOCUS)
            and cam_config.get("focus", -1) >= 0
        ):
            expected["focus_absolute"] = int(cam_config["focus"])
    return expected


def compare(expected, actual):
    """Return [(control, expected, actual or None)] for each mismatch."""
    return [
        (control, value, actual.get(control))
        for control, value in expected.items()
        if actual.get(control) != value
    ]


def serials_from_world_launch(path):
    """Read {cam_name: serial_no} from a flippy-config world_launch.yaml."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    serials = {}

    def walk(node):
        if isinstance(node, dict):
            if "cam_name" in node and "serial_no" in node:
                serials[node["cam_name"]] = str(node["serial_no"])
            for value in node.values():
                walk(value)
        elif isinstance(node, list):
            for value in node:
                walk(value)

    walk(data)
    return serials


def rosparam_get(name):
    """Return a ROS parameter's value, or None if it is unavailable."""
    code, out = run(["rosparam", "get", name])
    if code != 0:
        return None
    try:
        return yaml.safe_load(out)
    except yaml.YAMLError:
        return None


def find_device(serial):
    """Find the /dev/video* node that exposes controls for a USB serial.

    UVC cameras often register two nodes per camera (image and metadata);
    only the image node answers control queries.

    Returns:
        str or None: The device path.
    """
    for dev in sorted(glob.glob("/dev/video*"), key=_video_index):
        code, out = run(["udevadm", "info", "-q", "property", "-n", dev])
        if code != 0:
            continue
        if parse_udev_properties(out).get("ID_SERIAL_SHORT") != serial:
            continue
        code, out = run(["v4l2-ctl", "-d", dev, "-C", "gain"])
        if code == 0 and "gain" in parse_v4l2_ctl_values(out):
            return dev
    return None


def _video_index(path):
    digits = "".join(ch for ch in path if ch.isdigit())
    return int(digits) if digits else -1


def read_controls(dev, controls):
    code, out = run(["v4l2-ctl", "-d", dev, "-C", ",".join(controls)])
    return parse_v4l2_ctl_values(out), (out.strip() if code != 0 else "")


def write_control(dev, control, value):
    code, out = run(["v4l2-ctl", "-d", dev, "-c", f"{control}={value}"])
    return code == 0 and not out.strip(), out.strip()


def _parse_pairs(items, flag, form):
    pairs = {}
    for item in items:
        key, sep, value = item.partition("=")
        if not sep or not key or not value:
            sys.exit(f"{flag} expects {form}, got {item!r}")
        pairs[key] = value
    return pairs


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--camera-yaml",
        required=True,
        help="flippy-config camera.yaml to compare against",
    )
    parser.add_argument(
        "--world-launch", help="world_launch.yaml to read camera serial numbers from"
    )
    parser.add_argument(
        "--serial",
        action="append",
        default=[],
        metavar="CAM=SERIAL",
        help="serial number for a camera (overrides other sources)",
    )
    parser.add_argument(
        "--device",
        action="append",
        default=[],
        metavar="CAM=DEVICE",
        help="video device for a camera, e.g. fryer_cam_3=/dev/video4 (skips the serial lookup)",
    )
    parser.add_argument(
        "--cameras",
        nargs="+",
        default=DEFAULT_CAMERAS,
        help="cameras to check (default: %(default)s)",
    )
    parser.add_argument(
        "--all",
        action="store_true",
        help="also check brightness, contrast, gamma, white balance, focus and the other image controls",
    )
    parser.add_argument(
        "--fix",
        action="store_true",
        help="write the camera.yaml value to any control that differs, then check again",
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    with open(args.camera_yaml) as f:
        camera_yaml = yaml.safe_load(f) or {}

    serials = serials_from_world_launch(args.world_launch) if args.world_launch else {}
    serials.update(_parse_pairs(args.serial, "--serial", "CAM=SERIAL"))
    devices = _parse_pairs(args.device, "--device", "CAM=DEVICE")

    status = 0
    for cam in args.cameras:
        print(f"== {cam}")
        if cam not in camera_yaml:
            print(f"   ERROR: {cam} is not in {args.camera_yaml}")
            status = max(status, 2)
            continue
        dev = devices.get(cam)
        serial = serials.get(cam)
        if not dev:
            serial = serial or rosparam_get(SERIAL_PARAM_FORMAT.format(cam))
            if not serial:
                print(
                    "   ERROR: no serial number (use --world-launch, --serial or --device)"
                )
                status = max(status, 2)
                continue
            dev = find_device(str(serial))
            if not dev:
                print(f"   ERROR: no /dev/video* with controls for serial {serial}")
                status = max(status, 2)
                continue

        autoexposure = camera_yaml[cam].get("autoexposure")
        if autoexposure is None:
            autoexposure = rosparam_get(AUTO_EXPOSURE_PARAM_FORMAT.format(cam))
        if autoexposure is None:
            autoexposure = True
        expected = expected_controls(camera_yaml[cam], bool(autoexposure), args.all)

        actual, error = read_controls(dev, list(expected))
        mismatches = compare(expected, actual)
        if mismatches and args.fix:
            for control, value, _ in mismatches:
                ok, out = write_control(dev, control, value)
                print(f"   set {control}={value}: {'ok' if ok else 'FAILED ' + out}")
            actual, error = read_controls(dev, list(expected))
            mismatches = compare(expected, actual)

        print(f"   serial {serial or '-'}  device {dev}")
        for control, value in expected.items():
            got = actual.get(control)
            mark = "ok" if got == value else "MISMATCH"
            print(f"   {control:28s} expected {value:>6}  actual {str(got):>6}  {mark}")
        if error:
            print(f"   v4l2-ctl: {error}")
        if any(got is None for _, _, got in mismatches):
            status = max(status, 2)
        elif mismatches:
            status = max(status, 1)

    print("RESULT:", {0: "all controls match", 1: "MISMATCH", 2: "ERROR"}[status])
    return status


if __name__ == "__main__":
    sys.exit(main())
