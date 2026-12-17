"""Tests for scripts/check_camera_controls.py.

Run with: python3 -m pytest test/test_check_camera_controls.py
"""

import importlib.util
import json
import os
import stat
import sys
import textwrap

import pytest

_SCRIPT = os.path.join(
    os.path.dirname(__file__), os.pardir, "scripts", "check_camera_controls.py"
)
_spec = importlib.util.spec_from_file_location("check_camera_controls", _SCRIPT)
ccc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ccc)

CAMERA_YAML = textwrap.dedent("""\
    fryer_cam_1:
      exposure: 50
      gain: 50
      brightness: 5
    fryer_cam_3:
      exposure: 35
      gain: 125
      brightness: 5
      auto_white_balance: false
      white_balance: 4600
    """)

WORLD_LAUNCH = textwrap.dedent("""\
    launch:
      fryers:
        fryer_camera_param_sets:
        - cam_name: fryer_cam_1
          serial_no: novel050072
        - cam_name: fryer_cam_3
          serial_no: novel05009
    """)


def test_parse_v4l2_ctl_values():
    out = "auto_exposure: 1\nexposure_time_absolute: 35\ngain: 125\n"
    assert ccc.parse_v4l2_ctl_values(out) == {
        "auto_exposure": 1,
        "exposure_time_absolute": 35,
        "gain": 125,
    }


def test_parse_v4l2_ctl_values_skips_errors():
    out = "VIDIOC_G_EXT_CTRLS: failed: Protocol error\ngain: 125\n"
    assert ccc.parse_v4l2_ctl_values(out) == {"gain": 125}


def test_parse_udev_properties():
    out = "ID_SERIAL=HBVCAM_USB_4K_HD_Camera_novel05009\nID_SERIAL_SHORT=novel05009\n"
    assert ccc.parse_udev_properties(out)["ID_SERIAL_SHORT"] == "novel05009"


def test_expected_controls_manual_exposure():
    cfg = {"exposure": 35, "gain": 125, "brightness": 5}
    assert ccc.expected_controls(cfg, autoexposure=False, check_all=False) == {
        "auto_exposure": 1,
        "exposure_time_absolute": 35,
        "gain": 125,
    }


def test_expected_controls_auto_exposure_skips_level():
    cfg = {"exposure": 35, "gain": 125}
    assert ccc.expected_controls(cfg, autoexposure=True, check_all=False) == {
        "auto_exposure": 3,
        "gain": 125,
    }


def test_expected_controls_all_maps_white_balance():
    cfg = {
        "exposure": 35,
        "gain": 125,
        "brightness": 5,
        "auto_white_balance": False,
        "white_balance": 4600,
    }
    expected = ccc.expected_controls(cfg, autoexposure=False, check_all=True)
    assert expected["brightness"] == 5
    assert expected["white_balance_automatic"] == 0
    assert expected["white_balance_temperature"] == 4600


def test_expected_controls_skips_white_balance_when_auto():
    # Auto white balance is on unless camera.yaml turns it off.
    expected = ccc.expected_controls({"white_balance": 2800}, False, True)
    assert "white_balance_automatic" not in expected
    assert "white_balance_temperature" not in expected


def test_expected_controls_focus_only_when_manual_and_set():
    assert (
        ccc.expected_controls({"focus": 30}, False, True)["focus_absolute"] == 30
    )
    assert "focus_absolute" not in ccc.expected_controls({}, False, True)
    assert "focus_absolute" not in ccc.expected_controls(
        {"focus": 30, "autofocus": True}, False, True
    )
    assert "focus_absolute" not in ccc.expected_controls({"focus": 30}, False, False)


def test_expected_controls_ignores_leave_alone_values():
    cfg = {"exposure": 35, "gain": -1}
    assert "gain" not in ccc.expected_controls(cfg, False, False)


def test_compare_reports_wrong_and_missing():
    expected = {"auto_exposure": 1, "exposure_time_absolute": 35, "gain": 125}
    actual = {"auto_exposure": 1, "exposure_time_absolute": 312}
    assert ccc.compare(expected, actual) == [
        ("exposure_time_absolute", 35, 312),
        ("gain", 125, None),
    ]


def test_serials_from_world_launch(tmp_path):
    path = tmp_path / "world_launch.yaml"
    path.write_text(WORLD_LAUNCH)
    assert ccc.serials_from_world_launch(str(path)) == {
        "fryer_cam_1": "novel050072",
        "fryer_cam_3": "novel05009",
    }


def test_find_device_skips_metadata_node(monkeypatch):
    # Two nodes share the serial; only the first answers control queries.
    monkeypatch.setattr(
        ccc.glob, "glob", lambda _: ["/dev/video5", "/dev/video4", "/dev/video0"]
    )

    def fake_run(cmd):
        if cmd[0] == "udevadm":
            serial = (
                "novel05009" if cmd[-1] in ("/dev/video4", "/dev/video5") else "other"
            )
            return 0, f"ID_SERIAL_SHORT={serial}\n"
        if cmd[0] == "v4l2-ctl":
            return (
                (0, "gain: 125\n")
                if cmd[2] == "/dev/video4"
                else (1, "unknown control 'gain'\n")
            )
        raise AssertionError(cmd)

    monkeypatch.setattr(ccc, "run", fake_run)
    assert ccc.find_device("novel05009") == "/dev/video4"
    assert ccc.find_device("missing") is None


# --- End to end, with a fake v4l2-ctl on PATH ---------------------------------

FAKE_V4L2_CTL = textwrap.dedent("""\
    #!{python}
    import json, sys
    state_path = {state!r}
    state = json.load(open(state_path))
    args = sys.argv[1:]
    dev = args[args.index("-d") + 1]
    controls = state[dev]
    if "-C" in args:
        for name in args[args.index("-C") + 1].split(","):
            if name in controls:
                print(f"{{name}}: {{controls[name]}}")
            else:
                print(f"unknown control '{{name}}'", file=sys.stderr)
    elif "-c" in args:
        name, value = args[args.index("-c") + 1].split("=")
        controls[name] = int(value)
        json.dump(state, open(state_path, "w"))
    """)


@pytest.fixture
def fake_camera(tmp_path, monkeypatch):
    state = {
        "/dev/video0": {
            "auto_exposure": 1,
            "exposure_time_absolute": 50,
            "gain": 50,
            "brightness": 5,
        },
        # fryer_cam_3 left on the exposure auto mode picked.
        "/dev/video4": {
            "auto_exposure": 1,
            "exposure_time_absolute": 312,
            "gain": 125,
            "brightness": 5,
            "white_balance_automatic": 0,
            "white_balance_temperature": 4600,
        },
    }
    state_path = tmp_path / "state.json"
    state_path.write_text(json.dumps(state))
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    tool = bin_dir / "v4l2-ctl"
    tool.write_text(FAKE_V4L2_CTL.format(python=sys.executable, state=str(state_path)))
    tool.chmod(tool.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv("PATH", f"{bin_dir}{os.pathsep}{os.environ['PATH']}")
    yaml_path = tmp_path / "camera.yaml"
    yaml_path.write_text(CAMERA_YAML)
    return yaml_path, state_path


def _args(yaml_path, *extra):
    return [
        "--camera-yaml",
        str(yaml_path),
        "--cameras",
        "fryer_cam_1",
        "fryer_cam_3",
        "--device",
        "fryer_cam_1=/dev/video0",
        "--device",
        "fryer_cam_3=/dev/video4",
        *extra,
    ]


def test_end_to_end_reports_exposure_mismatch(fake_camera, capsys):
    yaml_path, _ = fake_camera
    assert ccc.main(_args(yaml_path)) == 1
    out = capsys.readouterr().out
    assert (
        "exposure_time_absolute       expected     35  actual    312  MISMATCH" in out
    )
    assert "RESULT: MISMATCH" in out


def test_end_to_end_fix_writes_and_rechecks(fake_camera, capsys):
    yaml_path, state_path = fake_camera
    assert ccc.main(_args(yaml_path, "--fix")) == 0
    assert (
        json.loads(state_path.read_text())["/dev/video4"]["exposure_time_absolute"]
        == 35
    )
    assert "RESULT: all controls match" in capsys.readouterr().out


def test_end_to_end_all_checks_extra_controls(fake_camera, capsys):
    yaml_path, _ = fake_camera
    ccc.main(_args(yaml_path, "--all"))
    out = capsys.readouterr().out
    assert "white_balance_automatic" in out
    assert "white_balance_temperature" in out
    assert "brightness" in out


def test_unknown_camera_is_an_error(fake_camera, capsys):
    yaml_path, _ = fake_camera
    assert (
        ccc.main(
            [
                "--camera-yaml",
                str(yaml_path),
                "--cameras",
                "fryer_cam_2",
                "--device",
                "fryer_cam_2=/dev/video2",
            ]
        )
        == 2
    )
