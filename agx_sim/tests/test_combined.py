"""Drive the real AGX process while Humble observes control and lifecycle."""

from ctypes import CDLL, POINTER, byref, c_char_p, c_int, c_uint, c_ulong, c_void_p
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from time import monotonic, sleep

import pytest


def viewer_window(process):
    deadline = monotonic() + 5.0
    expected_pid = str(process.pid)
    while monotonic() < deadline and process.poll() is None:
        windows = subprocess.check_output(
            ["xprop", "-root", "_NET_CLIENT_LIST"], text=True,
        ).partition("#")[2].replace(",", " ").split()
        for window in windows:
            owner = subprocess.run(
                ["xprop", "-id", window, "_NET_WM_PID"], capture_output=True, text=True,
            )
            if owner.stdout.partition("=")[2].strip() == expected_pid:
                return int(window, 16)
        sleep(0.05)
    pytest.fail(f"No X11 agxViewer window found for PID {process.pid}")


def press_viewer_key(process, key):
    window = viewer_window(process)
    x11 = CDLL("libX11.so.6")
    xtest = CDLL("libXtst.so.6")
    x11.XOpenDisplay.argtypes = [c_char_p]
    x11.XOpenDisplay.restype = c_void_p
    x11.XGetInputFocus.argtypes = [c_void_p, POINTER(c_ulong), POINTER(c_int)]
    x11.XSetInputFocus.argtypes = [c_void_p, c_ulong, c_int, c_ulong]
    x11.XStringToKeysym.argtypes = [c_char_p]
    x11.XStringToKeysym.restype = c_ulong
    x11.XKeysymToKeycode.argtypes = [c_void_p, c_ulong]
    x11.XSync.argtypes = [c_void_p, c_int]
    x11.XCloseDisplay.argtypes = [c_void_p]
    xtest.XTestFakeKeyEvent.argtypes = [c_void_p, c_uint, c_int, c_ulong]

    display = x11.XOpenDisplay(None)
    assert display, "The combined test needs an X11 or XWayland display"
    try:
        previous, revert = c_ulong(), c_int()
        x11.XGetInputFocus(display, byref(previous), byref(revert))
        code = x11.XKeysymToKeycode(display, x11.XStringToKeysym(key.encode()))
        assert code
        x11.XSetInputFocus(display, window, 2, 0)
        try:
            for pressed in (True, False):
                assert xtest.XTestFakeKeyEvent(display, code, pressed, 0)
            x11.XSync(display, False)
        finally:
            if previous.value != window:
                x11.XSetInputFocus(display, previous, revert, 0)
    finally:
        x11.XCloseDisplay(display)


def stop_simulator(process):
    try:
        if process.poll() is None:
            press_viewer_key(process, "Escape")
        assert process.wait(timeout=12) == 0
    except BaseException:
        if process.poll() is None:
            process.kill()  # Cleanup if the window did not respond.
            process.wait()
        raise


def test_combined_waypoint_and_lifecycle(request):
    if not request.config.getoption("--combined"):
        pytest.skip("pass --combined with a built workspace in the running Rocker container")
    domain = os.environ.get("PINCHY_COMBINED_TEST_DOMAIN", "49")
    env = {**os.environ, "ROS_DOMAIN_ID": domain}
    native_command = [sys.executable, str(Path(__file__).resolve().parents[1] / "simulate.py"),
                      "--ros"]
    container = os.environ.get("PINCHY_ROS_CONTAINER", "pinchy-ros")
    command = [
        "docker", "exec", "-e", f"ROS_DOMAIN_ID={domain}", "-w", "/ws", container,
        "bash", "/ws/src/mr_pinchy_interface/agx_sim/humble_tests/run_combined.sh",
    ]

    with tempfile.TemporaryFile(mode="w+t") as native_log:
        def start_simulator():
            return subprocess.Popen(native_command, env=env, stdout=native_log, stderr=subprocess.STDOUT)

        native = start_simulator()
        try:
            with subprocess.Popen(command, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True) as humble:
                actions = []
                log = []
                for line in humble.stdout:
                    log.append(line)
                    print(line, end="", flush=True)
                    if not line.startswith("AGX_ACTION "):
                        continue
                    action = line.strip().split()[1]
                    actions.append(action)
                    if action == "restart":
                        stop_simulator(native)
                        sleep(0.7)
                        native = start_simulator()
                    else:
                        press_viewer_key(native, {
                            "pause": "e", "step": "r", "resume": "e", "reset": "1",
                        }[action])
                assert humble.wait(timeout=15) == 0
                assert actions == ["pause", "step", "resume", "reset", "restart"]
                output = "".join(log)
                assert "Connected on namespace: /waypoint_nav" in output
                assert "process has died" not in output
        finally:
            try:
                stop_simulator(native)
            finally:
                native_log.seek(0)
                print(native_log.read(), end="")
