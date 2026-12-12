"""Verify the DDS payloads across the Ubuntu host and Humble container."""

import os
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

import pytest

from dds_smoke import FRAME, PWM, STAMP, TIMEOUT


@pytest.mark.dds
def test_native_agx_and_humble_exchange_dds_payloads(request):
    if not request.config.getoption("--dds"):
        pytest.skip("pass --dds to run against the local Humble Docker image")

    probe = Path(__file__).resolve().parents[1] / "dds_smoke.py"
    domain = os.environ.get("PINCHY_DDS_TEST_DOMAIN", "36")
    image = os.environ.get("PINCHY_ROS_IMAGE", "pinchy-ros:humble-dev")
    container_name = f"pinchy-dds-test-{uuid4().hex[:12]}"
    docker = [
        "docker", "run", "--pull=never", "--rm", "--name", container_name,
        "--network", "host", "--ipc", "host",
        "--user", f"{os.getuid()}:{os.getgid()}",
        "--env", f"ROS_DOMAIN_ID={domain}",
        "--env", "ROS_LOG_DIR=/tmp/pinchy-dds-ros",
        "--env", "RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
        "--volume", f"{probe}:/probe.py:ro",
        image, "/bin/bash", "-c",
        "source /opt/ros/humble/setup.bash && exec python3 /probe.py humble",
    ]

    with subprocess.Popen(
        [sys.executable, str(probe), "native"],
        env={**os.environ, "ROS_DOMAIN_ID": domain},
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    ) as native:
        try:
            humble = subprocess.run(
                docker,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=TIMEOUT + 15,
            )
            # A failed Docker launch cannot exchange a payload with the host.
            if humble.returncode:
                pytest.fail(f"Humble DDS probe exited {humble.returncode}:\n{humble.stdout}")
            native_output, _ = native.communicate(timeout=10)
        except subprocess.TimeoutExpired as error:
            if error.cmd == docker:
                subprocess.run(
                    ["docker", "rm", "-f", container_name],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=10,
                )
            pytest.fail(f"DDS probe timed out: {error.output!r}")
        finally:
            if native.poll() is None:
                native.kill()
                native.communicate()

    assert native.returncode == 0, native_output
    print(native_output, end="")
    print(humble.stdout, end="")
    assert f"AGX received ordered PWM {PWM}" in native_output
    expected_pose = (*STAMP, FRAME, 2.5, 1.0, 0.125)
    assert f"Humble received AGX pose fields {expected_pose}" in humble.stdout
