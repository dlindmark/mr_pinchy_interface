import agx
import agxSDK
import agxWire
import pytest

from simulate import load_tank


@pytest.fixture(scope="session")
def agx_runtime():
    return agx.AutoInit()


@pytest.fixture
def tank(agx_runtime):
    simulation = agxSDK.Simulation()
    try:
        body, water, hydro, result = load_tank(simulation)
        yield simulation, body, water, hydro, result
    finally:
        simulation.cleanup()


@pytest.fixture
def untethered_tank(tank):
    simulation, _, _, _, result = tank
    name = result.scene().getObject("tether").getName()
    assert simulation.remove(agxWire.Wire.find(simulation, name))
    return tank


def pytest_addoption(parser):
    parser.addoption(
        "--dds",
        action="store_true",
        help="Run the DDS integration test using the local Humble Docker image.",
    )
    parser.addoption(
        "--render-sensors",
        action="store_true",
        help="Exercise camera and lidar using the host display and ray-tracing GPU.",
    )
    parser.addoption(
        "--combined",
        action="store_true",
        help="Run the AGX waypoint and lifecycle scenario in the running Rocker container.",
    )
