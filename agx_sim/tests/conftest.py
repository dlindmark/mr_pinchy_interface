import agx
import agxSDK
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


def pytest_addoption(parser):
    parser.addoption(
        "--dds",
        action="store_true",
        help="Run the DDS integration test using the local Humble Docker image.",
    )
