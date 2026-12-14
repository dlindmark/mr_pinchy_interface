"""Load the BlueROV2 Heavy tank and run it in native AGX."""

import argparse
from pathlib import Path
from time import monotonic, sleep

import agx
import agxModel
import agxRender
import agxSDK
import agxSensor
import agxWire
import openplx
from agxPythonModules.agxRender.openplx import load_openplx

from tank_view import RoverLamps, TankViewerControls, configure_lighting, configure_materials


MODEL = Path(__file__).resolve().parent / "models" / "Scenes" / "KTHTank.openplx"


def load_tank(simulation):
    result = load_openplx(simulation, MODEL)
    scene = result.scene()
    vehicle = simulation.getRigidBody(scene.getObject("vehicle").getName())
    water = simulation.getGeometry(scene.getObject("water.volume").getName())
    if vehicle is None or water is None:
        raise RuntimeError("The OpenPLX scene must provide the vehicle and its water volume")

    # The water volume is a fluid-force domain. Its box must not stop lidar rays.
    agxSensor.Environment.getOrCreate(simulation).remove(water)
    controller = agxModel.WindAndWaterController()
    if not controller.addWater(water):
        raise RuntimeError("AGX could not register the OpenPLX water volume")
    simulation.add(controller)
    controller.setEnableCenterOfBuoyancy(vehicle, True)

    tether_model = scene.getObject("tether")
    tether = agxWire.Wire.find(simulation, tether_model.getName())
    floor = simulation.getGeometry(scene.getObject("tank.floor").getName())
    if tether is None or floor is None:
        raise RuntimeError("The OpenPLX scene must provide the tether and tank floor")
    if not agxWire.WireController.instance().setEnableDynamicWireContacts(floor, True):
        raise RuntimeError("AGX could not enable dynamic tether contact with the tank floor")
    parameters = controller.getOrCreateHydrodynamicsParameters(tether)
    parameters.setCoefficient(
        agxModel.WindAndWaterParameters.PRESSURE_DRAG,
        tether_model.getNumber("pressure_drag_coefficient"),
    )
    agxRender.createVisual(tether, agx.Vec4f(1.0, 0.66, 0.07, 1.0))
    return vehicle, water, controller, result


def build_scene(simulation, ros):
    vehicle, _, _, result = load_tank(simulation)
    if ros:
        from ros_runtime import RosRuntime

        if not simulation.add(RosRuntime(simulation, vehicle, result)):
            raise RuntimeError("AGX could not register the ROS step listener")
    return vehicle, result


class TankSceneLoader(agxRender.SceneLoader):
    def __init__(self, ros, rover_lights=False):
        super().__init__()
        self.ros = ros
        self.rover_lights = rover_lights
        self.simulation = None

    def loadFile(self, _filename, _scene_index):
        if self.simulation is not None:
            self.simulation.cleanup()
        self.simulation = agxSDK.Simulation()
        vehicle, result = build_scene(self.simulation, self.ros)
        scene = result.scene()
        configure_materials(self.simulation, scene)
        configure_lighting()
        lamps = RoverLamps(self.simulation, vehicle, scene, self.rover_lights)
        if not self.simulation.add(lamps) or not self.simulation.add(TankViewerControls(lamps)):
            raise RuntimeError("AGX could not register the tank viewer listeners")
        return self.simulation


def view(viewer_args, ros, rover_lights):
    loader = TankSceneLoader(ros, rover_lights)
    app = agxRender.Application()
    app.setWindowSize(960, 540)
    app.setSceneLoader(loader)
    if not app.parseArgumentList(["pinchy-agx", *viewer_args]):
        raise RuntimeError("agxRender could not parse the viewer arguments")
    app.setSceneFiles(["1"])
    if ros:
        app.setRealTime(True)
    try:
        if not app.run():
            raise RuntimeError("agxRender could not run the tank scene")
    finally:
        if loader.simulation is not None:
            loader.simulation.cleanup()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, help="Step physics without opening a window")
    parser.add_argument("--ros", action="store_true", help="Enable native DDS and real-time stepping")
    parser.add_argument("--rover-lights", action="store_true", help="Start the viewer with the bow lamps on")
    args, viewer_args = parser.parse_known_args()
    if args.steps is not None and (args.steps < 1 or viewer_args or args.rover_lights):
        parser.error("--steps requires a positive count and accepts no viewer options")

    version = agx.agxGetVersion()
    if not version.startswith("AGX-2.50."):
        raise RuntimeError(f"AGX Dynamics 2.50 is required, found {version}")
    print(f"{version}, OpenPLX {openplx.getOpenPlxCoreVersion()}", flush=True)
    agx_init = agx.AutoInit()
    if args.steps is None:
        view(viewer_args, args.ros, args.rover_lights)
        return

    simulation = agxSDK.Simulation()
    try:
        vehicle, _ = build_scene(simulation, args.ros)
        for _ in range(args.steps):
            begin = monotonic()
            simulation.stepForward()
            if args.ros:
                sleep(max(0.0, simulation.getTimeStep() - (monotonic() - begin)))
        print(f"t={simulation.getTimeStamp():.3f} s, vehicle={vehicle.getPosition()}")
    finally:
        simulation.cleanup()
        del simulation, agx_init


if __name__ == "__main__":
    main()
