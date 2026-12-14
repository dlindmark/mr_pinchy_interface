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


MODEL = Path(__file__).resolve().parent / "models" / "Scene.openplx"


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
    return vehicle


class TankSceneLoader(agxRender.SceneLoader):
    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.simulation = None

    def loadFile(self, _filename, _scene_index):
        if self.simulation is not None:
            self.simulation.cleanup()
        self.simulation = agxSDK.Simulation()
        build_scene(self.simulation, self.ros)
        # The OpenPLX mapper transfers authored alpha but leaves these visuals opaque.
        for geometry in self.simulation.getGeometries():
            if ".tank." in geometry.getName() or ".water." in geometry.getName():
                handle = agxRender.findVisual(geometry)
                if handle.isValid() and agxRender.getAlpha(handle) < 1.0:
                    agxRender.setBlendMode(handle, agxRender.BlendMode.ALPHA)
        camera = agxRender.getCameraData()
        camera.eye = agx.Vec3(6.0, -6.0, 4.9)
        camera.center = agx.Vec3(3.15, 0.0, 1.6)
        camera.up = agx.Vec3(0.0, 0.0, 1.0)
        agxRender.applyCameraData(camera)
        return self.simulation


def view(viewer_args, ros):
    loader = TankSceneLoader(ros)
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
    args, viewer_args = parser.parse_known_args()
    if args.steps is not None and (args.steps < 1 or viewer_args):
        parser.error("--steps requires a positive count and accepts no viewer options")

    version = agx.agxGetVersion()
    if not version.startswith("AGX-2.50."):
        raise RuntimeError(f"AGX Dynamics 2.50 is required, found {version}")
    print(f"{version}, OpenPLX {openplx.getOpenPlxCoreVersion()}", flush=True)
    agx_init = agx.AutoInit()
    if args.steps is None:
        view(viewer_args, args.ros)
        return

    simulation = agxSDK.Simulation()
    try:
        vehicle = build_scene(simulation, args.ros)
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
