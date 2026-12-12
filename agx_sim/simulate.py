"""Load the BlueROV2 Heavy tank and run it in native AGX."""

import argparse
from pathlib import Path

import agx
import agxModel
import agxRender
import agxSDK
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

    controller = agxModel.WindAndWaterController()
    if not controller.addWater(water):
        raise RuntimeError("AGX could not register the OpenPLX water volume")
    simulation.add(controller)
    controller.setEnableCenterOfBuoyancy(vehicle, True)
    return vehicle, water, controller


def view(simulation, viewer_args):
    # The OpenPLX mapper transfers authored alpha but leaves these visuals opaque.
    for geometry in simulation.getGeometries():
        if ".tank." in geometry.getName() or ".water." in geometry.getName():
            handle = agxRender.findVisual(geometry)
            if handle.isValid() and agxRender.getAlpha(handle) < 1.0:
                agxRender.setBlendMode(handle, agxRender.BlendMode.ALPHA)

    app = agxRender.Application()
    app.setWindowSize(960, 540)
    if not app.parseArgumentList(["pinchy-agx", *viewer_args]):
        raise RuntimeError("agxRender could not parse the viewer arguments")
    app.options().simulation = simulation
    camera = agxRender.getCameraData()
    camera.eye = agx.Vec3(6.0, -1.7, 3.8)
    camera.center = agx.Vec3(4.5, 0.0, 1.6)
    camera.up = agx.Vec3(0.0, 0.0, 1.0)
    agxRender.applyCameraData(camera)
    if not app.run():
        raise RuntimeError("agxRender could not run the tank scene")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, help="Step physics without opening a window")
    args, viewer_args = parser.parse_known_args()
    if args.steps is not None and (args.steps < 1 or viewer_args):
        parser.error("--steps requires a positive count and accepts no viewer options")

    version = agx.agxGetVersion()
    if not version.startswith("AGX-2.50."):
        raise RuntimeError(f"AGX Dynamics 2.50 is required, found {version}")
    print(f"{version}, OpenPLX {openplx.getOpenPlxCoreVersion()}", flush=True)
    agx_init = agx.AutoInit()
    simulation = agxSDK.Simulation()
    try:
        vehicle, _, _ = load_tank(simulation)
        if args.steps is None:
            view(simulation, viewer_args)
        else:
            for _ in range(args.steps):
                simulation.stepForward()
            print(f"t={simulation.getTimeStamp():.3f} s, vehicle={vehicle.getPosition()}")
    finally:
        simulation.cleanup()
        del simulation, agx_init


if __name__ == "__main__":
    main()
