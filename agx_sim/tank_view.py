"""agxRender materials, lighting and viewer controls for the Pinchy basin."""

import logging
import os
from pathlib import Path

import agx
import agxRender
import agxSDK


LOG = logging.getLogger(__name__)
RIPPLE_NORMAL = Path(__file__).resolve().parent / "models" / "water_ripple_normal.png"
# The CAD export groups all four reflectors and all four covers by material.
LAMP_REFLECTORS = "vehicle.visual.BROV2-HEAVY-45_017_BROV2-HEAVY-45_018_Mesh"
LAMP_COVERS = "vehicle.visual.BROV2-HEAVY-45_020_BROV2-HEAVY-45_021_Mesh"
VIEW_PRESETS = (
    # Eye, look-at point and vertical field of view.
    ((0.15, -1.28, 1.72), (8.35, 0.15, 1.38), 52.0),
    ((0.85, -1.85, 5.1), (5.3, 0.0, 1.47), 56.0),
    ((10.39, 0.46, 1.76), (4.50, 0.0, 2.08), 45.0),
    ((-8.0, -13.0, 8.5), (4.8, 0.0, 2.4), 55.0),
)


def visual_geometry(simulation, scene, path):
    geometry = simulation.getGeometry(scene.getObject(path).getName())
    if geometry is None:
        raise RuntimeError(f"OpenPLX did not map the visual geometry {path}")
    handle = agxRender.findVisual(geometry)
    if not handle.isValid():
        raise RuntimeError(f"agxRender could not find the visual for {path}")
    return geometry, handle


def configure_materials(simulation, scene):
    _, floor = visual_geometry(simulation, scene, "tank.gravel_bed")
    resources = Path(os.environ["AGX_DATA_DIR"]) / "resources"
    gravel = agxRender.Material.fromFile(str(resources / "gravel_ground_01_1k.zip"), "Basin gravel")
    if gravel:
        # The mesh UVs span the interior. Tile at approximately 0.73 m.
        gravel.setTextureScale(12.0, 6.55)
        synthesis = agxRender.TextureSynthesisOptions()
        synthesis.tiles = 2
        synthesis.maxSize = 2048
        gravel.makeNonRepeating(synthesis)
        gravel.setRoughness(0.86)
        agxRender.applyMaterial(floor, gravel)
    else:
        LOG.warning("Gravel texture unavailable. Check AGX resources and AGXRENDER_CACHE_DIR.")

    for side in ("port", "starboard"):
        _, pane = visual_geometry(simulation, scene, f"tank.{side}_pane")
        # The OpenPLX mapper transfers alpha but leaves the blend mode opaque.
        agxRender.applyGlassMaterial(pane, agxRender.getBaseColor(pane))
        agxRender.setTransmission(pane, 0.0)
        agxRender.setAlpha(pane, 0.09)
        agxRender.setRoughness(pane, 0.18)
        agxRender.setCastShadow(pane, False)

    for path in ("exterior.roof_glass", "exterior.office_glass"):
        _, glass = visual_geometry(simulation, scene, path)
        alpha = agxRender.getAlpha(glass)
        agxRender.applyGlassMaterial(glass, agxRender.getBaseColor(glass))
        agxRender.setTransmission(glass, 0.0)
        agxRender.setAlpha(glass, alpha)
        agxRender.setRoughness(glass, 0.18)
        agxRender.setCastShadow(glass, False)

    _, water = visual_geometry(simulation, scene, "water.surface")
    if not agxRender.setNormalTexturePath(water, str(RIPPLE_NORMAL)):
        raise RuntimeError(f"agxRender could not load {RIPPLE_NORMAL}")
    agxRender.setTextureScale(water, 5.0, 2.7)
    agxRender.setBlendMode(water, agxRender.BlendMode.ALPHA)
    agxRender.setCastShadow(water, False)
    # Alpha blending lets the roof and sky show through the water.
    agxRender.setTransmission(water, 0.0)


def create_spot(position, direction, color, intensity, distance, inner, outer):
    axis = agx.Vec3f(*direction)
    axis.normalize()
    light = agxRender.createSpotLight(
        agx.Vec3f(*position), axis, agx.Vec4f(*color, 1.0), intensity, distance, inner, outer,
    )
    if not light.isValid():
        raise RuntimeError(f"agxRender could not create the spotlight at {position}")
    return light


def configure_lighting():
    agxRender.setEnableShadows(True)
    agxRender.setShadowMethod(agxRender.ShadowMethod.SHADOW_MAPS)
    agxRender.setShadowMapResolution(1024)
    agxRender.setEnableEyeAdaption(False)
    agxRender.setExposure(1.0)
    agxRender.setEnableBloom(True)
    agxRender.setBloomThreshold(1.4)
    agxRender.setEnableSSR(False)

    atmosphere = agxRender.AtmosphereSettings()
    atmosphere.realisticSky = True
    atmosphere.highQuality = True
    atmosphere.ambientColor = agx.Vec3f(0.052, 0.071, 0.080)
    agxRender.setAtmosphereSettings(atmosphere)
    agxRender.resetBackground()

    # Convert Unity's light-ray direction to an AGX vector pointing at the sun.
    sunlight = agx.Vec3f(-0.6235, 0.3570, 0.6956)
    sunlight.normalize()
    sun = agxRender.getDefaultSunLight()
    if not sun.isValid():
        raise RuntimeError("agxRender could not find the daylight sun")
    agxRender.setLightDirection(sun, sunlight)
    agxRender.setLightColor(sun, agx.Vec4f(1.0, 0.957, 0.839, 1.0))
    agxRender.setLightIntensity(sun, 3.0)

    fog = agxRender.FogSettings()
    fog.enabled = True
    fog.startDistance = 1.25
    fog.density = 0.040
    fog.heightEnabled = True
    fog.heightStart = 1.55
    fog.heightEnd = 2.68
    agxRender.setFogSettings(fog)

    cool = (0.82, 0.93, 1.0)
    warm = (1.0, 0.92, 0.75)
    for x, y in ((2.5, 0.65), (6.6, -0.75)):
        create_spot((x, y, 3.27), (0.17, -0.22 * y, -1), cool, 6.5, 6.0, 0.33, 0.79)

    # Keep each source on the room side so the window frames shape the spill.
    for y in (-0.99, 0.99):
        create_spot((9.37, y, 1.95), (-1, -0.19 * y, -0.44), warm, 8.0, 5.8, 0.22, 0.64)


class RoverLamps(agxSDK.StepEventListener):
    def __init__(self, simulation, vehicle, scene, enabled):
        super().__init__(agxSDK.StepEventListener.POST_STEP)
        self.vehicle = vehicle
        _, self.reflectors = visual_geometry(simulation, scene, LAMP_REFLECTORS)
        _, covers = visual_geometry(simulation, scene, LAMP_COVERS)
        agxRender.setBlendMode(covers, agxRender.BlendMode.ALPHA)
        agxRender.setCastShadow(covers, False)

        self.lamps = []
        for name in ("upper_port", "upper_starboard", "lower_port", "lower_starboard"):
            mount = scene.getObject(f"vehicle.lamp_{name}")
            center = agx.Vec3(*(mount.getNumber(f"position.{axis}") for axis in "xyz"))
            axis = agx.Vec3(*(mount.getNumber(f"main_axis.{axis}") for axis in "xyz")).normal()
            origin = center + 0.008 * axis
            position, direction = self.beam_pose(origin, axis)
            light = create_spot(
                position, direction, (0.83, 0.94, 1.0), 0.0, 6.0, 0.23, 0.52,
            )
            self.lamps.append((origin, axis, light))
        self.set_enabled(enabled)

    def beam_pose(self, origin, axis):
        frame = self.vehicle.getFrame()
        return frame.transformPointToWorld(origin), frame.transformVectorToWorld(axis)

    def set_enabled(self, enabled):
        self.enabled = enabled
        emission = agx.Vec4f(0.83, 0.94, 1.0, 3.0) if enabled else agx.Vec4f()
        agxRender.setEmissiveColor(self.reflectors, emission)
        for _, _, light in self.lamps:
            agxRender.setLightIntensity(light, 7.5 if enabled else 0.0)

    def post(self, _timestamp):
        for origin, axis, light in self.lamps:
            position, direction = self.beam_pose(origin, axis)
            agxRender.setLightPosition(light, agx.Vec3f(*position))
            agxRender.setLightDirection(light, agx.Vec3f(*direction))


class TankViewerControls(agxSDK.GuiEventListener):
    def __init__(self, lamps):
        super().__init__(agxSDK.GuiEventListener.KEYBOARD)
        self.lamps = lamps
        self.view_index = 0
        self.held_keys = set()
        self.apply_view()

    def apply_view(self):
        camera = agxRender.getCameraData()
        eye, center, field_of_view = VIEW_PRESETS[self.view_index]
        camera.eye = agx.Vec3(*eye)
        camera.center = agx.Vec3(*center)
        camera.fieldOfView = field_of_view
        camera.up = agx.Vec3(0.0, 0.0, 1.0)
        camera.nearClippingPlane = 0.035
        camera.farClippingPlane = 65.0
        agxRender.applyCameraData(camera)

    def keyboard(self, key, modifier, _x, _y, keydown):
        if key not in (ord("l"), ord("v")):
            return False
        if not keydown:
            self.held_keys.discard(key)
            return False
        if modifier & (self.MODKEY_SHIFT | self.MODKEY_CTRL | self.MODKEY_ALT):
            return False
        if key not in self.held_keys:
            self.held_keys.add(key)
            if key == ord("l"):
                self.lamps.set_enabled(not self.lamps.enabled)
            else:
                self.view_index = (self.view_index + 1) % len(VIEW_PRESETS)
                self.apply_view()
        return True
