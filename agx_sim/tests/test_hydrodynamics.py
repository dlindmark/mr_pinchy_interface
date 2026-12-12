"""Exercise the authored BlueROV2 Heavy tank with native AGX diagnostics."""

import math
from itertools import combinations

import agx
import agxCollide
import agxModel
import agxSDK
import pytest

from simulate import load_tank


@pytest.fixture(scope="module")
def agx_runtime():
    return agx.AutoInit()


@pytest.fixture
def tank(agx_runtime):
    simulation = agxSDK.Simulation()
    try:
        body, water, hydro = load_tank(simulation)
        yield simulation, body, water, hydro
    finally:
        simulation.cleanup()


def advance(simulation, seconds):
    for _ in range(round(seconds / simulation.getTimeStep())):
        simulation.stepForward()


def place(body, position, *, roll=0.0, surge=0.0):
    body.setPosition(position)
    body.setRotation(agx.Quat(roll, agx.Vec3(1, 0, 0)))
    body.setAngularVelocity(agx.Vec3())
    body.setVelocity(agx.Vec3(surge, 0, 0))


def max_penetration(left, right):
    contacts = agxCollide.GeometryCollider.calculateContacts(left, right)
    return max((point.getDepth() for point in contacts.points()), default=0.0)


def check_shape_overlap(geometries):
    # Use unattached copies so the collider tests pairs from the same body.
    # Each authored physical geometry has one shape with a known world transform.
    copies = []
    for geometry in geometries:
        shape = geometry.getShape()
        copy = agxCollide.Geometry(shape.clone())
        copy.setTransform(shape.getTransform())
        copy.setName(geometry.getName().rsplit(".", 1)[-1])
        copies.append(copy)
    probe_shape = copies[0].getShape()
    probe = agxCollide.Geometry(probe_shape.clone())
    probe.setTransform(copies[0].getTransform())
    assert max_penetration(probe, copies[0]) > 0.001, "Overlap probe must detect identical boxes"
    for left, right in combinations(copies, 2):
        depth = max_penetration(left, right)
        assert depth < 0.00005, f"{left.getName()} and {right.getName()} intersect by {depth:g} m"


def test_vehicle_geometry(tank):
    _, body, _, _ = tank
    physical = [geometry for geometry in body.getGeometries() if geometry.getEnableCollisions()]
    visual = [geometry for geometry in body.getGeometries() if not geometry.getEnableCollisions()]
    assert len(physical) == 25
    assert visual
    check_shape_overlap(physical)


def test_full_displacement_and_buoyancy(tank):
    simulation, body, water, hydro = tank
    start = body.getPosition()
    density = water.getMaterial().getBulkMaterial().getDensity()
    gravity = simulation.getUniformGravity()
    mass = body.getMassProperties().getMass()
    nominal_volume = sum(
        geometry.getShape().getVolume()
        for geometry in body.getGeometries()
        if geometry.getEnableCollisions()
    )
    submerged = hydro.calculateDynamicsData(water, body, gravity, simulation.getSpace())
    assert submerged.hasCenterOfBuoyancy()
    volume = submerged.getSubmergedVolume()
    buoyancy = submerged.getForceComponent(agxModel.WindAndWaterForceType_BUOYANCY)
    cm = body.getCmPosition() - start
    cb = submerged.getCenterOfBuoyancy() - start
    print(f"Full displacement {volume * 1000:.3f} L (shape sum {nominal_volume * 1000:.3f} L)")
    print(f"CoM {cm} m, CoB {cb} m in body coordinates")
    print(f"Mass {mass:.3f} kg, weight {mass * -gravity.z():.3f} N, buoyancy {buoyancy.z():.3f} N")
    assert 0.0113 < volume < 0.0117
    assert volume == pytest.approx(nominal_volume, rel=0.01)
    assert buoyancy.z() == pytest.approx(density * volume * -gravity.z(), abs=0.1)
    assert cb.z() - cm.z() > 0.015


def test_surface_equilibrium_after_roll(tank):
    simulation, body, water, hydro = tank
    start = body.getPosition()
    surface = water.getPosition().z() + water.getShape().asBox().getHalfExtents().z()
    gravity = simulation.getUniformGravity()
    weight = body.getMassProperties().getMass() * -gravity.z()
    fully_submerged = hydro.calculateDynamicsData(water, body, gravity, simulation.getSpace())
    # Let the vehicle right itself and find its waterline from a rolled, submerged start.
    place(body, agx.Vec3(start.x(), start.y(), surface - 0.24), roll=math.radians(12.0))
    advance(simulation, 30)
    settled_z = body.getPosition().z()
    settled_speed = body.getVelocity().length()
    up_z = (body.getRotation() * agx.Vec3.Z_AXIS()).z()
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
    floating = hydro.calculateDynamicsData(water, body, gravity, simulation.getSpace())
    afloat_force = floating.getForceComponent(agxModel.WindAndWaterForceType_BUOYANCY).z()
    afloat_volume = floating.getSubmergedVolume()
    print(f"Float z {settled_z:.3f} m, speed {settled_speed:.4f} m/s, tilt {tilt:.2f} deg")
    print(f"Partial displacement {afloat_volume * 1000:.3f} L, buoyancy {afloat_force:.3f} N")
    assert 0.0 < afloat_volume < fully_submerged.getSubmergedVolume() - 0.00005
    assert afloat_force == pytest.approx(weight, abs=0.4)
    assert settled_speed < 0.01
    assert tilt < 5.0


def test_native_surge_drag_against_dry_control(tank):
    simulation, body, _, hydro = tank
    start = body.getPosition()
    place(body, start, surge=0.7)
    advance(simulation, simulation.getTimeStep())
    pressure = hydro.getForceComponent(body, agxModel.WindAndWaterForceType_PRESSURE_DRAG).x()
    viscous = hydro.getForceComponent(body, agxModel.WindAndWaterForceType_VISCOUS_DRAG).x()
    advance(simulation, 0.5 - simulation.getTimeStep())
    wet_speed = body.getVelocity().x()

    simulation.remove(hydro)
    place(body, start, surge=0.7)
    advance(simulation, 0.5)
    dry_speed = body.getVelocity().x()
    print(f"Surge drag pressure {pressure:.3f} N, viscous {viscous:.3f} N")
    print(f"Surge after 0.5 s, water {wet_speed:.3f} m/s, dry {dry_speed:.3f} m/s")
    assert pressure + viscous < -1.0
    assert dry_speed == pytest.approx(0.7, abs=0.02)
    assert 0.0 < wet_speed < dry_speed - 0.08


def test_tank_floor_supports_dry_vehicle(tank):
    simulation, body, _, hydro = tank
    simulation.remove(hydro)
    advance(simulation, 4)
    floor_z = body.getPosition().z()
    print(f"Dry floor contact z {floor_z:.3f} m, speed {body.getVelocity().length():.4f} m/s")
    assert 0.15 < floor_z < 0.28
    assert body.getVelocity().length() < 0.04
