"""Verify the OpenPLX tether through the native Wire solver."""

import agx
import agxModel
import agxWire
import pytest


@pytest.fixture
def tether(tank):
    simulation, _, _, _, result = tank
    object_name = result.scene().getObject("tether").getName()
    wire = agxWire.Wire.find(simulation, object_name)
    assert wire is not None
    return wire


def test_wire_route_and_native_buoyancy(tank, tether):
    simulation, vehicle, water, hydro, result = tank
    first, last = tether.getFirstNode(), tether.getLastNode()
    assert first.getRigidBody().getName() == result.scene().getObject("tank").getName()
    assert last.getRigidBody().getName() == vehicle.getName()
    assert tuple(first.getWorldPosition()) == pytest.approx((0.24, 0.0, 3.12))
    assert tuple(last.getWorldPosition()) == pytest.approx((4.319, -0.007, 1.697))
    separation = (last.getWorldPosition() - first.getWorldPosition()).length()
    assert tether.getRestLength() == pytest.approx(6.292, abs=0.005)
    assert tether.getRestLength() - separation == pytest.approx(1.97, abs=0.02)
    assert tether.getRadius() == pytest.approx(0.0038)
    assert tether.getMass() == pytest.approx(0.300, abs=0.002)
    material = tether.getMaterial()
    assert material.getBulkMaterial().getDensity() == pytest.approx(1050.0)
    wire_material = material.getWireMaterial()
    assert wire_material.getYoungsModulusStretch() == pytest.approx(2e8)
    assert wire_material.getYoungsModulusBend() == pytest.approx(3e7)
    assert wire_material.getAttenuationStretch() == pytest.approx(3)
    assert wire_material.getAttenuationBend() == pytest.approx(6)

    simulation.stepForward()
    wet_buoyancy = hydro.getForceComponent(tether, agxModel.WindAndWaterForceType_BUOYANCY).z()
    assert 2.4 < wet_buoyancy < 2.7
    assert abs(tether.getTension(last).getRaw()) < 0.5
    tether.setEnableCollisions(water, False)  # SDK switch for this wire's water participation
    simulation.stepForward()
    dry_buoyancy = hydro.getForceComponent(tether, agxModel.WindAndWaterForceType_BUOYANCY).z()
    assert dry_buoyancy == pytest.approx(0.0)
    print(f"Tether rest length {tether.getRestLength():.3f} m, "
          f"slack {tether.getRestLength() - separation:.3f} m, buoyancy {wet_buoyancy:.3f} N")


@pytest.mark.parametrize("connected", [True, False], ids=["connected", "detached"])
def test_surge_under_equal_force(tank, tether, connected):
    simulation, vehicle, _, hydro, _ = tank
    start = vehicle.getPosition().x()
    if not connected:
        assert simulation.remove(tether)

    drag_x = 0.0
    for step in range(round(6 / simulation.getTimeStep())):
        vehicle.addForce(agx.Vec3(35.0, 0.0, 0.0))
        simulation.stepForward()
        if connected and step % 15 == 0:
            drag = hydro.getForceComponent(tether, agxModel.WindAndWaterForceType_PRESSURE_DRAG)
            drag_x = min(drag_x, drag.x())

    surge = vehicle.getPosition().x() - start
    if connected:
        tension = tether.getTension(tether.getLastNode()).getRaw()
        assert 25 < tension < 50
        assert drag_x < -0.1
        assert 1.9 < surge < 2.45
        print(f"Connected surge {surge:.3f} m, endpoint tension {tension:.2f} N, "
              f"peak sampled opposing pressure drag {-drag_x:.2f} N")
    else:
        assert 2.9 < surge < 3.5
        print(f"Detached surge {surge:.3f} m under the same 35 N load")


@pytest.mark.parametrize("contact", [True, False], ids=["enabled", "disabled"])
def test_wire_contacts_tank_floor(tank, tether, contact):
    simulation, vehicle, _, _, result = tank
    floor = simulation.getGeometry(result.scene().getObject("tank.floor").getName())
    tether.setEnableCollisions(floor, contact)
    vehicle.setMotionControl(agx.RigidBody.KINEMATICS)
    vehicle.setVelocity(0, 0, -0.13)
    peak_normal_force = 0.0
    for _ in range(500):
        simulation.stepForward()
        normal_force = sum(
            point.getNormalForceMagnitude()
            for pair in simulation.getSpace().getGeometryContacts()
            if any(pair.geometry(side).getName() == floor.getName() for side in (0, 1))
            for point in pair.points()
        )
        peak_normal_force = max(peak_normal_force, normal_force)

    assert vehicle.getPosition().z() > 0.5  # Only the wire reaches the floor.
    node_heights = []
    node = tether.getRenderBeginIterator()
    end = tether.getRenderEndIterator()
    while node != end:
        node_heights.append(node.get().getWorldPosition().z())
        node.inc()
    lowest = min(node_heights)
    if contact:
        assert lowest == pytest.approx(0.1038, abs=0.008)
        assert 0.005 < peak_normal_force < 1.0
    else:
        assert lowest < 0.07
        assert peak_normal_force == 0.0
    print(f"Floor contact {contact}: lowest cable point {lowest:.3f} m, "
          f"peak normal load {peak_normal_force:.3f} N")
