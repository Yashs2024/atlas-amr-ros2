"""Automated URDF validation tests for the Atlas AMR description.

Expands the xacro source, then verifies: positive masses, valid (positive-
definite) inertias with the wheel spin orientation, ground contact of wheels
and caster, wheel joint axes (0 1 0), frame hierarchy, and a composite centre
of mass near x = -0.039 m. These are mandatory checks (Claude Major #3).
"""

import math
import subprocess
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import get_package_share_directory


def _parse_xyz(value):
    if value is None:
        return (0.0, 0.0, 0.0)
    parts = value.split()
    return (float(parts[0]), float(parts[1]), float(parts[2]))


@pytest.fixture(scope="module")
def urdf_root():
    share = get_package_share_directory("amr_description")
    xacro_path = f"{share}/urdf/amr.urdf.xacro"
    proc = subprocess.run(
        ["xacro", xacro_path],
        capture_output=True,
        text=True,
        check=True,
    )
    return ET.fromstring(proc.stdout)


@pytest.fixture(scope="module")
def gazebo_urdf_root():
    share = get_package_share_directory("amr_description")
    xacro_path = f"{share}/urdf/amr.urdf.xacro"
    proc = subprocess.run(
        ["xacro", xacro_path, "gazebo:=true"],
        capture_output=True,
        text=True,
        check=True,
    )
    return ET.fromstring(proc.stdout)


def _links(root):
    return {link.get("name"): link for link in root.findall("link")}


def _joints(root):
    return list(root.findall("joint"))


def _link_mass(link):
    inertial = link.find("inertial")
    if inertial is None:
        return 0.0
    mass = inertial.find("mass")
    if mass is None:
        return 0.0
    return float(mass.get("value"))


def _link_inertial_origin(link):
    inertial = link.find("inertial")
    if inertial is None:
        return (0.0, 0.0, 0.0)
    origin = inertial.find("origin")
    return _parse_xyz(origin.get("xyz") if origin is not None else None)


def _build_tree(root):
    """Return children map and per-child joint xyz offsets (joint rpy all 0)."""
    children = {}
    offsets = {}
    for joint in _joints(root):
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        children.setdefault(parent, []).append(child)
        origin = joint.find("origin")
        assert _parse_xyz(origin.get("rpy")) == (0, 0, 0), child
        offsets[child] = _parse_xyz(origin.get("xyz"))
    return children, offsets


def _composite_com(root, base="base_link"):
    """Weighted COM in base frame; assumes all joint rpy are 0 (pure translation)."""
    children, offsets = _build_tree(root)
    pos = {base: (0.0, 0.0, 0.0)}
    queue = [base]
    while queue:
        parent = queue.pop(0)
        for child in children.get(parent, []):
            px, py, pz = pos[parent]
            ox, oy, oz = offsets[child]
            pos[child] = (px + ox, py + oy, pz + oz)
            queue.append(child)
    total = 0.0
    com = [0.0, 0.0, 0.0]
    for name, link in _links(root).items():
        mass = _link_mass(link)
        if mass <= 0.0:
            continue
        ox, oy, oz = _link_inertial_origin(link)
        px, py, pz = pos[name]
        com[0] += mass * (px + ox)
        com[1] += mass * (py + oy)
        com[2] += mass * (pz + oz)
        total += mass
    if total == 0.0:
        return (0.0, 0.0, 0.0, 0.0)
    return (com[0] / total, com[1] / total, com[2] / total, total)


def _link_lowest_z(root, link_name, pos):
    """Lowest collision z of a link in the base frame (identity link orientation)."""
    link = _links(root)[link_name]
    best = float("inf")
    for coll in link.findall("collision"):
        geom = coll.find("geometry")
        if geom is None:
            continue
        origin = coll.find("origin")
        ox, oy, oz = _parse_xyz(origin.get("xyz") if origin is not None else None)
        rpy = origin.get("rpy", "0 0 0") if origin is not None else "0 0 0"
        rx, ry, rz = (float(x) for x in rpy.split())
        cyl = geom.find("cylinder")
        sph = geom.find("sphere")
        box = geom.find("box")
        if cyl is not None:
            radius = float(cyl.get("radius"))
            length = float(cyl.get("length"))
            # Wheel collision is rotated rpy=-pi/2 about X -> cylinder axis along Y,
            # so its z-extent is +/-radius. A normal axis-Z cylinder has extent
            # +/-length/2 along z.
            if abs(rx + math.pi / 2) < 1e-3 or abs(rx - math.pi / 2) < 1e-3:
                min_z = oz - radius
            else:
                min_z = oz - length / 2.0
        elif sph is not None:
            min_z = oz - float(sph.get("radius"))
        elif box is not None:
            # box size is (x, y, z); z extent is half height
            min_z = oz - float(box.get("size").split()[2]) / 2.0
        else:
            continue
        best = min(best, min_z)
    return pos[link_name][2] + best


def test_positive_masses(urdf_root):
    """Every link except the massless base_link must have mass > 0."""
    links = _links(urdf_root)
    assert "base_link" in links
    assert _link_mass(links["base_link"]) == 0.0, "base_link must be massless"
    for name, link in links.items():
        if name == "base_link":
            continue
        assert _link_mass(link) > 0.0, f"{name} must have positive mass"


def test_valid_inertias_and_wheel_orientation(urdf_root):
    """Inertias must be positive-definite (diagonal) and wheels must spin about Y."""
    for name, link in _links(urdf_root).items():
        inertial = link.find("inertial")
        if inertial is None:
            continue
        inertia = inertial.find("inertia")
        ixx = float(inertia.get("ixx"))
        iyy = float(inertia.get("iyy"))
        izz = float(inertia.get("izz"))
        assert ixx > 0 and iyy > 0 and izz > 0, f"{name} inertias must be positive"
        # Triangle inequalities (positive-definite diagonal)
        assert ixx + iyy > izz, f"{name}: ixx+iyy > izz"
        assert ixx + izz > iyy, f"{name}: ixx+izz > iyy"
        assert iyy + izz > ixx, f"{name}: iyy+izz > ixx"
        # Off-diagonals zero (diagonal tensor)
        for attr in ("ixy", "ixz", "iyz"):
            assert float(inertia.get(attr)) == 0.0, f"{name}: {attr} must be 0"
    # Wheel spin orientation: iyy (spin) is the largest wheel inertia.
    for wheel in ("left_wheel_link", "right_wheel_link"):
        inertial = _links(urdf_root)[wheel].find("inertial")
        assert _parse_xyz(inertial.find("origin").get("rpy")) == (0, 0, 0), wheel
        inertia = inertial.find("inertia")
        ixx = float(inertia.get("ixx"))
        iyy = float(inertia.get("iyy"))
        izz = float(inertia.get("izz"))
        assert iyy > ixx and iyy > izz, (
            f"{wheel}: spin inertia iyy must be largest (got ixx={ixx}, "
            f"iyy={iyy}, izz={izz})"
        )
        assert iyy == pytest.approx(0.0004375, rel=1e-9)
        assert ixx == pytest.approx(0.0002545, rel=1e-9)
        assert izz == pytest.approx(0.0002545, rel=1e-9)


def test_visual_and_collision_geometry(urdf_root):
    """Each visual primitive must have the same shape and pose for collisions."""
    for name, link in _links(urdf_root).items():
        if name == "base_link":
            continue
        visuals = link.findall("visual")
        collisions = link.findall("collision")
        assert visuals and len(visuals) == len(collisions), name
        for visual, collision in zip(visuals, collisions):
            assert visual.find("origin").attrib == collision.find("origin").attrib, name
            shape = visual.find("geometry")[0]
            collider = collision.find("geometry")[0]
            assert (shape.tag, shape.attrib) == (collider.tag, collider.attrib), name


def test_ground_contact(urdf_root):
    """Drive wheels and rear caster must touch the ground (z=0)."""
    children, offsets = _build_tree(urdf_root)
    pos = {"base_link": (0.0, 0.0, 0.0)}
    queue = ["base_link"]
    while queue:
        parent = queue.pop(0)
        for child in children.get(parent, []):
            px, py, pz = pos[parent]
            ox, oy, oz = offsets[child]
            pos[child] = (px + ox, py + oy, pz + oz)
            queue.append(child)

    wheel_links = ("left_wheel_link", "right_wheel_link")
    for wheel in wheel_links:
        lowest = _link_lowest_z(urdf_root, wheel, pos)
        assert lowest == pytest.approx(0.0, abs=1e-9), (
            f"{wheel} must touch ground (z=0), got {lowest}"
        )
    caster_lowest = _link_lowest_z(urdf_root, "caster_link", pos)
    assert caster_lowest == pytest.approx(0.0, abs=1e-9), (
        f"caster_link must touch ground (z=0), got {caster_lowest}"
    )
    # Chassis bottom is ground clearance 0.03 (clears, does not touch).
    chassis_lowest = _link_lowest_z(urdf_root, "chassis_link", pos)
    assert chassis_lowest == pytest.approx(0.03, abs=1e-9), (
        f"chassis_link bottom must be 0.03 m clearance, got {chassis_lowest}"
    )


def test_wheel_joint_axes(urdf_root):
    """Both wheel joints must be continuous with axis 0 1 0 and no mirroring."""
    joints = {j.find("child").get("link"): j for j in _joints(urdf_root)}
    for wheel, y in (("left_wheel_link", 0.17), ("right_wheel_link", -0.17)):
        joint = joints[wheel]
        assert joint.get("type") == "continuous"
        assert _parse_xyz(joint.find("axis").get("xyz")) == (0, 1, 0)
        assert _parse_xyz(joint.find("origin").get("xyz")) == pytest.approx((0, y, 0.05))
        collision = _links(urdf_root)[wheel].find("collision")
        assert _parse_xyz(collision.find("origin").get("xyz")) == (0, 0, 0)
        assert _parse_xyz(collision.find("origin").get("rpy")) == pytest.approx(
            (-math.pi / 2, 0, 0), abs=1e-6
        )
        cylinder = collision.find("geometry/cylinder")
        assert float(cylinder.get("radius")) == pytest.approx(0.05)
        assert float(cylinder.get("length")) == pytest.approx(0.035)


def test_gazebo_wheel_collision_width(urdf_root, gazebo_urdf_root):
    """Default keeps visual/collision matched; Gazebo uses the approved 4 mm approximation."""
    for wheel in ("left_wheel_link", "right_wheel_link"):
        default_visual = _links(urdf_root)[wheel].find("visual/geometry/cylinder")
        default_collision = _links(urdf_root)[wheel].find("collision/geometry/cylinder")
        assert float(default_visual.get("length")) == pytest.approx(0.035)
        assert float(default_collision.get("length")) == pytest.approx(0.035)

        gazebo_visual = _links(gazebo_urdf_root)[wheel].find("visual/geometry/cylinder")
        gazebo_collision = _links(gazebo_urdf_root)[wheel].find("collision/geometry/cylinder")
        assert float(gazebo_visual.get("length")) == pytest.approx(0.035)
        assert float(gazebo_collision.get("length")) == pytest.approx(0.004)
        assert float(gazebo_collision.get("radius")) == pytest.approx(0.05)

        visual_origin = _links(gazebo_urdf_root)[wheel].find("visual/origin")
        collision_origin = _links(gazebo_urdf_root)[wheel].find("collision/origin")
        assert visual_origin.attrib == collision_origin.attrib


def test_frame_hierarchy(urdf_root):
    """base_link is root; expected children exist; no cycles; laser attaches to base."""
    parents = {}
    for joint in _joints(urdf_root):
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        assert child not in parents, f"cycle or multiple parents at {child}"
        parents[child] = parent

    assert "base_link" not in parents, "base_link must be the root"
    expected = {
        "chassis_link",
        "left_wheel_link",
        "right_wheel_link",
        "caster_link",
        "laser_link",
    }
    assert set(_links(urdf_root)) == expected | {"base_link"}
    assert parents == {child: "base_link" for child in expected}
    # No pedestal_link: pedestal is merged into chassis_link.
    assert "pedestal_link" not in _links(urdf_root), "pedestal must be part of chassis_link"
    # laser_link fixed to base_link at z=0.22
    laser_joint = next(j for j in _joints(urdf_root) if j.find("child").get("link") == "laser_link")
    assert laser_joint.get("type") == "fixed"
    assert _parse_xyz(laser_joint.find("origin").get("xyz")) == pytest.approx((0, 0, 0.22))


def test_chassis_mass_and_com_bias(urdf_root):
    """Chassis is 4 kg with CoM bias x=-0.045 (approximation)."""
    chassis = _links(urdf_root)["chassis_link"]
    inertial = chassis.find("inertial")
    assert float(inertial.find("mass").get("value")) == pytest.approx(4.0)
    origin = inertial.find("origin")
    assert _parse_xyz(origin.get("xyz")) == pytest.approx((-0.045, 0, 0.09))


def test_composite_mass_and_com(urdf_root):
    """Total mass 5.00 kg; composite CoM near x=-0.039 and within [-0.145, 0]."""
    com_x, com_y, com_z, total = _composite_com(urdf_root)
    assert total == pytest.approx(5.00, abs=1e-9)
    assert com_x == pytest.approx(-0.0389, abs=0.005), (
        f"composite CoM x should be near -0.039, got {com_x}"
    )
    assert -0.145 <= com_x <= 0.0, "composite CoM must lie within footprint"
    assert com_y == pytest.approx(0.0, abs=1e-9)
    assert com_z == pytest.approx(0.0881, abs=1e-9)


def test_gazebo_lidar_sensor(urdf_root, gazebo_urdf_root):
    """Default stays sensor-free; Gazebo attaches 360-deg 10 Hz gpu_lidar to laser_link."""
    assert urdf_root.findall(".//sensor") == []

    laser_gz = [
        g for g in gazebo_urdf_root.findall("gazebo")
        if g.get("reference") == "laser_link"
    ]
    assert len(laser_gz) == 1
    sensor = laser_gz[0].find("sensor")
    assert sensor is not None
    assert sensor.get("type") == "gpu_lidar"
    assert sensor.findtext("update_rate") == "10"
    assert sensor.findtext("topic") == "/model/atlas/scan"
    assert sensor.findtext("gz_frame_id") == "laser_link"
    horiz = sensor.find("ray/scan/horizontal")
    assert horiz.findtext("samples") == "360"
    assert float(horiz.findtext("min_angle")) == pytest.approx(-3.141593, abs=1e-6)
    assert float(horiz.findtext("max_angle")) == pytest.approx(3.141593, abs=1e-6)
    rng = sensor.find("ray/range")
    assert float(rng.findtext("min")) == pytest.approx(0.12)
    assert float(rng.findtext("max")) == pytest.approx(8.0)
    assert float(rng.findtext("resolution")) == pytest.approx(0.01)
    noise = sensor.find("ray/noise")
    assert noise.findtext("type") == "gaussian"
    assert float(noise.findtext("mean")) == pytest.approx(0.0)
    assert float(noise.findtext("stddev")) == pytest.approx(0.01)
