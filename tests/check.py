"""Run after sourcing setup.bash. No ROS graph or display needed."""

from math import atan2, hypot, pi
import tempfile
import xml.etree.ElementTree as ET
import numpy as np
from tire_cell.geometry import (
    X,
    Y,
    PAD,
    SECTION,
    RADIUS,
    DECK,
    INSIDE,
    WALL,
    JOINTS,
    HANDS,
    SLIDES,
    OPEN, CLOSED, RIM, CARRY_HEIGHT, CARRY_RADIUS,
    PICK,
    DROP,
    CLEAR,
    pose, placement_path,
    flange,
)
from tire_cell.robot import robot_xml, planning
from tire_cell.world import fixtures, generate, scatter

model = ET.fromstring(robot_xml())
simulation = ET.fromstring(robot_xml(with_pivot=True))
hinge = simulation.find("joint[@name='rim_hinge']")
assert hinge.get("type") == "revolute"
assert float(hinge.find("dynamics").get("damping")) > 0
assert float(hinge.find("limit").get("upper")) > pi / 2
assert hinge.find("parent").get("link") == "panda_hand"
assert hinge.find("child").get("link") == "rim_pin"
assert simulation.find("ros2_control/joint[@name='rim_hinge']") is None
np.testing.assert_allclose(np.fromstring(hinge.find("origin").get("xyz"), sep=" "), [0, 0, PAD])
assert 5 * SECTION < WALL < CLEAR - DECK - SECTION
assert INSIDE > 2 * RADIUS
controlled = {j.get("name") for j in model.findall("ros2_control/joint")}
assert controlled == set(JOINTS + SLIDES)
for side, hand, slide in zip((1, -1), HANDS, SLIDES):
    joint = model.find(f"joint[@name='{slide}']")
    assert joint.get("type") == "prismatic"
    assert joint.find("axis").get("xyz") == f"0 {side} 0"
    assert joint.find("child").get("link") == hand
    assert float(joint.find("limit").get("upper")) > OPEN
    initial = model.find(f"ros2_control/joint[@name='{slide}']/state_interface/param")
    assert float(initial.text) == OPEN
    assert joint.find("parent").get("link") == "panda_hand"
    assert model.find(f"link[@name='{hand}']/visual/geometry/mesh") is not None
assert SECTION <= 2 * CLOSED < 2 * OPEN
assert planning()["default_planning_pipeline"] == "ompl"
def tire_center(q):
    frame = flange(q)
    pinch = frame[:3, 3] + PAD * frame[:3, 2]
    # The stock hand is rotated -45 degrees about the flange axis.
    across = (frame[:3, 0] + frame[:3, 1]) / np.sqrt(2)
    return pinch - RIM * across


for angle, y in [(PICK, -Y), (DROP, Y)]:
    upright = pose(angle, CARRY_HEIGHT, CARRY_RADIUS)
    np.testing.assert_allclose(flange(upright)[:3, 3] + (PAD + RIM) * flange(upright)[:3, 2],
        [CARRY_RADIUS * np.cos(angle), CARRY_RADIUS * np.sin(angle), CARRY_HEIGHT - RIM],
        atol=1e-5)
    assert abs(flange(upright)[2, 2] + 1) < 1e-5
    assert CARRY_HEIGHT - RIM - RADIUS > DECK + WALL
    for h in [CLEAR] + [
        DECK + (k - .5) * SECTION + offset for k in range(1, 6) for offset in (0, 0.035)
    ]:
        q = pose(angle, h)
        frame = flange(q)
        np.testing.assert_allclose(tire_center(q), [X, y, h], atol=1e-5)
        np.testing.assert_allclose(frame[:3, 2], [0, 0, -1], atol=1e-5)
        for name, v in zip(JOINTS, q):
            limit = model.find(f"joint[@name='{name}']/limit")
            assert float(limit.get("lower")) < v < float(limit.get("upper"))
for layer in range(5):
    path = np.array(list(placement_path(layer)))
    frames = np.array([flange(q) for q in path])
    # The hand keeps its downward orientation. Only the hinge turns the tire.
    np.testing.assert_allclose(frames[:, 2, 2], -1, atol=1e-5)
    pinch = frames[:, :3, 3] + PAD * frames[:, :3, 2]
    height = DECK + (layer + .5) * SECTION
    assert pinch[0, 2] - RIM - RADIUS > height
    # The grasped edge stays raised at release. The opposite edge rests
    # on the stack and gravity rotates the tire through the remaining angle.
    release_angle = np.arcsin((pinch[-1, 2] - height) / (2 * RIM))
    assert 8 < np.degrees(release_angle) < 25
    assert np.all(np.diff(pinch[:, 2]) < 0)
    assert np.all(np.diff(pinch[:, 0]) > -0.001)
    assert np.max(abs(np.diff(path, axis=0))) / .075 < .5
    center = pinch[-1, :2] - RIM * np.cos(release_angle) * np.array([np.cos(DROP), np.sin(DROP)])
    assert hypot(*(center - [X, Y])) + RADIUS < INSIDE / 2

rack = {name: (xyz, size, yaw) for name, xyz, size, _, yaw in fixtures() if name != "feed"}
assert {"base", "back", "rail1", "rail-1"} <= rack.keys()
for (x, y, z), (length, width, height), yaw in rack.values():
    assert yaw == DROP
    if z < DECK:
        continue
    # Check the nominal stack and the finger withdrawal slot in rack coordinates.
    u = (x-X)*np.cos(yaw) + (y-Y)*np.sin(yaw)
    v = (y-Y)*np.cos(yaw) - (x-X)*np.sin(yaw)
    du = max(abs(u) - length/2, 0)
    dv = max(abs(v) - width/2, 0)
    assert hypot(du, dv) > RADIUS + .005
    if u > RIM:
        assert dv >= .045

_, (cx, cy, _), (width, depth, _), _, _ = next(fixtures())
def check_layout(centers, count):
    assert len(centers) == count
    bases = (count + 1) // 2
    for i, (x, y, z) in enumerate(centers):
        assert abs(x - cx) + RADIUS < width / 2
        assert abs(y - cy) + RADIUS < depth / 2
        assert DECK + SECTION / 2 < z < CLEAR - SECTION / 2
        for j, (u, v, w) in enumerate(centers[:i]):
            gap = hypot(x - u, y - v)
            if i >= bases and j == i - bases:
                assert hypot(x, y) >= hypot(u, v) - .012
                assert 0 < gap < 2 * RADIUS and z - w > SECTION
            else:
                assert gap > RADIUS + .23


for count in range(1, 6):
    assert scatter(count, 0) != scatter(count, 1)
    for seed in range(100):
        centers = scatter(count, seed)
        check_layout(centers, count)
        if seed < 20:
            for i, (x, y, _) in enumerate(centers):
                level = 1 if i < (count + 1) // 2 else 2
                for h in (CLEAR, 0.435, DECK + (level - .5) * SECTION):
                    q = pose(atan2(y, x), h, hypot(x, y) + RIM)
                    np.testing.assert_allclose(tire_center(q), [x, y, h], atol=1e-5)

with tempfile.TemporaryDirectory() as tmp:
    world = ET.parse(generate(tmp))
    assert world.findtext("world/gravity") == "0 0 -9.81"
    centers = []
    for i in range(1, 6):
        link = world.find(f"world/model[@name='tire{i}']/link")
        inertia = link.find("inertial/inertia")
        ix, iy, iz = [float(inertia.findtext(key)) for key in ("ixx", "iyy", "izz")]
        assert 0 < ix == iy < iz < ix + iy
        contacts = link.findall("collision")
        heights = [float(c.findtext("geometry/box/size").split()[2]) for c in contacts]
        assert len(contacts) == 12 and heights.count(SECTION) == 4
        assert max(heights) == SECTION
        for contact in contacts:
            assert float(contact.findtext("surface/friction/ode/mu")) > 0
            assert 0 < float(contact.findtext("surface/bounce/restitution_coefficient")) < 1
        xyz = world.findtext(f"world/model[@name='tire{i}']/pose").split()[:3]
        x, y, z = map(float, xyz)
        centers.append((x, y, z))
    check_layout(centers, 5)
print(
    "PASS: 500 overlapping and single-tire layouts, Panda rim grasp and vertical carry, bin, tire inertia and contacts, all approach and drop heights, FK, bounds and MoveIt configuration"
)
