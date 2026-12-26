"""Cell dimensions in metres and rim-grasp IK for the seven-axis Panda."""

from math import pi
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_path as share

MODEL = share("moveit_resources_panda_description")
CONFIG = share("moveit_resources_panda_moveit_config") / "config"
URDF = MODEL / "urdf/panda.urdf"
JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
X, Y = 0.35, 0.35
RADIUS, SECTION = 0.16, 0.04
DECK, CLEAR, PAD = 0.045, 0.360, 0.100
INSIDE, MOUTH, WALL = .448, .572, .260
PICK, DROP = -pi / 4, pi / 4
HANDS = ["panda_leftfinger", "panda_rightfinger"]
SLIDES = ["panda_finger_joint1", "panda_finger_joint2"]
OPEN, CLOSED = 0.037, 0.021
RIM = RADIUS - SECTION / 2
CARRY_RADIUS, CARRY_HEIGHT = 0.54, 0.67


def chain():
    root = ET.parse(URDF)
    for i in range(1, 9):
        origin = root.find(f"joint[@name='panda_joint{i}']/origin")
        t = np.eye(4)
        t[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        t[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(origin.get("rpy"), sep=" ")
        ).as_matrix()
        yield t


ORIGINS = list(chain())


def flange(q):
    frame = np.eye(4)
    for t, angle in zip(ORIGINS, [*q, 0.0]):
        frame = frame @ t
        frame[:3, :3] = frame[:3, :3] @ Rotation.from_euler("z", angle).as_matrix()
    return frame


def pose(pan, height, radius=np.hypot(X, Y) + RIM, tilt=0.0):
    """Place the pinch point in the radial plane and pitch about the tread tangent."""

    def joints(v):
        a, b = v
        return [float(pan), float(a), 0.0, float(b), 0.0, float(a - b + tilt), -pi / 4]

    def error(v):
        f = flange(joints(v))
        x, y, z = f[:3, 3] + PAD * f[:3, 2]
        return [x * np.cos(pan) + y * np.sin(pan) - radius, z - height]

    solution = least_squares(error, [0.0, -2.2], bounds=([-1.7, -3.0], [1.7, -0.1]))
    q = joints(solution.x)
    if np.linalg.norm(solution.fun) > 1e-5 or not 0 < q[5] < 3.75:
        raise ValueError(f"Unreachable height {height}")
    return q


def placement_path(layer):
    """Pinch-point path from hanging above the inner rim to almost flat."""
    center = DECK + (layer + 0.5) * SECTION
    inner = np.hypot(X, Y) - RIM - .021
    span = 2 * RIM
    # A vertical contact box is 4 mm shorter than the rounded casing.
    # On stacked layers seat the bottom edge before sweeping across the bore.
    offset = -.002
    yield pose(DROP, center + span + .030, inner + offset)
    for step in range(1, 13):
        t = step / 12
        yield pose(DROP, center + span + .030 - .035 * t, inner + offset + .018 * t)
    # Leave the final few degrees to gravity. Driving the held edge all the
    # way down can wedge the gripper against the layer underneath.
    for step in range(1, 41 if layer else 45):
        angle = (pi / 2 - .065) * (1 - step / 50)
        height = center + (span - .005) * np.sin(angle) + .018 * np.cos(angle)**2
        yield pose(DROP, height, inner + span * np.cos(angle) + offset * np.sin(angle))
