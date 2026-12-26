"""Generate the tire mesh, Gazebo scene and shared MoveIt fixtures."""

from math import atan2, cos, sin, pi, dist, hypot, tan
from random import Random
from pathlib import Path
from .geometry import X, Y, RADIUS, SECTION, DECK, INSIDE, MOUTH, WALL, DROP

TEAL = ".035 .34 .38"
ORANGE = "1 .42 .04"
RUBBER = ".045 .056 .07"


TIRE_MASS = 0.28  # kg
TREAD_SEGMENTS = 12
RUBBER_SURFACE = """<surface>
    <friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction>
    <bounce><restitution_coefficient>0.18</restitution_coefficient><threshold>0.1</threshold></bounce>
    </surface>"""


PANELS = 40
SKIN = .010


def fixtures():
    """Shared poses in metres, yaw and pitch in radians. Cylinders use (height, radius)."""
    yield "feed", (0.12, -0.45, DECK / 2), (1.28, 0.68, DECK), ORANGE, 0.0, 0.0
    yield "base", (X, Y, DECK / 2), (DECK, INSIDE / 2 + .016), ".12 .24 .30", 0.0, 0.0

    # The suspended tire descends off-axis. Flare the entire wall so its
    # widest chord clears the liner even when placing the first tire.
    rise = (MOUTH - INSIDE) / 2
    pitch = atan2(rise, WALL)
    radius = INSIDE / 2 + rise / 2 + SKIN / (2 * cos(pitch))
    # Overlap adjacent panels at the widest outside edge, including the lip.
    width = 2 * (MOUTH / 2 + .018) * tan(pi / PANELS)
    for i in range(PANELS):
        yaw = DROP + 2 * pi * i / PANELS
        x, y = cos(yaw), sin(yaw)
        yield (f"wall{i}", (X + radius*x, Y + radius*y, DECK + WALL/2),
               (SKIN, width, hypot(rise, WALL) + .004), TEAL, yaw, pitch)
        lip = MOUTH / 2 + .007
        yield (f"lip{i}", (X + lip*x, Y + lip*y, DECK + WALL - .004),
               (.018, width, .012), ORANGE, yaw, 0.0)


def mesh(path):
    """Binary STL torus with alternating recessed tread sections."""
    import struct
    import numpy as np

    n, m = 144, 24

    def point(i, j):
        a, b = i * 2 * pi / n, j * 2 * pi / m
        r = RADIUS - SECTION / 2 + SECTION / 2 * cos(b)
        if cos(b) > 0.7 and i % 3 == 0:
            r -= 0.002
        return np.array([r * cos(a), r * sin(a), SECTION / 2 * sin(b)])

    with path.open("wb") as f:
        f.write(struct.pack("<80sI", b"Bicycle casing", n * m * 2))
        for i in range(n):
            for j in range(m):
                a, b, c, d = point(i, j), point(i + 1, j), point(i + 1, j + 1), point(i, j + 1)
                for v, w in [(b, c), (c, d)]:
                    normal = np.cross(v - a, w - a)
                    normal /= np.linalg.norm(normal)
                    f.write(struct.pack("<12fH", *normal, *a, *v, *w, 0))


def shape(name, xyz, size, color, yaw=0, pitch=0):
    pose = " ".join(map(str, xyz)) + f" 0 {pitch} {yaw}"
    if len(size) == 2:
        height, radius = size
        geo = f"<cylinder><length>{height}</length><radius>{radius}</radius></cylinder>"
    else:
        geo = "<box><size>" + " ".join(map(str, size)) + "</size></box>"

    def element(tag, material=""):
        return f'<{tag} name="{name}"><pose>{pose}</pose><geometry>{geo}</geometry>{material}</{tag}>'

    if color is None:
        return element("collision", RUBBER_SURFACE)
    paint = f"<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>"
    # Smooth liners keep the rubber from binding against the bin.
    liner = ""
    if name.startswith(("wall", "lip")):
        liner = "<surface><friction><ode><mu>0.12</mu><mu2>0.12</mu2></ode></friction></surface>"
    return element("visual", paint) + element("collision", liner)


def scatter(count=5, seed=None):
    """Drop offset pairs onto separated bases, with no initial penetration."""
    if not 1 <= count <= 5:
        raise ValueError("Choose 1 to 5 tires")
    rng = Random(seed)
    bases = (count + 1) // 2

    def reachable(x, y):
        return (-0.34 <= x <= 0.58 and -0.61 <= y <= -0.29
                and 0.39 <= hypot(x, y) <= 0.59)

    for _ in range(100):
        centers = []
        for _ in range(150):
            point = rng.uniform(-0.34, 0.58), rng.uniform(-0.61, -0.29)
            if reachable(*point) and all(dist(point, p) >= 0.410 for p in centers):
                centers.append(point)
                if len(centers) == bases:
                    break
        if len(centers) != bases:
            continue
        for base in range(count - bases):
            x, y = centers[base]
            for _ in range(80):
                angle = rng.uniform(0, 2 * pi)
                offset = rng.uniform(0.035, 0.065)
                point = x + offset * cos(angle), y + offset * sin(angle)
                # Avoid hooking a supporting tire and rolling it beyond reach.
                if hypot(*point) < hypot(x, y) - .012:
                    continue
                if reachable(*point) and all(
                    j == base or dist(point, p) >= 0.405 for j, p in enumerate(centers)
                ):
                    centers.append(point)
                    break
        if len(centers) == count:
            return [(x, y, DECK + SECTION / 2 + (
                rng.uniform(0.085, 0.135) if i >= bases else rng.uniform(0.008, 0.024)
            )) for i, (x, y) in enumerate(centers)]
    raise RuntimeError("No reachable tire layout found")


def tire(i, mesh_path, x, y, z):
    # Principal moments of a uniform solid torus about its center.
    r = SECTION / 2
    major = RADIUS - r
    transverse = TIRE_MASS * (major**2 / 2 + 5 * r**2 / 8)
    axial = TIRE_MASS * (major**2 + 3 * r**2 / 4)
    # Four broad patches support a flat tire at any stack rotation. Recess
    # the other segments 2 mm per side to limit simultaneous solver contacts.
    length = 2 * major * tan(pi / TREAD_SEGMENTS)
    parts = ""
    for k in range(TREAD_SEGMENTS):
        a = 2 * pi * k / TREAD_SEGMENTS
        support = k % (TREAD_SEGMENTS // 4) == 0
        size = (0.038, 0.110, SECTION) if support else (0.030, length, SECTION - 0.004)
        parts += shape(
            f"tread{k}", (major * cos(a), major * sin(a), 0),
            size, None, a
        )
    return f"""<model name="tire{i}"><pose>{x} {y} {z} 0 0 {atan2(y, x)}</pose><link name="rubber">
    <inertial><mass>{TIRE_MASS}</mass><inertia>
    <ixx>{transverse}</ixx><iyy>{transverse}</iyy><izz>{axial}</izz></inertia></inertial>
    <visual name="casing"><geometry><mesh><uri>{mesh_path.as_uri()}</uri></mesh></geometry>
    <material><ambient>{RUBBER} 1</ambient><diffuse>{RUBBER} 1</diffuse></material></visual>
    {parts}</link></model>"""


def generate(folder, count=5):
    path = Path(folder) / "tire.stl"
    mesh(path)
    out = path.with_suffix(".sdf")
    out.write_text(
        f"""<sdf version="1.9"><world name="cell">
      <gravity>0 0 -9.81</gravity>
      <physics name="step" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      <plugin filename="libtire_grip.so" name="TireGrip"/>
      <scene><ambient>.7 .7 .7 1</ambient><background>.82 .87 .91 1</background></scene>
      <light type="directional" name="day"><pose>0 0 5 0 0 0</pose>
      <diffuse>.8 .8 .8 1</diffuse><direction>-.4 .4 -1</direction></light>
      <model name="station"><static>true</static><link name="bench">
      {shape('table',(.2,0,-.04),(1.45,1.6,.08),'.41 .49 .55')}
      {''.join(shape(*item) for item in fixtures())}
      </link></model>
      {''.join(tire(i, path, *xy) for i, xy in enumerate(scatter(count), 1))}
      </world></sdf>"""
    )
    return str(out)
