"""Run after sourcing setup.bash. Drop a loose tire against the tapered wall."""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from tire_cell.geometry import DECK, SECTION, X, Y
from tire_cell.world import generate


with tempfile.TemporaryDirectory() as folder:
    world = generate(folder, 1)
    tree = ET.parse(world)
    cell = tree.find("world")
    # No robot, grasp or retaining joints. Only gravity and contact act here.
    cell.remove(cell.find("plugin[@name='TireGrip']"))
    offset = .105
    cell.find("model[@name='tire1']/pose").text = f"{X+offset} {Y} .395 0 0 0"
    tree.write(world)
    env = dict(os.environ, GZ_PARTITION=f"bin_drop_{os.getpid()}")
    poses = Path(folder) / "poses.txt"
    with poses.open("w") as stream:
        listener = subprocess.Popen(
            ["gz", "topic", "-e", "-t", "/world/cell/dynamic_pose/info"],
            stdout=stream, env=env,
        )
        try:
            subprocess.run(["gz", "sim", "-s", "-r", "--iterations", "1600", world],
                           check=True, timeout=30, env=env)
        finally:
            listener.terminate()
            listener.wait(timeout=5)
    samples = re.findall(
        r'name: "tire1"\s+id: \d+\s+position \{\s+x: (\S+)\s+y: (\S+)\s+z: (\S+)\s+\}',
        poses.read_text(),
    )
    assert samples, "No Gazebo pose samples"
    x, y, z = map(float, samples[-1])
    assert abs(z - DECK - SECTION/2) < .001, (x, y, z)
    assert abs(x - X) < offset - .025 and abs(y - Y) < .01, (x, y, z)
    print(f"PASS: wall redirected the tire {(X+offset-x)*1000:.1f} mm inward")
