"""Check a running 1–5 tire simulation in a second terminal."""

from collections import defaultdict
import re
import sys
import time
import rclpy
from std_msgs.msg import String, Float64
from tire_cell.geometry import DECK, SECTION, X, Y

rclpy.init()
n = rclpy.create_node("acceptance_test")
latest = {}
check_drops = "--check-drops" in sys.argv
check_swing = "--check-swing" in sys.argv
lift_angles = defaultdict(list)
carry_angles = defaultdict(list)
lower_angles = defaultdict(list)
lay_angles = defaultdict(list)


def on_tilt(msg):
    if "tires" not in latest:
        return
    tire = int(latest["tires"].split()[0])
    phase = latest.get("task", "").split(" | ")[-1]
    if tire and phase == "Lift and let tire swing":
        lift_angles[tire].append(msg.data)
    if tire and phase == "Carry hanging tire":
        carry_angles[tire].append(msg.data)
    if tire and phase.startswith("Lower hanging tire"):
        lower_angles[tire].append(msg.data)
    if tire and phase in ("Set edge down and lay tire flat", "Resume laying tire flat",
                          "Open fingers to release"):
        lay_angles[tire].append(msg.data)


if check_swing:
    n.create_subscription(Float64, "/tire_tilt", on_tilt, 10)
previous_held = 0
release_z = {}
for name in ("task", "tires"):
    n.create_subscription(
        String, "/" + name, lambda msg, key=name: latest.update({key: msg.data}), 1
    )
end = time.monotonic() + 480
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.25)
    if check_drops and "tires" in latest:
        held, *values = map(float, latest["tires"].split())
        if previous_held and not held:
            release_z[previous_held] = values[3 * previous_held - 1]
        previous_held = int(held)
    status = latest.get("task", "")
    if "Fault" in status:
        raise RuntimeError(status)
    complete = re.search(r"([1-5])/\1 stored \| Complete$", status)
    if complete and "tires" in latest:
        count = int(complete.group(1))
        held, *values = map(float, latest["tires"].split())
        assert held == 0
        assert len(values) == 3 * count
        for layer in range(count):
            offset = 3 * (count - 1 - layer)
            x, y, z = values[offset : offset + 3]
            print("Layer", layer + 1, x, y, z)
            tire = count - layer
            if check_swing:
                lift, carry = lift_angles[tire], carry_angles[tire]
                assert lift and carry, "Start the test before the first pickup"
                assert min(lift) < 20 and max(lift) > 80
                assert any(25 < a < 75 for a in lift)
                assert 80 < sum(carry) / len(carry) < 100
                lower, lay = lower_angles[tire], lay_angles[tire]
                assert lower and min(lower) > 75 and max(lower) < 105
                assert lay and lay[0] > 75 and any(25 < a < 65 for a in lay)
                assert lay[-1] < 32
                print(f"Tire {tire} lowered at {lower[-1]:.1f}°, released at {lay[-1]:.1f}°")
            if check_drops:
                assert tire in release_z, f"Missed tire {tire} release. Start test before pickup."
                fall = release_z[tire] - z
                print(f"Tire {tire} fell {fall * 1000:.1f} mm")
                assert abs(fall) < 0.088
            assert (
                abs(x - X) < 0.034
                and abs(y - Y) < 0.034
                and abs(z - DECK - (layer + 0.5) * SECTION) < 0.006
            )
        print(f"PASS: {count} released tires in bin")
        break
else:
    raise TimeoutError(latest)
n.destroy_node()
rclpy.shutdown()
