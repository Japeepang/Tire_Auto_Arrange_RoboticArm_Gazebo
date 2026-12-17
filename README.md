# Random tire stacking cell

Gazebo Harmonic, ROS 2 Jazzy, Panda and MoveIt 2 on Ubuntu 24.04.
Read [the illustrated project manual](docs/Tire_Cell.pdf) for setup, architecture,
kinematics, code walkthroughs, rqt_graph and troubleshooting.

## Run in a new terminal on the prepared workstation

```bash
cd ~/Tire_Workspace
source setup.bash
ros2 launch tire_cell cell.launch.py mode:=auto count:=5
```

Choose `count:=1` through `count:=5` to set the number of tires generated
and collected in every batch. Five is the default. With five tires, three
land on the orange table and two drop onto randomly selected positions
offset from their supports. The tire outlines overlap while the bodies
start separated vertically. Gazebo simulates the fall and settling.
The Panda picks the top tires first using Gazebo position feedback.

After **5/5 stored | Complete**, click **Generate random tires** in the
operator panel. This empties the bin by moving the same tires above a new
random layout in one simulation step. Automatic mode starts the next batch
after settling. Manual mode waits for **Next step**. The button stays
disabled during motion and while stopped. Ctrl+C ends the launch.

For manual control use `ros2 launch tire_cell cell.launch.py mode:=manual count:=5`.
Stop cancels motion and Resume allows replanning.
For a completed headless run, the equivalent button command is
`ros2 topic pub --once /operation std_msgs/msg/String "{data: generate}"`.

## Panda edge grip and upright carry

The Panda uses its original two-finger hand. One finger enters the opening
and the other stays outside the tread. The arm pinches the edge farthest
from the base. While the hand lifts, the opposite edge falls under gravity.
The tire swings about a single axis tangent to the tread. In manual mode,
press **Next step** at **Lift and let tire swing**, then watch it settle.

The Gazebo model connects the tire to a passive hinge at the pinch point
with a detachable joint. The hinge has viscous damping of 0.052 N·m·s/rad
and zero commanded torque throughout the grasp. The model assumes the
tread stays between the fingers without slipping.

MoveIt plans the approach with the tire hanging vertically. During
**Lower hanging tire** the Panda lowers it to just above the target layer.
At **Set edge down and lay tire flat**, the arm follows a joint trajectory
that brings the bottom edge into contact and moves the gripped edge
outward and down. The path uses the known layer height. Gazebo resolves
the tilt through gravity, friction, and contact. Stop and Resume can
pause this motion.

## Stacking rack and release

The open-front U-shaped rack faces the direction of gripper travel. Smooth
side rails and a back wall guide the 320 mm tires into a 374 mm opening.
The 215 mm walls contain five 40 mm layers. The front is clear for the
hand to withdraw. MoveIt and Gazebo use the same rotated rack geometry.

The lower edge touches first. The hand releases slightly earlier on the
upper layers to avoid pressing the new tire into the one underneath.
For four successive samples, the controller checks center position, motion,
tilt below 32 degrees and the lower tread center within 15 mm of its target
height. It estimates support using center height minus the tread centerline
radius times the sine of the tilt. There is no force sensor.

After the fingers withdraw, the controller verifies the height and alignment
of every tire in the rack. A simulated retaining clip then fixes the settled
tire to the rack with a detachable joint. This prevents subsequent placements
from shifting the lower layers. The clips have no separate visual model.
Gazebo reports the retained count on `/rack_count`. Generating another batch
releases all clips before moving the tires back to the feed table.

Gazebo publishes the held tire's angle in degrees on `/tire_tilt`. Run
`ros2 topic echo /tire_tilt` to watch it pass through 90 degrees and settle.
The finger joints are `panda_finger_joint1` and `panda_finger_joint2`.

## Tire physics

Before engaging each retainer, the controller checks that all stored tire
centers move less than 0.5 mm between samples for ten consecutive updates.

Each 0.28 kg tire is a rigid ring with inertia calculated for a solid torus.
Four broad contact patches support a flat tire. Eight recessed boxes cover
the rest of the rim for side impacts. The friction coefficient (0.9)
and restitution (0.18) in `src/tire_cell/tire_cell/world.py` are estimates.
The model does not simulate tire deformation.

To check swing and release, run `python3 tests/verify_run.py --check-swing --check-drops`
in a second terminal after sourcing `setup.bash` and before the first pickup.

## Inspect from a second terminal

```bash
cd ~/Tire_Workspace
source setup.bash
python3 tests/check.py
python3 tests/verify_run.py
rqt_graph
```

The live test reads the batch size from the panel status. For headless use add `gui:=false` to launch.
Both terminals must have the same domain (53 by default) and Gazebo partition.

## Rebuild on Ubuntu 24.04 with ROS 2 Jazzy Desktop and ROS apt sources

```bash
cd ~/Tire_Workspace
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions libprotobuf-dev $(cat packages.txt)
bash build.bash
source setup.bash
```

On the original machine a local overlay already exists. An alternative for the same
base installation without sudo is `bash install_local.bash` before building, with
a current apt cache. It downloads packages without system installation. Keep the
hidden .deps and .local_jazzy together. Use a fresh source directory for another
computer and rebuild there. To regenerate the PDF run `python3 docs/manual.py`.
