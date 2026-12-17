"""Generate the illustrated lab manual from the checked-in source and captures."""
from pathlib import Path
from textwrap import dedent
from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
from reportlab.lib.utils import simpleSplit,ImageReader

D=Path(__file__).resolve().parent
S=D.parent/'src/tire_cell'
for n,f in [('R','Sans'),('B','Sans-Bold'),('M','SansMono')]:
    fm.registerFont(TTFont(n,'/usr/share/fonts/truetype/dejavu/DejaVu'+f+'.ttf'))
c=Canvas(str(D/'Tire_Cell.pdf'),pagesize=(596,842))
c.setTitle('Bicycle tire stacking | Panda, Gazebo and MoveIt 2')
c.setAuthor('Tire Workspace • Robotics lab')
ink='#102C39'
teal='#006761'
light='#D9F3ED'
orange='#F59A48'
slate='#415868'
number=0

def rect(x,y,w,h,col):
    c.setFillColor(HexColor(col))
    c.rect(x,y,w,h,stroke=0,fill=1)

def text(x,y,s,font='R',size=10,col=ink):
    c.setFillColor(HexColor(col))
    c.setFont(font,size)
    c.drawString(x,y,s)
    assert x+fm.stringWidth(s,font,size)<589,(number,s)

def start(title,section):
    global number,y
    if number:
        print(number,round(y))
        assert y>35
        c.showPage()
    number+=1
    c.bookmarkPage(str(number))
    c.addOutlineEntry(title,str(number))
    rect(0,832,596,10,teal)
    text(40,793,'TIRE CELL    /    '+section.upper(),'B',9,teal)
    text(483,793,'ROS 2 JAZZY','B',9,slate)
    text(40,747,title,'B',23)
    rect(40,41,516,1,'#C1D7D8')
    text(40,24,'PANDA     /     GAZEBO HARMONIC     /     MOVEIT 2','B',8,slate)
    text(527,24,f'{number:02}','B',9,teal)
    y=716

def h(s):
    global y
    y-=9
    text(40,y,s,'B',14,teal)
    y-=23

def p(s):
    global y
    for line in simpleSplit(s,'R',10.7,514):
        text(40,y,line,'R',10.7)
        y-=15
    y-=9

def code(s):
    global y
    lines=dedent(s).strip('\n').splitlines()
    size=min(9.3,488/max(fm.stringWidth(line,'M',1) for line in lines))
    rect(40,y-len(lines)*13-7,516,len(lines)*13+18,ink)
    for line in lines:
        text(52,y-3,line,'M',size,light)
        y-=13
    y-=24

def snippet(file,a,b):
    code('\n'.join((S/file).read_text().splitlines()[a-1:b]))

def rows(items,w=146):
    global y
    for i,(key,val) in enumerate(items):
        lines=simpleSplit(val,'R',10,490-w)
        height=15*len(lines)+11
        rect(40,y-height+10,516,height,'#EDF5F5' if i%2==0 else '#F7FAFA')
        text(49,y-7,key,'B',9.4,teal)
        assert fm.stringWidth(key,'B',9.4)<w-5,key
        for line in lines:
            text(49+w,y-7,line)
            y-=15
        y-=11
    y-=15

def photo(name,caption,w=516):
    global y
    im=ImageReader(str(D/(name+'.png')))
    a,b=im.getSize()
    height=w*b/a
    c.drawImage(im,298-w/2,y-height,w,height)
    y-=height+16
    text(40,y,caption,'R',8.7,slate)
    y-=23

start('Bicycle tire stacking','Project manual   •   17 December 2026')
p('A seven-axis Franka Panda transfers three bicycle tires from an orange feed platform into a teal storage bin. MoveIt 2 plans the movements and Gazebo simulates the arm, tool attachment, gravity and contact between tires.')
photo('transfer','01   /   Live Gazebo simulation and operator panel during transfer.')
h('What a successful run looks like')
p('The arm picks the top tire, rotates 90 degrees, places it in the bin and retreats. The next two transfers start lower and finish higher. The panel displays 3/3 stored and Complete after the last retreat. The arm then remains still for inspection.')
rows([('02–04   Operate','Launch commands, installation, controls and reset.'),('05–07   Understand','Physical layout, software modules, forward and inverse kinematics.'),('08–10   Trace','MoveIt execution, grasp simulation, ROS interfaces and rqt_graph.'),('11–12   Verify','Recorded results, acceptance tests and troubleshooting.')])
p('Scope: a simulated handling experiment with a rigid lifting fixture. No physical robot, camera, flexible rubber model or vacuum hardware is required.')

start('Run the simulation','Operate   /   Quick start')
p('Use a fresh Bash terminal. The prepared workstation already has a built workspace and a local dependency overlay. Run one cell at a time.')
h('01   Start a full automatic batch')
code('''cd ~/Tire_Workspace
source setup.bash
ros2 launch tire_cell cell.launch.py mode:=auto count:=3''')
p('Wait for both controllers to activate. The Gazebo window shows the Panda between the feed platform and the bin. The separate panel reports the current phase and verified count. The robot begins automatically when the task node is ready.')
h('02   Inspect from another terminal')
code('''cd ~/Tire_Workspace
source setup.bash
ros2 topic echo /task''')
p('Press Ctrl+C in the monitoring terminal to end the echo. Leave the launch terminal running. Use the following commands individually to see the latest physical positions and operations.')
code('''ros2 topic echo /tires --once
ros2 action list
ros2 node info /tire_stack
rqt_graph''')
h('03   End or repeat a batch')
p('Press Ctrl+C in the launch terminal. Wait for the shell prompt so the controller manager and Gazebo have exited. Launch again to reload three tires on the source platform. Closing the panel alone leaves the other processes running.')
rows([('count:=1, 2 or 3','Select one value, e.g. count:=2. Every run starts with three tires. Unrequested tires stay on the feed platform.'),('gui:=false','Run only the server and ROS nodes. Add panel:=true to keep the control window.'),('mode:=manual','Wait for a separate operator command before each motion, grip and release.')])

start('Install and rebuild','Operate   /   Environment')
p('Target platform: Ubuntu 24.04 amd64 with ROS 2 Jazzy Desktop, Python 3.12, a configured ROS apt repository and a graphical session for Gazebo. The prepared machine uses Gazebo Sim 8.15.0 and MoveIt 2.12.4.')
h('Fresh computer with administrator access')
p('Copy the source distribution to ~/Tire_Workspace. Start with a fresh folder so build artifacts and the previous machine’s dependency paths do not carry over.')
code('''cd ~/Tire_Workspace
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions
sudo apt install libprotobuf-dev $(cat packages.txt)
bash build.bash
source setup.bash
ros2 pkg prefix tire_cell
gz sim --versions
python3 tests/check.py''')
h('Prepared laboratory workstation')
p('The hidden .deps folder holds locally extracted Ubuntu and ROS packages. setup.bash makes their libraries, executables, QML modules and ROS interfaces visible to this shell. It then sources the colcon installation. The original system ROS installation stays unchanged.')
p('For the same base system without sudo, install_local.bash automates local extraction using an up-to-date apt cache. It relocates the local Gazebo Ruby paths and the fixed-length Ogre2 plugin prefix via .local_jazzy. Keep this symlink beside .deps. Prefer normal packages on a new computer.')
h('After editing source files')
code('''cd ~/Tire_Workspace
bash build.bash
source setup.bash
python3 tests/check.py
python3 docs/manual.py''')
p('build.bash invokes colcon with symlink installation. Rebuild after changing C++, adding a module or changing installation rules. Restart the simulation after edits. The last command regenerates this PDF with ReportLab using files under docs/.')

start('Operate one phase at a time','Operate   /   Controls')
code('''cd ~/Tire_Workspace
source setup.bash
ros2 launch tire_cell cell.launch.py mode:=manual count:=3''')
p('The initial manual prompt is Approach tire 3. Press Next step once to lower the tool. Wait for Grip tire 3, then press Next step again to engage it. Use Lift and Transfer as separate demonstrations.')
rows([('Manual','Switch to single-step control at the next phase boundary. The current motion can finish. The label shows the phase awaiting approval.'),('Next step','Authorize one phase in manual mode. Wait for each new phase before pressing again.'),('Automatic','Continue the remaining sequence automatically. The selected batch size stays unchanged.'),('Stop','Request cancellation of an active MoveIt motion and block subsequent phases. Gazebo physics continues and an attached tire stays held.'),('Resume','Clear the pause. In automatic mode a canceled movement is replanned. In manual mode authorize it with Next step.'),('Complete or Fault','Inspect feedback, stop the entire launch and restart for a new batch. Resume does not reset a fault.')],120)
h('Control without the panel')
p('Source setup.bash in another terminal. Send one command at a time. The panel and these commands use the same /operation topic.')
code('''ros2 topic pub --once /operation std_msgs/msg/String "{data: manual}"
ros2 topic pub --once /operation std_msgs/msg/String "{data: next}"
ros2 topic pub --once /operation std_msgs/msg/String "{data: stop}"
ros2 topic pub --once /operation std_msgs/msg/String "{data: resume}"
ros2 topic pub --once /operation std_msgs/msg/String "{data: auto}"''')
p('Manual control is phase-based. Every arm move still passes through MoveIt. The simulation Stop command has messaging and cancellation latency and provides no hardware safety function.')

start('Workcell and bin dimensions','Understand   /   Mechanical layout')
photo('setup','02   /   Three tires on the orange feed platform. The empty bin is on the right.',374)
rows([('Robot base','World origin. Positive Z points up. All distances in the source are metres.'),('Feed and bin','Feed center (0.35, −0.35). Bin center (0.35, +0.35). Both supporting surfaces are 45 mm above the table.'),('Bicycle tire','Small children’s tire, 320 mm outer diameter and 40 mm round section. Inner diameter 240 mm. Simulated mass 280 g each.'),('Bin interior','400 × 400 mm with 145 mm high walls, 15 mm thick. The nominal radial clearance is 40 mm per side.'),('Capacity','3 × 40 = 120 mm. The stack has 25 mm of headroom. Four flat tires require 160 mm and would project above the rim.')],125)
h('How the lifting head reaches the tire')
p('The standard fingers are replaced by a cross-shaped four-pad tool. The pads sit 140 mm from the central axis, over the tire casing. The offset from link 8 to the pad faces is also 140 mm. The simulated attachment allows a small air gap. The tool and stack fit inside the bin.')

start('Source map and startup order','Understand   /   Project structure')
p('The package lives in ~/Tire_Workspace/src/tire_cell. Paths in the table are relative to that package. Start with the launch description, then trace the main loop in scripts/stack.')
rows([('launch/cell.launch.py','Builds the robot description and SDF. Starts Gazebo, the bridge, state publisher, MoveIt, spawn process, controllers and operator UI.'),('tire_cell/geometry.py','Defines the geometry. chain() reads joint origins, flange() calculates FK and pose() solves each constrained target.'),('tire_cell/robot.py','robot_xml() builds the URDF, fixed mount, lifting tool and simulation hardware. planning() returns the MoveIt parameters and semantic model.'),('tire_cell/world.py','fixtures() supplies the shared platform and bin dimensions. mesh() writes a tire STL. generate() writes the SDF in a temporary folder.'),('plugins/grip.cpp','Runs in Gazebo. Checks the requested tire’s proximity, changes the detachable joint and reports physical positions.'),('tire_cell/motion.py','Creates the MoveIt action and service clients. Updates the planning scene, sends goals and checks results.'),('scripts/stack','Sequences the batch, handles commands and verifies tire positions after each release.'),('scripts/panel','A separate PyQt5 ROS node. Sends operator commands and displays task messages.'),('config/controllers.yaml','Defines the 250 Hz controller manager, feedback broadcaster and trajectory controller.'),('config/view.config','Sets the Gazebo 3D view, camera and mouse interaction.'),('CMakeLists.txt','Builds the C++ plugin and installs Python modules, executables, configuration and launch files.'),('package.xml','Declares the package name, build system and runtime dependencies.')],151)
h('Startup dependencies')
p('The spawner runs after the robot insertion process exits. The task runs after the controller spawner exits and waits for MoveIt, scene service, tire feedback and a grip subscriber. If a startup process fails, inspect the first error in the launch terminal.')

start('From tire height to joint angles','Understand   /   Kinematics')
h('Forward kinematics • geometry.py')
p('chain() reads the eight joint origins between panda_link0 and panda_link8. Each 4 × 4 matrix holds an origin rotation in the upper left and XYZ translation in the final column. The Panda arm joints rotate about local Z. The fixed eighth joint contributes a zero angle.')
snippet('tire_cell/geometry.py',37,42)
p('The @ operator multiplies matrices. flange(q) returns the pose of link 8 in the base frame. The first three entries in column 3 give the XYZ position. The first three entries in column 2 give the tool axis.')
h('Constrained inverse kinematics • pose(pan, height)')
snippet('tire_cell/geometry.py',48,61)
p('The two unknowns are shoulder angle a and elbow angle b. Joint 6 follows a − b to maintain a downward tool. Joints 3 and 5 stay at zero. Joint 1 sets the direction, −45° at pickup or +45° at the bin. Joint 7 stays at 45° because the tire is circular.')
p('The solver minimizes radial and vertical position errors. The target radius is √(0.35² + 0.35²) ≈ 0.495 m. Subtracting PAD from flange height gives the tool face height. A residual above 0.00001 m raises an exception.')
h('Worked example • first pickup')
p('The upper tire surface starts at 45 + 3 × 40 = 165 mm. Add 5 mm clearance for a pad height of 170 mm. Link 8 must reach 310 mm. The solver returns seven joint angles in radians for MoveIt to plan and execute.')
start('How MoveIt controls the Panda','Trace   /   Planning and execution')
h('The task loop • scripts/stack')
snippet('scripts/stack',87,100)
p('n counts from zero. The pickup ID i decreases from 3 to 1 while the destination layer increases from 1 to 3. CLEAR places the pad faces 285 mm above the table. Even the underside of a carried tire clears the 190 mm bin rim on a level transfer.')
h('The request • tire_cell/motion.py')
snippet('tire_cell/motion.py',91,96)
p('execute(q) sends seven joint constraints with ±0.0005 rad tolerance to /move_action. MoveIt plans from measured joint positions using OMPL RRTConnect, checks bounds and collisions, adds time stamps and validates the trajectory. The velocity and acceleration scales limit the requested motion relative to configured limits.')
p('The MoveIt controller manager sends FollowJointTrajectory to panda_arm_controller. Gazebo’s ros2_control plugin applies position commands to seven simulated joints. The controller returns an action result. A rejected or failed plan stops the sequence.')
h('What is in the collision model?')
p('scene() submits platform and bin geometry through /apply_planning_scene. During carrying it adds a cylindrical envelope to panda_link8. The simulation handles individual loose tires. MoveIt has no camera-based occupancy map or live obstacle detection in this project.')

start('Pick, carry and release','Trace   /   Simulation physics')
h('Engage the tool • plugins/grip.cpp')
p('The stack node sends a tire ID through /grip. A Gazebo Transport callback records the latest command. PreUpdate processes it on the physics thread once every 20 simulation iterations. With a 2 ms physics step the nominal feedback interval is 40 ms.')
snippet('plugins/grip.cpp',52,58)
p('Gazebo folds fixed wrist geometry into link 7. The expected tire center is 107 mm of flange extension, 140 mm of tool length and 20 mm of tire half-thickness along the wrist axis. A fixed joint can engage only when the selected center is within 12 mm and the tool is empty.')
h('Release into the bin')
p('Command 0 removes the joint. Gazebo integrates the falling tire and contact with the floor or previous tire. A 7 mm pad clearance at release exceeds the 5 mm pickup gap by 2 mm. The final position comes from Gazebo feedback.')
rows([('Layer 1 • tire 3','Pickup pad 170 mm. Release pad 92 mm. Expected center 65 mm.'),('Layer 2 • tire 2','Pickup pad 130 mm. Release pad 132 mm. Expected center 105 mm.'),('Layer 3 • tire 1','Pickup pad 90 mm. Release pad 172 mm. Expected center 145 mm.')],113)
h('Simulation assumptions')
p('The visible tire uses a ring mesh with recessed tread. Four box segments approximate the collision surface. Each rigid body weighs 0.28 kg. The tool represents an idealized lifting fixture. A real tire can bend, slip or lose suction. The simplified link inertias and pickup test cannot establish real payload performance.')

start('Read the live ROS graph','Trace   /   rqt_graph')
code('''cd ~/Tire_Workspace
source setup.bash
rqt_graph''')
photo('graph','03   /   Live ROS graph captured during the simulation. Open docs/graph.png for a full-size view.',494)
p('Choose Nodes/Topics (all) and click Refresh after the controllers start. Enable Fit. Clear Dead sinks and Leaf topics to see endpoints. Use the filter /tire_stack to focus on the task. Generated listener names may change on every launch.')
rows([('Command and status','/operator_panel sends String commands on /operation. /tire_stack returns the mode, count and phase on /task.'),('Grasp and feedback','/ros_gz_bridge carries Int32 /grip to Gazebo and String /tires back. The first field is the held ID, followed by XYZ triples for tires 1, 2 and 3.'),('Robot state','/joint_state_broadcaster publishes /joint_states. /robot_state_publisher uses the URDF to publish /tf and /tf_static. /clock carries Gazebo time.'),('Action connections','MoveIt and controller actions may be grouped or hidden. Inspect them separately with ros2 action list and ros2 action info /move_action.')],131)
p('Gazebo Transport and physics entities run outside the ROS graph. Trace the bridge boundary with gz topic -l from a sourced terminal.')

start('Verify the three placements','Verify   /   Measured results')
photo('result','04   /   Completed automatic batch. The lifting head is clear of the stack.',350)
h('Repeat the acceptance test')
p('Start the default three-tire launch. In a second sourced terminal run the following checks. The geometry check also works offline. The live check waits up to 150 seconds for completion and reads the held ID and all three XYZ triples.')
code('''python3 tests/check.py
python3 tests/verify_run.py''')
h('Recorded result • metres')
code((D/'acceptance.txt').read_text())
p('The automatic run completed 17 successful MoveIt motions in about 30 seconds from the first approach to final retreat. Startup time is separate. Timing varies by machine. See docs/verified-run.log for the task events.')
p('After each release, verify() requires ten consecutive new samples with every placed center within 34 mm on both horizontal axes and 6 mm vertically. A failed check raises a fault. Count increases only after this check. The test establishes center positions, not mechanical stability under disturbance.')

start('Troubleshoot and explain the demo','Verify   /   Reference')
rows([('Package missing','Check pwd and ros2 pkg prefix tire_cell. Run bash build.bash and source setup.bash again in ~/Tire_Workspace.'),('No messages','Check echo $ROS_DOMAIN_ID in each shell. This project defaults to 53. Source setup.bash in every terminal and avoid launching a second copy.'),('Waiting for controllers','Run ros2 action list. Look for /move_action and /panda_arm_controller/follow_joint_trajectory. Inspect earlier Gazebo or plugin errors.'),('No 3D sensor plugin','The MoveIt octomap monitor may log this at startup. Fixed collision geometry comes from /apply_planning_scene. There is no depth sensor in the world.'),('GUI config warning','The local overlay can log a failed default GUI config copy. The launch supplies config/view.config directly. Verify the 3D view appears. Use gui:=false for server-only testing.'),('Motion rejected','Read the MoveIt collision pair and error code. Check target height, joint bounds and the payload envelope. Keep collision checking enabled.'),('Grip timeout','Inspect /tires and /grip. Check the selected tire is uppermost and the expected center is within 12 mm. Restart for a known initial state.'),('Shutdown message','On this installation move_group sometimes takes longer than five seconds to exit. Launch then sends SIGTERM. Wait for the prompt before restarting.')],141)
h('Useful inspection commands')
code('''ros2 topic hz /joint_states
ros2 topic echo /task --once
ros2 action info /panda_arm_controller/follow_joint_trajectory
ros2 run tf2_ros tf2_echo panda_link0 panda_link8
ros2 service list | grep planning_scene''')
h('A short demonstration')
p('Use manual mode to explain why the highest tire goes first. Step through approach and grip. Show the held ID changing on /tires. Switch to automatic and watch the feed shrink as the stack rises. Finish by checking the three measured Z coordinates.')
print(number,y)
assert y>35
c.save()
