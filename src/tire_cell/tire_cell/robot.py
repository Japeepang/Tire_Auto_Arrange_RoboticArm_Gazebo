"""Build a Panda with the original parallel-jaw hand and Gazebo hardware."""

from xml.etree import ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_path as share
from .geometry import CONFIG, URDF, MODEL, JOINTS, CLEAR, PICK, HANDS, SLIDES, OPEN, pose


def robot_xml(with_pivot=False):
    root = ET.parse(URDF).getroot()
    # Command both stock finger joints explicitly through ros2_control.
    second = root.find("joint[@name='panda_finger_joint2']")
    second.remove(second.find("mimic"))
    for mesh in root.iter("mesh"):
        mesh.set(
            "filename", mesh.get("filename").replace("package://" + MODEL.name, MODEL.as_uri())
        )
    for link in root.findall("link"):
        if link.get("name") == "panda_link0":
            collision = link.find("collision")
            collision.clear()
            ET.SubElement(collision, "origin", xyz="0 0 .05")
            ET.SubElement(
                ET.SubElement(collision, "geometry"), "cylinder", radius=".075", length=".098"
            )
        link.append(
            ET.fromstring(
                """<inertial><mass value="1"/>
          <inertia ixx="0.008" iyy="0.008" izz="0.008" ixy="0" ixz="0" iyz="0"/></inertial>"""
            )
        )
    ET.SubElement(root, "link", name="world")
    root.append(
        ET.fromstring(
            '<joint type="fixed" name="mount"><parent link="world"/><child link="panda_link0"/></joint>'
        )
    )
    for name in HANDS:
        finger = root.find(f"link[@name='{name}']")
        finger.find("inertial/mass").set("value", "0.03")
        # Keep the Panda visual mesh. Recess the rigid collision back behind
        # the compliant pad to clear the corners of the tread contact boxes.
        collision = finger.find("collision")
        collision.find("geometry").clear()
        ET.SubElement(collision.find("geometry"), "box", size=".017 .009 .050")
        sign = 1 if name == HANDS[0] else -1
        origin = collision.find("origin")
        if origin is None:
            origin = ET.SubElement(collision, "origin")
        origin.set("xyz", f"0 {sign * .016} .026")
    if with_pivot:
        # Gazebo-only hinge at the pinch point, tangent to the tread.
        root.append(ET.fromstring("""
            <link name="rim_pin"><inertial><mass value="0.025"/>
            <inertia ixx="0.0005" iyy="0.0005" izz="0.0005"
                     ixy="0" ixz="0" iyz="0"/></inertial></link>"""))
        root.append(ET.fromstring("""
            <joint name="rim_hinge" type="revolute">
              <parent link="panda_hand"/><child link="rim_pin"/>
              <origin xyz="0 0 0.100"/><axis xyz="-1 0 0"/>
              <limit lower="-0.6" upper="2.55" effort="12" velocity="18"/>
              <dynamics damping="0.052" friction="0"/>
            </joint>"""))
    control = ET.SubElement(root, "ros2_control", name="Gazebo", type="system")
    ET.SubElement(ET.SubElement(control, "hardware"), "plugin").text = (
        "gz_ros2_control/GazeboSimSystem"
    )
    for name, angle in zip(JOINTS + SLIDES, pose(PICK, CLEAR) + [OPEN, OPEN]):
        j = ET.SubElement(control, "joint", name=name)
        ET.SubElement(j, "command_interface", name="position")
        state = ET.SubElement(j, "state_interface", name="position")
        ET.SubElement(state, "param", name="initial_value").text = str(angle)
        ET.SubElement(j, "state_interface", name="velocity")
    plugin = ET.SubElement(
        ET.SubElement(root, "gazebo"),
        "plugin",
        filename="libgz_ros2_control-system.so",
        name="gz_ros2_control::GazeboSimROS2ControlPlugin",
    )
    ET.SubElement(plugin, "parameters").text = str(
        share("tire_cell") / "config/controllers.yaml"
    )
    return ET.tostring(root, encoding="unicode")


def planning():
    srdf = ET.parse(CONFIG / "panda.srdf").getroot()
    for e in list(srdf):
        if e.tag == "group" and e.get("name") == "panda_arm":
            continue
        if e.tag == "disable_collisions" and all(
            "panda_link" in e.get(k) for k in ("link1", "link2")
        ):
            continue
        srdf.remove(e)
    ET.SubElement(
        srdf, "disable_collisions", link1="panda_link7", link2="panda_link8", reason="Adjacent"
    )

    for parent, child in [("panda_link7", "panda_hand"), ("panda_link8", "panda_hand"),
                          *(("panda_hand", finger) for finger in HANDS)]:
        ET.SubElement(srdf, "disable_collisions", link1=parent, link2=child,
                      reason="Adjacent")

    def config(name):
        return yaml.safe_load((CONFIG / name).read_text())

    return dict(
        robot_description_semantic=ET.tostring(srdf, encoding="unicode"),
        robot_description_kinematics=config("kinematics.yaml"),
        robot_description_planning=config("joint_limits.yaml"),
        planning_pipelines=["ompl"],
        default_planning_pipeline="ompl",
        ompl=dict(
            planning_plugins=["ompl_interface/OMPLPlanner"],
            request_adapters=[
                "default_planning_request_adapters/CheckStartStateBounds",
                "default_planning_request_adapters/CheckStartStateCollision",
            ],
            response_adapters=[
                "default_planning_response_adapters/AddTimeOptimalParameterization",
                "default_planning_response_adapters/ValidateSolution",
            ],
            planner_configs={"RRTConnect": {"type": "geometric::RRTConnect"}},
            panda_arm={"planner_configs": ["RRTConnect"]},
        ),
        **config("moveit_controllers.yaml"),
    )
