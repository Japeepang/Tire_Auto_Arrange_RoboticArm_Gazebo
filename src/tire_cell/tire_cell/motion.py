"""ROS interfaces for the MoveIt planning scene and plan-and-execute action."""

import time
import rclpy
from math import dist, sin, cos
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Int32, String
from .geometry import JOINTS, RADIUS, PAD, SECTION, HANDS, SLIDES, OPEN, CLOSED, RIM, X, Y, DECK
from .world import fixtures


def obstacle(name, xyz, dimensions, frame="world", kind=SolidPrimitive.BOX, yaw=0.0, pitch=0.0):
    obj = CollisionObject(id=name)
    obj.header.frame_id = frame
    p = Pose()
    sy, cy = sin(yaw / 2), cos(yaw / 2)
    sp, cp = sin(pitch / 2), cos(pitch / 2)
    p.orientation.x, p.orientation.y = -sy * sp, cy * sp
    p.orientation.z, p.orientation.w = sy * cp, cy * cp
    p.position.x, p.position.y, p.position.z = map(float, xyz)
    obj.primitives = [SolidPrimitive(type=kind, dimensions=list(dimensions))]
    obj.primitive_poses = [p]
    return obj


class Motion(Node):
    def __init__(self):
        super().__init__("tire_stack")
        self.move = ActionClient(self, MoveGroup, "/move_action")
        self.path = ActionClient(self, FollowJointTrajectory,
                                 "/panda_arm_controller/follow_joint_trajectory")
        self.hands = ActionClient(self, FollowJointTrajectory,
                                  "/hand_controller/follow_joint_trajectory")
        self.apply = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.grip = self.create_publisher(Int32, "/grip", 5)
        self.status = self.create_publisher(String, "/task", 5)
        self.create_subscription(String, "/tires", self.feedback, 1)
        self.positions = {}
        self.held = 0
        self.sample = 0

    def feedback(self, msg):
        values = list(map(float, msg.data.split()))
        self.held = int(values[0])
        self.positions = {i + 1: values[1 + 3 * i : 4 + 3 * i] for i in range((len(values) - 1) // 3)}
        self.sample += 1

    def wait(self, condition, seconds, label):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > deadline:
                raise RuntimeError("Timeout waiting for " + label)
            rclpy.spin_once(self, timeout_sec=0.05)

    def scene(self, carrying=None, target=None, stored=None, hanging=False):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [
            obstacle(n, p, s, yaw=yaw, pitch=pitch,
                     kind=SolidPrimitive.CYLINDER if len(s) == 2 else SolidPrimitive.BOX)
            for n, p, s, _, yaw, pitch in fixtures()
        ]
        if stored is not None:
            objects = scene.world.collision_objects
            if stored:
                height = stored * SECTION
                objects.append(obstacle("stored", (X, Y, DECK + height / 2),
                                        [height, RADIUS], kind=SolidPrimitive.CYLINDER))
            else:
                objects.append(CollisionObject(id="stored", operation=CollisionObject.REMOVE))
        if target is not None:
            # Pick in descending ID order. Keep the other loose tires in MoveIt.
            for i in range(1, target):
                scene.world.collision_objects.append(
                    obstacle(f"loose{i}", self.positions[i], [SECTION, RADIUS],
                             kind=SolidPrimitive.CYLINDER)
                )
            if target < len(self.positions):
                scene.world.collision_objects.append(
                    CollisionObject(id=f"loose{target}", operation=CollisionObject.REMOVE)
                )
        tool = "panda_hand"
        load = obstacle(
            "payload",
            (0, -RIM, PAD - 0.003),
            [SECTION, RADIUS],
            tool,
            SolidPrimitive.CYLINDER,
        )
        if hanging:
            # Hanging tire extends below the pinch point, normal along hand Y.
            p = load.primitive_poses[0]
            p.position.y = 0.0
            p.position.z = PAD + RIM
            p.orientation.x = 2 ** -0.5
            p.orientation.w = 2 ** -0.5
        if not carrying:
            load.operation = CollisionObject.REMOVE
        if carrying is not None:
            scene.robot_state.attached_collision_objects = [
                AttachedCollisionObject(link_name=tool, object=load, touch_links=[tool, *HANDS])
            ]
        self.apply_scene(scene)
        if carrying is False:
            # Remove the stale detached cylinder so the inside finger can withdraw.
            remove = PlanningScene(is_diff=True)
            remove.robot_state.is_diff = True
            remove.world.collision_objects = [
                CollisionObject(id="payload", operation=CollisionObject.REMOVE)
            ]
            self.apply_scene(remove)

    def apply_scene(self, scene):
        future = self.apply.call_async(ApplyPlanningScene.Request(scene=scene))
        self.wait(future.done, 8, "MoveIt scene")
        if not future.result().success:
            raise RuntimeError("Planning scene update failed")

    def move_fingers(self, close):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = SLIDES
        if not close:
            # A 3.5 mm opening error still leaves a 67 mm gap, above release span.
            goal.goal_tolerance = [JointTolerance(name=j, position=.0035) for j in SLIDES]
        point = JointTrajectoryPoint(positions=[CLOSED if close else OPEN] * 2)
        point.time_from_start.nanosec = 700_000_000
        goal.trajectory.points = [point]
        sent = self.hands.send_goal_async(goal)
        self.wait(sent.done, 5, "hand controller")
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError("Hand trajectory rejected")
        result = handle.get_result_async()
        self.wait(result.done, 30, "hand motion")
        response = result.result().result
        if response.error_code != 0:
            raise RuntimeError(f"Hand motion failed: {response.error_string}")

    def follow_arc(self, points):
        """Follow the contact path without a free-space planner shortcut."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for i, q in enumerate(points):
            point = JointTrajectoryPoint(positions=q)
            ns = (i + 1) * 75_000_000
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(ns, 10**9)
            goal.trajectory.points.append(point)
        # Keep the nearest measured waypoint for Stop / Resume. Replaying
        # the beginning of the arc would pull a resting tire back upright.
        self.arc_index = 0

        def progress(msg):
            state = msg.feedback
            joints = dict(zip(state.joint_names, state.actual.positions))
            if all(name in joints for name in JOINTS):
                actual = [joints[name] for name in JOINTS]
                self.arc_index = min(range(len(points)), key=lambda i: dist(points[i], actual))

        sent = self.path.send_goal_async(goal, feedback_callback=progress)
        self.wait(sent.done, 5, "placement trajectory")
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError("Placement trajectory rejected")
        result = handle.get_result_async()
        try:
            self.wait(lambda: result.done() or self.stop_requested, 120, "placement")
        except RuntimeError:
            handle.cancel_goal_async()
            raise
        if not result.done():
            handle.cancel_goal_async()
            self.wait(result.done, 12, "placement cancellation")
            return False
        response = result.result().result
        if response.error_code != 0:
            raise RuntimeError(f"Placement failed: {response.error_string}")
        return True

    def execute(self, q):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "panda_arm"
        req.workspace_parameters.header.frame_id = "world"
        req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y = -1.5
        req.workspace_parameters.min_corner.z = -0.1
        req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y = 1.5
        req.workspace_parameters.max_corner.z = 1.5
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnect"
        req.allowed_planning_time = 4.0
        req.num_planning_attempts = 3
        req.max_velocity_scaling_factor = 0.42
        req.max_acceleration_scaling_factor = 0.35
        req.start_state.is_diff = True
        req.goal_constraints = [
            Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=n,
                        position=v,
                        tolerance_above=0.0005,
                        tolerance_below=0.0005,
                        weight=1.0,
                    )
                    for n, v in zip(JOINTS, q)
                ]
            )
        ]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        sent = self.move.send_goal_async(goal)
        self.wait(sent.done, 10, "goal acceptance")
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError("MoveIt rejected motion")
        result = handle.get_result_async()
        try:
            self.wait(lambda: result.done() or self.stop_requested, 90, "arm motion")
        except RuntimeError:
            handle.cancel_goal_async()
            raise
        if not result.done():
            handle.cancel_goal_async()
            self.wait(result.done, 12, "motion cancellation")
            return False
        code = result.result().result.error_code.val
        if code != 1:
            raise RuntimeError(f"MoveIt error {code}")
        return True
