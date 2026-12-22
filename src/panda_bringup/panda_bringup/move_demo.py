"""Find the cubes with the camera, then put the blue cube in the tray."""
import sys

from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import PointStamped, Pose
from linkattacher_msgs.srv import AttachLink, DetachLink
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

JOINTS = [f'panda_joint{i}' for i in range(1, 8)]
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]

TABLE_HEIGHT = 0.75  # must match worlds/table_cubes.world
CUBE_SIZE = 0.04

# The tray, as placed in worlds/table_cubes.world
TRAY_X, TRAY_Y = 0.3, -0.28
TRAY_INNER = 0.18  # inside width
TRAY_WALL = 0.01
TRAY_HEIGHT = 0.03
TRAY_FLOOR = 0.005

# The fingertips are about 0.11 m below panda_link8
GRASP_OFFSET = 0.10  # height of panda_link8 above the centre of the held cube
HOVER_HEIGHT = 0.12  # how far to stay above before going down and after lifting

FINGERS = ['right', 'left']  # one gripper controller per finger
OPEN = 0.04
CLOSED = 0.022  # a little wider than half a cube; the link attacher does the holding


class MoveDemo(Node):

    def __init__(self):
        super().__init__('move_demo')
        self.scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.cartesian = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.execute = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.move_group = ActionClient(self, MoveGroup, 'move_action')
        self.controller = ActionClient(
            self, FollowJointTrajectory, 'panda_arm_controller/follow_joint_trajectory')
        self.grippers = [
            ActionClient(self, GripperCommand, f'panda_gripper_controller_{side}/gripper_cmd')
            for side in FINGERS]
        self.attach = self.create_client(AttachLink, 'ATTACHLINK')
        self.detach = self.create_client(DetachLink, 'DETACHLINK')

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def wait_for_robot(self):
        """Gazebo can take a while to spawn the robot and start its controller."""
        self.get_logger().info('Waiting for the arm controller')
        for client in [self.controller, *self.grippers]:
            client.wait_for_server()
        # Give move_group a moment to connect to them and receive joint states
        self.pause(3.0)

    def pause(self, seconds):
        end = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def detect_cube(self, color, timeout=15.0, samples=5):
        """Return the centre of the cube as reported by cube_detector, or None."""
        points = []
        subscription = self.create_subscription(
            PointStamped, f'cube_position/{color}',
            lambda msg: points.append((msg.point.x, msg.point.y, msg.point.z)), 10)
        end = self.get_clock().now().nanoseconds + int(timeout * 1e9)
        while len(points) < samples and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_subscription(subscription)

        if len(points) < samples:
            self.get_logger().error(f'The camera does not see the {color} cube')
            return None
        x, y, z = (sorted(axis)[len(axis) // 2] for axis in zip(*points))
        self.get_logger().info(f'Camera sees the {color} cube at x={x:.3f} y={y:.3f}')
        return x, y, z

    def add_obstacles(self):
        """Tell MoveIt about the table and the tray so that it plans around them."""
        def box(name, center, size):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = center
            shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))
            item = CollisionObject(
                id=name, primitives=[shape], primitive_poses=[pose],
                operation=CollisionObject.ADD)
            item.header.frame_id = 'world'
            return item

        outer = TRAY_INNER + 2 * TRAY_WALL
        offset = (TRAY_INNER + TRAY_WALL) / 2
        wall_z = TABLE_HEIGHT + TRAY_HEIGHT / 2
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [
            # 5 mm below the real surface so the robot base does not count as a collision
            box('table', (0.4, 0.0, TABLE_HEIGHT - 0.03), (1.2, 0.8, 0.05)),
            box('tray_floor', (TRAY_X, TRAY_Y, TABLE_HEIGHT + TRAY_FLOOR / 2),
                (outer, outer, TRAY_FLOOR)),
            box('tray_front', (TRAY_X + offset, TRAY_Y, wall_z), (TRAY_WALL, outer, TRAY_HEIGHT)),
            box('tray_back', (TRAY_X - offset, TRAY_Y, wall_z), (TRAY_WALL, outer, TRAY_HEIGHT)),
            box('tray_left', (TRAY_X, TRAY_Y + offset, wall_z),
                (TRAY_INNER, TRAY_WALL, TRAY_HEIGHT)),
            box('tray_right', (TRAY_X, TRAY_Y - offset, wall_z),
                (TRAY_INNER, TRAY_WALL, TRAY_HEIGHT)),
        ]
        self.scene.wait_for_service()
        return self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=scene))).success

    def move_straight(self, label, x, y, z):
        """Move panda_link8 in a straight line to (x, y, z), hand pointing down."""
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        # Pointing down and turned -45 degrees, so the fingers close square on the cube faces
        pose.orientation.x = 0.92388
        pose.orientation.y = -0.38268
        pose.orientation.w = 0.0

        request = GetCartesianPath.Request(
            group_name='panda_arm', link_name='panda_link8', waypoints=[pose],
            max_step=0.01, jump_threshold=5.0, avoid_collisions=True)
        request.header.frame_id = 'world'
        request.start_state.is_diff = True

        self.get_logger().info(f'Moving to "{label}"')
        self.cartesian.wait_for_service()
        response = self.wait(self.cartesian.call_async(request))
        if response.fraction < 0.999:
            self.get_logger().error(f'No straight path to "{label}"')
            return False

        # The path is timed for full speed, so slow it down
        slow = 3.0
        for point in response.solution.joint_trajectory.points:
            t = (point.time_from_start.sec + point.time_from_start.nanosec * 1e-9) * slow
            point.time_from_start.sec = int(t)
            point.time_from_start.nanosec = int((t % 1) * 1e9)
            point.velocities = [v / slow for v in point.velocities]
            point.accelerations = [a / slow**2 for a in point.accelerations]

        self.execute.wait_for_server()
        handle = self.wait(self.execute.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=response.solution)))
        if not handle.accepted:
            self.get_logger().error('Trajectory rejected')
            return False
        code = self.wait(handle.get_result_async()).result.error_code.val
        if code != 1:
            self.get_logger().error(f'Failed to reach "{label}", MoveIt error code {code}')
            return False
        return True

    def move_to(self, name, positions):
        """Plan to the joint positions and execute the plan."""
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'panda_arm'
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        request.start_state.is_diff = True
        request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=joint, position=value,
                            tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for joint, value in zip(JOINTS, positions)])]

        self.get_logger().info(f'Moving to "{name}"')
        self.move_group.wait_for_server()
        handle = self.wait(self.move_group.send_goal_async(goal))
        if not handle.accepted:
            self.get_logger().error('Goal rejected')
            return False
        code = self.wait(handle.get_result_async()).result.error_code.val
        if code != 1:
            self.get_logger().error(f'Failed to reach "{name}", MoveIt error code {code}')
            return False
        return True

    def move_gripper(self, position):
        handles = []
        for client in self.grippers:
            goal = GripperCommand.Goal()
            goal.command.position = position
            goal.command.max_effort = 5.0
            handles.append(self.wait(client.send_goal_async(goal)))
        if not all(handle.accepted for handle in handles):
            self.get_logger().error('Gripper goal rejected')
            return False
        for handle in handles:
            self.wait(handle.get_result_async())
        self.pause(1.0)  # the result can arrive before the fingers stop
        return True

    def set_attached(self, cube, attached):
        """Fix the cube to the hand in Gazebo, or release it."""
        client = self.attach if attached else self.detach
        request = client.srv_type.Request(
            model1_name='panda', link1_name='panda_link7',
            model2_name=cube, link2_name='link')
        client.wait_for_service()
        response = self.wait(client.call_async(request))
        if not response.success:
            self.get_logger().error(response.message)
        return response.success

    def go_down_and_up(self, label, x, y, z, action):
        """Move above (x, y, z), go down, run the action and go back up."""
        above = (x, y, z + HOVER_HEIGHT)
        return (self.move_straight(f'above {label}', *above)
                and self.move_straight(label, x, y, z)
                and action()
                and self.move_straight(f'above {label}', *above))

    def pick_and_place(self, cube, start, target):
        """Pick up the cube at start and put it down with its centre at target."""
        def grab():
            return self.move_gripper(CLOSED) and self.set_attached(cube, True)

        def release():
            return self.set_attached(cube, False) and self.move_gripper(OPEN)

        x, y, z = start
        tx, ty, tz = target
        return (self.move_gripper(OPEN)
                and self.go_down_and_up(cube, x, y, z + GRASP_OFFSET, grab)
                and self.go_down_and_up('target', tx, ty, tz + GRASP_OFFSET, release))


def main():
    rclpy.init()
    node = MoveDemo()
    node.wait_for_robot()
    ok = node.add_obstacles() and node.move_to('ready', READY)
    blue = node.detect_cube('blue') if ok else None
    # Resting on the tray floor, plus 2 mm so it is not pushed into it
    in_tray = (TRAY_X, TRAY_Y, TABLE_HEIGHT + TRAY_FLOOR + CUBE_SIZE / 2 + 0.002)
    ok = bool(blue) and node.pick_and_place('blue_cube', blue, in_tray)
    ok = ok and node.move_to('ready', READY)
    node.get_logger().info('Done' if ok else 'Stopped after a failure')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
