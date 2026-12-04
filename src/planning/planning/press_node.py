"""/button_command -> hover over button -> straight down -> straight up -> home.

dry_run is on by default: it plans every segment but never moves the arm.
Commands that arrive while a press is running are dropped.
"""
import copy

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32

from planning.motion import Motion, make_pose
from planning.press_geometry import button_topic, press_heights


def end_state(trajectory):
    js = JointState()
    js.name = list(trajectory.joint_names)
    js.position = list(trajectory.points[-1].positions)
    return js


class PressNode(Node):
    def __init__(self, name='press', commands=True):
        super().__init__(name)
        if commands:
            self.declare_parameter('dry_run', True)
        self.declare_parameter('num_buttons', 3)
        self.declare_parameter('tool_length', 0.17)  # tool0 to fingertip, MEASURE
        self.declare_parameter('hover', 0.05)
        self.declare_parameter('depth', 0.003)
        self.declare_parameter('travel_speed', 0.3)
        self.declare_parameter('press_speed', 0.15)

        self.joints = None
        self.home = None
        self.buttons = {}
        self.pending = None
        self.busy = False
        self.failed = False
        self.create_subscription(JointState, '/joint_states', self.on_joints, 1)
        if commands:
            self.create_subscription(Int32, '/button_command', self.on_command, 10)
        for n in range(1, self.param('num_buttons') + 1):
            self.create_subscription(
                PointStamped, button_topic(n),
                lambda msg, n=n: self.buttons.__setitem__(n, msg.point), 1)

    def param(self, name):
        return self.get_parameter(name).value

    def on_joints(self, msg):
        self.joints = msg
        if self.home is None:
            self.home = copy.deepcopy(msg)  # observation pose: marker must be visible here

    def on_command(self, msg):
        self.accept(msg.data)

    def accept(self, job):
        if self.busy or self.pending is not None:
            self.get_logger().warn(f'Busy, dropping {job}')
        elif self.failed:
            self.get_logger().error('Stopped after a failed motion. Check the arm and restart.')
        else:
            self.pending = job

    def run_job(self, motion, job):
        self.press(motion, job)

    def press(self, motion, n):
        if self.joints is None or n not in self.buttons:
            self.get_logger().warn(f'No joint state or position for button {n}')
            return
        p = self.buttons[n]
        hover_z, down_z = press_heights(p.z, self.param('tool_length'),
                                        self.param('hover'), self.param('depth'))
        hover, down = make_pose(p.x, p.y, hover_z), make_pose(p.x, p.y, down_z)
        travel, speed = self.param('travel_speed'), self.param('press_speed')

        # Plan the whole press before moving, so we never get stuck halfway.
        goal = motion.solve_ik(self.joints, hover)
        to_hover = goal and motion.plan_joints(self.joints, goal, travel)
        push = to_hover and motion.plan_line(end_state(to_hover), down, speed)
        lift = push and motion.plan_line(end_state(push), hover, speed)
        back = lift and motion.plan_joints(end_state(lift), self.home, travel)
        if not back:
            self.get_logger().error(f'Planning failed for button {n}, not moving')
            return
        if self.param('dry_run'):
            self.get_logger().info(f'[dry run] button {n} plans OK (hover z={hover_z:.3f})')
            return
        for label, traj in [('hover', to_hover), ('press', push), ('lift', lift), ('home', back)]:
            if not motion.execute(traj):
                self.failed = True
                self.get_logger().error(f'Execution failed during {label}')
                return
        self.get_logger().info(f'Pressed button {n}')


def run(node_class, args=None):
    """Jobs run here in the main loop, because Motion calls block."""
    rclpy.init(args=args)
    node = node_class()
    try:
        motion = Motion(node)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.pending is None:
                continue
            job, node.pending, node.busy = node.pending, None, True
            try:
                node.run_job(motion, job)
            except ValueError as exc:
                node.get_logger().error(str(exc))
            # jobs queued while we were busy are delivered now and dropped
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.0)
            node.busy = False
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None):
    run(PressNode, args)
