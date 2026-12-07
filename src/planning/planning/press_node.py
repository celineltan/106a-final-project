"""/button_command -> hover over button -> straight down -> straight up -> home.

MOVES THE ARM by default. -p dry_run:=true plans every segment without moving.
Start with the gripper open. It closes before motion and reopens after success.
Commands that arrive while a press is running are dropped.
"""
import copy
import math
import time
from collections import deque
from pathlib import Path
from statistics import median

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32
from std_srvs.srv import Trigger

from planning.motion import Motion, make_pose
from planning.press_geometry import MAX_PRESS_DEPTH, button_topic, press_heights

FORCE_FRESHNESS = 0.15  # seconds


def end_state(trajectory):
    js = JointState()
    js.name = list(trajectory.joint_names)
    js.position = list(trajectory.points[-1].positions)
    return js


class PressNode(Node):
    def __init__(self, name='press', commands=True):
        super().__init__(name)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('num_buttons', 8)
        self.declare_parameter('tool_length', 0.17)  # tool0 to fingertip, MEASURE
        self.declare_parameter('hover', 0.012)
        self.declare_parameter('depth', 0.028)
        # fine correction added to every detected button, base_link meters
        self.declare_parameter('x_offset', 0.0)
        self.declare_parameter('y_offset', 0.0)
        self.declare_parameter('z_offset', 0.0)
        self.declare_parameter('close_gripper', True)
        self.declare_parameter('travel_speed', 0.85)
        self.declare_parameter('press_speed', 0.20)
        default_workspace = Path(get_package_share_directory('planning')) / 'config' / 'colors.yaml'
        self.declare_parameter('workspace_config', str(default_workspace))
        with Path(self.param('workspace_config')).open(encoding='utf-8') as config:
            workspace = yaml.safe_load(config)['workspace']
        self.workspace = {}
        for axis in ('x', 'y', 'z'):
            low, high = workspace[axis]
            if not (math.isfinite(low) and math.isfinite(high) and low < high):
                raise ValueError(f'Invalid table workspace bounds for {axis}')
            self.workspace[axis] = (low, high)

        self.joints = None
        self.home = None
        self.buttons = {}
        self.pending = None
        self.busy = False
        self.failed = False
        self.gripper = self.create_client(Trigger, '/toggle_gripper')
        self.create_subscription(JointState, '/joint_states', self.on_joints, 1)
        if commands:
            self.declare_parameter('force_threshold', 1.5)  # newtons; zero disables
            self.declare_parameter('force_extra_depth', 0.005)
            self.declare_parameter('force_topic', '/force_torque_sensor_broadcaster/ft_data')
            self.force_samples = deque(maxlen=256)
            self.create_subscription(
                WrenchStamped, self.param('force_topic'), self.on_force,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(Int32, '/button_command', self.on_command, 10)
        for n in range(1, self.param('num_buttons') + 1):
            self.create_subscription(
                PointStamped, button_topic(n),
                lambda msg, n=n: self.on_button(n, msg), 1)

    def param(self, name):
        return self.get_parameter(name).value

    def on_joints(self, msg):
        self.joints = msg
        if self.home is None:
            self.home = copy.deepcopy(msg)  # observation pose: marker must be visible here

    def on_command(self, msg):
        self.accept(msg.data)

    def on_button(self, n, msg):
        if msg.header.frame_id != 'base_link':
            self.buttons.pop(n, None)
            self.get_logger().warn(
                f'Ignoring button {n} in frame {msg.header.frame_id!r}; expected base_link',
                throttle_duration_sec=3.0)
            return
        self.buttons[n] = msg.point

    def on_force(self, msg):
        f = msg.wrench.force
        self.force_samples.append((time.monotonic(), msg.header.frame_id, (f.x, f.y, f.z)))

    def force_baseline(self):
        """Collect stationary samples, using the median to reject isolated spikes."""
        self.force_samples.clear()
        deadline = time.monotonic() + 0.25
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
        if len(self.force_samples) < 5:
            return None
        stamp, frame, _ = self.force_samples[-1]
        if not frame or time.monotonic() - stamp > FORCE_FRESHNESS:
            return None
        if any(name != frame or not all(map(math.isfinite, force))
               for _, name, force in self.force_samples):
            return None
        return frame, tuple(median(axis) for axis in zip(*(f for _, _, f in self.force_samples)))

    def accept(self, job):
        if self.busy or self.pending is not None:
            self.get_logger().warn(f'Busy, dropping {job}')
        elif self.failed:
            self.get_logger().error('Stopped after a failed motion. Check the arm and restart.')
        else:
            self.pending = job

    def run_job(self, motion, job):
        self.press(motion, job)

    def target(self, n):
        """Validate the corrected button position against the table workspace."""
        p = self.buttons[n]
        target = Point(x=p.x + self.param('x_offset'), y=p.y + self.param('y_offset'),
                       z=p.z + self.param('z_offset'))
        for axis, (low, high) in self.workspace.items():
            value = getattr(target, axis)
            if not low <= value <= high:
                raise ValueError(
                    f'Button {n} is outside the table workspace: '
                    f'{axis}={value:.3f} m, expected [{low:.3f}, {high:.3f}] m in base_link')
        return target

    def toggle_gripper(self, action):
        """Toggle once and wait for the fingers to move."""
        if not self.param('close_gripper'):
            return
        if not self.gripper.wait_for_service(timeout_sec=5.0):
            if action == 'open':
                self.failed = True
            raise ValueError(f'Cannot {action} gripper: /toggle_gripper is unavailable')
        future = self.gripper.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.cancelled() or future.exception() is not None:
            self.failed = True
            raise ValueError(f'Gripper {action} was not confirmed. Check it and restart.')
        response = future.result()
        if not response.success:
            self.failed = True
            raise ValueError(f'Gripper {action} failed: {response.message}. Check it and restart.')
        deadline = time.monotonic() + 2.0  # let the fingers finish moving
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

    def button_heights(self, n, target):
        tool = self.param('tool_length')
        depth = self.param('depth')
        hover_z, down_z = press_heights(target.z, tool, self.param('hover'), depth)
        self.get_logger().info(
            f'Button {n}: detected z={self.buttons[n].z:.4f} m, '
            f'corrected z={target.z:.4f} m, nominal fingertip z={down_z - tool:.4f} m, '
            f'press tool0 z={down_z:.4f} m (tool length={tool:.4f} m, depth={depth:.4f} m)')
        return hover_z, down_z

    def press(self, motion, n):
        if self.joints is None or n not in self.buttons:
            self.get_logger().warn(f'No joint state or position for button {n}')
            return
        p = self.target(n)
        hover_z, down_z = self.button_heights(n, p)
        threshold = self.param('force_threshold')
        if not math.isfinite(threshold) or threshold < 0.0:
            raise ValueError('force_threshold must be finite and nonnegative')
        if threshold > 0.0:
            self.press_with_force(motion, n, p, hover_z, threshold)
            return
        hover, down = make_pose(p.x, p.y, hover_z), make_pose(p.x, p.y, down_z)
        travel, speed = self.param('travel_speed'), self.param('press_speed')

        # Plan the whole press before moving, so we never get stuck halfway.
        goal = motion.solve_ik(self.joints, hover)
        to_hover = goal and motion.plan_joints(self.joints, goal, travel)
        push = to_hover and motion.plan_line(end_state(to_hover), down, speed)
        lift = push and motion.plan_line(end_state(push), hover, speed)
        back = lift and motion.plan_joints(end_state(lift), self.home, travel)
        segments = [('hover', to_hover), ('press', push), ('lift', lift), ('home', back)]
        for label, traj in segments:
            if not traj:
                self.get_logger().error(f'Planning failed during {label} for button {n}')
                return
        if self.param('dry_run'):
            self.get_logger().info(f'[dry run] button {n} plans OK (hover z={hover_z:.3f})')
            return
        self.toggle_gripper('close')
        for label, traj in segments:
            if not motion.execute(traj):
                self.failed = True
                self.get_logger().error(f'Execution failed during {label}')
                return
        self.toggle_gripper('open')
        self.get_logger().info(f'Pressed button {n}')

    def press_with_force(self, motion, n, p, hover_z, threshold):
        extra = self.param('force_extra_depth')
        if not 0.0 <= extra <= MAX_PRESS_DEPTH:
            raise ValueError(f'force_extra_depth must be in [0, {MAX_PRESS_DEPTH}] m')
        tool = self.param('tool_length')
        limit_z = p.z + tool - min(self.param('depth') + extra, MAX_PRESS_DEPTH)
        hover = make_pose(p.x, p.y, hover_z)
        travel = self.param('travel_speed')
        speed = min(self.param('press_speed'), 0.08)
        goal = motion.solve_ik(self.joints, hover)
        approach = goal and motion.plan_joints(self.joints, goal, travel)
        down = approach and motion.plan_line(
            end_state(approach), make_pose(p.x, p.y, limit_z), speed)
        if not down:
            raise ValueError(f'Could not plan bounded force press for button {n}')
        if self.param('dry_run'):
            self.get_logger().info(f'[dry run] Force press planned to z={limit_z:.4f} m')
            return
        if self.force_baseline() is None:
            raise ValueError(f'No fresh force samples on {self.param("force_topic")}')
        self.toggle_gripper('close')
        self.failed = True  # resume accepting jobs only after returning home and reopening
        if not motion.execute(approach):
            raise ValueError('Force press approach failed')
        baseline = self.force_baseline()
        if baseline is None:
            raise ValueError('Invalid force baseline at hover')
        frame, reference = baseline
        contact = False

        def monitor():
            nonlocal contact
            stamp, name, force = self.force_samples[-1]
            if (time.monotonic() - stamp > FORCE_FRESHNESS or name != frame
                    or not all(map(math.isfinite, force))):
                return 'signal lost'
            if math.dist(force, reference) >= threshold:
                contact = True
                return 'contact'
            return None

        if not motion.execute(down, monitor=monitor):
            raise ValueError('Force descent failed or the force signal was lost')
        # A contact stop can leave the tool anywhere along the descent.
        previous = self.joints
        deadline = time.monotonic() + 0.5
        while self.joints is previous and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
        if self.joints is previous:
            raise ValueError('No fresh joint state after force descent')
        lift = motion.plan_line(self.joints, hover, speed)
        back = lift and motion.plan_joints(end_state(lift), self.home, travel)
        if not back or not motion.execute(lift) or not motion.execute(back):
            raise ValueError('Could not return home after force descent')
        self.toggle_gripper('open')
        self.failed = False
        if contact:
            self.get_logger().info(f'Contact detected for button {n}')
        else:
            self.get_logger().warn(f'No contact detected before the depth limit for button {n}')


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
