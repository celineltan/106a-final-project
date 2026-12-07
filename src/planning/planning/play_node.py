"""/sequence -> plan every motion -> one timed trajectory.

Start pose -> (RRT) above first cup -> taps; between cups: up, across, down in
straight lines -> (RRT) back to start. An optional beat times each press.
Or send a score, {"bpm": 80, "notes": [[button, beats], ...]}, to give each note
its own length (see README).
Playback executes after planning succeeds. Do not run `press` at the same time.
"""
import json

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from perception.sequence import schedule
from planning.blend import round_corners
from planning.motion import Motion, make_pose
from planning.press_node import PressNode, end_state
from planning.timeline import (max_joint_step, merge, parse_score, parse_sequence, place,
                               score_times)

MAX_STEP_RAD = 0.2  # a bigger jump in a straight-line plan means the arm would flip


def to_points(traj, names):
    """JointTrajectory -> timeline points, joints reordered to `names`."""
    order = [list(traj.joint_names).index(n) for n in names]
    points = []
    for p in traj.points:
        pick = lambda values: [values[i] for i in order] if len(values) else []
        t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
        points.append((t, pick(p.positions), pick(p.velocities), pick(p.accelerations)))
    return points


def to_trajectory(points, names):
    traj = JointTrajectory()
    traj.joint_names = list(names)
    for t, pos, vel, acc in points:
        sec, nanosec = divmod(int(round(t * 1e9)), 10**9)
        p = JointTrajectoryPoint()
        p.positions, p.velocities, p.accelerations = list(pos), list(vel), list(acc)
        p.time_from_start = Duration(sec=sec, nanosec=nanosec)
        traj.points.append(p)
    return traj


class PlayNode(PressNode):
    def __init__(self):
        super().__init__('play', commands=False)
        self.declare_parameter('beat', 0.0)  # zero plays as soon as motion allows
        self.declare_parameter('travel_clearance', 0.025)  # fingertip above tallest cup
        self.declare_parameter('blend', 0.015)  # corner rounding radius, meters
        self.declare_parameter('require_all', False)  # refuse unless every cup is seen
        self.create_subscription(String, '/sequence', self.on_sequence, 10)

    def on_sequence(self, msg):
        self.accept(msg.data)

    def build(self, motion, steps, score=None):
        """Plan everything. Returns a JointTrajectory, or raises ValueError.

        score: (notes, bpm) from parse_score; steps is then one press per note and
        the `beat` parameter is ignored.
        """
        tool, hover = (self.param(n) for n in ('tool_length', 'hover'))
        clearance = self.param('travel_clearance')
        if clearance < hover:
            raise ValueError('travel_clearance must be at least hover')
        required = {button for button, _ in steps}
        positions = {}
        for n in self.buttons:
            try:
                positions[n] = self.target(n)
            except ValueError as exc:
                if n in required or self.param('require_all'):
                    raise
                self.get_logger().warn(str(exc))
        # Resolve all heights before planning calls can process new detections.
        heights = {n: self.button_heights(n, positions[n]) for n in sorted(required)}
        travel_z = max(p.z for p in positions.values()) + clearance + tool
        fast, slow = self.param('travel_speed'), self.param('press_speed')

        segments, targets = [], []
        state = self.joints

        def add(traj, label, target=None, straight=True):
            nonlocal state
            if not traj or not traj.points:
                raise ValueError(f'planning failed: {label}')
            points = to_points(traj, traj.joint_names if not segments else names)
            if straight and max_joint_step(points) > MAX_STEP_RAD:
                raise ValueError(f'joint jump in straight-line plan: {label}')
            if not segments:
                names.extend(traj.joint_names)
            segments.append(points)
            targets.append(target)
            state = end_state(traj)

        def line(x, y, z, speed, label, target=None):
            add(motion.plan_line(state, make_pose(x, y, z), speed), label, target)

        blend = self.param('blend')

        def sweep(corners, speed, label):
            """One move through corners[1:], starting at corners[0], without stopping."""
            poses = [make_pose(*point) for point in round_corners(corners, blend)]
            add(motion.plan_path(state, poses, speed), label)

        names = []
        beat = self.param('beat')
        presses = iter(schedule(steps, beat)) if beat != 0.0 and score is None else None
        press_segments = []
        at = None
        for i, (button, repeats) in enumerate(steps):
            p = positions[button]
            hover_z, down_z = heights[button]
            if at is None:
                goal = motion.solve_ik(state, make_pose(p.x, p.y, travel_z))
                add(goal and motion.plan_joints(state, goal, fast), 'approach', straight=False)
                line(p.x, p.y, hover_z, fast, f'lower to {button}')
                at = button
            next_button = steps[i + 1][0] if i + 1 < len(steps) else None
            for repeat in range(repeats):
                target = next(presses)[0] if presses is not None else None
                press_segments.append(len(segments))
                line(p.x, p.y, down_z, slow, f'press {button}', target=target)
                bottom = (p.x, p.y, down_z)
                if repeat < repeats - 1 or next_button == button:
                    line(p.x, p.y, hover_z, fast, f'release {button}')
                elif next_button is None:
                    line(p.x, p.y, travel_z, fast, f'release {button}')
                else:  # lift, cross over and lower in one move
                    q = positions[next_button]
                    sweep([bottom, (p.x, p.y, travel_z), (q.x, q.y, travel_z),
                           (q.x, q.y, heights[next_button][0])], fast,
                          f'move {button} to {next_button}')
                    at = next_button
        home = JointState(name=list(self.home.name), position=list(self.home.position))
        add(motion.plan_joints(state, home, fast), 'return', straight=False)

        durations = [s[-1][0] for s in segments]
        if score is not None:
            notes, bpm = score
            times, bpm, fastest = score_times(notes, bpm, durations, press_segments)
            for segment, time in zip(press_segments, times):
                targets[segment] = time
            limit = '' if fastest == float('inf') else f' (fastest possible {fastest:.1f})'
            self.get_logger().info(f'Playing the score at {bpm:.1f} bpm{limit}')
        starts = place(durations, targets)
        return to_trajectory(merge(segments, starts), names)

    def run_job(self, motion, data):
        if self.joints is None or not self.buttons:
            self.get_logger().warn('Not ready: no joint state, or no cups detected at all')
            return
        missing = [n for n in range(1, self.param('num_buttons') + 1) if n not in self.buttons]
        if missing:
            if self.param('require_all'):
                self.get_logger().warn(f'Not ready: buttons {missing} not detected')
                return
            self.get_logger().warn(f'Buttons {missing} not detected: travel height assumes '
                                   'those cups are no taller than the detected ones')
        decoded = json.loads(data)
        score = None
        if isinstance(decoded, dict):
            score = parse_score(decoded, self.buttons)
            steps = [(button, 1) for button, _ in score[0]]
        else:
            steps = parse_sequence(decoded, self.buttons)
        self.get_logger().info(f'Planning playback from cached positions: {steps}')
        trajectory = self.build(motion, steps, score)
        end = trajectory.points[-1].time_from_start
        total = end.sec + end.nanosec * 1e-9
        if self.param('dry_run'):
            self.get_logger().info(f'[dry run] sequence plans OK ({total:.2f} s)')
            return
        self.toggle_gripper('close')
        # generous timeout: a low pendant speed slider stretches execution
        if motion.execute(trajectory, timeout=total * 10 + 30):
            self.toggle_gripper('open')
            self.get_logger().info('Sequence played')
        else:
            self.failed = True
            self.get_logger().error('Execution failed. Check the arm and restart.')


def main(args=None):
    from planning.press_node import run
    run(PlayNode, args)
