"""MoveIt IK / planning calls plus trajectory execution.

All methods block, so call them from the main thread, never from a callback.
"""
import copy
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionIK
from rclpy.action import ActionClient

from planning.trajectory_utils import slow_down

DOWN = (0.0, 1.0, 0.0, 0.0)  # tool0 pointing down, (x, y, z, w)


def make_pose(x, y, z, quat=DOWN):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    o = pose.orientation
    o.x, o.y, o.z, o.w = quat
    return pose


class Motion:
    def __init__(self, node):
        self.node = node
        self.ik = node.create_client(GetPositionIK, '/compute_ik')
        self.plan = node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.cartesian = node.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.exec = ActionClient(node, FollowJointTrajectory,
                                 '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        for client in (self.ik, self.plan, self.cartesian):
            while not client.wait_for_service(timeout_sec=1.0):
                node.get_logger().info(f'Waiting for {client.srv_name}')

    def _wait(self, future, timeout=10.0):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def solve_ik(self, seed, pose):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = 'ur_manipulator'
        r.ik_link_name = 'tool0'
        r.avoid_collisions = True
        r.robot_state.joint_state = seed
        r.pose_stamped.header.frame_id = 'base_link'
        r.pose_stamped.pose = pose
        r.timeout.sec = 2
        res = self._wait(self.ik.call_async(req))
        if res is None or res.error_code.val != res.error_code.SUCCESS:
            return None
        return res.solution.joint_state

    def plan_joints(self, start, goal, speed):
        req = GetMotionPlan.Request()
        m = req.motion_plan_request
        m.group_name = 'ur_manipulator'
        m.planner_id = 'RRTConnectkConfigDefault'
        m.allowed_planning_time = 5.0
        m.start_state.joint_state = start
        constraints = Constraints()
        for name, pos in zip(goal.name, goal.position):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=pos,
                tolerance_above=0.001, tolerance_below=0.001, weight=1.0))
        m.goal_constraints.append(constraints)
        res = self._wait(self.plan.call_async(req))
        if res is None or res.motion_plan_response.error_code.val != 1:
            return None
        traj = res.motion_plan_response.trajectory.joint_trajectory
        return slow_down(copy.deepcopy(traj), speed)

    def plan_line(self, start, pose, speed):
        """Straight-line tool motion from `start` to `pose`."""
        return self.plan_path(start, [pose], speed)

    def plan_path(self, start, poses, speed):
        """One continuous tool motion through `poses`, timed as a whole."""
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.group_name = 'ur_manipulator'
        req.link_name = 'tool0'
        req.start_state.joint_state = start
        req.waypoints = list(poses)
        req.max_step = 0.002
        req.avoid_collisions = True
        res = self._wait(self.cartesian.call_async(req))
        if res is None:
            return None
        traj = res.solution.joint_trajectory
        if res.error_code.val != res.error_code.SUCCESS or res.fraction < 1.0 or not traj.points:
            self.node.get_logger().warn(
                f'Cartesian target z={poses[-1].position.z:.4f} m: '
                f'planned {res.fraction:.1%}, MoveIt error code {res.error_code.val}')
            return None
        return slow_down(traj, speed)

    def execute(self, trajectory, timeout=60.0, monitor=None):
        if not self.exec.wait_for_server(timeout_sec=5.0):
            return False
        if monitor is not None and monitor() is not None:
            return False
        goal = FollowJointTrajectory.Goal(trajectory=trajectory)
        handle = self._wait(self.exec.send_goal_async(goal))
        if handle is None or not handle.accepted:
            return False
        result = handle.get_result_async()
        if monitor is not None:
            deadline = time.monotonic() + timeout
            while not result.done() and time.monotonic() < deadline:
                stop = monitor()
                if stop is not None:
                    handle.cancel_goal_async()
                    res = self._wait(result, timeout=5.0)
                    return stop == 'contact' and res is not None and (
                        res.status == GoalStatus.STATUS_CANCELED
                        or res.status == GoalStatus.STATUS_SUCCEEDED)
                rclpy.spin_once(self.node, timeout_sec=0.01)
            res = result.result() if result.done() else None
            if res is not None and monitor() == 'signal lost':
                return False
        else:
            res = self._wait(result, timeout=timeout)
        if res is None:
            handle.cancel_goal_async()
            return False
        return res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
