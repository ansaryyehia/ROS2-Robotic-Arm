"""Lab 3 autonomous pick and place (simulation feedback, metres/radians)."""
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from arm_interfaces.action import PickAndPlace
from arm_controller.kinematics import forward_kinematics, inverse_kinematics

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']


class Cancelled(Exception):
    pass


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.declare_parameter('position_tolerance', 0.005)
        self.declare_parameter('gripper_tolerance', 0.10)
        self.declare_parameter('arm_duration', 4.0)
        self.declare_parameter('gripper_duration', 2.0)
        self.declare_parameter('motion_timeout', 30.0)
        self.declare_parameter('feedback_timeout', 2.0)
        self._lock = threading.Lock()
        self._busy = False
        self._q = None
        self._last_update = 0.0
        self._group = ReentrantCallbackGroup()
        self._pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self._sub = self.create_subscription(
            JointState, '/joint_states', self._joint_state,
            qos_profile_sensor_data)
        self._server = ActionServer(
            self, PickAndPlace, '/pick_and_place',
            execute_callback=self._execute,
            goal_callback=self._goal,
            cancel_callback=self._cancel,
            callback_group=self._group)
        self.get_logger().info('Action server ready: /pick_and_place')

    def _param(self, name):
        return float(self.get_parameter(name).value)

    def _joint_state(self, msg):
        values = dict(zip(msg.name, msg.position))
        if not all(name in values for name in JOINTS):
            return
        q = tuple(float(values[name]) for name in JOINTS)
        if all(math.isfinite(v) for v in q):
            with self._lock:
                self._q = q
                self._last_update = time.monotonic()

    def _state(self):
        with self._lock:
            q, stamp = self._q, self._last_update
        if q is None or time.monotonic() - stamp > self._param('feedback_timeout'):
            raise RuntimeError('No fresh five-joint feedback on /joint_states')
        return q

    @staticmethod
    def _xyz(pose):
        return (pose.position.x, pose.position.y, pose.position.z)

    def _goal(self, request):
        targets = self._xyz(request.pick_pose) + self._xyz(request.drop_pose)
        if not all(math.isfinite(v) for v in targets):
            return GoalResponse.REJECT
        with self._lock:
            if self._busy:
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    def _check_cancel(self, handle):
        if handle.is_cancel_requested:
            raise Cancelled()
        if not rclpy.ok():
            raise RuntimeError('ROS is shutting down')

    def _command(self, q, duration):
        # Keep targets within the actual URDF limits.
        q = [max(-math.pi/2, min(math.pi/2, v)) for v in q[:4]] + [max(0.0, min(0.6, q[4]))]
        msg = JointTrajectory()
        msg.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = q
        ns = int(round(duration * 1e9))
        point.time_from_start.sec = ns // 1000000000
        point.time_from_start.nanosec = ns % 1000000000
        msg.points = [point]
        self._pub.publish(msg)

    def _hold(self):
        # Best-effort interruption of the simulated trajectory, not an E-stop.
        try:
            self._command(self._state(), 0.0)
        except Exception:
            self.get_logger().warning('Cannot send hold command without fresh feedback')

    def _phase(self, handle, status, command, duration, target=None):
        self._check_cancel(handle)
        self._state()
        self._command(command, duration)
        start = time.monotonic()
        stable_since = None
        while True:
            self._check_cancel(handle)
            now = time.monotonic()
            q = self._state()
            if target is not None:
                distance = math.dist(forward_kinematics(q[:4]), target)
                reached = distance <= self._param('position_tolerance')
                # Also ensure commanded arm configuration has settled.
                reached = reached and max(abs(a-b) for a,b in zip(q[:4], command[:4])) <= 0.05
            else:
                distance = 0.0
                reached = abs(q[4] - command[4]) <= self._param('gripper_tolerance')
            fb = PickAndPlace.Feedback()
            fb.status = status
            fb.distance = int(round(distance * 1000))
            handle.publish_feedback(fb)
            if reached and now - start >= duration:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= 0.3:
                    return
            else:
                stable_since = None
            if now - start > self._param('motion_timeout'):
                raise RuntimeError(f'Phase {status} timed out; distance={fb.distance} mm; joints={q}')
            time.sleep(0.1)

    def _execute(self, handle):
        result = PickAndPlace.Result()
        result.success = False
        moved = False
        try:
            self._check_cancel(handle)
            q = self._state()
            if self._pub.get_subscription_count() == 0:
                raise RuntimeError('No trajectory controller subscriber')
            pick = self._xyz(handle.request.pick_pose)
            drop = self._xyz(handle.request.drop_pose)
            # Validate both poses before sending any motion command.
            pick_q = inverse_kinematics(*pick, current=q[:4])
            drop_q = inverse_kinematics(*drop, current=pick_q)
            arm_t = self._param('arm_duration')
            grip_t = self._param('gripper_duration')
            moved = True
            self.get_logger().info('0: Moving to object')
            self._phase(handle, 0, (*pick_q, 0.0), arm_t, pick)
            self.get_logger().info('1: Gripping object')
            self._phase(handle, 1, (*pick_q, 0.6), grip_t)
            self.get_logger().info('2: Moving object')
            self._phase(handle, 2, (*drop_q, 0.6), arm_t, drop)
            self.get_logger().info('3: Dropping object')
            self._phase(handle, 3, (*drop_q, 0.0), grip_t)
            self._check_cancel(handle)
            handle.succeed()
            result.success = True
            self.get_logger().info('Pick and place sequence completed')
        except Cancelled:
            if moved:
                self._hold()
            handle.canceled()
            self.get_logger().warning('Goal canceled')
        except Exception as exc:
            if moved and rclpy.ok():
                self._hold()
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            self.get_logger().error(f'Goal failed: {exc}')
        finally:
            with self._lock:
                self._busy = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
