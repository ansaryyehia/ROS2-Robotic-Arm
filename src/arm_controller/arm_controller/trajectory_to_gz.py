import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']
MIN_RAD = -1.5708
MAX_RAD = 1.5708


def clamp(value: float, name=None) -> float:
    if name == 'gripper_joint':
        return max(0.0, min(0.6, float(value)))
    return max(MIN_RAD, min(MAX_RAD, float(value)))


class TrajectoryToGzNode(Node):
    def __init__(self):
        super().__init__('trajectory_to_gz')

        self.current_pos = {name: 0.0 for name in JOINT_NAMES}
        self.pubs = {
            name: self.create_publisher(Float64, f'/{name}/cmd_pos', 10)
            for name in JOINT_NAMES
        }

        self.sub = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10,
        )

        self.active_traj = None
        self.timer = self.create_timer(0.02, self.timer_callback)  # 50 Hz
        self.get_logger().info(
            'trajectory_to_gz node started. Listening on /arm_controller/joint_trajectory'
        )

    def publish_positions(self, positions: dict):
        for name in JOINT_NAMES:
            msg = Float64()
            msg.data = positions[name]
            self.pubs[name].publish(msg)

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.joint_names or not msg.points:
            return

        # Fast path: single immediate command (e.g., from GUI sliders)
        if len(msg.points) == 1:
            pt = msg.points[0]
            t_end = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            if t_end <= 0.05:
                for name, val in zip(msg.joint_names, pt.positions):
                    if name in self.current_pos:
                        self.current_pos[name] = clamp(val, name)
                self.active_traj = None
                self.publish_positions(self.current_pos)
                return

        # Timed trajectory path: interpolate smoothly through all points
        segments = []
        prev_t = 0.0
        prev_pos = dict(self.current_pos)

        for pt in msg.points:
            t_end = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            target_pos = dict(prev_pos)
            for name, val in zip(msg.joint_names, pt.positions):
                if name in target_pos:
                    target_pos[name] = clamp(val, name)
            segments.append((prev_t, t_end, dict(prev_pos), dict(target_pos)))
            prev_t = t_end
            prev_pos = target_pos

        self.active_traj = (time.monotonic(), segments)

    def timer_callback(self):
        if self.active_traj is None:
            return

        t0, segments = self.active_traj
        elapsed = time.monotonic() - t0

        if elapsed >= segments[-1][1]:
            final_pos = dict(segments[-1][3])
            self.current_pos = final_pos
            self.publish_positions(final_pos)
            self.active_traj = None
            return

        for ts, te, p_start, p_end in segments:
            if elapsed <= te:
                dt = te - ts
                alpha = 1.0 if dt <= 1e-6 else max(0.0, min(1.0, (elapsed - ts) / dt))
                interp = {
                    name: p_start[name] + alpha * (p_end[name] - p_start[name])
                    for name in JOINT_NAMES
                }
                self.current_pos = interp
                self.publish_positions(interp)
                return


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryToGzNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
