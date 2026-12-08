import math
import time
import serial
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']


def rad_to_servo_deg(rad: float) -> int:
    deg = math.degrees(float(rad)) + 90.0
    return int(round(max(0.0, min(180.0, deg))))


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('dry_run', False)

        self.port = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)

        self.ser = None
        if not self.dry_run:
            try:
                self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
                time.sleep(2.0)  # Wait for Arduino Uno auto-reset
                self.get_logger().info(
                    f'Connected to Arduino on {self.port} at {self.baudrate} baud.'
                )
            except serial.SerialException as e:
                self.get_logger().error(
                    f'Could not open {self.port}: {e}. '
                    'Check USB connection or pass -p port:=/dev/ttyUSB0'
                )
        else:
            self.get_logger().info('Running in dry_run mode (printing CSV without serial).')

        self.current_rad = {name: 0.0 for name in JOINT_NAMES}
        self.last_sent_degs = None
        self.active_traj = None

        self.sub = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10,
        )

        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz
        self.get_logger().info(
            'serial_bridge node started. Listening on /arm_controller/joint_trajectory'
        )

    def send_angles(self, rad_dict: dict):
        degs = [rad_to_servo_deg(rad_dict[name]) for name in JOINT_NAMES]
        if degs == self.last_sent_degs:
            return

        line = ",".join(str(d) for d in degs) + "\n"
        self.last_sent_degs = degs

        if self.dry_run:
            self.get_logger().info(f'[DRY RUN] TX: {line.strip()}')
            return

        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.write(line.encode('ascii'))
            except serial.SerialException as e:
                self.get_logger().error(f'Serial write failed: {e}')

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.joint_names or not msg.points:
            return

        if len(msg.points) == 1:
            pt = msg.points[0]
            t_end = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            if t_end <= 0.05:
                for name, val in zip(msg.joint_names, pt.positions):
                    if name in self.current_rad:
                        self.current_rad[name] = float(val)
                self.active_traj = None
                self.send_angles(self.current_rad)
                return

        segments = []
        prev_t = 0.0
        prev_pos = dict(self.current_rad)

        for pt in msg.points:
            t_end = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            target_pos = dict(prev_pos)
            for name, val in zip(msg.joint_names, pt.positions):
                if name in target_pos:
                    target_pos[name] = float(val)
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
            self.current_rad = final_pos
            self.send_angles(final_pos)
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
                self.current_rad = interp
                self.send_angles(interp)
                return

    def destroy_node(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
