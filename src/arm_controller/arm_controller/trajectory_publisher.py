import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']


class TrajectoryPublisherNode(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10,
        )
        self.start_timer = self.create_timer(1.0, self.initial_publish)
        self.repeat_timer = None
        self.get_logger().info(
            'trajectory_publisher node started. Publishing to /arm_controller/joint_trajectory'
        )

    def initial_publish(self):
        self.start_timer.cancel()
        self.publish_demo_trajectory()
        self.repeat_timer = self.create_timer(12.0, self.publish_demo_trajectory)

    def publish_demo_trajectory(self):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES

        waypoints = [
            (2,  [0.8,  0.5, -0.4,  0.3]),
            (5,  [-0.8, 0.7, -0.7, -0.4]),
            (8,  [0.4, -0.5,  0.6,  0.5]),
            (11, [0.0,  0.0,  0.0,  0.0]),
        ]

        for sec, positions in waypoints:
            pt = JointTrajectoryPoint()
            pt.positions = positions
            pt.time_from_start = Duration(sec=sec, nanosec=0)
            msg.points.append(pt)

        self.pub.publish(msg)
        self.get_logger().info(
            'Published 4-point JointTrajectory to /arm_controller/joint_trajectory'
        )


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
