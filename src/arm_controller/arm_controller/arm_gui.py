import math
import tkinter as tk
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']
JOINT_LABELS = [
    'Joint 1 (Base Rotation)',
    'Joint 2 (Shoulder)',
    'Joint 3 (Elbow)',
    'Joint 4 (Wrist)',
    'Joint 5 (Gripper)',
]


def rad_to_servo_deg(rad: float) -> int:
    deg = math.degrees(rad) + 90.0
    return int(round(max(0.0, min(180.0, deg))))


class ArmGuiNode(Node):
    def __init__(self):
        super().__init__('arm_gui')
        self.pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10,
        )
        self.get_logger().info(
            'arm_gui node started. Publishing to /arm_controller/joint_trajectory'
        )

    def publish_positions(self, positions: list):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start = Duration(sec=0, nanosec=0)
        msg.points.append(pt)
        self.pub.publish(msg)


class ArmGuiApp:
    def __init__(self, node: ArmGuiNode):
        self.node = node
        self.dirty = False
        self.running = True

        self.root = tk.Tk()
        self.root.title('ROS 2 Robotic Arm Controller')
        self.root.geometry('500x500')
        self.root.resizable(False, False)

        header = tk.Label(
            self.root,
            text='Robotic Arm Joint Sliders (/arm_controller/joint_trajectory)',
            font=('Arial', 11, 'bold'),
            pady=10,
        )
        header.pack()

        self.sliders = []
        self.value_labels = []

        for idx, label_text in enumerate(JOINT_LABELS):
            frame = tk.Frame(self.root, padx=15, pady=6)
            frame.pack(fill='x')

            top_row = tk.Frame(frame)
            top_row.pack(fill='x')

            tk.Label(top_row, text=label_text, font=('Arial', 10, 'bold')).pack(side='left')
            val_lbl = tk.Label(top_row, text='0.00 rad | OPEN' if idx == 4 else '0.00 rad | 90 deg', font=('Arial', 10))
            val_lbl.pack(side='right')
            self.value_labels.append(val_lbl)

            slider = tk.Scale(
                frame,
                from_=0.0 if idx == 4 else -1.57,
                to=0.6 if idx == 4 else 1.57,
                resolution=0.01,
                orient=tk.HORIZONTAL,
                length=420,
                showvalue=False,
                command=lambda val, i=idx: self.on_slider_change(i, float(val)),
            )
            slider.set(0.0)
            slider.pack(fill='x')
            self.sliders.append(slider)

        btn_frame = tk.Frame(self.root, pady=15)
        btn_frame.pack()

        tk.Button(
            btn_frame,
            text='Reset to Home (0 rad / 90 deg)',
            font=('Arial', 10, 'bold'),
            width=28,
            command=self.reset_all,
        ).pack()

        self.root.protocol('WM_DELETE_WINDOW', self.on_close)
        self.root.after(50, self.update_loop)

    def on_slider_change(self, index: int, rad: float):
        if index == 4:
            percent = round(100 * rad / 0.6)
            self.value_labels[index].config(
                text=f'{rad:.2f} rad | {percent}% closed'
            )
            self.dirty = True
            return
        deg = rad_to_servo_deg(rad)
        self.value_labels[index].config(text=f'{rad:+.2f} rad  |  {deg:3d} deg')
        self.dirty = True

    def reset_all(self):
        for i, slider in enumerate(self.sliders):
            slider.set(0.0)
            self.value_labels[i].config(text='0.00 rad | OPEN' if i == 4 else '0.00 rad | 90 deg')
        self.dirty = True

    def update_loop(self):
        if not self.running:
            return
        if self.dirty:
            positions = [s.get() for s in self.sliders]
            self.node.publish_positions(positions)
            self.dirty = False
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(50, self.update_loop)

    def on_close(self):
        self.running = False
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = ArmGuiNode()
    try:
        app = ArmGuiApp(node)
        app.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
