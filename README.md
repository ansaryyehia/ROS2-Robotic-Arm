# ROS 2 Robotic Arm — Manual Control and Autonomous Pick-and-Place

This project extends the previous robotic arm simulation and hardware-control assignment with position-based forward and inverse kinematics (FK/IK), a custom ROS 2 action, and an autonomous four-phase pick-and-place sequence.

**Status:** The team reports successful manual and autonomous demonstrations with Gazebo, RViz2 and two physical SG90 servos connected to an Arduino Uno, with videos recorded for both demonstrations. The full pick-and-place motion is simulated; physical object grasping was not tested. MoveIt 2 is not included in this submission.

## Team members

- Mohamed Al-Shafie Siddig
- Yehia mohamed ansary
- Abdelrahman Mahmoud samy

## Environment and dependencies

- Ubuntu 22.04 / ROS 2 Humble
- Gazebo Fortress (`ign gazebo`), RViz2, ROS–Gazebo bridge
- Python 3, Tkinter, pyserial, colcon and rosdep

Source ROS 2 and install the dependencies (assuming ROS 2 Humble and its apt repository are already configured):

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-rosdep \
  python3-tk python3-serial python3-numpy python3-scipy liburdfdom-tools \
  ros-humble-ros-gz ros-humble-rviz2 ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher-gui
```

If rosdep has not been initialized, run `sudo rosdep init` once, followed by `rosdep update`.

## Workspace and build

The repository is structured as a ROS 2 workspace. Clone the submitted repository into `~/arm_ws`, or use the existing workspace. Then:

```bash
source /opt/ros/humble/setup.bash
cd ~/arm_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Main packages:

| Package | Role |
| --- | --- |
| `arm_description` | URDF and robot visualization |
| `arm_gazebo` | Gazebo world, simulation launch and bridge configuration |
| `arm_controller` | Trajectory controller, manual GUI, FK/IK and action server |
| `arm_interfaces` | Custom `PickAndPlace.action` interface |
| `arm_hardware_bridge` | Conversion of joint trajectories to serial servo commands |

Arduino firmware is under `firmware/arm_servo_controller/`. The mathematical derivation is provided in `docs/Lab3_Kinematics_Bonus.pdf`.

## Robot model and kinematics

The dimensions below are for the updated Lab 3 model, which differs from the dimensions specified in the earlier assignment. The earlier model remains in the original team repository.

The four arm joints are `joint1` (base yaw), `joint2` (shoulder pitch), `joint3` (elbow pitch) and `joint4` (wrist pitch). The independent `gripper_joint` actuates one moving finger against a fixed finger.

| Dimension | Length (m) |
| --- | ---: |
| Base | 0.071 |
| L1 | 0.100 |
| L2 | 0.128 |
| L3 | 0.070 |
| Wrist to nominal tool tip | 0.110 |

Arm joint limits are approximately ±π/2 rad. The simulated gripper command range is 0 to 0.6 rad. The zero-angle tool position is `(0, 0, 0.479)` m in the `base_link` frame.

`kinematics.py` implements position-based FK and geometric IK with a discrete search over free wrist pitch, both elbow branches, joint-limit checks, and preference for nonsingular configurations. Pose orientation is not enforced. The IK solver is not a collision-aware planner.

Run the mathematical self-tests:

```bash
python3 ~/arm_ws/src/arm_controller/arm_controller/kinematics.py
```

## Run the autonomous simulation

Open four separate terminals. Run this initialization block in **each** terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=38
export IGN_PARTITION=lab3_final
```

Use the same domain and partition consistently. Stop any earlier simulation or controller instances before starting.

### Terminal 1 — Gazebo and RViz2

```bash
ros2 launch arm_gazebo sim.launch.py
```

### Terminal 2 — Trajectory controller

```bash
ros2 run arm_controller trajectory_to_gz
```

### Terminal 3 — Pick-and-place action server

```bash
ros2 run arm_controller pick_and_place_server --ros-args \
  -p gripper_tolerance:=0.10 -p motion_timeout:=30.0
```

These explicit parameter overrides reproduce the successful simulation settings regardless of the source defaults. The Cartesian arrival tolerance is 5 mm; the gripper tolerance is a simulation tuning choice, not a physical calibration.

### Terminal 4 — Send a goal

```bash
ros2 action list
ros2 interface show arm_interfaces/action/PickAndPlace
ros2 topic echo /joint_states --once
```

Ensure all five joints appear in the joint-state output. Then send an elevated demonstration goal:

```bash
ros2 action send_goal /pick_and_place \
  arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.15, y: 0.0, z: 0.36}, orientation: {w: 1.0}}, drop_pose: {position: {x: 0.16, y: 0.08, z: 0.29}, orientation: {w: 1.0}}}" \
  --feedback
```

The action server receives two poses in metres, calculates arm joint angles, publishes `trajectory_msgs/msg/JointTrajectory` on `/arm_controller/joint_trajectory`, and reads `sensor_msgs/msg/JointState` on `/joint_states` for FK-based arrival detection.

| Feedback status | Phase |
| ---: | --- |
| 0 | Moving to pick pose |
| 1 | Closing gripper |
| 2 | Moving to drop pose |
| 3 | Opening gripper |

The `distance` feedback field is the Euclidean Cartesian distance to the current target in integer millimetres during motion phases and zero during gripping/releasing. A completed sequence returns `success: true` with action status `SUCCEEDED`.

### Unreachable target test

```bash
ros2 action send_goal /pick_and_place \
  arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 2.0, y: 0.0, z: 2.0}, orientation: {w: 1.0}}, drop_pose: {position: {x: 0.16, y: 0.08, z: 0.29}, orientation: {w: 1.0}}}" \
  --feedback
```

Expected result: `success: false`, `ABORTED`, with no new movement commanded. Both goal poses are checked before executing the sequence. The server also implements timeout handling, stale-feedback checks, cancellation and rejection of overlapping goals.

### Manual slider GUI (optional)

With no autonomous goal running, launch the GUI in another initialized terminal:

```bash
ros2 run arm_controller arm_gui
```

Close the GUI before sending autonomous goals to avoid competing commands.

## Hardware setup — two physical servos

The demonstration uses two SG90 180-degree servos and an Arduino Uno. The first two simulated arm joints drive real motors; the elbow, wrist and gripper remain simulation-only. No full physical arm is needed for the earlier assignment's two-servo demonstration.

| Component | Quantity |
| --- | ---: |
| Arduino Uno | 1 |
| SG90 positional servo | 2 |
| External 5 V / 2 A power supply | 1 |
| USB data cable | 1 |
| Breadboard, jumper wires and suitable power connections | As needed |

### Wiring

| Connection | Base servo | Shoulder servo |
| --- | --- | --- |
| Signal (orange/yellow) | Arduino D9 | Arduino D10 |
| Power (red) | External 5 V | External 5 V |
| Ground (brown) | Common GND | Common GND |

Connect external supply ground to Arduino GND. Power the Arduino over USB and the servos from the external supply, not the Arduino 5 V pin. Test with unloaded servos and verify safe travel before adding any mechanical load.

### Firmware and standalone test

Open `firmware/arm_servo_controller/arm_servo_controller.ino` in Arduino IDE, select Arduino Uno and the detected USB serial port, then verify and upload. The two-servo firmware accepts newline-terminated CSV commands containing 2, 4 or 5 integer angles in degrees (0–180), uses the first two values and ignores the remaining simulated joints. USB serial runs at 115200 baud.

In Serial Monitor, select 115200 baud and Newline. Send `90,90`, `45,135`, `135,45`, and `90,90` individually. Both servos should follow the requested angles. Close Serial Monitor before running the ROS 2 bridge.

### Connect ROS 2 to the Arduino

Detect the serial device:

```bash
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
```

If necessary, add the current user to the serial-access group and log out and back in:

```bash
sudo usermod -aG dialout "$USER"
```

In a separate terminal initialized as described above, start the bridge:

```bash
ros2 run arm_hardware_bridge serial_bridge --ros-args \
  -p port:=/dev/ttyACM0 -p baudrate:=115200 -p dry_run:=false
```

Replace `/dev/ttyACM0` if the detected port differs. The bridge converts radians into servo angles in degrees and sends CSV over USB serial. With the updated five-joint bridge, the command order is `joint1,joint2,joint3,joint4,gripper_joint`. Only the first two values actuate hardware.

For an unloaded, independent ROS 2 test, publish from another initialized terminal:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint1, joint2, joint3, joint4, gripper_joint], points: [{positions: [0.7854, -0.7854, 0.0, 0.0, 0.0], time_from_start: {sec: 3}}]}"
```

Expected commanded angles are approximately 135 and 45 degrees. Send zero positions to return both servos to their nominal 90-degree center. Actual servo angles are not measured by the firmware.

### Demonstration 1 — Manual control

Start the Gazebo/RViz2 launch, trajectory controller and serial bridge in separate initialized terminals. With the autonomous action server inactive, start `ros2 run arm_controller arm_gui`. Move the first two sliders and observe simultaneous simulated and physical joint motion. The remaining three sliders drive simulation only.

### Demonstration 2 — Autonomous control

Close the manual GUI. Keep the simulation, trajectory controller and serial bridge running. Start the pick-and-place action server with the parameter overrides above and send the valid action goal. Observe the four feedback phases, simulated arm/gripper motion and physical servo responses. The expected successful result is `success: true` / `SUCCEEDED`.

### Dry-run option

With the hardware bridge stopped and physical hardware disconnected, run:

```bash
ros2 run arm_hardware_bridge serial_bridge --ros-args -p dry_run:=true
```

This prints CSV commands without opening the USB serial port.

## Demonstration results

The team reports passing the following tests and recording videos of both full demonstrations:

| Test | Reported result |
| --- | --- |
| Arduino Serial Monitor, two servos | Passed |
| ROS 2 serial bridge, two physical servos | Passed |
| Manual GUI + Gazebo + RViz2 + two physical servos | Passed; video recorded |
| Autonomous action + simulated arm + two physical servos | Passed; video recorded |
| Unreachable target handling | Passed in simulation |

The two videos are submission evidence and may be provided separately from the source repository.

## Limitations

- The complete pick-and-place sequence is simulated; physical hardware demonstrates base and shoulder servo control only. Physical object grasping and actual simulated object transport have not been verified.
- The simulated joint-state feedback does not measure the real servo positions. A successful action result confirms simulated arrival and gripper state, not measured physical tracking or grasping.
- Kinematics is position-only, with no full collision-aware trajectory planning.
- MoveIt 2 (optional bonus) was skipped. The written DH/FK/IK derivation is the completed bonus deliverable.

## Attribution

The project builds on the team's earlier ROS 2 robotic arm repository: https://github.com/engmohammed8510/ros2-robotic-arm . Preserve the original repository's authorship and any applicable license notices when submitting the updated project.
