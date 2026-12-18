# ur3e_traj_tools: record your UR3e motion, check it, and run it on the real robot

You do **not** change your project code and you do **not** need Docker. You record your robot's
motion in your own Gazebo simulation with `ros2 bag`, turn it into a CSV file, check it, and submit
the CSV. In the lab, that CSV is played in Gazebo first, then on the real UR3e.

```
YOU (your own ROS 2 setup)

your code + Gazebo --ros2 bag record--> my_bag/

my_bag/ --bag_to_csv--> yourname.csv (+ safety checks)

yourname.csv --preview--> RViz (look at it)

yourname.csv --play_trajectory--> your Gazebo (optional)

                                  submit yourname.csv ------> play_trajectory: Gazebo, then the real UR3e
```

## Requirements

- ROS 2 **Humble** (the lab PCs run Humble; this is what it is tested on). Jazzy should work as
  long as you record with `--storage sqlite3` (below).
- The UR description, for the RViz preview: `sudo apt install ros-$ROS_DISTRO-ur-description`
- Your simulation must use the standard **UR3e** model (same joints, same zero pose). If you changed
  the robot (other mounting, other link lengths), the recorded angles will not mean the same pose
  on the real robot.

## Install (once)

Clone this repository into the `src/` folder of your ROS 2 workspace, next to your own packages:

```bash
cd ~/your_ws/src
git clone https://github.com/rishimehta17/ur3e_traj_tools.git
cd ~/your_ws
colcon build --symlink-install
source install/setup.bash
```

## Try it first (no recording needed)

`examples/infinity.csv` is a recorded UR3e motion (the course's curve tracer drawing an infinity
sign, 25 s). Look at it in RViz (no simulation running):

```bash
cd ~/your_ws
ros2 launch ur3e_traj_tools preview.launch.py csv:=src/ur3e_traj_tools/examples/infinity.csv
```

and, (OPTIONAL) with your simulation running, play it in Gazebo (see step 4 below):

```bash
ros2 run ur3e_traj_tools play_trajectory --ros-args -p use_sim_time:=true -p file:=src/ur3e_traj_tools/examples/infinity.csv
```

## 1. Record your motion

Start your simulation as usual. In a new terminal, **before** your robot starts moving:

```bash
ros2 bag record -o my_bag --storage sqlite3 /joint_states
```

Run your code. When the robot has finished, press **Ctrl+C** in the `ros2 bag` terminal.
You now have a folder `my_bag/` (with `metadata.yaml` and a `.db3` file).

- `--storage sqlite3` is required: the lab's ROS 2 Humble cannot read Jazzy's default (MCAP) format.
- Record **only** `/joint_states`. Do not record everything (`-a`): camera images make the bag huge.
- If your robot's joint states are on another topic (e.g. `/ur3e/joint_states`), record that one.

For example, with the UR simulation from apt (`sudo apt install ros-humble-ur-simulation-gz`)
and the course's curve tracer as "your code":

```bash
ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur3e \
  initial_joint_controller:=scaled_joint_trajectory_controller launch_rviz:=false   # terminal 1
ros2 bag record -o my_bag --storage sqlite3 /joint_states                           # terminal 2
ros2 run ur3e_curve_tracer trace_curve --ros-args -p use_sim_time:=true              # terminal 3
```

## 2. Turn the bag into a CSV, and check it

```bash
ros2 run ur3e_traj_tools bag_to_csv my_bag -o yourname.csv
```

```
Read 10322 messages from /joint_states
Wrote yourname.csv: 501 rows, 25.0 s, max joint speed 0.39 rad/s, tool height 0.303 to 0.694 m
All checks passed.
```

It keeps the 6 arm joints (joint names with a prefix, such as `ur3e_shoulder_pan_joint`, are
fine), takes 20 rows per second, and cuts the still parts at the start and end. Then it runs the
**same safety checks the lab runs** before the real robot moves:

| Check | Limit |
|---|---|
| Joint angles | within +-360 deg |
| Joint speed, every joint | at most 1.0 rad/s |
| Tool height (forward kinematics) | at least 5 cm above the robot base |

If a check fails, the CSV is still written, but you see why, for example:

```
CHECKS FAILED: the lab will not play this file as it is:
  - elbow_joint moves at 1.18 rad/s near t = 0.2 s (limit 1 rad/s). Play it at speed 0.85 or slower, or make your motion slower
```

Make your motion slower and record again (or tell the lab it must be played at that speed).

Options: `--topic /ur3e/joint_states`, `--rate 50` (for fast, sharp motions), `--max-joint-speed`,
`--min-tool-z`.

### The CSV format

One header row, then one row every 0.05 s. Time in seconds from 0, joint angles in radians:

```
time,shoulder_pan_joint,shoulder_lift_joint,elbow_joint,wrist_1_joint,wrist_2_joint,wrist_3_joint
0.000,0.000001,-1.569999,-0.000001,-1.569998,-0.000001,-0.000009
0.050,0.000001,-1.569999,0.005780,-1.569998,-0.005783,-0.000009
...
```

It is plain text: open it in a spreadsheet or plot it to see your joint angles and speeds.

## 3. Look at it in RViz

**Stop your simulation first** (it also publishes `/joint_states`). Then:

```bash
ros2 launch ur3e_traj_tools preview.launch.py csv:=yourname.csv
```

RViz shows the UR3e playing your CSV in a loop, and the tool path as an orange line.
Nothing is sent to any robot. Options: `speed:=0.5`, `loop:=false`.

## 4. Play it in your Gazebo (optional)

Start your simulation again (your own code not running), then:

```bash
ros2 run ur3e_traj_tools play_trajectory --ros-args -p use_sim_time:=true -p file:=yourname.csv
```

It runs the checks, finds your trajectory controller, prints a summary and waits for **Enter**.
Then it moves slowly to the first row and plays the whole file. This is exactly what the lab does
on the real robot. If your simulation has several trajectory controllers, choose one with
`-p controller:=/joint_trajectory_controller/follow_joint_trajectory`.

| Parameter | Default | Meaning |
|---|---|---|
| `file` | `trajectory.csv` | CSV to play |
| `speed` | `1.0` | Time scale: `0.5` = half speed (everything takes twice as long) |
| `max_joint_speed` | `1.0` | rad/s, any joint, after `speed` is applied |
| `min_tool_z` | `0.05` | m, lowest tool height in the robot's `base` frame |
| `approach_speed` | `0.3` | rad/s, for the move from the current pose to the first row (at least 3 s) |
| `controller` | found automatically | The FollowJointTrajectory action to use |
| `confirm` | `true` | Wait for Enter before moving |

## 5. Submit

Submit `yourname.csv` (and keep `my_bag/` in case it is asked for).

## 6. In the lab: running your CSV in the lab's Docker

The lab PCs use the course's Docker setup
([enpm662_mrc](https://github.com/rishimehta17/enpm662_mrc), which already contains this package).
Your CSV is copied into its `src/student_csv/` folder. `src/` is shared with the container, so the
file is visible inside it right away, even while the container is running. No rebuild is needed.

| On the lab PC | In the container |
|---|---|
| `~/rosPackages/ENPM662_mrc/src/student_csv/yourname.csv` | `~/enpm662_ws/src/student_csv/yourname.csv` |

```bash
cp yourname.csv ~/rosPackages/ENPM662_mrc/src/student_csv/        # on the lab PC
ls ~/enpm662_ws/src/student_csv/                                   # in the container: check it is there
```

It is checked in this order, from `~/enpm662_ws` in the container:

```bash
cd ~/enpm662_ws

# 1. RViz: look at the motion (no Gazebo running)
ros2 launch ur3e_traj_tools preview.launch.py csv:=src/student_csv/yourname.csv

# 2. Gazebo: play it in the lab's world
ros2 launch enpm662_gazebo enpm662_ur3e_cubes.launch.py                                            # pane 1
ros2 run ur3e_traj_tools play_trajectory --ros-args -p use_sim_time:=true -p file:=src/student_csv/yourname.csv   # pane 2

# 3. Real UR3e (after the UR driver and the pendant program are running)
ros2 run ur3e_traj_tools play_trajectory --ros-args -p file:=src/student_csv/yourname.csv -p speed:=0.5 -p min_tool_z:=0.12
```

The full lab steps are in Part 4 of the enpm662_mrc README.

## What is not recorded

- **Grippers and other outputs** (vacuum, laser, `io_0`): only the 6 arm joints.
- **Sensors.** The CSV replays the motion as it happened in simulation. If your code reacted to a
  camera (e.g. cube positions), the real objects must be placed as they were in simulation.
