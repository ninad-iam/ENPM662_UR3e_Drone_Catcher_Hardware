# ENPM662 - UR3e AprilTag-Guided Trajectory

## Project Overview

This project extends the Drone Catcher Project 2 concept
by implementing vision-guided UR3e trajectory generation,
recording, validation and playback.

A webcam detects an AprilTag attached to the target.
The simulated robot follows the target within a restricted
workspace. Joint positions are recorded using ROS 2 and
converted into CSV files for repeatable trajectory execution.

## Dependencies

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- Universal Robots ROS 2 Gazebo Simulation
- ROS 2 Control
- Python 3
- OpenCV with ArUco support
- NumPy
- Matplotlib
- Colcon

## Repository Contents

- ur3e_webcam_sim_v3.py: Vision-guided simulation
- drone_catcher.csv: Recorded drone-tracking trajectory
- g_path_final.csv: Additional recorded trajectory
- live_g_plot.py: Live Cartesian trajectory visualization
- ur3e_traj_tools/: Course trajectory utilities

## Build Instructions

From the repository root:

    source /opt/ros/jazzy/setup.bash
    rosdep install --from-paths ur3e_traj_tools --ignore-src -r -y
    colcon build --symlink-install
    source install/setup.bash

## Gazebo Simulation

In Terminal 1, from the repository root:

    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=80
    export ROS_LOCALHOST_ONLY=1
    export GZ_PARTITION=ur3e_hw_demo
    ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur3e initial_joint_controller:=joint_trajectory_controller launch_rviz:=false

## Trajectory Playback

In Terminal 2, from the repository root:

    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=80
    export ROS_LOCALHOST_ONLY=1
    export GZ_PARTITION=ur3e_hw_demo
    ros2 control list_controllers

Execute the recorded trajectory in simulation:

    ros2 run ur3e_traj_tools play_trajectory --ros-args -p use_sim_time:=true -p file:="$(pwd)/g_path_final.csv" -p controller:=/joint_trajectory_controller/follow_joint_trajectory -p speed:=0.5 -p max_joint_speed:=0.15 -p min_tool_z:=0.20 -p approach_speed:=0.10

The drone_catcher.csv file can also be used for playback.

## Live Visualization

In Terminal 3, from the repository root:

    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=80
    export ROS_LOCALHOST_ONLY=1
    export GZ_PARTITION=ur3e_hw_demo
    python3 live_g_plot.py

The plot uses the simulated robot's TF transformations
to display the Cartesian XY path of the end effector.

Press R to reset the plot and S to save the results.

## Live Vision Tracking

The included webcam script was developed for simulation:

    python3 ur3e_webcam_sim_v3.py --sim-only --camera 0 --id 1

A webcam and compatible AprilTag are required for live
tracking. Recorded CSV playback does not require a webcam.
Live tracking may require additional controller and
planning configuration depending on the ROS environment.

## Safety

Trajectory playback uses joint-speed and tool-height
checks. These software checks alone do not guarantee
collision-free physical robot operation.

Physical robot execution requires separate hardware
configuration, lab supervision and safety validation.

## References and Acknowledgments

Course trajectory utilities:
https://github.com/rishimehta17/ur3e_traj_tools

ENPM662 course environment:
https://github.com/rishimehta17/enpm662_mrc

Course reference documentation:
https://project-2-example-ur3e-curve-tracer.readthedocs.io/en/latest/


## Live Tracking Configuration

For live webcam tracking, use ROS_DOMAIN_ID=79
and ROS_LOCALHOST_ONLY=1 in all simulation terminals.

Launch Gazebo with joint_trajectory_controller,
then launch the included corrected MoveIt configuration:

ros2 launch ./ur3e_moveit_fixed.launch.py ur_type:=ur3e use_sim_time:=true launch_rviz:=true

Start the vision tracking script:

python3 ur3e_webcam_sim_v3.py --sim-only --camera 0 --id 1

T: Enable tracking
S: Stop tracking
Q: Quit

The physical hardware demonstration used g_path_final.csv.
Live camera tracking is intended for simulation only.

## Final Hardware Demonstration

The physical UR3e executed the prerecorded trajectory
stored in g_path_final.csv.

### Trajectory Validation

| Parameter | Result |
|---|---:|
| Recorded samples | 376 |
| Original duration | 18.75 s |
| Maximum joint speed | 0.07136 rad/s |
| Nominal tool height | 0.545 m |
| Cartesian path length | 134.14 mm |
| X-axis range | 40.65 mm |
| Y-axis range | 28.09 mm |
| Configured trajectory checks | Passed |

These values were calculated from the recorded CSV
using UR3e forward kinematics.

### Demonstration Videos

[Gazebo Simulation and Physical UR3e Demonstration](https://drive.google.com/drive/folders/1Eb3VD6AnFYA5E9xkQV4Iynq8PDPV_6p6?usp=sharing)

### Team Members

- Ninad Deshmukh
- Rowan Wiles
- Preyansh Patel

University of Maryland - ENPM662
