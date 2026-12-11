# mrpt_ekf_slam_3d

EKF-based SLAM with a full 6D robot pose (x, y, z, yaw, pitch, roll) and 3D
point landmarks, using range-bearing observations and odometry.

The ROS 2 node `mrpt_ekf_slam_3d` is a wrapper for the C++ class
[mrpt::slam::CRangeBearingKFSLAM](https://docs.mrpt.org/reference/latest/class_mrpt_slam_CRangeBearingKFSLAM.html),
part of [MRPT](https://github.com/MRPT/mrpt/). Check out the documentation
of that class for further details on the algorithm and its INI options.
For 2D robot poses and 2D landmarks, see
[mrpt_ekf_slam_2d](../mrpt_ekf_slam_2d).

Coordinate frames follow
[REP 105: "Coordinate Frames for Mobile Platforms"](https://www.ros.org/reps/rep-0105.html).

## Installation

Binary packages:

```bash
sudo apt install ros-$ROS_DISTRO-mrpt-ekf-slam-3d
```

Or build from sources by cloning this repository into a colcon workspace.

## Demos

Run EKF 3D SLAM offline, from the `.rawlog` dataset bundled with the package:

```bash
ros2 launch mrpt_ekf_slam_3d ekf_slam_3d_rawlog.launch.py
```

Run EKF 3D SLAM online, subscribing to live (or bag-played) landmark
observations:

```bash
ros2 launch mrpt_ekf_slam_3d ekf_slam_3d.launch.py
```

Launch arguments of `ekf_slam_3d.launch.py`: `ini_filename`, `ellipse_scale`,
`global_frame_id`, `odom_frame_id`, `base_frame_id`, `sensor_source`
(default: `landmark`), `use_sim_time`, `launch_rviz`, and `rviz_config`.
`ekf_slam_3d_wheeled_robot.launch.py` starts the same node and RViz with fixed
default parameters.

## Node: mrpt_ekf_slam_3d

### Subscribed topics

- `<sensor_source>`
  ([mrpt_msgs/msg/ObservationRangeBearing](https://index.ros.org/p/mrpt_msgs)):
  Range-bearing landmark observations. One subscription per topic in
  `sensor_source`.
- `/tf`, `/tf_static`: Transforms relating the sensor, base, and odometry
  frames (see below).

### Published topics

- `/state_viz`
  ([visualization_msgs/msg/MarkerArray](https://docs.ros.org/en/rolling/p/visualization_msgs/msg/MarkerArray.html)):
  Visualization of the current EKF state (robot pose and landmarks, with
  covariance ellipsoids).
- `/data_association_viz`
  ([visualization_msgs/msg/MarkerArray](https://docs.ros.org/en/rolling/p/visualization_msgs/msg/MarkerArray.html)):
  Visualization of the landmarks currently observed by the robot.

### Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `ini_filename` | string | `""` | Path to the MRPT INI file with the SLAM settings. See `tutorial/kf-slam_6D_demo.ini`. |
| `rawlog_filename` | string | `""` | Path to a `.rawlog` file. If the file exists, SLAM runs offline from it; otherwise, the node runs online from ROS topics. |
| `rawlog_play_delay` | double | `0.1` | Delay [s] between steps while replaying a rawlog file. |
| `sensor_source` | string | `"landmark"` | Comma- or space-separated list of input topics. Only topics whose name contains `landmark` are used. |
| `global_frame_id` | string | `"map"` | Frame attached to the map. |
| `odom_frame_id` | string | `"odom"` | Frame attached to the odometry system. |
| `base_frame_id` | string | `"base_link"` | Frame attached to the mobile base. |
| `ellipse_scale` | double | `1.0` | Scale factor for the covariance ellipsoids in the visualization. |

### Required tf transforms

- `<sensor frame>` → `base_link`: Relative pose of the sensor w.r.t. the
  robot. Usually fixed, published by
  [robot_state_publisher](https://index.ros.org/p/robot_state_publisher) or a
  `tf2_ros` `static_transform_publisher`.
- `odom` → `base_link`: Robot odometry, provided by the odometry system.

### Provided tf transforms

- `map` → `odom`: Current estimate of the robot pose within the map frame.

## Description

The sections below describe the API of this package for 3D EKF-based
SLAM. This method takes input measurements to landmarks in the form of
range-bearing observations.

## Further documentation

The ROS node mrpt_ekf_slam_3d is a wrapper for the C++ class
[mrpt::slam::CRangeBearingKFSLAM](http://reference.mrpt.org/devel/classmrpt_1_1slam_1_1_c_range_bearing_k_f_s_l_a_m.html)
****, part of MRPT. Thus, check out the documentation of that class for
further details.

For the convention on coordinate frames see
[ROS REP 105: "Coordinate Frames for Mobile Platforms"](http://ros.org/reps/rep-0105.html).

## Usage

In order to use mrpt_ekf_slam_3d package it is necessary to install the
last [MRPT](http://www.mrpt.org/) build and
the[mrpt_navigation](http://wiki.ros.org/mrpt_navigation)(see also the
[tutorial](http://wiki.ros.org/mrpt_navigation/Tutorials/Installing)) .

## Example

The following video represents the EKF 3D SLAM in Rviz and MRPT GUI:

[Youtube](https://www.youtube.com/watch?v=8myjTFCanP8)

The example of usage EKF 3D SLAM in online regime:



```
roslaunch mrpt_ekf_slam_3d ekf_slam_3d.launch
```

 The example of usage EKF 3D SLAM from .rawlog
file:



```
roslaunch mrpt_ekf_slam_3d ekf_slam_3d_rawlog.launch
```



## Nodes

### mrpt_ekf_slam_3d

The `mrpt_ekf_slam_3d` node takes in mrpt_msgs/ObservationRangeBearing
messages and builds a map with landmarks and robot pose. The map can be
retrieved via a ROS [topic](Topics).

#### Subscribed Topics

- `tf`
  ([tf/msg/tfMessage](https://docs.ros.org/en/rolling/p/tf/msg/tfMessage.html)):
  Transforms necessary to relate frames for laser, base, and odometry
  (see below)
- `landmark`
  ([mrpt_msgs/msg/ObservationRangeBearing](https://docs.ros.org/en/rolling/p/mrpt_msgs/msg/ObservationRangeBearing.html)):
  Landmarks to create the map

#### Published Topics

- `state_viz`
  ([visualization_msgs/msg/MarkerArray](https://docs.ros.org/en/rolling/p/visualization_msgs/msg/MarkerArray.html)):
  Visualization of the current state of the EKF
- `data_association_viz`
  ([visualization_msgs/msg/MarkerArray](https://docs.ros.org/en/rolling/p/visualization_msgs/msg/MarkerArray.html)):
  Visualization of the currently observed landmarks by robot

#### Parameters

- `~global_frame_id` (`string`, default: `"map"`): the frame
  attached to the map
- `~base_frame_id` (`string`, default: `"base_link"`): The frame
  attached to the mobile base
- `~odom_frame_id` (`string`, default: `"odom"`): The frame attached
  to the odometry system
- `~sensor_source` (`string`, default: `"scan"`): The name of topics
  with 2d laser scans or beacons (the name of topic should contaion word
  `"scan"` or `"beacon"`)
- `~ini_filename` (`string`, default: `None`): The path to the ini file
  with MRPT settings for SLAM (see tutorial folder)
- `~rawlog_filename` (`string`, default: `None`): The path to rawlog
  file(if the rawlog file is not exists the SLAM starts in online
  regime)
- `~rawlog_play_delay` (`float`, default: `0.1`): Delay for replay SLAM
  from rawlog file.
- `~ellipse_scale` (`float`, default: `1`): The parameter for rescaling
  covariance ellipses visualization.

#### Required tf Transforms

- `<the frame attached to incoming scans>` → `base_link`: The relative
  pose of the laser sensor w.r.t. the robot. Usually a fixed value,
  broadcast periodically by a
  [robot_state_publisher](https://index.ros.org/p/robot_state_publisher),
  or a `tf` [static_transform_publisher](https://index.ros.org/p/tf).
- `base_link` → `odom`: The robot odometry, provided by the odometry
  system (e.g., the driver for the mobile base)

#### Provided tf Transforms

- `map` → `odom`: The current estimate of the robot's pose within the
  map frame
