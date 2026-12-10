# mrpt_icp_slam_2d

2D SLAM based on ICP scan matching of laser scans, building a point map and/or
an occupancy grid map.

The ROS node `mrpt_icp_slam_2d` is a wrapper for the C++ class
[mrpt::slam::CMetricMapBuilderICP](https://docs.mrpt.org/reference/latest/class_mrpt_slam_CMetricMapBuilderICP.html),
part of [MRPT](https://github.com/MRPT/mrpt/). The ICP parameters and the
maps to build are configured in an MRPT INI file (see
`tutorial/icp_slam_demo.ini`). Its interface is similar to that of
[slam_gmapping](https://index.ros.org/p/slam_gmapping).

The SLAM algorithm is a simple incremental map builder: each new scan is
aligned to the current map with ICP, without any explicit loop closure. It is
efficient and well tested, and suffices for small to mid-sized maps, as long as
the accumulated error does not grow too much before revisiting known areas.
Larger maps require more advanced SLAM methods.

Coordinate frames follow
[REP 105: "Coordinate Frames for Mobile Platforms"](https://www.ros.org/reps/rep-0105.html).

## Installation

Binary packages:

```bash
sudo apt install ros-noetic-mrpt-icp-slam-2d
```

Or build from sources by cloning this repository into a catkin workspace.

## Hardware requirements

A horizontally-mounted, fixed, 2D laser range-finder. Odometry is optional.

## Demos

The following video shows ICP SLAM in RViz and the MRPT GUI:
[YouTube](https://www.youtube.com/watch?v=cMbI0Ca55gw)

ICP SLAM offline, from the `.rawlog` dataset bundled with the package:

```bash
roslaunch mrpt_icp_slam_2d icp_slam_rawlog.launch
```

ICP SLAM online, from laser scans published by the `mrpt_rawlog` package while
it plays back a demo bag file (`icp_slam_gui.launch` is equivalent, without
RViz):

```bash
roslaunch mrpt_icp_slam_2d icp_slam.launch
```

ICP SLAM in the [mvsim](https://index.ros.org/p/mvsim) simulator:

```bash
roslaunch mrpt_icp_slam_2d mvsim_icp_slam.launch
```

## Node: mrpt_icp_slam_2d

### Subscribed topics

- `<sensor_source>`
  ([sensor_msgs/LaserScan](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/LaserScan.html)):
  Laser scans. One subscription per topic in `sensor_source`.
- `/tf`, `/tf_static`: Transforms relating the sensor, base, and odometry
  frames (see below).

### Published topics

- `map`
  ([nav_msgs/OccupancyGrid](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/OccupancyGrid.html)):
  Occupancy grid map, if one is defined in the INI file (latched).
- `map_metadata`
  ([nav_msgs/MapMetaData](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/MapMetaData.html)):
  Grid map metadata (latched).
- `PointCloudMap`
  ([sensor_msgs/PointCloud2](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/PointCloud2.html)):
  Point map, if one is defined in the INI file (latched).
- `robot_pose`
  ([geometry_msgs/PoseStamped](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseStamped.html)):
  Current robot pose estimate, in the global frame.
- `trajectory`
  ([nav_msgs/Path](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Path.html)):
  Estimated robot trajectory.

### Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `ini_filename` | string | `""` | Path to the MRPT INI file with the ICP and map settings. |
| `rawlog_filename` | string | `""` | Path to a `.rawlog` file. If the file exists, SLAM runs offline from it; otherwise, the node runs online from ROS topics. |
| `rawlog_play_delay` | double | `0.1` | Delay [s] between steps while replaying a rawlog file. |
| `sensor_source` | string | `"scan"` | Comma- or space-separated list of laser scan topics. |
| `global_frame_id` | string | `"map"` | Frame attached to the map. |
| `odom_frame_id` | string | `"odom"` | Frame attached to the odometry system. |
| `base_frame_id` | string | `"base_link"` | Frame attached to the mobile base. |
| `trajectory_update_rate` | double | `10.0` | Rate [Hz] at which the trajectory is updated. |
| `trajectory_publish_rate` | double | `5.0` | Rate [Hz] at which `trajectory` is published. |

### Required tf transforms

- `<sensor frame>` → `base_link`: Relative pose of the laser sensor w.r.t.
  the robot. Usually fixed, published by
  [robot_state_publisher](https://index.ros.org/p/robot_state_publisher) or a
  `tf` `static_transform_publisher`.
- `odom` → `base_link`: Robot odometry, provided by the odometry system
  (e.g., the driver of the mobile base).

### Provided tf transforms

- `map` → `odom`: Current estimate of the robot pose within the map frame.
