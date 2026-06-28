# 3D LiDAR SLAM (MATLAB)

3D LiDAR SLAM pipeline built on MATLAB's Navigation, Lidar, and Computer
Vision Toolboxes. Processes Ouster LiDAR point clouds from a rosbag into a
3D occupancy map and estimated trajectory using NDT registration, pose
graph SLAM, and submap-based loop closure detection.

Dataset: `HolybroStdn01.bag` (Ouster LiDAR, topic `/ouster/points`) from
the [TIERS Multi-LiDAR Multi-UAV Dataset](https://tiers.github.io/multi_lidar_multi_uav_dataset/).

## Files

| File | Description |
|---|---|
| `load_bag.mlx` | Reads the rosbag, extracts point clouds, saves to `pClouds_ouster.mat` |
| `main_slam.mlx` | Main SLAM pipeline: filtering, downsampling, NDT registration, pose graph, loop closure, occupancy mapping |
| `exampleHelperCreate2DScan.m` | Converts a 3D point cloud to a 2D lidar scan (for submap building) |
| `exampleHelperCreateSubmap.m` | Builds a local 2D occupancy submap from a group of recent scans |
| `exampleHelperEstimateLoopCandidates.m` | Searches prior submaps for loop closure candidates |
| `exampleHelperVisualizeMapAndPoseGraph.m` | Plots the 3D occupancy map with the pose graph trajectory overlaid |

## How to Run

1. Place `HolybroStdn01.bag` in the working directory.
2. Run `load_bag.mlx` first — this creates `pClouds_ouster.mat`.
3. Run `main_slam.mlx` — this loads the saved point clouds, runs the full
   SLAM pipeline, and saves the result to `slam_result.mat`.

**Requirements:** MATLAB with Navigation Toolbox, Lidar Toolbox, Computer
Vision Toolbox, and ROS Toolbox (for `rosbag`/`rosReadXYZ`).

## Output

- Estimated 3D vehicle trajectory (pose graph nodes)
- 3D occupancy map (`occupancyMap3D`)
- Console log of per-frame registration and any loop closures detected

See the project report for full pipeline details and results.
