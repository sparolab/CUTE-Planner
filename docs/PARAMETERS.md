# Parameters

The same names and defaults on ROS 1 and ROS 2. ROS 1 reads them from YAML files and private parameters (`~name`),
ROS 2 from the node's parameters (`ros__parameters`).

## Planner (GBPlanner 3 + CUTE)

In GBPlanner's `PlanningParams`, file `gbplanner/config/ugv/cute_smb/gbplanner_config.yaml` (added by
`ros{1,2}/patches/gbplanner_ros.patch`, so at `ros<N>/thirdparty/gbplanner_ros/ros<N>/gbplanner/config/ugv/cute_smb/`
after `setup.sh`).
All other keys are upstream GBPlanner 3's.

| Parameter | Default | Meaning |
|---|---|---|
| `cute_enable` | false | all of CUTE on/off (false = upstream GBPlanner 3) |
| `cute_travel_map_topic` | /travel_map | grid map with `traversability` (cost, lower is better) and `confidence` |
| `cute_sample_max_cost` / `_adaptive` | 0.4 / 0.3 | cost limit of every cell under the footprint of a sample |
| `cute_edge_max_cost` | 0.3 | cost limit along an edge |
| `cute_edge_sweep` | false | cells checked along an edge: false = CUTE's (each edge point, centre and ±half box width); true = dense sweep of max(footprint, box) width along the whole edge, for robots wider than the box |
| `cute_footprint_length` / `_width` | 0.605 / 0.410 | robot footprint (SMB), m |
| `cute_conf_threshold` / `cute_conf_beta` | 0.8 / 20 | gain × exp(beta (thr − conf)) for paths through low-confidence vertices |
| `cute_visit_alpha` / `_adaptive` | 0.2 / 0.4 | keep a sample with probability exp(−alpha n), n = visits of the nearest vertex |
| `cute_visit_period` | 30 | visit counting period, s |
| `cute_visit_radius_local` / `_global` | 3 / 10 | visit counting radius, m |

## Traversability (`terrain_travel/heuristic_travel`)

Height map in, `/travel_map` out. cost = Σ weight · min(1, value / crit).

| Parameter | Default | Meaning |
|---|---|---|
| `slope_crit_deg` | 20 | slope that saturates the slope term, deg |
| `roughness_crit` | 0.15 | roughness that saturates the roughness term, m |
| `step_crit` | 0.2 | step height that saturates the step term, m |
| `slope_weight` / `roughness_weight` / `step_weight` | 0.5 / 0.7 / 0.25 | term weights |
| `detrend` | false | roughness and step from the local ground plane instead of the raw heights |
| `slope_window` | 3 | plane size for slope (and detrend), cells |

## Height mapping (`height_mapping`)

Files: ROS 1 `ros1/src/height_mapping/height_mapping_ros/config/`, ROS 2 `ros2/src/height_mapping/config/`.

### Local map (`height_mapping_node.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `node/lidar_topic` | /velodyne_points | LiDAR input |
| `node/rgbd_topic` | /sensor_processor/points | depth-camera input (from the sensor processor) |
| `node/pose_update_rate` / `map_publish_rate` | 15 / 15 | Hz |
| `node/remove_backward_points` | true | drop points behind the robot |
| `frame_id/robot` / `map` | base_link / odom | frames |
| `height_mapper/estimator_type` | KalmanFilter | KalmanFilter, MovingAverage or StatMean; Kalman gives the confidence |
| `height_mapper/map_length_x` / `_y` | 20 / 20 | local map size, m |
| `height_mapper/grid_resolution` | 0.2 | m |
| `height_mapper/min_height_threshold` / `max_height_threshold` | −3 / 1 | height band kept, m (robot frame) |

### Global map (`global_mapping_node.yaml`)

The same keys under `global_mapper/`, with a 100 × 100 m map in `world`, plus `node/map_save_format`
(`pcd` or `bag`) and `global_mapper/map_save_dir` (/tmp/height_mapping) for the saved maps that
`tools/confidence_eval/` reads.

### Sensor processor (`sensor_processor_node.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `node/input_cloud_topics` | three depth cameras | clouds merged into one |
| `node/outputcloud_topic` | /height_mapping/sensor_processor/points | merged cloud |
| `node/cloud_publish_rate` | 10 | Hz |
| `node/downsample_resolution` | 0.02 | voxel size, m |
| `node/min_range_threshold` / `max_range_threshold` | 0.3 / 15 | range band kept, m |
