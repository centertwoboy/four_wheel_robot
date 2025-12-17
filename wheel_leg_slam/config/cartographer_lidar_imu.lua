include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  
  -- 【修改点 1】追踪帧改为 imu_link
  -- Cartographer 建议将 tracking_frame 设为 IMU 所在的坐标系
  -- 这样可以避免因 TF 延迟导致的重力方向估计错误
  tracking_frame = "imu_link",
  
  published_frame = "base_link",
  odom_frame = "odom",
  
  -- 因为没有轮式里程计，依然由 Cartographer 提供里程计坐标系
  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,
  
  -- 【修改点 2】启用 IMU 数据
  use_odometry = false, -- 依然不使用轮式里程计
  use_nav_sat = false,
  use_landmarks = false,
  
  -- 2D 参数
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- ==========================================
--        Lidar + IMU 模式参数调整
-- ==========================================

-- 【修改点 3】开启 IMU 数据融合
TRAJECTORY_BUILDER_2D.use_imu_data = true

-- 雷达距离限制
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 10.0

-- 【修改点 4】调整实时相关扫描匹配 (CSM)
-- 有了 IMU，我们不再完全依赖暴力的 CSM 匹配来猜测旋转
-- 你可以选择将其设为 false (如果 IMU 很准)，或者减小搜索窗口 (如果 IMU 一般)
-- 这是一个折中方案：保留 CSM 但减小搜索范围
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.) -- 从 20 度减小到 10 度

-- 运动过滤
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1) -- 稍微灵敏一点
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1

TRAJECTORY_BUILDER_2D.submaps.num_range_data = 35
POSE_GRAPH.optimization_problem.huber_scale = 1e2

-- 【修改点 5】优化问题中的重力常数
-- 启用 IMU 后，Cartographer 会利用重力向量来矫正地图倾斜
POSE_GRAPH.optimization_problem.acceleration_weight = 10
POSE_GRAPH.optimization_problem.rotation_weight = 3e5

return options