include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  -- 追踪帧：通常设为 base_link (机器人中心) 或 laser (雷达中心)
  -- 只要您的 URDF 发布了 base_link -> laser 的 TF，这里填 base_link 即可
  tracking_frame = "base_link",
  
  -- 【关键】发布的坐标系
  -- 在纯雷达模式下，Cartographer 直接发布 map -> base_link 的变换
  published_frame = "base_link",
  odom_frame = "odom",
  
  -- 【关键】由 Cartographer 提供里程计变换
  -- 因为我们禁用了外部里程计，所以必须设为 true，否则 TF 树会断开
  provide_odom_frame = true,
  
  publish_frame_projected_to_2d = false,
  
  -- 【关键】禁用外部里程计输入
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  
  -- 2D 雷达参数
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
--        纯雷达模式核心参数调整
-- ==========================================

-- 1. 禁用 IMU (纯雷达模式通常假设地面平坦且不使用 IMU)
TRAJECTORY_BUILDER_2D.use_imu_data = false

-- 2. 雷达距离限制 (根据 YDLidar X3 参数调整)
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 10.0

-- 3. 开启实时相关扫描匹配 (CSM - Correlative Scan Matching)
-- 这一步非常重要！因为没有里程计提供初值，必须靠这个算法在局部范围内暴力搜索最佳匹配位置。
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- 4. 调整搜索窗口
-- 稍微调大一点，允许机器人在两帧之间有较大的移动/旋转误差
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.15
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(20.)

-- 5. 运动过滤
-- 如果机器人静止，尽量不要插入太多数据
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.2)
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1

-- 6. 子图构建密度
-- 稍微降低一点以减少计算量（可选）
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 35

-- 7. 全局匹配权重
-- 增加对雷达数据的信任度
POSE_GRAPH.optimization_problem.huber_scale = 1e2

return options