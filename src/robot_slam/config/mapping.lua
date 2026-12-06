include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "base_link",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,
  use_pose_extrapolator = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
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

-- 没有IMU，纯靠雷达和轮式里程计
TRAJECTORY_BUILDER_2D.use_imu_data = false

-- 雷达参数，视硬件调节
TRAJECTORY_BUILDER_2D.min_range = 0.1
TRAJECTORY_BUILDER_2D.max_range = 8.0

-- missing_data_ray_length：激光某方向**没有回波**时，沿该方向画出的
-- "自由空间"射线长度。
-- 2026-11-27：8.5 -> 5.0（Cartographer 默认值）。
--
-- 现象：新建的图在赛道外出现成片的放射状扇形（多条射线叠加的痕迹），
--       而之前建的图没有。
-- 根因：白板墙较矮，雷达在转动时某些方向能越过墙顶 / 穿过墙缝射到远处，
--       8 米内没有回波 -> 每条无回波射线被画成 8.5 米长的自由空间。
--       车在原地转一圈，这些射线就扫出一片扇形。
-- 场地实测约 4m x 5m（对角线 6.4m），8.5m 远超场地，
-- 所以这些射线必然画到场地外。
--
-- 危害（不只是难看）：扇形区域被标记为**自由空间**，
--       而导航侧 track_unknown_space=false 只把"未知"当障碍，
--       "自由"是可通行的 -> 全局规划器有可能把路径规划到赛道外。
--
-- 改为 5.0：仍能覆盖场地内全部有效测距（对角线 6.4m，但从任意位置到
-- 任一墙面的距离都在 5m 内），又不会把无回波射线画到场地外。
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0

-- 在线相关扫描匹配：**保持 false**（2026-11-27 二次确认，此前我改错过两次）。
--
-- 实测数据（今天各建图会话的 "Ignored subdivision" 丢帧次数）：
--     14:41  false ->    0
--     14:44  false ->    0
--     15:18  false ->    1
--     16:16  false ->    0
--     16:21  false ->    0
--     16:51  true  -> 1157     <-- 我改成 true 之后
-- 丢帧含义见 sensor_bridge.cc:240：Cartographer 判定新扫描时间戳不晚于
-- 上一次，就**整帧丢弃**。丢 1157 帧后建出的图：墙面重影、整体歪斜、
-- 赛道外大片扇形 —— 与"更差了"的现象完全一致。
--
-- 为什么 true 会导致丢帧：相关匹配是暴力搜索（平移 x 角度网格），
-- 在 Pi 4B 上单帧耗时显著增加，Cartographer 的处理速度跟不上 30Hz 雷达，
-- 队列积压后时间戳失去单调性 -> 大量丢帧。
--
-- 结论：本车算力下必须 false。历史沿革：
--   11-26 P19 设为 false（方向正确）
--   11-27 P25 误以为它是"地图随机飘"的元凶，改回 true（错）
--   11-27 P26 实测丢帧 1157，确认 true 不可用，再改回 false
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false

-- 里程计的信任度（麦轮容易打滑，所以不要太信任里程计）
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)

-- 扫描匹配残差权重。
-- 2026-11-26 修正权重失衡：
--   原值 translation=20 / rotation=40，把平移权重提到默认(10)的两倍，
--   意味着"宁可转也不肯平移"。麦轮转弯打滑时平移误差被压制，
--   旋转成为唯一位姿出口 -> 车一转地图就跟着转，B 点随之偏离。
--   现在恢复默认比例 10 / 40，让 Ceres 在平移与旋转间均衡分配残差。
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.0

-- 子图大小，可根据比赛场地适度调小，加速匹配
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 50

return options
