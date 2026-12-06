include "mapping.lua"

TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}

-- 2026-11-22 P6: 纯定位下关闭后端回环约束搜索（修"转圈时自己停下"）
--
-- 现象：实车转圈搜目标时反复出现 "-> FAULT：safety ready=false"，
--       同时 /scan 断档 2.1~5.8s。
--
-- 根因（代码级确认）：纯定位轨迹正在与 pbstream 里冻结的历史轨迹做
--       跨轨迹全局约束搜索。pose_graph_2d.cc:284 的判定是
--         node.trajectory_id != submap.trajectory_id 且
--         node_time >= last_connection_time + global_constraint_search_after_n_seconds
--       时走 global_localization_samplers_[traj]->Pulse() 分支。
--       实测日志正是 "Node (1,602) ... on submap (0,x)"（轨迹 1 vs 0），
--       一次就并行输出 6 个 submap 的匹配结果，把 4 核 Pi 吃满，
--       雷达驱动（单线程收包）2~6s 发不出 /scan，
--       laser_safety 的 scan_timeout=0.4s 超时 -> /safety/ready=false
--       -> 比赛状态机 0.5s 内判 FAULT 并停车。
--
-- 为什么可以直接关：定位精度由前端 CeresScanMatcher 保证——每帧扫描匹配到
--   已加载的冻结子图上；pose_graph 的回环约束只影响历史轨迹的一致性，
--   对"当前车在哪"没有贡献。故纯定位关掉它不影响精度，只省 CPU。
--
-- global_sampling_ratio = 0：FixedRatioSampler::Pulse() 恒返回 false
--   （0/num_pulses < 0 不成立），因此永不添加跨轨迹全局约束。
--   注意：该字段属于 POSE_GRAPH 本身，不在 constraint_builder 下
--   （见 pose_graph.cc:set_global_sampling_ratio 与
--     pose_graph_options.proto:49）；写成 constraint_builder 下会启动即报错。
-- 2026-12-02：值从 0 改为 1e-9（极小非零），**行为不变但消除刷屏**。
--
-- 现场发现：运行中 cartographer 每秒输出 274 条
--   "FixedRatioSampler is dropping all data."
-- 17 秒刷了 4658 条，导致：rosout.log 暴涨、磁盘 IO 抖动、
-- 其他节点的日志被淹（也是之前日志变问号的原因之一）。
--
-- 根因（fixed_ratio_sampler.cc:26）：
--   LOG_IF(WARNING, ratio == 0.) << "FixedRatioSampler is dropping all data.";
-- 只有**精确等于 0** 才打印。且该采样器在每次匹配尝试时被构造。
--
-- 改用 1e-9：Pulse() 的判据是
--     num_samples_ / num_pulses_ < ratio_
-- 要累积 10 亿次脉冲才可能采到一次，实际效果与 0 等价（永不采样），
-- 但不再触发那条警告。
POSE_GRAPH.global_sampling_ratio = 1e-9
-- log_matches = false：关掉 constraint_builder_2d.cc:275 的匹配日志，
--   该日志每帧可刷 6+ 条，也是 rosout.log 膨胀到 30MB 的来源之一。
POSE_GRAPH.constraint_builder.log_matches = false

-- 后台线程 4 -> 2：把核心让给雷达驱动、usb_cam 与导航。
-- 约束构建线程池是 Pi 上最容易与传感器驱动抢 CPU 的地方。
MAP_BUILDER.num_background_threads = 2

-- 2026-11-26：纯定位关闭后端位姿图优化（修"转弯后地图整体偏转"）
--
-- 现象：建图转弯时地图整体偏一个角度；标定 B 点后回起点导航，
--       地图随 TEB 转弯"回转"到原角度，导致 B 点在 map 系里大幅偏离原位。
--
-- 根因：optimize_every_n_nodes 让纯定位轨迹每 20 个节点做一次位姿图全局优化。
--       优化会重新求解整条轨迹位姿 -> map->odom 变换跳变 -> 地图整体视觉回转。
--       麦轮转弯打滑会让 odom->base_link 积分误差在转弯段累积更多，
--       后端"纠正"这些误差时就产生明显跳变。
--       B 点存的是绝对 map 坐标，地图一回转它就对不上物理位置了。
--
-- 修复：纯定位只需"当前车在哪"，不需要维护历史轨迹的全局一致性。
--       pure_localization 下前端 CeresScanMatcher 每帧把扫描匹配到冻结子图，
--       精度由前端保证；后端优化对定位没有贡献，只会引入跳变。
--       optimize_every_n_nodes = 0 表示禁用位姿图优化，map->odom 保持连续。
POSE_GRAPH.optimize_every_n_nodes = 0
-- 同时让约束构建器丢弃全部数据（既然不做优化，约束也没用了，顺带省 CPU）。
-- 已核对 Cartographer 源码：
--   FixedRatioSampler 构造是 CHECK_GE(ratio, 0.)，0 合法，
--   仅在启动时打一条 "FixedRatioSampler is dropping all data." 警告。
POSE_GRAPH.constraint_builder.sampling_ratio = 1e-9

return options
