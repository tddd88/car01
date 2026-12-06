#include <ros/ros.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/LaserScan.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <vision_control/servo_geometry.h>
#include <vision_control/wall_park_machine.h>
#include <vision_control/parameters.h>
#include <memory>
#include <sstream>

class VisualServo {
public:
    VisualServo() : private_nh_("~"), tf_listener_(tf_buffer_) {
        using vision_control::parameter;
        config_.center_x = parameter(private_nh_, nh_, "center_x", 0.5);
        config_.lateral_sign = parameter(private_nh_, nh_, "lateral_sign", 1.0);
        config_.kp_x = parameter(private_nh_, nh_, "kp_x", 0.35);
        config_.kp_y = parameter(private_nh_, nh_, "kp_y", 0.45);
        config_.kp_yaw = parameter(private_nh_, nh_, "kp_yaw", 0.8);
        config_.max_vx = parameter(private_nh_, nh_, "max_vx", 0.10);
        config_.max_vy = parameter(private_nh_, nh_, "max_vy", 0.08);
        // 2026-12-05 P57：固件联合约束 |vx|+|vy|+204|w| <= 轮速上限(mm/s)。
        // 0 = 关闭（仅各轴独立限幅）。
        config_.max_planar_sum = parameter(private_nh_, nh_, "max_planar_sum", 0.0);
        // 2026-12-05 P57：面积降速区间占比。0.5=原行为，0.25=只降最后一段。
        config_.speed_decay_span_ratio =
            parameter(private_nh_, nh_, "speed_decay_span_ratio", 0.5);
        config_.max_wz = parameter(private_nh_, nh_, "max_wz", 0.20);
        config_.max_reverse = parameter(private_nh_, nh_, "max_reverse", 0.03);
        config_.near_speed = parameter(private_nh_, nh_, "near_speed", 0.04);
        config_.near_distance = parameter(private_nh_, nh_, "near_distance", 0.15);
        config_.accel_x = parameter(private_nh_, nh_, "accel_x", 0.15);
        config_.accel_y = parameter(private_nh_, nh_, "accel_y", 0.20);
        config_.accel_yaw = parameter(private_nh_, nh_, "accel_yaw", 0.40);
        config_.standoff = parameter(private_nh_, nh_, "standoff_distance", 0.30);
        // 2026-12-05 P60：墙面精调档（二阶段）接管距离 = standoff * 本比例。
        // 默认 3.0（旧硬编码行为）；现场配 2.2 缩短二阶段、拉长一阶段。
        config_.wall_engage_ratio =
            parameter(private_nh_, nh_, "wall_engage_ratio", 3.0);
        config_.distance_tolerance = parameter(private_nh_, nh_, "distance_tolerance", 0.015);
        config_.center_tolerance = parameter(private_nh_, nh_, "center_tolerance", 0.025);
        config_.yaw_tolerance = parameter(private_nh_, nh_, "yaw_tolerance", 0.04);
        config_.stable_time = parameter(private_nh_, nh_, "stable_time", 0.8);
        config_.stable_frames = parameter(private_nh_, nh_, "stable_frames", 5);
        config_.allow_area_fallback = parameter(private_nh_, nh_, "allow_area_fallback", false);
        config_.target_area = parameter(private_nh_, nh_, "target_area", 0.18);
        // 雷达前方净空兜底：防止面积判定漂移导致停太近/撞墙。
        // 0 = 关闭（仅用面积判定）。
        config_.area_stop_clearance = parameter(private_nh_, nh_, "area_stop_clearance", 0.30);
        // 抗过冲：减速曲线安全余量 + 过冲容忍带（详见 servo_geometry.h 注释）。
        config_.brake_factor = parameter(private_nh_, nh_, "brake_factor", 0.70);
        config_.reverse_deadband = parameter(private_nh_, nh_, "reverse_deadband", 0.05);
        // 横向增益距离自适应：接近终点时降低增益，避免左右摇摆。
        config_.enable_adaptive_lateral = parameter(private_nh_, nh_, "enable_adaptive_lateral", true);
        config_.adaptive_lateral_min_scale = parameter(private_nh_, nh_, "adaptive_lateral_min_scale", 0.35);
        // 面积分支：偏移大时先转向（横移不改方位角，会丢了目标）。
        config_.area_turn_threshold = parameter(private_nh_, nh_, "area_turn_threshold", 0.20);
        config_.area_turn_kp = parameter(private_nh_, nh_, "area_turn_kp", 0.90);
        config_.area_max_wz = parameter(private_nh_, nh_, "area_max_wz", 0.45);
        config_.area_turn_drive_scale = parameter(private_nh_, nh_, "area_turn_drive_scale", 0.50);
        // 2026-12-05 P61：一阶段"边前进边把车头转向目标"。
        // 用方位角(atan)而不是像素偏差做输入，大偏差时自然饱和。
        config_.aim_turn_enable = parameter(private_nh_, nh_, "aim_turn_enable", true);
        config_.aim_yaw_kp = parameter(private_nh_, nh_, "aim_yaw_kp", 1.20);
        config_.aim_yaw_max_wz = parameter(private_nh_, nh_, "aim_yaw_max_wz", 0.60);
        config_.aim_turn_deadband = parameter(private_nh_, nh_, "aim_turn_deadband", 0.06);
        // 2026-12-05 P62：一阶段横移对中增益。0 = 退回瞮准矢量分解。
        // center_error 是方位角不是横向偏移："朝纸转"消不掉横向偏移，
        // 必须靠横移把它真正做下去，二阶段才不需要横移。
        config_.align_lateral_gain =
            parameter(private_nh_, nh_, "align_lateral_gain", 2.00);
        // 瞄准平移（远段主策略）：速度矢量直接指向目标，不转向。
        config_.aim_lateral_gain = parameter(private_nh_, nh_, "aim_lateral_gain", 1.15);
        // 接近程度超过 target_area 的这个比例后，才允许转向做最终对中。
        config_.area_align_start_ratio = parameter(private_nh_, nh_, "area_align_start_ratio", 0.75);
        // 远程接近档：面积占比小 = 还很远，用较大速度走过去。
        config_.enable_approach = parameter(private_nh_, nh_, "enable_approach", false);
        config_.approach_area_threshold = parameter(private_nh_, nh_, "approach_area_threshold", 0.06);
        config_.approach_speed = parameter(private_nh_, nh_, "approach_speed", 0.55);
        config_.approach_accel = parameter(private_nh_, nh_, "approach_accel", 0.80);
        config_.approach_yaw_kp = parameter(private_nh_, nh_, "approach_yaw_kp", 0.90);
        config_.approach_max_wz = parameter(private_nh_, nh_, "approach_max_wz", 0.50);
        config_.approach_center_tolerance = parameter(private_nh_, nh_, "approach_center_tolerance", 0.22);
        config_.approach_lateral_kp = parameter(private_nh_, nh_, "approach_lateral_kp", 0.55);
        config_.approach_max_vy = parameter(private_nh_, nh_, "approach_max_vy", 0.28);
        config_.approach_clear_stop = parameter(private_nh_, nh_, "approach_clear_stop", 0.30);
        config_.approach_clear_slow = parameter(private_nh_, nh_, "approach_clear_slow", 1.00);
        // 斜向侵入的垂直预对齐：先用墙面法向把车头转正，再直行进入停车区。
        config_.enable_perp_align = parameter(private_nh_, nh_, "enable_perp_align", false);
        config_.perp_align_enter_yaw = parameter(private_nh_, nh_, "perp_align_enter_yaw", 0.35);
        config_.perp_align_done_yaw = parameter(private_nh_, nh_, "perp_align_done_yaw", 0.12);
        config_.perp_align_kp = parameter(private_nh_, nh_, "perp_align_kp", 1.20);
        config_.perp_align_max_wz = parameter(private_nh_, nh_, "perp_align_max_wz", 0.60);
        wall_config_.inlier_tolerance = parameter(private_nh_, nh_, "wall_inlier_tolerance", 0.025);
        wall_config_.max_rmse = parameter(private_nh_, nh_, "wall_max_rmse", 0.020);
        wall_config_.min_width = parameter(private_nh_, nh_, "wall_min_width", 0.25);
        wall_config_.min_inlier_ratio = parameter(private_nh_, nh_, "wall_min_inlier_ratio", 0.65);
        wall_config_.max_yaw = parameter(private_nh_, nh_, "wall_max_yaw", 0.70);
        wall_config_.min_points = parameter(private_nh_, nh_, "wall_min_points", 8);
        target_timeout_ = parameter(private_nh_, nh_, "target_timeout", 0.3);
        scan_timeout_ = parameter(private_nh_, nh_, "scan_timeout", 0.3);
        publish_rate_ = parameter(private_nh_, nh_, "publish_rate", 20.0);
        front_sector_ = parameter(private_nh_, nh_, "wall_front_sector", 0.50);
        // 前向走廊半宽（固定 |y|，不是角度扇区），用于接近阶段净空判断。
        approach_corridor_half_width_ =
            parameter(private_nh_, nh_, "approach_corridor_half_width", 0.15);
        max_wall_range_ = parameter(private_nh_, nh_, "wall_max_range", 3.0);
        base_frame_ = parameter(private_nh_, nh_, "base_frame", std::string("base_link"));
        // ---- 沿墙停车（map 系，不使用 /odom）----
        // 默认关闭：旧的"朝墙垂直逼近 + 边走边修 center_error"保持原样，
        // 打开后由 WallParkMachine 接管全部输出。
        enable_wall_park_ = parameter(private_nh_, nh_, "enable_wall_park", true);
        wall_park_.lock_frames = parameter(private_nh_, nh_, "wp_lock_frames", 5);
        wall_park_.center_tolerance = config_.center_tolerance;
        wall_park_.center_stable_frames = parameter(private_nh_, nh_, "wp_center_stable_frames", 5);
        wall_park_.center_kp = parameter(private_nh_, nh_, "wp_center_kp", 0.45);
        wall_park_.center_max_vy = parameter(private_nh_, nh_, "wp_center_max_vy", 0.20);
        // 复用同一套横移方向符号：两套逻辑必须一致，否则对中会朝反方向修。
        wall_park_.lateral_sign = config_.lateral_sign;
        wall_park_.lidar_rays = parameter(private_nh_, nh_, "wp_lidar_rays", 7);
        wall_park_.lidar_ray_spread = parameter(private_nh_, nh_, "wp_lidar_ray_spread", 0.35);
        wall_park_.lidar_median_frames = parameter(private_nh_, nh_, "wp_lidar_median_frames", 1);
        // 激光验证环节默认关闭：场景干扰小时它会因墙线容差/标定误差误判，
        // 一旦失败就卡在 LOST 不动。关闭后只取距离直接算点、转、走。
        wall_park_.verify_on_wall = parameter(private_nh_, nh_, "wp_verify_on_wall", false);
        // ABORT 后等待多少帧再重搜；20Hz 下 15 帧 ≈ 0.75s。
        wall_park_.abort_cooldown_frames = parameter(private_nh_, nh_, "wp_abort_cooldown_frames", 15);
        wall_park_.lidar_max_d = parameter(private_nh_, nh_, "wp_lidar_max_d", 4.0);
        wall_park_.lidar_min_d = parameter(private_nh_, nh_, "wp_lidar_min_d", 0.12);
        wall_park_.on_wall_tolerance = parameter(private_nh_, nh_, "wp_on_wall_tolerance", 0.12);
        wall_park_.parallel_tolerance = parameter(private_nh_, nh_, "wp_parallel_tolerance", 0.07);
        wall_park_.turn_kp = parameter(private_nh_, nh_, "wp_turn_kp", 1.40);
        wall_park_.turn_max_wz = parameter(private_nh_, nh_, "wp_turn_max_wz", 0.55);
        wall_park_.settle_frames = parameter(private_nh_, nh_, "wp_settle_frames", 5);
        wall_park_.drive.along_tol = parameter(private_nh_, nh_, "wp_along_tol", 0.04);
        wall_park_.drive.d_tol = parameter(private_nh_, nh_, "wp_d_tol", 0.05);
        wall_park_.drive.yaw_tol = parameter(private_nh_, nh_, "wp_yaw_tol", 0.07);
        wall_park_.drive.max_vx = parameter(private_nh_, nh_, "wp_max_vx", 0.35);
        wall_park_.drive.max_vy = parameter(private_nh_, nh_, "wp_max_vy", 0.22);
        wall_park_.drive.max_wz = parameter(private_nh_, nh_, "wp_max_wz", 0.55);
        wall_park_.drive.kp_along = parameter(private_nh_, nh_, "wp_kp_along", 1.20);
        wall_park_.drive.kp_lateral = parameter(private_nh_, nh_, "wp_kp_lateral", 1.00);
        wall_park_.drive.kp_yaw = parameter(private_nh_, nh_, "wp_kp_yaw", 1.40);
        wall_park_.drive.near_speed = parameter(private_nh_, nh_, "wp_near_speed", 0.05);
        wall_park_.drive.near_distance = parameter(private_nh_, nh_, "wp_near_distance", 0.10);
        // 雷达安装位置（base_link 系）与 0° 线偏角标定量。
        // 本车雷达装在车体正中心（与 base_link 重合），故安装偏移为 0。
        // 若改动安装位置必须重新标定：lidar_x 直接平移"纸下方墙点"的解算结果。
        lidar_x_ = parameter(private_nh_, nh_, "lidar_x", 0.0);
        lidar_y_ = parameter(private_nh_, nh_, "lidar_y", 0.0);
        lidar_mount_yaw_ = parameter(private_nh_, nh_, "lidar_mount_yaw", 0.0);
        lidar_yaw_offset_ = parameter(private_nh_, nh_, "lidar_yaw_offset", 0.0);
        final_visual_check_ = parameter(private_nh_, nh_, "final_visual_check", false);
        map_frame_ = parameter(private_nh_, nh_, "map_frame", std::string("map"));
        if (!validParameters()) throw std::runtime_error("视觉伺服参数无效，拒绝启动");
        controller_.reset(new vision_control::ServoController(config_));
        wall_parker_.reset(new vision_control::WallParkMachine(wall_park_));
        target_sub_ = nh_.subscribe("/vision/target", 1, &VisualServo::targetCb, this);
        scan_sub_ = nh_.subscribe(parameter(private_nh_, nh_, "scan_topic", std::string("/scan")),
                                  1, &VisualServo::scanCb, this);
        stamped_pub_ = nh_.advertise<geometry_msgs::TwistStamped>("/cmd_vel_vision_stamped", 1);
        legacy_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel_vision", 1);
        status_pub_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("/visual_servo/status", 1);
        timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_), &VisualServo::tick, this);
    }

private:
    bool validParameters() const {
        const double finite_values[] = {config_.center_x, config_.lateral_sign, config_.kp_x,
            config_.kp_y, config_.kp_yaw, config_.max_vx, config_.max_vy, config_.max_wz,
            config_.max_reverse, config_.near_speed, config_.near_distance, config_.accel_x,
            config_.accel_y, config_.accel_yaw, config_.standoff, config_.distance_tolerance,
            config_.center_tolerance, config_.yaw_tolerance, config_.stable_time, config_.target_area,
            target_timeout_, scan_timeout_, publish_rate_, front_sector_, max_wall_range_,
            wall_config_.inlier_tolerance, wall_config_.max_rmse, wall_config_.min_width,
            wall_config_.min_inlier_ratio, wall_config_.max_yaw};
        for (double value : finite_values) if (!std::isfinite(value)) return false;
        return config_.center_x > 0.0 && config_.center_x < 1.0 &&
            std::abs(config_.lateral_sign) == 1.0 && config_.kp_x > 0.0 && config_.kp_y > 0.0 &&
            config_.kp_yaw > 0.0 && config_.max_vx > 0.0 && config_.max_vy > 0.0 && config_.max_wz > 0.0 &&
            config_.max_reverse >= 0.0 && config_.near_speed > 0.0 && config_.near_distance > 0.0 &&
            config_.accel_x > 0.0 && config_.accel_y > 0.0 && config_.accel_yaw > 0.0 &&
            config_.standoff > 0.0 && config_.distance_tolerance > 0.0 && config_.center_tolerance > 0.0 &&
            // 2026-12-05 P60：wall_engage_ratio 必须 >1（否则接管距离比
            // standoff 还小，永远进不了精调档），上限 5.0。
            config_.wall_engage_ratio > 1.0 && config_.wall_engage_ratio <= 5.0 &&
            // 2026-12-05 P61：一阶段"边前进边转向"参数范围。
            // aim_yaw_kp 允许 0（等价关闭转向）；角速度上限不超过 1.5，
            // 再大就会重现 P31 的"刚识别到就把纸甩出视场"。
            config_.aim_yaw_kp >= 0.0 && config_.aim_yaw_kp <= 5.0 &&
            config_.aim_yaw_max_wz > 0.0 && config_.aim_yaw_max_wz <= 1.5 &&
            config_.aim_turn_deadband >= 0.0 && config_.aim_turn_deadband < 0.5 &&
            // 2026-12-05 P62：align_lateral_gain 0 = 关闭（退回瞮准矢量），
            // 上限 10：ce=0.5 时 5 m/s，早已被 max_vy 钳，留余量不报错。
            config_.align_lateral_gain >= 0.0 && config_.align_lateral_gain <= 10.0 &&
            // 2026-12-05 P57：max_planar_sum 0=关闭；>0 时必须 >= max_vx 否则恒被削
            config_.max_planar_sum >= 0.0 && config_.max_planar_sum <= 3.0 &&
            config_.speed_decay_span_ratio >= 0.05 && config_.speed_decay_span_ratio <= 1.0 &&
            // stable_time/stable_frames 下限各自放宽到 0.2s / 2 帧：
            // 规则允许的到位偏差很大（见 vision.launch 注释），
            // 到位确认不必等太久；抗抖由状态机的 reached_stable_time 二次把关。
            config_.yaw_tolerance > 0.0 && config_.stable_time >= 0.2 && config_.stable_frames >= 2 &&
            config_.target_area > 0.0 && config_.target_area < 1.0 && target_timeout_ > 0.0 &&
            // 上限从 0.3 放宽：相机 15fps + CPU 抖动时 0.3s 太紧，
            // 两帧不来就判丢失，导致 VISUAL 反复退出。
            target_timeout_ <= 1.0 && scan_timeout_ > 0.0 && scan_timeout_ <= 0.5 &&
            publish_rate_ >= 10.0 && publish_rate_ <= 100.0 && front_sector_ > 0.0 && front_sector_ < 1.57 &&
            approach_corridor_half_width_ > 0.0 && approach_corridor_half_width_ < 1.0 &&
            config_.approach_area_threshold > 0.0 && config_.approach_area_threshold < 1.0 &&
            config_.approach_speed > 0.0 && config_.approach_accel > 0.0 &&
            config_.approach_max_wz > 0.0 && config_.approach_max_vy > 0.0 &&
            config_.approach_clear_stop >= 0.0 && config_.approach_clear_slow > config_.approach_clear_stop &&
            // 净空停车门限必须小于停车距离，否则"净空足够"与"到位"矛盾，永远到不了。
            config_.approach_clear_stop < config_.standoff &&
            config_.perp_align_done_yaw > 0.0 && config_.perp_align_enter_yaw > config_.perp_align_done_yaw &&
            config_.area_stop_clearance >= 0.0 &&
            config_.brake_factor > 0.0 && config_.brake_factor <= 1.0 &&
            // 2026-11-30：上限 0.20 -> 0.40。
            // 现场实测：车冲过 standoff 后停在净空 0.20m（standoff=0.45），
            // 于是 distance_error = 0.20-0.45 = -0.25；而 inward_tolerance
            // 取 max(distance_tolerance, reverse_deadband)=max(0.12,0.10)=0.12，
            // -0.25 < -0.12 -> at_distance 永远为假 -> 永远宣告不了 REACHED
            // -> 只能以 max_reverse(0.03 m/s) 慢慢后退，退 0.25m 要 8 秒，
            //    期间还不断摆动。这就是用户说的"最后 2s 慢微调"。
            // 按 REQUEST 规则核算：终点区 0.8x0.8m、车 0.35x0.22m、
            // 只需 2/3 投影在区内 -> 纵深可偏 34cm，所以接受至 30cm 过冲合法。
            config_.reverse_deadband >= 0.0 && config_.reverse_deadband <= 0.40 &&
            config_.adaptive_lateral_min_scale > 0.0 && config_.adaptive_lateral_min_scale <= 1.0 &&
            config_.area_turn_threshold > 0.0 && config_.area_turn_threshold < 0.5 &&
            config_.area_turn_kp > 0.0 && config_.area_max_wz > 0.0 &&
            config_.area_turn_drive_scale >= 0.0 && config_.area_turn_drive_scale <= 1.0 &&
            config_.aim_lateral_gain > 0.0 && config_.aim_lateral_gain <= 5.0 &&
            config_.area_align_start_ratio > 0.0 && config_.area_align_start_ratio <= 1.0 &&
            max_wall_range_ > config_.standoff && wall_config_.inlier_tolerance > 0.0 &&
            wall_config_.max_rmse > 0.0 && wall_config_.min_width > 0.0 &&
            wall_config_.min_inlier_ratio > 0.5 && wall_config_.min_inlier_ratio <= 1.0 &&
            wall_config_.max_yaw > 0.0 && wall_config_.max_yaw < 1.57 && wall_config_.min_points >= 4;
    }

    bool fresh(const ros::Time& stamp, const ros::Time& received, double timeout,
               const ros::Time& now) const {
        double age = (now - stamp).toSec(), reception_age = (now - received).toSec();
        return !stamp.isZero() && age >= -0.05 && age <= timeout &&
               reception_age >= -0.05 && reception_age <= timeout;
    }

    void targetCb(const geometry_msgs::Vector3Stamped::ConstPtr& msg) {
        const auto& v = msg->vector;
        const ros::Time now = ros::Time::now();
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
            v.x < 0.0 || v.x > 1.0 || v.y < 0.0 || v.y > 1.0 || v.z <= 0.0 || v.z > 1.0 ||
            msg->header.frame_id.empty() || !fresh(msg->header.stamp, now, target_timeout_, now)) {
            target_fault_ = true;
            ROS_WARN_THROTTLE(1.0, "拒绝无效/过期视觉目标"); return;
        }
        // 队列重放与重复图像不能延长目标寿命，也不能计入到达稳态。
        if (target_seen_ && msg->header.stamp <= target_.header.stamp) return;
        target_ = *msg; target_received_ = now; target_seen_ = true; target_fault_ = false; ++target_seq_;
    }

    void scanCb(const sensor_msgs::LaserScan::ConstPtr& msg) {
        const ros::Time now = ros::Time::now();
        scan_good_ = false;
        if (msg->header.frame_id.empty() || !fresh(msg->header.stamp, now, scan_timeout_, now) ||
            !std::isfinite(msg->angle_min) || !std::isfinite(msg->angle_increment) || msg->angle_increment == 0.0 ||
            !std::isfinite(msg->range_min) || !std::isfinite(msg->range_max) ||
            msg->range_min < 0.0 || msg->range_max <= msg->range_min) return;
        tf2::Transform transform;
        transform.setIdentity();
        try {
            if (msg->header.frame_id != base_frame_) {
                auto tf = tf_buffer_.lookupTransform(base_frame_, msg->header.frame_id,
                                                     msg->header.stamp, ros::Duration(0.02));
                tf2::fromMsg(tf.transform, transform);
            }
        } catch (const tf2::TransformException& error) {
            ROS_WARN_THROTTLE(1.0, "雷达到 %s 的 TF 不可用: %s", base_frame_.c_str(), error.what()); return;
        }
        // 雷达安装高度不影响二维墙距；倾斜扫描平面则不能冒充水平几何测量。
        const tf2::Vector3 normal = transform.getBasis() * tf2::Vector3(0.0, 0.0, 1.0);
        if (std::hypot(normal.x(), normal.y()) > 0.15) return;
        std::vector<vision_control::Point2> points;
        // 前向净空 = "车体正前方直行走廊内最近点的前向距离(x)"。
        // 必须用固定的 |y| 走廊宽度，不能用角度扇区：
        //   角度扇区在远处会张得很宽，把墙边/门框都算进来。
        //   实测踩过：±34° 扇区在目标只差 0.5m 时，最近点来自 +25° 的墙边
        //   (0.41m)，把车永久锁死在离纸 2m 外。
        double front_clear = -1.0;
        const size_t stride = std::max<size_t>(1, msg->ranges.size() / 720);
        for (size_t i = 0; i < msg->ranges.size(); i += stride) {
            const double range = msg->ranges[i];
            if (!std::isfinite(range) || range <= msg->range_min || range >= msg->range_max) continue;
            const double angle = msg->angle_min + i * msg->angle_increment;
            tf2::Vector3 point = transform * tf2::Vector3(range * std::cos(angle), range * std::sin(angle), 0.0);
            if (!(point.x() > 0.05) ) continue;
            // 走廊内：只看横向落在车体宽度内的点，其 x 就是前进会遇到的距离。
            if (std::abs(point.y()) <= approach_corridor_half_width_ &&
                point.x() <= max_wall_range_) {
                if (front_clear < 0.0 || point.x() < front_clear) front_clear = point.x();
            }
            const double bearing = std::atan2(point.y(), point.x());
            if (std::hypot(point.x(), point.y()) <= max_wall_range_ &&
                std::abs(bearing) <= front_sector_)
                points.push_back({point.x(), point.y()});
        }
        front_clear_ = front_clear;
        // 正前方 K 根射线的中位数：沿墙停车用它求"纸下方墙点"的距离。
        // 取中位而非最近点：白板有接缝/支架，最近点容易被局部凸起带偏。
        // 只统计落在车头 ±lidar_ray_spread/2 内的射线。
        {
            std::vector<double> rays;
            const double half_spread = wall_park_.lidar_ray_spread * 0.5;
            for (size_t i = 0; i < msg->ranges.size(); ++i) {
                const double range = msg->ranges[i];
                if (!std::isfinite(range) || range <= msg->range_min || range >= msg->range_max)
                    continue;
                // 安装偏角参与角度判断：标定值不准会导致取错射线。
                const double angle = msg->angle_min + i * msg->angle_increment + lidar_yaw_offset_;
                if (std::abs(vision_control::wrapAngle(angle)) > half_spread) continue;
                rays.push_back(range);
            }
            if (static_cast<int>(rays.size()) >= std::max(1, wall_park_.lidar_rays)) {
                // 取最靠近车头正中的 lidar_rays 根（按角度排序后的中间部分）。
                const int k = wall_park_.lidar_rays;
                const size_t mid = rays.size() / 2;
                const size_t begin = mid > static_cast<size_t>(k / 2) ? mid - k / 2 : 0;
                const size_t end = std::min(rays.size(), begin + static_cast<size_t>(k));
                std::vector<double> picked(rays.begin() + static_cast<long>(begin),
                                           rays.begin() + static_cast<long>(end));
                std::nth_element(picked.begin(), picked.begin() + static_cast<long>(picked.size() / 2),
                                 picked.end());
                center_range_ = picked[picked.size() / 2];
                center_range_valid_ = true;
            } else {
                center_range_ = -1.0;
                center_range_valid_ = false;
            }
        }
        // 按角度顺序等距取样，将拟合开销限制为最多128点。
        std::vector<vision_control::Point2> sampled;
        if (points.size() > 128) {
            for (size_t i = 0; i < 128; ++i) sampled.push_back(points[i * (points.size() - 1) / 127]);
        } else sampled = points;
        wall_ = vision_control::fitWall(sampled, wall_config_);
        scan_stamp_ = msg->header.stamp; scan_received_ = now; scan_good_ = true;
        // 用与本次扫描同一时间戳的 TF 缓存 map->base_link，供沿墙直行使用。
        // 不用 /odom：麦轮打滑会让轮式里程计偏离，而停车区单侧只有 0.4m。
        try {
            const auto tf = tf_buffer_.lookupTransform(map_frame_, base_frame_, msg->header.stamp,
                                                       ros::Duration(0.05));
            base_map_.x = tf.transform.translation.x;
            base_map_.y = tf.transform.translation.y;
            base_yaw_ = tf2::getYaw(tf.transform.rotation);
            base_pose_valid_ = true;
            base_pose_stamp_ = msg->header.stamp;
        } catch (const tf2::TransformException& error) {
            // map->base_link 缺失通常意味着定位未就绪；沿墙阶段会因此暂缓。
            ROS_WARN_THROTTLE(2.0, "map->%s 不可用: %s", base_frame_.c_str(), error.what());
            base_pose_valid_ = false;
        }
    }

    static diagnostic_msgs::KeyValue value(const std::string& key, double number) {
        diagnostic_msgs::KeyValue output; output.key = key;
        std::ostringstream stream; stream << number; output.value = stream.str(); return output;
    }

    // 把 base_link 系拟合出的墙转成 map 系固定墙线。
    // 关键点：B 点之后不再重新 fitWall（大角度会被 max_yaw 拒掉），
    // 只用这一次的拟合结果 + 当时的 map 位姿，固化成 map 系常量。
    bool lockedWallFromLocal(vision_control::WallLine* out) const {
        if (!wall_.valid || !base_pose_valid_) return false;
        // 局部墙面法向 (cos yaw, sin yaw) 转到 map 系；
        // 局部墙面到 base_link 的距离就是沿法线的前向距离。
        const double phi = base_yaw_ + wall_.yaw;
        const vision_control::Vec2 normal{std::cos(phi), std::sin(phi)};
        // 墙面上离 base_link 最近的点：沿着法线往回退 wall_.distance。
        const vision_control::Vec2 point{base_map_.x - normal.x * wall_.distance,
                                         base_map_.y - normal.y * wall_.distance};
        *out = vision_control::makeWallLine(point, normal, config_.standoff);
        return out->valid;
    }

    void runWallPark(const ros::Time& now, vision_control::ServoOutput* output) {
        vision_control::WallParkMachine& m = *wall_parker_;
        const bool target_fresh =
            target_seen_ && fresh(target_.header.stamp, target_received_, target_timeout_, now);
        const double center_error = config_.center_x - target_.vector.x;

        // 1) B 点锁墙：只在 WAIT_WALL 阶段采信 fitWall 结果。
        if (m.phase() == vision_control::WallParkPhase::WAIT_WALL) {
            vision_control::WallLine locked;
            m.observeWall(lockedWallFromLocal(&locked), locked);
        }
        // 2) 找纸 / 对中
        m.observeTarget(target_fresh, center_error);
        // 3) 激光验证：雷达原点必须由 base_link 位姿 + 安装参数换算，
        //    直接把 base_link 位姿当雷达原点会让命中点整体偏移一个安装距离。
        if (m.phase() == vision_control::WallParkPhase::VERIFY_TARGET) {
            const vision_control::Vec2 lidar_origin =
                vision_control::lidarOriginFromBase(base_map_, base_yaw_, lidar_x_, lidar_y_);
            const double lidar_yaw =
                vision_control::lidarYawFromBase(base_yaw_, lidar_mount_yaw_);
            m.observeLidar(center_range_valid_ && scan_good_ && base_pose_valid_, center_range_,
                           lidar_origin, lidar_yaw, base_map_);
        }
        // 4) 前进阶段用 map 位姿（不用 /odom）。
        if (base_pose_valid_) m.observePose(base_map_, base_yaw_);

        // 5) 状态映射：阶段机内部状态直接作为 /visual_servo/status 的 message。
        vision_control::WallParkOutput cmd;
        const bool moving = base_pose_valid_ && m.command(base_map_, base_yaw_, &cmd);
        output->vx = moving ? cmd.vx : 0.0;
        output->vy = moving ? cmd.vy : 0.0;
        output->wz = moving ? cmd.wz : 0.0;
        output->state = vision_control::wallParkPhaseName(m.phase());
        // 尚未锁定墙面也允许状态机等待（WAIT_WALL 不该被当作 LOST）。
        if (!moving && m.phase() == vision_control::WallParkPhase::WAIT_WALL) output->state = "WAITING";
    }

    void tick(const ros::TimerEvent&) {
        const ros::Time now = ros::Time::now();
        bool target_fresh = target_seen_ && fresh(target_.header.stamp, target_received_, target_timeout_, now);
        bool scan_fresh = scan_good_ && fresh(scan_stamp_, scan_received_, scan_timeout_, now);
        vision_control::ServoOutput output;
        if (enable_wall_park_) {
            runWallPark(now, &output);
        } else if (target_fault_) {
            output = controller_->stop("FAULT", now.toSec());
        } else {
            output = controller_->step(now.toSec(), target_seen_, target_fresh, target_.vector.x,
                                       target_.vector.z, target_seq_, scan_fresh, wall_, front_clear_);
        }
        geometry_msgs::TwistStamped speed;
        speed.header = target_.header;  // 速度与状态保留目标源时间，race 不能重放过期输入。
        speed.header.frame_id = base_frame_;
        speed.twist.linear.x = output.vx; speed.twist.linear.y = output.vy; speed.twist.angular.z = output.wz;
        // 2026-11-30 新增：视觉段 1Hz 诊断，用于定位"第一阶段横向速度不够、
        // 移动方向不正对蓝纸"到底出在指令侧还是物理侧。
        //
        // 2026-11-30 二次修正：ce 与 want_deg 原来算错了。
        //   原先直接拿 target_.vector.x（画面质心，0..1）当 ce 打印，
        //   但 servo_geometry 里真实的 center_error = center_x(0.5) - 质心，
        //   既减了 0.5 又**反了号**。于是日志里 ce=0.686 实际对应 ce=-0.186，
        //   want_deg 也算成 atan(0.686*1.15)=38.3°，而真实应为
        //   atan(0.186*1.15)=12.1° —— 与 aim_deg 本来完全一致，
        //   却看起来"指令角远小于应有角"，差点又误判成软件 bug。
        //   现在直接用同一套定义，保证两者可比。
        //
        // 打印内容与判读方法：
        //   ce      = center_x - 质心（与 controller 内部完全一致，正=纸在左）
        //   area    = 目标面积占比（与 target_area 比得到接近程度）
        //   cmd_vx/vy/wz = 实际下发的速度分量
        //   aim_deg = atan2(|vy|, vx) 换算成"指令要求的行进角"
        //   want_deg= atan(|ce| * aim_lateral_gain) 按当前增益应有的行进角
        //   clear   = 雷达前方净空（<0 表示无效），偏小会把 speed 打折
        //   state   = TRACKING / ALIGNED / REACHED / FAULT
        //
        // 判读：
        //   若 aim_deg ≈ want_deg  -> 指令侧正确，实际走偏是**底盘横移跟不上**
        //                              （打滑/固件约束），属物理侧
        //   若 aim_deg << want_deg -> 指令被某处压小（看 clear 是否偏小）
        //   若 cmd_wz≠0 而 cmd_vx≈0 -> 正在原地转向（末段对中）
        {
            const double ce = config_.center_x - target_.vector.x;
            ROS_INFO_THROTTLE(1.0,
                "[vis] ce=%.3f area=%.4f cmd_vx=%.3f cmd_vy=%.3f cmd_wz=%.3f "
                "aim_deg=%.1f want_deg=%.1f clear=%.2f state=%s",
                ce, target_.vector.z, output.vx, output.vy, output.wz,
                (output.vx > 1e-6 ? std::atan2(std::abs(output.vy), output.vx) * 180.0 / M_PI : 0.0),
                std::atan(std::abs(ce) * config_.aim_lateral_gain) * 180.0 / M_PI,
                front_clear_, output.state.c_str());
        }
        stamped_pub_.publish(speed);
        legacy_pub_.publish(speed.twist);
        diagnostic_msgs::DiagnosticArray status;
        status.header = target_.header;
        diagnostic_msgs::DiagnosticStatus item;
        item.name = "visual_servo"; item.hardware_id = "blue_target_wall_servo"; item.message = output.state;
        item.level = output.state == "FAULT" ? diagnostic_msgs::DiagnosticStatus::ERROR :
                     (output.state == "LOST" || output.state == "WAITING" ? diagnostic_msgs::DiagnosticStatus::WARN :
                      diagnostic_msgs::DiagnosticStatus::OK);
        item.values.push_back(value("target_fresh", target_fresh));
        item.values.push_back(value("scan_fresh", scan_fresh));
        item.values.push_back(value("wall_valid", wall_.valid && scan_fresh));
        item.values.push_back(value("wall_distance_m", wall_.distance));
        item.values.push_back(value("wall_yaw_rad", wall_.yaw));
        item.values.push_back(value("wall_rmse_m", wall_.rmse));
        item.values.push_back(value("wall_inliers", wall_.inliers));
        item.values.push_back(value("center_error", config_.center_x - target_.vector.x));
        item.values.push_back(value("standoff_distance_m", config_.standoff));
        // 接近阶段诊断：净空 <0 表示走廊内无点（未限制速度）。
        item.values.push_back(value("front_clear_m", front_clear_));
        item.values.push_back(value("target_area", target_.vector.z));
        item.values.push_back(value("wall_yaw_for_align", wall_.valid ? wall_.yaw : 0.0));
        status.status.push_back(item); status_pub_.publish(status);
    }

    ros::NodeHandle nh_, private_nh_;
    ros::Subscriber target_sub_, scan_sub_;
    ros::Publisher stamped_pub_, legacy_pub_, status_pub_;
    ros::Timer timer_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    vision_control::ServoConfig config_;
    vision_control::WallConfig wall_config_;
    std::unique_ptr<vision_control::ServoController> controller_;
    vision_control::Wall wall_;
    geometry_msgs::Vector3Stamped target_;
    ros::Time target_received_, scan_received_, scan_stamp_;
    bool target_seen_ = false, target_fault_ = false, scan_good_ = false;
    unsigned long target_seq_ = 0;
    double target_timeout_, scan_timeout_, publish_rate_, front_sector_, max_wall_range_;
    double approach_corridor_half_width_ = 0.15;
    double front_clear_ = -1.0;
    std::string base_frame_;
    std::string map_frame_ = "map";

    // ---- 沿墙停车 ----
    bool enable_wall_park_ = true;
    vision_control::WallParkParams wall_park_;
    std::unique_ptr<vision_control::WallParkMachine> wall_parker_;
    double lidar_x_ = 0.0, lidar_y_ = 0.0, lidar_mount_yaw_ = 0.0, lidar_yaw_offset_ = 0.0;
    bool final_visual_check_ = false;
    // 正前方 K 根射线的多帧中位数（含安装偏角修正）。
    double center_range_ = -1.0;
    bool center_range_valid_ = false;
    // map->base_link 位姿（沿墙直行阶段的唯一位姿来源，不用 /odom）。
    vision_control::Vec2 base_map_;
    double base_yaw_ = 0.0;
    bool base_pose_valid_ = false;
    ros::Time base_pose_stamp_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "visual_servo_node");
    try { VisualServo servo; ros::spin(); }
    catch (const std::exception& error) { ROS_FATAL("%s", error.what()); return 1; }
    return 0;
}
