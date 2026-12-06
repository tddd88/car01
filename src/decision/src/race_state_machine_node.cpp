#include <actionlib/client/simple_action_client.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2/utils.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <string>

using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;

class RaceStateMachine {
 public:
  enum class State { WAIT_READY, NAVIGATING, SEARCHING, VISUAL, PAUSED, FINISHED, FAULT };

  RaceStateMachine()
      : pnh_("~"), ac_("move_base", true), tf_listener_(tf_buffer_), state_(State::WAIT_READY) {
    pnh_.param("auto_start", auto_start_, true);
    pnh_.param("allow_visual_during_navigation", allow_visual_during_navigation_, true);
    pnh_.param("readiness_timeout", readiness_timeout_, 1.0);
    // 心跳/scan 短暂丢失的容忍时长。
    // 背景：Pi 4B 上 Cartographer + move_base 抢 CPU 时，回调延迟 1~2s 很常见。
    // 原来 readiness_timeout=0.5s 直接判 FAULT，导致 SEARCHING 时
    // “没转满一圈就停”：实测 16:16 因 localization 心跳断 6s 就停，
    // 16:17 因 scan 判定过期 9s 就停（9s×0.5rad/s≈258°，转不满一圈）。
    // 现在分两级：超过 readiness_timeout 先停车等待（不换状态、不消耗重试次数），
    // 超过 stale_fault_timeout 才判 FAULT。
    pnh_.param("stale_fault_timeout", stale_fault_timeout_, 4.0);
    pnh_.param("tf_timeout", tf_timeout_, 0.5);
    pnh_.param("nav_cmd_timeout", nav_cmd_timeout_, 0.5);
    pnh_.param("vision_cmd_timeout", vision_cmd_timeout_, 0.3);
    pnh_.param("target_timeout", target_timeout_, 0.3);

    pnh_.param("goal_timeout", goal_timeout_, 120.0);
    // 0.5 = 与手柄右摇杆推满(joy_repeat scale_vth)及 TEB max_vel_theta 等速。
    pnh_.param("search_speed", search_speed_, 0.50);
    pnh_.param("search_max_time", search_max_time_, 20.0);
    pnh_.param("search_max_angle", search_max_angle_, 6.3);
    pnh_.param("search_max_attempts", search_max_attempts_, 1);
    pnh_.param("target_stable_time", target_stable_time_, 0.4);
    // 2026-12-02：导航→视觉接管的距离门槛（参照 B 点）。
    // 详见成员声明处与 NAVIGATING 分支的注释。
    // 注：同批加的"起步朝向保护"三项参数已在 P46 删除（改用 TEB via points）。
    pnh_.param("nav_takeover_max_dist", nav_takeover_max_dist_, 1.0);
    pnh_.param("reached_stable_time", reached_stable_time_, 0.8);
    // 进入 VISUAL 后等待视觉首帧状态的宽限期，避免"状态未就绪"被误判为目标丢失。
    pnh_.param("visual_grace_timeout", visual_grace_timeout_, 1.0);
    // 视觉短暂丢帧的容忍时长。实测相机 12.5Hz + Pi 抖动时 target_fresh 会
    // 在 0/1 间来回跳，原实现一帧失败就退出 VISUAL 并消耗一次重搜，
    // 5 次后进 FAULT（车停在离终点很远的地方）。
    // 1.5s 相当于允许连续丢 18 帧，足以滤掉偶发抖动。
    pnh_.param("visual_lost_grace", visual_lost_grace_, 1.5);
    // FAULT 后视觉连续正常多久自动恢复。0 表示不自动恢复。
    pnh_.param("fault_recover_time", fault_recover_time_, 1.0);
    // P1-3: VISUAL 稳态判据久不成立时的兜底停车。
    // visual_standoff 必须与 vision.launch 的 standoff_distance 保持一致，
    // 否则兜底放行的距离与实际停车目标不符。
    pnh_.param("visual_max_time", visual_max_time_, 25.0);
    pnh_.param("visual_standoff", visual_standoff_, 0.45);
    pnh_.param("visual_park_window", visual_park_window_, 0.15);
    // 远程接近(APPROACH)阶段的超时倍率：B 点可能离终点好几米，
    // 按 0.55 m/s 算 8m 需 15s，再留余量给转向/摆正。
    pnh_.param("approach_timeout_factor", approach_timeout_factor_, 3.0);

    waypoint_sub_ = nh_.subscribe("/vision_start_point", 1, &RaceStateMachine::waypointCb, this);
    nav_vel_sub_ = nh_.subscribe("/cmd_vel_nav", 5, &RaceStateMachine::navVelCb, this);
    // 2026-12-02 P52：全局路径用于 [nav] 的 path_brg 诊断字段。
    global_plan_sub_ = nh_.subscribe("/move_base/NavfnROS/plan", 1,
                                     &RaceStateMachine::globalPlanCb, this);
    target_sub_ = nh_.subscribe("/vision/target", 5, &RaceStateMachine::targetCb, this);
    vision_vel_sub_ = nh_.subscribe("/cmd_vel_vision_stamped", 5, &RaceStateMachine::visionVelCb, this);
    vision_status_sub_ = nh_.subscribe("/visual_servo/status", 5, &RaceStateMachine::visionStatusCb, this);
    scan_sub_ = nh_.subscribe("/scan", 2, &RaceStateMachine::scanCb, this);
    control_ready_sub_ = nh_.subscribe("/control/ready", 5, &RaceStateMachine::controlReadyCb, this);
    manual_sub_ = nh_.subscribe("/control/manual_active", 5, &RaceStateMachine::manualCb, this);
    safety_ready_sub_ = nh_.subscribe("/safety/ready", 5, &RaceStateMachine::safetyReadyCb, this);
    localization_ready_sub_ = nh_.subscribe("/localization/ready", 5, &RaceStateMachine::localizationReadyCb, this);
    auto_pub_ = nh_.advertise<geometry_msgs::TwistStamped>("/cmd_vel_auto", 5);
    state_pub_ = nh_.advertise<std_msgs::String>("/race/state", 1, true);
    start_srv_ = nh_.advertiseService("/race/start", &RaceStateMachine::startSrv, this);
    pause_srv_ = nh_.advertiseService("/race/pause", &RaceStateMachine::pauseSrv, this);
    resume_srv_ = nh_.advertiseService("/race/resume", &RaceStateMachine::resumeSrv, this);
    reset_srv_ = nh_.advertiseService("/race/reset", &RaceStateMachine::resetSrv, this);
    publishState();
  }

  void run() {
    ros::Rate rate(20.0);
    while (ros::ok()) { ros::spinOnce(); tick(); rate.sleep(); }
  }

 private:
  static bool finitePose(const geometry_msgs::PoseStamped& p) {
    const auto& q = p.pose.orientation;
    const double n = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    return p.header.frame_id == "map" && std::isfinite(p.pose.position.x) &&
           std::isfinite(p.pose.position.y) && std::isfinite(n) && std::abs(n - 1.0) < 1e-2;
  }
  void waypointCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    waypoint_valid_ = finitePose(*msg);
    if (waypoint_valid_) waypoint_ = *msg;
    else ROS_ERROR("拒绝无效预备点：必须是 map 坐标、有限数值和归一化四元数");
  }
  void navVelCb(const geometry_msgs::Twist::ConstPtr& msg) { nav_vel_ = *msg; nav_vel_time_ = ros::Time::now(); }
  // 2026-12-02 P52：订阅全局路径，供 pathBearingDeg() 计算"规划希望车朝哪走"。
  // 只做观测，不参与任何控制决策。
  void globalPlanCb(const nav_msgs::Path::ConstPtr& msg) { global_plan_ = *msg; }
  void targetCb(const geometry_msgs::Vector3Stamped::ConstPtr& msg) {
    if (msg->header.stamp.isZero() || !std::isfinite(msg->vector.x) || !std::isfinite(msg->vector.y) ||
        !std::isfinite(msg->vector.z) || msg->vector.x < 0 || msg->vector.x > 1 ||
        msg->vector.y < 0 || msg->vector.y > 1 || msg->vector.z < 0 || msg->vector.z > 1) return;
    if (!targetFresh()) target_first_time_ = ros::Time::now();
    target_time_ = msg->header.stamp;
  }
  void visionVelCb(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    if (!msg->header.stamp.isZero()) { vision_vel_ = *msg; vision_vel_recv_time_ = ros::Time::now(); }
  }
  void visionStatusCb(const diagnostic_msgs::DiagnosticArray::ConstPtr& msg) {
    if (msg->status.empty() || msg->status[0].name != "visual_servo" || msg->header.stamp.isZero()) return;
    vision_status_ = msg->status[0].message;
    vision_status_stamp_ = msg->header.stamp;
    vision_status_recv_time_ = ros::Time::now();
    // P1-3: 解析墙面诊断值，供"超时但已到达停车区附近"的兜底判定。
    // 缺失或不可解析时一律当作无效，宁可回重搜也不误报到达。
    wall_valid_ = false; wall_distance_ = 0.0;
    for (const auto& kv : msg->status[0].values) {
      if (kv.key == "wall_valid") {
        wall_valid_ = (kv.value == "1" || kv.value == "1.000000" || kv.value == "true");
      } else if (kv.key == "wall_distance_m") {
        try { wall_distance_ = std::stod(kv.value); }
        catch (const std::exception&) { wall_distance_ = 0.0; wall_valid_ = false; }
      }
    }
    if (vision_status_ == "REACHED") { if (reached_since_.isZero()) reached_since_ = ros::Time::now(); }
    else reached_since_ = ros::Time();
  }
  void scanCb(const sensor_msgs::LaserScan::ConstPtr& msg) { scan_time_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp; }
  void controlReadyCb(const std_msgs::Bool::ConstPtr& msg) { control_ready_ = msg->data; control_ready_time_ = ros::Time::now(); }
  void manualCb(const std_msgs::Bool::ConstPtr& msg) {
    manual_active_ = msg->data; manual_time_ = ros::Time::now();
    if (msg->data) {
      manual_latched_ = true;
      pauseForManual();  // 回调当下即取消 goal，避免一次快速按放被循环采样漏掉。
    }
  }
  void safetyReadyCb(const std_msgs::Bool::ConstPtr& msg) { safety_ready_ = msg->data; safety_ready_time_ = ros::Time::now(); }
  void localizationReadyCb(const std_msgs::Bool::ConstPtr& msg) { localization_ready_ = msg->data; localization_ready_time_ = ros::Time::now(); }

  bool fresh(const ros::Time& t, double age) const { return !t.isZero() && (ros::Time::now() - t).toSec() <= age; }
  bool targetFresh() const { return fresh(target_time_, target_timeout_); }
  bool controlFreshAndReady() const {
    return fresh(control_ready_time_, readiness_timeout_) && fresh(manual_time_, readiness_timeout_) && control_ready_;
  }
  bool tfFresh(double* yaw = nullptr) {
    try {
      const auto tf = tf_buffer_.lookupTransform("map", "base_link", ros::Time(0), ros::Duration(0.02));
      if (!fresh(tf.header.stamp, tf_timeout_)) return false;
      if (yaw) *yaw = tf2::getYaw(tf.transform.rotation);
      return true;
    } catch (const tf2::TransformException&) { return false; }
  }
  // 完整取 map->base_link 位姿（x、y、yaw），供导航期诊断日志用。
  // 与 tfFresh 同样校验时间戳新鲜度，避免用陈旧 TF 算出错误方位角。
  bool tfPose(double* x, double* y, double* yaw) {
    try {
      const auto tf = tf_buffer_.lookupTransform("map", "base_link", ros::Time(0), ros::Duration(0.02));
      if (!fresh(tf.header.stamp, tf_timeout_)) return false;
      if (x) *x = tf.transform.translation.x;
      if (y) *y = tf.transform.translation.y;
      if (yaw) *yaw = tf2::getYaw(tf.transform.rotation);
      return true;
    } catch (const tf2::TransformException&) { return false; }
  }
  // 2026-11-30 新增：导航期方向诊断（1Hz，仅在 NAVIGATING）。
  //
  // 为什么需要：用户反馈"刚启动 launch 的时候会向墙开一段路径，好像是
  // 全局路径还没开出来，之前也有，但现在速度大了被放大了"。
  // 但日志已经**排除**了"代价地图没准备好"这个猜测：
  //     static_layer 收到地图在 +3.5s / +6.9s
  //     而 goal 发出在 +18.9s / +126.2s
  // 两次都在 goal 之后立刻出现 "trajectory is not feasible. Resetting planner..."，
  // 说明是**起步瞬间控制器没有可行解**，不是地图缺失。
  //
  // 而现有日志完全看不出"车到底朝哪走"：laser_safety 的 summary 只给
  // |vx|/|wz| 的绝对值（peak_wz 取了 abs），符号信息丢失，
  // 所以无法判断"是朝目标走还是朝墙走"。
  //
  // 这里补上最关键的一组量：
  //     bearing_deg = 目标方向在**车体坐标系**下的方位角
  //                   （0=正前方，正=在左，负=在右，与 ROS 一致）
  //     cmd_wz      = 实际下发的角速度（带符号）
  // 判读方法：
  //     起步瞬间若 bearing 与 cmd_wz 符号相反（例如 bearing=-55° 表示
  //     目标在右，却给 cmd_wz>0 向左转），即可确认"朝反方向开"；
  //     再结合 travel 看这段错误方向走了多远。
  void logNavDebug() {
    double x = 0.0, y = 0.0, yaw = 0.0;
    if (!tfPose(&x, &y, &yaw)) return;
    const double dx = waypoint_.pose.position.x - x;
    const double dy = waypoint_.pose.position.y - y;
    const double dist = std::hypot(dx, dy);
    double bearing = std::atan2(dy, dx) - yaw;
    while (bearing > M_PI) bearing -= 2.0 * M_PI;
    while (bearing < -M_PI) bearing += 2.0 * M_PI;
    if (!nav_debug_started_) {
      nav_debug_started_ = true;
      nav_debug_start_pose_ = std::make_pair(x, y);
      nav_debug_start_ = ros::Time::now();
    }
    const double travel = std::hypot(x - nav_debug_start_pose_.first,
                                     y - nav_debug_start_pose_.second);
    // 2026-12-02 P49：补上**绝对位姿**。
    //
    // 为什么必须补：上一轮（a09ac448）出现 "trajectory is not feasible"
    // 连续 26 次、卡住 10s 以上（travel 恒为 2.66、dist 恒为 3.98），
    // 但日志里只有相对量，**无法回答"车卡在地图哪个位置"**这个决定性问题，
    // 只能靠猜 —— 结果连猜三轮都错了。
    // 现在直接打印 map 坐标 (x,y,yaw)，配合全局/局部代价地图即可定位。
    //
    // 2026-12-02 P52：再加两个**决定性**字段。
    //
    // 排查"起步向右偏"时反复卡在同一个问题上：
    //   只能看到"车往哪走"(cmd_vx/cmd_wz)，
    //   却看不到"规划让它往哪走"，无法区分
    //     (a) 路径本来就要绕（现场有障碍 -> 正确行为）
    //     (b) 车没跟随路径（TEB/控制问题）
    //
    //   path_bearing_deg = 全局路径**起步段**的方向（相对车头，0=正前）
    //       由 move_base 发来的 NavfnROS 路径前若干个点算出。
    //       它直接回答"规划希望我朝哪开"。
    //   goal_bearing_deg = 目标点的方位（已有的 bearing，保留对比）
    //
    //   判读：
    //     path_bearing ≈ 0            -> 路径要求直行；若车偏了，就是跟随问题
    //     path_bearing 明显非 0        -> 路径本身要绕；看现场是否有障碍
    //     path_bearing ≠ goal_bearing  -> 说明路径在绕障（两者本可不同）
    ROS_INFO_THROTTLE(1.0,
        "[nav] pose=(%.2f,%.2f,%.0fdeg) dist=%.2f "
        "path_brg=%.1f goal_brg=%.1f cmd_vx=%.2f cmd_wz=%.2f travel=%.2f t=%.1f",
        x, y, yaw * 180.0 / M_PI,
        dist,
        pathBearingDeg(x, y, yaw),
        bearing * 180.0 / M_PI,
        nav_vel_.linear.x, nav_vel_.angular.z,
        travel, (ros::Time::now() - goal_sent_time_).toSec());
  }

  // 全局路径起步段方向（相对车头）。无路径时返回 999 便于识别。
  //
  // 实现：在最近一次收到的全局路径里找**离车最近的点**，
  // 再取它之后约 0.5m 处的点，两者连线即为"路径要求的瞬时朝向"。
  // 用 0.5m 而不是前 1~2 个点：栅格路径点间距很小(0.05m)，
  // 只取相邻两点会被栅格量化噪声主导。
  double pathBearingDeg(double x, double y, double yaw) {
    if (global_plan_.poses.size() < 5) return 999.0;
    // 找最近点
    size_t best = 0;
    double bestd = 1e18;
    for (size_t i = 0; i < global_plan_.poses.size(); ++i) {
      const double dx = global_plan_.poses[i].pose.position.x - x;
      const double dy = global_plan_.poses[i].pose.position.y - y;
      const double d = dx * dx + dy * dy;
      if (d < bestd) { bestd = d; best = i; }
    }
    // 从最近点沿路径前进约 0.5m
    size_t j = best;
    double acc = 0.0;
    while (j + 1 < global_plan_.poses.size() && acc < 0.5) {
      const double dx = global_plan_.poses[j + 1].pose.position.x -
                        global_plan_.poses[j].pose.position.x;
      const double dy = global_plan_.poses[j + 1].pose.position.y -
                        global_plan_.poses[j].pose.position.y;
      acc += std::hypot(dx, dy);
      ++j;
    }
    const double dx = global_plan_.poses[j].pose.position.x -
                      global_plan_.poses[best].pose.position.x;
    const double dy = global_plan_.poses[j].pose.position.y -
                      global_plan_.poses[best].pose.position.y;
    if (std::hypot(dx, dy) < 1e-6) return 999.0;
    double b = std::atan2(dy, dx) - yaw;
    while (b > M_PI) b -= 2.0 * M_PI;
    while (b < -M_PI) b += 2.0 * M_PI;
    return b * 180.0 / M_PI;
  }
  bool ready(std::string* why = nullptr) {
    std::string reason;
    // 2026-11-29：原因串全部改 ASCII。
    // 现场 rosout.log 在非 UTF-8 locale 下会把中文写成 '?'，
    // 而这是 /race/start 失败和 [race] WAITING 唯一的诊断信息 ——
    // 实测变问号后完全无法判断"还差哪一项就绪"（CHANGELOG P35/P36）。
    // 这些串还通过 Trigger 服务的 res.message 返回给 race_start_client，
    // 屏幕输出同样受益。
    if (!waypoint_valid_) reason = "NO_WAYPOINT (bundle has no valid A/B point)";
    else if (!controlFreshAndReady()) reason = "CONTROL_NOT_READY";
    else if (!fresh(safety_ready_time_, readiness_timeout_) || !safety_ready_) reason = "SAFETY_NOT_READY";
    else if (!fresh(localization_ready_time_, readiness_timeout_) || !localization_ready_) reason = "LOCALIZATION_NOT_READY";
    else if (!fresh(scan_time_, readiness_timeout_)) reason = "SCAN_STALE";
    else if (!tfFresh()) reason = "TF_MAP_BASE_LINK_STALE";
    else if (!ac_.isServerConnected()) reason = "MOVE_BASE_ACTION_NOT_READY";
    if (why) *why = reason;
    return reason.empty();
  }
  void publishAuto(const geometry_msgs::Twist& twist) {
    geometry_msgs::TwistStamped out; out.header.stamp = ros::Time::now(); out.header.frame_id = "base_link";
    out.twist = twist; auto_pub_.publish(out);
  }
  void stop() { publishAuto(geometry_msgs::Twist()); }
  const char* stateName() const {
    switch (state_) {
      case State::WAIT_READY: return "WAIT_READY"; case State::NAVIGATING: return "NAVIGATING";
      case State::SEARCHING: return "SEARCHING"; case State::VISUAL: return "VISUAL";
      case State::PAUSED: return "PAUSED"; case State::FINISHED: return "FINISHED"; case State::FAULT: return "FAULT";
    }
    return "FAULT";
  }
  void publishState() { std_msgs::String msg; msg.data = stateName(); state_pub_.publish(msg); }
  void setState(State next, const std::string& reason) {
    if (state_ == next) return;
    state_ = next; publishState(); ROS_INFO("比赛状态 -> %s：%s", stateName(), reason.c_str());
    if (next == State::VISUAL) {
      visual_entered_ = ros::Time::now();
      // P1-2: 字符串本身也必须清空。只清时间戳不够——FAULT 判定原先不看新鲜度，
      // 上一轮残留的 "FAULT" 会让每次重进 VISUAL 的第一个 tick 立刻再判 FAULT，
      // 连 visual_grace_timeout 都进不去，重搜次数形同虚设。
      vision_status_.clear();
      wall_valid_ = false; wall_distance_ = 0.0;
      // 上一轮若短暂出现过 REACHED，reached_since_ 会残留非零值，使 visual_grace 恒为 false，
      // 新一进 VISUAL 就要求状态已新鲜。这里一并清零，保证每次进入都享有宽限期。
      reached_since_ = ros::Time();
      // 进入视觉前清空上一次的状态/速度新鲜度，避免用旧数据判定 LOST。
      vision_status_recv_time_ = ros::Time();
      vision_status_stamp_ = ros::Time();
      // 清空丢失计时：新一次进入不应继承上一次的累计失效时长。
      visual_lost_since_ = ros::Time();
    }
    if (next == State::WAIT_READY) {
      // 2026-11-29：回到待命状态时允许重新打印一次 ARMED 提示。
      // 否则 /race/reset 复位后，用户看不到"已就绪、可起跑"的信号。
      armed_logged_ = false;
    }
  }
  void sendGoal() {
    move_base_msgs::MoveBaseGoal goal; goal.target_pose = waypoint_; goal.target_pose.header.stamp = ros::Time::now();
    ac_.sendGoal(goal); goal_sent_time_ = ros::Time::now(); auto_started_ = true;
    // 每次发 goal 重置导航诊断起点，使 travel 从本段起步开始累计。
    nav_debug_started_ = false;
    setState(State::NAVIGATING, "唯一预备点 goal 已发送");
  }
  void beginSearch() {
    search_started_ = ros::Time::now(); ++search_attempts_; search_accum_angle_ = 0.0;
    // 重置目标稳定计时起点。
    // 否则导航途中一直可见的蓝纸会让 target_first_time_ 停在很早的时刻，
    // 进入 SEARCHING 的第一次 tick 就误判"已稳定锁定"，搜索旋转一秒都没执行。
    if (targetFresh()) target_first_time_ = ros::Time::now();
    if (!tfFresh(&last_search_yaw_)) { setState(State::FAULT, "搜索开始时 TF 无效"); return; }
    setState(State::SEARCHING, "导航成功，开始有界旋转扫描");
  }
  void pauseForManual() {
    if (state_ == State::PAUSED || state_ == State::FINISHED || state_ == State::FAULT) return;
    state_before_pause_ = state_; if (state_ == State::NAVIGATING) ac_.cancelGoal(); stop();
    setState(State::PAUSED, "人工接管；释放后仍需显式 resume");
  }

  void tick() {
    if (manual_latched_ || (fresh(manual_time_, readiness_timeout_) && manual_active_)) { pauseForManual(); return; }
    // 心跳/scan 短暂失效不立即 FAULT：Pi 上 CPU 抢占会让回调延迟 1~2s，
    // 直接判死会导致 SEARCHING "没转满一圈就停"（实测 16:16/16:17 两次）。
    // 这里统一收口：先累积失效时长，超过 stale_fault_timeout 才真正 FAULT。
    const bool runtime_state = state_ != State::WAIT_READY && state_ != State::PAUSED &&
                               state_ != State::FINISHED && state_ != State::FAULT;
    if (runtime_state) {
      std::string degraded;
      if (!controlFreshAndReady()) degraded = "control 心跳缺失或 ready=false";
      else if (!fresh(safety_ready_time_, readiness_timeout_) || !safety_ready_)
        degraded = "safety ready=false 或心跳丢失";
      else if (!fresh(localization_ready_time_, readiness_timeout_) || !localization_ready_)
        degraded = "localization ready=false 或心跳丢失";
      else if (!fresh(scan_time_, readiness_timeout_)) degraded = "scan 不新鲜";
      if (!degraded.empty()) {
        if (stale_since_.isZero()) { stale_since_ = ros::Time::now(); stale_reason_ = degraded; }
        const double stale_for = (ros::Time::now() - stale_since_).toSec();
        if (stale_for <= stale_fault_timeout_) {
          // 容忍期内：停车等待（不发速度、不换状态、不消耗重试次数），
          // 心跳/scan 恢复后自动从当前状态继续。
          stop();
          // 等待期间车没动、角度也没变，这段时长不该算进搜索超时，
          // 否则一次 CPU 毛刺就会偷走 search_max_time 的预算。
          if (state_ == State::SEARCHING) search_started_ += ros::Duration(1.0 / 20.0);
          ROS_WARN_THROTTLE(1.0, "%s，已持续 %.1fs（%.1fs 后判故障），停车等待",
                            degraded.c_str(), stale_for, stale_fault_timeout_);
          return;
        }
        if (state_ == State::NAVIGATING) ac_.cancelGoal();
        stop();
        setState(State::FAULT, degraded + "（持续超过 " +
                 std::to_string(static_cast<int>(stale_fault_timeout_)) + "s）");
        stale_since_ = ros::Time(); stale_reason_.clear();
        return;
      }
      // 全部恢复：清空计时，本次失效不计入故障。
      if (!stale_since_.isZero()) {
        ROS_INFO("%s 已恢复（持续 %.1fs），继续当前状态",
                 stale_reason_.c_str(), (ros::Time::now() - stale_since_).toSec());
        stale_since_ = ros::Time(); stale_reason_.clear();
      }
    }
    switch (state_) {
      case State::WAIT_READY: {
        stop();
        std::string why;
        // 2026-11-29：必须无条件调用 ready()。
        // 原来的写法是 `auto_start_ && ... && ready(&why)`，靠短路求值，
        // 于是 auto_start_=false（预热模式）时 ready() 根本没被调用，
        // why 恒为空字符串 -> 下面的 `!why.empty()` 为假 ->
        // 直接落进 ARMED 分支，**即使没就绪也会报告"可以起跑"**。
        // 典型漏网场景：缺少有效预备点（这项不在 tick 开头的降级检查里）。
        // 现在先求值再分支，两种情况都拿到真实原因。
        const bool is_ready = ready(&why);
        if (auto_start_ && !auto_started_ && is_ready) {
          sendGoal();
        } else if (!is_ready) {
          // ASCII：现场 rosout.log 在非 UTF-8 locale 下中文会变 '?'，
          // 而这是启动阶段唯一能告诉用户"还差哪一项"的日志。
          ROS_INFO_THROTTLE(3.0, "[race] WAITING: %s", why.c_str());
          // 掉线后允许恢复时重新打印 ARMED。
          // 否则预热完成后若某一项掉线再恢复，用户仍停留在旧的"已就绪"
          // 印象里，而 ARMED 再也不打，无法确认当前是否真的可以起跑。
          armed_logged_ = false;
        } else if (!auto_start_ && !armed_logged_) {
          // 预热模式（auto_start=false）的就绪提示。
          // 两段式启动下，预热 launch 拉起后状态机停在这里持续发零速；
          // 用户需要知道"已经全绿、随时可以按起跑"，否则只能靠猜。
          // 只在首次就绪时打一次，避免 20Hz 刷屏。
          ROS_INFO("[race] ARMED: all ready, robot holding still. "
                   "Run bringup_go.launch (or /race/start) to go.");
          armed_logged_ = true;
        }
        break;
      }
      case State::NAVIGATING: {
        if ((ros::Time::now() - goal_sent_time_).toSec() > goal_timeout_) {
          ac_.cancelGoal(); stop(); setState(State::FAULT, "导航 goal 超时"); break;
        }
        const auto action_state = ac_.getState();
        if (action_state == actionlib::SimpleClientGoalState::SUCCEEDED) { stop(); beginSearch(); break; }
        if (action_state == actionlib::SimpleClientGoalState::ABORTED || action_state == actionlib::SimpleClientGoalState::REJECTED ||
            action_state == actionlib::SimpleClientGoalState::LOST) {
          stop(); setState(State::FAULT, "导航 goal 失败：" + action_state.toString()); break;
        }
        // 当前位姿与"到 goal 的剩余距离"，本 tick 内用于接管门槛判定。
        // 注：不再计算 bearing —— P46 删掉起步限流补丁后它已无使用者；
        //     [nav] 诊断日志会自己算一份（见 logNavDebug），互不影响。
        double cur_x = 0.0, cur_y = 0.0, cur_yaw = 0.0;
        const bool pose_ok = tfPose(&cur_x, &cur_y, &cur_yaw);
        double dist_to_goal = 1e9;
        if (pose_ok) {
          const double dx = waypoint_.pose.position.x - cur_x;
          const double dy = waypoint_.pose.position.y - cur_y;
          dist_to_goal = std::hypot(dx, dy);
        }

        // 2026-11-27：导航途中看到**稳定**蓝目标就直接开过去（视觉抢占）。
        // 原来只判 targetFresh()（单帧），容易把一闪而过的蓝色误当终点；
        // 现在要求目标连续新鲜 target_stable_time(0.4s) 以上才接管，
        // 与 SEARCHING 里的"稳定锁定"判据保持一致。
        //
        // 2026-12-02 新增**距离门槛**（修"导航一半就在远处停下转圈"）。
        // 现场实测（a059fa40 那次）：
        //     起点 dist=5.49m，车只走了 3.21m（还剩 3.79m）就切进 VISUAL；
        //     此时纸的像素面积只有 193px，而 min_area=180 —— 刚好在检测边缘。
        //     接管后 [vis] 连续 16s area/ce 完全不变（0.0041 / -0.483），
        //     说明 /vision/target 根本没新消息；detector 日志同期是
        //     "候选=1 面积不足=1"，即**看得到但面积不够**。
        //     期间车 speed 恒为 0，状态机超时回 SEARCHING 原地转，
        //     转几圈又看到、再接管、再丢 —— 就是用户看到的"停下转圈"。
        //
        // 也就是说：**在太远的地方接管，检测不可靠，接管反而是负收益**。
        // 现在要求"到 goal 的剩余距离 <= nav_takeover_max_dist"才允许接管，
        // 让 TEB 先把车带到检测可靠的近距离，再交给视觉。
        //
        // 注意 dist_to_goal 的**参照点是 B 点（预备点），不是终点墙**：
        //   waypoint_ 来自 /vision_start_point，即 waypoints_saver 按 B 键
        //   保存、随地图 bundle 一起版本化的 vision_start_point。
        //   用 B 点做参照更稳：
        //     * 它是建图时人工标定的固定地图坐标，不随现场摆位漂移；
        //     * 视觉接管本质是"抄近路去 B 点"，而 B 点到终点墙的距离
        //       在标定时已经确定，所以"到 B 点的距离"直接可比。
        //   若改用终点墙距离，就得依赖视觉/雷达估计，反而更不确定。
        const bool close_enough = !pose_ok || (dist_to_goal <= nav_takeover_max_dist_);
        if (allow_visual_during_navigation_ && targetFresh() && close_enough &&
            !target_first_time_.isZero() &&
            (ros::Time::now() - target_first_time_).toSec() >= target_stable_time_) {
          ac_.cancelGoal(); stop();
          setState(State::VISUAL, "导航途中锁定稳定蓝目标，提前进入视觉伺服");
          break;
        }

        // 2026-12-02 P46：**删除"起步朝向保护"限流补丁。**
        //
        // 它是在 TEB 未配置 via points 的时代加的权宜之计：
        // 当时 TEB 完全不跟随全局路径，会朝偏差那一侧画大弧线，
        // 于是用"到 B 点的方位角"作为"是否朝错方向"的代理指标，
        // 方位角大就压低 vx。详见 CHANGELOG P43/P44。
        //
        // P45 启用 via points 后（global_plan_viapoint_sep=0.3,
        // weight_viapoint=20），TEB 已经沿全局路径走，这个代理指标失效：
        //   * bearing 量的是"到 B 点"的方向，而路径是先直行再转 90°；
        //   * 起步时点 B 在侧方 55°，即使车**完全正确地沿路径直行**，
        //     bearing 依然是 55°；
        //   * 于是补丁会误判"方向错"并削速 —— 属于**假阳性**，
        //     不但没用，反而在正确行驶时拖慢车。
        // 故整块删除，恢复为直接转发 TEB 的速度。
        if (fresh(nav_vel_time_, nav_cmd_timeout_)) publishAuto(nav_vel_); else stop();
        // 方向诊断：记录 bearing（目标在车体系下的方位）与带符号的 cmd_wz，
        // 用于定位"起步朝墙开"。仅 1Hz，开销可忽略。
        logNavDebug();
        break;
      }
      case State::SEARCHING: {
        // scan 新鲜度已在 tick 开头的统一检查里处理（短暂失效只等待，
        // 超过 stale_fault_timeout 才 FAULT），这里不再重复判死。
        double yaw;
        if (!tfFresh(&yaw)) { search_accum_angle_ = 0.0; stop(); setState(State::FAULT, "搜索时 TF 失效，角度累计已清零"); break; }
        search_accum_angle_ += std::abs(std::atan2(std::sin(yaw - last_search_yaw_), std::cos(yaw - last_search_yaw_)));
        last_search_yaw_ = yaw;
        if (targetFresh()) {
          if ((ros::Time::now() - target_first_time_).toSec() >= target_stable_time_) { stop(); setState(State::VISUAL, "连续新鲜蓝目标已锁定"); }
          else stop();
        } else if ((ros::Time::now() - search_started_).toSec() >= search_max_time_ || search_accum_angle_ >= search_max_angle_) {
          stop();
          if (search_attempts_ >= search_max_attempts_) setState(State::FAULT, "搜索达到时间/角度/次数上限"); else beginSearch();
        } else { geometry_msgs::Twist cmd; cmd.angular.z = search_speed_; publishAuto(cmd); }
        break;
      }
      case State::VISUAL: {
        const bool status_fresh = fresh(vision_status_recv_time_, vision_cmd_timeout_) && fresh(vision_status_stamp_, target_timeout_);
        // 刚进入 VISUAL 时视觉状态尚未送达属正常，给一个宽限期等待首帧，
        // 避免"状态还没到"被当成目标丢失，瞬间消耗重试次数导致直接 FAULT。
        const bool visual_grace = !reached_since_.isZero() ? false :
            (ros::Time::now() - visual_entered_).toSec() < visual_grace_timeout_;
        if (!status_fresh && visual_grace && targetFresh() && vision_status_ != "FAULT") {
          stop(); break;
        }
        // 2026-11-25：视觉短暂丢帧不再立即退出 VISUAL。
        // 实测相机 12.5Hz + Pi 抖动，target_fresh 会在 0/1 之间来回跳；
        // 原实现只要一次失败就退出并消耗一次重搜，5 次后进 FAULT，
        // 表现为"车走了几秒就开始转圈，最后停在离终点很远的地方"。
        // 现在改为：连续失效超过 visual_lost_grace 才真正退出；
        // 容忍期内停车等待，视觉恢复后原状态继续。
        const bool visual_bad = !targetFresh() || !status_fresh ||
                                vision_status_ == "LOST" || vision_status_ == "FAULT";
        if (visual_bad) {
          if (visual_lost_since_.isZero()) visual_lost_since_ = ros::Time::now();
          const double lost_for = (ros::Time::now() - visual_lost_since_).toSec();
          if (lost_for <= visual_lost_grace_) {
            stop();
            ROS_WARN_THROTTLE(1.0, "视觉暂时丢失 %.1fs（%.1fs 后退出 VISUAL），停车等待",
                              lost_for, visual_lost_grace_);
            break;
          }
          const std::string reason = !targetFresh() ? "视觉目标丢失"
              : (!status_fresh ? "视觉状态不新鲜" : ("视觉报告 " + vision_status_));
          stop();
          visual_lost_since_ = ros::Time();
          if (search_attempts_ < search_max_attempts_) { ROS_WARN("VISUAL 退出（%s），回搜索重试", reason.c_str()); beginSearch(); }
          else setState(State::FAULT, reason + " 且重搜次数已用尽");
          break;
        }
        // 视觉正常：清空丢失计时。
        visual_lost_since_ = ros::Time();
        if (vision_status_ == "REACHED" && !reached_since_.isZero() &&
            (ros::Time::now() - reached_since_).toSec() >= reached_stable_time_) {
          stop(); setState(State::FINISHED, "视觉 REACHED 持续稳定"); break;
        }
        // P1-3: 稳态判据久不成立时的兜底。只有"目标仍新鲜 + 墙面有效 +
        // 墙面距离已在停车区间内"才承认到达，避免车停在半路也宣告成功。
        // 远程接近档(APPROACH)不计入这个超时：B 点可能离终点好几米，
        // 3m 以 approach_speed(0.55) 接近本就要 6s 以上，20s 的超时会把
        // 正常接近误判成"卡住"。此时改为按"是否有实际进展"判断。
        const bool approaching = (vision_status_ == "APPROACH");
        const double visual_elapsed = (ros::Time::now() - visual_entered_).toSec();
        if (visual_max_time_ > 0.0 && visual_elapsed >= visual_max_time_ && !approaching) {
          if (targetFresh() && wall_valid_ && wall_distance_ > 0.0 &&
              std::abs(wall_distance_ - visual_standoff_) <= visual_park_window_) {
            stop();
            ROS_WARN("VISUAL 超时 %.1fs，但墙面距离 %.3fm 已在停车区间 [%.3f, %.3f]，判定到达",
                     visual_max_time_, wall_distance_, visual_standoff_ - visual_park_window_,
                     visual_standoff_ + visual_park_window_);
            setState(State::FINISHED, "视觉超时兜底：已在停车区间内"); break;
          }
          stop();
          if (search_attempts_ < search_max_attempts_) { ROS_WARN("VISUAL 超时 %.1fs 且未进入停车区间，回搜索重试", visual_max_time_); beginSearch(); }
          else setState(State::FAULT, "视觉超时且未进入停车区间，重搜次数已用尽");
          break;
        }
        // APPROACH 的独立兜底：给足总时长，但若长时间毫无进展（面积不增长），
        // 说明目标其实不在前方（可能是远处噪点），交回重搜而不是无限前进。
        if (approaching && visual_max_time_ > 0.0 &&
            visual_elapsed >= visual_max_time_ * approach_timeout_factor_) {
          stop();
          if (search_attempts_ < search_max_attempts_) {
            ROS_WARN("远程接近 %.1fs 仍未到达，回搜索重试", visual_elapsed);
            beginSearch();
          } else setState(State::FAULT, "远程接近超时，重搜次数已用尽");
          break;
        }
        if (fresh(vision_vel_recv_time_, vision_cmd_timeout_) && fresh(vision_vel_.header.stamp, target_timeout_)) publishAuto(vision_vel_.twist);
        else stop();
        break;
      }
      case State::PAUSED: case State::FINISHED: stop(); break;
      case State::FAULT: {
        // 2026-11-25：FAULT 不再是无出口的终态。
        // 实测：视觉链路只是短暂丢帧导致重搜次数用尽进 FAULT，
        // 但视觉随后已完全恢复（ALIGNED、target_fresh=1、vx=0.457），
        // 车却因为 FAULT 只 stop() 而永远停在离终点 1.75m 处，
        // 必须手动 /race/reset 才能动。
        // 现在：FAULT 后若视觉连续正常 fault_recover_time 秒，自动回 VISUAL 继续伺服。
        // 仍保留 /race/reset 作为人工复位手段。
        stop();
        if (fault_recover_time_ > 0.0) {
          const bool visual_ok = targetFresh() && vision_status_ != "LOST" &&
              vision_status_ != "FAULT" && vision_status_ != "WAITING" &&
              (ros::Time::now() - vision_status_recv_time_).toSec() <= vision_cmd_timeout_;
          if (visual_ok) {
            if (fault_seen_since_.isZero()) fault_seen_since_ = ros::Time::now();
            const double ok_for = (ros::Time::now() - fault_seen_since_).toSec();
            if (ok_for >= fault_recover_time_) {
              ROS_WARN("FAULT 后视觉已稳定 %.1fs，自动恢复视觉伺服", ok_for);
              fault_seen_since_ = ros::Time();
              visual_lost_since_ = ros::Time();
              // 恢复时重置重搜计数，否则下一次丢帧会立刻再次 FAULT。
              search_attempts_ = 0;
              setState(State::VISUAL, "故障自愈：视觉恢复稳定");
            }
          } else {
            fault_seen_since_ = ros::Time();
          }
        }
        break;
      }
    }
  }
  bool startSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    // 服务返回信息全 ASCII：它会被 race_start_client 打到现场屏幕，
    // 非 UTF-8 locale 下中文会变成 '?'，而这是起跑失败时唯一的诊断。
    std::string why;
    if (state_ != State::WAIT_READY) { res.success=false; res.message="NOT_WAIT_READY (only WAIT_READY can start)"; }
    else if (!ready(&why)) { res.success=false; res.message=why; }
    else { sendGoal(); res.success=true; res.message="STARTED"; }
    return true;
  }
  bool pauseSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    if (state_ == State::NAVIGATING) ac_.cancelGoal(); state_before_pause_ = state_; stop(); setState(State::PAUSED, "pause requested");
    res.success=true; res.message="PAUSED"; return true;
  }
  bool resumeSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    if (state_ != State::PAUSED) { res.success=false; res.message="NOT_PAUSED"; return true; }
    if (manual_active_ || !controlFreshAndReady()) { res.success=false; res.message="MANUAL_ENABLED_OR_CONTROL_NOT_READY"; return true; }
    manual_latched_ = false;
    if (state_before_pause_ == State::NAVIGATING) { std::string why; if (!ready(&why)) { res.success=false; res.message=why; return true; } sendGoal(); }
    else if (state_before_pause_ == State::SEARCHING || state_before_pause_ == State::VISUAL) beginSearch();
    else setState(State::WAIT_READY, "resume -> safe wait");
    res.success=true; res.message="RESUMED"; return true;
  }
  bool resetSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    ac_.cancelAllGoals(); stop(); auto_started_=false; search_attempts_=0; reached_since_=ros::Time(); manual_latched_=false;
    setState(State::WAIT_READY, "状态复位"); res.success=true; res.message="已复位"; return true;
  }

  ros::NodeHandle nh_, pnh_;
  MoveBaseClient ac_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  ros::Subscriber waypoint_sub_, nav_vel_sub_, target_sub_, vision_vel_sub_, vision_status_sub_, scan_sub_, control_ready_sub_, manual_sub_, safety_ready_sub_, localization_ready_sub_;
  // 2026-12-02 P52：全局路径（仅用于 [nav] 诊断日志的 path_brg 字段）。
  ros::Subscriber global_plan_sub_;
  nav_msgs::Path global_plan_;
  ros::Publisher auto_pub_, state_pub_;
  ros::ServiceServer start_srv_, pause_srv_, resume_srv_, reset_srv_;
  State state_, state_before_pause_{State::WAIT_READY};
  geometry_msgs::PoseStamped waypoint_;
  geometry_msgs::Twist nav_vel_;
  geometry_msgs::TwistStamped vision_vel_;
  ros::Time nav_vel_time_, target_time_, target_first_time_, vision_vel_recv_time_, vision_status_stamp_, vision_status_recv_time_;
  ros::Time scan_time_, control_ready_time_, manual_time_, safety_ready_time_, localization_ready_time_, goal_sent_time_, search_started_, reached_since_;
  std::string vision_status_;
  // P1-3: 视觉状态里的墙面诊断值，用于超时兜底判定是否已在停车区间。
  bool wall_valid_{false};
  double wall_distance_{0.0};
  bool waypoint_valid_{false}, control_ready_{false}, manual_active_{false}, manual_latched_{false}, safety_ready_{false}, localization_ready_{false}, auto_started_{false};
  // 预热模式就绪提示是否已打（只打一次，避免 20Hz 刷屏）。
  bool armed_logged_{false};
  // 2026-12-02：导航 → 视觉接管的距离门槛。
  // 参照点是 **B 点（预备点）**，不是终点墙 —— waypoint_ 来自
  // /vision_start_point，即 waypoints_saver 按 B 键保存的地图坐标。
  // 在太远处接管时纸的像素面积接近 min_area，检测极不稳定，
  // 接管后很快丢目标、回 SEARCHING 转圈，反而不如让 TEB 继续开到近距离。
  double nav_takeover_max_dist_{1.0};
  // 注：P46 已删除 nav_startup_guard_time / nav_vx_guard_angle /
  //     nav_vx_guard_min_scale 三个成员 —— 启用 TEB via points 后
  //     "按到 B 点的方位角削速"变成假阳性（正确沿路径行驶也会被削），
  //     整块移除。详见 NAVIGATING 分支的说明与 CHANGELOG P46。
  // 导航期方向诊断（[nav] 日志）的起点，用于统计本段已行驶距离。
  bool nav_debug_started_{false};
  std::pair<double, double> nav_debug_start_pose_{0.0, 0.0};
  ros::Time nav_debug_start_;
  bool auto_start_, allow_visual_during_navigation_;
  double readiness_timeout_, tf_timeout_, nav_cmd_timeout_, vision_cmd_timeout_, target_timeout_, goal_timeout_;
  double search_speed_, search_max_time_, search_max_angle_, target_stable_time_, reached_stable_time_;
  double visual_grace_timeout_;
  double visual_max_time_, visual_standoff_, visual_park_window_;
  double approach_timeout_factor_;
  // 心跳/scan 短暂丢失的容忍上限：超过 readiness_timeout 先等待，
  // 超过 stale_fault_timeout 才判 FAULT。
  double stale_fault_timeout_ = 4.0;
  ros::Time stale_since_;
  std::string stale_reason_;
  // 视觉短暂丢帧容忍：连续失效超过 visual_lost_grace_ 才退出 VISUAL。
  double visual_lost_grace_ = 1.5;
  ros::Time visual_lost_since_;
  // FAULT 自动恢复：视觉连续正常 fault_recover_time_ 秒后回 VISUAL。
  double fault_recover_time_ = 1.0;
  ros::Time fault_seen_since_;
  ros::Time visual_entered_;
  int search_max_attempts_, search_attempts_{0};
  double search_accum_angle_{0.0}, last_search_yaw_{0.0};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "race_state_machine_node"); RaceStateMachine node; node.run(); return 0;
}
