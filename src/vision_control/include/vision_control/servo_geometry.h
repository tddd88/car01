#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace vision_control {

inline double clamp(double value, double low, double high) {
    return std::max(low, std::min(high, value));
}

struct Point2 { double x; double y; };
struct Wall {
    bool valid = false;
    double distance = 0.0;
    double yaw = 0.0;
    double rmse = 0.0;
    double width = 0.0;
    int inliers = 0;
};
struct WallConfig {
    double inlier_tolerance = 0.025;
    double max_rmse = 0.020;
    double min_width = 0.25;
    double min_inlier_ratio = 0.65;
    double max_yaw = 0.70;
    int min_points = 8;
};

// 小规模确定性 RANSAC + 正交最小二乘，避免把多面墙/杂物当作可靠终点墙。
// points 已在 base_link 中，墙面法向朝机器人前方；距离以 base_link 原点为准。
inline Wall fitWall(const std::vector<Point2>& points, const WallConfig& config) {
    Wall result;
    const size_t count = points.size();
    if (count < static_cast<size_t>(config.min_points)) return result;
    std::vector<size_t> best;
    double best_error = std::numeric_limits<double>::infinity();
    const size_t anchors = std::min<size_t>(count, 12);
    for (size_t a = 0; a < anchors; ++a) {
        for (size_t b = a + 1; b < anchors; ++b) {
            size_t i = a * (count - 1) / (anchors - 1);
            size_t j = b * (count - 1) / (anchors - 1);
            double dx = points[j].x - points[i].x;
            double dy = points[j].y - points[i].y;
            double span = std::hypot(dx, dy);
            if (span < config.min_width * 0.5) continue;
            double nx = -dy / span, ny = dx / span;
            double d = nx * points[i].x + ny * points[i].y;
            if (nx < 0.0) { nx = -nx; ny = -ny; d = -d; }
            if (d <= 0.0 || std::abs(std::atan2(ny, nx)) > config.max_yaw) continue;
            std::vector<size_t> candidate;
            double error = 0.0;
            for (size_t k = 0; k < count; ++k) {
                double residual = std::abs(nx * points[k].x + ny * points[k].y - d);
                if (residual <= config.inlier_tolerance) {
                    candidate.push_back(k);
                    error += residual * residual;
                }
            }
            if (candidate.size() > best.size() ||
                (candidate.size() == best.size() && error < best_error)) {
                best = candidate;
                best_error = error;
            }
        }
    }
    if (best.size() < static_cast<size_t>(config.min_points) ||
        best.size() < config.min_inlier_ratio * count) return result;
    double mx = 0.0, my = 0.0;
    for (size_t k : best) { mx += points[k].x; my += points[k].y; }
    mx /= best.size(); my /= best.size();
    double xx = 0.0, xy = 0.0, yy = 0.0;
    for (size_t k : best) {
        double dx = points[k].x - mx, dy = points[k].y - my;
        xx += dx * dx; xy += dx * dy; yy += dy * dy;
    }
    double tangent = 0.5 * std::atan2(2.0 * xy, xx - yy);
    double nx = -std::sin(tangent), ny = std::cos(tangent);
    if (nx < 0.0) { nx = -nx; ny = -ny; }
    double d = nx * mx + ny * my;
    double error = 0.0, low = std::numeric_limits<double>::infinity(), high = -low;
    for (size_t k : best) {
        double residual = nx * points[k].x + ny * points[k].y - d;
        error += residual * residual;
        double along = -ny * points[k].x + nx * points[k].y;
        low = std::min(low, along); high = std::max(high, along);
    }
    result.distance = d;
    result.yaw = std::atan2(ny, nx);
    result.rmse = std::sqrt(error / best.size());
    result.width = high - low;
    result.inliers = best.size();
    result.valid = std::isfinite(d) && d > 0.0 && result.width >= config.min_width &&
                   result.rmse <= config.max_rmse && std::abs(result.yaw) <= config.max_yaw;
    return result;
}

struct ServoConfig {
    double center_x = 0.5;
    double lateral_sign = 1.0;
    double kp_x = 0.35, kp_y = 0.45, kp_yaw = 0.8;
    double max_vx = 0.10, max_vy = 0.08, max_wz = 0.20;
    // 2026-12-05 P57：固件联合约束 |vx| + |vy| + 204|w| <= 轮速上限(mm/s)。
    // 0 = 关闭（仅按 max_vx/max_vy 各轴独立限幅，靠固件自己缩放）。
    // 底盘 420rpm -> 1649 mm/s；留余量取 1.60。
    // 作用：斜行时 vx/vy 相加会撞顶，这里主动按和限幅，
    // 让下发的指令与固件实际执行完全一致，消除跟踪误差。
    double max_planar_sum = 0.0;
    // 2026-12-05 P57：按面积差的降速区间占 target_area 的比例。
    // 0.5 = 原行为（area 达 target 一半就开始降速）；
    // 0.25 = 只降最后一段，面积稍大时仍全速（视觉一阶段横移不再被连带削弱）。
    double speed_decay_span_ratio = 0.5;
    double max_reverse = 0.03, near_speed = 0.04, near_distance = 0.15;
    // ---- 贴墙精调的抗过冲参数（2026-11-27 新增）----
    // 现象：快速接近（0.55 m/s）进入精调档后刹不住，冲过 standoff 变成
    //   distance_error < 0，代码输出负速度 -> 车往后退，再往前，形成来回蹭。
    // 根因：减速曲线 brake_limit 只在 |误差| < 0.28m 才生效，
    //   而 0.55 m/s 在 accel 0.6 下需要 0.25m 刹停，余量只有 3cm。
    // 两个互补措施：
    double brake_factor = 0.70;      // 减速曲线加 30% 安全余量，提前减速
    double reverse_deadband = 0.05;  // 过冲 < 本值不退，直接判到位（米）
                                     // 0 = 关闭（任何过冲都后退，旧行为）
    // ---- 横向增益距离自适应（2026-11-27 新增）----
    // 接近终点时，同样的像素偏差对应的实际横向距离更小，
    // 固定增益会冲过头 -> 蓝纸滑出画面 -> 回摆，形成左右摇摆限环。
    // 开启后按 area/target_area 估计接近程度，最近时增益降到 min_scale。
    bool enable_adaptive_lateral = true;
    double adaptive_lateral_min_scale = 0.35;   // 最近时的增益比例
    // ---- 面积分支：偏移大时先转向（2026-11-29 新增）----
    // 横移不改变目标相对车头的方位角：纸偏左 30° 时一边前进一边左移，
    // 方位角反而继续变大，纸很快滑出视场 -> 丢 -> 再找到 -> 再丢。
    // 用户实测表现为"车左侧正对蓝纸往前开，然后 侧移/丢 反复"。
    // 所以 |center_error| 超过本门限时改用 wz 转向，不再横移。
    double area_turn_threshold = 0.20;
    double area_turn_kp = 0.90;
    double area_max_wz = 0.45;
    double area_turn_drive_scale = 0.50;   // 转向时前进速度的保留比例
    // ---- 一阶段"边前进边把车头转正"（2026-12-05 P61 新增，P62 修正目标）----
    //
    // P61 当时把车头"转向纸"（aim at target），P62 实测+仿真证明这是错的：
    //   center_error 是**纸相对车头的方位角**，不是横向偏移。
    //   朝纸转意味着到达时车头方位角仍等于"初始横向偏角"，
    //   而停车判据 facing 要求 |wall.yaw| <= 0.10 rad(5.7°)。
    //   仿真 6 组典型位姿："朝纸转+无横移" 只能达标 2/6，
    //   且入口 yaw 达 16°~25°，二阶段反而要转 20° 回来，ce 又超出容差。
    //
    // 正确做法（P62）：**转向目标改成墙面法向**，即"把车头转正"——
    //   这正好就是用户说的"看到了直接转正开过去"里的"转正"。
    //   同时一阶段用**强增益横移**把横向偏移真正消掉（转向消不掉它）。
    //   仿真："强横移对中 + 墙面法向转正，二阶段无横移" 6/6 达标，2.94s。
    //
    // 结果：一阶段结束时 ce≈0 且 wall.yaw≈0，二阶段自然无横移需求。
    bool aim_turn_enable = true;
    // 墙面法向 -> 角速度的增益（rad/s per rad）。1.2 对应时间常数 ~0.83s，
    // 远小于目标可见时长（几秒），也比链路延迟（0.2~0.4s）大 -> 不会振荡。
    double aim_yaw_kp = 1.20;
    // 角速度上限。**不能取大**：P31 的失败案例就是"刚识别到就猛打方向，
    // 把纸甩出视场"。0.60 rad/s 下 0.2s 链路延迟只转 6.9°。
    double aim_yaw_max_wz = 0.60;
    // 一阶段横移对中增益（center_error -> m/s）。
    // 原实现靠瞮准矢量分解 vy/vx = tan(ce*gain)，增益被前进速度绑架；
    // 仿真显示需要 2.0~3.0 才能在 0.99m 之前把 ce 压到 0.1 以内。
    // 0 = 关闭（退回瞮准矢量）。
    double align_lateral_gain = 2.00;
    // 转向死区（rad）。|方位角| 小于本值时不转：
    // 画面质心的探针噪声会持续微驱动 wz，表现为"到位了还在扭"。
    // 0.06 rad = 3.4°，在 3m 距离上对应 18cm 横向，精度足够。
    double aim_turn_deadband = 0.06;
    // ---- 瞄准平移（2026-11-29 新增，面积分支的主策略）----
    // 全向底盘可以任意方向平移，所以远段**不转向**，直接合成
    // "指向目标的速度矢量"：vx = v·cosθ, vy = v·sinθ。
    // 沿方位角平移时方位角恒定，纸稳定停在画面同一位置（只是变大），
    // 检测最稳；也不会出现"刚识别到就猛打方向把纸甩出视场"。
    //
    // tan(θ) ≈ center_error * aim_lateral_gain，其中
    //   aim_lateral_gain = 2 * tan(hfov/2)
    // 相机水平视场约 60° 时 tan(30°)=0.577 -> 1.15。
    // 视场更窄（长焦）应调小，更宽应调大。
    double aim_lateral_gain = 1.15;
    // 接近程度达到 target_area 的多少比例后，才允许转向做最终对中。
    // 太早转会让方位角变化、纸滑出视场（实测踩过）；太晚则来不及对中。
    double area_align_start_ratio = 0.75;
    double accel_x = 0.15, accel_y = 0.20, accel_yaw = 0.40;
    double standoff = 0.30, distance_tolerance = 0.015;
    // 2026-12-05 P60：墙面精调档（视觉二阶段）的接管距离 = standoff * 本比例。
    // 原值硬编码为 3.0，即 standoff=0.45 时 1.35m 以外的**全部**末段
    // 都走墙面精调（vx = kp_x*距离误差，指数逼近，全程偏慢）。
    // 用户要求"一阶段占比大一点、二阶段少一点"。
    // 降到 2.2 -> 接管距离 0.99m，定位 1.35m~0.99m 这一段改由面积分支
    // 以全速瞄准平移完成（实测 area 在该区间仅 0.03~0.04，远低于降速起点
    // 0.1125，所以确实是全速，不会被面积衰减拖慢）。
    // 上限仍由 AREA 分支的雷达净空带(area_stop_clearance)与
    // laser_safety 双重兜底。太小（<1.5）会让二阶段接管时还在全速，
    // 造成速度阶跃，不建议。
    double wall_engage_ratio = 3.0;
    double center_tolerance = 0.025, yaw_tolerance = 0.04;
    double stable_time = 0.8;
    int stable_frames = 5;
    bool allow_area_fallback = false;
    double target_area = 0.30;

    // ---- 远程接近档（APPROACH）----
    // 2026-11-25 停用：整套“远程接近 + 净空限速 + 垂直预对齐 + 沿墙停车”
    // 在实车上反复出现“停半路不动/提前停止”，回退到朴素策略：
    // 找到蓝纸后直接向纸开过去，由面积占比判定到位。
    // 代码与测试保留，把 enable_approach 改回 true 即可恢复。
    bool enable_approach = false;
    double approach_area_threshold = 0.06;  // 约等于纸宽占画面 1/4
    double approach_speed = 0.55;           // 巡航接近速度 m/s
    double approach_accel = 0.80;           // 接近阶段加速度
    double approach_yaw_kp = 0.90;          // 接近时对准目标的方向控制
    double approach_max_wz = 0.50;
    double approach_center_tolerance = 0.22; // 接近阶段允许的横向偏差
    double approach_lateral_kp = 0.55;
    double approach_max_vy = 0.28;
    // 雷达前向净空：含义是"车体正前方直行走廊内最近点的前向距离"。
    // 它必须严格小于 standoff，否则"净空足够"与"到达停车位"互相矛盾，
    // 数学上永远到不了（实测踩过：stop=0.55 > standoff=0.45 -> 车永久停住）。
    // 默认 standoff=0.30，故这里取 0.18，保持严格小于。
    double approach_clear_stop = 0.18;      // 净空 <= 此值，不再前进
    double approach_clear_slow = 1.00;      // 净空 <= 此值，线性降速
    // 走廊半宽（相对 base_link 的 |y| 门限）。车体半宽 0.11m，留 0.04m 余量。
    // 用固定 |y| 而不是角度扇区：走廊宽度不随距离变化，才是"会不会撞上"的正确判据。
    double approach_corridor_half_width = 0.15;

    // ---- 斜向侵入的垂直预对齐 ----
    // 大角度侧视时若直接斜着开进去：
    //   * 车体扫掠宽度变大，40cm 半宽停车区容易被自己顶出界；
    //   * 激光净空的"前向走廊"与真实航向不一致，判断失真。
    // 所以先用墙面法向把车头转正（|yaw| -> 小），再直行进入。
    // 这是闭环的（每帧读墙面 yaw），不依赖航迹推算，比"算好角度盲转"稳。
    bool enable_perp_align = false;
    double perp_align_enter_yaw = 0.35;     // |yaw| 大于此值才需要预对齐
    double perp_align_done_yaw = 0.12;      // |yaw| 小于此值算对齐完成
    double perp_align_kp = 1.20;
    double perp_align_max_wz = 0.60;

    // ---- 面积判定时的雷达兜底（2026-11-26 新增）----
    // 问题：纯靠面积占比判到达时，停车距离会随"纸在画面里的可见高度"漂移。
    //   相机俯仰、纸的悬挂高度、车体前后倾都会影响面积，
    //   实测出现过"已经停到很好位置、却又往前顶了 5cm"，
    //   侧向停车时甚至有一个角撞到墙。
    // 做法：用雷达前方净空做硬限制 —— 即使面积还没达标，
    //   净空 <= area_stop_clearance 就禁止继续前进，避免撞墙。
    // 取值：0 表示关闭（仅用面积判定）。
    //   standoff(0.45) - 车体半长(0.175) ≈ 0.275 是"车头贴到纸"的净空；
    //   留 2~3cm 余量 -> 0.30。
    double area_stop_clearance = 0.0;
};

struct ServoOutput {
    double vx = 0.0, vy = 0.0, wz = 0.0;
    std::string state = "WAITING";
};

class ServoController {
public:
    explicit ServoController(const ServoConfig& config) : config_(config) {}

    // target_seq 仅在新源图像时间戳到来时增加，重复消息不能凑满完成帧数。
    // clear_* 为雷达前向净空（米）：<0 表示雷达不可用，此时不限制接近速度。
    ServoOutput step(double now, bool target_seen, bool target_fresh, double center_x,
                     double area, unsigned long target_seq, bool scan_fresh, const Wall& wall,
                     double front_clear = -1.0) {
        ServoOutput desired;
        if (!target_seen) return stop("WAITING", now);
        if (!target_fresh) return stop("LOST", now);
        if (!scan_fresh) return stop("FAULT", now);
        double center_error = config_.center_x - center_x;
        // 距离误差只在墙面可信时才有意义；-inf 表示无法判断。
        const double distance_error = wall.valid ? wall.distance - config_.standoff
                                                 : std::numeric_limits<double>::infinity();

        // ---- 远程接近档 ----
        // 触发条件必须是"还没走到位"，不能只看面积：
        //   * 墙面不可信（大角度侧视/前方无板）-> 精细判据永远等不到，必须靠这一档过去
        //   * 墙面可信但距离仍差得多（超过 distance_tolerance 一个量级）-> 也属于远程
        // 反之，墙面可信且已在停车区间时，即使面积数值偏小也应走精细档完成判定，
        // 否则会在终点前反复触发 APPROACH 而永远不宣告 REACHED。
        const bool far_away = !wall.valid ||
            std::abs(distance_error) > std::max(4.0 * config_.distance_tolerance,
                                                config_.standoff * 0.5);
        const bool distant = config_.enable_approach && far_away &&
                             area < config_.approach_area_threshold;
        if (distant) {
            resetStable();
            // ---- 垂直预对齐（斜向侵入）----
            // 墙面法向偏角大 = 车头与墙斜交，先转正再直行。
            // 注意：只有墙拟合可信时才做，否则没有角度基准，盲转更危险。
            if (config_.enable_perp_align && wall.valid) {
                const double abs_yaw = std::abs(wall.yaw);
                const double gate = perp_aligned_ ? config_.perp_align_done_yaw
                                                  : config_.perp_align_enter_yaw;
                if (abs_yaw > gate) {
                    perp_aligned_ = false;
                    required_perp_align_ = true;
                    desired.state = "ALIGN_WALL";
                    // yaw>0 = 墙面法向偏左；车需左转（wz>0）才能把法向转回车头方向。
                    desired.wz = clamp(config_.perp_align_kp * wall.yaw,
                                       -config_.perp_align_max_wz, config_.perp_align_max_wz);
                    // 对准期间不前进，避免边转边走扫出更大的区域。
                    return limit(desired, now, config_.approach_accel, config_.approach_max_vy,
                                 config_.perp_align_max_wz);
                }
                perp_aligned_ = true;
            }
            desired.state = "APPROACH";
            // 横向/朝向：先把目标拉向画面中心，避免斜着蹭到墙上。
            const bool need_turn = std::abs(center_error) > config_.approach_center_tolerance;
            if (need_turn) {
                desired.wz = clamp(config_.approach_yaw_kp * center_error,
                                   -config_.approach_max_wz, config_.approach_max_wz);
            } else {
                desired.vy = config_.lateral_sign *
                             clamp(config_.approach_lateral_kp * center_error,
                                   -config_.approach_max_vy, config_.approach_max_vy);
            }
            // 前进速度：目标越远越快；雷达净空不足时线性降速直至停车。
            double speed = config_.approach_speed;
            if (front_clear >= 0.0) {
                if (front_clear <= config_.approach_clear_stop) speed = 0.0;
                else if (front_clear < config_.approach_clear_slow) {
                    const double span = config_.approach_clear_slow - config_.approach_clear_stop;
                    const double ratio = span > 1e-6
                        ? (front_clear - config_.approach_clear_stop) / span : 1.0;
                    speed *= clamp(ratio, 0.0, 1.0);
                }
            }
            // 侧向偏差大时不要全速前进，先摆正/平移。
            if (need_turn) speed *= 0.35;
            desired.vx = speed;
            return limit(desired, now, config_.approach_accel, config_.approach_max_vy,
                         config_.approach_max_wz);
        }

        // 墙面可信**且距离已经接近**时才走"贴墙精调"路径。
        // 2026-11-25 实测踩过：车在离墙 1.75m 处就能拟合出墙（wall_valid=1），
        // 于是走了有墙路径；而该路径设计假设"车已接近到 standoff(0.45m)"，
        // 距离误差 1.3m 导致 at_distance 永不满足，且 yaw 稍偏就只输出 wz、
        // vx 恒为 0 —— 表现就是"不往前开，只原地微动/平移"。
        // 现在：距离误差超过 standoff 的 (wall_engage_ratio-1) 倍就认为
        // "还没到贴墙阶段"，退化为面积判定（直接向纸开过去）。
        // 2026-12-05 P60：比例从硬编码 3.0 改为可配置，默认值仍为 3.0，
        // 现场配置 2.2（接管距离 1.35m -> 0.99m）以缩短二阶段。
        const double wall_far_threshold = config_.standoff * config_.wall_engage_ratio;
        const bool wall_reachable = wall.valid &&
            wall.distance <= wall_far_threshold;
        if (!wall_reachable) {
            // 墙面不可信（大角度侧视/前方无板）时的退化路径。
            // 2026-11-25 用户要求：**不需要先对中再前进**，找到纸就直接开过去，
            // 对中与前进同时进行，速度先开大点。
            // 原来"未居中就只横移、不前进"会让车在原地横向磨蹭很久，
            // 期间目标一闪烁就被判定丢失，表现为"走一半又开始转"。
            if (!config_.allow_area_fallback) return stop("FAULT", now);
            const bool centered = std::abs(center_error) <= config_.center_tolerance;
            const bool big_enough = area >= config_.target_area;
            if (centered && big_enough) {
                if (stable_since_ < 0.0) { stable_since_ = now; frames_ = 0; stable_seq_ = target_seq - 1; }
                if (target_seq != stable_seq_) { stable_seq_ = target_seq; ++frames_; }
                desired.state = (now - stable_since_ >= config_.stable_time &&
                                 frames_ >= config_.stable_frames) ? "REACHED" : "ALIGNED";
                // 已到位：停住，不再往前顶。
                last_ = desired; last_time_ = now;
                return desired;
            }
            resetStable();
            desired.state = "TRACKING";
            // 前进速度大小：按面积差给，最大到 max_vx。越远越快，接近目标面积前减速。
            //
            // 2026-12-05 P57：衰减起点改为可配置。
            // 原来 `full = target_area * 0.5`，即 area 达到 target 的一半就开始降速：
            //   target_area=0.15 -> area=0.075 就只给 100% 以外的部分
            //   area=0.10 -> speed = max_vx * (0.05/0.075) = 0.67*max_vx
            // 而视觉一阶段（final_align 之前）的横向修正**也乘这个 speed**，
            // 于是"面积稍大一点，横移就跟着变慢" —— 这正是用户反复反馈的
            // "一阶段横向速度不够"。面积衰减的本意是"别冲过头"，
            // 那是对**前向**的约束，不该连带削弱横向对准能力。
            // 现在把 span 做成参数：0.25 时 area<0.1125 都保持全速，
            // 只在最后 0.1125~0.15 区间降速（这段已经接近 final_align）。
            double speed = 0.0;
            const double area_deficit = config_.target_area - area;
            if (area_deficit > 0.0) {
                const double full = config_.target_area *
                                    std::max(0.05, config_.speed_decay_span_ratio);
                const double ratio = clamp(area_deficit / std::max(1e-6, full), 0.0, 1.0);
                speed = config_.max_vx * ratio;
            }
            // 雷达前方净空：**线性降速带**，不是硬切。
            // 2026-11-27 修正：原来净空 <= clearance 直接切 0，但速度稍高时
            // 需要的刹车距离加上链路延迟（激光→TF→拟合→伺服→仲裁→安全层→
            // 底盘，约 0.2~0.4s）会超出余量，硬切必然冲过头 -> 撞墙。
            // 现在在 [clearance, clearance*2] 区间内线性降速。
            if (config_.area_stop_clearance > 0.0 && front_clear >= 0.0) {
                const double slow_band = config_.area_stop_clearance * 2.0;
                if (front_clear <= config_.area_stop_clearance) {
                    speed = 0.0;
                } else if (front_clear < slow_band) {
                    const double ratio =
                        (front_clear - config_.area_stop_clearance) /
                        std::max(1e-6, slow_band - config_.area_stop_clearance);
                    speed *= clamp(ratio, 0.0, 1.0);
                }
            }

            // ===== 速度合成：全向底盘，直接用"指向目标的速度矢量" =====
            // 2026-11-29 重写。此前两次都走偏了，记录教训：
            //   版本 A（P30 之前）：独立 PID 只给 vy。结果 vy 与前向速度无关，
            //     车"直着往前开"，纸在 30° 外时方位角随距离缩短越来越大
            //     -> 纸滑出视场 -> 丢 -> 再找到 -> 再丢（"看到/侧移/丢"循环）。
            //   版本 B（P31）：偏移大就转向(wz)。结果刚识别到纸（纸在画面边缘、
            //     center_error 很大）时立刻猛打方向，反而把纸甩出视场
            //     —— 用户实测"刚识别到就先向右转一个角度，失去目标"。
            //
            // 正确做法（本版）：**不转向，让速度矢量指向目标**。
            //   全向底盘可以任意方向平移，所以只要合成速度
            //       vx = v·cos(θ),  vy = v·sin(θ)
            //   其中 θ 是目标相对车头正前方的方位角，车就会沿直线驶向纸。
            //   关键性质：沿方位角平移时**方位角保持不变**，
            //   纸会稳定停在画面同一位置（只是越来越大），检测最稳定。
            //
            //   tan(θ) 由像素偏移估计：图像半宽对应 tan(hfov/2)，
            //   故 tan(θ) ≈ center_error * 2 * tan(hfov/2) = center_error * aim_lateral_gain。
            //
            // 只在**接近终点**（area 达 target_area 的一定比例）时才允许转向：
            //   否则"居中"永远不成立（方位角恒定），无法宣告 REACHED。
            const double approach_ratio =
                clamp(area / std::max(1e-6, config_.target_area), 0.0, 1.0);
            const bool final_align = approach_ratio >= config_.area_align_start_ratio;

            if (!final_align) {
                // ---- 远段（一阶段）：横移对中 + 把车头转正 ----
                // 2026-12-05 P62 重写。P61 曾在这里"朝纸转向"，实测+仿真证明错：
                //   center_error 是方位角不是横向偏移，朝纸转到达时
                //   wall.yaw 仍等于初始横向偏角（仿真 16°~25°），
                //   而停车判据 facing 要求 <= 5.7° -> 只能达标 2/6。
                //
                // 现在两条**独立**的测量各控一个轴，互不牵连：
                //   * center_error -> vy  横向平移，真正消掉横向偏移
                //                        （转向消不掉它：转到任何一个朝向后，
                //                         横向偏移依旧存在，只是变成了偏角）
                //   * wall.yaw     -> wz  把车头转正（垂直墙面）
                //   没有墙面时（wall 无效）退化为朝纸转，至少有方向参考。
                //
                // 仿真（6 组典型位姿，含车头歪 ±10°）：6/6 达标，最长 2.94s。
                // 一阶段结束时 ce≈0 且 wall.yaw≈0 -> 二阶段自然不再需要横移。
                const double aim_k = clamp(center_error * config_.aim_lateral_gain, -2.0, 2.0);
                const double aim_angle = std::atan(aim_k);   // rad，正 = 纸在左

                // 1) 横向：强增益对中。与前进速度解耦，不再靠
                //    vy/vx = tan(...) 的矢量分解（那样增益被速度绑架，
                //    实测 ce=0.57 时只有 0.2 m/s，根本对不过来）。
                double vy = 0.0;
                if (config_.align_lateral_gain > 0.0) {
                    vy = clamp(config_.align_lateral_gain * center_error,
                               -config_.max_vy, config_.max_vy);
                } else {
                    // align_lateral_gain = 0：退回 P60 的瞄准矢量
                    const double norm = std::sqrt(1.0 + aim_k * aim_k);
                    vy = speed * aim_k / norm;
                    if (std::abs(vy) > config_.max_vy && std::abs(vy) > 1e-9)
                        vy = std::copysign(config_.max_vy, vy);
                }

                // 2) 转正：优先用墙面法向（真正的"转正"）
                double yaw_err = wall.valid ? wall.yaw : aim_angle;
                double wz = 0.0;
                if (config_.aim_turn_enable) {
                    const double dead = config_.aim_turn_deadband;
                    double excess = 0.0;
                    if (std::abs(yaw_err) > dead)
                        excess = yaw_err - std::copysign(dead, yaw_err);
                    wz = clamp(config_.aim_yaw_kp * excess,
                               -config_.aim_yaw_max_wz, config_.aim_yaw_max_wz);
                }

                // 3) 固件联合约束（P57/P61）：转动与横移都吃轮速预算
                //     |vx| + |vy| + 204*|wz| <= 1649 mm/s
                // 横移优先（对中比前进重要），余量留给前进；
                // 超预算时不等比缩小 vx/vy（那会让两者都变慢且方向漂），
                // 而是先削 vy，再削 vx —— 保证指令与固件执行一致。
                double vx = speed;
                if (config_.max_planar_sum > 0.0) {
                    const double budget = config_.max_planar_sum - 0.204 * std::abs(wz);
                    if (budget > 1e-3) {
                        const double vy_cap = budget * 0.45;   // 至少给前进留 55%
                        if (std::abs(vy) > vy_cap) vy = std::copysign(vy_cap, vy);
                        const double vx_cap = budget - std::abs(vy);
                        if (vx > vx_cap) vx = std::max(0.0, vx_cap);
                    } else {
                        vy = 0.0;
                        vx = 0.0;
                    }
                }
                desired.vx = vx;
                desired.vy = config_.lateral_sign * vy;
                desired.wz = wz;
            } else {
                // ---- 末段：允许转向把纸拉到画面中心，为 REACHED 判定做准备 ----
                if (std::abs(center_error) > config_.area_turn_threshold) {
                    desired.wz = clamp(config_.area_turn_kp * center_error,
                                       -config_.area_max_wz, config_.area_max_wz);
                    desired.vx = speed * config_.area_turn_drive_scale;
                } else {
                    desired.vx = speed;
                    double gain = config_.kp_y;
                    double limit = config_.max_vy;
                    if (config_.enable_adaptive_lateral) {
                        const double scale =
                            1.0 - (1.0 - config_.adaptive_lateral_min_scale) * approach_ratio;
                        gain *= scale;
                        limit *= scale;
                    }
                    desired.vy = config_.lateral_sign * clamp(gain * center_error, -limit, limit);
                }
            }
            return limit(desired, now);
        }
        const double centered_err = std::abs(center_error);
        const bool centered = centered_err <= config_.center_tolerance;
        const bool facing = std::abs(wall.yaw) <= config_.yaw_tolerance;
        // 容差**非对称**（2026-11-27）：
        //   比 standoff 远：只允许 distance_tolerance（继续前进修正）
        //   比 standoff 近：允许 reverse_deadband（过冲直接认到位，不后退）
        // 旧实现用 |误差| <= tolerance 的对称判据，导致"冲过 3~5cm 也要退回来"，
        // 表现为停车阶段来回悠。逆向容差取 max(tolerance, deadband)，
        // 保证 deadband=0 时仍等价于原来的对称行为。
        const double inward_tolerance = std::max(config_.distance_tolerance, config_.reverse_deadband);
        const bool at_distance = distance_error <= config_.distance_tolerance &&
                                 distance_error >= -inward_tolerance;
        if (centered && facing && at_distance) {
            if (stable_since_ < 0.0) { stable_since_ = now; frames_ = 0; stable_seq_ = target_seq - 1; }
            if (target_seq != stable_seq_) { stable_seq_ = target_seq; ++frames_; }
            if (now - stable_since_ >= config_.stable_time && frames_ >= config_.stable_frames)
                desired.state = "REACHED";
            else desired.state = "ALIGNED";
            // 在容差区内直接停稳；零速度不代表完成。
            last_ = desired; last_time_ = now;
            return desired;
        }
        resetStable();
        // 2026-11-27：墙面可信时**同时下发 vx / vy / wz**，不再一次只动一个轴。
        //
        // 原实现（if !facing -> 只 wz；else if !centered -> 只 vy；else -> 只 vx）
        // 是"每阶段只有一个自由度运动"。当初的理由是"避免用同一像素误差
        // 同时偏航和横移"——但那只在**只有 center_error 一个测量**时成立。
        // 墙面可信时我们有 wall.yaw（控朝向）和 center_error（控横向）两个
        // **独立测量**，不存在同源耦合，完全可以并行下发。
        // 串行下发的代价：每段都要等上一段收敛，整体明显偏慢，
        // 表现为"接管后走得慢、一段一段地动"。
        desired.state = "TRACKING";

        // 1) 朝向：用墙面法向 yaw（独立测量）
        if (!facing) {
            desired.wz = clamp(config_.kp_yaw * wall.yaw, -config_.max_wz, config_.max_wz);
        }
        // 2) 横向：用画面偏移（独立测量），与转向并行
        if (!centered) {
            double lateral_limit = std::abs(distance_error) < config_.near_distance ?
                                   std::min(config_.near_speed, config_.max_vy) : config_.max_vy;
            desired.vy = config_.lateral_sign * clamp(config_.kp_y * center_error,
                                                    -lateral_limit, lateral_limit);
        }
        // 3) 前进：按距离误差给速度；朝向偏得多时降速但**不为零**，
        //    保留前进分量让运动连续（原来 !facing 时 vx 恒为 0）。
        {
            double speed_limit = std::abs(distance_error) < config_.near_distance ?
                                 config_.near_speed : config_.max_vx;
            double brake_limit = config_.brake_factor * std::sqrt(2.0 * config_.accel_x *
                                          std::max(0.0, std::abs(distance_error) - config_.distance_tolerance));
            speed_limit = std::min(speed_limit, brake_limit);
            double vx = clamp(config_.kp_x * distance_error,
                              -std::min(config_.max_reverse, speed_limit), speed_limit);
            // 朝向偏差越大，前进分量越小（但保留 30% 下限，避免完全停住）
            if (!facing) {
                const double align_scale = clamp(
                    1.0 - (std::abs(wall.yaw) - config_.yaw_tolerance) / 0.8, 0.30, 1.0);
                vx *= align_scale;
            }
            desired.vx = vx;
        }
        return limit(desired, now);
    }

    ServoOutput stop(const std::string& reason, double now) {
        resetStable(); last_ = ServoOutput(); last_.state = reason; last_time_ = now; return last_;
    }

private:
    void resetStable() { stable_since_ = -1.0; frames_ = 0; }
    ServoOutput limit(ServoOutput desired, double now) {
        return limit(desired, now, config_.accel_x, config_.accel_y, config_.accel_yaw);
    }
    // 接近阶段用更大的加速度，否则从静止加速到 approach_speed 要好几秒。
    ServoOutput limit(ServoOutput desired, double now, double accel_x, double accel_y,
                      double accel_yaw) {
        double dt = last_time_ < 0.0 ? 0.0 : clamp(now - last_time_, 0.0, 0.1);
        // 2026-11-30：平面矢量（vx、vy 同时非零）改为**保方向**限幅。
        //
        // 原来的做法是按分量独立限幅：vx 受 accel_x、vy 受 accel_y。
        // 一旦两者不等（实测 accel_x=1.80 / accel_y=0.80，差 2.25 倍），
        // 爬升期间两轴的上升斜率就不同 -> **合成方向偏离瞄准方向**。
        //
        // 定量：瞄准 45°（k=1）时目标 vx=vy=0.636，
        //   vx 在 0.35s 就到顶，vy 要 0.80s 才到顶，
        //   于是前 0.35s 实际行进角只有 atan(0.8/1.8)=24°，
        //   要到 0.8s 后才收敛到 45°。
        // 表现正是用户反馈的"第一个阶段……车不能正向蓝纸走"；
        // 而末段只用 kp_y 小横移、前进分量本来就大，所以"方向很正"。
        //
        // 现在：方向取目标方向的单位矢量，只对**模长**做斜坡，
        // 并保证任一轴的加速度都不超限：
        //     a_max = min(accel_x/|ux|, accel_y/|uy|)
        // 这样方向从第一帧起就精确对准目标，不再有爬升期的方向漂移。
        // （末段 final_align 也是 vx、vy 同时非零，同样受益。）
        if (desired.vx != 0.0 && desired.vy != 0.0 && dt > 0.0) {
            const double tmag = std::hypot(desired.vx, desired.vy);
            if (tmag > 1e-9) {
                const double ux = std::abs(desired.vx) / tmag;
                const double uy = std::abs(desired.vy) / tmag;
                const double a_max = std::min(accel_x / std::max(1e-9, ux),
                                              accel_y / std::max(1e-9, uy));
                const double cmag = std::hypot(last_.vx, last_.vy);
                const double nmag = clamp(tmag, cmag - a_max * dt, cmag + a_max * dt);
                const double scale = nmag / tmag;
                desired.vx *= scale;
                desired.vy *= scale;
            }
        } else {
            // 单轴运动（或其中一轴为 0）：保持原来的分轴限幅。
            if (desired.vx != 0.0) desired.vx = clamp(desired.vx, last_.vx - accel_x * dt, last_.vx + accel_x * dt);
            if (desired.vy != 0.0) desired.vy = clamp(desired.vy, last_.vy - accel_y * dt, last_.vy + accel_y * dt);
        }
        if (desired.wz != 0.0) desired.wz = clamp(desired.wz, last_.wz - accel_yaw * dt, last_.wz + accel_yaw * dt);
        last_ = desired; last_time_ = now; return desired;
    }
    ServoConfig config_;
    ServoOutput last_;
    double last_time_ = -1.0, stable_since_ = -1.0;
    unsigned long stable_seq_ = 0;
    int frames_ = 0;
    // 预对齐状态：一旦完成就保持，避免在门限附近来回抖动。
    bool perp_aligned_ = false;
    bool required_perp_align_ = false;
};

}  // namespace vision_control
