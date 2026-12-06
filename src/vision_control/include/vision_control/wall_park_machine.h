#pragma once
// 沿墙停车阶段机（B 点锁墙 -> 找纸 -> 激光验证 -> 算 S -> 转平行 -> 沿墙直行）。
//
// 与 ServoController 的关系：
//   * 旧的"朝墙垂直逼近 + 边走边修 center_error"保留但默认关闭
//     （enable_wall_park=false 时仍走原 ServoController，现有测试不受影响）；
//   * 本阶段机开启后接管全部输出，全部在 map 系解算，不使用 /odom。
//
// 为什么必须用 map 系：
//   麦轮打滑会让轮式里程计累积误差，而停车区单侧只有 0.4m，
//   "沿墙走 2 米"这种长距离直线用 odom 必然走偏。Cartographer 定位的
//   map->base_link 是激光/扫描匹配结果，不受轮子打滑影响。

#include <string>
#include <vector>

#include <vision_control/wall_park.h>

namespace vision_control {

enum class WallParkPhase {
    WAIT_WALL,      // 等 B 点车头对正后锁墙（fitWall 成功 + 稳定）
    WAIT_TARGET,    // 等蓝纸出现
    CENTER_TARGET,  // 用 center_error 对中，停稳 N 帧
    VERIFY_TARGET,  // 取正前方测距 -> 解算纸下方墙点 P 与停车点 S
                    // （默认不做墙线校验，仅测距；状态名输出为 MEASURE_DISTANCE）
    TURN_PARALLEL,  // 原地转到与墙平行、朝向 S 一侧
    DRIVE_ALONG,    // 沿墙直行到 S
    DONE,           // 三个误差都进容差并稳定 N 帧
    ABORT_LOST,     // 目标/激光失效，交回状态机重搜
};

inline const char* wallParkPhaseName(WallParkPhase phase) {
    switch (phase) {
        case WallParkPhase::WAIT_WALL: return "WAIT_WALL";
        case WallParkPhase::WAIT_TARGET: return "WAIT_TARGET";
        case WallParkPhase::CENTER_TARGET: return "CENTER_TARGET";
        case WallParkPhase::VERIFY_TARGET: return "MEASURE_DISTANCE";
        case WallParkPhase::TURN_PARALLEL: return "TURN_PARALLEL";
        case WallParkPhase::DRIVE_ALONG: return "DRIVE_ALONG";
        case WallParkPhase::DONE: return "REACHED";
        case WallParkPhase::ABORT_LOST: return "LOST";
    }
    return "LOST";
}

struct WallParkParams {
    // ---- B 点锁墙 ----
    int lock_frames = 5;              // 连续多少次可信墙才锁定
    double lock_score_tolerance = 0.10;  // 锁墙后允许的墙面距离漂移（仅诊断）
    // ---- 找纸对中 ----
    double center_tolerance = 0.06;   // 复用视觉横向容差
    int center_stable_frames = 5;
    double center_kp = 0.45;
    double center_max_vy = 0.20;
    // 横移方向符号（与旧 ServoController::lateral_sign 同义）。
    // 车体安装/相机朝向不同则可能需取 -1，但默认必须与旧逻辑一致为 +1，
    // 否则对中会朝反方向修正（2026-11-24 实测踩过）。
    double lateral_sign = 1.0;
    // ---- 测距（原"激光验证"）----
    // 2026-11-25 实测：激光验证环节太容易误判（墙线容差/多帧中位数/
    // 命中点落在墙线外等），只要失败一次就卡在 LOST 不动。场景干扰小时
    // 不需要这层校验：对齐后取一次距离直接算点、转、走。
    // verify_on_wall = false 时：不校验命中点是否在已存墙线上，不因
    // 激光缺失/越界而 ABORT（只是等待），median_frames 实际按 1 处理。
    bool verify_on_wall = false;
    int lidar_rays = 7;               // 正前方取 K 根射线
    double lidar_ray_spread = 0.35;   // K 根射线覆盖的总角宽（rad）
    int lidar_median_frames = 1;      // 验证关闭时建议 1（取单帧即可）
    // ABORT 后等待多少帧再重搜（20Hz 下 15 帧 ≈ 0.75s）。
    // 仅在 verify_on_wall = true 时可能触发 ABORT。
    int abort_cooldown_frames = 15;
    double lidar_max_d = 4.0;         // 单次测距上限
    double lidar_min_d = 0.12;        // 小于此值视为无效（贴太近/噪声）
    double on_wall_tolerance = 0.12;  // 命中点离已存墙线的允许偏差
    // ---- 转平行 ----
    double parallel_tolerance = 0.07;
    double turn_kp = 1.40;
    double turn_max_wz = 0.55;
    // ---- 直行 ----
    WallParkConfig drive;
    // ---- 收尾 ----
    int settle_frames = 5;
};

// 阶段机的纯逻辑部分：所有外部输入（目标、激光、位姿）由调用方注入，
// 以便在没有 ROS 的环境里做单元测试。
class WallParkMachine {
public:
    explicit WallParkMachine(const WallParkParams& params) : params_(params) {}

    WallParkPhase phase() const { return phase_; }
    const WallLine& lockedWall() const { return locked_; }
    const Vec2& parkingTarget() const { return target_; }
    const Vec2& driveDirection() const { return dir_; }
    int phaseFrames() const { return phase_frames_; }

    // 锁墙：调用方每帧把 fitWall 结果转成 map 系 WallLine 传进来。
    void observeWall(bool wall_valid, const WallLine& wall) {
        if (phase_ != WallParkPhase::WAIT_WALL) return;
        if (!wall_valid) { lock_frames_ = 0; return; }
        capture_ = wall;
        if (++lock_frames_ < params_.lock_frames) return;
        locked_ = capture_;
        phase_ = WallParkPhase::WAIT_TARGET;
        phase_frames_ = 0;
    }

    // 找纸对中：-1 表示没有目标。
    void observeTarget(bool target_fresh, double center_error) {
        target_fresh_ = target_fresh;
        center_error_ = center_error;
        // ABORT_LOST 不是终态：视觉节点会一直运行下去，如果卡死在 LOST，
        // 即使目标重新出现、激光恢复有效，车也永远不动（实测踩过）。
        // 这里自动退回搜索，不依赖外部调用 resetToSearch。
        // 保留已锁定的墙面：B 点只拟合一次，重搜不该丢墙。
        if (phase_ == WallParkPhase::ABORT_LOST) {
            if (abort_cooldown_frames_ > 0) { --abort_cooldown_frames_; return; }
            resetToSearch();
            return;
        }
        switch (phase_) {
            case WallParkPhase::WAIT_TARGET:
                if (target_fresh) { phase_ = WallParkPhase::CENTER_TARGET; phase_frames_ = 0; stable_ = 0; }
                break;
            case WallParkPhase::CENTER_TARGET:
                if (!target_fresh) {
                    // 对中过程中丢目标：回到等待，不消耗重搜次数（由调用方决定）。
                    phase_ = WallParkPhase::WAIT_TARGET; stable_ = 0;
                } else if (std::abs(center_error) <= params_.center_tolerance) {
                    if (++stable_ >= params_.center_stable_frames) {
                        phase_ = WallParkPhase::VERIFY_TARGET; phase_frames_ = 0; stable_ = 0;
                        samples_.clear();
                    }
                } else stable_ = 0;
                break;
            case WallParkPhase::VERIFY_TARGET:
                if (!target_fresh) { phase_ = WallParkPhase::WAIT_TARGET; stable_ = 0; samples_.clear(); }
                break;
            default: break;
        }
    }

    // 取距离并解算停车点。
    // lidar_origin_map / lidar_yaw_map 必须是**雷达自身**的位姿（不是 base_link）。
    // verify_on_wall = false（默认）时：不校验墙线、不因无效数据 ABORT，
    // 只是等待下一帧；取到有效距离立即算 P 并转 TURN_PARALLEL。
    void observeLidar(bool lidar_valid, double d, const Vec2& lidar_origin_map,
                      double lidar_yaw_map, const Vec2& base_pose) {
        if (phase_ != WallParkPhase::VERIFY_TARGET) return;
        const bool usable = lidar_valid && std::isfinite(d) &&
                            d >= params_.lidar_min_d && d <= params_.lidar_max_d;
        if (!usable) {
            if (!params_.verify_on_wall) return;  // 只测距：等下一帧，不 ABORT
            if (++verify_misses_ >= params_.lidar_median_frames) {
                // 连续拿不到有效激光：判为误检或遮挡，回搜索重试。
                // ABORT_LOST 会在 observeTarget 里自动恢复到 WAIT_TARGET，
                // 并等待 abort_cooldown_frames 帧，避免立即重试又立刻 ABORT。
                phase_ = WallParkPhase::ABORT_LOST; phase_frames_ = 0;
                abort_cooldown_frames_ = params_.abort_cooldown_frames;
            }
            return;
        }
        verify_misses_ = 0;
        samples_.push_back(d);
        const int need = params_.verify_on_wall ? std::max(1, params_.lidar_median_frames) : 1;
        if (static_cast<int>(samples_.size()) < need) return;

        const double median = medianOf(samples_);
        samples_.clear();
        const Vec2 paper = laserPointMap(lidar_origin_map, lidar_yaw_map, median, 0.0);
        // 关键校验（可选）：纸必须贴在已存的墙上，否则是误检。
        // 场景干扰小时关掉这层，避免因墙线/标定误差卡死。
        if (params_.verify_on_wall && !onWallLine(locked_, paper, params_.on_wall_tolerance)) {
            phase_ = WallParkPhase::ABORT_LOST; phase_frames_ = 0;
            abort_cooldown_frames_ = params_.abort_cooldown_frames;
            reject_reason_ = "激光命中点不在已存墙线上";
            return;
        }
        paper_ = paper;
        target_ = parkingPoint(locked_, paper);
        // 沿墙逼近方向取决于"车当前在 S 的哪一侧"。
        dir_ = approachDirection(locked_, base_pose, target_);
        pose_ = base_pose;
        phase_ = WallParkPhase::TURN_PARALLEL; phase_frames_ = 0;
    }

    // 前进阶段：全部输入来自 map 系位姿（不用 /odom）。
    void observePose(const Vec2& pose, double yaw) {
        pose_ = pose; yaw_ = yaw;
        switch (phase_) {
            case WallParkPhase::TURN_PARALLEL: {
                // 用实时位姿刷新逼近方向：车在 S 的哪一侧就往回走。
                dir_ = approachDirection(locked_, pose, target_);
                const double err = wrapAngle(yawOf(dir_) - yaw);
                if (std::abs(err) <= params_.parallel_tolerance) {
                    phase_ = WallParkPhase::DRIVE_ALONG; phase_frames_ = 0; stable_ = 0;
                }
                break;
            }
            case WallParkPhase::DRIVE_ALONG: {
                const auto out = alongWallCommand(locked_, pose, yaw_, target_, dir_, params_.drive);
                if (out.settled) {
                    if (++stable_ >= params_.settle_frames) { phase_ = WallParkPhase::DONE; phase_frames_ = 1; }
                } else stable_ = 0;
                break;
            }
            default: break;
        }
    }

    // 当前应下发的速度。返回 false 表示本阶段不需要运动（等待/已完成）。
    bool command(const Vec2& pose, double yaw, WallParkOutput* out) const {
        WallParkOutput cmd;
        switch (phase_) {
            case WallParkPhase::CENTER_TARGET: {
                // 只横移对中，不前进：纸还没被激光验证，先别靠近。
                // 符号必须与旧 ServoController 一致：vy = +lateral_sign * kp * center_error。
                // 这里曾经写成 -kp * center_error（负号），实测车会朝反方向平移，
                // 越修越偏。center_error = center_x - target_x，
                // 目标偏左(error>0) 时需要 vy>0（车体向左）才能把目标拉回画面中心。
                cmd.vy = clampValue(params_.lateral_sign * params_.center_kp * center_error_,
                                    -params_.center_max_vy, params_.center_max_vy);
                break;
            }
            case WallParkPhase::TURN_PARALLEL: {
                const Vec2 want = approachDirection(locked_, pose, target_);
                cmd.wz = clampValue(params_.turn_kp * wrapAngle(yawOf(want) - yaw),
                                    -params_.turn_max_wz, params_.turn_max_wz);
                break;
            }
            case WallParkPhase::DRIVE_ALONG: {
                cmd = alongWallCommand(locked_, pose, yaw, target_, dir_, params_.drive);
                cmd.settled = false;  // settle 由 observePose 计帧后置 DONE
                break;
            }
            default: return false;
        }
        if (out) *out = cmd;
        return true;
    }

    const std::string& lastRejectReason() const { return reject_reason_; }
    const Vec2& paperPoint() const { return paper_; }
    const Vec2& lastPose() const { return pose_; }

    // 供调用方在 ABORT 后复位（状态机重新搜索时）。
    void resetToSearch() {
        phase_ = WallParkPhase::WAIT_TARGET;
        phase_frames_ = 0; stable_ = 0; samples_.clear(); verify_misses_ = 0;
        paper_ = Vec2{}; target_ = Vec2{}; dir_ = Vec2{};
        reject_reason_.clear();
    }
    // 完全复位（含解锁墙面，下次重走 B 点流程）。
    void resetAll() {
        resetToSearch();
        phase_ = WallParkPhase::WAIT_WALL;
        locked_ = WallLine{};
        capture_ = WallLine{};
        lock_frames_ = 0;
        abort_cooldown_frames_ = 0;
    }

private:
    static double clampValue(double v, double lo, double hi) {
        return std::max(lo, std::min(hi, v));
    }
    static double medianOf(std::vector<double> values) {
        if (values.empty()) return 0.0;
        const size_t mid = values.size() / 2;
        std::nth_element(values.begin(), values.begin() + static_cast<long>(mid), values.end());
        double hi = values[mid];
        if (values.size() % 2 == 1) return hi;
        std::nth_element(values.begin(), values.begin() + static_cast<long>(mid - 1), values.end());
        return 0.5 * (values[mid - 1] + hi);
    }

    WallParkParams params_;
    WallParkPhase phase_ = WallParkPhase::WAIT_WALL;
    WallLine locked_, capture_;
    int lock_frames_ = 0;
    int phase_frames_ = 0;
    int stable_ = 0;
    int verify_misses_ = 0;
    // ABORT 后需等待的帧数再重搜，避免立即重试又命中同一个失败条件
    // （比如激光一直测不到纸，马上重试会立刻再次 ABORT，形成高频空转）。
    int abort_cooldown_frames_ = 0;
    bool target_fresh_ = false;
    double center_error_ = 0.0;
    Vec2 paper_, target_, dir_, pose_;
    double yaw_ = 0.0;
    std::vector<double> samples_;
    std::string reject_reason_;
};

}  // namespace vision_control
