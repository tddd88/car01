#pragma once
// 沿墙停车几何（全部在 map 系计算，不依赖 /odom）。
//
// 背景（2026-11-24 需求）：终点是"长边竖直摆放的 A4 贴在一块白板上"，
// 停车区只有 0.8m 见方（单侧 0.4m）。大角度侧视时若"朝墙垂直逼近 +
// 边走边修 center_error"，不仅车体扫掠会顶出停车区，而且大角度下
// fitWall 会被 max_yaw 拒绝，墙面法向根本拿不到。
//
// 因此改为：
//   B 点  车头对正墙 -> fitWall 一次 -> 把墙线与法线存成 map 系固定值 + D_stop
//   找纸  原地转圈找蓝纸 -> center_error 对中 -> 停稳 N 帧
//   验证  正前方 K 根激光多帧中位数 d -> 该点必须落在存好的墙线上
//   解算  P = lidar->map 作用于 (d,0)   ->   S = P + n * D_stop
//   转正  原地转到车头与墙平行、朝向 S 一侧（map yaw 闭环）
//   直行  沿墙 vx 走剩余距离，vy 维持 D_stop，wz 维持平行
//
// 符号约定（与 ROS 一致）：
//   * 角度逆时针为正；wz > 0 使 yaw 增大。
//   * WallLine::normal 是从墙面指向机器人一侧的单位法线。
//     于是 Q 到墙的有符号距离 = dot(Q - point, normal)，机器人正常在正侧。
//   * 切向 = normal 逆时针旋转 90°。

#include <algorithm>
#include <cmath>

namespace vision_control {

constexpr double kPi = 3.14159265358979323846;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};
inline Vec2 operator+(const Vec2& a, const Vec2& b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(const Vec2& a, const Vec2& b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(const Vec2& a, double s) { return {a.x * s, a.y * s}; }
inline double dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline double norm(const Vec2& a) { return std::hypot(a.x, a.y); }
inline Vec2 unit(const Vec2& a) {
    const double n = norm(a);
    return n > 1e-9 ? Vec2{a.x / n, a.y / n} : Vec2{};
}
// 逆时针旋转 90°：得到 base_link +y / 墙切向的统一写法。
inline Vec2 leftOf(const Vec2& d) { return {-d.y, d.x}; }

// 归一化到 (-pi, pi]。
inline double wrapAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a <= -kPi) a += 2.0 * kPi;
    return a;
}
inline double yawOf(const Vec2& dir) { return std::atan2(dir.y, dir.x); }

// 墙线（map 系）。point 是墙上一点，normal 是从墙指向机器人一侧的单位法线。
struct WallLine {
    bool valid = false;
    Vec2 point;
    Vec2 normal{1.0, 0.0};
    double d_stop = 0.45;   // base_link 原点相对墙面的期望距离
};

inline WallLine makeWallLine(const Vec2& point, const Vec2& normal, double d_stop) {
    WallLine wall;
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(normal.x) || !std::isfinite(normal.y) ||
        !std::isfinite(d_stop) || d_stop <= 0.0 || norm(normal) < 1e-9) return wall;
    wall.point = point;
    wall.normal = unit(normal);
    wall.d_stop = d_stop;
    wall.valid = true;
    return wall;
}

// Q 到墙面的有符号距离；正常（墙外）为正。
inline double wallDistance(const WallLine& wall, const Vec2& q) {
    return dot(q - wall.point, wall.normal);
}

// 墙的切向方向。
inline Vec2 wallTangent(const WallLine& wall) { return leftOf(wall.normal); }

// 从 from 沿墙指向 to 的单位方向；两者沿墙投影差过小时退回切向正方向。
inline Vec2 wallDirection(const WallLine& wall, const Vec2& from, const Vec2& to) {
    const Vec2 t = wallTangent(wall);
    const double along = dot(to - from, t);
    if (std::abs(along) < 1e-9) return t;
    return along > 0.0 ? t : Vec2{-t.x, -t.y};
}

// 沿墙逼近方向：由"车当前沿墙位置"指向停车点 S 的切向。
// 不能用 wallDirection(paper, S)：S 就是 paper 沿法线外推，两者沿墙投影相同，
// 差值恒为 0，方向必然退化成"随便取一个切向"，在正对纸时会走反。
// 正确依据是车自身相对 S 的沿墙偏移：车在 S 的一侧，就往反方向走回 S。
inline Vec2 approachDirection(const WallLine& wall, const Vec2& pose, const Vec2& target) {
    const Vec2 t = wallTangent(wall);
    const double along = dot(target - pose, t);
    // 沿墙偏差已经在容差内（车正对 S）时，方向对结果无影响，取切向正方向即可；
    // 此时 vx 也会被 alongRemaining 算成接近 0，不会真的乱走。
    if (std::abs(along) < 1e-9) return t;
    return along > 0.0 ? t : Vec2{-t.x, -t.y};
}

// 激光命中点在 map 系的坐标。
//   lidar_origin_map : **雷达自身**原点在 map 系的坐标（不是 base_link！）
//                      雷达通常装在 base_link 前方约 0.16m，若传 base_link 位姿，
//                      命中点会整体偏移这么多，导致"纸不在墙上"的误判。
//   lidar_yaw_map    : 雷达自身坐标系在 map 系的 yaw（含车体 yaw + 安装 yaw）
//   d                : 沿雷达 0° 方向的测距
//   lidar_yaw_offset : 安装标定量；雷达 0° 线与 base_link +x 的夹角
inline Vec2 laserPointMap(const Vec2& lidar_origin_map, double lidar_yaw_map,
                          double d, double lidar_yaw_offset) {
    const double a = lidar_yaw_map + lidar_yaw_offset;
    return {lidar_origin_map.x + d * std::cos(a), lidar_origin_map.y + d * std::sin(a)};
}

// 由车体位姿换算雷达原点与朝向：雷达装在 base_link 坐标系下的 (lx, ly)、
// 安装偏角 mount_yaw。这样调用方只需传 map->base_link + 静态安装参数。
inline Vec2 lidarOriginFromBase(const Vec2& base_map, double base_yaw,
                                double lx, double ly) {
    const double c = std::cos(base_yaw), s = std::sin(base_yaw);
    return {base_map.x + lx * c - ly * s, base_map.y + lx * s + ly * c};
}
inline double lidarYawFromBase(double base_yaw, double mount_yaw) {
    return base_yaw + mount_yaw;
}

// 停车点 S = 蓝纸下方墙点 P 沿法线向外 D_stop。
inline Vec2 parkingPoint(const WallLine& wall, const Vec2& paper) {
    return paper + wall.normal * wall.d_stop;
}

// 激光点是否落在已存墙线上（用于拒绝"纸其实不在墙上"的误检）。
inline bool onWallLine(const WallLine& wall, const Vec2& point, double tolerance) {
    return std::abs(wallDistance(wall, point)) <= tolerance;
}

// 沿 dir 方向到 target 的剩余距离（target 在前进方向为正）。
inline double alongRemaining(const Vec2& pose, const Vec2& target, const Vec2& dir) {
    return dot(target - pose, dir);
}

// 把向量投影成 (沿墙, 离墙) 坐标，便于诊断输出。
inline void projectAlongWall(const WallLine& wall, const Vec2& delta, double* along, double* lateral) {
    if (along) *along = dot(delta, wallTangent(wall));
    if (lateral) *lateral = dot(delta, wall.normal);
}

struct WallParkConfig {
    // ---- 判据 ----
    double along_tol = 0.04;    // 沿墙剩余距离容差
    double d_tol = 0.05;        // 离墙距离容差
    double yaw_tol = 0.07;      // 与墙平行度容差（约 4°）
    int settle_frames = 5;      // 全部进容差后需连续满足的帧数
    // ---- 速度 ----
    double max_vx = 0.35;       // 沿墙前进速度上限
    double max_vy = 0.22;       // 横向（贴墙）修正上限
    double max_wz = 0.55;       // 转正角速度上限
    double kp_along = 1.20;
    double kp_lateral = 1.00;
    double kp_yaw = 1.40;
    double near_speed = 0.05;   // 接近目标点时的爬行速度下限
    double near_distance = 0.10;
};

struct WallParkOutput {
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    bool settled = false;       // 三个误差全部进容差（调用方仍需计帧）
};

// 沿墙直行控制律。
// 前提：车头已与 dir 平行（由 TURN_PARALLEL 阶段保证）。
//   vx 消沿墙剩余距离；vy 消离墙误差；yaw 不平行时先只转不走。
inline WallParkOutput alongWallCommand(const WallLine& wall, const Vec2& pose, double yaw,
                                       const Vec2& target, const Vec2& dir,
                                       const WallParkConfig& config) {
    WallParkOutput out;
    if (!wall.valid || norm(dir) < 1e-9) return out;

    const double remaining = alongRemaining(pose, target, dir);
    const double d_err = wallDistance(wall, pose) - wall.d_stop;
    const double yaw_err = wrapAngle(yawOf(dir) - yaw);

    const bool along_ok = std::abs(remaining) <= config.along_tol;
    const bool d_ok = std::abs(d_err) <= config.d_tol;
    const bool yaw_ok = std::abs(yaw_err) <= config.yaw_tol;
    if (along_ok && d_ok && yaw_ok) {
        out.settled = true;
        return out;
    }

    // 平行度优先：不平行就先只转不走，避免边走边修导致航向漂移。
    if (!yaw_ok) {
        out.wz = std::max(-config.max_wz, std::min(config.max_wz, config.kp_yaw * yaw_err));
        return out;
    }

    // 接近目标点时限速，避免冲过停车点。
    double speed_limit = config.max_vx;
    if (std::abs(remaining) < config.near_distance)
        speed_limit = std::min(config.max_vx, config.near_speed);
    out.vx = std::max(-speed_limit, std::min(speed_limit, config.kp_along * remaining));

    // vy 符号推导（容易搞错，这里写清楚）：
    //   车身 +x = 前进方向 dir；ROS 右手系所以车身 +y = 左转 90°(dir) = leftOf(dir)。
    //   例如车头朝世界 +y 时，车身 +y 指向世界 -x。
    //   每单位 vy 造成的离墙距离变化率：d_per_vy = dot(leftOf(dir), normal)。
    //   沿墙行进时 dir = ±wallTangent = ±leftOf(normal)，故 |d_per_vy| = 1
    //   （+1 表示 vy>0 远离墙，-1 表示 vy>0 靠向墙）。
    // 目标是 d_err -> 0，一次近似下 d_err' = d_err + vy * d_per_vy，
    // 因此 vy = -kp * d_err / d_per_vy。
    // 用除法而不是乘法：d_per_vy 的正负已含"哪一侧"的信息，
    // 除以它就把控制方向转到了正确的车体系上，不必再额外判断符号。
    const double d_per_vy = dot(leftOf(dir), wall.normal);
    // |d_per_vy| 接近 0 说明 dir 与墙面近乎平行但不完全（几何退化），
    // 此时不强行横移，交给 yaw 阶段先转正。
    double vy_cmd = 0.0;
    if (std::abs(d_per_vy) > 0.25) vy_cmd = -config.kp_lateral * d_err / d_per_vy;
    out.vy = std::max(-config.max_vy, std::min(config.max_vy, vy_cmd));
    return out;
}

}  // namespace vision_control
