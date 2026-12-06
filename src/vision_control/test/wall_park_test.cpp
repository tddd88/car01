// 沿墙停车几何的纯函数测试：不依赖 ROS，不依赖 /odom。
#include <gtest/gtest.h>
#include <vision_control/wall_park.h>

using namespace vision_control;

namespace {
// 造一面法线沿 +x 的墙（墙在 x=0，机器人在 x>0 侧）。切向 = +y。
WallLine wallAtX(double wall_x, double d_stop) {
    return makeWallLine({wall_x, 0.0}, {1.0, 0.0}, d_stop);
}
}  // namespace

TEST(WallLine, SignedDistanceIsPositiveOnRobotSide) {
    const WallLine wall = wallAtX(0.0, 0.45);
    ASSERT_TRUE(wall.valid);
    EXPECT_NEAR(1.20, wallDistance(wall, {1.20, 0.0}), 1e-9);
    EXPECT_NEAR(-0.30, wallDistance(wall, {-0.30, 0.0}), 1e-9);
    // 沿墙移动不改变离墙距离。
    EXPECT_NEAR(1.20, wallDistance(wall, {1.20, 7.5}), 1e-9);
}

TEST(WallLine, RejectsInvalidConstruction) {
    EXPECT_FALSE(makeWallLine({0, 0}, {0, 0}, 0.45).valid);      // 零法线
    EXPECT_FALSE(makeWallLine({0, 0}, {1, 0}, 0.0).valid);       // 停车距离为 0
    EXPECT_FALSE(makeWallLine({0, 0}, {1, 0}, -0.1).valid);      // 负停车距离
    const double nan = std::nan("");
    EXPECT_FALSE(makeWallLine({nan, 0}, {1, 0}, 0.45).valid);
    // 非单位法线会被归一化。
    const WallLine wall = makeWallLine({0, 0}, {3.0, 0.0}, 0.45);
    ASSERT_TRUE(wall.valid);
    EXPECT_NEAR(1.0, wall.normal.x, 1e-9);
}

TEST(WallLine, TangentIsLeftOfNormal) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const Vec2 t = wallTangent(wall);
    EXPECT_NEAR(0.0, t.x, 1e-9);
    EXPECT_NEAR(1.0, t.y, 1e-9);
}

TEST(WallLine, WallDirectionFollowsTargetSide) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const Vec2 from{1.0, 0.0};
    const Vec2 ahead{1.0, 2.0};
    const Vec2 behind{1.0, -2.0};
    EXPECT_NEAR(1.0, wallDirection(wall, from, ahead).y, 1e-9);
    EXPECT_NEAR(-1.0, wallDirection(wall, from, behind).y, 1e-9);
    // 重合时退回切向正方向，不产生 NaN。
    EXPECT_NEAR(1.0, wallDirection(wall, from, from).y, 1e-9);
}

// 核心解算：P 是蓝纸下方墙点，S = P + n * D_stop。
TEST(WallParkGeometry, ParkingPointIsDStopOutward) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const Vec2 paper{0.0, 1.30};          // 纸贴在 x=0 墙上
    const Vec2 stop = parkingPoint(wall, paper);
    EXPECT_NEAR(0.45, stop.x, 1e-9);
    EXPECT_NEAR(1.30, stop.y, 1e-9);
    // 停车点到纸的距离正好是 D_stop。
    EXPECT_NEAR(0.45, norm(stop - paper), 1e-9);
    // 停车点离墙距离就是 D_stop。
    EXPECT_NEAR(0.45, wallDistance(wall, stop), 1e-9);
}

TEST(WallParkGeometry, LaserPointRespectsMountOffset) {
    // 雷达在 map(0.45, 1.30)，朝 +y（yaw=pi/2），无安装偏角，测距 1.30。
    const Vec2 origin{0.45, 1.30};
    const Vec2 p = laserPointMap(origin, kPi / 2.0, 1.30, 0.0);
    EXPECT_NEAR(0.45, p.x, 1e-9);
    EXPECT_NEAR(2.60, p.y, 1e-9);
    // 安装偏角 +pi/2 会把命中点转到 -x 方向。
    const Vec2 q = laserPointMap(origin, 0.0, 1.0, kPi / 2.0);
    EXPECT_NEAR(0.45, q.x, 1e-9);
    EXPECT_NEAR(2.30, q.y, 1e-9);
}

TEST(WallParkGeometry, OnWallLineRejectsOffWallTarget) {
    const WallLine wall = wallAtX(0.0, 0.45);
    EXPECT_TRUE(onWallLine(wall, {0.0, 1.0}, 0.08));     // 正好在墙上
    EXPECT_TRUE(onWallLine(wall, {0.05, 1.0}, 0.08));    // 墙厚范围内
    EXPECT_FALSE(onWallLine(wall, {0.30, 1.0}, 0.08));   // 离墙 30cm：不是墙上的纸
}

TEST(WallParkGeometry, AlongRemainingUsesDirectionSign) {
    const Vec2 dir{0.0, 1.0};
    EXPECT_NEAR(2.0, alongRemaining({0.0, 0.0}, {0.0, 2.0}, dir), 1e-9);
    EXPECT_NEAR(-2.0, alongRemaining({0.0, 0.0}, {0.0, -2.0}, dir), 1e-9);
}

// 直行控制律：已平行、正对目标 -> 只前进，不横移、不转。
TEST(AlongWallCommand, DrivesForwardWhenAligned) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const WallParkConfig config;
    const Vec2 pose{0.45, 0.0};      // 已在正确离墙距离
    const Vec2 target{0.45, 2.0};
    const Vec2 dir{0.0, 1.0};
    const auto out = alongWallCommand(wall, pose, kPi / 2.0, target, dir, config);
    EXPECT_FALSE(out.settled);
    EXPECT_GT(out.vx, 0.0);
    EXPECT_NEAR(0.0, out.vy, 1e-9);
    EXPECT_NEAR(0.0, out.wz, 1e-9);
}

// 离墙误差应驱动 vy 收敛，且方向必须符合车体系约定。
// 注意符号：车头朝世界 +y 时，车身 +y = 左转90°(+y) = 世界 -x = 朝墙方向，
// 所以"远离墙"需要 vy < 0，"靠向墙"需要 vy > 0。
TEST(AlongWallCommand, CorrectsLateralTowardDStop) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const WallParkConfig config;
    const Vec2 target{0.45, 5.0};
    const Vec2 dir{0.0, 1.0};
    // 车贴得太近（x=0.30 < D_stop=0.45）：应远离墙 -> vy < 0。
    const auto too_close = alongWallCommand(wall, {0.30, 0.0}, kPi / 2.0, target, dir, config);
    EXPECT_LT(too_close.vy, 0.0) << "车身+y朝墙，远离墙需要 vy<0";
    // 车离得太远（x=0.70 > D_stop）：应靠向墙 -> vy > 0。
    const auto too_far = alongWallCommand(wall, {0.70, 0.0}, kPi / 2.0, target, dir, config);
    EXPECT_GT(too_far.vy, 0.0) << "车身+y朝墙，靠向墙需要 vy>0";
    // 两者都不应超过限幅。
    EXPECT_LE(std::abs(too_close.vy), config.max_vy + 1e-9);
    EXPECT_LE(std::abs(too_far.vy), config.max_vy + 1e-9);
    // 兜底断言：数值上确实在缩小误差（用一阶预测验算收敛方向）。
    // 车头朝 +y、vy 为车体横向速度 -> 世界速度约 (vy*cos(yaw+90°), vy*sin(yaw+90°))。
    const double heading = kPi / 2.0;
    const double d_per_vy = -std::sin(heading) * wall.normal.x + std::cos(heading) * wall.normal.y;
    const double predicted_close = -0.15 + too_close.vy * d_per_vy;
    EXPECT_LT(std::abs(predicted_close), 0.15) << "vy 必须让离墙误差变小";
    const double predicted_far = 0.25 + too_far.vy * d_per_vy;
    EXPECT_LT(std::abs(predicted_far), 0.25) << "vy 必须让离墙误差变小";
}

// 航向不平行时先只转不走，避免边走边修。
TEST(AlongWallCommand, TurnsBeforeDriving) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const WallParkConfig config;
    const Vec2 target{0.45, 5.0};
    const Vec2 dir{0.0, 1.0};
    // 车头偏 30°（远超 yaw_tol=0.07）。
    const auto out = alongWallCommand(wall, {0.45, 0.0}, kPi / 2.0 + 0.52, target, dir, config);
    EXPECT_NEAR(0.0, out.vx, 1e-9);
    EXPECT_NEAR(0.0, out.vy, 1e-9);
    EXPECT_LT(out.wz, 0.0) << "yaw 偏大需要负 wz 转回来";
    EXPECT_FALSE(out.settled);
}

// 三个误差全部进容差才算 settled，且输出全零。
TEST(AlongWallCommand, SettlesOnlyWhenAllErrorsWithinTolerance) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const WallParkConfig config;
    const Vec2 target{0.45, 2.0};
    const Vec2 dir{0.0, 1.0};
    const auto ok = alongWallCommand(wall, target, kPi / 2.0, target, dir, config);
    EXPECT_TRUE(ok.settled);
    EXPECT_NEAR(0.0, ok.vx, 1e-9);
    EXPECT_NEAR(0.0, ok.vy, 1e-9);
    EXPECT_NEAR(0.0, ok.wz, 1e-9);
    // 沿墙差 10cm：不算 settle。
    const auto off_along = alongWallCommand(wall, {0.45, 1.90}, kPi / 2.0, target, dir, config);
    EXPECT_FALSE(off_along.settled);
    // 离墙差 10cm：不算 settle。
    const auto off_d = alongWallCommand(wall, {0.55, 2.0}, kPi / 2.0, target, dir, config);
    EXPECT_FALSE(off_d.settled);
    // yaw 差 10°：不算 settle。
    const auto off_yaw = alongWallCommand(wall, target, kPi / 2.0 + 0.17, target, dir, config);
    EXPECT_FALSE(off_yaw.settled);
}

// 接近停车点时应减速，不能以巡航速度冲过去。
TEST(AlongWallCommand, SlowsNearTarget) {
    const WallLine wall = wallAtX(0.0, 0.45);
    const WallParkConfig config;
    const Vec2 target{0.45, 2.0};
    const Vec2 dir{0.0, 1.0};
    const auto far = alongWallCommand(wall, {0.45, 0.0}, kPi / 2.0, target, dir, config);
    const auto near = alongWallCommand(wall, {0.45, 1.96}, kPi / 2.0, target, dir, config);
    EXPECT_GT(far.vx, near.vx);
    EXPECT_LE(near.vx, config.near_speed + 1e-9);
    EXPECT_LE(far.vx, config.max_vx + 1e-9);
}

TEST(WallParkAngles, WrapAngleHandlesBoundary) {
    EXPECT_NEAR(0.0, wrapAngle(0.0), 1e-12);
    EXPECT_NEAR(kPi, wrapAngle(kPi), 1e-12);
    EXPECT_NEAR(-kPi + 0.1, wrapAngle(kPi + 0.1), 1e-9);
    EXPECT_NEAR(kPi - 0.1, wrapAngle(-kPi - 0.1), 1e-9);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
