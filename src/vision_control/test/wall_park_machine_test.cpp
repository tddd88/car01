// 沿墙停车阶段机测试：不依赖 ROS，全部在 map 系解算。
#include <gtest/gtest.h>
#include <vision_control/wall_park_machine.h>

using namespace vision_control;

namespace {
// 墙：x=0 平面，法线 +x，机器人侧在 x>0。切向 +y。
WallLine mapWall(double d_stop = 0.45) {
    return makeWallLine({0.0, 0.0}, {1.0, 0.0}, d_stop);
}

WallParkParams params() {
    WallParkParams p;
    p.lock_frames = 3;
    p.center_stable_frames = 3;
    p.lidar_median_frames = 3;
    return p;
}

// 走到 VERIFY_TARGET（锁墙 + 对中完成）。
void gotoVerify(WallParkMachine& m) {
    for (int i = 0; i < 3; ++i) m.observeWall(true, mapWall());
    ASSERT_EQ(WallParkPhase::WAIT_TARGET, m.phase());
    m.observeTarget(true, 0.0);
    ASSERT_EQ(WallParkPhase::CENTER_TARGET, m.phase());
    for (int i = 0; i < 3; ++i) m.observeTarget(true, 0.0);
    ASSERT_EQ(WallParkPhase::VERIFY_TARGET, m.phase());
}

// 车在 robot_pos 朝 yaw，纸固定在 wall 上的 paper 点。
// 激光沿车头方向测距，所以 d 与 yaw 必须由"车 -> 纸"的视线决定。
struct Sight {
    double d;
    double yaw;
};
Sight sightTo(const Vec2& robot, const Vec2& paper) {
    const Vec2 los = paper - robot;
    return {norm(los), yawOf(los)};
}
}  // namespace

// 完整正向流程：锁墙 -> 对中 -> 激光验证 -> 转平行 -> 沿墙直行 -> DONE。
TEST(WallParkMachine, FullFlowReachesParkingPoint) {
    WallParkMachine m(params());
    EXPECT_EQ(WallParkPhase::WAIT_WALL, m.phase());

    // B 点：连续 lock_frames 次可信墙才锁定（单帧不算）。
    m.observeWall(true, mapWall());
    m.observeWall(true, mapWall());
    EXPECT_EQ(WallParkPhase::WAIT_WALL, m.phase());
    m.observeWall(true, mapWall());
    ASSERT_EQ(WallParkPhase::WAIT_TARGET, m.phase());
    ASSERT_TRUE(m.lockedWall().valid);

    // 找纸 + 对中（center_error 进容差并稳定 N 帧）。
    m.observeTarget(true, 0.20);
    ASSERT_EQ(WallParkPhase::CENTER_TARGET, m.phase());
    for (int i = 0; i < 3; ++i) m.observeTarget(true, 0.01);
    ASSERT_EQ(WallParkPhase::VERIFY_TARGET, m.phase());

    // 车在 (1.5, 0)，纸在墙上 (0, 1.3)；视线测距与朝向由此确定。
    const Vec2 robot{1.5, 0.0};
    const Vec2 paper{0.0, 1.30};
    const Sight s = sightTo(robot, paper);
    for (int i = 0; i < 3; ++i) m.observeLidar(true, s.d, robot, s.yaw, robot);
    ASSERT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
    // P 应精确落在墙上，S = P 沿法线外推 D_stop。
    EXPECT_NEAR(paper.x, m.paperPoint().x, 1e-6);
    EXPECT_NEAR(paper.y, m.paperPoint().y, 1e-6);
    EXPECT_NEAR(0.45, m.parkingTarget().x, 1e-6);
    EXPECT_NEAR(1.30, m.parkingTarget().y, 1e-6);
    // 车在 y=0、S 在 y=1.3，所以应朝 +y 走。
    EXPECT_NEAR(1.0, m.driveDirection().y, 1e-6);

    // 转平行：把车头转到 +y（dir 方向）。
    const double want_yaw = kPi / 2.0;
    Vec2 pose = robot;
    for (int i = 0; i < 200 && m.phase() == WallParkPhase::TURN_PARALLEL; ++i)
        m.observePose(pose, want_yaw);
    ASSERT_EQ(WallParkPhase::DRIVE_ALONG, m.phase());

    // 沿墙直行：用运动学积分 map 位姿（模拟定位输出）。
    for (int step = 0; step < 2000 && m.phase() != WallParkPhase::DONE; ++step) {
        WallParkOutput cmd;
        ASSERT_TRUE(m.command(pose, want_yaw, &cmd));
        pose.x += cmd.vx * std::cos(want_yaw) * 0.05 - cmd.vy * std::sin(want_yaw) * 0.05;
        pose.y += cmd.vx * std::sin(want_yaw) * 0.05 + cmd.vy * std::cos(want_yaw) * 0.05;
        m.observePose(pose, want_yaw);
    }
    ASSERT_EQ(WallParkPhase::DONE, m.phase());
    // 最终位置应贴近 S = (0.45, 1.30)。
    EXPECT_NEAR(0.45, pose.x, 0.08) << "离墙距离必须保持在 D_stop";
    EXPECT_NEAR(1.30, pose.y, 0.10) << "沿墙应停在纸下方";
    EXPECT_EQ(std::string("REACHED"), wallParkPhaseName(m.phase()));
}

// 以下三个测试针对"验证开启"的旧路径（wp_verify_on_wall=true）。
// 默认已关闭该路径（2026-11-25 实测它太易误判，见文件末尾的新测试）。
namespace {
WallParkParams verifyParams() {
    WallParkParams p = params();
    p.verify_on_wall = true;
    p.lidar_median_frames = 3;
    return p;
}
}  // namespace

// 验证开启时：命中点不在已存墙线上 -> 判误检。
TEST(WallParkMachine, VerifyRejectsTargetOffWallLine) {
    WallParkMachine m(verifyParams());
    gotoVerify(m);
    // 车朝 +x 测距 1.0，命中点 (2.5, 0)。墙线是 x=0 ->
    // 命中点离墙 2.5m，远超 on_wall_tolerance(0.12)，应判误检。
    const Vec2 robot{1.5, 0.0};
    for (int i = 0; i < 3; ++i) m.observeLidar(true, 1.0, robot, 0.0, robot);
    EXPECT_EQ(WallParkPhase::ABORT_LOST, m.phase());
    EXPECT_FALSE(m.lastRejectReason().empty());
}

// 验证开启时：激光长期无效 -> 交回重搜，而不是盲目前进。
TEST(WallParkMachine, VerifyAbortsWhenLidarUnavailable) {
    WallParkMachine m(verifyParams());
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    for (int i = 0; i < 3; ++i) m.observeLidar(false, 0.0, robot, 0.0, robot);
    EXPECT_EQ(WallParkPhase::ABORT_LOST, m.phase());
}

// 验证开启时：测距过近不采信（防止贴脸噪声）。
TEST(WallParkMachine, VerifyIgnoresOutOfRangeLidar) {
    WallParkMachine m(verifyParams());
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    for (int i = 0; i < 3; ++i) m.observeLidar(true, 0.05, robot, 0.0, robot);
    EXPECT_EQ(WallParkPhase::ABORT_LOST, m.phase()) << "过近应视为无效";
}

// 默认（验证关闭）：命中点即使远离已存墙线，也只测距直接进入转平行。
TEST(WallParkMachine, MeasureOnlyIgnoresWallLine) {
    WallParkMachine m(params());
    ASSERT_FALSE(params().verify_on_wall) << "默认必须关闭验证环节";
    gotoVerify(m);
    // 同样一个"不在墙上"的命中点，关闭验证时应直接采纳。
    const Vec2 robot{1.5, 0.0};
    m.observeLidar(true, 1.0, robot, 0.0, robot);
    EXPECT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
}

// 默认（验证关闭）：激光暂时无效不应 ABORT，只是等下一帧。
TEST(WallParkMachine, MeasureOnlyWaitsForValidLidar) {
    WallParkMachine m(params());
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    // 连续 50 帧无效也不得 ABORT。
    for (int i = 0; i < 50; ++i) m.observeLidar(false, 0.0, robot, 0.0, robot);
    EXPECT_EQ(WallParkPhase::VERIFY_TARGET, m.phase()) << "验证关闭时不得因缺激光 ABORT";
    // 随后一帧有效数据即应继续。
    const Vec2 paper{0.0, 1.30};
    const Sight s = sightTo(robot, paper);
    m.observeLidar(true, s.d, robot, s.yaw, robot);
    EXPECT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
}

// 默认（验证关闭）：单帧有效测距即可解算，不需要等多帧中位数。
TEST(WallParkMachine, MeasureOnlyNeedsSingleFrame) {
    WallParkMachine m(params());
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    const Vec2 paper{0.0, 1.30};
    const Sight s = sightTo(robot, paper);
    m.observeLidar(true, s.d, robot, s.yaw, robot);   // 只给一帧
    ASSERT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
    EXPECT_NEAR(0.45, wallDistance(m.lockedWall(), m.parkingTarget()), 1e-6);
}

// 墙没稳定就不要锁：中途失败必须重新计数。
TEST(WallParkMachine, RequiresConsecutiveWallFrames) {
    WallParkMachine m(params());
    m.observeWall(true, mapWall());
    m.observeWall(true, mapWall());
    m.observeWall(false, WallLine{});   // 中途丢失
    m.observeWall(true, mapWall());
    m.observeWall(true, mapWall());
    EXPECT_EQ(WallParkPhase::WAIT_WALL, m.phase()) << "必须连续 lock_frames 帧";
    m.observeWall(true, mapWall());
    EXPECT_EQ(WallParkPhase::WAIT_TARGET, m.phase());
}

// 对中期间丢目标 -> 回 WAIT_TARGET，不前进也不误判完成。
TEST(WallParkMachine, CenterPhaseReturnsToWaitOnTargetLoss) {
    WallParkMachine m(params());
    for (int i = 0; i < 3; ++i) m.observeWall(true, mapWall());
    m.observeTarget(true, 0.30);
    ASSERT_EQ(WallParkPhase::CENTER_TARGET, m.phase());
    m.observeTarget(false, 0.30);
    EXPECT_EQ(WallParkPhase::WAIT_TARGET, m.phase());
}

// 对中阶段只横移不前进（纸还没被激光验证，先别靠近）。
TEST(WallParkMachine, CenterPhaseMovesLateralOnly) {
    WallParkMachine m(params());
    for (int i = 0; i < 3; ++i) m.observeWall(true, mapWall());
    m.observeTarget(true, 0.15);
    WallParkOutput cmd;
    ASSERT_TRUE(m.command({0.45, 0.0}, kPi / 2.0, &cmd));
    EXPECT_NEAR(0.0, cmd.vx, 1e-9);
    EXPECT_NEAR(0.0, cmd.wz, 1e-9);
    EXPECT_GT(std::abs(cmd.vy), 0.0);
}

// 对中方向符号：必须与旧 ServoController 一致（vy = +sign*kp*center_error）。
// center_error = center_x - target_x：
//   目标偏左（center_error > 0）-> vy > 0（车体向左）才能把目标拉回画面中心。
// 2026-11-24 实测踩过：写成 -kp*center_error 时车会朝反方向平移，越修越偏。
TEST(WallParkMachine, CenterPhaseLateralSignMatchesLegacy) {
    WallParkMachine m(params());
    for (int i = 0; i < 3; ++i) m.observeWall(true, mapWall());
    // 目标偏左：center_error 为正。
    m.observeTarget(true, 0.15);
    WallParkOutput cmd;
    ASSERT_TRUE(m.command({0.45, 0.0}, kPi / 2.0, &cmd));
    EXPECT_GT(cmd.vy, 0.0) << "目标偏左(center_error>0) 时 vy 必须为正";

    // 目标偏右：center_error 为负 -> vy 必须为负。
    WallParkMachine m2(params());
    for (int i = 0; i < 3; ++i) m2.observeWall(true, mapWall());
    m2.observeTarget(true, -0.15);
    WallParkOutput cmd2;
    ASSERT_TRUE(m2.command({0.45, 0.0}, kPi / 2.0, &cmd2));
    EXPECT_LT(cmd2.vy, 0.0) << "目标偏右(center_error<0) 时 vy 必须为负";

    // 符号与旧逻辑共用同一参数：中心偏差乘以负号必须整体翻转。
    WallParkParams flipped = params();
    flipped.lateral_sign = -1.0;
    WallParkMachine m3(flipped);
    for (int i = 0; i < 3; ++i) m3.observeWall(true, mapWall());
    m3.observeTarget(true, 0.15);
    WallParkOutput cmd3;
    ASSERT_TRUE(m3.command({0.45, 0.0}, kPi / 2.0, &cmd3));
    EXPECT_LT(cmd3.vy, 0.0) << "lateral_sign=-1 时方向应整体翻转";
}

// 未锁墙时不输出任何速度（B 点只做拟合，不乱动）。
TEST(WallParkMachine, NoCommandBeforeWallLocked) {
    WallParkMachine m(params());
    WallParkOutput cmd;
    EXPECT_FALSE(m.command({0.0, 0.0}, 0.0, &cmd));
}

// S 点解算：纸在墙的任意位置都应得到"法线外 D_stop"的停车点。
TEST(WallParkMachine, ParkingPointIsAlwaysDStopFromWall) {
    WallParkMachine m(params());
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    const Vec2 paper{0.0, 2.75};
    const Sight s = sightTo(robot, paper);
    for (int i = 0; i < 3; ++i) m.observeLidar(true, s.d, robot, s.yaw, robot);
    ASSERT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
    const Vec2 stop = m.parkingTarget();
    EXPECT_NEAR(0.45, wallDistance(m.lockedWall(), stop), 1e-6) << "停车点离墙必须正好 D_stop";
    EXPECT_NEAR(0.45, norm(stop - m.paperPoint()), 1e-6) << "停车点到纸的距离应等于 D_stop";
}

// ABORT 后可复位重搜，且不丢失已锁的墙（B 点只拟合一次）。
TEST(WallParkMachine, ResetToSearchKeepsLockedWall) {
    WallParkMachine m(verifyParams());
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    for (int i = 0; i < 3; ++i) m.observeLidar(false, 0.0, robot, 0.0, robot);
    ASSERT_EQ(WallParkPhase::ABORT_LOST, m.phase());
    m.resetToSearch();
    EXPECT_EQ(WallParkPhase::WAIT_TARGET, m.phase());
    EXPECT_TRUE(m.lockedWall().valid) << "重搜不该丢掉 B 点锁好的墙";
    // 重新找到目标应能继续。
    m.observeTarget(true, 0.0);
    EXPECT_EQ(WallParkPhase::CENTER_TARGET, m.phase());
}

// ABORT_LOST 必须是可恢复的，不能是死锁终态。
// 视觉节点长期运行，如果卡在 LOST，即使目标重新出现、激光恢复有效，
// 车也永远不动。2026-11-24 实测踩过：识别到纸但车完全不动。
TEST(WallParkMachine, AbortRecoversAutomaticallyAfterCooldown) {
    WallParkParams p = verifyParams();
    p.abort_cooldown_frames = 2;
    WallParkMachine m(p);
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    for (int i = 0; i < 3; ++i) m.observeLidar(false, 0.0, robot, 0.0, robot);
    ASSERT_EQ(WallParkPhase::ABORT_LOST, m.phase());

    // 冷却期内保持 LOST，不立刻重试（避免高频空转）。
    m.observeTarget(true, 0.0);
    EXPECT_EQ(WallParkPhase::ABORT_LOST, m.phase()) << "冷却期内应保持 LOST";
    m.observeTarget(true, 0.0);
    EXPECT_EQ(WallParkPhase::ABORT_LOST, m.phase()) << "冷却期内应保持 LOST";

    // 冷却结束：即使这一帧目标不可见，也应退回 WAIT_TARGET 而不是死锁。
    m.observeTarget(false, 0.0);
    EXPECT_EQ(WallParkPhase::WAIT_TARGET, m.phase()) << "冷却后必须恢复，不能卡在 LOST";
    EXPECT_TRUE(m.lockedWall().valid) << "恢复时保留已锁的墙";

    // 目标重新出现 -> 回到对中。
    m.observeTarget(true, 0.05);
    EXPECT_EQ(WallParkPhase::CENTER_TARGET, m.phase());
}

// 冷却结束后目标仍在 -> 应能重新走完验证并到达停车点（端到端可恢复）。
TEST(WallParkMachine, RecoversAndCompletesAfterLidarTransient) {
    WallParkParams p = verifyParams();
    p.abort_cooldown_frames = 1;
    WallParkMachine m(p);
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    const Vec2 paper{0.0, 1.30};
    const Sight s = sightTo(robot, paper);

    // 先制造一次激光失效 -> ABORT。
    for (int i = 0; i < 3; ++i) m.observeLidar(false, 0.0, robot, 0.0, robot);
    ASSERT_EQ(WallParkPhase::ABORT_LOST, m.phase());
    // 推进冷却帧并复位：冷却期内的调用只递减计数，复位后仍是 WAIT_TARGET。
    for (int i = 0; i <= p.abort_cooldown_frames; ++i) m.observeTarget(true, 0.01);
    ASSERT_EQ(WallParkPhase::WAIT_TARGET, m.phase());
    // 下一帧目标仍在 -> 进入对中。
    m.observeTarget(true, 0.01);
    ASSERT_EQ(WallParkPhase::CENTER_TARGET, m.phase());
    // 对中稳定 N 帧后进入激光验证。
    for (int i = 0; i < 3; ++i) m.observeTarget(true, 0.01);
    ASSERT_EQ(WallParkPhase::VERIFY_TARGET, m.phase());
    // 激光恢复有效 -> 应能算出 S 并进入转平行。
    for (int i = 0; i < 3; ++i) m.observeLidar(true, s.d, robot, s.yaw, robot);
    EXPECT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
    EXPECT_NEAR(1.30, m.parkingTarget().y, 1e-6);
}

// 转平行阶段只转不走。
TEST(WallParkMachine, TurnParallelPhaseNeverDrives) {
    WallParkMachine m(params());
    gotoVerify(m);
    const Vec2 robot{1.5, 0.0};
    const Vec2 paper{0.0, 1.30};
    const Sight s = sightTo(robot, paper);
    for (int i = 0; i < 3; ++i) m.observeLidar(true, s.d, robot, s.yaw, robot);
    ASSERT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
    // 车头仍朝纸（yaw 约 2.43），与目标方向 +y(1.57) 相差约 0.86rad。
    WallParkOutput cmd;
    ASSERT_TRUE(m.command(robot, s.yaw, &cmd));
    EXPECT_NEAR(0.0, cmd.vx, 1e-9);
    EXPECT_NEAR(0.0, cmd.vy, 1e-9);
    EXPECT_NE(cmd.wz, 0.0);
    // 应当朝 +y 方向转（负 wz 减小 yaw）。
    EXPECT_LT(cmd.wz, 0.0);
}

// 车已经在 S 右侧（y 更大）时，应朝 -y 走回去。
TEST(WallParkMachine, DrivesBackWhenPastParkingPoint) {
    WallParkMachine m(params());
    gotoVerify(m);
    const Vec2 paper{0.0, 1.30};
    const Vec2 robot{1.5, 3.0};          // 沿墙已越过 S(1.30)
    const Sight s = sightTo(robot, paper);
    for (int i = 0; i < 3; ++i) m.observeLidar(true, s.d, robot, s.yaw, robot);
    ASSERT_EQ(WallParkPhase::TURN_PARALLEL, m.phase());
    EXPECT_NEAR(-1.0, m.driveDirection().y, 1e-6) << "应朝 -y 走回 S";
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
