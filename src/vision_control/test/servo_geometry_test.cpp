#include <gtest/gtest.h>
#include <vision_control/servo_geometry.h>
using namespace vision_control;

static std::vector<Point2> wallPoints(double distance, double yaw, bool noise = false) {
    std::vector<Point2> points;
    for (int i = -20; i <= 20; ++i) {
        double along = i * 0.02;
        double d = distance + (noise ? 0.003 * std::sin(i * 1.7) : 0.0);
        points.push_back({d * std::cos(yaw) - along * std::sin(yaw),
                          d * std::sin(yaw) + along * std::cos(yaw)});
    }
    return points;
}

TEST(WallGeometry, SignedDistanceYawAndNoise) {
    WallConfig config;
    for (double yaw : {-0.35, 0.0, 0.35}) {
        Wall wall = fitWall(wallPoints(0.60, yaw, true), config);
        ASSERT_TRUE(wall.valid);
        EXPECT_NEAR(0.60, wall.distance, 0.005);
        EXPECT_NEAR(yaw, wall.yaw, 0.01);
        EXPECT_LT(wall.rmse, 0.005);
    }
}

TEST(WallGeometry, RejectsTooShortAndAmbiguousGeometry) {
    WallConfig config;
    EXPECT_FALSE(fitWall({{0.3, -0.02}, {0.3, 0.02}}, config).valid);
    std::vector<Point2> corner;
    for (int i = 0; i < 20; ++i) {
        corner.push_back({0.5, -0.8 + i * 0.02});
        corner.push_back({0.2 + i * 0.025, 0.2});
    }
    EXPECT_FALSE(fitWall(corner, config).valid);
    auto points = wallPoints(0.5, 0.0);
    for (int i = 0; i < 10; ++i) points.push_back({0.15 + i * 0.02, 0.4 + i * 0.015});
    auto wall = fitWall(points, config);
    ASSERT_TRUE(wall.valid);
    EXPECT_NEAR(wall.distance, 0.5, 0.002);
}

// 墙面可信时 vx/vy/wz 可以**同时**下发（2026-11-27 语义变更）。
// 旧实现是"一次只动一个轴"（!facing 只 wz、!centered 只 vy、否则只 vx），
// 每段都要等上一段收敛，整体明显偏慢 —— 表现为"视觉接管后走得慢、
// 一段一段地动"。现在改用两个独立测量（wall.yaw 控朝向、
// center_error 控横向），不存在同源耦合，可以并行。
TEST(ServoControl, WallBranchCombinesAxesSmoothly) {
    ServoConfig config;
    config.max_vx = 1.10;
    config.accel_x = 1.20;
    ServoController servo(config);
    // 墙面偏 0.2rad（超过 yaw_tolerance），同时目标偏左（center_error=+0.1）。
    auto wall = fitWall(wallPoints(0.9, 0.2), WallConfig());
    ASSERT_TRUE(wall.valid);
    servo.step(0.0, false, false, 0.5, 0.1, 0, true, wall);
    const auto out = servo.step(0.2, true, true, 0.4, 0.1, 1, true, wall);
    EXPECT_GT(out.wz, 0.0) << "需要用 wz 修正朝向";
    EXPECT_GT(out.vy, 0.0) << "需要用 vy 修正横向（与转向并行，不再等转完）";
    EXPECT_GT(out.vx, 0.0) << "朝向未完全对正时仍应保留前进分量，运动要连续";
}

// 已经在朝向容差内、但未居中时，仍应同时前进 + 横移。
TEST(ServoControl, WallBranchDrivesWhileCentering) {
    ServoConfig config;
    config.max_vx = 1.10;
    config.accel_x = 1.20;
    ServoController servo(config);
    auto wall = fitWall(wallPoints(0.9, 0.0), WallConfig());
    ASSERT_TRUE(wall.valid);
    servo.step(0.0, false, false, 0.5, 0.1, 0, true, wall);
    const auto out = servo.step(0.2, true, true, 0.4, 0.1, 1, true, wall);
    EXPECT_GT(out.vx, 0.0) << "距离误差大时应前进";
    EXPECT_GT(out.vy, 0.0) << "同时横移对中";
    EXPECT_NEAR(0.0, out.wz, 1e-9) << "朝向已在容差内，不需要转";
    EXPECT_LE(std::abs(out.vy), config.max_vy + 1e-9);
    EXPECT_LE(out.vx, config.max_vx + 1e-9);
}

TEST(ServoControl, SeparateYawLateralAndForwardWithRosSigns) {
    ServoConfig config;
    ServoController servo(config);
    auto wall = fitWall(wallPoints(0.6, 0.2), WallConfig());
    servo.step(0.0, false, false, 0.5, 0.1, 0, true, wall);
    auto output = servo.step(0.1, true, true, 0.4, 0.1, 1, true, wall);
    // 朝向偏 -> wz 修正方向为正（yaw>0 需左转）；vx 不再强制为 0。
    EXPECT_GT(output.wz, 0.0);
    EXPECT_GE(output.vx, 0.0);
    wall = fitWall(wallPoints(0.6, 0.0), WallConfig());
    output = servo.step(0.2, true, true, 0.4, 0.1, 2, true, wall);
    EXPECT_GT(output.vy, 0.0); EXPECT_EQ(output.wz, 0.0);
    output = servo.step(0.3, true, true, 0.6, 0.1, 3, true, wall);
    // 换方向可以先减速，但不能超过配置横移上限。
    EXPECT_LE(std::abs(output.vy), config.max_vy);
    output = servo.step(0.4, true, true, 0.5, 0.1, 4, true, wall);
    EXPECT_GT(output.vx, 0.0); EXPECT_EQ(output.vy, 0.0); EXPECT_EQ(output.wz, 0.0);
    auto close_wall = fitWall(wallPoints(0.26, 0.0), WallConfig());
    servo.stop("WAITING", 0.5);
    output = servo.step(0.6, true, true, 0.5, 0.8, 5, true, close_wall);
    // 2026-11-27 语义变更：0.26 相对 standoff(0.30) 只过冲 4cm，
    // 落在 reverse_deadband(0.05) 内 -> 直接判到位、停车，不再后退。
    // （旧行为是后退，导致停车阶段来回蹭；用户要求消除。）
    EXPECT_NEAR(0.0, output.vx, 1e-9) << "小过冲应直接认到位，不后退";
    EXPECT_TRUE(output.state == "ALIGNED" || output.state == "REACHED");
}

// 过冲超过 reverse_deadband 时仍必须后退（不能把"冲过头 10cm"也认成到位）。
TEST(ServoControl, SignificantOvershootStillReverses) {
    ServoConfig config;
    config.reverse_deadband = 0.05;
    ServoController servo(config);
    // standoff=0.30，墙距 0.18 -> 过冲 12cm > deadband 5cm。
    auto too_close = fitWall(wallPoints(0.18, 0.0), WallConfig());
    ASSERT_TRUE(too_close.valid);
    servo.step(0.0, true, true, 0.5, 0.8, 1, true, too_close);
    auto out = servo.step(0.2, true, true, 0.5, 0.8, 2, true, too_close);
    EXPECT_LT(out.vx, 0.0) << "显著过冲必须后退修正";
    EXPECT_GE(out.vx, -config.max_reverse);
}

// reverse_deadband=0 时应退回旧的对称行为（任何过冲都后退）。
TEST(ServoControl, ZeroDeadbandRestoresSymmetricTolerance) {
    ServoConfig config;
    config.reverse_deadband = 0.0;
    ServoController servo(config);
    auto close_wall = fitWall(wallPoints(0.26, 0.0), WallConfig());
    ASSERT_TRUE(close_wall.valid);
    servo.step(0.0, true, true, 0.5, 0.8, 1, true, close_wall);
    auto out = servo.step(0.2, true, true, 0.5, 0.8, 2, true, close_wall);
    EXPECT_LT(out.vx, 0.0) << "deadband=0 时过冲仍应后退（旧行为）";
}

TEST(ServoControl, RequiresStableGeometryAndNewImageFrames) {
    ServoConfig config;
    ServoController servo(config);
    auto wall = fitWall(wallPoints(config.standoff, 0.0), WallConfig());
    ASSERT_TRUE(wall.valid);
    auto output = servo.step(0.0, true, true, 0.5, 0.9, 1, true, wall);
    EXPECT_EQ("ALIGNED", output.state);
    output = servo.step(1.0, true, true, 0.5, 0.9, 1, true, wall);
    EXPECT_NE("REACHED", output.state);  // 同一张图不能凑稳态帧数。
    for (unsigned long frame = 2; frame <= 5; ++frame)
        output = servo.step(1.0 + frame * 0.1, true, true, 0.5, 0.05, frame, true, wall);
    EXPECT_EQ("REACHED", output.state);  // 小面积也能由可信墙距完成。
    EXPECT_EQ(0.0, output.vx);
    output = servo.step(2.0, true, false, 0.5, 0.9, 5, true, wall);
    EXPECT_EQ("LOST", output.state);
    EXPECT_EQ(0.0, output.vx); EXPECT_EQ(0.0, output.vy); EXPECT_EQ(0.0, output.wz);
    output = servo.step(2.1, true, true, 0.5, 0.9, 6, true, wall);
    EXPECT_EQ("ALIGNED", output.state);  // 丢失后重新累计。
    output = servo.step(3.5, true, true, 0.2, 0.9, 7, true, wall);
    EXPECT_NE("REACHED", output.state);  // 大面积但偏心不能完成。
}

TEST(ServoControl, MissingGeometryAndStaleScanStopImmediately) {
    ServoConfig config;
    ServoController servo(config);
    auto wall = fitWall(wallPoints(0.8, 0.0), WallConfig());
    auto output = servo.step(0.0, false, false, 0.5, 0.1, 0, false, wall);
    EXPECT_EQ("WAITING", output.state); EXPECT_EQ(0.0, output.vx);
    servo.step(0.1, true, true, 0.5, 0.1, 1, true, wall);
    output = servo.step(0.2, true, true, 0.5, 0.1, 2, true, wall);
    ASSERT_GT(output.vx, 0.0);
    output = servo.step(0.21, true, true, 0.5, 0.1, 3, false, wall);
    EXPECT_EQ("FAULT", output.state); EXPECT_EQ(0.0, output.vx);
    output = servo.step(0.3, true, true, 0.5, 0.9, 4, true, Wall());
    EXPECT_EQ("FAULT", output.state); EXPECT_EQ(0.0, output.vx);
    config.allow_area_fallback = true;
    ServoController fallback(config);
    for (unsigned long i = 1; i < 30; ++i)
        output = fallback.step(i * 0.1, true, true, 0.5, 0.9, i, true, Wall());
    // 2026-11-25 行为变更：面积 fallback 现在会宣告 REACHED。
    // 原先它永不到达，导致"墙不可信"时车一直顶到纸跟前靠超时收场。
    // 语义：面积 >= target_area 且居中，稳定 stable_time/stable_frames 后到位。
    EXPECT_EQ("REACHED", output.state);
    EXPECT_EQ(0.0, output.vx) << "到达后必须停车，不能继续往前顶";
}

// 面积 fallback：尚未达到目标面积时必须继续前进（不能提前宣告到达）。
// 显式关闭 approach/perp_align：生产配置已停用，这里验证的就是纯面积 fallback。
TEST(ServoControl, AreaFallbackDrivesUntilAreaReached) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    ServoController servo(config);
    // 面积 0.05 远小于 target_area(0.30)，墙面不可信。
    // 首帧 dt=0（last_time_ 未初始化）时加速度限幅必然给出 0，故先吃掉这一帧。
    servo.step(0.0, true, true, 0.5, 0.05, 1, true, Wall());
    auto output = servo.step(0.1, true, true, 0.5, 0.05, 2, true, Wall());
    EXPECT_EQ("TRACKING", output.state);
    EXPECT_GT(output.vx, 0.0) << "面积不足时应继续接近";
    // 稳定多帧后仍不应宣告到达。
    for (unsigned long i = 3; i < 20; ++i)
        output = servo.step(i * 0.1, true, true, 0.5, 0.05, i, true, Wall());
    EXPECT_NE("REACHED", output.state);
    EXPECT_GT(output.vx, 0.0);
}

// 面积 fallback：面积达标但未居中时不应宣告到达（先对中）。
// 2026-11-29：用**小偏移**（0.08 < area_turn_threshold 0.20）验证横移路径。
TEST(ServoControl, AreaFallbackRequiresCentering) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    ServoController servo(config);
    // 面积已达标(0.9)但目标略偏离中心（target.x=0.58 -> center_error=-0.08）。
    ServoOutput output;
    for (unsigned long i = 1; i < 20; ++i)
        output = servo.step(i * 0.1, true, true, 0.58, 0.9, i, true, Wall());
    EXPECT_NE("REACHED", output.state) << "未居中不能宣告到达";
    EXPECT_NE(0.0, output.vy) << "小偏移应横移微调";
}

// 2026-11-29 核心策略：**瞮准矢量**平移（速度矢量指向目标）。
// 2026-12-05 P61 在此基础上新增：一阶段**同时用 wz 把车头转向目标**。
// 全向底盘可以复合速度，所以两者并行不冲突。
// 历史失败版本（仍是不能越过的红线）：
//   A 独立 PID 只给 vy -> 车直着往前开，方位角随距离缩短变大 -> 丢
//   B 偏移大就猛打 wz（无死区、无较小上限）-> 刚识别到就甩出视场
// 所以本用例除了验证"瞮准矢量方向正确"，还要钉住"wz 有界且方向正确"。
TEST(ServoControl, FarTargetAimsAndTurnsTowardTarget) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.aim_lateral_gain = 1.15;
    config.target_area = 0.20;
    config.max_vx = 1.10;
    config.max_vy = 1.25;      // P62：横移现在独立限幅，必须显式给出
    config.accel_x = 1.20;
    config.accel_y = 2.80;     // 横移斜坡要够快，否则 1.25s 内走不到 0.70
    ServoController servo(config);
    // 远处 (area=0.02 -> approach_ratio=0.1 < 0.75) 且纸在画面**左侧**：
    // target.x=0.15 -> center_error = 0.5-0.15 = +0.35（正值 = 目标偏左）。
    // 跑几帧到稳态（首段受加速度限幅，方向比还没建立）。
    for (unsigned long i = 1; i <= 25; ++i)
        servo.step(i * 0.05, true, true, 0.15, 0.02, i, true, Wall());
    const auto out = servo.step(26 * 0.05, true, true, 0.15, 0.02, 26, true, Wall());
    EXPECT_GT(out.vx, 0.0) << "应有前进分量";
    EXPECT_GT(out.vy, 0.0) << "纸在画面左侧 -> 需向左平移（车身 +y 向左）";
    // 2026-12-05 P62：横向量由 align_lateral_gain 直接给，不再靠矢量分解。
    // ce = 0.35 -> vy = clamp(2.0*0.35, ±max_vy) = 0.70。
    EXPECT_NEAR(0.35 * config.align_lateral_gain, out.vy, 1e-6)
        << "vy 应正比于像素偏移（P62：横移增益与前进速度解耦）";
    // 无墙面时 wz 退化为"朝纸转"：正 ce = 纸在左 -> 左转 -> wz > 0。
    EXPECT_GT(out.wz, 0.0) << "纸在左且无墙面基准 -> 车头应左转（wz>0）";
    EXPECT_LE(std::abs(out.wz), config.aim_yaw_max_wz + 1e-9)
        << "转向速率必须被 aim_yaw_max_wz 封顶（P31 的甩出视场教训）";
}

// 2026-12-05 P62 核心契约：有可信墙面时，转向目标是**墙面法向**（转正），
// 不是"朝纸"。仿真依据：朝纸转到达时 wall.yaw 仍等于初始横向偏角
// （16~25°），而 facing 要求 <= 5.7° -> 只能达标 2/6；
// 改成墙面法向转正 + 横移对中后 6/6 达标。
TEST(ServoControl, AimTurnUsesWallNormalWhenWallValid) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.target_area = 0.20;
    config.standoff = 0.45;
    config.wall_engage_ratio = 3.0;    // 远端：仍走面积分支（一阶段）
    config.align_lateral_gain = 0.0;   // 关掉横移，只看 wz 来源
    ServoController servo(config);
    Wall wall;
    wall.valid = true;
    wall.distance = 2.0;               // > standoff*3 -> 一阶段
    wall.yaw = 0.30;                   // 墙面法向偏左 17°，需左转
    Wall mirror = wall;
    mirror.yaw = -0.30;                // 法向偏右 -> 需右转
    for (unsigned long i = 1; i <= 25; ++i) {
        servo.step(i * 0.05, true, true, 0.15, 0.02, i, true, wall);
    }
    const auto left = servo.step(26 * 0.05, true, true, 0.15, 0.02, 26, true, wall);
    // 纸在左(ce=+0.35) 时 wz 为正；把墙面 yaw 取反后 wz 必须变号，
    // 证明 wz 跟的是 wall.yaw 而不是 center_error。
    ServoController servo2(config);
    for (unsigned long i = 1; i <= 25; ++i) {
        servo2.step(i * 0.05, true, true, 0.15, 0.02, i, true, mirror);
    }
    const auto right = servo2.step(26 * 0.05, true, true, 0.15, 0.02, 26, true, mirror);
    EXPECT_GT(left.wz, 0.0) << "wall.yaw>0 -> 需左转";
    EXPECT_LT(right.wz, 0.0) << "wall.yaw<0 -> 需右转（若跟 center_error 就不会变号）";
    EXPECT_NEAR(left.wz, -right.wz, 1e-6) << "对称性";
}

// 回归保护：aim_turn_enable=false 时必须完全回到旧行为（wz 恒为 0）。
// 现场若发现转向又引发丢目标，把这一项置 false 即可退回纯瞮准平移。
TEST(ServoControl, AimTurnCanBeDisabled) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.aim_turn_enable = false;
    config.target_area = 0.20;
    config.max_vx = 1.10;
    config.accel_x = 1.20;
    config.accel_y = 0.60;
    ServoController servo(config);
    for (unsigned long i = 1; i <= 25; ++i)
        servo.step(i * 0.05, true, true, 0.15, 0.02, i, true, Wall());
    const auto out = servo.step(26 * 0.05, true, true, 0.15, 0.02, 26, true, Wall());
    EXPECT_NEAR(0.0, out.wz, 1e-9) << "aim_turn_enable=false 必须完全不转";
    EXPECT_GT(out.vx, 0.0) << "平移仍应保留";
}

// 转向死区：目标几乎已在中心（|方位角| < deadband）时不得发 wz，
// 否则画面上质心噪声会持续微驱动转向，表现为"到了还在扭"。
TEST(ServoControl, AimTurnDeadbandSuppressesJitter) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.aim_turn_deadband = 0.06;     // rad
    config.target_area = 0.20;
    ServoController servo(config);
    // center_error = 0.02 -> aim_angle = atan(0.02*1.15) = 0.023 rad < 0.06
    for (unsigned long i = 1; i <= 25; ++i)
        servo.step(i * 0.05, true, true, 0.48, 0.02, i, true, Wall());
    const auto out = servo.step(26 * 0.05, true, true, 0.48, 0.02, 26, true, Wall());
    EXPECT_NEAR(0.0, out.wz, 1e-9) << "死区内不得转向";
}

// 瞄准矢量方向反向验证：纸在画面右侧 -> vy<0（向右平移）。
TEST(ServoControl, FarTargetAimingDirectionCorrect) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.target_area = 0.20;
    config.accel_x = 1.20;
    config.accel_y = 0.60;
    ServoController servo(config);
    // 纸在画面右侧：target.x=0.85 -> center_error=-0.35。
    for (unsigned long i = 1; i <= 25; ++i)
        servo.step(i * 0.05, true, true, 0.85, 0.02, i, true, Wall());
    const auto out = servo.step(26 * 0.05, true, true, 0.85, 0.02, 26, true, Wall());
    EXPECT_LT(out.vy, 0.0) << "纸在右侧 -> 车身 -y 方向（向右）平移";
    // 2026-12-05 P61：纸在右 -> 车头应右转（wz<0）。
    EXPECT_LT(out.wz, 0.0) << "纸在右 -> 车头应右转（wz<0）";
}

// 横移能力有限：偏移极大时 vy 被 max_vy 限制，且 vx 等比缩小，
// 保证"方向不变、只是整体变慢"，不会因为横移跟不上而跑偏。
TEST(ServoControl, FarTargetAimingRespectsLateralLimit) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.max_vy = 0.10;          // 刻意收紧，触发限幅
    config.max_vx = 1.10;
    config.target_area = 0.20;
    ServoController servo(config);
    // center_error = 0.5（目标在最边缘）-> k = 0.575 -> vy 远超 0.10。
    servo.step(0.0, true, true, 0.0, 0.02, 1, true, Wall());
    const auto out = servo.step(0.1, true, true, 0.0, 0.02, 2, true, Wall());
    EXPECT_LE(std::abs(out.vy), config.max_vy + 1e-9) << "vy 不得超限";
    EXPECT_GT(out.vx, 0.0) << "限幅后仍应保留前进分量（等比缩小，不是砍掉）";
}

// 末段（area 接近 target_area）才允许转向，用于把纸拉回画面中心，
// 否则"居中"永不成立、无法宣告 REACHED。
TEST(ServoControl, NearEndAllowsTurningToCenter) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.target_area = 0.20;
    config.area_align_start_ratio = 0.75;
    config.area_turn_threshold = 0.20;
    ServoController servo(config);
    // area=0.18 -> approach_ratio=0.9 >= 0.75 -> 进入末段；center_error=0.35。
    servo.step(0.0, true, true, 0.15, 0.18, 1, true, Wall());
    const auto out = servo.step(0.1, true, true, 0.15, 0.18, 2, true, Wall());
    EXPECT_GT(out.wz, 0.0) << "末段应允许转向把纸拉回中心";
}

// 2026-11-25 行为变更：面积不足时**前进与对中同时进行**，
// 不再"先对中再前进"。否则车会在原地横向磨蹭很久，中途目标一闪烁就丢失，
// 表现为"走一半又开始转圈"。
// 2026-11-29：远段用瞄准矢量，vx 与 vy 天然同时非零。
TEST(ServoControl, AreaFallbackDrivesAndCentersSimultaneously) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.target_area = 0.20;
    ServoController servo(config);
    servo.step(0.0, true, true, 0.42, 0.02, 1, true, Wall());   // 吃掉 dt=0 首帧
    const auto output = servo.step(0.1, true, true, 0.42, 0.02, 2, true, Wall());
    EXPECT_EQ("TRACKING", output.state);
    EXPECT_GT(output.vx, 0.0) << "必须前进";
    EXPECT_GT(output.vy, 0.0) << "偏心同时横移（合成指向目标的速度矢量）";
}

// 幅度上限：并行阶段的速度不能突破 max_vx / max_vy。
TEST(ServoControl, AreaFallbackRespectsSpeedLimits) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    ServoController servo(config);
    servo.step(0.0, true, true, 0.0, 0.0, 1, true, Wall());
    for (unsigned long i = 2; i < 40; ++i) {
        const auto out = servo.step(i * 0.05, true, true, 0.0, 0.0, i, true, Wall());
        EXPECT_LE(out.vx, config.max_vx + 1e-9);
        EXPECT_LE(std::abs(out.vy), config.max_vy + 1e-9);
    }
}

// 2026-11-25 实测踩过的 bug：墙面**可信但很远**（如 1.75m）时，
// 代码曾走"贴墙精调"路径。该路径假设车已接近到 standoff(0.45m)，
// 距离误差 1.3m 导致 at_distance 永不成立；且 yaw 稍偏就进入 !facing 分支，
// 只输出 wz、vx 恒为 0 —— 表现为"不往前开，只原地微动/平移"。
// 修复：墙距超过 3*standoff 时视为"还没到贴墙阶段"，退化为面积判定。
TEST(ServoControl, FarWallFallsBackToAreaApproach) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.max_vx = 0.55;          // 模拟 launch 配置
    config.accel_x = 0.60;
    ServoController servo(config);
    // 墙可信但 1.75m 远，yaw 略偏（0.07，小于宽松的 yaw_tolerance）。
    Wall far_wall;
    far_wall.valid = true;
    far_wall.distance = 1.75;
    far_wall.yaw = 0.07;
    far_wall.width = 0.9;
    far_wall.rmse = 0.005;
    far_wall.inliers = 92;
    ASSERT_GT(far_wall.distance, config.standoff * 3.0);
    servo.step(0.0, true, true, 0.5, 0.016, 1, true, far_wall);
    // 第一帧后必须开始前进（旧实现在这里 vx 恒为 0）。
    auto out = servo.step(0.1, true, true, 0.5, 0.016, 2, true, far_wall);
    EXPECT_GT(out.vx, 0.0) << "远墙时必须向纸开过去，不能只原地微动";
    // 加速若干帧后应达到接近 max_vx 的巡航速度。
    for (unsigned long i = 2; i <= 20; ++i)
        out = servo.step(i * 0.1, true, true, 0.5, 0.016, i + 1, true, far_wall);
    EXPECT_GT(out.vx, 0.5) << "远距离应全速接近，而不是卡在微调速度";
}

// 墙距已经在可及范围内时，仍应走"贴墙精调"路径（不能被新判据误伤）。
TEST(ServoControl, NearWallStillUsesWallDistance) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    ServoController servo(config);
    auto wall = fitWall(wallPoints(config.standoff * 1.5, 0.0), WallConfig());
    ASSERT_TRUE(wall.valid);
    ASSERT_LT(wall.distance, config.standoff * 3.0);
    // 面积很小但墙距可及：应前进接近墙面，而不是按面积乱冲。
    servo.step(0.0, true, true, 0.5, 0.016, 1, true, wall);
    auto out = servo.step(0.2, true, true, 0.5, 0.016, 2, true, wall);
    EXPECT_GT(out.vx, 0.0);
    EXPECT_LE(out.vx, config.max_vx + 1e-9);
}

// 雷达前方净空兜底：面积还没达标，但净空已到限时必须停止前进。
// 2026-11-26 实测：纯面积判定会因相机俯仰/纸的悬挂高度漂移，
// 出现过"已经停好却又前顶 5cm"，侧向时甚至撞墙角。
TEST(ServoControl, AreaFallbackStopsAtRadarClearance) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.area_stop_clearance = 0.30;
    ServoController servo(config);
    // 面积远未达标（0.02 << target_area），墙不可信。
    auto wall = Wall();
    // 净空充足时应当前进。
    servo.step(0.0, true, true, 0.5, 0.02, 1, true, wall, 1.20);
    auto far = servo.step(0.2, true, true, 0.5, 0.02, 2, true, wall, 1.20);
    EXPECT_GT(far.vx, 0.0) << "净空充足时应继续接近";
    // 净空到限（0.28 <= 0.30）时必须停止前进。
    ServoController near_servo(config);
    near_servo.step(0.0, true, true, 0.5, 0.02, 1, true, wall, 0.28);
    auto near = near_servo.step(0.2, true, true, 0.5, 0.02, 2, true, wall, 0.28);
    EXPECT_NEAR(0.0, near.vx, 1e-9) << "净空到限必须停住，宁可停远也不撞墙";
    // area_stop_clearance=0 表示关闭该项，此时净空不再限制前进。
    ServoConfig off = config;
    off.area_stop_clearance = 0.0;
    ServoController off_servo(off);
    off_servo.step(0.0, true, true, 0.5, 0.02, 1, true, wall, 0.28);
    auto disabled = off_servo.step(0.2, true, true, 0.5, 0.02, 2, true, wall, 0.28);
    EXPECT_GT(disabled.vx, 0.0) << "关闭兜底后净空不应影响前进";
}

// 净空降速带必须是**线性**过渡，不能硬切。
// 2026-11-27 实测：硬切（净空<=0.30 直接 0）时，0.55 m/s 的巡航速度根本刹不住
// （需 0.25m + 链路延迟），必然冲过头撞墙。改到 [0.30, 0.60] 线性降速后，
// 到 0.35m 时速度已降到约 0.17 m/s，余量充足。
TEST(ServoControl, AreaClearanceRampsLinearly) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.area_stop_clearance = 0.30;
    config.max_vx = 0.55;
    config.accel_x = 0.60;
    const Wall none;
    // 跑到匀速后，比较不同净空下的速度。
    auto speed_at = [&](double clear) {
        ServoController servo(config);
        servo.step(0.0, true, true, 0.5, 0.02, 1, true, none, clear);
        double v = 0.0;
        for (unsigned long i = 2; i <= 30; ++i)
            v = servo.step(i * 0.05, true, true, 0.5, 0.02, i, true, none, clear).vx;
        return v;
    };
    const double far = speed_at(1.20);    // 远超降速带 -> 全速
    const double mid = speed_at(0.45);    // 带中点 -> 约一半
    const double edge = speed_at(0.32);   // 接近停止线 -> 很低
    const double stop = speed_at(0.29);   // 低于停止线 -> 0
    EXPECT_GT(far, 0.5) << "远离时全速接近";
    EXPECT_GT(mid, 0.0) << "降速带内仍应前进";
    EXPECT_LT(mid, far) << "带中点应低于全速";
    EXPECT_GT(edge, 0.0);
    EXPECT_LT(edge, mid) << "越接近停止线越慢";
    EXPECT_NEAR(0.0, stop, 1e-9) << "低于停止线必须停";
}

TEST(ServoControl, AccelerationAndNearWallSpeedAreBounded) {
    ServoConfig config;
    ServoController servo(config);
    auto wall = fitWall(wallPoints(0.39, 0.0), WallConfig());
    servo.step(0.0, false, false, 0.5, 0.1, 0, true, wall);
    double previous = 0.0;
    for (unsigned long i = 1; i <= 20; ++i) {
        auto output = servo.step(i * 0.05, true, true, 0.5, 0.1, i, true, wall);
        EXPECT_LE(output.vx - previous, config.accel_x * 0.05 + 1e-9);
        EXPECT_LE(std::abs(output.vx), config.near_speed);
        previous = output.vx;
    }
}

// 远程接近档：目标是几米外的小面积目标、墙面不可信时应前进而不是 FAULT。
// APPROACH 已从生产配置停用（2026-11-25），这里显式开启以保留该路径的回归覆盖。
TEST(ServoControl, ApproachDrivesForwardWhenWallUnknown) {
    ServoConfig config;
    config.enable_approach = true;
    ServoController servo(config);
    Wall unknown;                      // 大角度侧视/前方无板，墙拟合必然失败
    ASSERT_FALSE(unknown.valid);
    // 首帧 dt=0（last_time_ 未初始化），加速度限幅必然给出 0，故从第二帧起检查。
    servo.step(0.0, true, true, 0.5, 0.004, 0, true, unknown);
    double previous = 0.0;
    bool reached_full_speed = false;
    for (unsigned long i = 1; i <= 20; ++i) {
        auto output = servo.step(i * 0.1, true, true, 0.5, 0.004, i, true, unknown);
        EXPECT_EQ("APPROACH", output.state);
        EXPECT_GE(output.vx, 0.0);
        EXPECT_LE(output.vx, config.approach_speed + 1e-9);
        EXPECT_LE(output.vx - previous, config.approach_accel * 0.1 + 1e-9);
        if (output.vx > config.approach_speed - 1e-6) reached_full_speed = true;
        previous = output.vx;
    }
    // 加速度足够大，2s 内应达到巡航速度（0.55 m/s），说明 3m 距离约 6s 可到。
    EXPECT_TRUE(reached_full_speed);
    EXPECT_NEAR(config.approach_speed, previous, 1e-6);
}

// 雷达净空不足时必须停止前进（否则会以 0.55 m/s 直冲墙面）。
TEST(ServoControl, ApproachRespectsFrontClearance) {
    ServoConfig config;
    config.enable_approach = true;
    ServoController servo(config);
    Wall unknown;
    const double below = config.approach_clear_stop * 0.5;   // 明显低于停车门限
    servo.step(0.0, true, true, 0.5, 0.004, 0, true, unknown, below);
    // 净空低于 approach_clear_stop -> 不允许前进。
    for (unsigned long i = 1; i <= 10; ++i) {
        auto output = servo.step(i * 0.1, true, true, 0.5, 0.004, i, true, unknown, below);
        EXPECT_EQ("APPROACH", output.state);
        EXPECT_NEAR(0.0, output.vx, 1e-9);
    }
    // 净空在 stop~slow 之间应线性降速，且严格低于全速。
    const double mid_clear = (config.approach_clear_stop + config.approach_clear_slow) * 0.5;
    ServoController mid(config);
    mid.step(0.0, true, true, 0.5, 0.004, 0, true, unknown, mid_clear);
    double vx_mid = 0.0;
    for (unsigned long i = 1; i <= 20; ++i)
        vx_mid = mid.step(i * 0.1, true, true, 0.5, 0.004, i, true, unknown, mid_clear).vx;
    EXPECT_GT(vx_mid, 0.0);
    EXPECT_LT(vx_mid, config.approach_speed);
    // 净空充足时不限制，可达到接近全速。
    ServoController clear(config);
    const double wide = config.approach_clear_slow + 2.0;
    clear.step(0.0, true, true, 0.5, 0.004, 0, true, unknown, wide);
    double vx = 0.0;
    for (unsigned long i = 1; i <= 20; ++i)
        vx = clear.step(i * 0.1, true, true, 0.5, 0.004, i, true, unknown, wide).vx;
    EXPECT_NEAR(config.approach_speed, vx, 1e-6);
}

// 墙面可信且已在停车区间时，即使面积偏小也必须走精细档并宣告 REACHED。
TEST(ServoControl, TrustedWallOverridesSmallArea) {
    ServoConfig config;
    ServoController servo(config);
    auto wall = fitWall(wallPoints(config.standoff, 0.0), WallConfig());
    ASSERT_TRUE(wall.valid);
    ServoOutput output;
    // stable_time 默认 0.8s、stable_frames 默认 5：需要跨过 0.8s 且至少 5 张新源图。
    for (unsigned long frame = 1; frame <= 6; ++frame)
        output = servo.step(frame * 0.2, true, true, 0.5, 0.01, frame, true, wall);
    EXPECT_EQ("REACHED", output.state);
    EXPECT_NEAR(0.0, output.vx, 1e-9);
}

// 斜向侵入：墙面法向偏角大时应先转正，且对准期间不前进。
// ALIGN_WALL 已从生产配置停用（2026-11-25），这里显式开启保留回归覆盖。
TEST(ServoControl, PerpAlignTurnsBeforeDriving) {
    ServoConfig config;
    config.enable_approach = true;
    config.enable_perp_align = true;
    ServoController servo(config);
    // 直接构造墙面结果：fitWall 会把大斜角的墙体算成"侧墙"而拒绝（正确行为），
    // 但 servo 只需 yaw 这个几何量，这里专注验证对齐逻辑本身。
    Wall skew;
    skew.valid = true;
    skew.distance = 1.5;
    skew.yaw = config.perp_align_enter_yaw + 0.20;  // 明确超过进入门限
    skew.width = 0.8;
    skew.inliers = 40;
    auto output = servo.step(0.0, true, true, 0.5, 0.004, 1, true, skew);
    EXPECT_EQ("ALIGN_WALL", output.state);
    // 首帧 dt=0（last_time_ 未初始化），加速度限幅必然给出 0，故再看第二帧。
    output = servo.step(0.1, true, true, 0.5, 0.004, 1, true, skew);
    EXPECT_EQ("ALIGN_WALL", output.state);
    // 对准期间只转不走，避免边转边走扫出更大区域。
    EXPECT_NEAR(0.0, output.vx, 1e-9);
    // wz 必须把 yaw 往 0 拉：yaw>0 需要正 wz（左转）。
    EXPECT_GT(output.wz * skew.yaw, 0.0);
}

// 转正后应恢复前进（闭环收敛，不会一直卡在 ALIGN_WALL）。
TEST(ServoControl, PerpAlignReleasesAfterYawCorrected) {
    ServoConfig config;
    config.enable_approach = true;
    config.enable_perp_align = true;
    ServoController servo(config);
    // 先大角度触发对准（直接构造墙面结果，理由同上）。
    Wall skew;
    skew.valid = true; skew.distance = 1.5;
    skew.yaw = config.perp_align_enter_yaw + 0.20;
    skew.width = 0.8; skew.inliers = 40;
    EXPECT_EQ("ALIGN_WALL", servo.step(0.0, true, true, 0.5, 0.004, 1, true, skew).state);
    // 车头转正后（yaw 小）应回到 APPROACH 并开始前进。
    Wall straight = skew;
    straight.yaw = 0.0;
    double vx = 0.0;
    for (unsigned long i = 1; i <= 20; ++i)
        vx = servo.step(i * 0.1, true, true, 0.5, 0.004, i + 1, true, straight).vx;
    EXPECT_GT(vx, 0.0);
}

// 净空门限必须严格小于 standoff，否则"净空足够"与"到位"矛盾，永远到不了。
// 这是 2026-11-23 实测踩到的真实 bug（stop=0.55 > standoff=0.45）。
TEST(ServoConfigInvariants, ClearStopBelowStandoff) {
    ServoConfig config;
    EXPECT_LT(config.approach_clear_stop, config.standoff)
        << "approach_clear_stop 必须 < standoff，否则车会停在离纸更远的地方";
    EXPECT_LT(config.perp_align_done_yaw, config.perp_align_enter_yaw);
    // 生产参数（vision.launch 的 standoff_distance=0.45）也要满足。
    config.standoff = 0.45;
    EXPECT_LT(config.approach_clear_stop, config.standoff);
}

// 横向增益距离自适应：越接近终点，同样的 center_error 输出越小的 vy。
// 2026-11-27 实测：车前进一段后开始左右小幅摇摆，蓝纸在画面里
// "完全不出现 -> 正常识别"反复 2~3 次。根因是横移速度不随距离变化，
// 接近后同样的像素偏差对应更小的实际横向距离，固定增益必然冲过头。
//
// 2026-11-29：自适应增益只在**末段**（area >= target_area*align_start_ratio）
// 生效；远段走"瞄准矢量"，vy 由 speed*k 决定、与自适应开关无关。
// 因此本用例的两个采样点都要落在末段范围内。
TEST(ServoControl, AdaptiveLateralGainShrinksWhenClose) {
    ServoConfig config;
    config.allow_area_fallback = true;
    config.enable_approach = false;
    config.enable_perp_align = false;
    config.enable_adaptive_lateral = true;
    config.adaptive_lateral_min_scale = 0.35;
    config.target_area = 0.20;
    config.area_align_start_ratio = 0.75;   // 末段起点 = 0.15
    config.center_tolerance = 0.06;
    const Wall none;
    // 小幅横向偏差（target.x=0.42 -> center_error=0.08，小于
    // area_turn_threshold 0.20 -> 走横移路径），比较两个**末段**采样点。
    auto vy_at_area = [&](double area) {
        ServoController servo(config);
        servo.step(0.0, true, true, 0.42, area, 1, true, none);
        double v = 0.0;
        for (unsigned long i = 2; i <= 12; ++i)
            v = servo.step(i * 0.05, true, true, 0.42, area, i, true, none).vy;
        return v;
    };
    const double early = vy_at_area(0.155);  // 刚进末段
    const double late = vy_at_area(0.195);   // 很接近终点
    EXPECT_GT(std::abs(early), 0.0) << "末段应有横向修正";
    EXPECT_GT(std::abs(late), 0.0)
        << "更近处仍需微调（增益降低但不是零，否则永远对不中）";
    EXPECT_LT(std::abs(late), std::abs(early))
        << "越近横移越柔和，避免冲过头形成摇摆";
    // 关闭自适应后两者应一致（退回固定增益）。
    ServoConfig fixed = config;
    fixed.enable_adaptive_lateral = false;
    auto vy_fixed = [&](double area) {
        ServoController servo(fixed);
        servo.step(0.0, true, true, 0.42, area, 1, true, none);
        double v = 0.0;
        for (unsigned long i = 2; i <= 12; ++i)
            v = servo.step(i * 0.05, true, true, 0.42, area, i, true, none).vy;
        return v;
    };
    EXPECT_NEAR(vy_fixed(0.155), vy_fixed(0.195), 1e-6)
        << "关闭自适应时横移不应随距离变化";
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}