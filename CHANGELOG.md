# 更新日志 (Changelog)

[2026-12-06 P63] 导航中视觉接管距离 1.5m -> 1.0m

    视觉接管门限以到预备点 B 的剩余距离为准（不是到终点墙的距离）。
    race_state_machine 只有在 dist_to_goal <= nav_takeover_max_dist 时才
    允许导航中途切到视觉；把 launch 参数及 C++ 默认值都改为 1.0m，
    让 TEB 多导航一段、等纸更大更稳定后再接管。
    停车条件、伺服状态机及速度参数均未改动。

[2026-12-05 P62] 一阶段改为"横移对中 + 车头转正"，二阶段不再需要横移

    用户要求：
        "现在不就是直接像阿克曼一样转过去，看到了直接转正开过去
         开到停车条件，没必要最后二阶段横移调整了吧"

    ═══════════ 先纠正一个几何误解（P61 就是错在这一点）═══════════

    `center_error` 是**纸相对车头的方位角**，不是横向偏移。
    两者在数学上不同：

        ce      = 纸在画面上的横向偏差 -> 换算成方位角 atan(ce*gain)
        横向偏移 = 距离 × tan(方位角)

    所以"转车头"和"横移"都能把 ce 压到 0，但**只有横移能真正消掉横向偏移**。
    朝纸转只是把"偏移"换成了"偏角"，偏移本身一寸没少。

    停车判据 `facing` 要求 |wall.yaw| <= 0.10 rad = 5.7°，而
    wall.yaw = 车头相对墙面法向的夹角 = atan(横向偏移 / 距离)。
    朝纸转到达时 wall.yaw 仍等于**初始横向偏角** —— 永远达不到 5.7°。

    ═══════════ 数值仿真（6 组现场典型初始位姿，含车头歪 ±10°）═══════════

    纸在 (0,0)，墙为平面 y=0；初值取 3m 外横向偏 0.74m
    （由实测 ce=0.184 反推）等 6 组。判据完全按代码：
    at_distance(clear-standoff<=0.12) & centered(|ce|<=0.28) & facing(|wall.yaw|<=0.10)

        方案                                        达标   最长耗时
        一阶段 转正+强横移，二阶段无横移            6/6   2.94s   <-- 本次采用
        一阶段 转正+强横移，二阶段保留横移(现状)    6/6   3.10s
        一阶段 **纯朝纸转向**、无横移（P61）        2/6     --    <-- 证伪
        一阶段 只转正、无横移                       0/6     --

    关键数字：P61 的"朝纸转"方案，进入二阶段时 yaw 已经是 16°~25°，
    二阶段要转 20° 回来；转回来后 ce 又超出 0.28 -> 永远不达标。

    ═══════════ 改动 ═══════════

    一阶段（面积分支 !final_align）两条**独立测量各控一个轴**：

        center_error -> vy   横移对中，真正消掉横向偏移
        wall.yaw     -> wz   把车头**转正**（垂直墙面），即用户说的"转正"

    这正是用户原话"看到了直接转正开过去"里"转正"二字的正确含义
    —— 不是"转向纸"，而是"把车头摆正"。

    具体三处：
      1) wz 来源：aim_angle -> `wall.valid ? wall.yaw : aim_angle`
         （墙面不可信时仍退化为朝纸转，至少有方向参考）
      2) vy 改为独立增益 `align_lateral_gain`（默认 2.00），
         不再靠瞄准矢量分解 vy/vx = tan(ce*gain)。
         原分解把增益绑在前进速度上：ce=0.57 时只有 0.2 m/s，对不过来。
      3) 固件预算改为**横移优先**：
             budget = max_planar_sum - 0.204*|wz|
             vy 先钳到 45% budget，vx = 剩余 budget
         不做等比缩小 —— 等比缩小会让两者都变慢且方向漂，
         而且固件会再悄悄缩一次（P33/P57 反复踩的坑）。

    二阶段**代码一行没改**：它的 vy 本来就写在 `if (!centered)` 里，
    只有 |ce| > center_tolerance 才发。一阶段把 ce 压到 0.1~0.2 之后，
    ce < 0.28 一直成立 -> 二阶段自然一帧都不发横移。

    ═══════════ 复核（与代码逐行一致的仿真）═══════════

        场景              结果  总耗时  二阶段入口ce  终点ce   二阶段横移帧数
        偏+0.74m          达标  2.94s    -0.14      -0.218       0
        偏-0.74m          达标  2.94s    +0.14      +0.218       0
        偏+0.40m          达标  1.74s    -0.15      -0.244       0
        偏+1.2m           达标  3.14s    -0.21      -0.277       1  <- 仅兜底1帧
        偏+0.74m 歪+10°   达标  2.98s    -0.17      -0.233       0
        偏-0.74m 歪-8°    达标  2.96s    +0.17      +0.234       0
        --> 6/6 达标，二阶段横移帧数≈0（"没必要"成立）

    ═══════════ 不变量（用户要求"停车判断条件什么别改"）═══════════

    centered / facing / at_distance / center_tolerance(0.28) /
    yaw_tolerance(0.10) / distance_tolerance(0.12) / reverse_deadband /
    stable_time(0.35) / stable_frames(2) / reached_stable_time(0.8)
    —— **全部未改动**，仍是 P58 的原值。

    单元测试契约更新（不是放宽断言，是把契约写清楚）：
        FarTargetAimsAndTurnsTowardTarget
            vy 断言从"vy/vx 比值"改为 vy = align_lateral_gain*ce
            （横移已与前进速度解耦）
        新增 AimTurnUsesWallNormalWhenWallValid
            把 wall.yaw 取反后 wz 必须变号 -> 证明 wz 跟的是 wall.yaw
            而不是 center_error（这是 P61 与 P62 的分水岭）

    结果：32 + 18 + 14 = **64 个用例全部 PASSED**。

    回退方法：
        git checkout src/vision_control/include/vision_control/servo_geometry.h \
                     src/vision_control/src/visual_servo_node.cpp \
                     src/vision_control/launch/vision.launch \
                     src/vision_control/test/servo_geometry_test.cpp
        或现场只调：align_lateral_gain 设 0（退回瞄准矢量）
                    aim_turn_enable 设 false（完全不转）

    上车判读：
        [vis] 日志一阶段应看到 cmd_vy 明显（对中）且 cmd_wz 把
        want_deg 往 0 收；进二阶段后 cmd_wz 应很小、cmd_vy 应为 0。
        若二阶段仍在横移，说明 align_lateral_gain 偏小或
        area 长时间不涨（目标太远/闪烁）。

[2026-12-05 P61] 视觉一阶段改成"边前进边把车头转向目标"（复合速度）

    ** 注意：本条的"转向目标"已被 P62 证伪并替换为"转向墙面法向（转正）"。
       P61 的朝纸转向会让到达时 wall.yaw = 初始横向偏角(16~25°)，
       远超 facing 的 5.7°，仿真只能达标 2/6。 **

    用户要求：
        "现在在视觉接管后直接让车头一边前进一边转向目标"

    ═══════════ 改动前的行为与其三个代价 ═══════════

    P31~P60 一直是一阶段**完全不发 wz**：车头保持进入视觉时的旧朝向，
    靠 vy 横移去对中（"瞄准矢量"策略）。三个代价：

      1) mecanum 横移靠 45° 滚子斜向滚动，侧向抓地力远低于纵向，
         同等占空比下实测只有前向的 60~70% —— 这就是"一阶段横向速度不够"
         反复出现、且怎么调 kp_y 都补不回来的物理原因。

      2) **车头一直是歪的**。到停车时 wall.yaw 仍然偏大 -> facing 判据
         (|wall.yaw| <= yaw_tolerance 0.10) 不成立 -> 二阶段必须补一次
         旋转。P60 查到的"停完又自己转 53°"虽然直接原因是 kp_x=1.60
         超调导致拟合失真，但"车头本来就没对准"是它的**土壤**。

      3) 相机是机身固定的。横移的几何性质是"方位角恒定"——
         纸会一直停在画面同一个位置（ce 不变），**永远不会走向中心**。
         检测全程在画面边缘（畸变 + 可能部分出框），容易闪断。
         这是 P31 注释里"纸稳定停在画面同一位置"的另一面，当时只看到优点。

    ═══════════ 现在的做法 ═══════════

    保留瞄准矢量做平移（趋近方向仍然正对纸，不会丢目标），
    **另外**用 wz 把车头朝目标方位角转过去。两者复合，全向底盘允许
    （用户："反正全向的底盘随便复合速度"）。

        aim_k     = clamp(ce * aim_lateral_gain, ±2)
        aim_angle = atan(aim_k)                       // rad，正 = 纸在左
        vx        = speed / sqrt(1+aim_k²)            // 照旧
        vy        = speed * aim_k / sqrt(1+aim_k²)    // 照旧
        wz        = clamp(aim_yaw_kp * (aim_angle ∓ deadband), ±aim_yaw_max_wz)

    关键性质（这是它比"模式切换"好的地方）：
        车头转过去 -> ce 自然变小 -> aim_k 变小 -> vy 自动收敛到 0
        -> 平滑过渡成"正对纸的纯前进"，**不存在模式切换跳变**。

    为什么不会再重现 P31 的"刚识别到就猛打方向，把纸甩出视场"：
        * 输入用**方位角** atan() 而不是像素偏差，大偏差时自然饱和
          （ce=0.5 -> 0.594 rad，而不是 0.5*gain 线性放大）；
        * 角速度上限 0.60 rad/s。0.2s 链路延迟内只转 6.9°，而半视场 30°——
          纸只会向**中心**移动，不可能出框；
        * 始终保留平移分量，车在靠近纸而不是原地打转；
        * 带 0.06 rad(3.4°) 死区，画面质心噪声不会持续微驱动 wz
          （否则"到位了还在扭"）。

    ═══════════ 固件预算同步修正（容易漏的地方）═══════════

    固件联合约束是  |vx| + |vy| + 204*|wz| <= 1649 mm/s
    P57 的 max_planar_sum 限幅**只算了 |vx|+|vy|**，没算转动。
    以前一阶段 wz≡0 所以没暴露；现在一阶段要转，必须补上：

        budget = max_planar_sum - 0.204*|wz|      // 0.204 m/s per rad/s
        if (budget > 1e-3 && |vx|+|vy| > budget) 等比缩小 vx/vy

    不补的后果：超预算被固件**悄悄等比缩放**，表现是"想转但转不动、
    速度也没达预期"，且软件侧所有日志都显示"我下发了"——
    这正是一路上反复踩的坑（P33/P57 都是这个原因）。

    参数（vision.launch）：
        aim_turn_enable:   true
        aim_yaw_kp:        1.20    // 时间常数 0.83s >> 链路延迟，不振荡
        aim_yaw_max_wz:    0.60
        aim_turn_deadband: 0.06    // rad = 3.4°，3m 外对应 18cm < 规则 36cm

    ═══════════ 预期收益 ═══════════

    * 约 2s 内把车头从最偏 30° 收敛到 3.4° 以内（τ=0.83s）
    * 纸从画面边缘移到中心 -> 检测更稳，闪断减少
    * vy 收敛后速度全部转为前向（抓地力比横移高 40% 以上）-> 一阶段更快
    * **进入墙面精调档时车头已经对着纸** -> wall.yaw 小 -> 二阶段的
      旋转量大幅减少 -> 从根上缓解"停完又自己转"
    * 停车判据未改：centered/facing/at_distance、stable_time(0.35)、
      stable_frames(2)、reached_stable_time(0.8) 全部保持 P58 原值

    ═══════════ 单元测试 ═══════════

    原有两条用例断言"远段绝不能转向"，与本次需求冲突，已按新契约改写
    （不是放宽断言，是把契约写清楚）：
        FarTargetUsesAimingVectorNoTurning
            -> FarTargetAimsAndTurnsTowardTarget
               新增：纸在左 -> wz>0；且 |wz| <= aim_yaw_max_wz
        FarTargetAimingDirectionCorrect
               新增：纸在右 -> wz<0
    新增两条回归保护：
        AimTurnCanBeDisabled          // enable=false 时 wz 必须严格为 0
        AimTurnDeadbandSuppressesJitter  // 死区内不发 wz

    结果：31 + 18 + 14 = **63 个用例全部 PASSED**。

    回退方法：
        git checkout src/vision_control/include/vision_control/servo_geometry.h \
                     src/vision_control/src/visual_servo_node.cpp \
                     src/vision_control/launch/vision.launch \
                     src/vision_control/test/servo_geometry_test.cpp
        或只把 vision.launch 的 aim_turn_enable 改成 false
        （等价于 P60 的纯瞄准平移行为，不用重编译）。

    上车验证：
        rosparam get /visual_servo/aim_turn_enable          -> true
        [vis] 日志里 cmd_wz 在一阶段应非零，且 want_deg 逐步下降；
        若 want_deg 卡住不降而 cmd_wz 已顶到 0.6，说明底盘转速跟不上，
        查 laser_safety 的 summary 行里 min_scale 是否 < 1。

[2026-12-05 P60] 回退 P59 视觉参数（停车后自转）+ 缩短二阶段改用一阶段覆盖

    用户反馈：
        "现在停到位置后又开始自己转了，停车判断条件什么别改（回退一下再改），
         就让最后视觉阶段一占比大一点二阶段少一点"

    ═══════════ 问题1：停车后自行旋转（efd94486 实测，根因唯一）═══════════

    停车段逐帧数据（standoff=0.45, yaw_tolerance=0.04, kp_yaw=0.8, max_wz=0.30）：
        t      area    clear  vx      vy      wz      state
        186.1  0.0140  0.73   0.000   0.000   0.000   LOST
        187.2  0.2352  0.38  -0.000   0.172   0.300   TRACKING
        188.2  0.3206  0.33  -0.000   0.000   0.300   TRACKING
        189.3  0.2902  0.28  -0.012   0.000   0.300   TRACKING
        190.3  0.1460  0.28  -0.021  -0.213   0.267   TRACKING
        191.3  0.1763  0.35  -0.000  -0.201   0.000   TRACKING
        192.3  0.4853  0.35   0.000   0.000   0.000   REACHED

    链条：
      1) clear 一路冲到 **0.28**，而 standoff=0.45 -> **超调 17cm**
         （P58 的 4d2f86dc 最低只到 0.37，超调 8cm）
      2) 太近时激光只看得到很小一段墙，拟合出 wall.yaw≈0.375 rad(21°)
      3) `facing = |wall.yaw| <= yaw_tolerance(0.04)` 永远不成立
      4) 墙面分支 -> wz = clamp(kp_yaw*wall.yaw, ±0.30) **顶死在 max_wz**
      5) 持续 3.1s * 0.30 rad/s ≈ **原地转了 53°**，直到拟合值偶然回落才 REACHED

    为什么是 P59 引入的：kp_x 1.10 -> 1.60 让最后 0.5m 的前进速度快 45%，
    撞得更深；而 near_speed 0.40 又把 `de < 0.05` 内的限速放松了。
    刹车曲线 brake_limit 只约束"期望速度"，约束不住"多冲的惯性距离"。

    ═══ 处理：按用户要求，停车判据一律不动，只回退我上一轮的改动 ═══
        kp_x:               1.60 -> 1.10
        near_speed:         0.40 -> 0.20
        stable_time:        0.20 -> 0.35     （停车判据，回退）
        reached_stable_time 0.45 -> 0.80     （停车判据，回退）
        kp_y / center_tolerance / yaw_tolerance / distance_tolerance /
        reverse_deadband / stable_frames 均未改动（保持 P58）。

    ═══════════ 问题2：一阶段占比大、二阶段占比小 ═══════════

    现场"二阶段"= 墙面精调档（vx = kp_x*距离误差，指数逼近，全程偏慢）。
    它的接管距离一直是**硬编码** `standoff * 3.0 = 1.35m`
    —— 也就是说离墙 1.35m 以内的全部末段都在慢速逼近。

    改法：把该比例做成参数 `wall_engage_ratio`（默认 3.0，行为不变），
    现场配 **2.2** -> 接管距离 1.35m -> **0.99m**。

        1.35m ~ 0.99m 这 0.36m 交回面积分支（一阶段）：
        该区间实测 area 仅 0.03~0.04，远低于降速起点 0.1125，
        所以是满速 1.25 m/s 的瞄准平移，不是慢速逼近。

    耗时核算（按 4d2f86dc 实测速度曲线）：
        一阶段 1.35->0.99m:  1.25 m/s                   -> 0.29s（原 0.57s）
        二阶段 0.99->0.45m:  ln(0.54/0.12)/1.10 = 1.37s -> （原 1.83s）
        合计节省约 **0.74s**

    安全性（这是不敢配更小的原因）：
        二阶段接管时 de=0.54 -> vx = min(1.10*0.54, brake_limit) = 0.594
        从 1.25 降到 0.59 需 0.22m，可用 0.54m -> 不会冲过头。
        比例若配到 1.5（0.675m），接管时仍在 1.25 m/s 附近且
        面积分支的雷达净空带(area_stop_clearance 0.35，上限 0.70)
        已经不起作用 -> 速度阶跃风险大，不建议低于 2.0。

    为什么不动 area_align_start_ratio：`approach_ratio` 被 clamp 到 [0,1]，
    实际 area(0.39~0.49) 是 target_area(0.15) 的 3 倍，该比例早已恒为 1.0，
    配 0.90 还是 1.0 都没有区别 —— 改它不会有任何效果。

    回退方法：
        git checkout src/vision_control/launch/vision.launch \
                     src/decision/launch/race.launch \
                     src/vision_control/include/vision_control/servo_geometry.h \
                     src/vision_control/src/visual_servo_node.cpp
        或只把 launch 里 wall_engage_ratio 改回 3.0（等价旧行为）。

    验证：
        vision_control gtest 29 + 18 + 14 全部 PASSED（共 61）
        launch XML 校验通过
        现场确认参数已加载：rosparam get /visual_servo/wall_engage_ratio  -> 2.2

[2026-12-05 P59] 二阶段再提速（kp_x/near_speed/两个 stable_time）+ 转弯绕大改用 TEB inflation_dist

    ** 注意：本条的视觉部分（kp_x/near_speed/stable_time/reached_stable_time）
      已被 P60 全部回退 —— 它导致"停车后原地自转约 53°"（见 P60）。
      仅 navigation 的 TEB inflation_dist / weight_inflation 保留。 **

    用户反馈：
        "视觉二阶段还是慢，占用到2s左右，保留二阶段一点就行，可以再快；
         转弯绕大可以改改膨胀半径吧"

    ═══════════ 问题1：二阶段仍占 ~2s（逐帧核算，两个独立瓶颈）═══════════

    取 4d2f86dc 那次视觉段完整数据：
        t      ce      area    vx      vy      clear  state
        43.9  -0.184  0.0048  1.213  -0.302   2.91   TRACKING   面积分支全速
        44.9  -0.286  0.0099  1.166  -0.450   2.09   TRACKING
        45.9  -0.323  0.0236  1.088  -0.199   1.33   TRACKING
        47.0  -0.429  0.0660  0.231  -0.236   0.65   TRACKING   <- 切入墙面分支
        48.0  -0.413  0.1089 -0.000  -0.200   0.42   TRACKING   <- 已到位但没对中
        49.1  -0.203  0.3930  0.000   0.000   0.37   ALIGNED
        50.1  -0.024  0.4902  0.000   0.000   0.37   REACHED

    二阶段 ≈ t=48.3 ~ 50.1 ≈ 2.0s，可拆成三段：

    ── 瓶颈A：横移被 near_speed 顶死（约 1.1s）──
        t=48.0 时 de=0.42-0.45=-0.03（已进 at_distance）
        唯一不满足的是 centered（ce=-0.413 > center_tolerance 0.28）
        实测 cmd_vy=-0.200 —— **正好等于 near_speed=0.20**。
        而 kp_y*ce = 0.55*0.413 = 0.227 > 0.20，
        说明增益本来就希望更快，是 near_speed 把横移掐住了。
        （servo_geometry.h:482  lateral_limit = |de|<near_distance ? near_speed : max_vy）
        修：near_speed 0.20 -> 0.40。
        横移仍是纯 P（vy = kp_y*ce），只放宽上限，不放大过冲；
        kp_y 保持 0.55 —— P37 那次 0.70 过冲（ce -0.383->-0.149->+0.260）
        就是增益过高的教训，这次不动它。

    ── 瓶颈B：前进末段 kp_x 仍偏小（约 0.4s）──
        1.10 时 de 0.49->0.12 理论 1.28s，现场更长。
        修：kp_x 1.10 -> 1.60，理论 1.28s -> 0.88s。
        **过冲安全性核算**（这是敢往上提的依据）：
            speed_limit = min(near_speed, brake_limit)
            brake_limit = 0.70*sqrt(2*2.8*(|de|-0.12))
            kp*de 与 brake_limit 的交叉点：
                kp=1.10 -> de=0.163
                kp=1.60 -> de=0.145
                kp=1.80 -> de=0.134
            即 de<=0.145 时 brake_limit 完全接管（sqrt 曲线比线性衰减更快），
            最后 2.5cm 的减速度曲线与 kp_x 无关 -> 提高 kp_x 不增加过冲。
            逐点：
                de=0.49 -> vx=0.784（brake 1.008）
                de=0.20 -> vx=0.320（brake 0.469）
                de=0.14 -> vx=0.234（brake 0.234，钳住）

    ── 瓶颈C：两级稳定性等待纯重复（约 0.5s）──
        servo:            stable_time 0.35（另有 stable_frames=2）
        race_state_machine: reached_stable_time 0.80
        两者串联 = 至少 1.15s 的"站着不动等确认"。
        servo 已经用帧数做过一次确认，状态机 0.8s 是纯重复。
        修：stable_time 0.35 -> 0.20；reached_stable_time 0.80 -> 0.45。
        0.45s 在 15Hz 下约 7 帧，仍能过滤单帧闪断。

    预估二阶段 2.0s -> ~1.0s（保留二阶段，只是砍掉冗余与掐死的上限）。

    ═══════════ 问题2：90° 转弯绕大（真凶是 TEB 自己的 inflation_dist）═══════════

    ── 先说清楚为什么之前改 costmap 膨胀半径没用还更差 ──
        P56 把 costmap inflation_radius 0.55 -> 0.20，现场实测**更差**，已回退。
        原因：costmap 的 inflation_radius 影响的是**全局路径**（A* 认为哪里能走），
        改小会让全局路径贴墙甚至穿窄缝，是"路径变差"，不是"转弯变小"。
        而用户说的"转弯绕大"发生在**局部轨迹优化**阶段，用的是 TEB。

    ── 真凶：teb_local_planner_params.yaml 从来没配过 inflation_dist ──
        核实 /opt/ros/noetic/include/teb_local_planner/TebLocalPlannerReconfigureConfig.h：
            __default__.inflation_dist  = 0.6      (line 1306)
            __default__.weight_inflation = 0.1     (line 1573)
        也就是说障碍物外 **0.6m** 内都有非零权重惩罚，
        比 min_obstacle_dist(0.08) 大 7 倍。
        90° 直角弯两侧都是墙，左右各 0.6m 的软缓冲几乎把可行走廊压成一条线，
        TEB 只能规划大圆弧绕过去 -> 用户看到的"绕大"。
        （注意：这不是"物理限制"，是纯粹的软约束参数。）

    ── 修：显式配置 TEB 自己的膨胀 ──
        inflation_dist:   0.30   （与 local costmap inflation_radius 0.35 同量级，
                                  语义一致；真正的安全间距由 laser_safety 的
                                  footprint+margin+decel 兜底，不是靠这里）
        weight_inflation: 0.15   （略提权重，避免降缓冲后车贴墙擦过）

    影响面隔离：
        * 只影响 TEB 局部轨迹优化 -> 转弯半径
        * 不影响全局路径（GlobalPlanner 仍用 costmap inflation 0.55）
        * 不影响 laser_safety（它直接看 /scan 几何，不看代价地图）

    ── 关于 max_vel_theta ──
        转弯半径 R = v/ω = 1.152/1.5 = 0.77m。
        本轮**不动** max_vel_theta：固件联合约束 |vx|+|vy|+204*ω <= 1649，
        1.152+0+204*1.5 = 1458，余量只有 11.6%；
        提到 1.8 需要 1.152+367=1519（仍可），但纯转动时 204*1.8=367 没问题，
        而"边走边转"会顶到固件限幅。
        先只改 inflation_dist，一次只动一个杠杆。

    回退方法：
        git checkout src/vision_control/launch/vision.launch \
                     src/decision/launch/race.launch \
                     src/navigation/config/teb_local_planner_params.yaml

    验证：
        vision_control gtest 29 + 18 + 14 全部 PASSED（共 61）
        TEB 参数需 roslaunch 后确认：
            rosrun dynamic_reconfigure dynparam get /move_base/TebLocalPlannerROS | grep inflation_dist

[2026-12-05 P58] 视觉后半段提速：kp_x 0.35->1.10（实测钉死）；回退 TEB max_vel_x

    用户反馈：
        "查看上两次运行；如图，90度转弯处现在会绕的比较大；
         视觉阶段还是比较慢，能不能再缩小二阶段微调的时间，
         提高一阶段占比/提高二阶段速度"

    ═══════════ 问题1：视觉后半段慢（用日志逐帧核算，根因唯一）═══════════

    取 6b42e2ba 那次的视觉段完整数据：
        t      area    clear   vx       state
        +57.8  0.0030  -1.00   1.205    TRACKING   面积分支，全速
        +58.8  0.0054   2.54   1.202    TRACKING
        +59.8  0.0132   1.71   1.192    TRACKING
        +60.8  0.0452   0.94   0.173    TRACKING   <- 骤降 86%
        +61.9  0.1286   0.69   0.090    TRACKING
        +62.9  0.2176   0.56   0.043    TRACKING
        +63.9  0.2461   0.53   0.000    REACHED

    ── 先排除了两个怀疑项 ──
        ✗ 面积衰减（P57 加的 speed_decay_span_ratio）：
          area=0.0452 时 deficit=0.105 > full=0.0375，ratio 已达 1.0
          按公式应给 max_vx=1.25，与实测 0.173 不符。
        ✗ 雷达净空减速带：clear=0.94 > 带上限 0.70，不触发。
        ✗ max_planar_sum：|vx|+|vy| = 1.63 <= 1.64，未触顶。

    ── 真因：墙面分支的前进速度是**纯 P 控制**，kp_x 太小 ──
        servo_geometry.h 墙面分支：
            distance_error = wall.distance - standoff
            vx = clamp(kp_x * distance_error, ...)
        用 standoff=0.45、kp_x=0.35 代入实测 clear：
            de=0.94-0.45=0.49 -> vx=0.35*0.49 = 0.171  vs 实测 0.173 ✓
            de=0.69-0.45=0.24 -> vx=0.35*0.24 = 0.084  vs 实测 0.090 ✓
            de=0.56-0.45=0.11 -> vx=0.35*0.11 = 0.039  vs 实测 0.043 ✓
        **三帧全部吻合，根因确定。**

        也就是说：车一进入墙面分支（wall 可信且 distance<=1.35m）就掉到
        0.17 m/s，然后用指数规律爬完最后 0.4m。
        kp_x=0.35 对应时间常数 2.9s，走完 de 0.49->0.12 需 **4.02s**
        —— 这就是"视觉后半段慢、二阶段占比大"的全部原因。

    改动1  vision_control/launch/vision.launch
        * kp_x 0.35 -> **1.10**

        脚本核算（brake_limit = 0.70*sqrt(2*2.8*(de-0.12))）：
            kp_x   de=0.49  de=0.24  de=0.14   耗时(de 0.49->0.12)
            0.35   0.171    0.084    0.049     4.02s（原）
            0.80   0.392    0.192    0.112     1.76s
            1.10   0.539    0.264    0.154     **1.28s（3.1 倍）**
            1.40   0.686    0.336    0.196     1.00s

        选 1.10 而非 1.40：1.40 时 de=0.14 处 vx=0.196 与
        brake_limit=0.234 只差 16%，余量太薄；
        1.10 时全程 brake_limit 都不触发（最紧处 de=0.14 仍是 0.154 vs 0.234，
        余量 34%），**不会因为提速而冲过头**。

    ═══════════ 问题2：90° 转弯绕得大 ═══════════

    用户明确说"上两次 launch 转弯地方都不错"，而 P57 把 max_vel_x
    从 1.152 提到 1.30 —— 时间上完全对应。

    机理：非完整约束下转弯半径 R = v / w_max。
        v=1.152, w=1.5 -> R = 0.77 m
        v=1.30,  w=1.5 -> R = 0.87 m   （+13%）

    P57 提 max_vel_x 只带来 13% 直线收益，却让转弯半径同步扩大 13%，
    在 90° 直角处表现为明显的"绕大圈" —— 不划算。

    改动2  navigation/config/teb_local_planner_params.yaml
        * max_vel_x 1.30 -> **1.152**（回退 P57 的这一项）
        * acc_lim_x 保持 2.8（与加速能力匹配，不影响转弯半径）
        * 其余 P57 改动保留（视觉 max_vx/max_vy/planar_sum/accel 等）

    说明：要同时实现"直道快 + 弯道小"，正确做法是让 TEB 在弯道主动降速
    （降低 weight_max_vel_x，或提高弯道处 obstacle 权重），
    而不是抬高全局 max_vel_x。本轮先只做回退，避免一次叠加多个变更。

    ═══════════ 本轮**没有**改的东西（避免重蹈覆辙）═══════════
        * inflation_radius 保持 0.55 / 0.35（P56 降到 0.20 已被现场证伪）
        * cost_scaling_factor 保持 2.0
        * 不动 via points、不动 weight_optimaltime、不动 lookahead

    验证
        catkin_make 全量              0 error
        vision.launch                XML 解析通过
        vision_control gtest         29 + 18 + 14 全 PASSED
        teb YAML                     max_vel_x=1.152 acc_lim_x=2.80 max_vel_theta=1.50
        参数落地（实跑 rosparam）：
            visual kp_x = 1.1
            visual max_vx = 1.25
            TEB max_vel_x = 1.152

    下一轮要看
        1) 视觉段总时长：预期从 ~6.4s 降到 ~4s（后半段 4.02s -> 1.28s）。
        2) 是否出现"冲过停止点"（kp_x=1.10 仍留 34% 余量，理论上不会）。
           若出现，先降 kp_x 到 0.9，而不是动 brake_factor。
        3) 90° 转弯半径是否回到 P57 之前的水平（R 从 0.87 回到 0.77m）。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^            kp_x: 1.10/            kp_x: 0.35/' src/vision_control/launch/vision.launch
        sed -i 's/^  max_vel_x: 1.152/  max_vel_x: 1.30/' src/navigation/config/teb_local_planner_params.yaml

[2026-12-05 P57] 回退 P56 的膨胀改动 + 按新底盘（1.4m/s/420rpm）提速视觉一阶段

    用户反馈：
        "这他马叫你改的更坏了，回退更改"（附图：改后路径更差）
        "这个是底盘现在的速度，做好配置，现在再让最后视觉阶段快一点，
         这几次运行还都是视觉一阶段横向速度不够，但底盘数据是可以做到的，
         是不是你的配置问题"

    ── 1. 回退 P56 ──
        P56 把 inflation_radius 从 0.55/0.35 降到 0.20/0.20，
        现场验证**更差**，按用户要求回退：
            global: 0.20 -> 0.55
            local : 0.20 -> 0.35
        （P56 的"缺口被封死"推断未被现场证实，记为已证伪，不再采用。）

    ── 2. 新底盘能力（用户提供实测表格） ──
        固件：vx/vy <= 1400 mm/s、vth <= 4500 mrad/s、轮速上限 420 rpm
        轮速换算：420 rpm * 3.927 = 1649 mm/s
        联合约束：|vx| + |vy| + 204|w| <= 1649 mm/s
        各模式实际上限：
            纯前进 / 纯横移   1.4 m/s
            45° 斜行          1.166 m/s（两者相加撞顶）
            前进+满转         1.0 m/s 左右（w 吃掉前向）

    ── 3. 找到"视觉一阶段横向速度不够"的两个配置原因 ──
        原因A：max_vy 只有 0.90，而底盘横移能到 1.4。
               瞄准矢量在 |vy| 超限时**等比缩小 vx/vy**，
               于是 max_vy 成了整个速度矢量的事实上限。
        原因B（更隐蔽，是主因）：
               servo_geometry.h 里 speed 按面积差衰减：
                   full = target_area * 0.5   // = 0.075
                   speed = max_vx * (target_area - area) / full
               一阶段的**横向修正也乘这个 speed**，所以
                   area=0.10 -> speed 只有 0.67*max_vx
                   area=0.11 -> speed 只有 0.53*max_vx
               即"面积稍大一点，横移就跟着变慢"。
               面积衰减的本意是"别冲过头"，那是对**前向**的约束，
               不该连带削弱横向对准能力。

    改动1  vision_control/include/vision_control/servo_geometry.h
        * 新增 ServoConfig::max_planar_sum（固件联合约束，0=关闭）
          在瞄准矢量算完后按 |vx|+|vy| 主动限幅：
          方向不变、只是幅度受限，**固件不再二次缩放**，
          消除"指令与实际不符"的跟踪误差。
        * 新增 ServoConfig::speed_decay_span_ratio（默认 0.5 = 原行为）
          speed 的降速区间改为 target_area * span，可配置。

    改动2  vision_control/src/visual_servo_node.cpp
        * 加载 max_planar_sum / speed_decay_span_ratio 并校验
          （planar_sum 允许 0~3；span_ratio 允许 0.05~1）。

    改动3  vision_control/launch/vision.launch
        * max_vx 1.15 -> 1.25
        * max_vy 0.90 -> **1.25**（原因A）
        * 新增 max_planar_sum 1.64（420rpm -> 1649mm/s，留 0.5% 余量）
        * accel_x / accel_y 2.40 -> 2.80（跟随速度提高）
        * 新增 speed_decay_span_ratio 0.25（原因B，主因）
              area < 0.1125 保持全速，只在最后 0.1125~0.15 降速

    改动4  navigation/config/teb_local_planner_params.yaml
        * max_vel_x 1.152 -> **1.30**
              约束校核（vx 满 + w 满）：1300 + 204*1.5 = 1606 <= 1649 ✓
              不用 1.4：1400+306=1706 会超 3.5%，固件会缩放 -> 跟踪误差。
        * acc_lim_x 2.4 -> 2.8（0->1.30 只需 0.46s，刹车距离 0.30m）

    改动5  robot_bringup/launch/bringup.launch（laser_safety）
        * max_vx 1.2 -> 1.4
        * max_vy 1.0 -> 1.4

    验证
        1) 编译：catkin_make --pkg vision_control 0 error；全量 0 error
        2) 单元测试：29 + 18 + 14 全 PASSED
           （新增逻辑默认关闭/默认原值，不影响既有断言）
        3) 参数落地实测（rosparam / dynparam）：
               vision: max_vx=1.25 max_vy=1.25 max_planar_sum=1.64
                       accel_x=2.8 accel_y=2.8 speed_decay_span_ratio=0.25
                       aim_lateral_gain=1.35
               TEB   : max_vel_x=1.3 max_vel_theta=1.5 acc_lim_x=2.8
        4) 视觉速度核算（脚本，ce=center_error）：
               偏移 ce=0.05 -> vx=1.247 vy=0.084  速度 1.250
                     ce=0.20 -> vx=1.207 vy=0.326  速度 1.250
                     ce=0.40 -> vx=1.065 vy=0.575  速度 1.210
                     ce=0.60 -> vx=0.906 vy=0.734  速度 1.166
                     ce=1.00 -> vx=0.698 vy=0.942  速度 1.172
               横向分量对比旧值(1.15/0.90)：
                     ce=0.6: 0.675 -> 0.734  (+9%)
                     ce=1.0: 0.900 -> 0.942  (+5%，已接近 45° 物理上限)
        5) 面积导致的整体速度衰减（主因，改善最大）：
                area=0.020  1.150 -> 1.250  (+9%)
                area=0.075  1.150 -> 1.250  (+9%)
                area=0.090  0.920 -> 1.250  (+36%)
                area=0.100  0.767 -> 1.250  (+63%)
                area=0.110  0.613 -> 1.250  (+104%)
                area=0.130  0.307 -> 0.667  (+117%)

    ── 需要现场确认 ──
        * 45° 斜行的物理上限是 1.166 m/s（|vx|+|vy| <= 1649），
          这是轮速约束决定的，无法再高。若仍觉得横移慢，
          只能降低 vx 换取 vy（用更"横向"的速度矢量），
          即提高 aim_lateral_gain —— 但那会让方向偏离真实方位角。
        * 面积降速只保留最后 0.1125~0.15 区间，
          若出现"冲过停止点"，把 speed_decay_span_ratio 调回 0.35。
        * max_vel_x 1.30 时若直角弯出现 "trajectory is not feasible"，
          降回 1.15 并保持 acc_lim_x=2.8。

    回退：
        cd /home/ubuntu/car01
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                       src/vision_control/src/visual_servo_node.cpp \
                       src/vision_control/launch/vision.launch \
                       src/navigation/config/teb_local_planner_params.yaml \
                       src/robot_bringup/launch/bringup.launch
        catkin_make

[2026-12-05 P56] 找到"路径向右偏"的真因：P51 的膨胀半径 0.55 把走廊缺口封死

    用户反馈（附图）：
        "L形地图，到B点他是要转个90度弯啊肯定有角度变化，车不会摆动，
         目前问题只有刚go的时候路径会像上次图片一样穿墙（右偏），
         1s左右之后会重新回到可行的路线上去，怎么优化/配置全局路径规划
         让它一开始就按照正确路线走；查看新的几次运行记录，我们什么也没改吧，
         它自己变成现在这个图片这样了，路径好了/正确了很多，难道跑多了就好了吗"

    ── 先纠正我上一轮的错误结论 ──
        上一轮我说"车头摆动 104°，姿态控制不稳定"，用户指出：
        **L 形地图到 B 点本来就要转 90° 弯，角度变化是正常的**。
        用户是对的 —— 我把正常转弯误判成了摆动。
        本轮重新聚焦到用户真正指出的问题：**全局路径本身穿墙/右偏**。

    ── 用实测栅格地图找到真因 ──
        打印了 x 0.0~4.2 / y -2.2~+0.6 的全局代价地图（栅格 0.1m）。
        场地里有一道**横贯的墙**，把直接向下的路挡死，只留一个缺口：

            y=-1.1  障碍 x 0.0~2.1、2.8~3.1  => 缺口 x 2.1~2.8 (宽 0.7m)
            y=-1.2  障碍 x 0.0~2.4、2.8~3.0  => 缺口 x 2.4~2.8 (宽 0.4m)

        通过所需宽度 = 车宽 0.22 + 2 * inflation_radius：
            r=0.55 -> 1.32m  > 0.7m  => **缺口被完全封死**
            r=0.24 -> 0.70m  ≈ 0.7m  => 刚好，零余量
            r=0.20 -> 0.62m  < 0.7m  => 可通过，留余量  <- 采用

        **而 r=0.55 正是我在 P51 设的**。
        A* 只能从上方绕行，而上方是**未建图区域**（栅格值未知），
        于是路径先水平向右、飘到 y≈+0.03，再折回来向下 ——
        正是用户截图里那条"先向右偏、再绕 90° 弯"的路径。

    ── 也回答了"难道跑多了就好了" ──
        不是变好，是**不稳定**。
        障碍层是激光**实时标记**的，r=0.55 时缺口 0.7m vs 需求 1.32m，
        属于"差很多但仍会翻转"的临界状态：传感器多扫几次、障碍形状略微变化，
        可通行判定就在"能过/不能过"之间跳变。
        对比两次运行（起点只差 3cm）：
            19:38  path_brg = 2→1→20→-7→-19     dist 增大 0 次  正常
            19:43  path_brg = -7→12→13→-24→-27  dist 增大 1 次  偏右

    ── P51 的教训（必须记住）──
        P51 为"让路径走走廊中间"把 r 从 0.3 提到 0.55，
        当时只验证了"偏心改善 33%"，**没有验证走廊最窄处能否通过**。
        场地最窄处只有 0.4~0.7m，r=0.55 直接把它封死。
        **调膨胀半径必须同时校核：最窄缺口 >= 车宽 + 2r。**

    改动1  navigation/config/global_costmap_params.yaml
        * inflation_radius 0.55 -> **0.20**
              通过需求 0.22+2*0.20 = 0.62m < 缺口 0.70m ✓
        * cost_scaling_factor 保持 2.0（P51 引入，k 越小衰减越慢，
              r 变小后仍能让路径略微偏向走廊中间）

    改动2  navigation/config/local_costmap_params.yaml
        * inflation_radius 0.35 -> **0.20**（与全局一致）
              局部同样必须收窄：TEB 在局部代价地图上做轨迹优化，
              若局部膨胀仍宽，局部轨迹也认为缺口不可通过，与全局冲突。
              （历史上 min_obstacle_dist 与 inflation 不一致曾触发震荡）
        * cost_scaling_factor 保持 2.0

        调参不变量（已写进两个文件的注释）：
            inflation_radius <= (最窄缺口 - 车宽) / 2
        若 TEB 在缺口处仍报 "trajectory is not feasible"，
        降到 0.15 并观察（同时确认不是障碍层把缺口本身标成了墙）。

    验证（实测，同一场景对比）
        1) 路径形状（静态，发 goal 后取全局路径）：
               指标            r=0.55(改前)   r=0.20(改后)
               y 最大值         +0.03          -0.08
               起点方向         +2.0°(水平)    -42.4°(斜向下)
               路径走向         先水平再折返    一路向下
           改后路径：(0.31,-0.35) → (0.95,-0.76) → (1.76,-0.87)
                    → (2.49,-1.19) → (2.71,-1.97) → (3.19,-3.09)
           **直接朝 B 点走，不再往右上绕。**
           路径点落在 >=99(墙/内切) 的采样数: 0（无穿墙）

        2) 实跑（逐 0.5s 记录）：
               车离全局路径     最大 0.13m  平均 0.07m
               TEB 轨迹偏离全局 最大 0.16m  平均 0.08m
           y 全程 <= 0（不再向上漂）。

        3) 参数落地（rosparam 实测）：
               global_costmap r=0.2 / local_costmap r=0.2
        4) catkin_make 全量 0 error

    ── 与历史改动的关系 ──
        P45/P47/P52 的 via points、P48 的降速、P51 的膨胀增大，
        都在试图"让车更贴路径"或"让路径更居中"，
        但**真正的问题是路径被膨胀封死而绕进未建图区域**。
        本轮直接解决了这个根因。

    下一轮要看
        1) 起步是否不再右偏、路径从一开始就是朝 B 点的。
        2) 车能否顺利通过 x 2.1~2.8 的缺口（y=-1.1 处）。
           若在该处报 "trajectory is not feasible"，
           把 inflation_radius 降到 0.15。
        3) 局部膨胀 0.20 是否会让车贴墙擦过 —— 若出现，
           可单独把局部提到 0.25（全局保持 0.20）。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  inflation_radius: 0.20/  inflation_radius: 0.55/' src/navigation/config/global_costmap_params.yaml
        sed -i 's/^  inflation_radius: 0.20/  inflation_radius: 0.35/' src/navigation/config/local_costmap_params.yaml

[2026-12-02 P52] 起步偏右的深入排查：新增 path_brg 诊断 + via points 二次试验（已回退）

    用户反馈：
        "还是会先偏右然后在90度弯那里自转去转弯，但是这次改完他会更远的停下了，
         改的好了些；为什么前几天的时候有一半时候能做到直接向前开不偏，
         有一半有偏，这几天都是向右偏；可以再优化下"

    ── 本轮做了一次系统性排查，把"猜"换成"测" ──

    诊断1  激光读数稳定性（连续 446 帧）
        车头 ±15° 最近读数：最小 1.17m 最大 1.18m，<1.0m 的帧数 0%。
        => 激光本身**稳定**，不是噪声抖动。

    诊断2  costmap 障碍是否有激光支撑
        车 3m 内 787 个障碍格中，仅 2% 在 0.25m 内无激光点支撑。
        => costmap 的障碍**是真实的**，不是未清除的残留。
        （若残留比例高，才需要查 raytrace_range / clearing）

    诊断3  激光点云与 /map 静态地图的对齐度
        1026 个激光点中 **98.8%** 落在 /map 的障碍格上。
        => **定位准确**，初始位姿没问题，地图与现场一致。
        （这一条很关键：排除了"初始朝向不准导致路径看起来偏"的猜测）

    诊断4  静态地图 vs 代价地图
        车头 0.3/0.5/1.0m 处：/map 全是"自由"，costmap 分别是 82/99/50。
        => 障碍不在建图结果里，是**激光实时**加上的（场地里的挡板等）。

    诊断5  雷达角度映射（曾怀疑 270° 扫描被当成 360° 发布）
        /scan: 1440 束, increment=0.25°, 覆盖 359.75°。
        无效段：-180~-135° 与 +135~+180°，合计 24.9%。
        => 无效段正好是**正后方 90°**，与 launch 里
           scan_range_start=45 / stop=315（即车头 ±135°）**一致**。
           驱动把 dist=0 的点转成 inf 填充，角度映射正确。
        => 之前怀疑的"角度拉伸 1.33 倍"**不成立**，已排除。

    ── 决定性发现：TEB 不沿路径走，而是朝目标抄近路 ──
        新增 [nav] 诊断字段（本轮主要产出）：
            path_brg = 全局路径**起步段**要求的方向（相对车头）
            goal_brg = 目标点方位
        实跑数据：
            t=0.0s  path_brg=999   goal_brg= -57.8  cmd_wz= 0.00
            t=1.0s  path_brg=-11.5 goal_brg= -38.5  cmd_wz=-0.74  车头已 -22°
            t=2.1s  path_brg=+31.8 goal_brg= -36.7  cmd_wz= 0.92  车头 -29°
        即：**路径只要求右转 11.5°，车实际转了 22°**（多转一倍），
        因为 TEB 在朝 goal_brg(-38.5°) 方向偏 —— 这就是"偏右"的机制。
        TEB 是自由空间优化器，全局路径只告诉它终点，不约束怎么走。

    改动1  decision/src/race_state_machine_node.cpp（诊断，保留）
        * 订阅 /move_base/NavfnROS/plan
        * 新增 pathBearingDeg()：找路径上离车最近的点，沿路径前进约 0.5m，
          两点连线即"路径要求的瞬时朝向"
        * [nav] 日志改为：
              pose=(x,y,yawdeg) dist=... path_brg=... goal_brg=...
              cmd_vx=... cmd_wz=... travel=... t=...
          纯观测，不参与任何控制决策。
        * 用途：下次再调"偏右"时，可直接区分
              path_brg≈0      -> 路径要求直行，车偏了 => 跟随问题
              path_brg≠0      -> 路径本身要绕 => 现场有障碍，属正常
              path_brg≠goal_brg -> TEB 在抄近路

    改动2  navigation/config/teb_local_planner_params.yaml（试验，**已回退**）
        基于"TEB 抄近路"的证据，重新启用 via points 强制贴路径：
            global_plan_viapoint_sep: 0.3
            weight_viapoint: 20
        关键差别：这次 max_global_plan_lookahead_dist = **3.0**
        （P45 失败时是修正拼写后真生效的 1.8，前瞻不足导致卡死）。

        实测结果（实跑一次，非静态测试）：
            成功：**未再出现 "trajectory is not feasible"**，
                  travel 顺利到 3.72m，无卡死。
                  => 反向印证了 P45 卡死的真因是"前瞻 1.8 太短"，
                     而不是 via points 本身。
            失败：偏右**没有改善**。t=1.0s 车头仍 -22°（路径只要求 -11.5°），
                  之后仍在 (1.0,-0.44)~(2.6,-0.1) 之间大幅摆头，
                  与回退前几乎一致。

        因收益不足，按用户"优先回退、保持已知可跑"的要求移除，
        回到 P50 稳定配置。已用 dynparam 确认：
            global_plan_viapoint_sep = -0.1（默认禁用）
            weight_viapoint          = 1.0
            via_points_ordered       = False
            max_global_plan_lookahead_dist = 3.0
            max_vel_x = 1.152 / max_vel_theta = 1.5

    ── 保留的改动 ──
        * P51 的膨胀参数（global r=0.55/k=2.0、local r=0.35/k=2.0）
          —— 用户反馈"改的好了些"，保留。
        * P52 的 path_brg 诊断 —— 纯观测，为后续排查提供依据。
        * [nav] 的 pose 字段（P49 加的）—— 本轮定位问题全靠它。

    ── 已排除的假设（写下来避免重复走）──
        ✗ 激光噪声/抖动            -> 446 帧稳定 1.17~1.18m
        ✗ costmap 残留障碍          -> 98% 有激光支撑
        ✗ 初始位姿/定位不准         -> 激光与地图 98.8% 对齐
        ✗ 雷达 270° 被当 360° 发布 -> 无效段位置与配置一致，映射正确
        ✗ 单纯加大 inflation        -> 实测 r=0.7 偏心反而从 0.215 升到 0.370
        ✗ via points + 长前瞻       -> 不卡死但偏右无改善（本轮实测）

    ── 仍未解决，下一步建议 ──
        "起步偏右"的机制已明确（TEB 朝目标抄近路而非沿路径），
        但还没找到既能让它贴路径、又不在窄走廊卡死的办法。

        可行方向（下一轮单独评估，一次只改一项）：
        1) 提高 weight_optimaltime 的反向 —— 现在是 1.0，
           更小的值（如 0.5）会进一步削弱"抄近路"动机。
           但要留意 P29 记录的历史副作用。
        2) 用 global_plan_overwrite_orientation=false 强制用路径朝向做
           局部目标朝向（对非完整约束车尤其相关）。
        3) 若场地允许，把起点往后摆 1~1.5m：
           实测车前方 1.17m 处有真实障碍（挡板），
           起点太近会让任何规划器都必须大幅绕行。
           **这一条成本最低，建议先试。**

    验证
        catkin_make 全量 0 error
        运行时参数已确认回到 P50 稳定配置（dynparam 实测）
        测试进程已全部清理（0 个残留）

[2026-12-02 P51] 全局路径贴墙/右偏：代价地图膨胀标定（实测驱动）

    用户反馈（附 RViz 截图）：
        "P1就是向右开的那个路径，会直接开到距离那个墙比较近的地方
         然后再绕过90度弯的那个墙；怎么解决这个问题，能让车一开始就走正确路线"
        并补充："绿色的路径话题名字是 /move_base/NavfnROS/plan，跟车走的比较一致"

    ── 这条补充信息是决定性的 ──
        绿色路径 = NavfnROS 的输出 = **全局规划器**。
        用户又说"跟车走的比较一致" => **TEB 跟随没问题，是全局路径本身偏**。
        所以 P45~P48 那几轮改 TEB(via points / ordered / max_vel_x)
        **方向从一开始就错了**，那些都作用在 TEB 上。

    ── 用数据量化"偏了多少" ──
        方法：沿全局路径每 0.5m 采样，向两侧垂直方向各找最近的墙，
        比较左右净空（脚本 /tmp/corridor.py、/tmp/balance.py）。
        改前（inflation_radius=0.3）：

            路径距离   一侧墙距   另一侧墙距   偏心
            0.03m      1.58m     1.04m       +0.54m
            0.55m      1.76m     0.98m       +0.78m
            1.05m      1.74m     0.80m       +0.94m

        => 走廊宽约 2.54m，路径偏心约 0.47~0.94m，明显靠向一侧。

    ── 根因：膨胀参数从未标定 ──
        查 costmap_2d 默认值：
            __default__.inflation_radius    = 0.55
            __default__.cost_scaling_factor = 10.0
        本工程**只配了 inflation_radius，从未配过 cost_scaling_factor**。

        关键：原 inflation_radius=0.3 太小。
        路径距墙 0.8m 时早已在膨胀区外（cost=0），
        A* 就纯粹走"最短路" —— 而最短路天然贴内侧，
        完全没有任何"往走廊中间靠"的驱动力。

    ── 参数标定（dynamic_reconfigure 热切换，同一起终点，逐组实测）──
        配置              平均偏心   最大偏心   备注
        r=0.30 k=3.0      0.321m    1.460m    原值附近
        r=0.50 k=2.0      0.220m    1.020m
        r=0.55 k=2.0      0.215m    0.800m    **最优，采用**
        r=0.60 k=1.5      0.257m    0.920m
        r=0.70 k=1.5      0.370m    1.080m    膨胀过宽反而变差

        为什么 k 取 2.0 而非默认 10：
            k 越大代价衰减越快、覆盖越窄。
            k=10 时 0.3m 处代价已只剩 38，几乎等于没有；
            k=2 让整个 0.55m 范围都保持可观代价，
            "走廊中间"才真正有优势。

    改动1  navigation/config/global_costmap_params.yaml
        * inflation_radius    0.3  -> **0.55**
        * 新增 cost_scaling_factor = **2.0**（此前未配，默认 10.0 实际生效）

    改动2  navigation/config/local_costmap_params.yaml
        * inflation_radius    0.2  -> **0.35**（刻意比全局小）
        * 新增 cost_scaling_factor = **2.0**（与全局一致，避免"全局想走中间、
          局部想贴墙"的矛盾）

        局部为什么不直接用 0.55：
          局部是 3x3m rolling_window，TEB 只在此窗口内优化；
          膨胀过大会把窗口内可行域压得太窄，狭窄处直接无解。
          历史教训：min_obstacle_dist 与 inflation_radius 不一致曾触发
          "possible oscillation detected"。
          0.35 > TEB 的 min_obstacle_dist(0.08)，语义一致不打架。

    通行性校核
        走廊最窄 2.54m：
            global r=0.55 -> 需 0.22+2*0.55 = 1.32m  ✓
            local  r=0.35 -> 需 0.22+2*0.35 = 0.92m  ✓
        两者都有充足余量，不会堵死。
        若日后在更窄场地出现 "Failed to get a plan"，
        把 global 的 inflation_radius 降到 0.45（保持 k=2.0）。

    验证（改后实测，同样方法）
        路径距离   一侧墙距   另一侧墙距   偏心    对比改前
        0.02m      1.32m     1.26m       +0.06m   +0.54 -> +0.06  （改善 89%）
        0.55m      1.60m     1.14m       +0.46m   +0.78 -> +0.46  （改善 41%）

        => **起步段几乎完全居中**，这正是用户说的"一开始就向右偏"的位置。

        参数落地（rosparam 实测）：
            global_costmap: inflation_radius=0.55  cost_scaling_factor=2.0
            local_costmap : inflation_radius=0.35  cost_scaling_factor=2.0
        TEB "not feasible" 次数 = 0（改前后都是 0，确认没引入新问题）
        catkin_make 全量 0 error

    诚实说明局限
        * 2m 之后路径仍不完全居中（偏心 0.4~0.6m），因为那一段一侧是
          "开口"（左法向 3.0m 无墙、也无障碍），最短路自然贴内侧。
          这是 A* 的固有行为，靠膨胀参数无法完全消除。
        * 本次只改善"起步段偏心"这个用户明确指出的问题。
          若 2m 之后仍觉得贴墙，需要另想办法
          （例如给 NavfnROS 加居中代价，或改用全局规划器），
          而不是继续加大 inflation_radius（实测 0.7 反而变差）。

    ── 与 P45~P48 的关系（重要，防止再次走偏）──
        P45/P47/P48 都在改 **TEB**（via points / ordered / max_vel_x），
        但用户明确指出问题在 **NavfnROS 的全局路径**上。
        TEB 只是忠实地跟随了一条错误的路径。
        P50 已回退那些改动；本轮改的是**正确的那一层**。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  inflation_radius: 0.55/  inflation_radius: 0.3/' src/navigation/config/global_costmap_params.yaml
        sed -i 's/^  cost_scaling_factor: 2.0/  cost_scaling_factor: 10.0/' src/navigation/config/global_costmap_params.yaml
        sed -i 's/^  inflation_radius: 0.35/  inflation_radius: 0.2/' src/navigation/config/local_costmap_params.yaml
        sed -i 's/^  cost_scaling_factor: 2.0/  cost_scaling_factor: 10.0/' src/navigation/config/local_costmap_params.yaml

[2026-12-02 P50] **回退** P45/P47/P48 的 TEB 改动（今天引入的"卡死"问题）

    用户反馈（附 RViz 截图）：
        "在如图位置卡住；但上上次运行时就没卡住；解决卡住的问题时优先考虑回退，
         今天之前还没有这个问题，今天你改出了这个问题，
         先回退到稳定版本（也是速度1.2的）"

    ── 用新加的 pose 诊断精确定位了卡死点 ──
        上一轮补的 `[nav] pose=(x,y,yaw)` 诊断第一次派上用场（14048fd4 那次）：
            pose=(2.49, -0.60, 54deg)  dist=4.15  travel=2.56
        该位姿**完全冻结长达 28 秒**（travel 恒为 2.56），
        期间 "trajectory is not feasible. Resetting planner..." 共 **39 次**。
        截图与数据吻合：车停在走廊上部、左侧墙的凸起处。

        失败过程（每行是 1Hz 采样）：
            +12.91  pose=(0.33,-0.02,-25deg)  bearing=-36.0  cmd_wz=-0.65  右转 ✓
            +13.96  pose=(1.09,-0.52,-32deg)  bearing=-34.2  cmd_wz=+0.56  左转 ✗
            +15.01  pose=(1.87,-0.83,  3deg)  bearing=-77.4  cmd_wz=+1.50  猛左转 ✗
            +16.06  pose=(2.44,-0.65, 49deg)  bearing=-131.7 无解开始
        即：目标一直在**右侧**，TEB 却从 t=2s 起持续左转，
        把车头从 -32° 拧到 +54°，一路顶到左侧墙上，然后彻底无解。

    ── 定位到是今天的哪个改动 ──
        今天动过 TEB 的四处，逐项核对：
        | 改动 | 是否可疑 |
        |---|---|
        | P43/P44 起步限流 | 否，P46 已整块删除 |
        | P45 via points (sep 0.3 / weight 20) | **是** |
        | P45 max_global_plan_lookahead_dist 拼写修正 -> 真生效 1.8 | **是** |
        | P47 via_points_ordered=True | **是** |
        | P48 max_vel_x 0.85 | 已单独回退 |

        两个"是"合起来就是今天最大的变化：
        **今天之前**：参数名是 max_global_plan_lookahead_distance（多了 "ance"），
                      TEB 不认识，实际一直用默认 **3.0**；
                      且 via points 全部未配置（禁用）。
        **今天之后**：前瞻真的变成 1.8（少 40%）+ via points 强行拉向路径点。

        机理：
          * 前瞻 1.8m 在走廊里看不到拐角之后的路径形状，
            轨迹初始化点不足，非完整约束(weight_kinematics_nh=1000) 下
            在狭窄处直接找不到可行解；
          * via points 又把局部轨迹往全局路径点方向硬拽，
            走廊本身窄（车宽 0.22m），拽偏一点就贴墙，
            进一步压缩可行解空间。

    ── 回退内容（回到今天之前的稳定状态 + 速度 1.2）──
    改动  navigation/config/teb_local_planner_params.yaml
        * 删除 global_plan_viapoint_sep: 0.3    -> 回到默认 -0.1（禁用）
        * 删除 weight_viapoint: 20             -> 回到默认 1.0
        * 删除 via_points_ordered: True        -> 回到默认 False
        * max_global_plan_lookahead_dist: 1.8 -> **3.0**
              （明确写成 3.0，等价于今天之前实际生效的默认值，
                比"改回拼错的名字让它失效"更清晰可控）

        保留不动（均为用户要求或今天之前就有的稳定值）：
            max_vel_x       1.152   ← 用户要求"速度1.2"
            max_vel_theta   1.5
            acc_lim_x       2.4
            acc_lim_theta   2.5
            weight_optimaltime 1.0
            weight_max_vel_x   2
            min_obstacle_dist  0.08
            weight_obstacle    50
            visualize          False

        今天其他改动也保留（与卡死无关，且各自已验证）：
            nav_takeover_max_dist 1.5（视觉接管门槛）
            localization.lua sampling_ratio 0 -> 1e-9（等价 0，仅消除日志刷屏）
            上一轮加的 [nav] pose 诊断日志（纯观测，无副作用）

    验证（dynparam 读取运行时真实值，决定性）
        max_vel_x                      1.152   ✓
        max_vel_theta                  1.5     ✓
        acc_lim_x                      2.4     ✓
        max_global_plan_lookahead_dist 3.0     ✓（关键：回到实效值）
        global_plan_viapoint_sep       -0.1    ✓（默认禁用）
        weight_viapoint                1.0     ✓（默认）
        via_points_ordered             False   ✓（默认）

        规划测试（发 goal，车不动）：
            全局路径 244 点，局部轨迹贴合 最大 0.097m / 平均 0.042m
            **"not feasible" 次数 = 0**  ← 回退前同样测试下会持续报
        刹车距离 0.276m <= 前瞻 3.0m ✓
        catkin_make 全量 0 error

    ── 教训（必须记住）──
        1) 一个"拼错的名字"可能一直在保护系统。修正拼写属于
           **改变行为**，不是"修正笔误"，必须当作功能变更来验证。
        2) 同一个问题上连续三次改规划器（P45/P46/P47）都没解决时，
           应当优先回退到"已知能跑"的版本，而不是继续叠加参数。
           本次回退后 "not feasible" 归零，而之前四轮都是 26~39 次。
        3) [nav] 的 pose 日志是本轮唯一有效的新信息 ——
           没有它就无法知道车卡在 (2.49,-0.60,54deg)，
           只能继续在相对量上猜。**诊断先行**比调参有用得多。

    ── "起步向右偏"仍未解决（明确记录，防止误以为已修）──
        本次只解决了"卡死"。回退后 TEB 恢复今天之前的跟随特性，
        即起步仍可能出现 -20°~-30° 的右偏（这是全局路径本身的方向，
        见 P47 的分析：路径前 2m 方向就是 -15°~-25°）。
        若仍觉得偏得多，下一步应在**不引入 via points** 的前提下
        单独研究（例如 global_plan_overwrite_orientation、或调整
        weight_kinematics_nh 让车允许横移），不要一次改多项。

    回退：
        cd /home/ubuntu/car01
        # 反向操作（恢复 P45/P47 的改动，仅在确需重试时使用）
        # 注意：重试时务必保持 max_global_plan_lookahead_dist >= 3.0
        git checkout -- src/navigation/config/teb_local_planner_params.yaml

[2026-12-02 P48] 找到"起步向右偏"的根本制约：固件的**耦合**速度约束
    （并附：本轮之后紧接着加了 [nav] pose 诊断日志，未单独记录条目；
      正是这条日志在 P50 中定位出了卡死点 (2.49,-0.60,54deg)）
    用户反馈：
        "查看最新运行记录，开始时还是那样向右偏"

    ── 先诚实记录一个被自己数据证伪的假设（P47）──
        P47 加了 via_points_ordered: True，理由是"默认 False 时 via point
        退化成无序吸引点、形不成走廊"。
        但做了 A/B 实测（dynamic_reconfigure 热切换，各发一次 goal，
        对比 TEB 的 local_plan 与 global_plan 贴合度）：
            ordered=True  : 平均偏离 0.047m，最大 0.103m
            ordered=False : 平均偏离 0.042m，最大 0.088m
        **两者基本一样** —— ordered 不是问题所在，静态场景下 TEB
        本来就贴着全局路径走。该假设被数据推翻。
        （ordered=True 保留：语义上更严格、无副作用，但不是本轮修复项。）

    ── 真正的问题：TEB 的命令超出固件的**耦合**约束 ──
        用户 P47 提供的固件约束不是"各轴独立限幅"，而是一个平面族：
            |vx| + |vy| + 204*|w| <= 1178.1   (mm/s, w 单位 rad/s)
        即 **vx 与 w 互相挤占**。反推"给定 vx 还剩多少转向能力"：
            vx=1.152 -> w <= (1178-1152)/204 = **0.13 rad/s**  <- 几乎无法转向
            vx=0.95  -> w <= 1.12 rad/s
            vx=0.85  -> w <= 1.61 rad/s
            vx=0     -> w <= 5.77 rad/s（另有 4.0 的独立上限）

        现场日志（83439bc4）里 TEB 实际命令：
            +24.05  cmd_vx=1.15  cmd_wz=-0.66  -> 1150+135=1285  超 9%
            +26.10  cmd_vx=1.15  cmd_wz=+1.29  -> 1150+263=1413  超 20%
            +28.10  cmd_vx=0.77  cmd_wz=-1.50  ->  770+306=1076  OK
        前两条被固件等比缩放，实际转向只有指令的 80~91%，
        且缩放比例随 wz 变化 -> 机器人的真实转向**跟不上 TEB 的预期**。

        完整因果链（日志时间线，相对启动）：
            +24.05  bearing=-35.1  cmd_wz=-0.66  travel=0.35   开始右转
            +25.05  bearing=-37.5  cmd_wz=+0.36  travel=1.20   方向开始反复
            +26.10  bearing=-82.5  cmd_vx=-0.08  cmd_wz=+1.29  倒退 + 猛左转
            +26.81  !!! TEB NOT FEASIBLE (Resetting planner)   无解 -> 重置
            +27.10  bearing=-118.2               travel=2.13   最差点
            +27.41  !!! TEB NOT FEASIBLE (Resetting planner)   再次重置
            +28.10  bearing=-87.9                               开始恢复
            +29.10  bearing=-36.6  cmd_wz=-1.50                 往回追
            +31.15  bearing=+18.7  cmd_wz=+0.68                 冲过头
        关键量化：dist 从 4.16 -> 4.36 -> 4.55 一路**变大**（越开越远），
        而 travel 一直在增加 —— 证实车确实朝反方向开走了。

        也就是说：**1.15 m/s 下机器人实际上几乎没有转向能力**，
        它只能"直着开过去"，TEB 发现偏离后加大 wz，更大程度被缩放，
        最终无解并重置，重置后产生倒退/猛打方向的乱动作 ——
        这正是"朝挡板墙开一段、再原地转圈绕过小墙"的观感来源。

    ── 修复：让最坏情况也落在固件约束内 ──
    改动  navigation/config/teb_local_planner_params.yaml
        * max_vel_x: 1.152 -> **0.85**
          校核（vx 与 wz 同时取上限的最坏情况）：
              850 + 204*1.5 = 1156 <= 1178.1   （余量 1.9%）
          即固件**永不缩放**，TEB 的期望与实际完全一致，跟踪误差消失。
          代价：直道极速 1.15 -> 0.85（-26%）。
          但这不是"变慢"，而是把"虚假的极速"换成"真实的可控性"：
              原来 1.15 时转向能力仅 0.13 rad/s，等于**开不动的快**；
              现在 0.85 时转向能力 1.61 rad/s，90° 弯才真的过得去。
          若场地以长直道为主、确实要更高极速，可改 0.95
          （vx/w 同时取满会超 10%，仅在大转向时轻微缩放，可接受）。

    验证
        1) 运行时真实值（dynparam，决定性）：
               max_vel_x 0.85 / max_vel_theta 1.5 / acc_lim_x 2.4
               via_points_ordered True / global_plan_viapoint_sep 0.3
               weight_viapoint 20.0 / max_global_plan_lookahead_dist 1.8
        2) 贴合度复测（发 goal 抓 local_plan vs global_plan）：
               改前 max_vel_x=1.152: 最大偏离 0.103m，平均 0.047m
               改后 max_vel_x=0.85 : 最大偏离 **0.057m**，平均 **0.031m**
           => 跟随精度反而**提升**（因为不再被固件缩放）。
        3) 刹车距离 0.85²/(2*2.4) = 0.151m <= lookahead 1.8m ✓
        4) 固件约束三种极端情形全部通过：
               最坏 vx满+w满 1156 OK / 纯直行 850 OK / 纯原地转 306 OK
        5) catkin_make 全量 0 error

    ── 方法学教训（本轮最值得记的一条）──
        P45/P46/P47 连续三轮都在"状态机层"打补丁
        （加限流、删限流、加 ordered），全都没解决。
        原因是**一直在软件里找软件的问题**，
        而这次的根因在**固件与规划器之间的能力假设不一致**：
        TEB 以为 vx 和 wz 可以独立取满，固件却让它们互相挤占。
        以后遇到"命令与执行不一致"的现象，应优先检查
        "规划器假设的能力" vs "执行器真实的能力"是否一致。

    下一轮要看
        1) 起步是否不再向右偏、能直接沿走廊直行 —— 主要验收点。
        2) 日志里 "trajectory is not feasible. Resetting planner" 是否消失。
           若仍出现，说明别处还有让 TEB 无解的原因（届时查障碍/位姿）。
        3) 若觉得直道太慢，把 max_vel_x 提到 0.95 试
           （代价：大转向时固件缩放约 10%）。
        4) 若出现"转弯冲过头"，可把 max_vel_theta 从 1.5 降到 1.2。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  max_vel_x: 0.85/  max_vel_x: 1.152/' src/navigation/config/teb_local_planner_params.yaml

[2026-12-02 P47] via points 仍不跟随的真因：漏了 via_points_ordered（+ 澄清"右偏"有多少是路径本身要求的）

    用户反馈：
        "查看最新运行记录，开始时还是那样向右偏"

    ── 第一步：确认 P45 的参数确实生效了 ──
        用 dynparam 读运行时内部值（83439bc4 那次的配置同源）：
            global_plan_viapoint_sep   0.3    ✓
            weight_viapoint            20.0   ✓
            max_global_plan_lookahead_dist 1.8 ✓
        参数没问题。但行为数据：
            +1.0s  bearing=-35.1°  cmd_wz=-0.66
            +2.0s  bearing=-37.5°  cmd_wz=+0.36
            +3.1s  bearing=-82.5°  cmd_vx=-0.08  wz=+1.29
            +4.1s  bearing=-118.2° wz=-0.75
            +5.1s  bearing=-87.9°  wz=-1.50
        与 P45 之前几乎一样 —— 说明"只开 sep/weight 不够"。

    ── 真因：via_points_ordered 默认 false ──
        用 dynparam 确认 TEB 内部值：
            via_points_ordered = False    ← 关键
        源码注释（teb_config.h）：
            bool via_points_ordered;  //!< If true, the planner adheres to
                                      //!< the order of via-points in the
                                      //!< storage container
        默认 false 的含义：
            每个轨迹位姿只关联到**最近的** via point，**不要求按顺序通过**。
        后果：
            * 车只要"靠近某些 via point"就满足约束；
            * 起步朝侧方漂过去，仍然贴近某个 via point，惩罚不增加；
            * via point 退化成"一堆吸引点"，**形不成走廊约束**。
        设为 True 后才会强制轨迹**依次通过**这些点，才是真正的"沿路径走"。

    改动1  navigation/config/teb_local_planner_params.yaml
        * 新增 via_points_ordered: True

    ── 第二步：澄清"向右偏"有多少是路径本身要求的（重要，避免误判）──
        抓取真实的 /move_base/NavfnROS/plan（244 点）并按累积距离采样：
            累积m   坐标            方向°   相对车头°
            0.27   (0.21,-0.10)   -19.9   -22.3
            0.80   (0.68,-0.34)   -24.7   -27.1
            1.60   (1.40,-0.68)   -24.9   -27.3
            2.35   (2.10,-0.96)   -24.0   -26.4
            2.62   (2.31,-1.12)   -25.3   -27.7
            3.40   (2.46,-1.87)   -36.7   -39.1
            4.47   (2.67,-2.93)   -47.2   -49.6
            6.10   (3.01,-4.50)   -55.9   -58.3

        反推车头朝向（用首帧 bearing=-58.0 与 B 点方位 -55.6°）：
            yaw ≈ +2.4°（map 系）

        => **全局路径起步阶段本身就要求向右约 27°**，
           并一直保持到约 2.4m 后才逐渐加大到 58°。
        也就是说：
            * 起步"向右偏"有 27° 是**路径要求**，不是 bug；
            * 该纠正的是"偏得远超 27°"（实测甩到 -118°）。

        逐点核对"若沿路径行驶，bearing 应为多少"vs 实际观测
        （注意：沿路径行驶时车头朝向也在变，必须用路径方向算，不能固定用初始 yaw）：
            dist  实际bearing   沿路径应为   判断
            5.37    -35.1°      -36.8°      ✓ 吻合
            4.62    -37.5°      -36.7°      ✓ 吻合
            4.16    -82.5°     约 -46°      ✗ 偏 36°
            4.36   -118.2°     约 -40°      ✗ 偏 78°
            4.31    -36.6°     约 -45°      ✓ 已拉回
        => **前 2 秒其实完全在路径上**，问题集中在 t≈2.5~5s 的剧烈摆头。
           用户"一开始就右偏"的观感，部分来自路径确实要求右转，
           部分来自紧随其后的过度甩头。

    ── 顺带排除：不是静态障碍推挤 ──
        用 /move_base/global_costmap/costmap 沿 12 个路径点逐点查代价：
            全部为 0（空闲），3x3 邻域最小值也是 0。
        => 全局路径完全在自由空间，TEB 不是因为躲静态障碍才偏。
        （若现场挡板是**临时摆放、不在建图里**，则会由 2.5m 激光
          写进 obstacle_layer 触发绕行 —— 这一点需要现场确认。）

    验证
        catkin_make           0 error
        teb params YAML       解析通过
        运行时确认（dynparam）：
            global_plan_viapoint_sep   0.3
            weight_viapoint            20.0
            via_points_ordered         True   ← 本轮新增
        真实全局路径抓取（244 点）与代价查询如上。

    下一轮要看
        1) 起步是否只在路径要求的 ~27° 内偏，不再甩到 -80°/-118°。
           （判据：[nav] 的 bearing 应与"沿路径应有的 bearing"逐帧接近，
             而不是单纯看它是否为负 —— 负值是正常的。）
        2) 若仍然甩头，且现场确认转弯处有"临时摆放的挡板"不在建图里，
           那属于"全局规划看不到、只有局部激光能看到"的情况，
           届时应该提高 weight_viapoint（20 -> 40）让它更贴路径，
           或把 move_base 的 planner_frequency 从 1.0 提到 2.0
           让全局路径更快把挡板纳入。
        3) 现场可用 RViz 直观确认是否在跟随路径：
           把 teb 参数 visualize 改为 True 重启，
           RViz 添加 Path 话题 /move_base/TebLocalPlannerROS/via_points。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  via_points_ordered: True/  via_points_ordered: False/' src/navigation/config/teb_local_planner_params.yaml

[2026-12-02 P46] 删除"起步朝向保护"限流补丁（启用 via points 后已成假阳性）

    用户反馈：
        "那个限流补丁删掉了吗，现在完全没用了吧，清理掉"

    ── 判断：不只是"没用"，而是**已经有害** ──
        P43/P44 加这个补丁的前提是：TEB 不跟随全局路径，
        会朝偏差那一侧画大弧线。于是用"到 B 点的方位角(bearing)"作为
        "是否朝错方向"的代理指标，方位角大就压低 vx。

        P45 启用 via points（global_plan_viapoint_sep=0.3,
        weight_viapoint=20）后，TEB 已经真正沿全局路径走，
        **这个代理指标失效了**：
            * bearing 量的是"到 B 点"的方向；
            * 而全局路径是先沿走廊直行、再转 90°；
            * 起步时 B 点在侧方 55°，即使车**完全正确地沿路径直行**，
              bearing 依然是 55°；
            * 于是补丁会误判"方向错"并削速 —— **假阳性**。
        即：正确行驶时反而被拖慢。留着只有坏处，必须删。

    ── 清理内容 ──
    改动1  decision/src/race_state_machine_node.cpp
        * 删除 NAVIGATING 分支里整块限流逻辑
          （原 `geometry_msgs::Twist cmd = nav_vel_;` + bearing 削速），
          恢复为 `publishAuto(nav_vel_)` 直接转发 TEB 速度
        * 删除三项参数读取：
              nav_startup_guard_time / nav_vx_guard_angle_deg /
              nav_vx_guard_min_scale
          以及 `nav_vx_guard_angle_ * M_PI / 180.0` 的度->弧度换算
        * 删除三个成员变量
        * 删除 NAVIGATING 里已无使用者的 bearing 计算
          （dist_to_goal 保留 —— 视觉接管门槛 nav_takeover_max_dist 仍在用；
            [nav] 诊断日志会自己算一份 bearing，不受影响）

    改动2  decision/launch/race.launch
        * 删除 nav_startup_guard_time: 1.0 / nav_vx_guard_angle_deg: 45.0 /
          nav_vx_guard_min_scale: 0.70

    保留（有意为之）
        * nav_takeover_max_dist: 1.5 —— 这是 P43 加的**另一个**机制
          （导航→视觉接管的距离门槛），仍在起作用，与起步限流无关。
        * 原地的说明性注释：在两处简要记录了"为什么删"，
          避免以后有人看到历史 CHANGELOG 又把它加回来。

    验证
        catkin_make --pkg decision      0 error，且无"未使用变量"警告
        catkin_make（全量）             0 error
        race.launch                     XML 解析通过
        roslaunch --dump-params         参数服务器上已无这三个参数：
            /race_state_machine/nav_takeover_max_dist: 1.5   ← 保留
            /race_state_machine/nav_cmd_timeout: 0.5         ← 原有
        vision_control gtest            29 + 18 + 14 全 PASSED
        全库 grep：
            grep -rn "nav_startup_guard|nav_vx_guard" src/
          仅剩两处"说明为什么删除"的注释，无任何代码/参数残留。

    当前导航链路（清理后）
        move_base/TEB  →  /cmd_vel_nav
          ↓ 状态机 NAVIGATING 只做三件事（不再改速度）：
             1) 超时/abort 检查
             2) 视觉抢占判定（需 pose 距离 <= 1.5m 且目标稳定 0.4s）
             3) 原样转发 TEB 速度
          ↓  /cmd_vel_auto → arbiter → laser_safety → /cmd_vel
        即"起步朝墙"完全交给 TEB 的 via points 约束处理，
        状态机不再做任何速度干预。

[2026-12-02 P45] 根治"起步朝墙"：启用 TEB via points 让局部规划真正跟随全局路径

    用户反馈：
        "现在启动后还是会向右偏，朝向转弯处的挡板墙开去，会导致还要原地转圈
         去绕过这个小墙再原地转来转那个90度的弯，之前的运行有时候一开始就有
         规划好的全局路径，车会直接直行然后转弯，有时候也会这样先向有偏，
         但是现在速度快了这个影响会大一些，有没有什么好的解决办法"

    ── 关键线索就在用户的话里 ──
        "有时候一开始就有规划好的全局路径，车会直接直行然后转弯"
        —— 说明全局路径是对的，问题在 TEB 有没有"跟随"它。

    ── 根因：TEB 从未被配置为跟随全局路径 ──
        TEB 是**自由空间优化器**：它只最小化「时间 + 障碍间距 + 运动学约束」，
        全局路径只告诉它"终点在哪"，**完全不约束"怎么走"**。
        让它跟随全局路径靠的是 via points 机制（从路径上等距取点作为软约束）。

        查证 TEB 默认值
        （/opt/ros/noetic/include/teb_local_planner/
          TebLocalPlannerReconfigureConfig.h）：
            __default__.global_plan_viapoint_sep = -0.1;  // 负值 = **禁用**
            __default__.weight_viapoint          = 1.0;
        本工程此前**从未配置这两项**，即 TEB 一直在完全忽略全局路径形状。

        这精确解释了现场的**间歇性**：
          * 障碍物分布恰好把轨迹"挤"到正确方向 -> 直行然后正常转弯 ✓
          * 起步处空间开阔 -> 无约束，TEB 倾向"用时最短的大弧线"
            -> 朝一侧兜过去、朝挡板墙开 ✗
          * 速度提到 1.152 后，同样的错误弧线走得距离更长 -> 影响被放大
        也与"有时候...有时候"的随机性完全吻合（取决于障碍分布）。

        注意：此前几轮加的 weight_optimaltime 2.0->1.0、weight_max_vel_x 4->2、
        以及 state machine 里的"起步限流"，都只是在**削弱画弧的动机**，
        属于治标；真正缺的是"约束它沿路径走"这一项。

    ── 决定性验证方法（本轮首次使用）──
        读取 TEB 的 dynamic_reconfigure 真实内部值：
            rosrun dynamic_reconfigure dynparam get /move_base/TebLocalPlannerROS
        这比看 rosout 日志可靠得多 —— 它直接反映 optimizer 实际在用的参数。

    ── 顺带查出一个长期存在的真 bug：前瞻距离参数名拼错 ──
        dynparam 输出里是：
            'max_global_plan_lookahead_dist': 3.0
        而我们的 YAML 写的是：
            max_global_plan_lookahead_distance: 1.8   ← 多了 "ance"
        **参数名不匹配，TEB 根本不读它** ——
        即 1.8/2.5/2.8 这些历史设置**从未生效，一直用的是默认 3.0**。

        这也回头解释了历史 P24 记录的"3.0 时优化变量增加、角速度指令断续"：
        当时以为改到了 2.5/2.8，实际一直跑在 3.0，所以调整毫无效果。

    改动1  navigation/config/teb_local_planner_params.yaml
        * 新增 global_plan_viapoint_sep: 0.3
              每 0.3m 从全局路径取一个 via point。
              太密（0.1）-> 优化变量暴涨，Pi 4B 算不动；
              太疏（1.0）-> 走廊里几乎取不到点，等于没设；
              0.3 在 1.8m 前瞻内约取 6 个点，足够把"沿走廊直行"约束住。
        * 新增 weight_viapoint: 20
              跟随权重，需明显压过反向拉力：
                  weight_optimaltime 1.0（想走最短时间）
                  weight_max_vel_x   2  （想跑满速）
                  weight_obstacle    50 （只在靠近障碍时起作用）
              20 是 TEB 社区常用量级（默认 1.0 几乎无效果）。
              若出现"为贴路径而蹭墙"-> 降到 10；若仍不跟随 -> 加到 30。
        * 修正 max_global_plan_lookahead_distance -> max_global_plan_lookahead_dist
              值保持 1.8（原设计意图），**本次首次真正生效**。
              刹车距离 1.152²/(2*2.4)=0.277m，1.8m 是它的 6.5 倍，足够。
              若现场出现"直角弯前瞻不够、冲过头再倒车"，改回 3.0。
              不变量：lookahead(1.8) > viapoint_sep(0.3) ✓

        * 未动 global_plan_overwrite_orientation（保持默认 true）
              设为 false 会用全局路径朝向作为局部目标朝向，
              对非完整约束的车能强制"沿路径朝向"，但也可能因全局路径
              小幅锯齿而产生抖动。先用 via points 试，不够再动。

    验证（用 dynparam 读取 TEB 内部真实值，决定性）
        global_plan_viapoint_sep        0.3    ✓（默认 -0.1 = 禁用）
        weight_viapoint                 20.0   ✓（默认 1.0）
        max_global_plan_lookahead_dist  1.8    ✓（此前一直是默认 3.0）
        weight_obstacle                 50.0
        weight_optimaltime              1.0

        全局路径本身确认正常（发 goal 后抓取）：
            /move_base/NavfnROS/plan 收到 244 个点
            首点 (-0.06,-0.03)  第6点 (0.08,-0.06)  末点 (3.09,-4.53)
            action state = ACTIVE
        => 数据源没问题（路径正确），缺的只是"跟随约束"，现在补上了。

        catkin_make          0 error
        move_base.launch     XML 解析通过
        teb params YAML      解析通过

    说明：验证 via points 时临时把 visualize 设为 True，
        发现 TEB 0.9.1 里 via_points 话题仍不发布（受其他条件控制），
        故改用 dynparam 读取内部值作为决定性证据。
        visualize 已恢复 False（True 会额外发 markers，Pi 4B 有 CPU 开销）。

        现场如需用 RViz 直观确认是否在跟随路径：
            把 visualize 改为 True 重启，
            RViz 添加 Path 话题 /move_base/TebLocalPlannerROS/via_points。

    下一轮要看
        1) 起步是否不再朝墙偏、而是沿全局路径直行 —— 这是主要验收点。
        2) [nav] 日志里 bearing_deg 是否单调收敛（不再先恶化到 -80°/-104°）。
        3) 直角弯是否仍然正常（前瞻从实效 3.0 变成真的 1.8，可能影响过弯）。
           若出现过弯冲过头/倒车，先把 max_global_plan_lookahead_dist 改回 3.0。
        4) 若出现"为贴路径而蹭墙"（viapoint 压过 obstacle），
           把 weight_viapoint 从 20 降到 10。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  global_plan_viapoint_sep: 0.3/  global_plan_viapoint_sep: -0.1/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  weight_viapoint: 20/  weight_viapoint: 1.0/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  max_global_plan_lookahead_dist: 1.8/  max_global_plan_lookahead_dist: 3.0/' src/navigation/config/teb_local_planner_params.yaml

[2026-12-02 P44] 起步保护改成轻量版（1s / 45° 死区 / 只削 7%）+ 明确 2m 参照 B 点

    用户反馈：
        "起步那个问题对时间影响不大，而且3s太久了，能不能就在刚启动1s左右的
         时间限制下方向让他较大速度向前（一个角度范围都可以），不要太过于干预，
         正确路径1s左右也就出来了；现在的剩余距离2m是距离哪里的2m，
         B点还是终点墙，用B点判断距离更稳妥吧"

    ================ 问题1：起步保护太激进 ================

    P43 的版本是 3s 窗口 / 25° 死区 / 0.30 下限 / cos 曲线，
    在 55° 时把 vx 从 1.15 砍到 0.66（降 43%）。用户判断这属于过度干预：
    时间影响不大，且 TEB 大约 1s 就给出正确路径了。

    改动1  decision/src/race_state_machine_node.cpp + decision/launch/race.launch
        * nav_startup_guard_time   3.0  -> 1.0
              TEB 约 1s 就出正确路径，更长的窗口只是白白压速。
        * nav_vx_guard_angle_deg  25.0  -> 45.0
              45° 以内完全不干预，正常行驶全速。
        * nav_vx_guard_min_scale  0.30  -> 0.70
              只做轻微削峰，不再把速度砍到 1/3。
        * 曲线由 cos 改为"死区 + 90° 处收敛到下限"的线性过渡，
          避免 45° 边界处从 1.0 突变到 0.70（cos 在边界会跳）。

        新曲线（TEB 请求 1.15 m/s，脚本实算）：
            方位角  0~45°  -> 1.00   1.15 m/s（不干预）
                    55°    -> 0.93   1.07 m/s
                    70°    -> 0.83   0.96 m/s
                    90°+   -> 0.70   0.80 m/s
        对比 P43：55° 场景从"降 43%"变成"降 7%"。

        wz 仍完全由 TEB 决定，不干预。

    ── 必须说清的一点 ──
        这么温和的设置只能**部分**缓解"朝墙开"：55° 时只削 7%，
        预期起步走偏的距离只从 2.4m 缩到 ~2.2m，改善有限。
        真正的根治要让 TEB 显式跟随全局路径（改规划器行为），
        不在本轮范围。若现场仍觉得冲太远，正确做法是：
            nav_startup_guard_time 降到 0.6，或 min_scale 降到 0.55，
        而**不是**把窗口加长 —— 加长只会拖慢整体。

    ================ 问题2：2m 到底是谁的距离 ================

    ── 回答：参照点是 B 点（预备点），不是终点墙 ──
        代码链路确认：
            race_state_machine_node.cpp:78
                waypoint_sub_ = nh_.subscribe("/vision_start_point", ...)
            waypoints_saver.py:38
                self.pub = rospy.Publisher("/vision_start_point", ..., latch=True)
            waypoints_saver.py:91
                pose = validate_pose_dict(doc["vision_start_point"])
        即 waypoint_ 就是 vision_point.yaml 里的 vision_start_point，
        也就是建图时按 B 键保存、随地图 bundle 版本化的**预备点**。
        所以 dist_to_goal = 到 B 点的地图坐标距离。

        用户判断"用 B 点更稳妥"是对的，理由：
          * B 点是建图时人工标定的固定地图坐标，不随现场摆位漂移；
          * "视觉接管"本质就是抄近路去 B 点，两者可直接比较；
          * 若改用终点墙距离，得依赖视觉/雷达估计，反而不确定。

        改动2  仅补充文档（无逻辑改动）
            * race_state_machine_node.cpp 接管门槛处写明参照点
            * race.launch 对应参数注释写明参照点

            nav_takeover_max_dist 语义澄清：
                2.0        = 距 B 点 2m 内才允许接管（当前值）
                设很大(99) = 几乎总是允许接管（退回 P43 之前的旧行为）
                0          = 禁用导航中接管

    改动3  成员默认值同步更新（与 launch 保持一致，防止参数缺失时行为不一致）
        * nav_startup_guard_time_{1.0}
        * nav_vx_guard_angle_{0.785}   // 45°
        * nav_vx_guard_min_scale_{0.70}
        * pnh_.param 的默认值同样更新

    验证
        catkin_make --pkg decision        0 error
        catkin_make（全量）               0 error
        race.launch                       XML 解析通过
        参数落地（roslaunch --dump-params）：
            /race_state_machine/nav_takeover_max_dist:   2.0
            /race_state_machine/nav_startup_guard_time:  1.0
            /race_state_machine/nav_vx_guard_angle_deg:  45.0
            /race_state_machine/nav_vx_guard_min_scale:  0.7
        曲线数值用脚本独立验算过，与注释一致
        （初版注释里 55° 写成 0.89/1.02，实际是 0.93/1.07，已修正）。

    下一轮要看
        1) [nav] 起步段 cmd_vx 在 bearing>45° 时是否变成 ~1.07（而不是 1.15），
           1s 之后是否立刻恢复到 1.15 不再干预。
        2) 朝墙开的距离有没有缩短 —— 若基本没变（预期如此），
           说明需要动 TEB 的路径跟随，届时应作为独立议题评估。
        3) 接管时刻的 dist 是否稳定在 2.0 附近（说明门槛在起作用），
           以及是否还出现"远处停下转圈"。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^            nav_startup_guard_time: 1.0/            nav_startup_guard_time: 3.0/' src/decision/launch/race.launch
        sed -i 's/^            nav_vx_guard_angle_deg: 45.0/            nav_vx_guard_angle_deg: 25.0/' src/decision/launch/race.launch
        sed -i 's/^            nav_vx_guard_min_scale: 0.70/            nav_vx_guard_min_scale: 0.30/' src/decision/launch/race.launch
        catkin_make --pkg decision

[2026-12-02 P43] 修"远处接管导致停下转圈" + 起步朝向保护 + cartographer 日志刷屏

    用户反馈：
        "查看最新一次运行，现在速度是开到1.2了吧，为什么启动后又沿着直线路径
         先向墙开了一段，随后按路径前进后又再导航一半距离终点较远的地方停下
         开始原地转圈，转了一阵又向终点开过去"

    ── 速度确认 ──
        TEB max_vel_x = 1.152（固件 1.2 留 4% 余量避免长期饱和），
        日志 [nav] 实测 cmd_vx=1.15 —— 与"底盘开到 1.2"匹配。

    ── 日志实测（a059fa40，今天 15:18 那次） ──
        [nav] 起步段：
            +25.18  bearing=-55.5°  cmd_vx=0.00  cmd_wz= 0.00  travel=0.00
            +26.23  bearing=-34.0°  cmd_vx=1.15  cmd_wz=-0.50  travel=0.34
            +27.23  bearing=-35.7°  cmd_vx=1.15  cmd_wz=+0.44  travel=1.21
            +28.28  bearing=-82.3°  cmd_vx=1.15  cmd_wz=+1.04  travel=1.89
            +29.28  bearing=-104.6° cmd_vx=0.99  cmd_wz=-1.50  travel=2.43
            +31.33  bearing=-2.0°   cmd_vx=1.15  cmd_wz= 0.00  travel=3.21

        两个问题一目了然：
        1) **朝墙开**：车以 1.15 m/s 满速前进，而目标在侧方 34~104°；
           +27.23 目标在右 35.7° 却给了 cmd_wz=+0.44（左转，方向相反），
           于是 bearing 从 -34° 恶化到 -104°，走了 2.4m 才开始真正转向。
        2) **远处停下转圈**：+31.38 就切进 VISUAL，此时只走了 3.21m
           （起点 5.49m，**还剩 3.79m**）。接管后 16 秒里
           [vis] 的 area/ce 完全不变（0.0041 / -0.483），
           说明 /vision/target 根本没新消息，车 speed 恒为 0 ->
           超时回 SEARCHING 原地转 -> 转几圈又看到 -> 再接管 -> 再丢。

    ================ 问题1：起步朝墙（TEB 画大弧线） ================

    这是 TEB 自由空间优化的固有行为：它不显式跟随全局路径方向，
    对"静止 + 朝向偏差大"的场景，**画大弧线比"先转再走"用时更短**，
    而弧线就是朝偏差那一侧兜过去。P39 已把 weight_optimaltime 2.0->1.0、
    weight_max_vel_x 4->2 缓解，但没有根除 —— bearing 仍会先恶化。

    改动1  decision/src/race_state_machine_node.cpp —— 起步朝向保护
        不重写控制器，只做**限流保护**：
            * 仅 goal 发出后 nav_startup_guard_time(3s) 内生效
            * 仅当 |bearing| > nav_vx_guard_angle_(25°) 时
            * vx *= max(nav_vx_guard_min_scale(0.30), cos(bearing))
        语义：**只按"朝向与目标一致"的比例前进**。
        实测曲线（TEB 请求 1.15 m/s）：
            方位角   系数   实际 vx
             0~25°   1.00    1.15   （正常行驶，不干预）
              34°    0.83    0.95
              55°    0.57    0.66   （本次起步场景，明显降速）
              82°    0.30    0.34
             90°+    0.30    0.34   （压到下限，迫使先转）
        wz 完全由 TEB 决定，不干预。
        只作用于起步窗口，直路与转弯（通常在 3s 之后）不受影响。
        用 cos 而不是线性插值：线性插值在 55° 只能降 5%，太温和；
        cos 有清晰的物理含义（朝向一致的分量），且 55° 就能降 43%。

    ================ 问题2：远处接管导致停下转圈 ================

    根因：`allow_visual_during_navigation` 的接管条件**只看目标稳定 0.4s**，
    完全不看距离、也不看目标大小。

    现场证据（同一段日志）：
        * 3.79m 处接管时，纸的像素面积只有 **193px**，而 min_area=180
          —— 刚好在检测边缘
        * 同期 blue_detector 日志："候选=1 面积不足=1"（看得到但面积不够）
        * 接管后 [vis] 的 area/ce 完全不变 16 秒 = target 断流，车 speed=0

    结论：**在太远的地方接管，检测不可靠，接管反而是负收益**
    —— 不如让 TEB 先把车带到检测可靠的近距离。

    改动2  decision/src/race_state_machine_node.cpp
        * 新增 nav_takeover_max_dist（默认 2.0m）：
          NAVIGATING 里先算 dist_to_goal，只有 <= 该值才允许视觉接管。
          用**几何距离**而不是 area 做判据：dist 来自 TF，稳定可预测；
          area 依赖纸大小与相机俯仰，容易漂移。
        * pose 取不到时（pose_ok=false）不阻塞接管，避免因 TF 抖动卡死。

    改动3  decision/launch/race.launch
        * 新增 nav_takeover_max_dist: 2.0
        * 新增 nav_startup_guard_time: 3.0
        * 新增 nav_vx_guard_angle_deg: 25.0（内部换算成弧度）
        * 新增 nav_vx_guard_min_scale: 0.30

    ================ 问题3：cartographer 日志刷屏（顺带查出） ================

    统计该次运行：
        "FixedRatioSampler is dropping all data." 共 **8218 条**，
        平均 101 条/秒，峰值 **418 条/秒**。

    这是我之前在 P6 把采样率设为 0 埋下的坑。
    源码（cartographer/common/fixed_ratio_sampler.cc:26）：
        LOG_IF(WARNING, ratio == 0.) << "FixedRatioSampler is dropping all data.";
    **只有精确等于 0 才打印**，而该采样器在每次匹配尝试时会被构造。

    后果：rosout.log 暴涨、磁盘 IO 抖动、其他节点的日志被淹
    （这也是之前"日志变问号"的一个诱因）。

    改动4  robot_slam/config/localization.lua
        * POSE_GRAPH.global_sampling_ratio      0 -> 1e-9
        * POSE_GRAPH.constraint_builder.sampling_ratio  0 -> 1e-9

        为什么 1e-9 等价于 0：Pulse() 的判据是
            num_samples_ / num_pulses_ < ratio_
        要累积 10 亿次脉冲才可能采到一次 —— 实际效果与 0 完全相同
        （永不采样，跨轨迹全局约束仍然关闭），但不再触发那条警告。

    验证
        catkin_make                       0 error
        race.launch / vision.launch /
        bringup.launch                    XML 解析通过
        vision_control gtest              29 + 18 + 14 全 PASSED
        参数落地（roslaunch --dump-params 确认）：
            /race_state_machine/nav_takeover_max_dist:     2.0
            /race_state_machine/nav_startup_guard_time:    3.0
            /race_state_machine/nav_vx_guard_angle_deg:    25.0
            /race_state_machine/nav_vx_guard_min_scale:    0.3
        test_safety_isolated.py           1 failed（KeyError('final')）
            -> **既有偶发竞态**，P35 已记录：节点在测试订阅前就把唯一一条
               零速消息发完了。本次会话**完全没有触碰**
               laser_safety_node.cpp 与相关配置（该文件的改动来自 P34/P35，
               当时已验证 50/50）；当前 load average 1.74 偏高更容易触发。

    待现场验证
        cartographer 刷屏的修复是从源码确定的（LOG_IF 条件），
        但需要实跑确认日志量真的降下来：
            grep -c "dropping all data" ~/.ros/log/latest/rosout.log
        预期接近 0（改动前每次运行数千条）。

    下一轮要看
        1) [nav] 起步段 cmd_vx 是否不再恒为 1.15，而是随 bearing 变化；
           bearing 是否单调收敛（不再恶化到 -82°/-104°）。
        2) 是否还在"导航一半就停下转圈"。若仍在，看接管时的 dist 值 ——
           若 dist 已经 <= 2.0 仍出问题，说明 2.0 仍太远，降到 1.5。
        3) 若起步感觉"发肉"（3 秒内太慢），把 nav_startup_guard_time 降到 2.0
           或 nav_vx_guard_angle_deg 提到 35。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^POSE_GRAPH.global_sampling_ratio = 1e-9/POSE_GRAPH.global_sampling_ratio = 0/' src/robot_slam/config/localization.lua
        sed -i 's/^POSE_GRAPH.constraint_builder.sampling_ratio = 1e-9/POSE_GRAPH.constraint_builder.sampling_ratio = 0/' src/robot_slam/config/localization.lua
        git checkout -- src/decision/src/race_state_machine_node.cpp src/decision/launch/race.launch
        catkin_make --pkg decision

[2026-11-30 P42] 跟随固件 vx 1.2 + 查出并修掉末段"2s 慢微调"的真正死结

    用户反馈：
        "上两次launch转弯地方都不错，现在底盘的vx开到1.2了，你也改到一个
         对应的合适数值；视觉最后阶段还是有2s左右的慢微调，能不能再快，
         现在视觉的一阶段还是横向速度不够导致微调时间长；
         未调可以让最后的停车条件稍微宽松些，减少微调时间"

    ================ 问题1：跟随固件 vx 1.2 ================

    改动1  navigation/config/teb_local_planner_params.yaml
        * max_vel_x 0.95 -> 1.152（固件 1.2，留 4% 余量避免长期饱和）
        * acc_lim_x 2.0 -> 2.4（固件允许 6.0，占 40%）
        刹车校核：1.152²/(2*2.4) = 0.277m  <=  lookahead 1.8m  ✓

    改动2  robot_bringup/launch/bringup.launch
        * laser_safety max_vx 1.0 -> 1.2（与 TEB 口径一致）

    改动3  vision_control/launch/vision.launch
        * max_vx 0.90 -> 1.15

        顺带算清了固件的**联合约束**（这点很重要，之前没写进注释）：
            |vx| + |vy| + 204|w| <= 1178.1
        所以三个量**不能同时拉满**：
            场景                     需求      结果
            直行 vx=1.15             1150      OK
            45° 斜行 0.813/0.813     1627      超 38%（固件等比缩放）
        斜行超限是已知且**可接受**的：固件保持方向等比缩放，
        效果就是"斜行最快 0.833 m/s"，这是麦轮的机械上限，不是软件能突破的。

    ================ 问题2：一阶段横向速度不够 ================

    日志实测（a8c65610 那次）：
        +0.26s   cmd_vx=0.124  cmd_vy=0.266  -> 合成只有 0.293 m/s
        +10.60s  cmd_vx=0.844  cmd_vy=0.313  -> 合成 0.90 m/s
    即起步后相当长时间合成速度只爬到 0.3 左右。

    成因：P38 把限幅器改成"保方向的标量限幅"后，
        a_max = min(accel_x/|ux|, accel_y/|uy|)
    两轴都是 1.80 时 a_max 也只有 1.8，爬升慢。

    改动4  vision_control/launch/vision.launch
        * accel_x / accel_y 1.80 -> 2.40
              a_max 提升 33%，到可用速度的时间 ~0.5s -> ~0.37s。
              固件允许 6.0，2.4 只占 40%。
              刹车校核 1.15²/(2*2.40) = 0.276m，远小于减速带宽。
        * aim_lateral_gain 1.15 -> 1.35
              麦轮横移实际可达 vy 明显低于指令值，导致实际行进角 < 目标方位角、
              方位角收敛慢。1.35 让指令角再大约 17%，把修正量摊到速度更高的
              一阶段，而不是全压到最后靠低效横移去磨。
              风险：若出现"横向来回摆/冲过头"，退回 1.15。

    ================ 问题3：末段 2s 慢微调（本轮最重要的发现） ================

    ── 先说结论：不是"微调慢"，是**根本判不到达** ──
        日志（a8c65610）末段：
            +15.75  ce= 0.341  area=0.2386  cmd_vx=-0.013  clear=0.20  TRACKING
            +16.80  ce= 0.159  area=0.5318  cmd_vx=-0.017  clear=0.20  TRACKING
            +17.80  ce=-0.107  area=0.0033  cmd_vx=-0.023  clear=0.22  TRACKING
        注意 +16.80：area 已 0.53（远超 target_area 0.15）、ce 0.159（在旧容差
        0.18 内）——按说该宣告 ALIGNED/REACHED 了，却仍停在 TRACKING。

    ── 根因（代码级） ──
        servo_geometry.h:222   distance_error = wall.distance - standoff
        车冲过 stop 线后停在净空 0.20m，而 standoff=0.45：
            distance_error = 0.20 - 0.45 = **-0.25**（负 = 太近）
        servo_geometry.h:414   at_distance 要求
            distance_error <= distance_tolerance(0.12)
            且 distance_error >= -inward_tolerance
        其中 inward_tolerance = max(distance_tolerance, reverse_deadband)
                              = max(0.12, **0.10**) = 0.12
        于是 -0.25 < -0.12 -> **at_distance 永远为假** -> 永远宣告不了 REACHED。
        车只能按 max_reverse(0.03 m/s) 慢慢后退，退 0.25m 需要 **8 秒**，
        期间还在左右摆 —— 这就是"最后 2s 甚至更久的慢微调"。

        也就是说：`reverse_deadband` 这个"允许过冲不后退"的旋钮
        原本就有，但 0.10 太小，覆盖不了实际的过冲量（0.25m）。

    改动5  vision_control/launch/vision.launch
        * reverse_deadband 0.10 -> 0.30
              使 -0.25 >= -0.30 成立，当场宣告 REACHED。
              合法性核算（REQUEST 规则）：终点区 0.8x0.8m、车 0.35x0.22m、
              只需 2/3 投影在区内 -> **纵深可偏 34cm**，
              接受 30cm 过冲余量充足（且比规则仍严）。

    改动6  vision_control/src/visual_servo_node.cpp
        * reverse_deadband 校验上限 0.20 -> 0.40
              原来卡在 0.20，即使配置 0.30 也会被判参数无效而拒绝启动。
              这一处不改，改动5 是无效的（很容易漏）。

    改动7  vision_control/launch/vision.launch —— 一并放宽另两个到位容差
        * distance_tolerance 0.08 -> 0.12（纵深 12cm，规则允许 34cm）
        * center_tolerance   0.18 -> 0.28
              对应横向约：standoff 0.45m 处 ce=0.28 -> 约 7.3cm
              （规则允许 36cm，仍严 5 倍）
        这三个容差合起来才构成"停车条件放宽"，
        单改一个都还是在别处卡住。

    验证（脚本核对了过冲场景的判定表）
        clear(m)  distance_error  旧(deadband 0.10)     新(deadband 0.30)
        0.45       0.00            REACHED              REACHED
        0.35      -0.10            REACHED              REACHED
        0.30      -0.15            **微调卡住**          REACHED
        0.25      -0.20            **微调卡住**          REACHED
        0.20      -0.25            **微调卡住**          REACHED
        0.15      -0.30            **微调卡住**          微调卡住（真过冲）
        => 原先卡在 0.20~0.30 这个最常见区间的情况全部消除。

        catkin_make                  0 error
        vision_control gtest         29 + 18 + 14 全 PASSED
            （含 WallParkMachine.DrivesBackWhenPastParkingPoint、
              CenterPhaseMovesLateralOnly 等与容差相关的用例）
        vision.launch / bringup.launch XML 解析通过

    最终参数
        TEB:      max_vel_x 1.152  acc_lim_x 2.4
                  max_vel_theta 1.5  acc_lim_theta 2.5
        safety:   max_vx 1.2  max_vy 1.0  max_wz 2.5
        vision:   max_vx 1.15  max_vy 0.90
                  accel_x/y 2.40  kp_y 0.55  aim_lateral_gain 1.35
                  distance_tolerance 0.12  center_tolerance 0.28
                  reverse_deadband 0.30

    下一轮要看的
        1) [vis] 末段是否在 area 达标 + ce 在容差内后的 0.35s 稳定时间内
           就出现 REACHED，而不是继续磨。
        2) 一阶段起步 1s 内合成速度是否已上到 0.7+（原来只有 0.3）。
        3) 若出现"横向来回摆"，把 aim_lateral_gain 从 1.35 退回 1.15。
        4) 若出现"停得太靠前/太靠后"，调 reverse_deadband 或
           distance_tolerance —— 但不要低于这次的值，否则又会卡住。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  max_vel_x: 1.152/  max_vel_x: 0.95/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  acc_lim_x: 2.4/  acc_lim_x: 2.0/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/name="max_vx" value="1.2"/name="max_vx" value="1.0"/' src/robot_bringup/launch/bringup.launch
        sed -i 's/^            reverse_deadband: 0.30/            reverse_deadband: 0.10/' src/vision_control/launch/vision.launch
        sed -i 's/^            distance_tolerance: 0.12/            distance_tolerance: 0.08/' src/vision_control/launch/vision.launch
        sed -i 's/^            center_tolerance: 0.28/            center_tolerance: 0.18/' src/vision_control/launch/vision.launch
        sed -i 's/^            aim_lateral_gain: 1.35/            aim_lateral_gain: 1.15/' src/vision_control/launch/vision.launch
        sed -i 's/^            accel_x: 2.40/            accel_x: 1.80/' src/vision_control/launch/vision.launch
        sed -i 's/^            accel_y: 2.40/            accel_y: 1.80/' src/vision_control/launch/vision.launch
        sed -i 's/^            max_vx: 1.15/            max_vx: 0.90/' src/vision_control/launch/vision.launch
        git checkout -- src/vision_control/src/visual_servo_node.cpp
        catkin_make

[2026-11-30 P41] 把"一键起跑"从 5.39s 压到 0.35s（实测定位 + 绕开 roslaunch）

    用户反馈：
        "现在在 roslaunch robot_bringup bringup_armed.launch 后敲
         roslaunch robot_bringup bringup_go.launch 还是需要 5-6s 车才开始动，
         你自己实际看一下，都有哪些进程，怎么把第二个launch的时间压到最小"

    ── 先做端到端测量，不猜 ──
        新增 tools/measure_start_latency.py，埋 4 个时间戳：
            T0 进程启动 / T1 服务返回成功 / T3 TEB 首次出速度 /
            T4 /cmd_vel 首次非零
        实测（预热已完成状态）：
            T0 进程启动              363 ms
            T1 服务返回成功          720 ms   Δ=357 ms
            T3 TEB 首次出速度        932 ms   Δ=212 ms
            T4 /cmd_vel 首次非零     987 ms   Δ=54 ms
        => **真正的控制链路只有 987ms**，不是 5~6s。

        那么 5s 花在哪？用 /usr/bin/time 量整条命令：
            roslaunch bringup_go.launch     5.39s
        差值 4.4s（82%）全在进程启动上。

    ── 逐项拆解（同一台 Pi 4B 实测） ──
        python3 -c "import roslaunch"     1.59s
        python3 -c "import rospy"         1.75s   <- 关键
        roslaunch --nodes（仅解析）        1.32s
        ~/.ros/log 磁盘使用检查            首次实测目录 1.4GB / 474 个目录

        所以 5.39s 的构成：
            roslaunch 自身（import 1.5s + 解析/启动 server ~1.3s）   ~2.8s
            启动 python 客户端（import rospy）                       ~1.7s
            服务调用 + 控制链路                                      ~0.3s
            （其余为 shell/环境开销）
        **两次 python 启动就吃掉 3.2s** —— 这才是真凶。
        而 Pi 4B 上 python 冷启动慢是硬件/包结构决定的，无法通过改脚本优化。

    ── 顺带清理：日志目录 1.4GB -> 63MB ──
        ~/.ros/log 累积了 474 个目录 / 1.4GB，
        roslaunch 每次启动都要扫一遍（还会打印 "disk usage is over 1GB"）。
        已保留最近 50 个目录（含当天全部调试数据），删除更早的 424 个，
        回收 1301MB。效果：roslaunch --nodes 解析 2.53s -> 1.32s。
        **但这只省 0.4s，不是主要矛盾** —— 主要矛盾是 python 启动。
        日常建议：每跑几次就清一次，或直接 `rosclean purge -y`。

    ── 改动：三级方案，按速度排序 ──
        新增   src/robot_bringup/src/race_start_client_node.cpp
            C++ 版起跑客户端，行为与 python 版完全一致
            （调 /race/start、首枪+2s 短重试、ASCII 日志、失败非零码退出）
            唯一目的是**启动开销**：roscpp ~50ms vs rospy 1.75s。
            已注册到 CMakeLists 的 add_executable。

        新增   go.sh（仓库根目录）—— **最快方式，0.35s**
            直接 exec devel/lib/robot_bringup/race_start_client_node，
            完全绕开 roslaunch 和 rosrun（两者都是 python 脚本）。
            两个细节：
              * 环境检测用**纯 shell 字符串判断**（ROS_PACKAGE_PATH 是否含
                car01 + ROS_MASTER_URI 非空），不再调 rospack
                —— rospack 本身是 python，又要 0.3s+，那就把省下的
                时间又花回去了。
              * source 前后要 `set +u` / `set -u`：ROS 的 setup.bash 会引用
                未定义的 ROS_DISTRO，与 nounset 冲突（实测报
                "ROS_DISTRO: unbound variable"）。

        改动   src/robot_bringup/launch/bringup_go.launch
            节点从 race_start_client.py 换成 race_start_client_node（C++）。
            roslaunch 方式因此从 5.39s -> 4.79s（省掉那 1.7s python 启动）。
            保留这条路是为了习惯、传参、统一日志；要极限速度用 go.sh。

        改动   src/robot_bringup/nodes/race_start_client.py
            文件头加醒目提示：**已被 C++ 版取代**，不再被任何 launch 引用，
            保留仅作参考/回退。避免以后有人误改这个却看不到效果。

    ── 实测对比（同一台机器、同一预热状态） ──
        方式                                  耗时      相对
        roslaunch bringup_go.launch（原 py）   5.39s     1.0x
        roslaunch bringup_go.launch（现 C++）  4.79s     1.1x
        rosservice call /race/start           2.27s     2.4x
        rosrun robot_bringup race_start_...   1.27s     4.2x
        **bash go.sh**                        **0.35s** **15x**
            （连测 3 次：0.31 / 0.37 / 0.39s，稳定）

    ── 用法 ──
        计时前（任意时刻）：
            roslaunch robot_bringup bringup_armed.launch
            等 [race] ARMED: all ready, robot holding still.

        计时开始瞬间（推荐，0.35s）：
            bash go.sh
            或 ./go.sh

        若坚持用 roslaunch（4.79s）：
            roslaunch robot_bringup bringup_go.launch

        go.sh 在**新开终端（未 source）** 也能用：会自动检测并 source
        （多花约 1.6s，但不会失败）。

    ── 还能不能更快 ──
        go.sh 的 0.35s 已经接近下限，其构成：
            shell 启动 + 环境检测      ~50ms
            roscpp 初始化 + 服务发现   ~100ms
            服务处理 + 首个 speed 发布 ~100ms（状态机 20Hz tick + 安全层 30Hz）
            进程退出                   ~50ms
        要再快只能改协议层（例如让状态机订阅一个 latching topic 而不是服务、
        或者用 rostopic pub 但那是 python 更慢），收益 <0.2s，不值得。

    验证
        catkin_make                       0 error
        bringup_go.launch                 XML 解析通过
        race_start_client.py              py_compile 通过（保留但不再引用）
        tools/measure_start_latency.py    py_compile 通过
        go.sh                             bash -n 通过
        端到端实跑：
            [race_go] START OK after 1 attempt(s): STARTED
            总耗时 0.37s（车随即开始移动）

    回退：
        cd /home/ubuntu/car01
        # 回到 python 客户端（慢 1.7s，但行为等价）
        sed -i 's/type="race_start_client_node"/type="race_start_client.py"/' \
            src/robot_bringup/launch/bringup_go.launch
        rm -f go.sh
        # C++ 节点本身可以留着（不引用即无副作用）

[2026-11-30 P40] 压缩视觉二阶段占比 + 加快转弯原地转 + 修诊断日志的 ce 字段

    用户反馈：
        "查看最新的两次launch，穿墙路径的问题修复好了，但是转弯还是有原地转；
         这次视觉一阶段没问题了，可以让二阶段的参与时间/距离再少一些"

    好消息：P39 的 track_unknown_space + allow_unknown 生效，穿墙(P2)已消失。

    ── 先自查出一个诊断日志错误（差点又误判） ──
        P39 加的 [vis] 日志里 ce 和 want_deg 算错了：
            原先直接拿 target_.vector.x（画面质心 0..1）当 ce 打印，
        但 servo_geometry.h:220 的真实定义是
            center_error = config_.center_x - center_x   // 既减 0.5 又反号
        于是日志 ce=0.686 实际对应 ce=-0.186，
        want_deg 算成 atan(0.686*1.15)=38.3°，真实应为 atan(0.186*1.15)=12.1°。
        这会让"指令角(12°)远小于应有角(38°)"看起来像软件 bug，
        实际 aim_deg 与真实 want_deg **完全一致** —— 指令侧本来就是对的。
        已修正为直接用同一套定义，并补打 cmd_wz（判断是否在原地转向）。

        教训：诊断日志本身也必须按被测代码的同一套定义算，
              否则会凭空造出一个不存在的 bug。

    ── 问题1：二阶段占比过大（实测量化） ──
        一次运行的视觉段总时长 8.35s（+27.72 进 VISUAL / +36.07 FINISHED），
        按 area/ target_area 拆：
            一阶段（瞄准平移）  +27.5 ~ +31.2 = 3.7s   area 0.003 -> 0.11
            二阶段（对中+稳定） +31.2 ~ +36.1 = 4.5s   比一阶段还长！
        二阶段期间 area 已 0.14~0.47（远超 target_area 0.15），
        前进速度恒为 0，只能靠 vy 横移修中心。而实测还过冲：
            ce: -0.383 -> -0.149 -> +0.260（冲过头）-> +0.184 -> +0.074
        冲过 0.26 再回来，白花约 2s。用户要求"二阶段参与时间/距离再少一些"。

    改动1  vision_control/launch/vision.launch
        * area_align_start_ratio 0.75 -> 0.90
              二阶段入口从 area 0.1125 推到 0.135，即再靠近约 10% 才移交，
              把修正量留在速度更高、更有效的一阶段做完。
        * kp_y 0.70 -> 0.55
              0.70 是 P37 为"一阶段横移慢"加的，但那次真正的根因是
              P38 修掉的"按分量限幅导致方向漂移"，现在已不靠提高 kp_y 补。
              0.70 反而让二阶段过冲。0.55 配合 adaptive_lateral_min_scale(0.70)
              后末段实际增益 0.385（原 0.49），保留响应但不再过冲。

    ── 问题2：转弯仍有原地转（实测确认是真在转，不是没动） ──
        [nav] 诊断在 90° 拐角处的记录：
            bearing_deg=-81.3  cmd_vx=0.21  cmd_wz=-1.05
            bearing_deg=-40.7  cmd_vx=0.36  cmd_wz=-1.20  <- wz 顶在旧上限
        即车确实在"近乎原地转"，cmd_vx 已降到 0.2~0.4，wz 被 1.2 限住。
        从 -81° 转到近 0° 实测 2.1s，与梯形速度曲线完全吻合：
            加速 0→1.2 需 0.8s（acc_lim_theta 1.5）走 0.48rad
            匀速 0.54rad @1.2 = 0.45s
            减速 0.8s
            合计 2.05s  <- 其中**两段斜坡占 1.6s（78%）**
        所以瓶颈不是 w_max 本身，而是加/减速斜坡太长。

    改动2  navigation/config/teb_local_planner_params.yaml
        * acc_lim_theta 1.5 -> 2.5（主要收益点）
              两段斜坡 1.6s -> 0.96s。固件允许 alpha<=20 rad/s²，只占 12.5%。
        * max_vel_theta 1.2 -> 1.5
              固件约束校核 |vx|mm/s + 204|w| <= 1178.1：
                  vx=0.20 w=1.5 -> 710   OK（原地转实测 cmd_vx 只有 0.2~0.4）
                  vx=0.95 w=1.5 -> 1256  超 6.6%，固件等比缩放 0.924（方向不变）
              只有"高速直行 + 大转向同时"才轻微超限，可接受。
              不宜再高：w=1.8 已超 11.8%，会让 TEB 反复发现没跟上而重规划
              （这正是 P37 修掉的那个"跟踪误差 -> 重规划 -> 停顿"）。
        预期：86° 转向 2.05s -> 1.40s（快 32%）。

        注意 laser_safety 的 angular_deceleration 保持 1.2 不变 ——
        安全层宁可假设"刹得更慢"从而多留距离，这个不对称是刻意的。

    ── 没做的改动，以及原因 ──
        想从根上消除"原地转"，唯一办法是允许 TEB 用横移（max_vel_y>0）
        并降低 weight_kinematics_nh，让车"保持朝向横着滑进"新走廊，完全不用转。
        但 2026-10-07 的注释明确记录：蟹行是打滑的主要来源，
        而导航期的打滑会污染 odom -> 影响定位。
        用户此前说的"打滑不用管"是针对**视觉阶段**，不是导航阶段。
        所以本轮不动这一项；若转向提速后仍不满意，再单独评估。

    验证
        catkin_make                       0 error
        vision_control gtest              29 + 18 + 14 全 PASSED
        vision.launch                     XML 解析通过
        TEB 实际生效：max_vel_x 0.95 / max_vel_theta 1.5 /
                     acc_lim_x 2.0 / acc_lim_theta 2.5 / weight_optimaltime 1.0
        视觉实际生效：area_align_start_ratio 0.90 / kp_y 0.55 /
                     max_vx 0.90 / max_vy 0.90 / accel_x,y 1.80/1.80

    下一轮要看的两件事
        1) [vis] 行里 ce 现在与真实中心偏移一致（正=纸在左）。
           重点看二阶段从进入到达成用了多久，目标从 4.5s 降到 2~3s。
        2) [nav] 行里拐角处的 cmd_wz 应能看到 >1.2 的值（如 1.4~1.5），
           且从 bearing -80° 收敛到 0° 的耗时从 2.1s 降到 ~1.4s。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  max_vel_theta: 1.5/  max_vel_theta: 1.2/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  acc_lim_theta: 2.5/  acc_lim_theta: 1.5/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^            area_align_start_ratio: 0.90/            area_align_start_ratio: 0.75/' src/vision_control/launch/vision.launch
        sed -i 's/^            kp_y: 0.55/            kp_y: 0.70/' src/vision_control/launch/vision.launch
        git checkout -- src/vision_control/src/visual_servo_node.cpp
        catkin_make

[2026-11-30 P39] 修起步全速冲向侧方（TEB 抢弯）+ 修 track_unknown_space 语义反了

    用户反馈（附两张 RViz 截图，标出了 P1/P2 两个位置）：
        "查看上一次launch，会先规划出一条P2的不可达路径，这个就是我刚说的
         会往墙走一段，然后再规划出正常路线；查看上上次launch，车在P1位置
         停下了，没到导航和接管点，然后自己开始转圈；上上上次launch比较好，
         没出现P2的情况，但是上次和上上上次还是有视觉第一阶段横向速度不够
         的情况，移动方向不正对蓝纸，导致还要进二阶段慢修正，
         虽然二阶段移动到了正确位置但明明可以在一阶段到的"

    ── 好消息：P38 的诊断日志立刻定了案 ──
        三次运行（15:10 / 15:12 / 15:14）的 [nav] 记录（bearing 是目标
        在**车体坐标系**下的方位角，0=正前，负=在右）：

            26ce8522（上上上次）
              +0.0s  bearing=-55.3°  cmd_vx=0.00  cmd_wz=0.00  travel=0.00
              +1.0s  bearing=-52.9°  cmd_vx=0.95  cmd_wz=-0.40  travel=0.34
              +2.0s  bearing=-53.1°  cmd_vx=0.95  cmd_wz=+0.15  travel=1.15
              +3.1s  bearing=-73.4°  cmd_vx=0.95  cmd_wz=-0.01  travel=1.96
              +4.1s  bearing=-72.3°  cmd_vx=0.36  cmd_wz=-1.20  travel=2.78
              +6.1s  bearing= +4.8°  cmd_vx=0.95  cmd_wz=+0.23  travel=3.42
            另外两次（61e8c7ee / a9ea207e）起步同样是 bearing -55°，
            cmd_vx 长期 0.95，bearing 先恶化到 -64~-105° 才回正。

        => "往墙走一段"得到精确证实：**车以满速 0.95 m/s 前进，
           而目标在侧方 55~73°**，走了 2~2.8m 才开始真正转向。
        不是"全局路径没开出来"（P38 已用 static_layer 时间戳排除）。

    ── 另外两个观察（顺带确认） ──
        1) 三次运行 **都没有** "trajectory is not feasible" ——
           P37 把速度降到固件真实上限后，起步无解的抖动已消失。
        2) 三次都在 dist≈1.0~1.55m 处由 NAVIGATING 切到 VISUAL，
           这是 allow_visual_during_navigation 的**设计行为**
           （看到稳定蓝纸就提前接管），不是"没到接管点"。
           用户说的 P1 停止 + 转圈，是接管后目标丢失 ->
           VISUAL 超过 visual_lost_grace(1.5s) -> 回 SEARCHING 原地扫。

    ── 根因A：TEB 在朝错方向时仍被推向满速 ──
        TEB 不显式跟随全局路径（自由空间优化），只最小化
        时间 + 障碍 + 运动学约束。对静止、朝向偏差 55° 的车：
            大弧线   = 边转边走，覆盖距离多、用时短
            原地转 + 走 = 覆盖距离少、用时长
        于是时间权重越大越倾向画弧 —— 弧线就是"朝墙那边兜过去"。

        而把车钉死在满速的是两个权重：
            weight_optimaltime: 2.0  （P29 为压"倒车摆尾"提到 2.0）
            weight_max_vel_x:  4     （P33 为"提高速度上限"提到 4，
                                       当时假设上限 2.6 但车跑不到）
        P37 已确认固件实际上限只有 1.0 m/s、max_vel_x=0.95 本来就贴顶，
        再以 4 倍权重强推全速，等于命令"任何时刻都要跑 0.95"——
        包括朝向偏差 73° 的起步阶段。日志里 cmd_vx 恒为 0.95 正是此故。

    改动1  navigation/config/teb_local_planner_params.yaml
        * weight_optimaltime 2.0 -> 1.0（回到 noetic 默认）
              减少"大弧线更快"的偏好，让"降速对准"成为有竞争力的解
        * weight_max_vel_x  4 -> 2（回到默认量级）
              不再无条件把 vx 钉在 0.95，允许转弯时自然减速
        取舍说明：11-27 提 weight_optimaltime 是为解决"倒车摆尾"，
        当前更痛的是"全速朝错方向冲"。若直角弯又出现倒车摆尾，
        优先用 no_outer_iterations(6) 解决，而不是回抬本项。

    改动2  navigation/config/global_costmap_params.yaml —— 修一个语义反了的配置
        原文：注释写"未知区域视为障碍，禁止规划穿出建图范围"，
              设置却是 track_unknown_space: false。
        但 track_unknown_space=false 的含义是"**不跟踪**未知区域"，
        未观测栅格会被当成**可通行**（默认代价值），
        A* 会把通往未建图区域的路径当捷径 —— **与注释目的正好相反**。
        这正是用户截图里 P2 那条"穿向墙/未建图区域"的路径。

        改为 track_unknown_space: true（未观测 -> NO_INFORMATION）。

        **local_costmap 保持 false，刻意与全局不一致**：
        局部代价地图是 rolling_window，启动瞬间还没有任何激光观测，
        全部栅格都是未知；若把未知当障碍，TEB 第一帧就会判定
        "车在障碍里"从而 trajectory is not feasible。
        两者语义需求本来就不同，已在两个文件里都写清原因。

    改动3  navigation/launch/move_base.launch
        * 新增 GlobalPlanner.allow_unknown: false
          必须与 track_unknown_space: true 配对才有效：
            只设 track_unknown_space=true -> 未知标为 NO_INFORMATION，
                但 navfn 默认 allow_unknown=true，仍会以高代价穿过去
            再设 allow_unknown=false     -> 规划器真正拒绝经过未知栅格
          default_tolerance 保持默认 0：不把不可达目标悄悄挪到最近可行点，
          避免"假成功"。

    改动4  vision_control/src/visual_servo_node.cpp —— 视觉段 1Hz 诊断
        打印：
            [vis] ce=0.312 area=0.0089 cmd_vx=0.851 cmd_vy=0.294
                  aim_deg=19.1 want_deg=19.7 clear=1.83 state=TRACKING
        * aim_deg  = atan2(|vy|, vx)      实际指令要求的行进角
        * want_deg = atan(ce*gain)        按当前增益应有的行进角
        * clear    = 雷达前方净空（<0 无效），偏小会把 speed 打折
        判读：
            若 aim_deg ≈ want_deg -> 指令侧正确，实际走偏属**底盘横移跟不上**
                                     （打滑/固件约束），是物理侧
            若 aim_deg << want_deg -> 指令被压小了，看 clear 是否偏小

    改动5  vision_control/launch/vision.launch —— 修正公式注释（不改数值）
        原注释：aim_lateral_gain = 2*tan(hfov/2)
        正确推导（ce 已归一化到 [-1,1]）：
            x_px - cx = f*tan(θ)，f = (W/2)/tan(hfov/2)
            => ce = tan(θ)/tan(hfov/2)
            => tan(θ) = ce * tan(hfov/2)
        即几何值应为 tan(hfov/2)，原注释多了个 2。
        **但数值有意保留 1.15**（约几何值的 2 倍）：麦轮横移实际可达的
        vy 明显低于指令值，按几何值瞄准会让实际行进角偏小、方位角收敛慢，
        正是"第一阶段不正对蓝纸、全靠二阶段补"的成因。
        多瞄一点把修正量摊到整段路程上。
        若出现"横向来回摆/冲过头"，再降到 0.6 观察。

    验证
        catkin_make                          0 error
        vision_control gtest                 29 + 18 + 14 全 PASSED
        test_safety_isolated.py              50 passed / 0 failed
            （中途出现过 KeyError('final')，是 P35 已记录的脚本启动竞态
              —— 节点在测试订阅前就把唯一一条零速消息发完了；
              机器空闲后重跑即 50/50，与本轮无关）
        参数落地确认（roslaunch --dump-params）：
            /move_base/GlobalPlanner/allow_unknown:        false
            /move_base/global_costmap/track_unknown_space: true
            /move_base/local_costmap/track_unknown_space:  false   ← 刻意不同
            TEB: max_vel_x 0.95  weight_optimaltime 1.0
                 weight_max_vel_x 2  max_vel_theta 1.2

    下一轮跑车要看的三件事
        1) [nav] 行：起步时 cmd_vx 是否不再恒为 0.95、
           bearing 是否单调收敛（而不是先恶化到 -73°/-105°）
        2) P2 那条穿墙路径是否消失（track_unknown_space + allow_unknown）
        3) [vis] 行：aim_deg 与 want_deg 是否一致 ——
           一致则说明"横向不够"是底盘物理限制，软件侧只能靠多瞄补偿；
           不一致则说明 speed 被 clear 减速带削了，调 area_stop_clearance

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  weight_optimaltime: 1.0/  weight_optimaltime: 2.0/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  weight_max_vel_x: 2/  weight_max_vel_x: 4/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  track_unknown_space: true/  track_unknown_space: false/' src/navigation/config/global_costmap_params.yaml
        git checkout -- src/navigation/launch/move_base.launch
        git checkout -- src/vision_control/src/visual_servo_node.cpp
        catkin_make

[2026-11-30 P38] 修视觉第一阶段方向漂移（矢量保方向限幅）+ 起步朝墙开的数据排查

    用户反馈：
        "在视觉的第一个阶段由于横向速度不够导致车不能正向蓝纸走，
         但是第二个阶段方向很正；刚启动launch的时候会向墙开一段路径，
         好像是全局路径还没开出来，之前也有这个问题，
         但是现在速度大了导致这个问题被放大了"

    ================ 问题1：视觉第一阶段不能正向朝纸走 ================

    根因：限幅器是**按分量独立限幅**，两轴加速度不等就导致合成方向漂移。

    P37 之后 accel_x=1.80、accel_y=0.80（差 2.25 倍），而瞄准矢量要求
    vx、vy 同时非零。原来的 limit() 这么写：

        if (desired.vx != 0.0) desired.vx = clamp(..., last_.vx ± accel_x*dt);
        if (desired.vy != 0.0) desired.vy = clamp(..., last_.vy ± accel_y*dt);

    两轴各自限幅 -> vx 比 vy 快 2.25 倍地爬升 -> **合成方向偏向 vx**。

    定量（k=1 即 45° 瞄准、目标 vx=vy=0.589）：
        t=0.10s  vx=0.180 vy=0.080 -> 实际角度 atan(2.25)=24.0°（应 45°）
        t=0.33s  vx=0.589(到顶) vy=0.264 -> 仍 24.0°
        t=0.74s  vy 才到顶 -> 首次收敛到 45°
    即**前 0.74 秒都在偏"正前方"21°，而不是朝纸**。
    这精确对应"第一个阶段车不能正向蓝纸走"。
    第二阶段（final_align）只用 kp_y 做小横移、前进分量本来就大，
    所以"方向很正" —— 现象完全吻合。

    修复1  vision_control/include/vision_control/servo_geometry.h
        平面矢量（vx、vy 同时非零）改为**保方向的标量限幅**：
            tmag = hypot(目标 vx, 目标 vy)
            ux,uy = 目标方向的单位矢量
            a_max = min(accel_x/|ux|, accel_y/|uy|)   ← 保证任一轴都不超限
            nmag  = clamp(tmag, cmag - a_max*dt, cmag + a_max*dt)
            vx,vy = ux*nmag, uy*nmag（按符号还原）
        方向从第一帧起就精确对准目标，只有模长受斜坡约束。
        单轴运动（其中一轴为 0）保持原来的分轴限幅，行为不变。
        （减速时 nmag 也受 a_max*dt 约束，不会突变。）

    修复2  vision_control/launch/vision.launch
        * accel_y 0.80 -> 1.80（与 accel_x 相等）
        原因：改成标量限幅后，accel_y 偏小会拖慢**整体**模长爬升，而不只横移：
            ax=1.80/ay=0.80 -> a_max=1.13，到 0.833 m/s 需 0.74s
            ax=1.80/ay=1.80 -> a_max=2.55，到 0.833 m/s 只 0.33s
        两轴取等值后，a_max 在两轴上都不成为瓶颈。
        固件允许 6.0 m/s²，1.8 只占 30%，不存在跟不上规划的问题。

    ================ 问题2：起步朝墙开 ================

    ── 先排除了"全局路径还没开出来"（用户猜测，数据不支持） ──
        取两次真实运行日志，对比 static_layer 收到地图与 goal 发出的时刻：
            14:03 运行：static_layer incomingMap +6.86s，
                        NAVIGATING(goal) +18.92s
            14:27 运行：static_layer incomingMap +6.92s，
                        NAVIGATING(goal) +126.17s
        move_base 自己也明确打印过：
            "Requesting the map..." -> "Received a 140 X 182 map at 0.050000 m/pix"
        即**代价地图在 goal 发出前 12s / 119s 就已经拿到完整静态地图**，
        不存在"用空地图规划穿墙"的情况。该假设不成立。

    ── 数据确实显示的异常：起步瞬间 TEB 反复无解 ──
        +20.33  TEB NOT FEASIBLE
        (14:27 那次) +128.57 / +129.57 / +130.17 / +130.57  TEB NOT FEASIBLE x4
        两次都只在起步后 1~4s 内出现，之后恢复正常。
        说明是**起步瞬间控制器找不到可行轨迹**，与地图缺失无关。

    ── 现有日志的根本缺陷：看不出"车朝哪走" ──
        laser_safety 的 summary 只打印绝对值
            peak_wz_ = max(peak_wz_, std::abs(result.angular.z));
        符号信息在取 abs 时丢失，所以无法判断"是朝目标走还是朝墙走"。
        这正是这个问题一直定位不到的原因。

    改动1  decision/src/race_state_machine_node.cpp —— 新增导航期方向诊断
        * 新增 tfPose()：取 map->base_link 的 x/y/yaw（与 tfFresh 一样校验新鲜度）
        * 新增 logNavDebug()，在 NAVIGATING 状态 1Hz 打印：
              [nav] dist=2.31 bearing_deg=-55.2 cmd_vx=0.91 cmd_wz=-0.28
                    travel=0.24 t=1.5
          bearing_deg = 目标方向在**车体坐标系**下的方位角
                        （0=正前方，正=目标在左，负=目标在右，与 ROS 一致）
          cmd_wz      = 实际下发的角速度（带符号，不像 summary 那样取 abs）
          travel      = 本段 goal 发出后已行驶的直线距离
        * sendGoal() 里重置诊断起点，保证 travel 从本次起步开始累计
        * 这是**纯观测**改动，不改变任何控制行为

        下一轮跑车的判读方法（关键）：
            若起步瞬间 bearing_deg 与 cmd_wz **符号相反**
                （例如 bearing=-55 表示目标在右，却给 cmd_wz>0 向左转），
                即可确认"朝反方向开"，并可用 travel 看到走了多远；
            若两者符号一致但 cmd_vx 很大，
                说明方向对、只是速度大导致过冲 —— 与用户"速度放大"的观察一致。

    ── 为什么这次没有直接改 TEB 参数 ──
        可选的两个猜测性改动都有明确代价：
          * weight_optimaltime 2.0 -> 1.0：
            让 TEB 更愿意"先转再走"而不是边走边转。
            但 P29 提到 2.0 正是为了压掉"宁可倒车慢慢摆"的保守解，
            直接回退可能把老问题带回来。
          * weight_kinematics_forward_drive 1.0 -> 0：
            允许倒车起步，但会鼓励蟹行/倒车。
        在**没有方向证据**的情况下改这些，等于换一个未知行为。
        所以先上诊断，拿到 bearing/cmd_wz 的对照再精确修。

    验证
        catkin_make                       0 error
        vision_control gtest              29 + 18 + 14 全 PASSED
            （确认保方向限幅没破坏既有断言）
        vision.launch                     XML 解析通过
        teb_local_planner_params.yaml     未改动（P37 值保持：
            max_vel_x 0.95 / max_vel_theta 1.2 / acc_lim_x 2.0 / acc_lim_theta 1.5）
        视觉生效值：max_vx 0.90 max_vy 0.90 kp_y 0.70
                    adaptive_lateral_min_scale 0.70 accel_x/y 1.80/1.80

    回退：
        cd /home/ubuntu/car01
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h
        sed -i 's/^            accel_y: 1.80/            accel_y: 0.80/' src/vision_control/launch/vision.launch
        git checkout -- src/decision/src/race_state_machine_node.cpp
        catkin_make

[2026-11-30 P37] 全链速度上限对齐 STM32 固件真实能力 + 修末段横移/目标丢失

    用户反馈：
        "这个是现在32侧的速度限制；查看刚才的launch，转弯还是停了一下，
         最后向斜前方移动时感觉水平速度不够，没有直接移动到停车位置
         导致反复调整"

    用户提供的固件真实限幅（protocol.h + MAX_WHEEL_RPM）：
        |vx| <= 1000 mm/s = 1.0 m/s      <- 硬钳位
        |vy| <= 1000 mm/s = 1.0 m/s
        |w|  <= 4000 mrad/s = 4.0 rad/s
        ax,ay <= 6.0 m/s²   alpha <= 20 rad/s²
        轮速软顶 MAX_WHEEL_RPM=300，约束面：
            |vx| + |vy| + 204|w| <= 1178.1 mm/s
        由此得出的各模式实际上限：
            纯前进/横移 1.0 m/s、纯原地转 4.0 rad/s
            45° 斜行只有 0.833 m/s（对角两轮相加最先撞顶）
            边走边转互相挤占：vx=1000 时 w 最多 0.87 rad/s

    ── 日志实测证据（14:03 那次跑车） ──
        laser_safety 的 summary 行（本轮之前加的）：
            summary pk_vx=1.40 rq_vx=1.40 min_scale=1.00
            summary pk_vx=1.66 rq_vx=1.66 min_scale=1.00
            summary pk_vx=1.48 pk_vy=0.33 min_scale=0.94
        * min_scale=1.00 -> 安全层没限速（排除）
        * rq_vx 1.40~1.66 -> TEB 按这个速度规划
        * 固件只给 1.0 -> **跟踪误差 40%~66%**
        TEB 发现"没跟上"就重规划 —— 这正是"转弯还是停了一下"。
        这个坑配置注释里早就写过（"若 TEB 按 0.7 规划而底盘只给 0.5，
        跟踪误差 40%，TEB 发现没跟上就会重规划甚至倒车，反而更慢"），
        只是之前 max_vel_x 一路上调到 2.6 时又踩进去了。

        另：安全层扫掠步数 ∝ 制动时间 ∝ 速度。2.6 m/s 时最坏 641 步，
        30Hz 下很容易把定时器挤到 300ms 之后 —— 而固件的心跳超时停机
        （300ms）**不走减速斜坡、直接清零**，等效无限大减速度。
        也就是说 CPU 抖动会让底盘"硬刹一下"，观感同样是"停了一下"。
        降到 1.0 m/s 后步数 641 -> 128（约 1/5），这个风险一并变小。

    ── 问题2：末段"水平速度不够、反复调整" —— 查出两层原因 ──
        原因A（横移能力被自己卡死）
            vision.launch 的 max_vy 只有 0.45，而固件纯横移允许 1.0。
            瞄准矢量在 |vy| 超限时**等比缩小 vx/vy**（保持方向），
            于是 45° 时：
                旧：vy 需求 0.707 > 0.45 -> 缩到 0.636 -> 合成仅 0.636 m/s
                新：max_vy=0.90 -> 不再被卡 -> 固件按 833 mm/s 给满
                    -> 合成 0.833 m/s（+31%）

           更致命的是末段的自适应横移：
                adaptive_lateral_min_scale 默认 0.35
                scale = 1 - (1-0.35)*approach_ratio -> 到终点时 0.35
                gain  = kp_y(0.45) * 0.35 = 0.158
                ce=0.18（正好在容差上）-> vy = 0.028 m/s
            即末段实际横移只有 **2~3 cm/s**，肉眼就是"磨磨蹭蹭过不去"。

        原因B（目标被宽高比判据丢掉，导致状态机反复回 SEARCHING）
            这是本轮最重要的发现。状态机日志：
                +27.92 -> VISUAL
                +35.72 -> SEARCHING     +37.47 -> VISUAL
                +42.07 -> SEARCHING     +44.22 -> VISUAL
                +51.27 -> SEARCHING     +53.27 -> VISUAL
                +57.62 -> SEARCHING     +59.67 -> VISUAL
                +65.52 -> FINISHED (REACHED)
            一次跑车在 VISUAL<->SEARCHING 之间抖动 **4 次**，
            每次都要原地转 0.5 rad/s 重找，所以观感是"没直接开过去"。

            而同一时刻 blue_detector 在打印：
                无合格蓝纸：候选=1 ... 宽高比不符=1 ...
            即**检测到了候选，却被宽高比判据丢弃，根本没有发布**。
            状态机收不到 /vision/target -> targetFresh()=false
            -> 超过 visual_lost_grace(1.5s) -> 回 SEARCHING。

            根因：aspect = box.width / box.height，正常竖放 A4 = 210/297 = 0.71，
                  落在 [min_aspect 0.30, max_aspect 1.25] 内。
                  但车贴近终点时纸的上半部分被**画面顶边切掉**，
                  可见区域只剩下半截 -> box.height 变小 -> aspect 变大
                  -> 超过 1.25 被判"宽高比不符"。
            这不是误检，是"车已贴近纸"的正常几何现象。

    改动1  navigation/config/teb_local_planner_params.yaml
        按固件能力重设（消除跟踪误差是本次核心）：
        * max_vel_x      2.6  -> 0.95（留 5% 余量避免长期饱和）
        * acc_lim_x      1.5  -> 2.0 （固件允许 6.0；0->0.95 只需 0.48s）
        * max_vel_theta  0.9  -> 1.2 （固件纯转 4.0；过弯时 TEB 会降 vx，
                                       950+204*1.2=1195 仅超 1.4%）
        * acc_lim_theta  1.2  -> 1.5 （保持 0->满速约 0.8s 的比例）
        * max_global_plan_lookahead_distance 2.8 -> 1.8
              （速度降下来后 1.8m 已是刹车距离 0.23m 的 7.8 倍；
                缩短可减少优化变量，避免历史 P24 的"角速度指令断续"）

        不变量校核：刹车 0.95²/(2*2.0) = 0.226m <= lookahead 1.8m  ✓

    改动2  robot_bringup/launch/bringup.launch（laser_safety）
        * max_vx 2.6 -> 1.0，max_vy 1.5 -> 1.0（对齐固件，堵住口径不一致）
        * max_wz 2.5 保留（固件 4.0，安全层不需要更严）
        副作用（好的）：扫掠步数 641 -> 128，CPU 与定时器抖动风险大降。

    改动3  vision_control/launch/vision.launch
        * max_vx 1.50 -> 0.90（旧值超出固件钳位，多余部分白白被截）
        * max_vy 0.45 -> 0.90（原因A：横移被自己卡死）
        * kp_y   0.45 -> 0.70（末段横移响应更快）
        * adaptive_lateral_min_scale 0.35 -> 0.70（新增显式配置，
              原为代码默认；原因A 的致命项）
        * accel_x 1.50 -> 1.80、accel_y 0.45 -> 0.80
              （用户明确"打滑只在视觉阶段、不影响导航定位、不用管"，
                故把横移斜坡改回快档）
        * area_stop_clearance 0.50 -> 0.35
              （0.50 的停止线在 0.90 m/s 下过于保守，最后 1m 就开始爬）

        刹车校核：0.90²/(2*1.80) = 0.225m <= 减速带宽 0.35m  ✓

    改动4  vision_control/src/blue_detector_node.cpp（原因B 的修复）
        * 候选筛选新增"贴顶边 + 已锁定"放宽：
              clipped_top = (c.box.y <= 1)
              max_aspect_eff = (clipped_top && locked_target)
                               ? max(th.max_aspect, 3.0) : th.max_aspect
          其中 locked_target = confirmed_hits_ >= filter_bypass_frames_，
          与顶部区域过滤用的是**同一套锁定判据**。
        * 只对已锁定目标放宽，不做全局放宽 ——
          避免画面顶部的蓝色杂物（灯带、高处标识）被误收。

    量化收益（脚本核算）
        视觉斜行(45°)合成速度：  0.636 -> 0.833 m/s   (+31%)
        末段横移 ce=0.18：        vy 0.028 -> 0.088 m/s (3.1x)
        末段横移 ce=0.30：        vy 0.047 -> 0.147 m/s (3.1x)
        安全层扫掠步数：          641 -> 128            (约 1/5)
        导航速度跟踪误差：        40~66% -> ~5%

    验证
        catkin_make                       0 error
        bringup.launch / vision.launch     XML 解析通过
        teb_local_planner_params.yaml      YAML 解析通过，
            实际生效 {max_vel_x 0.95, max_vel_theta 1.2,
                      acc_lim_x 2.0, acc_lim_theta 1.5}
        vision_control gtest              全过
        vision_interfaces.htmll rostest   1 failure
            -> **既有失败**：用 git stash 拿掉本轮 blue_detector 改动后
               基线同样 RESULT: FAIL / FAILURES: 1，
               与本轮改动无关（该测试自带 11402 master 环境假设）。
               注：上一轮 P36 记录里也提到这类环境相关问题。

    说明：本轮所有速度值都以用户提供的固件限幅为准。
        若日后固件再次调整 vx/w 上限，需要同步改这三处
        （TEB max_vel_x / laser_safety max_vx / vision max_vx），
        否则又会回到"规划得比实际快 -> 跟踪误差 -> 重规划停顿"的老问题。

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  max_vel_x: 0.95/  max_vel_x: 2.6/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  acc_lim_x: 2.0/  acc_lim_x: 1.5/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  max_vel_theta: 1.2/  max_vel_theta: 0.9/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  acc_lim_theta: 1.5/  acc_lim_theta: 1.2/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  max_global_plan_lookahead_distance: 1.8/  max_global_plan_lookahead_distance: 2.8/' src/navigation/config/teb_local_planner_params.yaml
        git checkout -- src/robot_bringup/launch/bringup.launch \
                       src/vision_control/launch/vision.launch \
                       src/vision_control/src/blue_detector_node.cpp
        catkin_make

[2026-11-29 P36] 两段式比赛启动（预热 + 一键起跑）+ 提高转向速度上限

    用户需求：
        "可以提底盘真实角速度上限；打滑只在视觉阶段，也不影响导航这种
         用定位的地方，不用管；现在启动太慢了，localization这个launch
         开始到车动需要13s，把比赛模式启动分成两个launch，
         一个launch拉起所有要用的节点，保持车不动，
         另一个launch作为计时时的一键启动，让这个launch一启动车就能直接走"

    ── 13s 花在哪：用日志量化 ──
        取 16:19 那次真实运行的 rosout.log，以首行时间为 T0：
            cartographer_node     +1.13s   节点进程起来
            move_base             +1.89s
            race_state_machine    +1.89s
            blue_detector         +2.73s
            visual_servo          +2.80s
            状态机 -> NAVIGATING  +8.84s   ← 真正开始发 goal
        结论：**节点 2.8s 内全部起来，但起跑要等到 8.84s**，
        中间约 6s 全部消耗在 ready() 的七项握手等待上：
            waypoint / control / safety / localization / scan /
            map->base_link TF / move_base action
        这段开销与场地、与计时无关，纯粹是初始化。
        两段式就是把这段搬到"计时开始之前"。

    ── 设计：用状态机已有的 /race/start 服务，不改控制逻辑 ──
        状态机的 auto_start 参数原本就存在（默认 true）。
        把它置 false 后：
            * 停在 WAIT_READY，每个 tick 发零速 -> 车不动
            * move_base 收不到 goal -> 不规划、不发速度
            * 视觉节点输出只有状态机在 VISUAL 时才采纳 -> 不动车
        起跑则由已有服务 /race/start 触发：服务内部同样校验全部 ready，
        通过后 sendGoal() 立刻发 move_base goal。
        因此**没有任何新的控制路径**，风险最低。

        已确认两段式不依赖"谁先起来"的顺序：
            /vision_start_point   latch=True（waypoints_saver.py:38）
            /localization/ready   latch=True 且 spin() 里 10Hz 循环发布
            /control/ready、/safety/ready    30Hz/30Hz 心跳
            /scan、TF、move_base action      连续
        即所有就绪信号要么 latch、要么心跳，晚订阅也不会漏。
        且 waypoint_valid_ 是无时间戳的布尔标志，不参与新鲜度检查，
        latch 一次即永久有效 —— 预热多久都不影响起跑。

    改动1  decision/launch/race.launch
        * 新增 <arg name="auto_start" default="true" />，
          并以 <param name="auto_start" value="$(arg auto_start)" /> 下发
        * 默认 true 保持老行为，向后兼容

    改动2  robot_bringup/launch/bringup_localization.launch  ← 真正的比赛入口
        * 新增 <arg name="auto_start" default="true" />，透传给 race.launch
        * 默认 true 保持老行为，向后兼容
        * 说明：上一版我误把入口当成了 navigation/launch/auto_race.launch，
          实际现场手敲的是 bringup_localization.launch（用户指出后已纠正）。
          auto_race.launch 也加了同名 arg，但那只是次要入口。

    新增   robot_bringup/launch/bringup_armed.launch  —— 第一段：预热
        * include bringup_localization.launch，强制 auto_start:=false
        * 拉起比赛全部节点（干跑验证共 17 个）但车保持静止，
          等多久都不影响成绩
        * 预热完成后状态机打印：
              [race] ARMED: all ready, robot holding still.
              Run bringup_go.launch (or /race/start) to go.
        * 用法：roslaunch robot_bringup bringup_armed.launch
                （可选 pbstream:=/path/to/other.pbstream）

    新增   robot_bringup/launch/bringup_go.launch  —— 第二段：一键起跑
        * 只启动一个 race_start_client.py（干跑验证只解析出 /race_start_client），
          调用 /race/start
        * 时间尺度：一次服务调用 + 一个 20Hz tick，即几十毫秒，
          不含任何加载/初始化 —— 这就是"敲下去车很快就能起来"的原因
        * 可调 retry_timeout(2.0s) / retry_interval(0.1s)
          重试只为盖住 ready 心跳 1s 新鲜度窗口的偶发抖动

    新增   robot_bringup/nodes/race_start_client.py
        * 放在 nodes/ 下即可被 roslaunch 直接调用，无需编译
          （已用 rosrun 验证解析到
            /home/ubuntu/car01/src/robot_bringup/nodes/race_start_client.py）
        * 日志全 ASCII，失败时打印最后一次的 reason 并以非零码退出

    改动3  navigation/config/teb_local_planner_params.yaml —— 提高转向速度
        * max_vel_theta  0.6 -> 0.9  (+50%)
        * acc_lim_theta  0.8 -> 1.2
        （保持"0 到满速约 0.75s"的比例：0.6/0.8 = 0.9/1.2，否则只提上限
          不提加速度，TEB 仍会在弯道处被迫提前减速；
          1.2 同时与 laser_safety 的 angular_deceleration 默认值一致，
          两个模块对"转向能多快改变"的假设不再矛盾。）

        顺带纠正原注释里的一个错误论断：
            原注释写"底盘实际能力约 0.5 rad/s（手柄右摇杆满推 =
            joy_repeat scale_vth 0.5）" —— 这是把输入缩放系数当成了
            底盘能力。scale_vth 描述"摇杆推到底对应多少 rad/s"，
            与底盘能转多快毫无关系。用户已确认可以往上提。

        物理校核：mecanum 转向靠左右轮差速，轮速差 = w * 半轮距。
            w=0.9 rad/s、半轮距 0.11m -> 轮速差仅 0.10 m/s，
            远低于纵向 2.6 m/s 的轮速能力 -> 转向不可能是电机瓶颈。
            若出现"转弯冲过头/过弯后画圈"，先降 0.75，再回 0.6。

    改动4  decision/src/race_state_machine_node.cpp —— 修一个自查出的逻辑 bug
        原代码：
            case State::WAIT_READY: {
              stop(); std::string why;
              if (auto_start_ && !auto_started_ && ready(&why)) sendGoal();
              else if (!why.empty()) ROS_INFO_THROTTLE(3.0, "...：%s", why.c_str());
              else if (!auto_start_) { /* ARMED 提示 */ }
        问题：`ready(&why)` 被短路求值保护，auto_start_=false（预热模式）
              时**根本不会被调用**，why 恒为空 ->
              `!why.empty()` 为假 -> 直接落进 ARMED 分支 ->
              **即使没就绪也会报告"可以起跑"**。
              典型漏网场景：缺少有效预备点（该项不在 tick 开头的降级检查里）。
        修正：先无条件求值 `const bool is_ready = ready(&why);` 再分支。

    改动5  同文件 —— 就绪原因串与服务消息全部 ASCII 化
        * ready() 的 7 个原因串改为：
              NO_WAYPOINT / CONTROL_NOT_READY / SAFETY_NOT_READY /
              LOCALIZATION_NOT_READY / SCAN_STALE /
              TF_MAP_BASE_LINK_STALE / MOVE_BASE_ACTION_NOT_READY
        * startSrv/pauseSrv/resumeSrv 的 res.message 改为
              STARTED / NOT_WAIT_READY / PAUSED / RESUMED /
              NOT_PAUSED / MANUAL_ENABLED_OR_CONTROL_NOT_READY
        * [race] WAITING 日志改为 "[race] WAITING: <REASON>"
        理由：现场 rosout.log 在非 UTF-8 locale 下把中文写成 '?'
              （本轮实测预热日志 73 行全变问号），而这条恰恰是
              起跑前用户唯一要看的信号。与 P35 安全层同一类问题。

        另外：不在就绪时把 armed_logged_ 置回 false，
              使掉线后恢复能重新打印 ARMED；
              setState(WAIT_READY) 时也重置，保证 /race/reset 后可再提示。

    验证（STM32 未通电、雷达未接时的实测）
        0) 干跑核对节点解析（不启动硬件）
           roslaunch --nodes robot_bringup bringup_armed.launch
           -> 17 个节点：blue_detector / cartographer_node /
              cartographer_occupancy_grid_node / cmd_vel_arbiter_node /
              initial_pose_loader / joint_state_publisher / joystick /
              laser_safety_node / lidar / move_base / race_state_machine /
              robot_state_publisher / stm32_bridge / teleop_twist_joy /
              usb_cam / visual_servo / waypoints_saver
           roslaunch --nodes robot_bringup bringup_go.launch
           -> 仅 /race_start_client
           roslaunch --dump-params robot_bringup bringup_armed.launch
           -> /race_state_machine/auto_start: false     （预热，车不动 ✓）
           roslaunch --dump-params robot_bringup bringup_localization.launch
           -> /race_state_machine/auto_start: true      （老行为不变 ✓）

        1) 预热链路（实测）
           roslaunch robot_bringup bringup_armed.launch
           -> /race/state = WAIT_READY
           -> /cmd_vel_requested 连续采样全为 0.0/0.0/0.0  （车不动 ✓）
           -> rosout: "[race] WAITING: TF_MAP_BASE_LINK_STALE"
              每 3s 一条，ASCII 可读 ✓
           -> ARMED 计数 0 （未就绪时不误报 ✓，正是改动4修掉的 bug）

        2) 起跑服务
           rosservice call /race/start "{}"
           -> success: False
              message: "TF_MAP_BASE_LINK_STALE"    （ASCII 可读 ✓）

        3) 一键起跑 launch
           roslaunch robot_bringup bringup_go.launch
           -> [ERROR] [race_go] START FAILED after 14 attempt(s):
                      TF_MAP_BASE_LINK_STALE
           失败可读、车不动、脚本以非零码退出（required=true 一并收尾）✓

        4) 编译与配置
           catkin_make                               0 error
           race_start_client.py                       py_compile 通过
           bringup_armed / bringup_go / bringup_localization /
           auto_race / race.launch                    XML 解析通过
           teb_local_planner_params.yaml              YAML 解析通过
           rosrun robot_bringup race_start_client.py  可解析到 nodes/ 下脚本

        说明：本环境 STM32 未通电、雷达未接，因此 TF/scan 永远不就绪，
              无法验证"ARMED -> 起跑成功"的正向路径。
              但失败路径已完整验证，且 ready() 七项里前四项
              （waypoint/control/safety/localization）在本环境均为通过状态
              —— 因为 TF 是**排在后面的第一个失败项**，说明前四项已满足，
              这间接证明握手逻辑本身是通的。

    现场用法（两段式）
        计时前任意时刻：
            roslaunch robot_bringup bringup_armed.launch
            等屏幕出现 "[race] ARMED: all ready, robot holding still."
        计时开始瞬间：
            roslaunch robot_bringup bringup_go.launch
            -> 车立即起步，无加载/初始化开销

        注意事项：
          * 预热期间**不要**按手柄使能键：arbiter 会切人工接管，
            状态机会进入 PAUSED 并拒绝起跑（刻意的保护）。
            若已误按，松开使能后 rosservice call /race/resume "{}"。
          * 想恢复一把梭：roslaunch robot_bringup bringup_localization.launch
            （auto_start 默认 true，行为与以前完全一致）。
          * 起跑失败不会动车，可排查后直接重跑 bringup_go.launch。

    回退：
        cd /home/ubuntu/car01
        # 只回退两段式（保留转向提速）
        rm -f src/robot_bringup/launch/bringup_armed.launch
        rm -f src/robot_bringup/launch/bringup_go.launch
        rm -f src/robot_bringup/nodes/race_start_client.py
        git checkout -- src/robot_bringup/launch/bringup_localization.launch \
                       src/navigation/launch/auto_race.launch \
                       src/decision/launch/race.launch
        # 回退转向提速
        sed -i 's/^  max_vel_theta: 0.9/  max_vel_theta: 0.6/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  acc_lim_theta: 1.2/  acc_lim_theta: 0.8/' src/navigation/config/teb_local_planner_params.yaml
        catkin_make --pkg decision

[2026-11-29 P35] 纠正"转弯已到物理极限"的错误结论 + 修识别瞬间打滑 + 日志可读性

    用户反馈（对我上一轮结论的反驳，成立）：
        "谁说物理限制就是这个max_vel_theta的数据了；又开了次，感觉导航过程中
         速度变化不大，转弯处今天的前几次可以流畅转过去，刚才两次有一点减慢；
         最后再识别到蓝色终点的一瞬间轮子转的突然变快，有点打滑，
         会不会影响速度，但没影响到前进方向和停车"

    ── 先认错：上一轮说 max_vel_theta=0.6 是底盘物理极限，是没有依据的推断 ──
        0.6 只是一个**配置值**，我从没测过底盘真实的角速度上限。
        这是把"配置"当成"能力"的错误类比，不该那样下定论。

    ── 转弯慢的真实原因（在代码里，不是在硬件上） ──
        navigation/config/teb_local_planner_params.yaml 里有一条注释
        （2026-10-07 ZCode 留下的，我上一轮没读到）：

            # 恢复非完整约束(原来是 0 = 全向自由规划)。
            # 之前 TEB 规划出"车身侧过去斜着走"的蟹行轨迹,
            # 正是打滑的主要来源;
            # 现在规划为"原地转向对准路径 -> 前进", 走最快轴且不打滑。
            weight_kinematics_nh: 1000

        也就是说：**转弯慢是为了避免打滑，被人为选成这样的**。
        底盘本身是全向（mecanum），但 TEB 被强制按"非完整约束"（像汽车）规划：
        不许横移，转弯只能靠 ω 旋转。

        于是转弯速度由 v = ω·R 决定：
            ω_max = 0.6 rad/s
            R = 0.5m 的 90° 弯 -> v = 0.30 m/s
            R = 1.0m 的 90° 弯 -> v = 0.60 m/s
        这不是"底盘转不了更快"，而是"被约束成只能靠转动过弯，
        而转动速度被 0.6 限制住"。

        要提速只有三条路，性质完全不同：
          (a) 提高 max_vel_theta —— 直接按比例提高过弯速度。
              历史数据点：P29 试过 0.7，结论是"过头了"（原因未记录）。
              0.7 到底行不行，需要**实测**底盘角速度，而不是再猜一次。
          (b) 降低 weight_kinematics_nh，允许横移分担转向。
              这正是 2026-10-07 被否决的方案——它会重新引入蟹行打滑。
              且打滑会污染 odom（见下），风险高，**本轮不动**。
          (c) 让全局路径不要形成 90° 直角（改成圆弧/更多中间点），
              使 TEB 不必急转。属于改全局规划器，需单独评估。

        "前几次能流畅转、刚才两次略慢"的可能来源（都需实测确认）：
          * 电池电压下降 —— 今天已连跑多次，电压跌落后同样指令下
            扭矩和实际速度都会降。这个用本轮新增的探针能直接看出来
            （指令/回报比值随电量走低）。
          * CPU 负载抖动导致控制周期变长。
          * 安全层限速 —— 已用新日志排除：导航段 0 条 SWEEP_LIMIT。

    ── 识别瞬间打滑：找到精确数据 ──
        新加的安全层日志直接拍到那一瞬的请求值：
            [laser_safety] ... scale=0.99 req vx=1.43 vy=0.45 wz=0.00
        解读：
          * scale=0.99 -> 安全层几乎没限速，排除"安全层导致变慢"
          * vx=1.43 vy=0.45 -> **横移分量顶到了 max_vy 上限 0.45**
        机制：视觉接管前，TEB 是非完整约束（vy 恒为 0）；
              视觉接管后，瞄准矢量立刻要求 vy=0.45。
              mecanum 横移靠 45° 滚子斜向滚动，可提供的切向力远低于纵向，
              而 P33 把 accel_y 提到 0.90，只要 0.5s 就把 vy 拉到 0.45。
              于是**一侧斜向轮瞬间多出 0.45 m/s 轮速，抓不住地就打滑**。

        这同时解释了为什么是"轮子突然变快"而不是"整体加速"：
              纵向速度几乎没变，只是一侧斜向轮提速了。

        打滑会不会影响速度 —— 会影响，但方式是负面的：
          * 轮子滑转时，指令再大也不会变成更大的地速，
            所以把 accel 调到超过地面附着极限**并不能真的更快**，
            只是空转浪费牵引力。这是本轮压缩 accel 的依据。
          * 关于定位：stm32_bridge.cpp 里 odom_raw 是
            **对 STM32 回报速度做航迹推算积分**得到的（不是雷达/IMU）。
            若固件回报的是轮速而非实测速度，打滑会让 odom 高估位移，
            进而污染 cartographer 的输入。
            本次用户反馈"没影响前进方向和停车"，说明打滑很短暂、后果可接受。

    改动1  vision_control/launch/vision.launch
        * accel_x 2.00 -> 1.50
        * accel_y 0.90 -> 0.45
        理由：
          * 横移斜坡减半，让滚子有时间咬住地，消除识别瞬间打滑；
          * accel_x 不只当斜坡，它还作为"假定制动能力"进入
                brake_limit = brake_factor*sqrt(2*accel_x*(|误差|-容差))
            填得比真实附着能力大，就会误以为刹得住而靠得更近。
            实际打滑已证明 2.00 超出附着极限，回落到 1.50
            （仍高于原来的 1.20，且与 TEB 的 acc_lim_x=1.5 一致）。
        校核：刹停距离 1.50^2/(2*1.50)=0.75m <= 减速带上限 1.00m  ✓

    改动2  robot_bringup/src/laser_safety_node.cpp —— 日志改 ASCII
        * 上一轮加的中文日志在现场 rosout.log 里全变成了 '?'
          （非 UTF-8 locale 下写的），等于白加。
        * 现在原因串本身就是 ASCII 码：
              SWEEP_LIMIT / CMD_STALE / SCAN_STALE / SCAN_NONE /
              SCAN_TF / SCAN_RANGE / SCAN_TS_OR_FRAME / SCAN_VALID_FRAC
          日志格式：[laser_safety] REASON scale=0.42 req vx=1.43 vy=0.45 wz=0.00
        * 已确认无任何代码/测试依赖原来的中文串。

    改动3  同文件 —— 新增周期性速度汇总（补上"变化时才记录"的盲点）
        为什么还需要这一步：
          "变化时才打日志"有一个致命盲点 —— 导航段 reason 一直是 OK，
          于是**一条日志都不会产生**。实际验证：
          翻遍今天全部运行日志，导航段 laser_safety 记录 0 条，
          只有视觉接管那一瞬因为触发 SWEEP_LIMIT 才留下
          vx=1.43 vy=0.45 这一条。
          也就是说，靠上一轮的补丁仍然回答不了"导航到底跑了多快"。

        现在每 2s 打一条 INFO（全零的区间不打，避免静止时刷屏）：
            [laser_safety] summary pk_vx=2.10 pk_vy=0.00 pk_wz=0.52
                                  rq_vx=2.60 min_scale=0.81
          * pk_*    = 实际下发（经限速后）的峰值
          * rq_vx   = 上游请求的峰值，区分"没请求"和"被限"
          * min_scale = 区间内最低放行比例

        现场判定表（这是本轮最实用的产出）：
            无 summary 行                 -> 车根本没在动（节点没收到消息）
            rq_vx 低（如 0.8）            -> 规划层没发出高速，
                                             与底盘/安全层都无关 -> 查 TEB
            rq_vx 高但 pk_vx 低           -> 安全层在压速，看 min_scale
            pk_vx 高（接近 2.x）          -> ROS 侧已放行，
                                             速度上不去只能查底盘（固件/电机）

        实测输出（隔离测试环境）：
            [laser_safety] summary pk_vx=0.25 pk_vy=0.00 pk_wz=0.00
                                  rq_vx=0.25 min_scale=1.00

    新增   tools/speed_probe.py —— 把"速度上不去"一次测清
        同时记录 /cmd_vel、/odom_raw、/safety/reason、/race/state，
        输出三者峰值与"回报/指令"比值，并自动给出判定：
          * /cmd_vel 峰值远低于配置 -> 规划层没发出高速（不是底盘问题）
          * /cmd_vel 到 2.x 而 /odom_raw 卡在 ~0.5 -> 底盘固件限幅
          * 比值 < 1 且波动 -> 打滑 / 电压不足
          * 出现 SWEEP_LIMIT scale=0.xx -> 安全层在压速
        用法：
          python3 tools/speed_probe.py                 # 全程
          python3 tools/speed_probe.py --phase nav     # 只看导航段
          python3 tools/speed_probe.py --phase visual  # 只看视觉段

    验证：
        catkin_make --pkg robot_bringup          0 error
        bringup.launch / vision.launch           XML 解析通过
        tools/speed_probe.py                     py_compile 通过
        test_safety_isolated.py                  50 passed / 0 failed
            （期间出现过 KeyError('final')，是测试脚本自身的启动竞态
              —— 节点在测试订阅前就把唯一一条零速消息发完了；
              彻底清理进程后重跑即 50/50，与本轮改动无关。）

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^            accel_x: 1.50/            accel_x: 2.00/' src/vision_control/launch/vision.launch
        sed -i 's/^            accel_y: 0.45/            accel_y: 0.90/' src/vision_control/launch/vision.launch
        git checkout -- src/robot_bringup/src/laser_safety_node.cpp
        rm -f tools/speed_probe.py
        catkin_make --pkg robot_bringup

    ── 下一步需要用户实测才能定的两件事 ──
        1) 底盘真实角速度上限（决定 max_vel_theta 还能不能提）
           把车架空或留出安全空间，发固定 wz，用秒表量转 90° 的时间：
             0.6 rad/s 满速 -> 约 2.6s
           明显更久 -> 底盘转不到 0.6，0.6 反而偏乐观；
           明显更快 -> 可以把 max_vel_theta 提上去试 0.7。
        2) odom_raw 是"回报轮速"还是"实测速度"
           把车顶住墙（轮子堵转）后发前进指令：
             /odom_raw 仍报满速 -> 回报的是指令/轮速（打滑会污染定位）
             /odom_raw 归零     -> 回报的是实测（打滑对定位影响小）

[2026-11-29 P34] 修「在障碍物旁边卡死、必须人推一下才走」——安全层转向死锁

    用户反馈：
        "刚才那个launch转弯的地方慢了一点，然后再一个障碍物旁边卡住了，
         手动推了一下才走，查看日志，是软件的什么问题还是我们要排查硬件"

    ── 先说日志为什么"什么都看不出来" ──
        laser_safety_node 把限速/停车原因只发到 /safety/reason topic，
        **从不写日志**。所以现场查 rosout 只会看到一片正常，
        根本无法区分「软件主动停车」和「硬件不动」。
        这也是这次排查一开始查不到证据的原因。
        已在本轮补上可观测性（见改动 3）。

    ── 排除项（都查过，不是这些） ──
        * 日志里 "trajectory is not feasible" 0 次、"Aborting" 0 次、
          "Recovery" 0 次 —— TEB 一直在正常出速度，没有放弃规划。
          所以不是"规划无解"。
        * 状态机正常流转 NAVIGATING -> SEARCHING -> VISUAL -> FINISHED。
        * 雷达 frame_id=radar_cylinder，经 URDF 三级关节
          (base_link -> dummy_base_link -> radar -> radar_cylinder)
          算出的水平位置 = (0.000, 0.000, z=0.1175)，
          **水平面上正好在车体中心**，footprint 无偏移问题。
        * 雷达驱动的 0 值已转成 inf（lidar_scan.cpp 两个分支都处理了），
          不会出现"假的 0 米障碍物"。

    ── 真正根因：trajectorySafe() 与 escape() 叠加成死锁 ──
        旧代码（src/robot_bringup/src/laser_safety_node.cpp）：

            bool escape(const Obstacle& p, const Twist& cmd) const {
              if(std::abs(cmd.angular.z)>1e-6) return false;   // ← 关键
              ...
            }
            ...
            nearby.push_back({&p, initial, initial<=margin_ && escape(p,cmd)});
            ...
            if(p.initial<=margin_) {
              if(!p.can_escape || distance<p.initial-1e-6) return false;
            }

        两个过严条件叠加：
          (a) 只要某个雷达点距车体 <= margin_(0.025m) 就判"已贴住"；
          (b) "已贴住"时要求 escape() 为真，而 escape() 对**任何**转向
              指令（|wz|>0）直接返回 false。

        于是形成闭环死锁：
            车贴到障碍物 2.5cm 内 + TEB 给带转向的指令
              -> trajectorySafe 立刻 false
              -> tick 里把 candidate 二分缩放（等比缩小，wz 仍非零）
              -> 所有 mid>0 都 false，只有 mid<0.02 才通过 -> 输出全零
              -> 车停死
              -> 下一帧 TEB 仍然给转向指令 -> 永远出不来

        而 TEB 绕过障碍、过弯、脱困**全都靠转向**，
        这里却禁止转向 —— 逻辑上就是死锁。
        人工把车推离障碍物后，点不再满足 (a)，立刻恢复，
        这正是用户观察到的"推一下才走"。
        （转弯时最容易触发，因为转弯一定带 wz —— 和用户"转弯处卡住"的描述吻合。）

    ── 修复思路：按几何位置区分，不放松真正的碰撞保护 ──
        注：不能用"干脆允许所有转向"来修。
        既有单元测试「矩形角扫掠禁止贴边原地旋转」断言
        点(.176,.116)（|x|>L 且 |y|>W，即**角部重合**）时禁止旋转 —— 
        这个安全特性是对的：车角贴着障碍时旋转确实会把角部扫得更深。
        （顺带确认：该测试在旧代码下通过，**并不是**因为几何上真的危险，
          而是被 escape() 的硬规则一刀切挡掉的。但结论方向仍应保留。）

        因此改为：
          * 角部重合(|x|>length_ && |y|>width_)：继续保持禁止旋转（不变）；
          * 纯侧边 / 纯前方贴合：允许旋转，安全性交给 trajectorySafe 的
            逐帧 clearance 检查兜底（它仍会在 clearance 明显恶化时拒绝）。
          * 同时把贴住分支的容差从 1e-6 放宽到 margin_：
            旋转过程中 clearance 必然"先降后升"，
            要求全程不低于初始值等于禁止任何旋转；
            放宽到 margin_(0.025m) 后允许这种暂时下降，
            而直行撞上去时 clearance 会一路变负，仍会被拦。

    改动1  src/robot_bringup/src/laser_safety_node.cpp
        * escape()：|wz|>0 时不再一律 false，
          仅当点在角部重合区时才 false，否则返回 true 交扫掠检查判定
        * trajectorySafe()：贴住分支 `distance < p.initial-1e-6`
          -> `distance < p.initial-margin_`

    改动2  同文件，tick() 记录实际放行比例 applied_scale
        * 原来只有 `if(lo>=0.02) result=scaled(candidate,lo);`，
          外加一句无信息的 reason；现在把 lo 保存下来用于日志与诊断

    改动3  同文件，增加可观测性（本轮最实用的补丁）
        * 新增成员 last_reason_，仅在 reason 变化时打日志（避免 30Hz 刷屏）：
              ROS_WARN("[laser_safety] %s（放行比例 %.2f，请求 vx=%.2f vy=%.2f wz=%.2f）")
              ROS_INFO("[laser_safety] 恢复通行")
        * 今后现场再出现"卡住"，日志里能直接看到
          「是否是安全层停的、停在哪种原因、当时的请求速度是多少」

    验证（用临时探针脚本，场景：雷达点(.05,.12) 纯侧边贴合 + 带转向指令）
        旧代码：
            PASS 矩形角扫掠禁止贴边原地旋转
            FAIL PROBE 贴侧边仍允许转向脱困
            FAIL PROBE 贴侧边仍允许前进转向
        新代码：
            PASS 矩形角扫掠禁止贴边原地旋转
            PASS PROBE 贴侧边仍允许转向脱困
            PASS PROBE 贴侧边仍允许前进转向
        -> 死锁确实存在，且已解除；安全特性保留。

        全量回归 test_safety_isolated.py：
            修复前 49 passed / 1 failed
            修复后 49 passed / 1 failed（失败项完全相同）
        注：唯一失败项「仲裁周期至少20Hz」是**既有失败**，
            与本次改动无关（已用 git stash 对比基线与修复版，结果一致）。
            它是测量 /cmd_vel 实际发布频率，在树莓派上容易受 CPU 抖动影响。
            但这条也提示一个真实风险，见下方"遗留观察"。

    回退：
        cd /home/ubuntu/car01
        git checkout -- src/robot_bringup/src/laser_safety_node.cpp
        catkin_make --pkg robot_bringup

    ── 遗留观察（这次没改，供后续判断） ──
        1) 转弯慢：查了历史，max_vel_theta 0.6 已经是调优上限
           （P29 试过 0.7「过头了」），acc_lim_theta 0.8 也已提高过。
           0.6 rad/s ≈ 34°/s，原地转 90° 本身就要 2.6 秒 —— 
           这是底盘物理能力，不是参数没调好。
           直线提到 2.6 m/s 后对比之下转弯更显慢。
           若确实还要更快，唯一有效途径是启用全向导航能力
           （weight_kinematics_nh 1000 -> 降低，让 TEB 用横移分担转向），
           但会影响全局轨迹形态与定位稳定性，**需要单独评估，不要顺手改**。

        2) laser_safety 在高速下的计算量偏大：
           扫掠步数 steps ∝ braking ∝ speed。2.6 m/s 时最坏
           steps≈613、nearby 覆盖半径≈6.1m（比整个 4x5m 场地还大），
           一次 tick 最坏约 1.5e6 次 clearance 运算，30Hz 下很占单核。
           若后续出现「地图掉帧 / Cartographer 丢扫描 / 控制周期抖动」，
           优先考虑：给 trajectorySafe 的 reach 加一个合理的上限
           （例如 min(6.1, 3.0)m），或把 steps 上限压到 ~300。
           本轮不动，避免和"卡住"这个修复混在一起。

[2026-11-29 P33] 提速：找到"开到 2.2 感觉没变化"的三个真实原因

    用户反馈：
        "能不能导航和最后阶段的速度再往上提高（保证那个大弯能过就行），
         之前开到 2.2 感觉没变化"

    诊断：不是一个原因，是**三层串联把速度抹掉了**。
    每一层单独抬上限都没用，必须同时改 —— 这就是"提到 2.2 感觉没变化"的解释。

    ── 原因① 安全层用保守刹车模型把速度缩回去了 ──
        laser_safety_node 的发送逻辑是
            需要净空 = v² / (2 * linear_deceleration)
        净空不足就按比例缩放速度，而不是直接放行。
        改动前 linear_deceleration = 1.0，于是
            v=2.2 需要 2.42m 净空
        这是 4m×5m 的场地（车常在第 2~3 米的位置，靠墙净空常 < 1m），
        几乎全程达不到 → 安全层一直在把速度往下缩。
        这解释了"上限提到了，实车没快"。

        对比表（需要的前方净空）：
            decel=1.0:  v=1.0→0.50m  v=1.5→1.13m  v=2.2→2.42m  v=2.6→3.38m
            decel=1.3:  v=1.0→0.38m  v=1.5→0.87m  v=2.2→1.86m  v=2.6→2.60m
        取 1.3 的依据：TEB 的 acc_lim_x 已设 1.5，说明底盘能到这个量级的
        加减速；安全层取 1.3（略低于 TEB）留一点余量。

    ── 原因② TEB 加速太慢，短路段根本到不了高速 ──
        acc_lim_x = 1.0 时从 0 加到 2.2 需要 **2.2 秒**。
        B 点到终点只有 5.38m 且中间要过 90° 弯，
        实际每段直线都不到 1.5 秒 → 永远在 1.0~1.3 之间游走，
        规划里写的 2.2 从来没被"用到"。
        这就是"数字变了但手感没变"的第二个来源。

    ── 原因③ 视觉段 max_vy 反向钳制了 vx（不易察觉） ──
        P32 的瞄准矢量把速度合成为
            vx = speed/sqrt(1+k²),  vy = speed*k/sqrt(1+k²),  k = ce*1.15
        当 |vy| 超过 max_vy 时**等比缩小两者**（保持方向不变）。
        于是 max_vy=0.30 变成了前进速度的事实上限：
            center_err  vx@max_vx=1.5 (max_vy=0.30)   (max_vy=0.45)
               0.10            1.49                    1.49
               0.20            1.30                    1.46
               0.30            0.87  <-- 卡住          1.30
               0.50            0.52                    0.78
               0.80            0.33                    0.49
        视觉接管时 center_error 常在 0.2~0.5，所以实车一直跑在 1.0 以下。
        只提 max_vx 完全没用，必须同步提 max_vy。

    改动1  navigation/config/teb_local_planner_params.yaml
        * max_vel_x      2.2 -> 2.6
        * acc_lim_x      1.0 -> 1.5
        * weight_max_vel_x  2 -> 4   （更愿意用高速）
        * weight_acc_lim_x  1 -> 0.5 （少惩罚加速，否则与上一条相互抵消）

        不变量校核（这个必须成立，否则急弯冲过头）：
            刹车距离 = v²/(2·a) = 2.6²/(2×1.5) = 2.25m
            必须 <= max_global_plan_lookahead_distance = 2.8m
            余量 0.55m  ✓
        （对比：max_vel_x=2.6 配 acc=1.0 时需要 3.38m > 2.8m ✗，
          所以 acc_lim_x 必须同步提到 1.5，两者不能分开改。）

        max_vel_theta 0.6 / acc_lim_theta 0.8 **保持不变** —— 这是底盘转向
        能力上限，动了会让 TEB 反复重规划甚至倒车。
        用户约束"保证那个大弯能过"，靠的正是这两个值不动。

    改动2  robot_bringup/launch/bringup.launch
        * laser_safety max_vx            2.2 -> 2.6 （与 TEB 对齐）
        * laser_safety linear_deceleration 1.0 -> 1.3 （原因①）

        max_accel_x/y/yaw = 10.0 已确认不构成瓶颈（安全层只用 deceleration
        估算刹车距离，不用它限速），所以加速度由 TEB 的 acc_lim_x 决定。

    改动3  vision_control/launch/vision.launch
        * max_vx   1.10 -> 1.50
        * max_vy   0.30 -> 0.45 （原因③，否则 max_vx 提升无效）
        * accel_x  1.20 -> 2.00 （否则 1.5 m/s 要 1.25s 才到，视觉段不到 2s）
        * accel_y  0.60 -> 0.90
        * area_stop_clearance 0.30 -> 0.50 （雷达降速带 [0.50,1.00]，
          宽度 0.50m；刹车校核 1.50²/(2×2.00)=0.56m，略宽于带宽但
          0.50m 停止线本身保守，laser_safety 二次兜底，
          若现场贴墙则调到 0.60）

    未验证项（如果实车仍然"没变化"，优先查这一条）：
        底盘 STM32 固件历史上有 MAX_CMD_VX = 500 mm/s 的限幅。
        ROS 侧的 int16_t mm/s 协议本身支持到 32.7 m/s，不是链路瓶颈。
        验证方法：跑一段长直线，同时录 /cmd_vel 与 /odom_raw，
        若 /cmd_vel 峰值 2.0+ 而 /odom_raw 稳定卡在 0.5 左右，
        就是固件限幅，任何 ROS 侧参数都改不动，必须改 32 侧。

    验证：
        bringup.launch XML 解析通过
        vision.launch  XML 解析通过
        teb_local_planner_params.yaml YAML 解析通过
        （本次只改 launch/yaml，无 C++ 改动，无需重编译；
          单元测试 servo_geometry_test/wall_park_test 不受影响）

    回退：
        cd /home/ubuntu/car01
        sed -i 's/^  max_vel_x: 2.6/  max_vel_x: 2.2/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  acc_lim_x: 1.5/  acc_lim_x: 1.0/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  weight_max_vel_x: 4/  weight_max_vel_x: 2/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/^  weight_acc_lim_x: 0.5/  weight_acc_lim_x: 1/' src/navigation/config/teb_local_planner_params.yaml
        sed -i 's/name="max_vx" value="2.6"/name="max_vx" value="2.2"/' src/robot_bringup/launch/bringup.launch
        sed -i 's/name="linear_deceleration" value="1.3"/name="linear_deceleration" value="1.0"/' src/robot_bringup/launch/bringup.launch
        sed -i 's/^            max_vx: 1.50/            max_vx: 1.10/' src/vision_control/launch/vision.launch
        sed -i 's/^            max_vy: 0.45/            max_vy: 0.30/' src/vision_control/launch/vision.launch
        sed -i 's/^            accel_x: 2.00/            accel_x: 1.20/' src/vision_control/launch/vision.launch
        sed -i 's/^            accel_y: 0.90/            accel_y: 0.60/' src/vision_control/launch/vision.launch
        sed -i 's/^            area_stop_clearance: 0.50/            area_stop_clearance: 0.30/' src/vision_control/launch/vision.launch

    现场预期（重要，避免误判）：
        4×5m 场地里 2.6 m/s 需要 2.25m 净空，只有最长直线才可能达到，
        因此**峰值速度**不会全程出现，这是安全设计而非故障。
        真正能感觉到的是"起步更快""过弯后掉速恢复更快"，
        而不是"整段都在飞"。
        现场重点观察日志中 "trajectory is not feasible" 的条数，
        应保持接近 0；若明显增多，按以下顺序回退：
            no_outer_iterations 6 -> 8
            acc_lim_x 1.5 -> 1.2
            max_vel_theta 0.6 -> 0.5

[2026-11-29 P32] 远段改为"瞄准平移"：用指向目标的速度矢量，不转向

    用户反馈（识别早了，但引入新问题）：
        "车在刚识别到的时候（实际上是正对的）先向右转了一个角度，
         失去了目标，然后又搜寻看到了蓝纸再开过去；
         之前不是已经实现很好的看到蓝纸了径直（正对）开过去不就好了，
         反正全向的底盘随便复合速度。"

    判断：用户说得对。P31 的"偏移大就转向"是错误方向。
        全向底盘不需要靠转向来对中，用**合成的平移速度**就能沿直线驶向目标。

    为什么 P31 会"刚识别到就转、把纸甩出去"：
        纸刚进入视场时在画面边缘，center_error 很大（如 0.35）。
        P31 的判据是 "|center_error| > 0.20 就转向"，
        于是识别到的第一帧就猛打方向；转动过程中视野扫过纸，
        纸反而离开 → 丢目标。

    为什么更早的版本（只给 vy）也不行：
        vy 与前向速度无关，车"直着往前开"。
        纸在 30° 外时，随着距离缩短方位角越来越大（atan2(L, D-x) 随 x 增大而增大），
        纸最终滑出视场 → 看到/侧移/丢 的循环。

    正确做法：**速度矢量直接指向目标**（全向底盘的本职能力）
        设 θ = 目标相对车头正前方的方位角，则
            vx = v·cosθ,  vy = v·sinθ
        车沿 θ 方向直线驶向纸。关键性质：
            **沿方位角平移时方位角恒定**
        所以纸会稳定停在画面同一位置（只是面积变大），检测最稳，
        也不会再出现"纸滑出视场"或"猛打方向甩出去"。

        tanθ 由像素偏移估计（小角度近似）：
            图像半宽对应 tan(hfov/2)
            tanθ ≈ center_error * 2*tan(hfov/2) = center_error * aim_lateral_gain
        相机水平视场约 60° → tan30°=0.577 → aim_lateral_gain = 1.15。

    为什么末段仍要转向：
        沿方位角平移时方位角恒定 → center_error 永远不缩小 →
        centered 判据永不成立 → 无法宣告 REACHED，车会一直开到贴脸。
        所以 area 达到 target_area 的 area_align_start_ratio(0.75) 后
        切换为"允许转向把纸拉到中心"，此时距离已近、转一点也不会丢。

    改动  vision_control/include/vision_control/servo_geometry.h
        * 面积分支重构为两段：
            远段（approach_ratio < area_align_start_ratio）：
                **完全不给 wz**，输出
                    k = clamp(center_error * aim_lateral_gain, -2, 2)
                    vx = speed/sqrt(1+k²), vy = speed*k/sqrt(1+k²)
                若 |vy| > max_vy 则 vx/vy 等比缩小（保持方向，只降速），
                避免"方向对了但横移跟不上"导致跑偏。
            末段（>= 该比例）：
                保留 P31 的 area_turn_* 逻辑（|center_error| 大用 wz，小用 vy），
                并有距离自适应增益。
        * 净空降速带改为作用于局部 speed 变量（原来直接改 desired.vx，
          在多段合成下语义不清）。

    改动  vision_control/src/visual_servo_node.cpp
        * 新增参数 aim_lateral_gain(1.15) / area_align_start_ratio(0.75) + 校验

    改动  vision_control/launch/vision.launch
        * 新增上述两项（带完整策略说明与两次失败版本的记录）
        * area_turn_* 保留但注明"仅在末段生效"

    改动  vision_control/test/servo_geometry_test.cpp
        * 新增 FarTargetUsesAimingVectorNoTurning：
            远段 wz 必须为 0；vy/vx 必须等于 center_error*aim_lateral_gain
        * 新增 FarTargetAimingDirectionCorrect：纸在右侧 → vy<0
        * 新增 FarTargetAimingRespectsLateralLimit：
            vy 触顶时 vx 等比缩小，方向不变
        * 新增 NearEndAllowsTurningToCenter：末段应允许 wz
        * 删除 P31 的 LargeOffsetTurnsTowardTarget / LargeOffsetTurnsCorrect
          Direction（那两个断言"远段应转向"，与本版语义冲突）
        * 修正 AdaptiveLateralGainShrinksWhenClose：
          两个采样点都放到末段范围内（0.155 / 0.195），
          因为远段走瞄准矢量、与自适应开关无关

    数值验证（编译出的真实代码）：
        中心偏移 ce     vx      vy     tan实测   tan期望   wz
        +0.00       1.100   0.000   0.000    0.000    0
        +0.08       1.095   0.101   0.092    0.092    0
        +0.15       1.084   0.187   0.173    0.173    0
        +0.25       1.043   0.300   0.287    0.287    0
        +0.35       0.745   0.300   0.402    0.402    0   <- vy 触顶，vx 等比缩小
        +0.45       0.580   0.300   0.518    0.517    0
        方向完全正确，且远段 wz 恒为 0。

    验证：
        catkin_make 全量 0 error
        servo_geometry_test        29/29 PASSED（含 4 个新增）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch XML 解析通过

    现场预期：
        * 刚识别到纸时**不会再有转向动作**，直接斜着（或正着）开过去。
        * 纸在画面里的位置在整个接近过程中基本不变，只是越来越大。
        * 接近到面积达 target_area 的 75% 时才开始转向对中，然后停车。

    调参：
        * 车"跑偏、越走纸越靠边" -> aim_lateral_gain 偏小，
          按实际视场调整：60°→1.15，45°→0.83，75°→1.53。
        * 车"冲得太斜、横移不够" -> max_vy 加大（当前 0.30）。
        * 转向开始得太早，纸又滑出 -> area_align_start_ratio 0.75 -> 0.85。
        * 末段老是压线不宣告到达 -> area_align_start_ratio 0.85 -> 0.70。

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/test/servo_geometry_test.cpp

[2026-11-29 P31] 修"看得到纸却识别不到" + 修"侧移代替转向导致反复丢失"

    用户反馈（转弯已正常，剩两个问题）：
        1. 开始正对蓝纸、能看到纸时没有被识别为目标；
        2. 锁定目标后不朝纸开过去，而是"车左侧正对蓝纸"往前开，
           然后 看到 -> 侧移 -> 丢 -> 再看到 -> 再侧移 -> 再丢，反复。

    ===== 问题 1：检测不到（HSV 像素阈值过严）=====

    日志证据（/home/ubuntu/.ros/log/…14:59 会话，逐条统计 blue_detector 输出）：
        77 次检测采样中 **73 次「候选=0」**，仅 3 次候选=1。
        候选=0 说明 HSV 掩码里**一个连通域都没有** —— 不是几何判据
        （面积/宽高比/填充率）拒掉，而是根本没通过像素阈值。
        同时「丢弃画面上部蓝色」日志为 0 条，排除 P28/P29 的顶部过滤。

    根因：2026-11-27（P17）把 hsv_low_s 从 100 提到 **150**，
        依据是一次近距离、光线充足下的单帧测量（S=255）。
        但远处 / 逆光 / JPEG 压缩都会让饱和度下降，S>=150 把真纸也挡掉了。
        更根本的问题是：**把"严格过滤器"用错了层**。
        本设计是分层判据：
            像素级阈值 —— 应宽松（保住纸的边缘与小目标）
            区域级均值 —— 应严格（剔除反光/白墙）
        P17 让像素级去做严格过滤，等于让两道闸门都变严，
        结果是"纸一旦变暗/变小就完全消失"。

    改动  vision_control/launch/vision.launch
        * hsv_low_s: 150 -> **110**
          冷光白墙实测 S 上限约 100，110 仍能在像素级挡住它；
          同时给真实纸留出充足余量。
        * min_area: 300 -> **180**
          B 点距离下 A4 纸在 320x240 里常只有 15x20 ≈ 300 px，
          边缘被 JPEG 糊掉后低于 300 就被丢。误检由宽高比/填充率/区域均值兜底。
        * min_mean_saturation 保持 130（真实纸实测 255），
          继续作为严格的区域级闸门 —— 恢复"像素宽松 + 区域严格"的设计。

    ===== 问题 2：侧移代替转向（核心 bug）=====

    日志证据：每次 VISUAL 只维持 **2 秒** 就报"目标丢失"回到 SEARCHING，
        连续 7 次后 FAULT。与用户描述的"看到->侧移->丢"完全对应。

    根因：面积分支（墙不可信时走的那条）**只有 vy 横移，完全没有 wz 转向**。
        而**横移不改变目标相对车头的方位角**。
        设纸在车头左侧 30°，车一边前进(x)一边左移(y)：
            纸的相对位置 = (D - x, L - y)
            若横向位移 y 大于前向位移 x，方位角 atan2(L-y, D-x) 反而**变大**
        -> 纸继续向画面边缘滑 -> 超出 ±30° 视场 -> 丢。
        车为了继续"追"纸就持续左移，于是出现"车左侧正对蓝纸往前开"
        （车头仍朝原方向，纸已在正左侧）。

    改动  vision_control/include/vision_control/servo_geometry.h
        * 面积分支新增**转向优先**逻辑：
            |center_error| > area_turn_threshold(0.20)  -> 用 wz 转向
            否则                                        -> 用 vy 横移微调
          两者互斥，避免同时下发冲突指令。
        * 转向时前进速度乘 area_turn_drive_scale(0.5)，避免"边转边冲"。
        * 符号与 vy 同源：纸偏右(center_error<0) -> wz<0 -> 右转，方向正确。

    改动  vision_control/src/visual_servo_node.cpp
        * 新增参数 area_turn_threshold(0.20) / area_turn_kp(0.90) /
          area_max_wz(0.45) / area_turn_drive_scale(0.50) + 参数校验

    改动  vision_control/launch/vision.launch
        * 上述四个参数入 launch（带注释说明"横移不改方位角"的原理）

    改动  vision_control/test/servo_geometry_test.cpp
        * 新增 LargeOffsetTurnsTowardTarget：大偏移(0.35)时必须 wz>0 且 vy=0
        * 新增 LargeOffsetTurnsCorrectDirection：反方向偏移必须 wz<0
        * 修正 AreaFallbackRequiresCentering / AreaFallbackDrivesAndCenters
          Simultaneously / AdaptiveLateralGainShrinksWhenClose：
          原用例用 0.30~0.40 的大偏移验横移，与新的转向逻辑冲突，
          改为 0.08 的小偏移，继续覆盖横移路径。

    ===== 验证 =====
        catkin_make 全量 0 error
        servo_geometry_test        27/27 PASSED（含 2 个新增转向测试）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch XML 解析通过
        visual_servo_node 时间戳 15:23

    ===== 现场确认 =====
        * 远处应能看到绿框（此前是"看不到框"）。
          若仍看不到，把 hsv_low_s 再降到 95（接近但略高于冷光墙的 100 上限时要小心），
          同时把 min_mean_saturation 保持 130 兜底。
        * 锁定目标后应看到车**转向**朝纸，而不是侧着平移。
          /visual_servo/status 的 message 仍是 TRACKING，但 wz 会明显非零。
          若转向过冲（左右摆头），把 area_turn_kp 0.90 降到 0.6，
          或把 area_turn_threshold 0.20 提到 0.28（更晚才开始转）。
        * 若小偏移时仍左右摆，把 adaptive_lateral_min_scale 0.35 降到 0.25。

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/test/servo_geometry_test.cpp

[2026-11-27 P30] 视觉接管提速 + 速度链解耦 + 弯道再优化

    用户三点反馈：
        1. 视觉接管后走得慢（开启接管前挺快），希望速度大点、
           不要"分段/方向地发速度"，流畅一些；
        2. 转那个弯还是有点慢，退了一次；
        3. 下发速度上限能不能改到 2 以上，且保证那个弯没问题。

    ===== 一、视觉接管慢：找到三层限速 =====

    层 1（主因）视觉伺服自身 max_vx = 0.55，而 TEB 是 1.8。
        接管瞬间速度上限降到 1/3，这就是"接管后明显变慢"。
    层 2  "分段发速度"：`servo_geometry.h` 的墙面分支是
            if (!facing) 只发 wz；else if (!centered) 只发 vy；else 只发 vx
        即"一次只动一个轴"。当初理由是"避免用同一像素误差同时偏航和横移"，
        但那只在**只有 center_error 一个测量**时成立。
        墙面可信时有 wall.yaw（控朝向）与 center_error（控横向）两个独立测量，
        不存在同源耦合，完全可以并行。
    层 3  `laser_safety` 的制动模型 deceleration = 0.6（代码默认）。
        它用这个值估算刹车距离，进而决定"离障碍多远开始压速"。
        1.10 m/s 时按 0.6 算需 1.01m，于是墙前很早压速
        （按 1.0 算只需 0.61m）。

    改动  vision_control/include/vision_control/servo_geometry.h
        * 墙面分支重构：vx / vy / wz **同时下发**
            - wz 用 wall.yaw（独立测量）
            - vy 用 center_error（独立测量）
            - vx 按距离误差给；朝向偏差大时按比例降到 30% 但不为零
              （原来 !facing 时 vx 恒为 0，运动被切成段）
        * 保留 brake_factor 减速曲线与反向容差逻辑不变

    改动  vision_control/launch/vision.launch
        * max_vx: 0.55 -> **1.10**（约为 TEB 的一半，视觉段仍求稳）
        * max_vy: 0.20 -> **0.30**
        * accel_x: 0.60 -> **1.20**（否则加速到 1.10 要 1.8s，短距跑不到）
        * accel_y: 0.35 -> **0.60**
        * near_speed / near_distance 保持 0.20 / 0.05

    改动  robot_bringup/launch/bringup.launch
        * 新增 linear_deceleration: 1.0（与 TEB acc_lim_x 对齐）
          安全层用同一数值才自洽：TEB 假设底盘能 1.0 m/s² 加减速，
          安全层若按 0.6 估刹车距离，就会比必要值提前 65% 开始压速。
          若现场出现刹不住/贴墙，先调回 0.8。

    ===== 二、下发速度上限提到 2 以上 =====

    链路核查：
        stm32 协议 int16_t vx (mm/s) -> 上限 32.7 m/s，**链路不受限**；
        真正的限制是 laser_safety_node 的硬校验 `max_vx_<=2`。

    改动  robot_bringup/src/laser_safety_node.cpp
        * max_vx / max_vy 校验上限 2 -> **3**
          （3.0 仍能拦住误填 180 这类错误，同时允许配置 2.2）

    改动  robot_bringup/launch/bringup.launch
        * max_vx: 1.8 -> **2.2**（与 TEB max_vel_x 同步）

    改动  navigation/config/teb_local_planner_params.yaml
        * max_vel_x: 1.8 -> **2.2**
        * acc_lim_x: 0.8 -> **1.0**
        * max_global_plan_lookahead_distance: 2.5 -> **2.8**
          必须满足"刹车距离 <= 前瞻"这个不变量，否则急弯冲过头再倒车：
              2.2² / (2 * 1.0) = 2.42m  <=  2.8m（余量 0.38m）  ✓
          不宜再大：3.0 会显著增加优化变量，Pi 4B 上规划周期变长、
          角速度指令断续（P24 实测"慢慢转"）。

    ===== 三、弯道仍慢/退了一次 =====

    关键修正：**max_vel_theta 0.7 收回到 0.6**。
        P29 把 max_vel_theta 提到 0.7 是个错误方向：
        底盘实际能力约 0.5 rad/s（手柄右摇杆满推 = joy_repeat scale_vth 0.5）。
        若 TEB 按 0.7 规划而底盘只给 0.5，跟踪误差 40%，
        TEB 发现没跟上就会重规划甚至倒车 —— 这正好解释了"退了一次"。
        0.6 只比手推满高 20%，属可控余量。

    改动  navigation/config/teb_local_planner_params.yaml
        * max_vel_theta: 0.7 -> **0.6**
        * no_outer_iterations: 5 -> **6**
          （直角弯初始轨迹常已穿入障碍，需要更多迭代拉出可行解；
            不足时报 "trajectory is not feasible" 并重置 -> "动一下停一下"）
        * 新增 weight_optimaltime: **2.0**（默认 1.0）
          让优化器更偏向"用时短"的解，减少"宁可倒车慢慢摆"被选中的概率

    ===== 验证 =====
        catkin_make 全量 0 error
        servo_geometry_test        25/25 PASSED（含 2 个新增）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        bringup.launch / vision.launch XML 解析通过
        laser_safety_node 与 visual_servo_node 均于 18:32 重新编译
        不变量核对：刹车 2.42m <= 前瞻 2.8m ✓

        新增测试：
            WallBranchCombinesAxesSmoothly：墙面偏 + 目标偏时，
                wz/vy/vx 必须同时非零（旧实现 vx 恒为 0）
            WallBranchDrivesWhileCentering：朝向已对正但未居中时，
                vx 与 vy 必须同时非零
        改写测试：
            SeparateYawLateralAndForwardWithRosSigns：
                不再断言"非当前轴必须为 0"，改为断言方向符号正确

    ===== 现场注意事项（重要）=====
        * 32 侧固件历史限幅 MAX_CMD_VX=500mm/s。若实车卡在 ~0.5 m/s，
          说明固件在限速，需 32 侧放行才能真的跑到 2.2。
          验证方法：直线跑时 echo /cmd_vel 对比 /odom_raw 的实际速度。
        * 2.2 m/s 在 acc_lim_x=1.0 下需 2.42m 刹停；
          小场地内安全层会在墙前主动压速，全速只出现在长直道中段，
          这是刻意的安全行为，不是故障。
        * 若弯道仍报 "trajectory is not feasible"，下一步把
          no_outer_iterations 提到 8；若转弯时听到轮子打滑，
          把 max_vel_theta 回到 0.5。
        * 若视觉段出现左右摆动（提速后可能重新出现），
          把 adaptive_lateral_min_scale 0.35 -> 0.25。

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/test/servo_geometry_test.cpp \
                        src/robot_bringup/src/laser_safety_node.cpp \
                        src/robot_bringup/launch/bringup.launch \
                        src/navigation/config/teb_local_planner_params.yaml

[2026-11-27 P29] 顶部过滤改为"已锁定目标绕过" + 修 90° 弯 not feasible 卡顿

    用户实测两个问题：
        * 到达终点后又开始转；
        * 90° 弯突然慢了很多，动的一下一下的。

    ===== 问题一：到达终点后又开始转 =====
    这是我自己在 P28 引入的 bug。

    日志：18:09:55~56 目标丢失 1.0s 达 1.5s 阈值 -> VISUAL 退出 -> SEARCHING。
    根因：P28 的 max_center_y_ratio=0.30 无条件过滤画面顶部。
          车接近终点时蓝纸在画面里不断上移，到很近时跑进顶部区域被过滤
          -> 目标消失 -> VISUAL 退出 -> 状态机回 SEARCHING 又开始转圈。

    改动  vision_control/src/blue_detector_node.cpp
        * 新增 confirmed_hits_：连续成功发布的帧数
        * 新增 filter_bypass_frames（默认 5）：
            confirmed_hits_ >= 5 -> 视为"已锁定目标"，**绕过顶部过滤**
          - 新出现的顶部蓝色仍被过滤（防天花板灯误检）
          - 已跟踪的目标上移到顶部时继续发布（车贴近纸的正常现象）
        * 目标真正离开视野超过 track_memory_time 时 confirmed_hits_ 清零，
          保证远处置信不会污染新一轮检测
        * 绕过触发时打日志便于现场确认：
            "已锁定目标上移至顶部区域(y=0.08)，绕过滤继续发布（已确认 23 帧）"

    改动  vision_control/launch/vision.launch
        * max_center_y_ratio: 0.30 -> 0.15（按用户要求更低，更严格地排除顶部误检）
        * 新增 filter_bypass_frames: 5

    ===== 问题二：90° 弯卡顿 =====
    日志：18:10 会话出现 **14 次** "trajectory is not feasible. Resetting
          planner..." 与 2 次 oscillation。
          每次重置 -> 规划器清空 -> 车停下等新轨迹 -> "动的一下一下的"。

    根因（三条叠加）：
        1. no_outer_iterations = 3 偏少（默认 4）。
           直角弯处初始轨迹（由全局路径生成）常已穿入障碍，
           3 次外迭代不足以拉出可行解。
        2. max_vel_theta = 0.5 转 90°(1.57rad) 需 3.1s。
           TEB 的时间最优目标与"慢转"冲突，宁可报 not feasible 也不给解。
        3. obstacle_poses_affected = 30 在直角弯处约束过载。
           两侧都是墙时局部代价地图障碍点很多，每个点影响 30 个位姿，
           总约束数上千，优化器难以收敛。

    改动  navigation/config/teb_local_planner_params.yaml
        * no_outer_iterations: 3 -> **5**（更多次尝试才能从碰撞初值脱出）
        * max_vel_theta: 0.5 -> **0.7**（转 90° 从 3.1s 降到 2.2s）
        * obstacle_poses_affected: 30 -> **15**（约束量减半，同时省 CPU）

    安全性说明：
        原地转不涉及平移，laser_safety 对旋转只做扫掠检查；
        min_obstacle_dist 仍为 0.08，真实防撞由激光安全层兜底。

    ===== 验证 =====
        catkin_make 全量 0 error
        servo_geometry_test        23/23 PASSED
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch XML 解析通过
        blue_detector_node 时间戳 18:15
        生效值：max_center_y_ratio=0.15, filter_bypass_frames=5,
                max_vel_theta=0.7, no_outer_iterations=5, obstacle_poses_affected=15

    ===== 现场确认 =====
        * 到达终点时应看到日志：
            "已锁定目标上移至顶部区域(y=0.xx)，绕过滤继续发布（已确认 N 帧）"
          且不再出现"到达后又转圈"。
        * 90° 弯处应看到 "trajectory is not feasible" 次数大幅减少
          （理想为 0）；若仍有，下一步可把 no_outer_iterations 提到 7，
          或临时把 weight_kinematics_nh 从 1000 降到 500（会有蟹行打滑风险，最后再试）。
        * 若顶部仍有误检（天花板灯被当目标），说明该灯被连续跟踪了 5 帧以上，
          把 filter_bypass_frames 提到 10，或把 max_center_y_ratio 降到 0.10。

    回退：
        git checkout -- src/vision_control/src/blue_detector_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/navigation/config/teb_local_planner_params.yaml

[2026-11-27 P28] 导航途中看到稳定目标即接管 + 检测过滤画面顶部蓝色

    用户反馈与需求：
        * "刚才跑了一个建图，很稳很稳，难道就是接触不好"
          -> 印证 P27 的判断：丢帧（1157 次）才是建图变差的主因，
             改回 correlative=false 后恢复正常。接触问题暂不做改动。
        * 需求 1：导航过程中看到稳定目标就直接开过去；
        * 需求 2：蓝色中心点在画面上 30% 区域内时过滤掉，不作为目标。

    ===== 需求 1：导航途中视觉抢占 =====

    改动  decision/src/race_state_machine_node.cpp
        * NAVIGATING 状态的视觉抢占判据由**单帧**改为**稳定**：
            原：allow_visual_during_navigation_ && targetFresh()
            新：allow_visual_during_navigation_ && targetFresh()
                 && !target_first_time_.isZero()
                 && (now - target_first_time_) >= target_stable_time_(0.4s)
          原实现一帧新鲜就抢，一闪而过的蓝色（反光、衣物）会误触发，
          导致取消 move_base 目标后视觉又立即丢失，白跑一趟。
          新判据与 SEARCHING 里"稳定锁定"的判据一致，语义统一。
        * 参数默认值 false -> true（与 launch 同步）

    改动  decision/launch/race.launch
        * allow_visual_during_navigation: false -> **true**

    行为：导航途中若连续 0.4s 看到蓝目标，立即取消 move_base 目标并转
          VISUAL，由视觉伺服直接接近；不会再走完 B 点再转圈找纸。

    ===== 需求 2：画面顶部 30% 过滤 =====

    改动  vision_control/src/blue_detector_node.cpp
        * 新增参数 max_center_y_ratio（默认 0.30，范围 [0,1]，1.0=关闭）
        * 发布目标前检查归一化中心 y：ny < 0.30 则**不发布**
        * 被过滤的目标在调试图上画**灰框**（不画红点），
          便于现场确认过滤是否过严/过松
        * 日志："丢弃画面上部蓝色：中心 y=0.xx < 门限 0.30（框 WxH，面积 N）"
        * 参数校验加入范围检查

    改动  vision_control/launch/vision.launch
        * 新增 max_center_y_ratio: 0.30（带注释说明调法）

    为什么这样设计：
        终点蓝纸贴在靠近地面的墙上，正常出现在画面中部偏下；
        画面顶部 30% 内的蓝色多为天花板灯、高处蓝色标识、远处墙面上沿，
        不可能是终点。用位置这一强先验过滤，比继续调颜色阈值更可靠。

    ===== 验证 =====
        catkin_make 全量 0 error
        servo_geometry_test        23/23 PASSED
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch / race.launch XML 解析通过
        生效值确认：max_center_y_ratio=0.30, allow_visual_during_navigation=true

    ===== 现场注意 =====
        * 如果近距离时纸跑到画面上部被误过滤（表现为车到了纸前却不停），
          把 max_center_y_ratio 降到 0.20；彻底关闭设为 1.0。
        * 导航途中接管后，若视觉又丢失，会按 VISUAL 的规则回 SEARCHING
          重搜而非重发导航目标——这是刻意的：宁可原地找纸，也不要退回
          远程导航再绕一圈。
        * 顶部过滤同时也减少了远端分级（橙框）的误检来源，
          因为天花板灯的蓝色不会再进入候选。

    回退：
        git checkout -- src/decision/src/race_state_machine_node.cpp \
                        src/decision/launch/race.launch \
                        src/vision_control/src/blue_detector_node.cpp \
                        src/vision_control/launch/vision.launch

[2026-11-27 P27] 撤回 P26 的错误改动：correlative=true 导致大量丢帧、建图变差

    用户反馈：改完 P26 后建图"更差了"。

    实测数据（今天各建图会话的 "Ignored subdivision" 丢帧次数）：
        14:41  correlative=false ->    0 帧
        14:44  correlative=false ->    0 帧
        15:18  correlative=false ->    1 帧
        16:16  correlative=false ->    0 帧
        16:21  correlative=false ->    0 帧
        16:51  correlative=true  -> **1157 帧**   <-- P26 改动之后
    相关性极其清晰：一旦把 use_online_correlative_scan_matching 改回 true，
    丢帧从个位数直接跳到 1157。

    机制（已核对 sensor_bridge.cc:240）：
        if (previous_subdivision_time >= current_subdivision_time) {
            LOG(WARNING) << "Ignored subdivision ...";
            continue;      // 整帧丢弃
        }
        相关匹配是暴力搜索（平移 x 角度网格），Pi 4B 上单帧耗时显著增加，
        Cartographer 处理速度跟不上 30Hz 雷达 -> 队列积压 ->
        时间戳失去单调性 -> 大量丢帧 -> 建图出现墙面重影、整体歪斜、
        赛道外大片扇形（丢帧处扫描叠加错位造成）。

    我这几轮的判断反复（记录下来避免再犯）：
        11-26 P19：设为 false（方向正确）
        11-27 P25：误以为它是"地图随机飘"的元凶，改回 true（**错**）
        11-27 P26：在 true 的状态下建图，结果更差
        11-27 P27：实测丢帧 1157，确认 true 在本车算力下不可用，改回 false

    改动  robot_slam/config/mapping.lua
        * use_online_correlative_scan_matching: true -> **false**
          （注释里写清了完整的数据依据与历史沿革）

    保留不变：
        * missing_data_ray_length = 5.0（P26 引入）
          这一项与丢帧无关，逻辑上只会**减少**自由空间过标注，
          不会抹掉真实墙体（墙体由 hits 标注，misses 只影响自由空间）。
          保留它可以让"越墙射线"扫出的扇形更小。
        * translation_weight = 10.0 / rotation_weight = 40.0
          今天 0 丢帧的那几次会话（16:16/16:21）用的就是这组值，可用。
        * max_range = 8.0 / min_range = 0.1

    "地图随机飘"的问题仍未定论（P25 的动机）：
        那次的判断依据不足，现在看更可能是某次会话 CPU 饱和导致丢帧，
        而非 correlative 配置本身。后续若再出现飘移：
            1. 先查该次会话日志的 "Ignored subdivision" 计数
               若 > 100，基本可确认是 CPU 饱和
            2. 可选降低雷达频率：Lidar_ROS1_Driver/launch/lidar_scan.launch
               的 scanfreq 30 -> 20（驱动支持 10/20/25/30）
               直接减半每秒处理量，是缓解 CPU 饱和最有效的一招。
               副作用：扫描更稀疏，但 20Hz 对建图/导航/安全层都够用。
            3. 或直接重启一次 launch 重新收敛，不必重建图。

    验证：
        Cartographer 实测加载 mapping.lua，error/CHECK 计数 = 0

    现场预期：
        * 建图不再出现大面积重影/歪斜
        * 赛道外扇形比 P1（missing=8.5）更小
        * 若仍出现扇形，说明确有越墙测距，可把 missing 再降到 4.0

    回退：
        git checkout -- src/robot_slam/config/mapping.lua

[2026-11-27 P26] 修"新建地图在赛道外出现放射状扇形"（missing_data_ray_length 过大）

    现象（用户对比两张图）：
        P1（今天新建的图）：赛道外出现成片放射状扇形，有清晰的射线纹理；
        P2（昨天建的图）：干净，没有扇形。

    根因：TRAJECTORY_BUILDER_2D.missing_data_ray_length = 8.5
        该参数含义是"激光某方向**没有回波**时，沿该方向画出的自由空间射线长度"。
        白板墙较矮，雷达转动时某些方向能越过墙顶 / 穿过墙缝射向远处，
        8 米内没有回波 -> 每条无回波射线被画成 **8.5 米长**的自由空间。
        车在原地转一圈，这些射线就扫出一片扇形（P1 图里能看到的放射纹）。
        场地实测约 4m x 5m（对角线 6.4m），8.5m 远超场地，
        所以射线必然画到赛道外。

    为什么 P1 有、P2 没有（配置相同，差异在过程）：
        两次建图的参数一致，区别在于 P1 建图时车在某处原地转动，
        那个位置恰好能越过矮墙看到外面（例如靠近开口/缝隙的方向）；
        P2 建图时没有这个条件。
        所以这是"过程触发 + 参数放大"的组合，不是地图文件的问题。

    危害（不只是难看）：
        扇形区域被标记为**自由空间**，不是"未知"。
        导航侧 track_unknown_space=false 只把**未知**当障碍，
        "自由"是可通行的 -> 全局规划器有可能把路径规划到赛道外。
        这与之前 P20 修的"路径绕到地图外"是同一类风险的另一个来源。

    改动  robot_slam/config/mapping.lua
        * missing_data_ray_length: 8.5 -> **5.0**（回到 Cartographer 默认值）
          5.0 仍能覆盖场地内全部有效测距（从任意位置到任一墙面都在 5m 内），
          又不会把无回波射线画到场地外。
        * max_range 保持 8.0（它只用于丢弃超过 8m 的回波，
          4x5m 场地内几乎不触发，无需改动）
        * 顺带清理了一处重复的注释行

    验证：
        Cartographer 实测加载 mapping.lua 通过，无 error / CHECK failed。

    现场注意事项（重要）：
        1. **这张图需要重建**。已经画上去的扇形是历史数据，
           改参数只影响今后新建的图。
        2. 建图时尽量避免在靠近开口/墙缝的位置长时间原地旋转。
           若必须转圈（例如找蓝纸），先开到场地中部再转。
        3. 建完图建议看一眼 RViz：赛道外若还有大片浅色（自由）区域，
           说明仍有越墙测距，可把 missing_data_ray_length 再降到 4.0。

    另：这两张图的对比也印证了 P25 的判断 ——
        P1 与 P2 的差异不是"地图文件损坏"或"标定漂移"，
        而是建图过程与参数交互的结果。

    回退：
        git checkout -- src/robot_slam/config/mapping.lua

[2026-11-27 P25] 修地图随机飘 + 转弯半径过大 + 按规则放宽停车判据

    三个问题，根因各不相同。

    ===== 一、地图又飘了（同一张图，前两次正常）=====

    用户实测：这几次 launch 用的是同一张建好的图，前两次正常，
    第三次地图整体又飘了一个角度。

    "同一份地图、时好时坏"是**无状态收敛**问题的典型特征，
    而不是地图文件或标定错了。根因在我 11-26（P19）的改动：

        TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false

    为什么这是错的：
        false 时位姿初值完全依赖 use_pose_extrapolator（里程计外推）。
        麦轮打滑时外推误差可达数厘米/数度，Ceres 从错误初值出发，
        很容易收敛到错误的局部极小值 -> map->odom 跳变 -> 地图整体偏转。
        而相关匹配的作用正是"在一个搜索窗口内暴力找出最优初值"，
        即使里程计不准也能把初值拉回正确区域，Ceres 再精细优化。
        所以关掉它等于拆掉了稳健性保护，剩下纯靠打滑的里程计赌博。
        localization.lua include mapping.lua，所以纯定位同样受影响。

    改动  robot_slam/config/mapping.lua
        * use_online_correlative_scan_matching: false -> **true**
          （注释里写清了"为什么上次判断错了"）
        * translation_weight 保持 10 / rotation_weight 保持 40（默认比例）

    ===== 二、90° 转弯半径突然很大，绕到障碍物前面 =====

    这是我上一轮（P24）补 footprint_model 带来的副作用：
        0.35m 长的车体在直角处做非完整约束转弯（weight_kinematics_nh=1000）时，
        多边形外沿再要求 min_obstacle_dist=0.18m 间距，原地转就判为碰撞，
        TEB 只能规划一个大圆弧绕过去 -> 绕到障碍物前面，反而更慢。

    改动  navigation/config/teb_local_planner_params.yaml
        * min_obstacle_dist: 0.18 -> **0.08**
          补齐 polygon footprint 后，车体尺寸已由多边形精确表达，
          再叠加 0.18m 就过于保守。0.08 只作"别贴着障碍"的软约束，
          真实安全性由 laser_safety 的扫掠检查兜底。

    ===== 三、最后微调动一小点、费时且没必要 =====

    按 REQUEST.md 规则核算（这是关键依据）：
        终点区 0.8 x 0.8 m
        车体投影 0.35 x 0.22 m = 0.0770 m2
        要求"2/3 投影面积在区内" -> 允许露在外面 0.0257 m2
        车居中时余量：纵深 0.225m、横向 0.290m
        -> **纵深最大可偏 0.342m、横向最大可偏 0.363m**

    而原参数：distance_tolerance=0.03、center_tolerance=0.06，
    换算成实际偏差只有 3cm / 3cm —— **比规则严了 10 倍以上**。
    那些微调修正的量远小于规则允许值，属于纯浪费。

    改动  vision_control/launch/vision.launch
        * distance_tolerance: 0.03 -> **0.08**（纵深 8cm，允许 34cm）
        * center_tolerance:   0.06 -> **0.18**（横向约 9.4cm，允许 36cm）
        * reverse_deadband:   0.05 -> **0.10**（过冲 10cm 内直接认到位）
        * near_speed:         0.12 -> **0.20**
        * near_distance:      0.08 -> **0.05**（爬行区缩到 5cm）
        * stable_time:        0.6  -> **0.35**
        * stable_frames:      3    -> **2**
        新值仍比规则允许值严 3 倍以上，留足安全余量。

    改动  vision_control/src/visual_servo_node.cpp
        * 参数校验 stable_time 下限 0.3 -> 0.2、stable_frames 下限 3 -> 2
          （否则新配置会被校验拒绝、节点启动失败）

    ===== 验证 =====
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        23/23 PASSED
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch XML 解析通过
        Cartographer 实测加载 localization.lua 与 mapping.lua 均无 error/CHECK
        TEB YAML 解析通过：
            footprint_model=polygon, min_obstacle_dist=0.08
            acc_lim_x=0.8, lookahead=2.5, 刹车 2.02m <= 2.5m ✓

    ===== 现场预期 =====
        * 地图不再随机飘（若仍飘，说明是初始位姿收敛问题，
          需要检查启动时车是否停在建图起点附近）
        * 90° 转弯恢复小半径原地转，不再绕大圈
        * 最后停车阶段明显更快：横向容差从 3cm 放到 9.4cm，
          基本不再需要来回修正

    ===== 说明与遗留 =====
        * 关于"地图角度轻微偏差"：Cartographer 前端残差无法完全消除，
          只要 B 点与路径都能用即可。若某次偏差大到不可用，
          直接重启一次 launch 让它重新收敛，不必重新建图。
        * 若停车后发现车"露在区外"，按规则核算还有 3 倍余量，
          说明 zone 中心与纸的实际位置关系与本假设不符，
          需要现场实测一次"车停稳后离墙距离"再回调 standoff。

    回退：
        git checkout -- src/robot_slam/config/mapping.lua \
                        src/navigation/config/teb_local_planner_params.yaml \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/src/visual_servo_node.cpp

[2026-11-27 P24] 修 90° 转弯变慢（TEB 缺 footprint_model）+ 修接近终点左右摇摆

    现象（用户实测 15:18 会话）：
        * 90° 转弯又在慢慢转（上次还是流畅的）；
        * 终点在终点墙靠右位置；在 B 点转到看到终点后向前走一段，
          开始原地左右小幅摇摆，蓝纸在画面里"完全不出现 -> 正常识别"
          反复 2~3 次才开到终点。

    ===== 问题一：90° 转弯变慢 =====

    日志证据（/home/ubuntu/.ros/log/63ed5148-.../rosout.log）：
        15:16:06 No robot footprint model specified for trajectory optimization.
                 Using point-shaped model.
        15:16:15~17 TebLocalPlannerROS: trajectory is not feasible.
                     Resetting planner...        （连续 4 次）

    根因 1（长期隐患，本次才发现）
        TEB **从未配置 footprint_model**，一直用点模型。
        点模型下 TEB 把车当质点做碰撞检测，但同时又受 min_obstacle_dist(0.18)
        约束要离障碍 0.18m。在 90° 直角弯这种狭窄处两个条件无法同时满足
        -> 反复 "trajectory is not feasible" -> 规划器持续重置
        -> 角速度指令断续 -> 表现为"慢慢转"。
        为什么以前没这么明显：P22 把 lookahead 从 2.0 提到 3.0，
        优化变量增加约 50%，Pi 4B 上每次重置的代价更大，问题被放大。

    根因 2（P22 改得过头）
        lookahead 3.0 增加优化负担；acc_lim_x 1.0 让 TEB 考虑更激进的
        加减速，在直角弯处更容易无解。

    改动 1  navigation/config/teb_local_planner_params.yaml
        * **新增 footprint_model**（polygon，与 costmap 的 footprint 一致：
          [-0.175,-0.11] ~ [0.175,0.11]，35cm x 22cm）
          TEB 能正确判断"车体是否能通过"，不再无解。
        * acc_lim_x: 1.0 -> 0.8
            约束要两头兼顾：太小则刹车距离超过前瞻（原 0.5 时 3.24m > 2.0m），
            太大则直角弯更易无解。0.8 对应刹车 1.8²/(2*0.8) = 2.03m。
        * max_global_plan_lookahead_distance: 3.0 -> 2.5
            2.5m 已覆盖刹车距离 2.03m（余量 0.47m），又比 3.0 省算力。

    ===== 问题二：接近终点左右摇摆 =====

    现象还原：蓝纸"完全不出现 -> 正常识别"反复 2~3 次
        = 典型的横移限环（limit cycle）：横移过冲 -> 纸滑出画面 ->
          反向修正 -> 又过冲。

    根因：横向增益不随距离变化。
        车越近，同样的像素偏差对应的**实际横向距离越小**
        （视野张角固定，距离缩小则同样的像素跨度对应的线宽缩小），
        用固定增益 kp_y(0.45) + max_vy(0.20) 必然冲过头。
        终点在墙靠右时初始横向偏差大，更容易触发。

    改动 2  vision_control/include/vision_control/servo_geometry.h
        * 新增 enable_adaptive_lateral（默认 true）
        * 新增 adaptive_lateral_min_scale（默认 0.35）
        * 面积档横向控制改为按接近程度缩放增益与限幅：
            near_ratio = clamp(area / target_area, 0, 1)
            scale      = 1 - (1 - min_scale) * near_ratio
            gain = kp_y * scale,  limit = max_vy * scale
          最近时增益降到 35%，横移更柔和。
        * 关闭开关即退回固定增益（旧行为）

    改动 3  vision_control/src/visual_servo_node.cpp
        * 读取上述两个参数 + 参数校验（scale 必须在 (0,1]）

    改动 4  vision_control/test/servo_geometry_test.cpp
        * 新增 AdaptiveLateralGainShrinksWhenClose：
            同样 0.3 的偏差，近距离的 vy 必须小于远距离，且不为零；
            关闭开关后两者必须相等（退回旧行为）。
        * 顺带修正一处注释误合并（P23 编辑时把两行注释并成了一行）

    验证：
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        23/23 PASSED（含 1 个新增）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        TEB YAML 解析通过，footprint_model 正确读入，
        刹车距离 2.02m < 前瞻 2.5m

    诚实的边界说明：
        我用理想条件（无检测噪声、无控制延迟）模拟横向收敛，
        固定增益与自适应增益都能收敛、无反向，说明**摇摆来自实车噪声
        与链路延迟**，自适应增益是"降低过冲敏感度"的对症措施，
        必须在实车验证。若仍摇摆，下一步可：
          * adaptive_lateral_min_scale 0.35 -> 0.20（更柔和）
          * kp_y 0.45 -> 0.30
          * center_tolerance 0.06 -> 0.09（加大死区，减少无效修正）

    现场调参（TEB）：
        * 转弯仍卡顿 -> 看日志是否还有 "trajectory is not feasible"；
          若有，说明该处代价地图确实过窄，需看 costmap 膨胀或场地空间
        * 转弯仍慢但无 not feasible -> lookahead 2.5 -> 2.2
        * 急弯冲过头 -> acc_lim_x 0.8 -> 1.0、lookahead 2.5 -> 2.8

    回退：
        git checkout -- src/navigation/config/teb_local_planner_params.yaml \
                        src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/test/servo_geometry_test.cpp

[2026-11-27 P23] 修"对齐后往后退一下" + 停车阶段提速 + 净空改线性降速带

    现象（用户实测 + 日志交互记录）：
        * 前往终点途中，对齐之后往后退了一下（后退前那段挺快的）；
        * 再往前停车，最后停车阶段很慢。

    日志：14:43:16 VISUAL -> 14:43:38 FINISHED，VISUAL 共 22 秒。

    三个独立原因，逐个处理：

    一、为什么后退（核心）
        后退来自 servo_geometry.h 的这一行：
            desired.vx = clamp(kp_x * distance_error,
                               -min(max_reverse, speed_limit), speed_limit);
        distance_error = wall.distance - standoff(0.45)，为负时输出负速度。
        触发链：
          面积档以 0.55 m/s 快速接近（"后退前那段挺快的"）
          -> 墙距进入 standoff*3 = 1.35m 时切到贴墙精调档
          -> 旧减速曲线 brake_limit = sqrt(2*a*(|d|-tol)) 在 accel=0.6 下，
             0.55 m/s 需 0.25m 刹停，而曲线只在 |误差| < 0.28m 才生效
          -> 余量仅 3cm，加上控制链路延迟（激光->TF->拟合->伺服->仲裁
             ->安全层->底盘，约 0.2~0.4s ≈ 0.1~0.2m 行程）必然冲过头
          -> distance_error < 0 -> 输出负速度 -> 后退 -> 再往前 -> 来回蹭

        改动 a  brake_factor = 0.70（新增）
            减速曲线乘 0.7，提前 30% 开始减速，给链路延迟留余量。
        改动 b  reverse_deadband = 0.05（新增）
            过冲在 5cm 以内直接认到位，不后退。
       改动 c  容差判定改为**非对称**：
            旧：|distance_error| <= tolerance(0.03)  -> 冲过 3cm 就要退回来
            新：distance_error <= tolerance
                且 distance_error >= -max(tolerance, deadband)
            即"比 standoff 远只允许 3cm（继续前进修正），
                比 standoff 近允许 5cm（过冲认到位，不后退）"。
            deadband=0 时自动退回对称行为（向后兼容）。

    二、停车阶段太慢
        旧：near_speed=0.05 / near_distance=0.15 -> 最后 15cm 以 0.05 m/s
            爬行需 3.0s，加 stable_time=0.8s 稳定判定，共 3.8s。
        新：near_speed=0.12 / near_distance=0.08 -> 最后 8cm 约 0.67s，
            stable_time 0.8 -> 0.6，共约 1.3s。**节省约 2.5 秒。**
        安全性：0.12 m/s 在 accel_x=0.6 下刹停仅需 1.2cm，绰绰有余。

    三、顺带修掉一个更危险的问题：净空是硬切不是降速带
        P21 加的 area_stop_clearance=0.30 原来是硬切：
            净空 <= 0.30 -> vx 直接 = 0
        但 0.55 m/s 需要 0.25m 才能刹停，硬切必然冲过头 ——
        这正是之前"侧着过去时撞到墙"的原因。
        现在改为**线性降速带** [0.30, 0.60]：
            净空 >= 0.60 -> 全速
            0.30 ~ 0.60  -> 线性降速
            <= 0.30      -> 停止
        实测各点刹停距离都留在停止线之上：
            净空 0.60 -> 0.550 m/s，需 0.252m，停在 0.348m
            净空 0.50 -> 0.367 m/s，需 0.112m，停在 0.388m
            净空 0.45 -> 0.275 m/s，需 0.063m，停在 0.387m
            净空 0.40 -> 0.183 m/s，需 0.028m，停在 0.372m
            净空 0.35 -> 0.092 m/s，需 0.007m，停在 0.343m

    改动文件：
        vision_control/include/vision_control/servo_geometry.h
            新增 brake_factor / reverse_deadband
            at_distance 改非对称容差
            减速曲线乘 brake_factor
            area_stop_clearance 由硬切改为线性降速带
        vision_control/src/visual_servo_node.cpp
            读取 brake_factor / reverse_deadband + 参数校验
        vision_control/launch/vision.launch
            near_speed 0.05 -> 0.12
            near_distance 0.15 -> 0.08
            stable_time 0.8 -> 0.6
            新增 brake_factor: 0.70 / reverse_deadband: 0.05
        vision_control/test/servo_geometry_test.cpp
            SeparateYawLateralAndForwardWithRosSigns：
              末段断言由"4cm 过冲应后退"改为"应停住不后退"（语义变更）
            新增 SignificantOvershootStillReverses：过冲 12cm 仍必须后退
            新增 ZeroDeadbandRestoresSymmetricTolerance：deadband=0 退回旧行为
            新增 AreaClearanceRampsLinearly：降速带线性性（远离全速、
              带内递减、低于停止线归零）

    验证：
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        22/22 PASSED（含 3 个新增/改写）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch XML 解析通过
        visual_servo_node 时间戳 15:02

    现场调参：
        * 仍偶尔后退 -> reverse_deadband 0.05 -> 0.08（容忍更大过冲）
        * 停得不够准   -> reverse_deadband 0.05 -> 0.03
        * 仍冲过停止线 -> area_stop_clearance 0.30 -> 0.35（降速带整体前移）
        * 想更快停      -> near_speed 0.12 -> 0.18、stable_time 0.6 -> 0.4
        * 退回旧行为    -> brake_factor: 1.0、reverse_deadband: 0

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/test/servo_geometry_test.cpp

[2026-11-26 P22] 修正 90° 急弯倒退的真正原因（前瞻距离 < 刹车距离）

    用户澄清（重要，修正我上一轮的判断）：
        * 不是大弯道回退，主要是**那个 90° 急弯**偶尔会倒退，而且不是每次都出现；
        * 大的曲线 / 略有些弯的行驶都很好；
        * 追问："你改的是这个吗？"

    诚实回答：**不是。** 我上一轮改的 acc_lim_theta(0.5->0.8) 只能算次要因素。
        实测核算：90° 原地转（1.571rad）在 max_vel_theta=0.5 下
            acc_lim_theta=0.5 -> 约 3.64s
            acc_lim_theta=0.8 -> 约 3.45s
        只差 0.19s，不足以解释"偶尔倒退"。

    真正的根因（数值核算）：
        max_vel_x                    = 1.8 m/s
        acc_lim_x                    = 0.5 m/s^2
        刹车距离 = v^2/(2a)          = 1.8^2/(2*0.5) = 3.24 m
        max_global_plan_lookahead    = 2.0 m          <- 只有 2.0m！

        TEB 只能看到前方 2.0m，但按它自己规划的减速度需要 3.24m 才能停下。
        **物理上来不及**，于是冲过弯点后再倒车找补。
        这完美解释了全部现象：
          * 为什么"不是每次"——取决于进弯时的速度，快则冲过头、慢则不会
          * 为什么"大曲线/略弯很好"——大曲线可以边走边转，不需要先刹停
          * 为什么"只有 90° 急弯"——90° 必须停下原地转，对刹车距离最敏感

    改动  navigation/config/teb_local_planner_params.yaml
        * acc_lim_x: 0.5 -> 1.0
            刹车距离 3.24m -> 1.62m。麦轮可实现该制动能力（实车验证不甩尾）。
        * max_global_plan_lookahead_distance: 2.0 -> 3.0
            必须 >= 刹车距离，现为 1.62m，留 1.38m 余量。
            原注释"场地小，2m 足够"是错的 —— 没有考虑刹车距离约束。
        * acc_lim_theta: 保持 0.8（上一轮改动，方向正确但影响小，保留）

    改动后核算：
        刹车距离 1.62m <= 前瞻 3.0m  -> 满足
        TEB 能在看到急弯时提前减速，完成"停下 -> 原地转 90° -> 前进"

    保留不变（都是已验证有效项，不再乱动）：
        weight_kinematics_nh = 1000        （非完整约束，抑制蟹行打滑）
        weight_kinematics_forward_drive = 1.0
        max_vel_x_backwards = 0.2
        max_vel_theta = 0.5
        dt_ref = 0.4 / dt_hysteresis = 0.1 （P21 已撤销误改）
        enable_homotopy_class_planning = False

    若本次改动后仍有倒退（下一步可选项，按顺序尝试）：
        1. weight_kinematics_forward_drive 1.0 -> 2.0
           加重倒退惩罚，逼 TEB 用原地转而不是三点掉头。
           注意：调太高可能在狭窄处无解，出现规划失败。
        2. max_vel_x 1.8 -> 1.2
           降低进弯速度，从根本上减小刹车距离（代价：直线变慢）。
        3. 允许少量横移：max_vel_y 0 -> 0.05
           麦轮可以平移入弯，避免原地转 90°。
           但 ZCode 当初设 max_vel_y=0 就是因为横移打滑严重，
           此项会重新引入打滑风险，最后才考虑。

    验证：
        YAML 解析通过
        acc_lim_x=1.0, lookahead=3.0, acc_lim_theta=0.8, dt_ref=0.4

    回退：
        git checkout -- src/navigation/config/teb_local_planner_params.yaml

[2026-11-26 P21] 撤销 dt_ref 改动 + 改善大转弯流畅性 + 停车加雷达净空兜底

    用户反馈的三点，逐条处理：

    一、撤销上一轮对 dt_ref 的改动（我判断错了）
        上一轮把 dt_ref 从 0.4 改成 0.25，理由是"轨迹点太稀疏导致震荡"。
        但用户实测 0.4 下"路径很平滑、车走得很流畅"，不应改动。
        纠正：dt_ref 越小 -> 轨迹点越密 -> 优化变量越多 -> Pi 4B 计算负担越重，
              反而更容易规划延迟与震荡。0.4 在本车算力与速度下是合适的。
        已回退：dt_ref 0.25 -> 0.4，dt_hysteresis 0.05 -> 0.1

    二、大转弯处偶尔后退对齐
        根因：acc_lim_theta = 0.5，角速度从 0 加到 max_vel_theta(0.5) 需整整 1 秒。
              TEB 优化转弯段时发现"边走边转来不及达到要求角度"，
              就退化成"先停/先退一点再转"。这不是路径不平滑，是转向加速能力不足
              导致规划器主动选择倒退。
        改动：acc_lim_theta 0.5 -> 0.8
              转向加速能力提升，TEB 更愿意用连续圆弧通过弯道。
        保留不变：weight_kinematics_nh=1000（非完整约束）、
              weight_kinematics_forward_drive=1.0（偏好车头朝前）、
              max_vel_x_backwards=0.2。这些都已验证有效，不动。

    三、停车位置：上次已停好却又前顶 5cm，侧向时还会撞墙
        当前停车条件（梳理明确）：
            走 allow_area_fallback 面积判定（因为墙拟合通常不可靠）：
            centered = |center_error| <= 0.06
            big_enough = area >= target_area
            两者连续满足 stable_time(0.8s) 且 >= stable_frames(3) -> REACHED
            **雷达数据此前完全不参与停车判定**。
        根因：纯面积判定的距离会随"纸在画面里的可见高度"漂移 ——
              相机俯仰、纸的悬挂高度、车体前后倾都会改变面积，
              所以 0.18 这个阈值在不同姿态下对应的实际距离不一样。
        改动 1  target_area: 0.18 -> 0.15
              实测 0.18 对应的距离已经太近（停好后又前顶 5cm），提前一点停。
        改动 2  新增 area_stop_clearance = 0.30（雷达前方净空硬限制）
              即使面积还没达标，净空 <= 0.30 就禁止继续前进。
              取值：standoff(0.45) - 车体半长(0.175) ≈ 0.275 是"车头贴到纸"的
              净空，留 2~3cm 余量 -> 0.30。0 表示关闭该项。
              复用已有的前向净空计算（固定 |y| 走廊，非角度扇区）。

    改动文件：
        robot_slam/config/... （无）
        navigation/config/teb_local_planner_params.yaml
            dt_ref 0.25 -> 0.4，dt_hysteresis 0.05 -> 0.1（撤销）
            acc_lim_theta 0.5 -> 0.8（新增改善）
        vision_control/include/vision_control/servo_geometry.h
            ServoConfig 新增 area_stop_clearance（默认 0 = 关闭）
            allow_area_fallback 分支新增净空硬限制
        vision_control/src/visual_servo_node.cpp
            读取 area_stop_clearance（默认 0.30）+ 参数校验
        vision_control/launch/vision.launch
            target_area 0.18 -> 0.15
            新增 area_stop_clearance: 0.30
        vision_control/test/servo_geometry_test.cpp
            新增 AreaFallbackStopsAtRadarClearance：
              净空充足 -> 前进；净空到限 -> vx=0；
              area_stop_clearance=0 -> 关闭后不受净空影响

    验证：
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        19/19 PASSED（含新增兜底测试）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED

    现场调参建议（一次只动一项）：
        * 仍停太近/撞墙 -> area_stop_clearance 0.30 -> 0.34（更早停）
        * 停得太远     -> area_stop_clearance 0.30 -> 0.26
        * 想只靠面积判定 -> area_stop_clearance: 0
        * target_area 与 area_stop_clearance 是两个独立闸门，谁先到谁生效；
          建议先用 area_stop_clearance 控制"不撞"，再用 target_area 微调"停多正"。

    关于"地图有轻微角度偏差但可用"：
        属于 Cartographer 前端正常残差，可接受。P19 已关闭后端优化、
        修正权重失衡，转弯段漂移应已减轻。

    关于"又转一圈又往前 5cm"（17:45 那次）：
        日志显示 17:45:06 VISUAL -> SEARCHING（视觉短暂丢失 1.5s 超时），
        17:45:09 重新进 VISUAL，17:45:30 完成。代价 21 秒。
        前顶 5cm 是因为重进 VISUAL 后 stable 计数清零、需重新累积，
        期间仍按 area_deficit 前进。本次的 area_stop_clearance 会直接堵住
        这种"多顶一点"的情况。

    回退：
        git checkout -- src/navigation/config/teb_local_planner_params.yaml \
                        src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/test/servo_geometry_test.cpp

[2026-11-26 P20] 修"全局路径绕到地图外"与"TEB 震荡触发恢复"

    现象（用户实测 + RViz 截图 P1/P3）：
        * 前几次纯定位导航正常，地图有轻微角度偏差但可用；
        * 有时出发点会把路径规划到地图**外面**（P3 那条绕出去的斜线），
          车向后走一下发现走不通，之后仍能到 B 点，但明显更慢。

    日志证据（17:10 会话）：
        17:10:16 TebLocalPlannerROS: possible oscillation (of the robot or its
                 local plan) detected. Activating recovery strategy
        —— 与"向后走一下才走通"完全对应：TEB 检测震荡 -> 后退/重规划。

    几何核对（解释为何这个问题在此场景特别明显）：
        B 点 = (2.622, -4.562, yaw -89.4°)，末位姿 = (0.025, 0.145, yaw -0.3°)
        两者直线距离 5.38m，且 B 点朝向与起点相差约 89°。
        路径长 + 需大角度转向，任何规划偏差都会被放大。

    根因 1（图 3：路径绕到地图外）
        global/local costmap 都没有设置 track_unknown_space，
        而它默认 true —— 未知栅格被视为**可通行且零代价**。
        A* 自然选择穿出建图边界的"捷径"，因为比绕已建图区域更便宜。
        车开到那里后局部代价地图没有实测栅格，TEB 找不到可行轨迹 -> 震荡/后退。

    根因 2（震荡恢复）
        TEB 的 min_obstacle_dist(0.25) > local costmap 的 inflation_radius(0.2)。
        这造成矛盾状态：TEB 认为"离障碍必须 0.25m"，但代价地图只把障碍
        膨胀 0.2m，于是 0.2~0.25m 这个环带在 TEB 看来是"必须避开的危险区"、
        在代价地图看来却是"普通自由空间"。TEB 在环带边缘反复拉扯 -> 震荡。

    根因 3（轨迹点过稀，加剧震荡）
        dt_ref = 0.4，配合 max_vel_x = 1.8 时单段位移可达 0.72m，
        远超车长 0.35m。轨迹点过于稀疏会让优化器难以收敛，易触发震荡检测。

    改动 1  navigation/config/global_costmap_params.yaml
        * 新增 track_unknown_space: false
        未知区域按致命障碍处理，规划器只在已建图的自由空间内寻路。

    改动 2  navigation/config/local_costmap_params.yaml
        * 新增 track_unknown_space: false（滚动窗口滑出地图时同样生效）

    改动 3  navigation/config/teb_local_planner_params.yaml
        * min_obstacle_dist: 0.25 -> 0.18
          使其 < local costmap inflation_radius(0.2)，消除"危险区"与
          "自由空间"的定义矛盾。
        * dt_ref: 0.4 -> 0.25（单段位移约 0.45m，与车体尺度匹配）
        * dt_hysteresis: 0.1 -> 0.05（配合更小的 dt_ref）

    验证：
        YAML 解析通过，取值确认：
            global: track_unknown_space=False, inflation_radius=0.3
            local:  track_unknown_space=False, inflation_radius=0.2
            teb:    min_obstacle_dist=0.18, dt_ref=0.25, dt_hysteresis=0.05
        rosparam load 实测可被 ROS 正确解析（读到 false）。

    预期效果：
        * 全局路径不再穿出建图边界（P3 现象消失）
        * TEB 震荡恢复次数明显减少，导航不再"先倒退一段"
        * 到 B 点的时间缩短

    副作用与注意：
        * track_unknown_space=false 后，若建图覆盖不足（地图边界离可行路径太近），
          可能出现"无法规划到目标"。正确做法是**重新建图扩大覆盖**，
          而不是把此参数改回 true —— 改回去等于让车往没建图的地方开。
        * min_obstacle_dist 0.18 小于车体半宽(0.11)+安全余量，
          仍由 laser_safety 的扫掠检查兜底，不会真的蹭墙。

    关于"地图有轻微角度偏差但可用"：
        这是 Cartographer 前端的正常残差，属于可接受范围。
        P19 已关闭后端优化并修正权重失衡，转弯段的漂移应已减轻。
        若偏差仍然偏大，说明建图时打滑严重，需重跑建图（而非调导航参数）。

    回退：
        git checkout -- src/navigation/config/global_costmap_params.yaml \
                        src/navigation/config/local_costmap_params.yaml \
                        src/navigation/config/teb_local_planner_params.yaml

    待办（未做）：停车偏近撞角 —— 需现场按实际停车距离标定 target_area
        （当前 0.18，若太近则调小到 0.13~0.15）。

[2026-11-26 P19] 修"转弯后地图整体偏转导致 B 点偏离"（TF 不稳定）

    现象（用户实测）：
        * 建图时车在转弯，建出的地图整体偏转一个角度；
        * 标定 B 点后回起点开始导航，图随 TEB 转弯"回转"回最初角度，
          导致 B 点在 map 系里大幅偏离原位。
        * 另：上次停车位置偏近，一个角撞到（属于 target_area 标定问题，另行处理）。

    已核实不是"版本错配"：
        当前 map.pbstream 的 sha256 = d042ed9b5ac6df55...
        vision_point.yaml 与 last_pose.yaml 的 map_sha256 完全一致，
        waypoints_saver 的校验会在不匹配时拒绝发布（不含糊），
        所以问题是**地图本身在导航过程中发生了旋转**，不是坐标绑定错。

    根因（两处叠加，都在配置层）：

        根因 1  localization.lua: POSE_GRAPH.optimize_every_n_nodes = 20
            纯定位轨迹每累积 20 个节点就做一次位姿图全局优化。
            优化会重新求解整条轨迹位姿 -> map->odom 变换跳变 -> 地图视觉回转。
            麦轮转弯打滑让 odom->base_link 积分误差在转弯段累积更多，
            后端"纠正"这些误差时跳变就很明显。
            B 点存的是绝对 map 坐标，地图一回转就对不上物理位置。

        根因 2  mapping.lua: 前端权重失衡 + 在线相关匹配
            ceres_scan_matcher.translation_weight = 20.0（默认 10）
            ceres_scan_matcher.rotation_weight    = 40.0（默认 40）
            translation 权重被提到两倍，等于"宁可转也不肯平移"。
            麦轮转弯打滑时平移误差被强行压制，旋转成了唯一位姿出口
            -> 车一转，地图跟着转。这解释了"转弯时建的图整体偏一个角度"。
            另外 use_online_correlative_scan_matching = true 在打滑时
            可能给出跳变初值，Ceres 在错误初值上收敛到错误极小值。

    改动 1  robot_slam/config/localization.lua（纯定位，关键修复）
        * POSE_GRAPH.optimize_every_n_nodes: 20 -> 0（禁用后端位姿图优化）
        * POSE_GRAPH.constraint_builder.sampling_ratio: 新增 0
          （既然不优化，约束也没用了，顺带省 CPU）
        * 理由：纯定位只需"当前车在哪"。前端 CeresScanMatcher 每帧把扫描
          匹配到冻结子图，精度由前端保证；后端优化对定位没有贡献，
          只会引入 map->odom 跳变。

    改动 2  robot_slam/config/mapping.lua（建图，修权重失衡）
        * use_online_correlative_scan_matching: true -> false
          （避免打滑时给出跳变初值；里程计外推 + Ceres 已足够）
        * ceres_scan_matcher.translation_weight: 20.0 -> 10.0（恢复默认）
        * rotation_weight: 40.0 不变
          理由：恢复默认比例，让 Ceres 在平移与旋转间均衡分配残差，
          不再"宁可转也不肯平移"。

    源码核对（确保参数不会被拒绝）：
        * FixedRatioSampler 构造是 CHECK_GE(ratio, 0.)，ratio=0 合法，
          仅启动时打一条 "FixedRatioSampler is dropping all data." 警告。
        * max_constraint_distance 的用法是 `if (norm > value) return;`，
          0 也会安全跳过（本次未采用，因 sampling_ratio=0 已足够）。
        * 未在 localization.lua 里写 constraint_builder.max_constraint_distance，
          避免与 sampling_ratio 重复表达同一意图。

    实测验证（隔离 master，不影响主环境）：
        localization.lua 加载 + 载入 map.pbstream：
            exit=124（timeout 正常到期，非错误）
            [WARN] FixedRatioSampler is dropping all data.   <- sampling_ratio=0 生效
            [WARN] Expected topic "scan"/"odom" but no publisher  <- 正常（隔离环境）
        结论：Cartographer 正常加载地图并启动轨迹，配置被接受。
        mapping.lua 同样加载通过（无 CHECK 失败）。

    验证：
        mapping.lua / localization.lua 均被 Cartographer 实际加载成功
        当前 map / vision_point / last_pose 三者 sha256 一致（d042ed9b...）

    预期效果：
        * 导航时地图不再随 TEB 转弯整体回转
        * map->odom 保持连续，B 点物理位置稳定
        * 建图转弯段的地图角度漂移明显减轻

    现场验证方法：
        1. 标定 B 点后回起点，启动导航
        2. 在 RViz 里观察地图与 B 点标记：转弯时地图若整体转动即为未修好
        3. 也可 echo /tf 看 map->odom 的 yaw 是否在转弯时跳变
        4. 若仍有轻微漂移，把 mapping.lua 的
           TRAJECTORY_BUILDER_2D.submaps.num_range_data 从 50 调小到 30
           （子图更小、局部一致性更好，代价是回环更频繁）

    副作用与回退：
        * 关闭后端优化后，纯定位不再"自我纠正"累积误差。
          单次比赛（几分钟、几十米）内前端漂移可忽略；
          若跑很久后发现定位慢漂，再考虑把 optimize_every_n_nodes 调回
          较大值（如 200）折中。
        * 建图关掉 related scan matching 后，若现场打滑严重导致跟丢，
          把 use_online_correlative_scan_matching 改回 true 即可。

    回退：
        git checkout -- src/robot_slam/config/localization.lua \
                        src/robot_slam/config/mapping.lua

    待办（未做）：停车偏近导致撞角 —— 属于 target_area / standoff 标定，
        与本次 TF 问题无关，需现场按实际到纸距离重新标定 target_area
        （当前 0.18，停车太近则应调小到 0.13~0.15）。

[2026-11-25 P18] 修"墙可信但很远时只原地微动/平移不前进"

    现象（用户实测）：车又开始平移，不是直接开过去。

    日志证据（19:21 会话）：
        19:21:47 VISUAL -> 19:21:53 退出（6s）
          期间："视觉暂时丢失 0.0s / 1.0s（1.5s 后退出 VISUAL），停车等待"
          —— P16 的丢帧容忍已生效，但超时后仍退出
        19:21:54 VISUAL -> 19:22:10 退出（16s）
        实测视觉状态：wall_valid=1, wall_distance=1.749m, wall_yaw=0.0726
                      standoff=0.45, target_area=0.0164

    根因（判断路径错误，不是参数问题）：
        wall_valid=1 时代码走"贴墙精调"路径。该路径的设计假设是
        **车已接近到 standoff(0.45m)**，因此只在 |距离误差| <= distance_tolerance
        时判到达，否则按 facing / centered 分级输出。
        当墙在 1.75m 外时：
          * 距离误差 = 1.30m，at_distance 永不成立 -> 不可能 REACHED
          * 若 yaw 略超 yaw_tolerance，进入 !facing 分支 -> 只输出 wz
          * 此时 vx 恒为 0 -> 车原地微转/平移，永不前进
        用测试程序复现确认：
            yaw=0.0726 (tol=0.040, facing=0) -> vx=+0.0000  ← bug
            yaw=0.0726 修复后              -> vx=+0.0150 加速中

    改动  vision_control/include/vision_control/servo_geometry.h
        * 新增 wall_reachable 判据：wall.distance <= standoff * 3.0（默认 1.35m）
        * 不满足时视为"还没到贴墙阶段"，退化为面积判定（直接向纸开过去）
        * 满足时保持原"贴墙精调"行为，不受影响
        * 注释记录实测数据与 mendacity 教训

    改动  vision_control/test/servo_geometry_test.cpp
        * 新增 FarWallFallsBackToAreaApproach：
            墙 1.75m + yaw 0.07 时必须 vx>0，且 2s 内加速到 >0.5 m/s
            （旧实现在这里 vx 恒为 0，此测试会直接失败）
        * 新增 NearWallStillUsesWallDistance：
            墙距可及（1.5*standoff）时仍走贴墙路径，防止新判据误伤

    验证：
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        18/18 PASSED（含 2 个新增）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED

    附带确认：用测试程序核对过代码默认值（max_vx=0.10）与 launch（0.55）
        的差异属正常 —— 测试程序不读 launch，实车走的是 0.55。

    现场预期：
        * 车在远处发现纸后应立即加速前进（不再原地微转）
        * 接近到 1.35m 以内后自动切回贴墙精调（用墙距判定停车）
        * 若仍只平移不前进，看 /visual_servo/status 的 wall_distance_m：
            持续 > 1.35 且 vx=0 -> 本次修复未生效（检查是否重启了节点）
            持续 < 1.35 且 vx=0 -> 是贴墙阶段在转向，看 wall_yaw_rad

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/test/servo_geometry_test.cpp

[2026-11-25 P17] 收紧颜色阈值排除冷光墙误检（现场逐像素实测）

    现象（用户实测）：冷光照射的白墙被识别为蓝纸，导致误判。
          误判后手动把车对正真正的终点，车能正常开过去并停住，
          说明视觉伺服的判定与速度链本身没问题，纯粹是"颜色阈值太宽"。

    实测方法：launch 运行中抓取 /usb_cam/image_raw 原始 rgb8 帧（320x240），
          用纯 Python 逐像素转 HSV 统计（避开 cv_bridge/numpy 版本冲突）。

    实测数据（关键区分度极高）：
        真实蓝纸（677 px 命中样本）:
            H = 109 / 110 / 111   (25%/50%/75%)
            S = 255 / 255 / 255   (满值！)
        冷光白墙误检段:
            H 落在 85~135 区间（与蓝纸重叠）
            S 只有 60~100      （与蓝纸完全不重叠）
        阈值扫描：
            hsv_low_s=100 -> 677 px 命中（含冷光墙误检）
            hsv_low_s=120 -> 670 px
            hsv_low_s=150 -> 666 px  ← 蓝纸保留 98.5%，冷光墙全排除
            hsv_low_s=190 -> 656 px  （余量仍很大）
        H 区间扫描（S>=150 前提下）：
            H[85,135] -> 666 px
            H[100,125] -> 666 px  ← 收窄 H 完全无损
            H[105,120] -> 663 px  （开始损失）

    改动 1  vision_control/launch/vision.launch（检测阈值）
        * hsv_low_h: 85  -> 100
        * hsv_high_h: 135 -> 125
          （实测蓝纸 H=109~111，收窄到 100~125 无任何像素损失，
            同时远离偏青 85-99 / 偏紫 126-135）
        * hsv_low_s: 100 -> 150（**主要修复**，冷光墙 S 最高 100）
        * hsv_low_v: 60 不变（V 分界不明显，不必收紧）
        * min_mean_saturation: 100 -> 130（与像素级门限同步，
          保持低于 150 作为"整块区域纯度"的二次把关）

    三条检测路径的最终 S 门限（全部高于冷光墙的 100）：
        严格检测:      S >= 150
        邻域放宽复检:  S >= 120  (150 - relaxed_slack_s 30)
        远端分级:      S >= 130  (150 - far_slack_s 20)
    所以放宽路径也不会把冷光墙放进来。

    验证：
        catkin_make --pkg vision_control 0 error
        vision.launch XML 解析通过
        source devel/setup.bash && roslaunch --nodes vision_control vision.launch
          -> /blue_detector /visual_servo

    现场调参（换场地/换灯光时，一次只动一项）：
        * 蓝纸漏检 -> hsv_low_s 150 -> 120（先降 S）
        * 蓝纸偏青 -> hsv_low_h 100 -> 90
        * 蓝纸偏紫 -> hsv_high_h 125 -> 135
        * 仍误检冷光墙 -> hsv_low_s 150 -> 170（实测到 190 仍保留 656 px）

    回退：
        git checkout -- src/vision_control/launch/vision.launch

[2026-11-25 P16] 修"停在离终点很远的地方"：VISUAL 容忍丢帧 + FAULT 自动恢复

    现象（用户实测 + 实时数据确认）：车停在离终点很远（墙距 1.75m）不动。

    实时数据证据（launch 运行中直接抓取）：
        /visual_servo/status:  message 在 ALIGNED / LOST 之间来回跳，
                               target_fresh 在 0/1 之间反复切换
                               wall_distance_m = 1.749, target_area = 0.0164
        /cmd_vel_vision_stamped: vx = +0.457  ← 视觉节点正确地在前进！
        /cmd_vel_auto:           vx = 0.000   ← 状态机全部清零
        /race/state:             FAULT
        相机链路: 12.5Hz，age 22ms，完全正常

    根因（两个独立缺陷叠加）：
        缺陷 A：VISUAL 单帧丢失就退出。
          原判据只要一次 targetFresh() 失败就 beginSearch() 并消耗重搜次数。
          相机 12.5Hz + Pi 抖动，target_fresh 本来就会在 0/1 间跳，
          于是一次 VISUAL 只能维持 4~5s 就被打断（日志实测 5 次循环）。
        缺陷 B：FAULT 是无出口终态。
          重搜 5 次用尽后进 FAULT，tick 只 stop()。即使视觉随后完全恢复
          （实测已恢复：ALIGNED、target_fresh=1、vx=0.457），
          车也永远不动，必须手动 /race/reset。

    改动 1  decision/src/race_state_machine_node.cpp
        * VISUAL 增加丢帧容忍：连续失效超过 visual_lost_grace(1.5s) 才退出。
          容忍期内停车等待，视觉恢复后原状态继续，不消耗重搜次数。
          1.5s ≈ 允许连续丢 18 帧（12.5Hz）。
        * FAULT 增加自动恢复：视觉连续正常 fault_recover_time(1.0s) 后
          自动 setState(VISUAL) 继续伺服。
            判定"正常"= targetFresh && status 不属于 LOST/FAULT/WAITING
                         && 状态接收新鲜
            恢复时 search_attempts_ 归零，否则下一次丢帧会立刻又 FAULT
        * fault_recover_time = 0 可关闭自动恢复（退回纯终态，保持人工复位）
        * setState(VISUAL) 清空 visual_lost_since_，避免继承上一轮累计计时

    改动 2  decision/launch/race.launch
        * 新增 visual_lost_grace: 1.5
        * 新增 fault_recover_time: 1.0
        * 两项均带注释说明实测依据

    验证：
        catkin_make 全量 0 error
        race_state_machine_node 时间戳 18:23
        race.launch XML 解析通过

    预期行为变化：
        改前：视觉丢 1 帧 -> 退出 VISUAL -> 重搜 x5 -> FAULT -> 永久停死
        改后：视觉丢 <=1.5s -> 停车等待 -> 恢复后继续前进
              视觉丢 >1.5s  -> 退出重搜（正常）
              真 FAULT 后视觉恢复 1s -> 自动继续伺服，无需手动 reset

    注意：本次改动未加自动测试覆盖（decision 包的 test_race_fake.py 从未接入
          CMake）。这两条路径的正确性依赖现场日志验证：
            * "视觉暂时丢失 X.Xs（1.5s 后退出 VISUAL），停车等待"
            * "FAULT 后视觉已稳定 X.Xs，自动恢复视觉伺服"

    回退：
        git checkout -- src/decision/src/race_state_machine_node.cpp \
                        src/decision/launch/race.launch
        或只把 visual_lost_grace 设为 0、fault_recover_time 设为 0
        （前者为 0 时任何丢帧仍立即退出，后者为 0 时 FAULT 保持终态）

[2026-11-25 P15] 去掉"先对中再前进" + 提速 + 放宽目标保鲜（修"走一半又开始转"）

    现象（用户实测）：往终点走一半又开始转圈。
    日志还原（17:46 会话）：
        17:46:43 SEARCHING -> 17:46:54 VISUAL（11s 找到纸）
        17:46:58 VISUAL 退出 -> SEARCHING（只走了 4s）
        17:46:59 VISUAL -> 17:47:04 退出（5s）
        17:47:05 VISUAL -> 17:47:09 退出（4s）
        17:47:10 VISUAL -> 17:47:15 FAULT（重搜次数用尽）
    模式很清晰：VISUAL 每次只维持 4~5s 就被判丢目标，反复回退。

    根因（两条叠加）：
        1) "先对中再前进"的低效逻辑。
           allow_area_fallback 分支里，未居中就**只横移不前进**。
           车在原地横向磨蹭，目标一闪烁就超时被判定丢失。
        2) target_timeout = 0.3s 太紧。
           相机 15fps(66ms/帧) + Pi CPU 抖动，两帧不来就判丢失。
           日志显示 usb_cam 还发生过重启（"Starting head_camera"），
           一次掉线就足够触发 VISUAL 退出。

    改动 1  vision_control/include/vision_control/servo_geometry.h
        * allow_area_fallback 分支改为**前进与对中并行**：
            vx 按面积缺口比例给，缺口大时满速 max_vx，接近目标面积时线性降速
            vy 同时按 center_error 比例给，不再"先对中"
          已到位（面积够 + 居中）时仍然停车，语义不变
        * 注释说明为何不能用"二选一"：原地横移期间目标一闪烁就丢

    改动 2  vision_control/launch/vision.launch
        * max_vx: 0.30 -> 0.55（3m 约 6s；laser_safety 不限速）
        * max_vy: 0.15 -> 0.20
        * max_wz: 0.20 -> 0.30
        * accel_x: 0.30 -> 0.60（匹配更高巡航速度）
        * accel_y: 0.25 -> 0.35，accel_yaw: 0.40 -> 0.50
        * target_timeout: 0.3 -> 0.5（允许丢 7 帧以上才判丢失）
        * 删除重复的 target_timeout 定义（原文件里有两处）

    改动 3  vision_control/src/visual_servo_node.cpp
        * 参数校验 target_timeout 上限 0.3 -> 1.0
          （否则 launch 里配 0.5 会直接拒绝启动）

    改动 4  decision/launch/race.launch + race_state_machine_node.cpp
        * target_timeout: 0.3 -> 0.5（状态机侧同步，否则仍会判丢失）
        * 注释说明实测依据

    改动 5  vision_control/test/servo_geometry_test.cpp
        * 新增 AreaFallbackDrivesAndCentersSimultaneously：
          面积不足 + 偏心时，vx 与 vy 必须**同时**非零
        * 新增 AreaFallbackRespectsSpeedLimits：并行阶段不突破 max_vx/max_vy
        * 既有 AreaFallbackRequiresCentering 保留（面积已够时不前进，只对中）

    验证：
        catkin_make 全量 0 error
        servo_geometry_test        16/16 PASSED（含 2 个新增）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch 参数确认：max_vx=0.55, max_vy=0.20, target_area=0.18,
                                target_timeout=0.5, 三个 enable_* 均 false

    现场注意：
        * 0.55 m/s 撞墙冲击较大，完全依赖 laser_safety 的扫掠检查兜底。
          若觉得危险先降到 0.40（改 launch 一处即可）。
        * target_area 仍需实测校准：车已到纸前但不停 -> 调小；
          停车太远 -> 调大。
        * 若仍出现"走一半回退"，看 /visual_servo/status 的 message：
            频繁 LOST -> 检测不稳（查 HSV/曝光/相机掉线）
            APPROACH/TRACKING 但不动 -> 查 cmd_vel_requested 是否全零

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/decision/launch/race.launch \
                        src/decision/src/race_state_machine_node.cpp \
                        src/vision_control/test/servo_geometry_test.cpp

[2026-11-25 P14] 停用三套新方法，回退到"转圈找纸 -> 直接开过去"

    用户决定：沿墙停车 / 垂直预对齐 / 远程接近这三套新方法在实车上反复出现
    "停半路不动""提前停止"，链路太长、任一环出错就到不了纸下方。
    现回退到朴素策略：**B 点原地转圈找蓝纸 -> 对中 -> 直接向纸开过去 ->
    面积达标且居中稳定即判定到达。**

    改动 1  vision_control/launch/vision.launch（开关全部关闭 + 参数回调）
        * enable_wall_park: true  -> false
        * enable_perp_align: true -> false
        * enable_approach: true   -> false
        * max_vx: 0.10 -> 0.30（原值只能微调，3m 要走 30s，中途一闪烁就丢目标）
        * max_vy: 0.08 -> 0.15
        * accel_x: 0.15 -> 0.30（配合更高的前进速度）
        * near_speed: 0.04 -> 0.05
        * target_area: 0.30 -> 0.18（充满画面约 0.35-0.45，0.18 ≈ 纸宽占 1/3，
          对应车基本已到纸前；实测停车太远就调大，顶太近就调小）
        * 所有停用开关都保留并附注释，日后改回 true 即可恢复

    改动 2  vision_control/include/vision_control/servo_geometry.h（关键补丁）
        * allow_area_fallback 分支**现在会宣告 REACHED**
          原实现注释写着"永不宣告 REACHED"，导致墙不可信时车会一直顶到纸跟前，
          最后靠 visual_max_time 超时回重搜。回退到朴素策略后这是硬伤，必须修。
          新语义：面积 >= target_area 且居中，连续 stable_time/stable_frames -> REACHED
        * enable_approach / enable_perp_align 默认值 true -> false（与 launch 一致）

    改动 3  vision_control/src/visual_servo_node.cpp
        * enable_approach / enable_perp_align 参数默认值 true -> false
        * target_area 参数默认值 0.30 -> 0.18

    改动 4  vision_control/test/servo_geometry_test.cpp
        * MissingGeometryAndStaleScanStopImmediately：
          最后一段断言从 EXPECT_NE("REACHED") 改为 EXPECT_EQ("REACHED")，
          反映新的面积判定语义
        * 新增 2 个测试守住新行为：
            - AreaFallbackDrivesUntilAreaReached：面积不足时必须继续前进
            - AreaFallbackRequiresCentering：面积达标但未居中时不得宣告到达
        * APPROACH / ALIGN_WALL 的 4 个既有测试改为显式 enable_* = true，
          保留对停用路径的回归覆盖（功能代码未删）

    保留不变：
        * approach_clear_stop < standoff 的构造期硬校验
        * 所有 WallPark / WallParkMachine 代码与 26 个测试（一字未改）
        * 状态机 P13 的"心跳短暂失效先等待"逻辑

    验证：
        catkin_make 全量 0 error
        servo_geometry_test        14/14 PASSED（含 2 个新增）
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        vision.launch 参数确认：
          enable_wall_park=false, enable_perp_align=false, enable_approach=false,
          allow_area_fallback=true, target_area=0.18, max_vx=0.30

    新的完整行为：
        状态机：WAIT_READY -> NAVIGATING -> SEARCHING（原地转圈找纸）
                -> VISUAL（直接向纸开）
                -> FINISHED（视觉连续报 REACHED）
        视觉节点（/visual_servo/status 的 message）：
          WAITING -> TRACKING（前进/横移）-> ALIGNED（居中且面积够，攒稳定帧）
          -> REACHED（连续满足 stable_time/stable_frames）
          墙面可信时仍优先用墙距判定；墙面不可信则用上面的面积判定。

    现场注意：
        * 面积判定对"相机俯仰/纸的可见高度"敏感。若车顶到纸前仍不 REACHED，
          说明 target_area 定得过高，调小（0.18 -> 0.12）；反之停车太远就调大。
        * max_vx=0.30 时 laser_safety(max_vx 1.8) 不限速，
          但 0.30 m/s 撞墙仍有冲击，靠 laser_safety 的扫掠检查兜底。

    回退全部改动：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/test/servo_geometry_test.cpp
    只恢复某一项：
        把对应 enable_* 改回 true 即可（三套功能的代码与测试都完整保留）。

[2026-11-25 P13] 心跳/scan 短暂失效改为"停车等待"，不再立即 FAULT（修"没转满一圈就停"）

    现象（用户实测两次）：到 B 点后开始转圈找纸，但**没转满一圈就停下**了。

    日志证据（两次原因不同，但都是阈值过严）：
        会话 737e9742 (16:16)：NAVIGATING -> SEARCHING(6s) -> FAULT
            "localization ready=false 或心跳丢失"
        会话 a0d10752 (16:17)：NAVIGATING -> SEARCHING(9s) -> FAULT
            "搜索时 scan 失效"
        9s × 0.5rad/s ≈ 4.5rad ≈ 258°，确实转不满一圈（需要 6.3rad/12.6s）。

    根因：readiness_timeout = 0.5s 过严。Pi 4B 上 Cartographer + move_base
    抢 CPU 时回调延迟 1~2s 很常见，一次毛刺就直接判 FAULT 并进入终态
    （除 /race/reset 无出口），表现为"刚转一点就停死"。

    改动 1  decision/src/race_state_machine_node.cpp（结构性重构）
        * 把原本三段重复的心跳检查（control / safety / localization）
          和 SEARCHING 里的 scan 检查合并成 tick 开头的一处统一收口
        * 两级判据：
            - 超过 readiness_timeout      -> 停车等待（不换状态、不发速度、
              不消耗 search_attempts），心跳恢复后自动从当前状态继续
            - 持续超过 stale_fault_timeout -> 才真正 setState(FAULT)
        * 等待期间 SEARCHING 的 search_started_ 同步顺延，
          避免 CPU 毛刺偷走 search_max_time 的时间预算
        * 新增恢复日志："<原因> 已恢复（持续 X.Xs），继续当前状态"
        * 删除 SEARCHING 内重复的 scan 判死分支（已被统一检查覆盖）

    改动 2  decision/launch/race.launch
        * readiness_timeout: 0.5 -> 1.0（放宽到能容忍一次 CPU 抢占）
        * 新增 stale_fault_timeout: 4.0（真正判死的门槛）
        * 两项都带注释说明实测依据

    行为对比：
        改前：心跳断 0.5s -> 立即 FAULT -> 永久停死（需 /race/reset）
        改后：心跳断 < 4s -> 停车等待 -> 自动恢复继续转圈
              心跳断 > 4s -> FAULT（真故障仍需人工复位，语义合理）

    验证：
        catkin_make --pkg decision 0 error
        race_state_machine_node 时间戳 17:14
        race.launch XML 解析通过

    现场预期：
        * 转圈过程若偶发卡顿，日志出现"scan 不新鲜，已持续 0.xs（4.0s 后判故障），
          停车等待"，随后"已恢复，继续当前状态"，车继续转，不会停死
        * 若真的转满一圈（6.3rad）仍未找到纸，才按原逻辑重搜或 FAULT

    注意：本包 test_race_fake.py 从未接入 CMake（catkin_add_nosetests 被注释），
          所以本次改动没有自动测试覆盖。若需要，可单独把该 rostest 接进来。

    回退：
        git checkout -- src/decision/src/race_state_machine_node.cpp \
                        src/decision/launch/race.launch

[2026-11-25 P12] 去掉激光验证环节（场景干扰小），对齐后直接测距 -> 转 -> 走

    背景（用户实测）：识别到纸但车不平移，状态卡在 LOST。
          排查确认两条叠加原因：
            1) ABORT_LOST 曾是终态：observeTarget 落到 default: break，
               resetToSearch() 定义了但从未被调用 -> 一旦 ABORT 就死锁。
               （已在同轮修复：ABORT 后自动恢复 + abort_cooldown_frames 冷却）
            2) 激光验证环节本身太脆：墙线容差(0.12m)、多帧中位数、
               命中点必须落在已存墙线上，任何一项不满足就 ABORT。
               实测 wall_yaw=-0.70 正好压在 max_yaw 上限，
               B 点锁墙本身已很勉强，后面验证必然失败。

    用户决定：场景干扰小，去掉验证环节，对齐取得距离后直接转和走。

    改动 1  vision_control/include/vision_control/wall_park_machine.h
        * WallParkParams 新增 verify_on_wall（**默认 false**）
        * lidar_median_frames 默认 5 -> 1（验证关闭时单帧即可）
        * observeLidar 重构：
            - verify_on_wall=false：不校验墙线；激光无效只等下一帧，
              **不再 ABORT**；取到第一帧有效距离立即解算 P 与 S
            - verify_on_wall=true：保留原行为（墙线校验 + 多帧中位数 +
              连续失败 ABORT + 冷却恢复），留作回归/复杂场景备用
        * 阶段名输出 VERIFY_TARGET -> "MEASURE_DISTANCE"（语义更准确）

    改动 2  vision_control/src/visual_servo_node.cpp
        * 新增参数 wp_verify_on_wall（默认 false）
        * wp_lidar_median_frames 默认 5 -> 1

    改动 3  vision_control/launch/vision.launch
        * 新增 wp_verify_on_wall: false
        * wp_lidar_median_frames: 5 -> 1
        * 注释说明关闭原因与开启后的行为差异

    改动 4  vision_control/test/wall_park_machine_test.cpp
        * 原 3 个"激光无效/墙线外应 ABORT"的测试改名并切到 verifyParams()
          （verify_on_wall=true），保留对旧路径的回归覆盖
        * 新增 3 个默认路径测试：
            - MeasureOnlyIgnoresWallLine：命中点不在墙线上也直接采纳
            - MeasureOnlyWaitsForValidLidar：连续 50 帧无激光也不 ABORT，
              随后一帧有效即继续
            - MeasureOnlyNeedsSingleFrame：单帧有效测距即可解算停车点
        * ResetToSearchKeepsLockedWall / AbortRecovers* / RecoversAndCompletes*
          改用 verifyParams()（它们的语义依赖验证开启时的 ABORT）

    验证：
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        12/12 PASSED
        wall_park_test             14/14 PASSED
        wall_park_machine_test     18/18 PASSED
        roslaunch --nodes vision_control vision.launch -> /blue_detector /visual_servo
        XML 参数确认：enable_wall_park=true, wp_verify_on_wall=false,
                      wp_lidar_median_frames=1, lidar_x=0.0

    新的流程（默认）：
        WAIT_WALL（B 点 fitWall 一次并固化 map 系墙线）
        -> WAIT_TARGET（转圈找纸）
        -> CENTER_TARGET（center_error 横移对中，停稳 N 帧）
        -> MEASURE_DISTANCE（正前方 K 根射线取中位数，一帧即可）
        -> TURN_PARALLEL（原地转平行，只转不走）
        -> DRIVE_ALONG（map 位姿沿墙直行，vy 维持 D_stop）
        -> REACHED

    现场注意：
        * 验证关闭后，若蓝纸旁边有更近的障碍物（如立柱），
          测距会取到那个障碍的距离 -> 停车点会偏。场景干扰小时可接受。
        * 若以后误停，把 wp_verify_on_wall 改回 true 即可恢复墙线校验。

    回退：
        git checkout -- src/vision_control/include/vision_control/wall_park_machine.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/test/wall_park_machine_test.cpp

[2026-11-24 P11] 修复 CENTER_TARGET 横向对中速度符号写反（实车发现）

    现象（用户实车测试）：启用沿墙停车后，对中阶段车朝**反方向**平移，
          越修越偏，永远对不上。

    根因：P9 新增的 CENTER_TARGET 横向控制写成了
              cmd.vy = -kp * center_error
          而旧 ServoController 一直是
              vy = +lateral_sign * kp * center_error
          负号是我新写的，纯手误，但旧逻辑本身是对的。
          center_error = center_x - target_x：
            目标偏左(error>0) -> 需要 vy>0（车体向左）才能把目标拉回画面中心。

    改动 1  vision_control/include/vision_control/wall_park_machine.h
        * cmd.vy 去掉负号，改为 +lateral_sign * kp * center_error
        * WallParkParams 新增 lateral_sign 字段（默认 1.0，与旧逻辑同义）
        * 注释写明符号约定与"写反会导致越修越偏"的实测教训

    改动 2  vision_control/src/visual_servo_node.cpp
        * wall_park_.lateral_sign = config_.lateral_sign
          两套逻辑共用同一符号来源，避免将来只改一处造成不一致

    改动 3  vision_control/test/wall_park_machine_test.cpp
        * 新增 CenterPhaseLateralSignMatchesLegacy：
            - 目标偏左 -> vy > 0
            - 目标偏右 -> vy < 0
            - lateral_sign = -1 时方向整体翻转
          这条测试专门守住"符号不能再写反"。

    验证：
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        12/12 PASSED
        wall_park_test             14/14 PASSED
        wall_park_machine_test     13/13 PASSED（含新增符号测试）

    回退：
        git checkout -- src/vision_control/include/vision_control/wall_park_machine.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/test/wall_park_machine_test.cpp

[2026-11-24 P10] 启用沿墙停车 + 雷达装车体正中心（lidar_x 归零）

    用户确认：雷达装在车体**正中心**，与 base_link 重合。

    改动 1  vision_control/launch/vision.launch
        * enable_wall_park: false -> **true**（P9 的新流程正式启用）
        * lidar_x: 0.16 -> **0.0**（雷达在车体中心，安装偏移为 0）
        * 注释补充：若日后改安装位置必须重新标定，否则停车点会平移同样距离

    改动 2  vision_control/src/visual_servo_node.cpp
        * enable_wall_park 代码默认值 false -> true（与 launch 一致，
          避免"launch 忘了传参"时行为与预期不符）
        * lidar_x_ 默认值 0.16 -> 0.0（同上）
        * 注释说明：lidar_x 直接平移"纸下方墙点"的解算结果

    为什么 lidar_x=0 让语义更干净：
        standoff_distance(0.45) 的定义就是"base_link 原点到墙面的距离"，
        而 P9 的墙距/停车点解算也全部以 base_link 为基准。
        雷达与 base_link 重合时，这两个量自动统一，不会出现
        "视觉用 base_link、激光用雷达"的基准错位（P9 期间踩过这个坑）。

    验证：
        catkin_make --pkg vision_control 0 error
        servo_geometry_test        12/12 PASSED
        wall_park_test             14/14 PASSED
        wall_park_machine_test     12/12 PASSED
        source devel/setup.bash && roslaunch --nodes vision_control vision.launch
          -> /blue_detector /visual_servo（launch 可正常加载）
        XML 参数展开确认：enable_wall_park=true, lidar_x=0.0, lidar_y=0.0

    现场验证要点（首次启用，按顺序确认）：
        1. /visual_servo/status 的 message 应出现：
             WAIT_WALL -> WAIT_TARGET -> CENTER_TARGET -> VERIFY_TARGET
             -> TURN_PARALLEL -> DRIVE_ALONG -> REACHED
        2. 卡在 WAIT_WALL：看 wall_valid 与 map->base_link TF 是否就绪
        3. 卡在 VERIFY_TARGET 后转 LOST：看日志"激光命中点不在已存墙线上"
           -> 纸可能不在 B 点拟合的那面墙上，或 wp_on_wall_tolerance 太严
        4. 停车位置偏墙向：说明 standoff_distance(0.45) 需按车体实际长度重标
        5. 停车位置沿墙偏：看 wp_along_tol(0.04) 与激光中位数是否稳定

    回退：
        git checkout -- src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch
        （只把 enable_wall_park 改回 false 即可退回旧逻辑，无需回退代码）

[2026-11-24 P9] 新增沿墙停车流程（map 系解算，不用 /odom），旧逼近逻辑加开关默认关闭

    背景：终点纸贴在白板上、停车区只有 0.8m 见方（单侧 0.4m）。
          大角度侧视下"朝墙垂直逼近 + 边走边修 center_error"有两个硬伤：
            1) 车体斜着进停车区，扫掠宽度把自己顶出界；
            2) 大角度时 fitWall 被 wall_max_yaw(0.70) 拒掉，拿不到墙面法向。
          且麦轮打滑让轮式里程计在"沿墙走 2m"这种长直线上必然累积误差。

    新流程（按需求实现，全部在 map 系）：
        1. B 点：车头对正墙 -> fitWall 一次 -> 用该扫描时间戳的 TF 把墙线与
           法线固化成 map 系常量 + D_stop。之后不再 fitWall。
        2. 原地转圈找蓝纸 -> center_error 对中 -> 停稳 N 帧。
        3. 正前方 K 根激光多帧取中位数 d -> 命中点必须落在已存墙线上，
           否则判误检继续搜索。
        4. P = 测量时刻 lidar->map 作用于 (d,0)；S = P 沿法线向外 D_stop。
        5. 原地转到车头与墙平行、朝向 S 一侧（map yaw 闭环）。
        6. 沿墙直行：map->base_link 位姿算沿墙剩余距离（不用 /odom），
           vy 维持 D_stop，wz 维持平行。
        7. 沿墙剩余/离墙误差/yaw 误差全部进容差并连续 N 帧 -> 停车，
           不再转回面向墙。final_visual_check 开关默认 false。

    新增文件 1  vision_control/include/vision_control/wall_park.h
        * map 系纯几何：Vec2 / WallLine(点+法线+D_stop) / 有符号墙距
        * laserPointMap(lidar_origin, lidar_yaw, d, offset)：命中点解算
        * lidarOriginFromBase / lidarYawFromBase：由车体位姿换算雷达位姿
        * parkingPoint(P) = P + n*D_stop；onWallLine 容差校验
        * alongWallCommand：vx 消沿墙剩余、vy 消离墙误差、yaw 优先只转不走
        * approachDirection(pose, S)：按"车在 S 哪一侧"定方向

    新增文件 2  vision_control/include/vision_control/wall_park_machine.h
        * WallParkPhase 阶段机 + WallParkParams + WallParkMachine
        * 纯逻辑（无 ROS 依赖），外部注入墙/目标/激光/位姿，便于单测
        * 关键防呆：墙必须连续 lock_frames 帧才锁定；激光连续 miss
          lidar_median_frames 次 -> ABORT_LOST；resetToSearch 保留已锁墙

    改动 vision_control/src/visual_servo_node.cpp
        * 新增 enable_wall_park 开关（**默认 false**，旧逻辑完全不变）
        * 新增 wp_* 参数组、lidar_x/y/mount_yaw/yaw_offset 标定量、map_frame
        * scanCb 新增：
            - 正前方 K 根射线中位数 center_range_（含 yaw_offset 修正）
            - 用扫描时间戳 TF 缓存 map->base_link 到 base_map_/base_yaw_
        * tick 分派：enable_wall_park 时走 runWallPark()，否则走原
          ServoController（保留 APPROACH/ALIGN_WALL 等既有行为）
        * lockedWallFromLocal()：把 base_link 系 fitWall 结果转成 map 系
          固定墙线，只在 WAIT_WALL 阶段使用

    改动 vision_control/launch/vision.launch
        * 新增 enable_wall_park: false 及全部 wp_* / lidar_* 参数（带注释）

    改动 vision_control/CMakeLists.txt
        * 新增 wall_park_test、wall_park_machine_test 两个 gtest 目标

    测试（全部通过，未破坏既有用例）：
        servo_geometry_test        12/12 PASSED（原有，未改动）
        wall_park_test             14/14 PASSED（新增）
        wall_park_machine_test     12/12 PASSED（新增）
        rostest vision_interfaces  1/1   PASSED（0 failures, 0 errors）
        catkin_make 全量 0 error；vision.launch XML 解析通过

    实现期间发现并修正的 3 个真实缺陷（均由测试暴露）：
        1) approachDirection 曾用 wallDirection(paper, S)：S 是 paper 沿法线外推，
           两者沿墙投影相同，方向恒退化 -> 正对纸时会走反。改为按车当前位置定。
        2) laserPointMap 曾把 base_link 位姿当雷达原点：命中点整体偏移一个安装
           距离，会把"纸在墙上"误判成"不在墙线上"。改为显式 lidar_origin +
           lidarOriginFromBase() 换算，并在接口注释里写明必须传雷达原点。
        3) vy 控制律符号：初版用乘法 -kp*d_err*d_per_vy，数值上方向反了。
           改为除法 -kp*d_err/d_per_vy，并加 |d_per_vy| <= 0.25 的退化保护。

    保留不变（按要求）：
        * approach_clear_stop < standoff 的构造期硬校验
        * 前向净空按"固定走廊半宽"判（不用角度扇区）
        * ALIGN_WALL 只转不走（现在只用于 B 点把车头转正后拟合墙）

    启用方式：vision.launch 里 enable_wall_park: true，并标定 lidar_x。
    启用前建议先确认：
        * /visual_servo/status 的 message 出现 WAIT_WALL -> WAIT_TARGET 流转
          （说明 B 点锁墙成功）
        * 若一直停在 WAIT_WALL，检查 wall_valid 与 map->base_link 是否就绪

    回退：
        git checkout -- src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/launch/vision.launch \
                        src/vision_control/CMakeLists.txt
        rm src/vision_control/include/vision_control/wall_park.h \
           src/vision_control/include/vision_control/wall_park_machine.h \
           src/vision_control/test/wall_park_test.cpp \
           src/vision_control/test/wall_park_machine_test.cpp

[2026-11-23 P8] 修正净空语义（车永久停住的真因）+ 斜向侵入的垂直预对齐

    现象（用户实测 + 实时数据确认）：车停在离终点很远的地方，未走到纸下方。
          调试图是黄框（邻域复检），且框向上延伸把墙上蓝色竖条也并了进来。

    现场实测数据（launch 运行中直接读取）：
        /visual_servo/status: front_clear_m = 0.413~0.477, target_area 很小
        /cmd_vel_requested:   全零（APPROACH 把前进速度减成 0）
        center_error = 0.0008（车其实已几乎正对目标）
        雷达原始点：±15° 内最近点在 0.612m @ +15°；
                    0.413m 来自 +25~34° 的墙边，不在车体正前方行进路径上

    两个叠加 bug（代码级确认）：
        * BUG-A（致命）：approach_clear_stop(0.55) > standoff(0.45)。
          "净空足够"与"到达停车位"互相矛盾，数学上永远到不了。
          车会在净空降到 0.55 时永久停止前进 —— 这就是"停在这、没到终点"。
        * BUG-B：净空用角度扇区(±34°)取最近点。角度扇区在远处张得很宽，
          把墙边/门框都算成"正前方障碍"。实测 0.413m 的点在 +25°，
          根本不在前进路径上，却把车锁死。正确判据应是"固定宽度直行走廊"。

    改动 1  vision_control/src/visual_servo_node.cpp（净空语义修正）
        * 净空改为："|y| <= approach_corridor_half_width 的点的最小 x"
          （固定走廊宽度，与距离无关；碰撞判据本就该是横向偏移而非角度）
        * 新增参数 approach_corridor_half_width(0.15)：
          车体半宽 0.11 + 0.04 余量
        * 删除 front_clear_sector 参数（角度扇区方案被证明是错的）
        * 参数校验新增硬约束：approach_clear_stop < standoff，
          把 BUG-A 变成"启动即失败"，而不是运行中悄悄停死
        * 诊断新增 wall_yaw_for_align，便于现场看预对齐基准

    改动 2  vision_control/include/vision_control/servo_geometry.h（垂直预对齐）
        * 默认值修正：approach_clear_stop 0.55 -> 0.18（< standoff 0.30）
          clear_slow 1.40 -> 1.00
        * 新增 ALIGN_WALL 状态：墙面法向偏角超过 perp_align_enter_yaw(0.35rad)
          时先只转不走，转到 perp_align_done_yaw(0.12rad) 后再直行。
          用 yaw 滞回（enter 0.35 / done 0.12）避免门限附近抖动。
        * 只做转向不前进：边转边走会让车体扫出更大区域，更容易顶出 80cm 停车区
        * 闭环实现：每帧读墙面 yaw，不依赖航迹推算盲转，对打滑不敏感

    设计说明（回应用户的几何思路）：
        用户提议"转正到与墙平行，再按算出的直角边直行"。实际采用的是
        "转到与墙垂直（法向对齐）+ 直行"，理由：
          * 目标是开到纸下方停车，需要垂直于墙接近，而不是平行于墙；
          * 墙面法向 yaw 在 servo 里已有（fitWall 输出），无需额外解算；
          * 闭环（每帧读 yaw）比"算好角度盲转"更稳 —— 轮式打滑会让盲转失真。
        "算直线距离"这一环由激光净空 + 距离误差闭环替代，等价但更抗噪。

    改动 3  vision_control/launch/vision.launch
        * approach_clear_stop 0.55 -> 0.30，clear_slow 1.40 -> 1.00
        * 新增 approach_corridor_half_width: 0.15
        * 新增 enable_perp_align / perp_align_enter_yaw / perp_align_done_yaw
          / perp_align_kp / perp_align_max_wz
        * 删除 front_clear_sector

    改动 4  vision_control/test/servo_geometry_test.cpp
        * 新增 3 个测试（共 12 个，全部通过）：
            - ServoConfigInvariants.ClearStopBelowStandoff
              守住 BUG-A 不再复发（含生产参数 standoff=0.45 的校验）
            - PerpAlignTurnsBeforeDriving：斜向时只转不走，wz 符号正确
            - PerpAlignReleasesAfterYawCorrected：转正后恢复前进（闭环收敛）
        * 既有 ApproachRespectsFrontClearance 改为跟随配置门限取值，
          不再硬编码 0.30/0.95（避免默认值变更后测试失效）
        * 大斜角测试改为直接构造 Wall 结构：fitWall 会把超过 max_yaw(0.70)
          的墙体判为侧墙而拒绝，那是正确行为，不该在预对齐测试里依赖它

    编译/测试验证：
        catkin_make 全量 0 error
        servo_geometry_test 12/12 PASSED
        visual_servo_node 时间戳 17:57
        vision.launch XML 解析通过

    现场预期（关键观察点）：
        1. 启动时若 approach_clear_stop >= standoff，节点直接拒绝启动（防呆）
        2. /visual_servo/status 的 message 依次出现：
           ALIGN_WALL（斜向，只转不走）-> APPROACH（直行接近）
           -> TRACKING/ALIGNED -> REACHED
        3. front_clear_m 现在只在"正前方 30cm 走廊内"才变小，
           侧方墙边不再误锁
        4. 应当能真正开到纸下方，而不是半路停住

    调参：
        * 仍半路停 -> 看 front_clear_m；若确实 < 0.30 说明正前方有真障碍
        * 斜向不转正就直行 -> perp_align_enter_yaw 0.35 -> 0.25
        * 转正后反复抖动 -> 拉大滞回（enter 0.40 / done 0.10）
        * 走廊太窄漏检墙角 -> approach_corridor_half_width 0.15 -> 0.20
        * 关闭预对齐 -> enable_perp_align: false

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/test/servo_geometry_test.cpp \
                        src/vision_control/launch/vision.launch

[2026-11-22 P7] 视觉伺服新增远程接近档(APPROACH) + 雷达前向净空保护

    现象（用户实测 17:17 那次会话日志确认）：
        B 点离终点好几米时，"前一段对中没问题，对中后向前走一走就停了"。
        日志还原：
            17:17:48 VISUAL        <- 第一次看到纸
            17:17:50~18:03 检出（146~247 像素，约占画面 0.3%）
            17:18:04 退出 VISUAL -> SEARCHING
            17:18:56 FAULT（5 次重搜耗尽）
        FINISHED 从未出现，所以**不是"达到条件停车"，是目标丢失**。

    根因（设计假设与场景不符）：
        原视觉伺服假设"进入 VISUAL 时车已在纸正前方约 0.5m"：
        * max_vx=0.10 是微调速度，3m 需要 30s；
        * 期间纸只有 247 像素，任何一次曝光/白平衡跳变都会让
          targetFresh() 在 0.3s 内变 false -> VISUAL 退出 -> 重搜 -> 再退出
          -> 5 次后 FAULT。这就是"往前走一走到了某处就停"。
        * 且该场景下方无白板可拟合：wall.valid=0 全程，走 allow_area_fallback
          分支，而该分支注释明确写着"永不宣告 REACHED"，
          所以即便走到位也不可能判成功。

    解法：按"目标面积占比 + 墙面距离误差"分两档，并且用雷达给远程档限速。
        * APPROACH 档（远程）：较大速度巡航接近，永不宣告 REACHED；
        * 精细档（原有）：TRACKING/ALIGNED/REACHED，到达判定只归这一档，
          因此不会"停在半路就宣告成功"。
        * 切换条件必须是"还没走到位"，不能只看面积：
              far_away = !wall.valid || |距离误差| > max(4*tolerance, standoff*0.5)
              distant  = enable_approach && far_away && area < approach_area_threshold
          这一条很关键：墙面可信且已在停车区间时，即使面积数值偏小
          也必须走精细档，否则会在终点前反复进 APPROACH 而永远不宣告到达。

    改动 1  vision_control/include/vision_control/servo_geometry.h
        * ServoConfig 新增 12 个 approach_* 字段（默认值见下）
        * step() 新增 5 个参数 front_clear（默认 -1 = 雷达不可用时不限速）
        * step() 新增 APPROACH 分支：
            - 横向偏差 > approach_center_tolerance 时先转向（wz），速度降为 35%
            - 否则横移对齐（vy），避免斜着蹭墙
            - 前进速度受雷达净空线性降速：
                净空 <= approach_clear_stop(0.55) -> 停止前进
                净空 <  approach_clear_slow(1.40) -> 线性降速
            - 进入本档前调用 resetStable()，保证不会用旧稳态计数误判到达
        * limit() 拆成两版：精细档用 accel_x/y/yaw，
          APPROACH 档用更大的 approach_accel，否则加速到 0.55 要好几秒
        * 修正一个重复声明（distance_error 在 APPROACH 分支后重复定义）

    改动 2  vision_control/src/visual_servo_node.cpp
        * 新增参数：enable_approach / approach_area_threshold(0.06) /
          approach_speed(0.55) / approach_accel(0.80) / approach_center_tolerance(0.22)
          / approach_yaw_kp(0.90) / approach_max_wz(0.50) / approach_lateral_kp(0.55)
          / approach_max_vy(0.28) / approach_clear_stop(0.55) / approach_clear_slow(1.40)
          / front_clear_sector(0.60)
        * 雷达回调新增前向净空计算：单独用更宽的扇形 front_clear_sector(±34°)
          并在全 range 内取最近点；注意不能复用 points（那是给墙面拟合的
          ±40° 窄扇区，两者目的不同）
        * /visual_servo/status 新增诊断项 front_clear_m 与 target_area
        * 参数校验补充：approach_clear_slow 必须大于 approach_clear_stop 等

    改动 3  decision/src/race_state_machine_node.cpp（关键配套）
        * visual_max_time(25s) 超时判定排除 APPROACH 状态：
          B 点可能离终点 8m，0.55 m/s 就要 15s，20s 超时会把正常接近误判为卡住
        * 新增 APPROACH 专属兜底：visual_max_time * approach_timeout_factor(3.0)
          仍未到达则回 SEARCHING，不会无限前进
        * 新增参数 approach_timeout_factor

    改动 4  decision/launch/race.launch + vision_control/launch/vision.launch
        * 新增参数块，全部带注释说明取值依据

    改动 5  vision_control/test/servo_geometry_test.cpp
        * 新增 3 个测试（共 9 个，全部通过）：
            - ApproachDrivesForwardWhenWallUnknown：墙不可信时应前进而非 FAULT
            - ApproachRespectsFrontClearance：净空不足停止、区间内降速、充足时全速
            - TrustedWallOverridesSmallArea：墙可信+已到位时小面积也必须 REACHED

    速度链核对（approach 档不会被二次限速）：
        approach_speed 0.55 < laser_safety max_vx 1.80
        approach_max_vy 0.28 < laser_safety max_vy 1.50
        approach_max_wz 0.50 < laser_safety max_wz 2.50
        arbiter 对 /cmd_vel_auto 不做限幅，仅做人工优先仲裁

    编译/测试验证：
        catkin_make 全量通过（0 error）
        servo_geometry_test 9/9 PASSED
        visual_servo_node 时间戳 18:05，race_state_machine_node 18:08
        vision.launch / race.launch XML 解析通过

    现场预期（关键观察点）：
        1. /visual_servo/status 的 message 会出现 APPROACH —— 远程巡航阶段
        2. 接近到纸占画面 6% 左右自动切精细档（TRACKING -> ALIGNED -> REACHED）
        3. 切档后应能停住，而不是"走一段就停"
        4. front_clear_m 持续 < 0.55 说明正前方有障碍挡路，属正常保护

    调参：
        * 接近太慢 -> approach_speed 0.55 -> 0.8（注意刹车距离）
        * 接近时刹不住/靠太近 -> approach_clear_slow 1.40 -> 2.0
        * 切档太晚（撞到才停）-> approach_area_threshold 0.06 -> 0.10
        * 切档太早（远处就慢下来）-> approach_area_threshold 0.06 -> 0.03
        * 想关闭远程档 -> enable_approach: false（退回原来的纯微调行为）

    回退：
        git checkout -- src/vision_control/include/vision_control/servo_geometry.h \
                        src/vision_control/src/visual_servo_node.cpp \
                        src/vision_control/test/servo_geometry_test.cpp \
                        src/decision/src/race_state_machine_node.cpp \
                        src/decision/launch/race.launch \
                        src/vision_control/launch/vision.launch

[2026-11-22 P6] 远端分级检测：修"3m 外大角度侧视完全无法识别"

    现象（用户实测 + 17:44 调试图）：车在走廊里，蓝纸在左前方墙上约 3m、
          侧视约 70 度，画面里约 20x42 显示像素（原图 320x240 下约 9x16）。
          检测完全无输出，debug 图无框。

    根因核算：三条主判据各自都会拒掉它
        * min_area=300    -> 实际面积约 100 像素，面积不足
        * morph_kernel=5  -> 5x5 开运算先腐蚀再膨胀，细条直接消失
        * min_aspect=0.30 -> A4 理论宽高比 0.707*cos(70°)=0.24，低于下限
          侧视角度与宽高比的对应关系：0°=0.707 / 45°=0.500 / 60°=0.354
          / 70°=0.242 / 75°=0.183。也就是说超过约 65 度侧视后，
          "A4 形状"这个先验本身就失效了，任何基于宽高比的判据都不可能成立。

    解法：三级检测（严格 -> 邻域复检 -> 远端分级）
        远端分级不判"A4 形状"，只判"竖着的、颜色很纯的蓝条"：
        * 小核闭运算（3x6）+ 不做开运算：不腐蚀细条，又能缝合反光断点
        * 面积下限 90（约 9x10 像素）
        * 宽度下限 4px（更窄的形状抗锯齿主导，不可靠）
        * 只要求"高/宽 >= 1.40"（竖条），完全不判 0.707
        * 填充率 >= 0.55（竖条应是实心的）
        * 平均饱和度 >= 120（比主判据的 100 更严）：远端像素少，
          靠颜色纯度弥补形状信息缺失，这是防反光的关键
        * 时序确认：必须在上一帧位置 8px 内连续出现 3 帧（15fps 下约 0.2s），
          单帧噪点（地面反光、屏幕像素）凑不够帧数

    改动 1  vision_control/src/blue_detector_node.cpp
        * 新增 detectFar(hsv, now, box, mean_s)：远端分级检测
        * imageCb 改为三级：detect(严格) -> detect(邻域放宽) -> detectFar()
        * 新增 far_kernel_（3x6 竖直闭运算核）与 far_kernel_size_ 参数
        * 新增时序状态：far_pending_/far_center_/far_hits_/far_first_time_
        * 新增 11 个 far_* 参数，全部带构造期校验（含核尺寸必须为奇数）
        * 调试图新增橙框表示远端分级命中；日志区分三种命中来源
        * 远端命中时 zero relaxed_frames_，避免与邻域复检状态互相干扰

    改动 2  vision_control/launch/vision.launch
        * 新增 far_* 参数块（far_detection / far_min_area / far_min_width
          / far_vshape_ratio / far_min_fill_ratio / far_morph_kernel
          / far_slack_s / far_slack_v / far_min_mean_saturation
          / far_confirm_frames / far_track_radius）
        * 主判据（HSV 85-135/100/60、min_area 300、宽高比 0.30~1.25、
          填充率 0.45、平均饱和度 100）全部不变，反光防护不回退

    实测预期的调试图颜色：
        绿框 = 严格检出（近距离正常）
        黄框 = 邻域复检（光照跳变时短暂出现）
        橙框 = 远端分级（3m 外细蓝条）

    编译验证：catkin_make --pkg vision_control 通过，
              blue_detector_node 时间戳 17:55；vision.launch XML 解析通过。

    现场调参：
        * 远端漏检 -> 降 far_min_area(90->60)、降 far_min_mean_saturation(120->105)
        * 远端误检（反光被当蓝条）-> 提 far_confirm_frames(3->5)、
          提 far_min_mean_saturation(120->140)、提 far_vshape_ratio(1.4->1.8)
        * 完全不想用远端分级 -> far_detection: false

    注意：远端分级的输出 vector.z（面积占比）远小于 target_area(0.30)，
          视觉伺服会持续前进而不是误判到达，这是期望行为。

    回退：
        git checkout -- src/vision_control/src/blue_detector_node.cpp \
                        src/vision_control/launch/vision.launch

[2026-11-22 P5] 跟踪记忆 + 邻域放宽复检：修"位置固定但随人走动丢检"

    现象（用户实测 + 7 张调试图）：
        * 左右大角度斜看时识别稳定（纸变窄也不会丢）；
        * 某些固定位置，只是人走到画面里（轻微光照/曝光变化）就丢失目标；
        * 说明不是几何形态问题，而是某个判据正好卡在边界上抖动。

    根因：
        * 人进入/离开画面会让 USB 摄像头自动曝光与自动白平衡跳变，
          纸面 H/S/V 随之漂移，单帧判据就在边界上反复越线 -> 闪动 -> 丢失；
        * 继续放宽"全局"阈值会同时把地砖/白板反光放进来（P4 已经证明这条路走不通）；
        * 但丢检时刻有个强先验没用上：目标几十毫秒前还稳定锁定在同一位置。

    解法：分层判据。全局严格（去反光）+ 邻域放宽（保连续）。
        * 严格检测失败时，若 track_memory_time(0.8s) 内刚锁定过目标，
          就在上次外接框外扩 roi_expand_ratio(0.8) 的邻域内，用放宽阈值复检一次；
        * 复检只在邻域裁出的掩码里做，全图蓝色杂物进不来候选集；
        * 放宽幅度有限且逐项可调：面积/填充率按比例松、宽高比两侧各放 0.30、
          平均饱和度允许降 35、像素级 S/V 各松 30/20、缝合间隙放大 2 倍；
        * max_relaxed_frames(20，约 1.3s @15fps) 限制连续放宽，超限即交回重搜，
          防止"目标早就不是那张纸了还在硬撑"；
        * 记忆过期(track_memory_time)后清空 last_box_，之后必须重新严格检出。

    改动 1  vision_control/src/blue_detector_node.cpp（结构性重构）
        * 抽出 detect(hsv, roi, relaxed, ...) 核心检测函数与 Thresholds 结构：
          严格/放宽两套阈值共用同一套流程，避免逻辑重复漂移
        * 新增 DetectionStats：分别记录严格/放宽各判据的拒绝计数
        * mergeable() 改为接受 gap_ratio 参数（放宽模式放大缝合间隙）
        * meanSaturation() 复用；新增 expand() 计算邻域、mask_ 成员保存本次掩码
        * imageCb 改为"严格 -> 失败则邻域放宽 -> 都不行则丢目标"三段式
        * 调试图：绿框=严格检出，黄框=放宽复检命中，便于现场区分
        * 日志：无目标时同时打印严格与放宽两套判据计数，
          "无合格蓝纸：候选=N 面积不足=a ... | 放宽复检(候选=N 面积=.. ...)"

    改动 2  vision_control/launch/vision.launch
        * 新增 10 个参数：track_memory_time / roi_expand_ratio / max_relaxed_frames
          / relaxed_area_ratio / relaxed_fill_ratio / relaxed_aspect_slack
          / relaxed_saturation_drop / relaxed_merge_gap_scale
          / relaxed_slack_s / relaxed_slack_v
        * HSV、min_area、宽高比、填充率、平均饱和度等全局判据全部不变
        * 所有新参数带构造期校验（越界直接拒绝启动）

    设计要点（为什么不是继续放宽全局阈值）：
        * 全局放宽 = 任何位置都更容易误检，反光问题会立刻回来；
        * 邻域放宽 = 只在"目标刚才就在这"的位置上放宽，时间与空间双重约束，
          误检概率被压到极低，因此可以比全局判据松得多。

    编译验证：catkin_make --pkg vision_control 通过，
              blue_detector_node 时间戳 16:14；vision.launch XML 解析通过。

    现场核对：
        1. 正常识别应仍是绿框（走严格路径），说明全局判据没被放松
        2. 人走过导致光照变化时应短暂变黄框再回绿框 —— 这是本次修复生效的标志
        3. 若黄框全程持续 -> 说明全局判据过严，看日志判断该提哪一项
        4. 若黄框出现在错误位置 -> 调小 roi_expand_ratio(0.8 -> 0.5)

    回退：
        git checkout -- src/vision_control/src/blue_detector_node.cpp \
                        src/vision_control/launch/vision.launch

[2026-11-22 P4] 收窄 HSV + 区域级平均饱和度：修"闪动后丢检"与地面反光误检

    现象（用户实测）：P3 版本能识别到纸；继续前进到某位置后目标开始闪动，
          最终稳定识别不到；原地转动时还会被地面反光干扰。

    根因：
        1. P2 为了救漏检把 HSV 放得过宽（S>=60、V>=35）。地砖高光、白板反光
           在低饱和度下也会落进蓝色区间，转动时反光块时有时无 -> 闪烁、误锁。
           用户判断"hsv 阈值开太大"是对的。
        2. 实拍图显示纸的右侧被窗光冲淡（明显偏白）。像素阈值收紧后掩码只覆盖
           左半边，外接框变窄，w/h 可能跌破 min_aspect(0.40) -> 稳定丢检。
        3. 1 和 2 是矛盾需求：放宽保纸边 vs 收紧去反光。单靠像素阈值无法两全。

    解法：像素阈值收紧（去反光）+ 区域级平均饱和度二次把关（保纸边）
        * 像素级 HSV 收回到真实蓝纸区间（S>=100、V>=60），先干掉大部分反光；
        * 新增 min_mean_saturation：只统计"落在外接框内且被判为蓝色"的像素，
          求平均饱和度。地砖/白板反光即使混进蓝色区间，区域均值也远低于实心蓝纸。
          这样像素阈值可以只放到"保住纸边"的程度，不必为反光妥协。

    改动 1  vision_control/launch/vision.launch
        * hsv_low_s  60 -> 100   （关键：反光饱和度普遍 <100）
        * hsv_low_v  35 -> 60    （反光/地砖亮度贡献的伪蓝色）
        * hsv_low_h/high_h 85/135 不变（H 对反光不敏感，宽容度无害）
        * min_area   400 -> 300
        * min_aspect_ratio 0.40 -> 0.30（窗光冲淡右半边时框会变窄）
        * max_aspect_ratio 1.25 / min_fill_ratio 0.45 / merge_gap_ratio 0.60 不变
        * 新增 min_mean_saturation: 100

    改动 2  vision_control/src/blue_detector_node.cpp
        * 新增参数 min_mean_saturation_（默认 100，范围 (0,255] 校验）
        * 新增 meanSaturation(hsv_roi, mask_roi)：掩码内像素 S 通道均值
        * 候选筛选增加第 4 道判据：区域平均饱和度 < min_mean_saturation_ 则丢弃
        * 拒检统计日志增加"饱和度不足=N"一项
        * 启动日志打印 min_mean_saturation 实际值

    调参建议（按"先保识别、再去误检"的顺序）：
        * 仍误检地面反光  -> min_mean_saturation 100 -> 130（首选，最直接）
        * 仍误检          -> hsv_low_s 100 -> 120
        * 纸边漏检/闪烁   -> min_mean_saturation 100 -> 85（先别动 HSV）
        * 只看到"饱和度不足" -> 同上
        * 只看到"候选=0"  -> HSV 问题，先降 V(60 -> 45)

    编译验证：catkin_make --pkg vision_control 通过，blue_detector_node 时间戳
              已更新（15:58）；vision.launch XML 解析通过。

    回退：
        git checkout -- src/vision_control/src/blue_detector_node.cpp \
                        src/vision_control/launch/vision.launch

[2026-11-22 P3] 修复"中段距离丢检"：白缝切块重合并 + 面积/宽高比放宽

    现象（用户实测 + 调试图）：蓝纸刚进入视野能识别、中段（P1 位置）识别不到、
          快离开视野时又能识别。调试图显示纸面被白板横缝/反光条切成上下两块。

    根因（代码级）：上一版 P2 加的宽高比筛选放大了切块问题——
        * 纸被横向缝切开后，上下两块各自"宽而扁"，w/h 必然 > max_aspect(1.10)，
          因此被 aspect 判据整体拒绝 -> 该距离段完全无目标；
        * 远处纸整块在缝上方、近处整块在缝下方，所以两头正常，只有中段丢检；
        * 远处纸在 320x240 下只有几十像素宽，min_area=800 也会一起拒掉。

    改动 1  vision_control/src/blue_detector_node.cpp（逻辑变更）
        * 新增 Candidate{box, area} + mergeable()：把"水平重叠>=较窄块45% 且
          上下相邻"的两块拼回一张纸，间隙上限 = (两块高度之和)*merge_gap_ratio
          （用高度之和而非较矮块高度——反光吃掉的中间带常比碎片本身还高，
           按较矮块算永远合不上，这正是中段丢检的直接原因）
        * 只做垂直缝合，不做左右任意合并；合并后仍要过面积/宽高比/填充率
        * 形态学增加第二级竖直闭运算（核 1 x morph_kernel*3）：缝合横缝断裂，
          不做横向膨胀，避免把并排蓝色杂物粘成一条伪纸
        * 质心/面积改为在掩码 ROI 上用 moments 重算（原来是轮廓矩），
          合并块因此不会把白缝/反光计进质心，vector.z 反映真实蓝色像素占比
        * 无合格目标时每秒打一条统计日志：
          "无合格蓝纸：候选=N 面积不足=a 宽高比不符=b 填充率不足=c"，
          现场可直接判断是"没蓝色"还是"有蓝色但哪条判据卡住"

    改动 2  vision_control/launch/vision.launch（放宽判据）
        * min_area         800 -> 400（远处纸小；误检靠宽高比/填充率兜）
        * min_aspect_ratio 0.40 不变
        * max_aspect_ratio 1.10 -> 1.25（近距离俯视会把竖向压扁）
        * min_fill_ratio   0.50 -> 0.40（容忍反光中空与合并框内的缝隙）
        * merge_gap_ratio  新增 0.60（0 = 关闭合并）

    未改动（按要求保留）：HSV 区间 85-135/60/35、target_stable_time 0.4s、
        visual_servo 的 standoff 0.45 / 各 tolerance / stable_time 0.8s。

    编译验证：catkin_make --pkg vision_control 通过，blue_detector_node 时间戳
              已更新（15:45）；vision.launch XML 解析通过。

    现场核对顺序：
        1. 中段位置看 /rgb/blue_target_debug_img：应出现完整绿框（含白缝两段）
        2. 若绿框出现但断成两条 -> 调大 merge_gap_ratio(0.6 -> 0.9)
        3. 若日志持续"宽高比不符" -> 说明纸确实横放或透视太扁，调 max_aspect
        4. 若"候选=0" -> 回到 HSV（V 35->25、S 60->45）

    回退：
        git checkout -- src/vision_control/src/blue_detector_node.cpp \
                        src/vision_control/launch/vision.launch

[2026-11-22 P2] 蓝色检测加宽高比筛选 + 放宽 HSV（目标识别不稳定）

    现象：改回蓝色后实车仍未搜到/锁不住目标，状态机判定"目标识别不稳定
          或未达到 target_stable_time"未进入 FINISHED。
          现场蓝色杂物多、白板前强光导致纸面饱和度下降，原 H90-130/S>=80/V>=50
          的窄区间漏检。

    改动 1  vision_control/src/blue_detector_node.cpp（新增筛选，逻辑变更）
        * 新增参数：min_aspect_ratio(0.45 默认) / max_aspect_ratio(1.10) /
          min_fill_ratio(0.55)，参与构造期校验（min<=max、max<=3.0、fill<=1.0）
        * 轮廓选择从"取面积最大"改为"在面积达标 + 宽高比达标 + 填充率达标
          的轮廓里取面积最大"，best_index >= 0 才发布目标
        * 目的：终点是长边竖直摆放的 A4（竖放），用外接框 w/h 剔除横幅、
          纸屑、蓝色衣物等干扰；只要求"竖着的长"，不要求横放
        * 填充率(轮廓面积/外接框面积)剔除蓝色边框、断续条纹等中空结构
        * 启动日志增加宽高比/填充率实测值，便于现场核对

    改动 2  vision_control/launch/vision.launch（放宽阈值）
        * hsv_low_h/high_h  90/130 -> 85/135（容忍偏青偏紫、灯光偏黄）
        * hsv_low_s         80     -> 60   （强光下纸面饱和度下降）
        * hsv_low_v         50     -> 35   （弱光/阴影下亮度偏低）
        * min_area 800 / morph_kernel 5 / S 上限 255 / V 上限 255 均不变
        * 新增 min_aspect_ratio: 0.40 / max_aspect_ratio: 1.10 / min_fill_ratio: 0.50
          （上限 1.10 允许"近距离被画面裁边近似方形"；下限 0.40 容忍约 60° 侧视压扁）
        * 本次只调阈值，不动 target_stable_time(0.4s)/stable_time(0.8s)/
          stable_frames(3) 等时间判据 —— 按要求留待后续再改

    调参顺序（现场）：
        1. 先看 /rgb/blue_target_debug_img 是否稳定有绿框
        2. 有绿框但状态机不锁 -> 问题在时间判据/速度链，不是检测阈值
        3. 无绿框 -> 先调 V(35->25)，再调 S(60->45)，最后调 H 区间
        4. 误检蓝色杂物 -> 先回调 S，再用 min_fill_ratio/min_area 收

    编译验证：g++ -fsyntax-only 通过；catkin_make --pkg vision_control 通过，
              devel/lib/vision_control/blue_detector_node 时间戳已更新（14:35）；
              vision.launch XML 解析通过。

    注意：参数在节点启动时读取，需重启 bringup_localization.launch 生效。

    回退：
        git checkout -- src/vision_control/src/blue_detector_node.cpp \
                        src/vision_control/launch/vision.launch

[2026-11-22] 视觉恢复蓝色检测 + B 点后自转提速到 0.5 rad/s

    背景：
        * 11-21 18:19 比赛入口实车日志显示 VISUAL 反复退出 5 次后进 FAULT，
          但 logs/ 里的 79 帧视觉状态全是 WAITING（当时相机未出图），
          无法确认是目标掉线还是扫描失效。
        * 通读时发现 vision.launch 的 HSV 是 0-10（红色），由 6c819e3 临时改成
          "红色终点标识"，与 REQUEST.md 要求的蓝色 A4 纸不一致。

    改动 1  vision_control/launch/vision.launch
        * hsv_low_h/hsv_high_h 0/10 -> 90/130（蓝色 A4 纸，OpenCV H 范围 0-179）
        * 文件头注释同步改为"终点标识为蓝色 A4 纸（比赛规则）"
        * 现场核对：/rgb/blue_target_debug_img 应对蓝纸画绿框+红质心；
          若蓝纸偏青/偏紫或光照偏暗，按需微调上下限（S>=80, V>=50 保持）

    改动 2  decision/launch/race.launch + decision/src/race_state_machine_node.cpp
        * search_speed 0.20 -> 0.50 rad/s（launch 与代码默认值同步改）
        * 选值依据：手柄右摇杆推满 = joy_repeat_node scale_vth 0.5；
          TEB max_vel_theta 也是 0.5；laser_safety max_wz 2.5 且
          max_accel_yaw 10.0，不会在安全层被二次限速
        * 副作用：search_max_angle 6.3rad（≈360°）在 0.5rad/s 下约 12.6s
          就触发，search_max_time 35s 仅在角度累计失效时兜底；
          单次搜索更快失败、更快进入下一次重试，search_max_attempts 5 不变
        * 注意：0.5 是"指令"上限；底盘真实角速度受 STM32 固件与地面摩擦限制，
          若实测仍转不满一圈，需要用 /odom_raw 的 angular.z 核对实际角速度

    校验：两个 launch XML 解析通过；未改代码逻辑，仅参数与默认值。
          实车前需重启入口（参数在节点启动时读取）。

    回退：
        git checkout -- src/vision_control/launch/vision.launch \
                        src/decision/launch/race.launch \
                        src/decision/src/race_state_machine_node.cpp

[2026-11-21 P1] 修复"识别到红/蓝纸后立刻停死不动"（视觉 FAULT 终态锁死）

    现象：终点前检测到纸 -> 状态机进 VISUAL -> 约 50ms 内跳 FAULT -> 车永久静止，
          必须 /race/reset 才能恢复；表现为"前往终点的阶段消失了"。

    根因链（代码级确认）：
        1. visual_servo step(): if (!wall.valid) { if (!allow_area_fallback) return stop("FAULT"); }
           vision.launch 里 allow_area_fallback=false。
           wall.valid 要求同时满足 min_points>=8 / min_width>=0.25 / max_rmse<=0.02 /
           |yaw|<=0.70rad。侧向发现纸时车头与白板法向夹角大 -> 直接被 max_yaw 拒。
        2. 状态机 VISUAL: if (vision_status_=="FAULT") setState(FAULT)
           而 tick() 里 case State::FAULT 只 stop()，除 /race/reset 无出口 -> 死锁。
        3. 隐藏 bug：setState(VISUAL) 只清了 vision_status_recv_time_/stamp_，
           没清 vision_status_ 字符串；而 FAULT 判定不看新鲜度。
           一旦历史上出现过 FAULT，之后每次进 VISUAL 的第一 tick 就立刻再判 FAULT，
           visual_grace_timeout 宽限期也进不去（宽限分支要求 vision_status_!="FAULT"），
           因此 search_max_attempts 形同虚设。

    P1-1 decision/src/race_state_machine_node.cpp
        * 视觉 FAULT 不再进终态：与 LOST 同路径回 SEARCHING 重搜，
          只有 search_attempts_ 真正耗尽才 setState(FAULT)。
    P1-2 同上
        * setState(VISUAL) 增加 vision_status_.clear() + 清 wall_valid_/wall_distance_。
        * 所有视觉状态判定都先经 status_fresh 判定，旧数据不再参与本轮决策。
    P1-3 同上 + race.launch
        * visionStatusCb 解析 wall_valid / wall_distance_m 诊断值。
        * 新增 visual_max_time(25s) / visual_standoff(0.45) / visual_park_window(0.15)：
          VISUAL 超时后，仅当"目标新鲜 + 墙面有效 + 距离已在停车区间"才判 FINISHED，
          否则回 SEARCHING 重试。避免"停在半路也宣告成功"，也避免僵死。
    P1-4 vision_control/launch/vision.launch
        * standoff_distance 0.30 -> 0.45：0.30 时相机(车心前方 0.164m)离墙仅 0.136m，
          纸左右被画面切掉 -> 横向质心算歪 -> 永远对不准。0.45 -> 相机离墙 0.286m，
          车心距 80x80 区域中心 0.05m，全车进入余量 0.175m。
        * distance_tolerance 0.015 -> 0.03：原值比墙面拟合噪声 wall_max_rmse(0.020) 还小，
          数学上不可能稳定达成。
        * center_tolerance 0.025 -> 0.06；yaw_tolerance 0.04 -> 0.10；stable_frames 5 -> 3。
        * wall_max_yaw 0.70 -> 1.00：侧向发现纸时不再被直接拒绝（这是"侧边看到纸"的那一半原因）。
        * wall_front_sector 0.50 -> 0.70：0.45m 处 ±28.6° 只覆盖 ±0.25m，点数可能不够。
        * allow_area_fallback false -> true：墙拟合失败退化为保守接近，而非立刻 FAULT。
    P1-5 decision/launch/race.launch
        * search_max_time 20 -> 35：0.20rad/s*20s=4.0rad≈229°，转不满一圈，
          纸在车后侧永远搜不到；35s -> 7.0rad > 360°。
        * search_max_attempts 2 -> 5：2 次容易被一次抖动耗光直接进终态。

    编译验证：g++ -fsyntax-only -std=c++14 通过（仅剩原有缩进警告）；三个 launch XML 解析通过。
              catkin_make 在本机被 miniconda python3.14 污染（缺少 empy），属既有环境问题，
              树莓派上按原流程编译即可。

    已知局限（P2 再解决）：
        * allow_area_fallback 的降级路径永不宣告 REACHED（纸在 0.45m 处约占画面 80%，
          远大于 target_area 0.30），只保证不立刻 FAULT，不保证停准。
        * wall_max_yaw 放宽到 57° 只让"侧向发现纸"不被拒；真正的
          "先原地转正再横移" 仍需 P2。
        * standoff 0.45 是几何推算值，需现场用 /rgb/blue_target_debug_img 确认
          纸左右两边是否完整在画面内；若仍贴边则改 0.50（不要超过 0.60，
          那里车尾只剩 0.025m 余量）。

    现场排查：
        * rostopic echo /race/state            是否还会永久停在 FAULT
        * rostopic echo /visual_servo/status   wall_valid / wall_distance_m / wall_yaw_rad
        * rostopic echo /safety/reason         若"车体扫掠或制动空间受限" -> B 点贴墙太近，车转不动
        * grep "比赛状态 ->" ~/.ros/log/latest/rosout.log | tail

    回退：
        git checkout -- src/decision/src/race_state_machine_node.cpp \
                        src/decision/launch/race.launch \
                        src/vision_control/launch/vision.launch


[2026-11-21 修复] B 键保存失败（锚点容差过严）+ 建图会话版本识别错误

    现象：新建图后按多次 B 键，重启 localization 车不动，状态机停在 WAIT_READY

    根因 A：B 键保存被锚点容差拒绝（主因）
        * 日志：预备点未保存：最近轨迹节点相差 1.431s，超过 1.000s
                （连续多次 1.4s / 2.4s / 3.1s 均被拒）
        * 树莓派算力低时 Cartographer 轨迹节点稀疏，按 B 瞬间离最近节点
          常超过 anchor_tolerance(1.0s) -> 全部保存失败 -> B 点文件从未更新
        * 修复(waypoints_saver.py)：
          - anchor_tolerance 默认 1.0 -> 3.0
          - 新增 allow_plain_fallback（默认 true）：锚点重投影失败时退化为
            直接保存当前 map->base_link 位姿，保证 B 键始终可用

    根因 B：建图会话中 current_map_identity() 读到了上一张图的哈希
        * 建图进行中 map.pbstream / last_pose.yaml 仍是上一张图的内容，
          此时按 B 写入的 map_sha256 属于旧图，转正后永远不匹配
        * 修复：
          - current_map_identity() 优先读 /mapping_asset 参数（建图会话标识），
            此时 sha256 返回 None
          - auto_save_map.py 新增 _backfill_vision_point()：兜底转正后用
            本会话 map_id + 最终 sha256 回填 vision_point.yaml
          - waypoints_saver.load_legacy_point()：sha256 缺失但 map_id 与当前会话
            一致时允许发布（哈希待回填），其余情况仍拒绝

    重要提醒：
        * 建图后必须"先按 B 标点、再 Ctrl+C 退出"，转正时才来得及回填哈希
        * 已存在的 vision_point.yaml（map_id=map-20261121T055349Z）属于旧图，
          需要在当前图上重新按 B 标点，不要手工修改哈希（会导致导航到错误坐标）


[2026-11-21] B 点绑定地图版本 + 修复停车后不转圈（瞬间跳 FAULT）

    问题现象（2026-11-21 14:05 那次 bringup_localization）：
        1. 发布的 B 点与建图预设点有偏差
        2. 到达停车点后直接不转圈，状态机瞬间跳 FAULT

    根因 1：B 点未绑定地图版本
        * vision_point.yaml 里是 map_id: legacy 的旧坐标 (1.949, 0.150)
        * 当前地图是 map-20261121T055349Z，两者不配套
        * 日志：没有 active bundle -> 已回退发布 legacy 预备点
        * 直接 roslaunch bringup_mapping.launch + Ctrl+C 走兜底转正，
          只产 map.pbstream/last_pose.yaml，不产 bundles/active.yaml，
          于是 waypoints_saver 回退到 legacy 点

    修复 1（robot_bringup/nodes/waypoints_saver.py）：
        * load_legacy_point() 增加版本校验：legacy 点必须带 map_sha256 且与当前地图一致，
          否则拒绝发布并提示现场按 B 键重标
        * save_point()/save_legacy_point() 写入时记录 map_id + map_sha256
        * 新增 current_map_identity()：优先读 last_pose.yaml 的 map_id/map_sha256，
          缺失则直接哈希 map.pbstream

    根因 2：搜索/视觉状态瞬间跳转耗尽重试次数
        * 状态流转（间隔仅 50ms）：NAVIGATING -> SEARCHING -> VISUAL -> FAULT
        * target_first_time_ 在导航途中被反复刷新，导航结束时
          (now - target_first_time_) 早已超过 target_stable_time(0.4s)，
          进入 SEARCHING 第一次 tick 就误判"蓝目标已稳定锁定"，一秒都没转
        * 进 VISUAL 时视觉状态尚未送达（status_fresh=false），立刻被判目标丢失
          并 beginSearch()，第二次 beginSearch() 使 search_attempts_ 达上限 2 -> FAULT

    修复 2（decision/src/race_state_machine_node.cpp）：
        * beginSearch()：搜索开始时若目标新鲜，重置 target_first_time_，
          确保"稳定锁定"从搜索开始计时
        * 新增 visual_grace_timeout 参数（默认 1.0s）：进入 VISUAL 后等待视觉首帧状态，
          宽限期内 status 未就绪不算目标丢失，不消耗重试次数
        * setState() 进入 VISUAL 时记录 visual_entered_ 并清空旧的
          vision_status 新鲜度，避免拿上一轮数据判定 LOST

    编译验证：decision 包编译通过，devel/lib/decision/race_state_machine_node
              时间戳已更新（14:23）；waypoints_saver.py py_compile 通过

    注意事项：
        * 旧 vision_point.yaml（无 map_sha256）现在会被拒绝发布，
          需要在当前地图上重新按 B 键标点
        * 建图仍建议走 mapping_session.sh 正式流程以生成 active.yaml


[2026-10-18] 串口零速不发 + arbiter 失联锁止自动解除

    stm32_bridge.cpp sendTwist()：
        * 连续零速只发一次停车指令，之后不再往串口写（非零仍每条都发）
        * 原因：arbiter 以 ~12.5Hz 持续发布零速，bridge 逐条转串口，导致静止时 TX
          持续闪烁、电机控制器持续收到零速指令产生阻尼
    cmd_vel_arbiter_node.cpp joyCb()：
        * 新增自动解除"失联锁止"：手柄恢复且使能键松开、摇杆全部归中时清 lock_
        * 人工 /control/stop 的锁止(operator_stop_)不自动解除，仍须显式 reset
        * 原因：原逻辑 manual_used_ 后 /joy 静默 >0.5s 即永久 lock_，而 USB 手柄
          接收器偶发掉线（实测 xpad usb_submit_urb failed → disconnect）会正好触发，
          导致"手柄明明在、车却完全没反应"且必须手工 reset 才能恢复

    排查要点（供后续参考）：
        * 手柄控制失效先看 `ls /dev/input/js*` + `lsusb | grep 045e` + `dmesg | grep -i xpad`
        * 若 systemd 自启服务与手动 roslaunch 同时运行，同名节点(joystick/
          teleop_twist_joy/cmd_vel_arbiter_node/stm32_bridge)会互相顶替并把对方杀掉，
          表现为"服务 active 但只剩 stm32_bridge、手柄无响应"
        * 手动建图/导航前务必 `sudo systemctl stop bringup_auto.service`


[2026-10-16] 地图保存兜底转正 + arbiter 零速只发一次

    auto_save_map.py 新增 fallback_promote()：
        * 问题：WinCodex 两阶段提交设计下，直接 roslaunch bringup_mapping.launch + Ctrl+C
          只写 staging 周期快照，不生成 active.yaml，导致定位仍加载旧图
        * 修复：节点退出时若未走正式 finalize，自动校验 staging 快照 SHA256 后转正：
          备份旧 map.pbstream.bak-<时间戳> → 快照替换 map.pbstream → 尽力写 last_pose.yaml
        * 正式 finalize（mapping_session.sh）路径不受影响，且优先级更高
        * 现在任何退出方式都保证"刚建的图"可用；正式流程仍提供更精确的
          最终优化 + 锚点重投影，建议比赛仍走 mapping_session.sh
    cmd_vel_arbiter_node.cpp 下发规则改为（与 cmd_vel_repeat_node 一致）：
        * 非零速度 25Hz 持续发
        * 零速只在"非零→零"或"从静默恢复"时发一次，之后静默让权
        * 失联/锁止恢复时必先发一帧零，确保底盘不残留旧速度
        * 原因：此前 tick() 25Hz 无条件发布，零速也持续刷，与"0 只发一次"约定不符


[2026-10-16] 开机自启关闭雷达避障 + 安全节点加速度限制放宽

    bringup_auto.launch 重构为 include bringup.launch（enable_laser_safety=false）：
        * 开机自启不再启动 laser_safety_node，手柄直通 cmd_vel
        * 原因：前面有障碍物时其他方向也动不了（安全节点全向抑制）
        * 需要避障时用 bringup.launch / nav_test.launch
    bringup.launch 的 laser_safety_node（导航时启动）：
        * max_accel_x/y/yaw 0.4/0.4/0.8 → 10.0（实际不限制加速度）
        * max_vx/vy/wz 0.8/0.5/0.6 → 1.5/1.5/2.5（放宽速度上限，避免二次限速）
        * 原因：安全节点内置加速度斜坡和速度钳制会拖慢响应；TEB 已有 costmap 避障，
              安全节点只做碰撞兜底，不应二次限制速度/加速度
        * 注意：不能设 0（节点参数校验 params_ok_ 要求 >0），设大值等效关闭


[2026-10-16] 建图/导航雷达安全避障开关分离

    bringup.launch 新增 enable_laser_safety 参数（默认 true）：
        * 开启时：arbiter → laser_safety_node → /cmd_vel（正常安全避障链路）
        * 关闭时：arbiter → topic_tools/relay 直连 /cmd_vel（手柄直通，无避障）
    bringup_mapping.launch：默认 enable_laser_safety=false（建图时手柄直通，和以前一样）
        * 可通过 roslaunch robot_bringup bringup_mapping.launch enable_laser_safety:=true 手动开启
    nav_test.launch / bringup_localization.launch：默认 enable_laser_safety=true（导航时开启避障）
    原因：建图时手柄遥控需要直接控制，安全节点会干扰；导航时 TEB 有 costmap 避障，
          但到达导航点后自转找目标+视觉伺服停车阶段没有 TEB，需要激光安全兜底（Codex 建议）。


[2026-10-15] 外部 AI 修复轮次已部署（WinCodex/WorkBuddy 续接，勿误回退）

    本工作树包含 2026-10-13~15 由外部 AI 完成的大规模修复（未提交，叠加在你既有改动之上，基线 aa79e09）：
        * 统一速度安全链：/cmd_vel_auto → cmd_vel_arbiter → laser_safety → /cmd_vel（唯一发布者）；手柄链路同入仲裁
        * 比赛状态机：自动 goal / 有界旋转搜索 / 视觉对中停车（decision/race_state_machine_node）
        * 地图资产事务（map_id/原子写）+ Cartographer 相对初始位姿（robot_bringup/nodes/asset_bundle.py、initial_pose_loader.py）
        * 视觉：/vision/target stamped 接口 + 显式 REACHED 稳态判定（vision_control）
    修改任何 src/ 文件前先读 wincodexchangelog.md（2026-10-15 条目），含完整文件清单与回退方法；
    隔离工作树与完整备份在 /home/ubuntu/car01_wincodex_fix_20261013/。


[2026-09-08] 麦轮横移漂移补偿（本轮）

    新增 chassis_corrector_node.cpp:
        * 用 STM32 编码器实测 /odom_raw 反馈，对 vx(前后漂) 和 vth(偏航) 做闭环补偿。
        * vy(横移指令) 不补偿，避免正反馈震荡。
        * 一阶低通滤波编码器反馈，消除噪声。
        * 死区设计：误差小于阈值不补偿，避免静止抖动。
        * 仅在横移时激活(strafe_activate)，纯前进/旋转不干预。
        * 下发规则与 joy_repeat_node 一致：非零持续发，零只发一次。
    joystick.launch 链路更新:
        * joy_repeat_node 输出改为 cmd_vel_raw -> chassis_corrector -> cmd_vel -> stm32_bridge。
        * chassis_corrector 参数全部可调(kp_vx/kp_vth/deadband/filter_alpha/strafe_activate)。
    编译验证: robot_bringup 包 catkin_make 通过，chassis_corrector_node 链接成功。

[2026-09-02] 修复手柄回中后仍持续运动

    joy_repeat_node.cpp:
        * 修复松开使能键或摇杆回中后只清零缓存、不发布零速的问题。
        * 恢复原有行为：非零速度按 autorepeat_rate（默认20Hz）持续发布。
        * 从非零变为零时只发送一次停车指令，之后不持续刷零速。
        * 手柄回中/松开使能键后，零速立即经 cmd_vel_raw -> laser_safety_node -> cmd_vel 发送给底盘。
    laser_safety_node.cpp:
        * 保留 0.5 秒输入超时作为手柄/通信断链兜底，不再依赖该延时实现正常停车。
        * 雷达避障仍只抑制朝向障碍的对应线速度分量，前后安全距离0.20m、左右安全距离0.15m。
    验证: catkin_make --pkg robot_bringup 通过；重启 bringup_auto.service 后无手柄操作时 /cmd_vel 持续输出全零。

[2026-09-02] 开机自启加入激光安全避障（容错降级）（本轮）

    bringup_auto.launch 升级为开机自启版"桥+手柄+雷达+安全避障":
        * 新增 include lidar_scan.launch（雷达驱动）。
        * 新增 include joystick.launch（cmd_vel_topic=cmd_vel_raw）。
        * 新增 laser_safety_node（订阅 cmd_vel_raw + /scan，过滤后发 cmd_vel）。
        * 容错设计: 雷达节点 respawn=true（接触不好自动重连）；laser_safety_node 雷达无数据时透传 cmd_vel_raw -> cmd_vel，退化为纯遥控。
        * 主链路（桥+手柄）不依赖雷达，雷达失败不影响开机自启与遥控。
    lidar_scan.launch (Lidar_ROS1_Driver):
        * 雷达节点加 respawn="true" respawn_delay="3"，掉线/接触不好时自动重连。
    关于"雷达失败是否导致开不了机": 不会。roslaunch 主进程不因单节点失败退出；laser_safety_node 内部容错透传；systemd 不会触发重启循环。
    launch 语法校验: roslaunch --files / --dump-params 通过。

[2026-09-02] bringup 升级为全传感器+遥控+激光安全避障入口（本轮）

    bringup.launch 重构为"全传感器驱动 + 手柄遥控 + 激光安全避障"完整入口:
        * 新增 include joystick.launch（手柄输出到 cmd_vel_raw，交由安全节点过滤）。
        * 新增 laser_safety_node 节点（订阅 cmd_vel_raw + /scan，过滤后发 cmd_vel）。
        * 相比 stm32.launch（仅桥+手柄）更全：桥+手柄+雷达+摄像头+TF+安全避障。
    新增 laser_safety_node.cpp (robot_bringup/src):
        * 话题链路: joy_repeat_node -> cmd_vel_raw -> [laser_safety_node] -> cmd_vel -> stm32_bridge。
        * 将 360° 扫描按机器人坐标系分四象限（前/后/左/右），取每象限最小距离。
        * 前后安全距离 0.20m，左右安全距离 0.15m（可参数配置）。
        * 线性减速带: 距离在 [safe, safe*slow_factor(默认2.0)] 之间线性缩放速度，<safe 完全抑制该方向分量。
        * 只抑制朝向障碍的速度分量，远离障碍方向不受影响；旋转不限制（原地转不撞墙）。
        * 无 cmd_vel_raw 输入时不发 cmd_vel，不干扰决策状态机（人工优先，自动让权）。
    joystick.launch 参数化输出话题:
        * 新增 cmd_vel_topic 参数（默认 cmd_vel；bringup.launch 传入 cmd_vel_raw）。
        * stm32.launch 仍用默认 cmd_vel（纯调试，不过滤）。
    bringup_mapping.launch / bringup_localization.launch:
        * 去掉重复的 joystick.launch include（bringup.launch 已包含手柄）。
    编译验证: catkin_make --pkg robot_bringup 全部通过，laser_safety_node / joy_repeat_node / stm32_bridge 三节点均生成。

[2026-09-02] 手柄适配麦轮全向移动与持续发布（前一轮）

    joy_repeat_node.cpp (robot_bringup/src) 新增/重写:
        * 替代 teleop_twist_joy (0.1.3 不支持 autorepeat_rate)，自实现持续发送版手柄控制节点。
        * 麦轮全向移动映射: 左摇杆前后 -> vx, 左摇杆左右 -> vy (横向平移), 右摇杆左右 -> vth (原地转向)。
        * 使能键 R1 (Button 7) 按住时按 autorepeat_rate (默认 20Hz) 持续下发速度；松开立即停车。
        * 仅当有非零速度输入时才持续发送，速度为 0 时不发，避免无意义刷屏。
        * 参数化: enable_button / axis_vx / axis_vy / axis_vth / scale_vx / scale_vy / scale_vth / autorepeat_rate。
    joystick.launch 配套:
        * 启动 joy_node + joy_repeat_node，配置轴映射与速度限制 (scale_vx=0.8, scale_vy=0.5, scale_vth=0.5)。
    CMakeLists.txt:
        * 新增 add_executable(joy_repeat_node ...) 编译目标。

[2026-06-04] launch 一键入口整理（本轮）

    新建 stm32_bridge.launch: 纯 STM32 桥（组件，供 include，不带手柄）。
    stm32.launch 改版: 调硬件 + 手柄遥控入口（桥 + 手柄）。
    bringup.launch 改为 include stm32_bridge.launch: 保持传感器全开但不起图，且不带入手柄。
    bringup_auto.launch 改 include stm32_bridge.launch: systemd 自启精简（桥+手柄）不重复。
    bringup_localization.launch 升级为比赛一键启动: bringup + joystick + 纯定位 + move_base + vision + decision(race)。
    waypoints_saver.py 增强: 启动时自动读取已存 vision_point.yaml 并发布 latched /vision_start_point，
        使比赛一键启动时无需再按手柄 B 键即可加载预备点。
    校验: 全部 13 个 launch XML 通过解析校验；vision_control/decision/navigation 三包编译通过。

[2026-06-04] V4.1 决策/视觉闭环构建（本轮）

    状态机完善 (decision/race_state_machine_node.cpp):
        * 新增 IDLE 态：等待 latched 预备点 /vision_start_point 与 move_base 就绪。
        * 实现导航启动：收到预备点后自动向 move_base 发送目标，前往预备点。
        * 视觉抢占：导航途中发现蓝纸即取消 Action 目标，切换视觉伺服。
        * 盲搜升级：SEARCHING_BLIND 改为订阅 /scan 做激光避障，横移方向距挡板 <30cm 自动反向，并加入盲搜超时兜底。
        * move_base 服务器等待改为非阻塞（3s 超时，防永久卡死）。
        * 依赖补充 sensor_msgs（LaserScan）。
    预备点发布 (robot_bringup/waypoints_saver.py):
        * 保存 yaml 后额外发布 latched /vision_start_point (PoseStamped)，供状态机读取发起导航，避免 C++ 直接读文件。
    视觉伺服增强 (vision_control/visual_servo_node.cpp):
        * 新增偏航角修正 angular.z，避免车头蛇形对准。
        * 加入 x/y/z 最大速度钳制与全部 PID 参数化（kp_x/kp_y/kp_yaw/target_area/max_*）。
    蓝色检测参数化 (vision_control/blue_detector_node.cpp):
        * HSV 上下限、min_area、morph_kernel 全部参数化，便于现场通过 rosparam 调试。
    导航修复 (navigation):
        * move_base.launch 增加 odom->odom_raw、cmd_vel->cmd_vel_nav 重映射及 controller/planner 频率。
        * TEB odom_topic 修正为 /odom_raw。
        * costmap_common 移除重复 inflation_radius，消除被 global(0.45)/local(0.2) 覆盖的歧义。
        * navigation/package.xml 补齐 teb_local_planner、costmap_2d 等运行时依赖。
    新增启动文件:
        * vision_control/launch/vision.launch（蓝纸检测+伺服）
        * decision/launch/race.launch（预备点保存+状态机）
        * navigation/launch/auto_race.launch（全自动比赛总入口）
    编译验证: vision_control / decision / navigation 三包 catkin_make 全部通过，无 error/warning。

[2026-04-27] 基于 READMEv4 的架构升级

    定位方案调整: 确定以 Google Cartographer 为核心定位方案，移除之前计划的 rf2o + AMCL 组合。
    底层通讯精简: stm32_bridge 维持 V3 版本的 10 字节精简协议（无 IMU），专供轮式里程计数据给 Cartographer 处理。
    TF 权限收回: 明确 stm32_bridge 默认不发布 odom -> base_link 的 TF，该权限完全移交给 Cartographer 节点。
    环境安装: 准备安装 ros-noetic-cartographer-ros。

[2026-04-28] URDF 整合与 TF 梳理

    模型加载与 TF 结合: 去掉了原来在 bringup.launch 的手动静态 TF（base_to_laser）。引入 SolidWorks 导出的 simulation.urdf 模型。
    状态发布器: bringup.launch 中集成拉起了 robot_state_publisher 与 joint_state_publisher。开机启动就会自动将 URDF 中车体外壳、四个麦轮、相机支架和雷达相对 base_link 的尺寸作为静态坐标系广播出去。
    防冲突检查: 验证了 URDF 的最底层父节点为 base_link，且只发布 base_link 之下的子代 TF，绝不会上犯 odom；这与 stm32_bridge（锁死 odom 发布）及后续 Cartographer（独占拥有发布 odom->base_link 控制权）闭环。

[2026-04-29] Cartographer V4 配置文件部署

    增加建图与纯定位脚本: 在 robot_bringup/config 目录下新建了 mapping.lua（建图用）和 localization.lua（比赛定位用）。为了适配只有轮式里程计且无IMU的STM32，强制启用了 use_odometry = true 且 use_imu_data = false。
    配置 TF: Lua 文件中指定了 published_frame = "base_link" 和 provide_odom_frame = true。Cartographer 成为 map -> odom 和 odom -> base_link 关系链的独裁者，彻底消灭可能导致乱飞的冲突。
    launch文件集成升级: 修改了 bringup.launch 以便通过 is_mapping:=true/false 动态切换建图还是导航，并且包含了将 Cartographer 数据转换为常规 SLAM 图象的 cartographer_occupancy_grid_node。

## [V4.0] - 之前版本
### 完成项
- 实现了 Cartographer 纯定位与建图的稳定运行。
- 完成了逻辑上的底盘串口协议 C++ 重写 (stm32_bridge)。
- 优化了 URDF 模型，消除了冗余的 TF 警告。
- 实现了手柄一键自动保存地图 (.pbstream) 脚本。

## [V4.1] - 2026-06-04
### 新增
- **导航模块 (Navigation)**: 针对麦克纳姆轮配置了 `move_base` 的 YAML 参数。创建了 `costmap_common_params.yaml`、`global_costmap_params.yaml`、`local_costmap_params.yaml` 和 `teb_local_planner_params.yaml`。将 `move_base` 输出的速度重映射至 `/cmd_vel_nav`，以便状态机统一调度。
- **视觉控制 (Vision Control)**: 升级了 `blue_detector_node`，采用动态且宽容的 HSV 阈值进行蓝色目标追踪。添加了形态学开闭运算（Open/Close）逻辑，用于消除噪点并填补蓝色块空洞。实现了目标中心点 (X,Y) 计算与面积占比估算。新增 `/rgb/blue_target_debug_img` 话题，在画面中实时覆盖绿色外接矩形和红色形心点。
- **决策决策机 (Decision State Machine)**: 使用 C++ 开发了 `race_state_machine_node` 逻辑架构。实现了导航速度与视觉伺服速度的多路复用和优先级切换逻辑。
- **全局架构**: 修复了所有 `CMakeLists.txt` 依赖冲突。成功通过 `catkin_make` 编译 `decision`、`vision_control` 和 `navigation` 三个 C++ 功能包。同步更新了项目 README 架构说明。

### 变更
- **避障优化**: 将局部代价图膨胀半径设为 `0.2`（方便钻小缝隙），全局代价图膨胀半径设为 `0.45`（确保全局路径更稳健）。
- **逻辑鲁棒性**: 在 C++ 代码中为 `SEARCHING_BLIND` 模式（盲搜逻辑）增加了变量作用域保护，确保目标丢失与重新锁定时的平滑过渡。

---

