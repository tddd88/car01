#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <vision_control/parameters.h>
#include <algorithm>

class BlueDetector {
public:
    BlueDetector() : private_nh_("~"), it_(nh_) {
        using vision_control::parameter;
        const std::string topic = parameter(private_nh_, nh_, "image_topic", std::string("/usb_cam/image_raw"));
        image_sub_ = it_.subscribe(topic, 1, &BlueDetector::imageCb, this);
        legacy_pub_ = nh_.advertise<geometry_msgs::Point>("/blue_target", 1);
        target_pub_ = nh_.advertise<geometry_msgs::Vector3Stamped>("/vision/target", 1);
        debug_pub_ = it_.advertise("/rgb/blue_target_debug_img", 1);
        low_h_ = parameter(private_nh_, nh_, "hsv_low_h", 90);
        high_h_ = parameter(private_nh_, nh_, "hsv_high_h", 130);
        low_s_ = parameter(private_nh_, nh_, "hsv_low_s", 80);
        high_s_ = parameter(private_nh_, nh_, "hsv_high_s", 255);
        low_v_ = parameter(private_nh_, nh_, "hsv_low_v", 50);
        high_v_ = parameter(private_nh_, nh_, "hsv_high_v", 255);
        min_area_ = parameter(private_nh_, nh_, "min_area", 300);
        morph_kernel_ = parameter(private_nh_, nh_, "morph_kernel", 5);
        // 终点是"长边竖直摆放"的 A4 纸，用外接框宽高比(w/h)剔除横幅、纸屑、蓝色杂物。
        // A4 竖放理论值 210/297≈0.707；车体相对纸有偏航/俯仰时外接框会变宽，
        // 近距离俯视还会压扁竖向尺寸，故上限放到 1.25（接近正方形仍接受）。
        // 下限放到 0.30：窗光把纸的右半边冲淡时，掩码只覆盖一部分，
        // 外接框会明显变窄（实测中段丢检的主因之一），留够容忍度。
        min_aspect_ = parameter(private_nh_, nh_, "min_aspect_ratio", 0.30);
        max_aspect_ = parameter(private_nh_, nh_, "max_aspect_ratio", 1.25);
        // 外接框填充率(轮廓面积/框面积)，剔除蓝色边框、断续条纹等中空结构。
        min_fill_ = parameter(private_nh_, nh_, "min_fill_ratio", 0.45);
        // 被白板横缝/反光条切开的同一张纸，两块之间的最大间隙(相对较小块短边)。
        merge_gap_ratio_ = parameter(private_nh_, nh_, "merge_gap_ratio", 0.60);
        // 区域级颜色校验：地砖/白板反光在像素级可能混进蓝色区间（饱和度低），
        // 但整块区域的平均饱和度远低于真实蓝纸。用区域均值做二次把关，
        // 好处是像素阈值可以保持宽松（保证纸的掩码完整），又不会被反光骗到。
        min_mean_saturation_ = parameter(private_nh_, nh_, "min_mean_saturation", 100.0);
        // ---- 跟踪记忆 / 邻域放宽复检 ----
        // 现象：某些固定位置，只是人走过（自动曝光/白平衡跳变），目标就整段丢失。
        // 单帧判据必然在边界上抖动，靠继续放宽阈值只会引入反光误检。
        // 做法：严格检测失败时，若最近 track_memory_time 内刚锁定过目标，
        //       就在它外扩 roi_expand_ratio 的邻域内用放宽阈值复检一次。
        //       目标几十毫秒前就在那里，几何先验足够强，颜色判据可以松一点。
        track_memory_time_ = parameter(private_nh_, nh_, "track_memory_time", 0.8);
        roi_expand_ratio_ = parameter(private_nh_, nh_, "roi_expand_ratio", 0.80);
        relaxed_area_ratio_ = parameter(private_nh_, nh_, "relaxed_area_ratio", 0.35);
        relaxed_fill_ratio_ = parameter(private_nh_, nh_, "relaxed_fill_ratio", 0.50);
        aspect_slack_ = parameter(private_nh_, nh_, "relaxed_aspect_slack", 0.30);
        relaxed_saturation_drop_ = parameter(private_nh_, nh_, "relaxed_saturation_drop", 35.0);
        relaxed_merge_gap_scale_ = parameter(private_nh_, nh_, "relaxed_merge_gap_scale", 2.0);
        relaxed_slack_s_ = parameter(private_nh_, nh_, "relaxed_slack_s", 30);
        relaxed_slack_v_ = parameter(private_nh_, nh_, "relaxed_slack_v", 20);
        // 连续放宽复检的帧数上限：超过说明目标可能已不是那张纸，交回重搜。
        max_relaxed_frames_ = parameter(private_nh_, nh_, "max_relaxed_frames", 20);
        // ---- 远端分级检测 ----
        // 现象：纸在 3m 外大角度侧视时，320x240 下只有约 9x16 像素。
        //   * min_area(300) 直接拒掉；morph_kernel=5 的开运算还会把它腐蚀掉；
        //   * 70 度侧视时 A4 理论宽高比只剩 0.24，低于 min_aspect(0.30)。
        // 远端只要求"竖直细条 + 强饱和 + 时序稳定"：
        //   远处无法判断是不是 A4，但能判断"这是一根竖着的、颜色很纯的蓝条"，
        //   靠连续多帧出现在同一位置排除噪点。
        far_enable_ = parameter(private_nh_, nh_, "far_detection", true);
        far_min_area_ = parameter(private_nh_, nh_, "far_min_area", 90);
        far_min_width_ = parameter(private_nh_, nh_, "far_min_width", 4);
        far_vshape_ = parameter(private_nh_, nh_, "far_vshape_ratio", 1.40);
        far_min_fill_ = parameter(private_nh_, nh_, "far_min_fill_ratio", 0.55);
        far_kernel_size_ = parameter(private_nh_, nh_, "far_morph_kernel", 3);
        far_slack_s_ = parameter(private_nh_, nh_, "far_slack_s", 20);
        far_slack_v_ = parameter(private_nh_, nh_, "far_slack_v", 15);
        far_min_mean_saturation_ =
            parameter(private_nh_, nh_, "far_min_mean_saturation", 120.0);
        far_confirm_frames_ = parameter(private_nh_, nh_, "far_confirm_frames", 3);
        far_track_radius_ = parameter(private_nh_, nh_, "far_track_radius", 8.0);
        // 画面顶部区域过滤：中心归一化 y < 本值的目标直接丢弃（不发布）。
        // 终点蓝纸在画面中部偏下，顶部 30% 内的蓝色多为天花板灯/高处标识。
        // 1.0 = 关闭本过滤。
        // 2026-12-04：0.15 -> 0.20。比赛现场新增一个蓝色横幅（位于高处），
        // 实测两次未误检；再上移 5% 画面高度当作余量，
        // 让“顶部 20% 以上”才算可疑区域，给横幅多留一点安全边界。
        max_center_y_ratio_ = parameter(private_nh_, nh_, "max_center_y_ratio", 0.20);
        // 已锁定目标绕过顶部过滤的帧数门限：连续发布达此帧数后不再过滤。
        // 0 = 关闭绕过（总是过滤）；建议 3~8（15fps 下 0.2~0.5s）。
        filter_bypass_frames_ = parameter(private_nh_, nh_, "filter_bypass_frames", 5);
        if (low_h_ < 0 || high_h_ > 179 || low_h_ > high_h_ ||
            low_s_ < 0 || high_s_ > 255 || low_s_ > high_s_ ||
            low_v_ < 0 || high_v_ > 255 || low_v_ > high_v_ ||
            min_area_ < 0 || morph_kernel_ < 1 || morph_kernel_ > 31 ||
            !(min_aspect_ > 0.0) || !(max_aspect_ >= min_aspect_) || max_aspect_ > 3.0 ||
            !(min_fill_ > 0.0) || min_fill_ > 1.0 ||
            !(merge_gap_ratio_ >= 0.0) || merge_gap_ratio_ > 2.0 ||
            !(min_mean_saturation_ > 0.0) || min_mean_saturation_ > 255.0 ||
            !(track_memory_time_ >= 0.0) || !(roi_expand_ratio_ >= 0.0) || roi_expand_ratio_ > 3.0 ||
            !(relaxed_area_ratio_ > 0.0) || relaxed_area_ratio_ > 1.0 ||
            !(relaxed_fill_ratio_ > 0.0) || relaxed_fill_ratio_ > 1.0 ||
            !(aspect_slack_ >= 0.0) || aspect_slack_ > 0.9 ||
            !(relaxed_saturation_drop_ >= 0.0) || relaxed_merge_gap_scale_ <= 0.0 ||
            relaxed_slack_s_ < 0 || relaxed_slack_v_ < 0 || max_relaxed_frames_ < 0 ||
            !(far_min_area_ >= 0.0) || !(far_min_width_ >= 1.0) || !(far_vshape_ > 1.0) ||
            !(far_min_fill_ > 0.0) || far_min_fill_ > 1.0 ||
            far_kernel_size_ < 1 || far_kernel_size_ > 15 || far_kernel_size_ % 2 == 0 ||
            far_slack_s_ < 0 || far_slack_v_ < 0 ||
            !(far_min_mean_saturation_ > 0.0) || far_min_mean_saturation_ > 255.0 ||
            far_confirm_frames_ < 1 || !(far_track_radius_ >= 0.0) || far_track_radius_ > 100.0 ||
            !(max_center_y_ratio_ >= 0.0) || max_center_y_ratio_ > 1.0 ||
            filter_bypass_frames_ < 0) {
            throw std::runtime_error("蓝色 HSV/面积/宽高比/形态学参数无效，拒绝启动检测");
        }
        kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(morph_kernel_, morph_kernel_));
        // 竖直方向更强的闭运算核：专门缝合白板横缝造成的上下断裂，同时不做横向膨胀，
        // 避免把并排的蓝色杂物粘成一条"伪纸"。1 表示关闭该级（退化为单级闭运算）。
        const int vertical_close = std::max(1, morph_kernel_ * 3);
        vertical_kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(1, vertical_close));
        // 远端专用闭运算核：尺寸小且偏竖直，既能填平细条上的反光断点，
        // 又不会像 5x5 那样把只有几像素宽的远端蓝条腐蚀掉。
        far_kernel_ = cv::getStructuringElement(cv::MORPH_RECT,
                                                cv::Size(far_kernel_size_, far_kernel_size_ * 2));
        ROS_INFO("蓝色检测输入 %s，HSV=[%d,%d]/[%d,%d]/[%d,%d] min_area=%d 宽高比=[%.2f,%.2f] 填充率>=%.2f 平均饱和度>=%.0f 竖缝合并=%dpx",
                 topic.c_str(), low_h_, high_h_, low_s_, high_s_, low_v_, high_v_, min_area_,
                 min_aspect_, max_aspect_, min_fill_, min_mean_saturation_, vertical_close);
        ROS_INFO("远端分级：%s 面积>=%.0f 宽>=%.0f 高宽比>=%.2f 填充>=%.2f 饱和度>=%.0f 核=%dx%d 确认=%d帧/%.0fpx",
                 far_enable_ ? "启用" : "关闭", far_min_area_, far_min_width_, far_vshape_,
                 far_min_fill_, far_min_mean_saturation_, far_kernel_size_, far_kernel_size_ * 2,
                 far_confirm_frames_, far_track_radius_);
    }

    void imageCb(const sensor_msgs::ImageConstPtr& msg) {
        cv_bridge::CvImagePtr image;
        try { image = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8); }
        catch (const cv_bridge::Exception& error) {
            ROS_ERROR_THROTTLE(1.0, "图像转换失败: %s", error.what()); return;
        }
        if (image->image.empty()) return;
        const ros::Time now = ros::Time::now();
        cv::Mat hsv;
        cv::cvtColor(image->image, hsv, cv::COLOR_BGR2HSV);

        // ---- 第 1 遍：严格判据 ----
        cv::Rect best_box;
        double mean_s = 0.0;
        DetectionStats stats;
        bool found = detect(hsv, now, cv::Rect(), false, &best_box, &stats, &mean_s);
        bool relaxed = false;

        // ---- 第 2 遍：跟踪记忆邻域放宽复检 ----
        // 只在"刚才还在、现在突然没了"且尚未超过连续放宽帧数时启用，
        // 避免在真正离开视野后还硬撑。
        if (!found && !last_box_.empty()) {
            const double since = (now - last_seen_).toSec();
            const bool memory_ok = track_memory_time_ > 0.0 && since <= track_memory_time_;
            if (memory_ok && relaxed_frames_ < max_relaxed_frames_) {
                found = detect(hsv, now, expand(last_box_), true, &best_box, &stats, &mean_s);
                relaxed = found;
            }
        }
        // ---- 第 3 遍：远端分级（竖直细蓝条 + 时序确认）----
        // 3m 外大角度侧视时纸只有几十像素，A4 的宽高比/面积判据都不适用。
        // 改为找"竖直、强饱和、连续多帧出现在同一位置"的细蓝条。
        bool far_mode = false;
        if (!found && far_enable_) {
            cv::Rect far_box;
            double far_mean_s = 0.0;
            if (detectFar(hsv, now, &far_box, &far_mean_s)) {
                best_box = far_box; mean_s = far_mean_s;
                found = true; far_mode = true;
            }
        }
        if (found) {
            last_box_ = best_box;
            last_seen_ = now;
            if (far_mode) { relaxed_frames_ = 0; }
            else if (relaxed) ++relaxed_frames_; else relaxed_frames_ = 0;
        } else if ((now - last_seen_).toSec() > track_memory_time_) {
            // 记忆过期：彻底丢弃上一次位置，之后必须重新严格检出。
            last_box_ = cv::Rect();
            relaxed_frames_ = 0;
            far_hits_ = 0;
            // 已确认计数同步清零：目标真的离开视野后，
            // 顶部区域过滤必须重新生效，否则远处天花板灯会被当作已锁定目标。
            confirmed_hits_ = 0;
        }

        if (found) {
            const cv::Mat roi = mask_(best_box);
            const cv::Moments moments = cv::moments(roi);
            if (moments.m00 > 0.0) {
                const double area_px = moments.m00 / 255.0;
                const double x = best_box.x + moments.m10 / moments.m00;
                const double y = best_box.y + moments.m01 / moments.m00;
                const double ny = y / image->image.rows;
                // 2026-11-27：画面顶部区域过滤 —— 但**已锁定的目标要绕过**。
                //
                // 为什么需要绕过（实测踩过）：车接近终点时蓝纸在画面里不断上移，
                // 到很近时会跑进顶部区域被过滤掉 -> 目标消失 -> VISUAL 退出
                // -> 状态机回 SEARCHING 又开始转圈（"到达终点后又开始转"）。
                //
                // 判别方式：连续发布成功的帧数 confirmed_hits_。
                //   < filter_bypass_frames（默认 5）：新目标，允许过滤
                //   >= 该值：已确认并持续跟踪的目标，绕过滤（纸自然上移是正常现象）
                const bool locked_target = confirmed_hits_ >= filter_bypass_frames_;
                if (ny < max_center_y_ratio_ && !locked_target) {
                    ROS_INFO_THROTTLE(1.0,
                        "丢弃画面上部蓝色：中心 y=%.2f < 门限 %.2f（框 %dx%d，面积 %.0f，"
                        "已确认 %d 帧 < 绕过门限 %d）",
                        ny, max_center_y_ratio_, best_box.width, best_box.height, area_px,
                        confirmed_hits_, filter_bypass_frames_);
                    // 不发布，但仍画在调试图上（灰框）便于确认过滤是否合理。
                    cv::rectangle(image->image, best_box, cv::Scalar(128, 128, 128), 1);
                    debug_pub_.publish(image->toImageMsg());
                    return;
                }
                // 已被跟踪的目标若上移到顶部，属于"车已贴近纸"的正常现象，
                // 明确打一条日志便于现场确认绕过逻辑在工作。
                if (ny < max_center_y_ratio_ && locked_target) {
                    ROS_INFO_THROTTLE(2.0,
                        "已锁定目标上移至顶部区域(y=%.2f)，绕过滤继续发布（已确认 %d 帧）",
                        ny, confirmed_hits_);
                }
                ++confirmed_hits_;
                geometry_msgs::Vector3Stamped target;
                target.header = msg->header;  // 源采集时间不可替换成检测/重发时间。
                target.vector.x = x / image->image.cols;
                target.vector.y = ny;
                target.vector.z = area_px / (image->image.cols * image->image.rows);
                target_pub_.publish(target);
                geometry_msgs::Point legacy;
                legacy.x = target.vector.x; legacy.y = target.vector.y; legacy.z = target.vector.z;
                legacy_pub_.publish(legacy);
                const cv::Scalar color = far_mode ? cv::Scalar(255, 128, 0)      // 远端分级：橙框
                                                 : (relaxed ? cv::Scalar(0, 255, 255)  // 放宽复检：黄框
                                                            : cv::Scalar(0, 255, 0));  // 严格检出：绿框
                cv::rectangle(image->image, best_box, color, 2);
                cv::circle(image->image, cv::Point(x, y), 5, cv::Scalar(0, 0, 255), -1);
                if (far_mode) {
                    ROS_INFO_THROTTLE(1.0, "远端分级检出（距上次 %d 帧内，均值饱和度 %.0f，框 %dx%d）",
                                      far_hits_, mean_s, best_box.width, best_box.height);
                } else if (relaxed) {
                    ROS_INFO_THROTTLE(1.0, "跟踪记忆复检命中（连续 %d 帧，均值饱和度 %.0f）",
                                      relaxed_frames_, mean_s);
                }
            }
        } else {
            // 现场调参依据：区分"根本没蓝色"和"蓝色有但不合格"。
            // 严格失败时同时打印放宽复检的失败原因，判断该提哪一项阈值。
            ROS_INFO_THROTTLE(1.0,
                "无合格蓝纸：候选=%zu 面积不足=%d 宽高比不符=%d 填充率不足=%d 饱和度不足=%d"
                " | 放宽复检(候选=%zu 面积=%d 宽高比=%d 填充=%d 饱和度=%d)",
                stats.candidates, stats.area, stats.aspect, stats.fill, stats.saturation,
                stats.relaxed_candidates, stats.relaxed_area, stats.relaxed_aspect,
                stats.relaxed_fill, stats.relaxed_saturation);
        }
        // 保持原绿框/红质心调试图及源图像 header；压缩由 image_transport 提供。
        debug_pub_.publish(image->toImageMsg());
    }
private:
    // 候选连通域：外接框 + 轮廓面积。合并后 area 为各块之和，
    // 最终发布时改用掩码 ROI 上的矩重算，保证质心与面积只统计真正蓝色的像素。
    struct Candidate {
        cv::Rect box;
        double area = 0.0;
    };

    // 各判据的拒绝计数，用于现场判断该调哪一项（而不是盲调 HSV）。
    struct DetectionStats {
        size_t candidates = 0;
        int area = 0, aspect = 0, fill = 0, saturation = 0;
        size_t relaxed_candidates = 0;
        int relaxed_area = 0, relaxed_aspect = 0, relaxed_fill = 0, relaxed_saturation = 0;
    };

    // 放宽模式使用的阈值集合。严格模式就是默认参数本身，
    // 放宽模式只在"刚才还锁定着目标"的邻域内生效。
    struct Thresholds {
        double min_area = 0.0, min_fill = 0.0, min_aspect = 0.0, max_aspect = 0.0;
        double min_mean_saturation = 0.0, merge_gap_ratio = 0.0;
        int low_s = 0, low_v = 0;
    };

    Thresholds strictThresholds() const {
        Thresholds t;
        t.min_area = min_area_; t.min_fill = min_fill_;
        t.min_aspect = min_aspect_; t.max_aspect = max_aspect_;
        t.min_mean_saturation = min_mean_saturation_; t.merge_gap_ratio = merge_gap_ratio_;
        t.low_s = low_s_; t.low_v = low_v_;
        return t;
    }

    Thresholds relaxedThresholds() const {
        Thresholds t;
        // 面积/填充率按比例放松；宽高比两侧各放开 aspect_slack（0.30 -> 0.00~1.55）。
        t.min_area = min_area_ * relaxed_area_ratio_;
        t.min_fill = min_fill_ * relaxed_fill_ratio_;
        t.min_aspect = std::max(0.05, min_aspect_ - aspect_slack_);
        t.max_aspect = max_aspect_ + aspect_slack_;
        // 饱和度均值允许下降一截：自动曝光跳变时纸面确实会变淡，但它仍是唯一
        // 高饱和度的蓝色块，所以不能像反光那样降到很低。
        t.min_mean_saturation = std::max(20.0, min_mean_saturation_ - relaxed_saturation_drop_);
        t.merge_gap_ratio = merge_gap_ratio_ * relaxed_merge_gap_scale_;
        // 像素级 S/V 稍微松一点，找回被曝光变化冲淡的纸边。
        t.low_s = std::max(0, low_s_ - relaxed_slack_s_);
        t.low_v = std::max(0, low_v_ - relaxed_slack_v_);
        return t;
    }

    // 外扩 ROI（用于跟踪记忆复检），并裁剪到图像范围。
    cv::Rect expand(const cv::Rect& box) const {
        const int dx = static_cast<int>(box.width * roi_expand_ratio_);
        const int dy = static_cast<int>(box.height * roi_expand_ratio_);
        return cv::Rect(box.x - dx, box.y - dy, box.width + 2 * dx, box.height + 2 * dy);
    }

    // 核心检测：在 search_roi 非空时只在该区域内找（放宽复检），否则全图。
    // 结果写入成员 mask_（供主流程复用矩统计），返回是否检到，检出时填 best_box。
    bool detect(const cv::Mat& hsv, const ros::Time& now, const cv::Rect& search_roi,
                bool relaxed, cv::Rect* best_box, DetectionStats* stats, double* mean_s_out) {
        (void)now;
        const Thresholds th = relaxed ? relaxedThresholds() : strictThresholds();
        cv::Mat mask;
        cv::inRange(hsv, cv::Scalar(low_h_, th.low_s, th.low_v),
                    cv::Scalar(high_h_, high_s_, high_v_), mask);
        if (!search_roi.empty()) {
            // 邻域复检：先用外扩框裁掉其余区域，避免全图的蓝色杂物进来候选集。
            const cv::Rect clipped = search_roi & cv::Rect(0, 0, hsv.cols, hsv.rows);
            if (clipped.width > 0 && clipped.height > 0) {
                cv::Mat outside = cv::Mat::zeros(mask.size(), CV_8U);
                mask(clipped).copyTo(outside(clipped));
                mask = outside;
            }
        }
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel_);
        // 两级闭运算：方形核填平小洞/反光点，竖直核缝合白板横缝造成的上下断裂。
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel_);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, vertical_kernel_);
        mask_ = mask;

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        // 1) 先收集面积还有点希望的连通域（低于候选下限/4 的直接丢弃，省合并开销）。
        std::vector<Candidate> candidates;
        const double seed_area = th.min_area * 0.25;
        for (size_t i = 0; i < contours.size(); ++i) {
            const double area = cv::contourArea(contours[i]);
            if (area < seed_area) continue;
            const cv::Rect box = cv::boundingRect(contours[i]);
            if (box.width <= 0 || box.height <= 0) continue;
            candidates.push_back({box, area});
        }
        // 2) 合并被白板横缝/反光条切开的同一张纸。
        //    中距离时纸正好横跨白板接缝，上下两块各自窄而扁，宽高比必然超出上限，
        //    表现为"远处/近处能识别、中段丢检"。这里把垂直相邻且水平重叠的块
        //    拼回一张纸，再做宽高比/填充率判定。
        bool merged = true;
        while (merged && candidates.size() > 1) {
            merged = false;
            for (size_t i = 0; i < candidates.size() && !merged; ++i) {
                for (size_t j = i + 1; j < candidates.size() && !merged; ++j) {
                    if (!mergeable(candidates[i], candidates[j], th.merge_gap_ratio)) continue;
                    candidates[i].box |= candidates[j].box;
                    candidates[i].area += candidates[j].area;
                    candidates.erase(candidates.begin() + static_cast<long>(j));
                    merged = true;
                }
            }
        }
        // 3) 在"面积达标 + 竖放 A4 宽高比 + 填充率 + 区域平均饱和度"的候选里取面积最大者。
        //    只按面积取最大会让大面积蓝色杂物（衣服、袋子）顶替真正的终点纸。
        size_t n_cand = candidates.size();
        int rej_area = 0, rej_aspect = 0, rej_fill = 0, rej_sat = 0;
        double best_area = 0.0;
        int best_index = -1;
        double best_mean_s = 0.0;
        // 2026-11-30 新增：贴顶边裁切 + 已锁定目标 -> 放宽宽高比上限。
        //
        // 现场证据（一次跑车，4 次 VISUAL<->SEARCHING 抖动）：
        //     blue_detector 持续打印 "无合格蓝纸：候选=1 ... 宽高比不符=1"
        //     同时状态机打印 "VISUAL 视觉目标丢失" -> 回 SEARCHING 原地转
        // 即：**检测到了候选，却被宽高比判据丢掉，所以根本没发布**。
        //
        // 根因：aspect = box.width / box.height，正常竖放 A4 = 210/297 = 0.71，
        //   落在 [min_aspect 0.30, max_aspect 1.25] 内。
        //   但车贴近终点时，纸的上半部分被画面顶边切掉，
        //   可见区域只剩下半截 -> box.height 变小 -> aspect 变大 ->
        //   超过 1.25 被判"宽高比不符"。
        //   这不是误检，而是"车已贴近纸"的正常几何现象。
        //
        // 判别：box.y <= 1 说明框贴着画面顶边（被裁切）。
        //   只对**已锁定目标**（confirmed_hits_ >= filter_bypass_frames_，
        //   与顶部区域过滤用的是同一套锁定判据）放宽，不做全局放宽，
        //   避免顶部的蓝色杂物（灯带、高处标识）被误收。
        const bool locked_target = confirmed_hits_ >= filter_bypass_frames_;
        for (size_t i = 0; i < candidates.size(); ++i) {
            const Candidate& c = candidates[i];
            if (c.area <= th.min_area) { ++rej_area; continue; }
            const double aspect = static_cast<double>(c.box.width) / c.box.height;
            const bool clipped_top = (c.box.y <= 1);
            const double max_aspect_eff =
                (clipped_top && locked_target) ? std::max(th.max_aspect, 3.0) : th.max_aspect;
            if (aspect < th.min_aspect || aspect > max_aspect_eff) { ++rej_aspect; continue; }
            const double fill = c.area / (static_cast<double>(c.box.width) * c.box.height);
            if (fill < th.min_fill) { ++rej_fill; continue; }
            // 区域级校验：只看"落在外接框内的蓝色像素"的平均饱和度。
            // 地砖/白板反光即使是低饱和度蓝，均值也远低于实心蓝纸（实测 >150）。
            const double mean_s = meanSaturation(hsv(c.box), mask(c.box));
            if (mean_s < th.min_mean_saturation) { ++rej_sat; continue; }
            if (c.area > best_area) { best_area = c.area; best_index = static_cast<int>(i); best_mean_s = mean_s; }
        }
        if (stats) {
            if (relaxed) {
                stats->relaxed_candidates = n_cand; stats->relaxed_area = rej_area;
                stats->relaxed_aspect = rej_aspect; stats->relaxed_fill = rej_fill;
                stats->relaxed_saturation = rej_sat;
            } else {
                stats->candidates = n_cand; stats->area = rej_area;
                stats->aspect = rej_aspect; stats->fill = rej_fill; stats->saturation = rej_sat;
            }
        }
        if (best_index < 0) return false;
        *best_box = candidates[best_index].box;
        if (mean_s_out) *mean_s_out = best_mean_s;
        return true;
    }

    // 远端分级检测：只认"竖直、细、强饱和"的蓝条。
    // 与主检测的区别（都是为了让 3m 外的 9x16 像素纸能被看到）：
    //   * 小核闭运算（默认 3x3）：5x5 开运算会把细条腐蚀没
    //   * 不做开运算：远处噪声本来就少，腐蚀反而杀死目标
    //   * 面积下限 90（约 9x10 像素）
    //   * 只判"高/宽 >= far_vshape_ratio"，不判 A4 的 0.707 宽高比
    //     （70 度侧视时真实宽高比只有 0.24，任何 A4 判据都不成立）
    //   * 强饱和要求（默认 120）：远端像素少，靠颜色纯度弥补形状信息缺失
    //   * 时序确认：必须在上一帧位置附近连续出现 far_confirm_frames 帧，
    //     单帧噪点（反光、屏幕像素）无法凑够帧数
    bool detectFar(const cv::Mat& hsv, const ros::Time& now, cv::Rect* box, double* mean_s_out) {
        cv::Mat mask;
        cv::inRange(hsv, cv::Scalar(low_h_, std::max(0, low_s_ - far_slack_s_),
                                    std::max(0, low_v_ - far_slack_v_)),
                    cv::Scalar(high_h_, high_s_, high_v_), mask);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, far_kernel_);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::Rect best;
        double best_area = 0.0, best_sat = 0.0;
        for (size_t i = 0; i < contours.size(); ++i) {
            const cv::Rect candidate = cv::boundingRect(contours[i]);
            if (candidate.width < far_min_width_) continue;
            if (candidate.height < far_vshape_ * candidate.width) continue;
            const double area = cv::contourArea(contours[i]);
            if (area < far_min_area_ || area <= best_area) continue;
            const double fill = area / (static_cast<double>(candidate.width) * candidate.height);
            if (fill < far_min_fill_) continue;
            const double sat = meanSaturation(hsv(candidate), mask(candidate));
            if (sat < far_min_mean_saturation_) continue;
            best = candidate; best_area = area; best_sat = sat;
        }
        if (best.width <= 0) { far_hits_ = 0; return false; }

        // 时序确认：与上一帧远端框中心距离在 far_track_radius_ 像素内才算同一目标。
        const cv::Point2d c(best.x + best.width * 0.5, best.y + best.height * 0.5);
        const bool same_target = far_pending_ &&
            std::hypot(c.x - far_center_.x, c.y - far_center_.y) <= far_track_radius_;
        far_hits_ = same_target ? far_hits_ + 1 : 1;
        far_pending_ = true; far_center_ = c; far_last_time_ = now;
        if ((now - far_first_time_).toSec() > track_memory_time_ || !same_target)
            far_first_time_ = now;
        if (far_hits_ < far_confirm_frames_) return false;

        *box = best;
        if (mean_s_out) *mean_s_out = best_sat;
        return true;
    }

    // 判断两块是否属于"被横向缝隙切开的同一张纸"：
    //   * 水平方向必须有明显重叠（重叠量 >= 较窄块宽度的 45%）；
    //   * 垂直方向必须"上下相邻但不重叠"；
    //   * 间隙上限 = (两块高度之和) * gap_ratio。
    //     用"高度之和"而不是"较矮块高度"：反光/白缝会吃掉的中间带常常比碎片本身还高，
    //     按较矮块算永远合不上，这正是"中段丢检"的直接原因。
    //   * 只做垂直缝合，不做左右任意合并，避免把一排不相干的蓝色物体串成一张纸；
    //     合并后仍要过面积/宽高比/填充率，误合并会被后续判据挡掉。
    bool mergeable(const Candidate& a, const Candidate& b, double gap_ratio) const {
        if (gap_ratio <= 0.0) return false;
        const int overlap_x = std::min(a.box.x + a.box.width, b.box.x + b.box.width) -
                              std::max(a.box.x, b.box.x);
        if (overlap_x <= 0) return false;
        const double min_width = std::min(a.box.width, b.box.width);
        if (min_width <= 0 || overlap_x < 0.45 * min_width) return false;
        // 垂直间隙：上块的底边到下块的顶边（谁在上面都算）。
        const int gap = a.box.y < b.box.y ? b.box.y - (a.box.y + a.box.height)
                                          : a.box.y - (b.box.y + b.box.height);
        if (gap < 0) return false;  // 已经重叠，交给形态学处理
        return static_cast<double>(gap) <= gap_ratio * (a.box.height + b.box.height);
    }

    // 掩码内像素的平均饱和度。用于区域级反光过滤：
    // 像素级 HSV 阈值必须放宽才能保住被窗光冲淡的纸边，但放宽后地砖/白板反光
    // 也会混进蓝色区间。反光的特征是"低饱和度"，整块区域一平均就露馅。
    static double meanSaturation(const cv::Mat& hsv_roi, const cv::Mat& mask_roi) {
        double sum = 0.0;
        int count = 0;
        for (int y = 0; y < hsv_roi.rows; ++y) {
            const cv::Vec3b* hsv_row = hsv_roi.ptr<cv::Vec3b>(y);
            const uchar* mask_row = mask_roi.ptr<uchar>(y);
            for (int x = 0; x < hsv_roi.cols; ++x) {
                if (mask_row[x] == 0) continue;
                sum += hsv_row[x][1];  // H,S,V 中的 S
                ++count;
            }
        }
        return count > 0 ? sum / count : 0.0;
    }

    ros::NodeHandle nh_, private_nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;
    ros::Publisher legacy_pub_, target_pub_;
    image_transport::Publisher debug_pub_;
    cv::Mat kernel_, vertical_kernel_;
    // 远端专用小核：5x5 开运算会腐蚀掉 3m 外只有几像素宽的蓝条。
    cv::Mat far_kernel_;
    // 最近一次 detect() 生成的掩码；主流程用它在外接框内做矩统计。
    cv::Mat mask_;
    int low_h_, high_h_, low_s_, high_s_, low_v_, high_v_, min_area_, morph_kernel_;
    double min_aspect_, max_aspect_, min_fill_, merge_gap_ratio_, min_mean_saturation_;
    // 跟踪记忆相关状态
    cv::Rect last_box_;
    ros::Time last_seen_;
    int relaxed_frames_ = 0;
    // 远端分级时序确认状态
    bool far_pending_ = false;
    cv::Point2d far_center_;
    ros::Time far_last_time_, far_first_time_;
    int far_hits_ = 0;
    bool far_enable_;
    double far_min_area_, far_min_width_, far_vshape_, far_min_fill_;
    int far_kernel_size_, far_slack_s_, far_slack_v_, far_confirm_frames_;
    double far_min_mean_saturation_, far_track_radius_;
    // 画面顶部过滤门限（归一化 y）；1.0 = 关闭。
    double max_center_y_ratio_ = 0.20;   // 2026-12-04：0.15 -> 0.20（现场蓝色横幅余量）
    // 已锁定目标绕过过滤的帧数门限；0 = 关闭绕过。
    int filter_bypass_frames_ = 5;
    // 连续成功发布的帧数；用于判定“已锁定目标”。
    int confirmed_hits_ = 0;
    double track_memory_time_, roi_expand_ratio_, relaxed_area_ratio_, relaxed_fill_ratio_;
    double aspect_slack_, relaxed_saturation_drop_, relaxed_merge_gap_scale_;
    int relaxed_slack_s_, relaxed_slack_v_, max_relaxed_frames_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "blue_detector_node");
    try { BlueDetector detector; ros::spin(); }
    catch (const std::exception& error) { ROS_FATAL("%s", error.what()); return 1; }
    return 0;
}
