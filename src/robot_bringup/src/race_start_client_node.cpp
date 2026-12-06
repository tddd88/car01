// 极简起跑客户端（C++ 版），用于把"一键起跑"的进程启动开销压到最低。
//
// 为什么需要 C++ 版：
//   Pi 4B 上 `python3 -c "import rospy"` 实测要 1.75s，而 roscpp 只需几十 ms。
//   原来的 bringup_go.launch 走的是 python 脚本，光进程启动就吃掉 1.7s；
//   再加上 roslaunch 自身（python import + 启动 server）约 3.3s，
//   实测端到端 5.39s，而真正的控制链路只有 987ms。
//
// 实测对比（同一台机器、同一个 bringup_armed 预热完成状态）：
//     roslaunch bringup_go.launch            5.39s
//     rosservice call /race/start            2.27s
//     本二进制（rosrun，纯 roscpp）          ~0.5s   <- 见 CHANGELOG P41
//
// 行为与 python 版保持一致：
//   * 调 /race/start（std_srvs/Trigger）
//   * 首枪 + 短重试（默认 2.0s，每 0.1s 一次），盖住 ready 心跳 1s 新鲜度窗口
//   * 成功打印 START OK，失败打印原因并以非零码退出
//   * 日志全 ASCII（现场 rosout.log 在非 UTF-8 locale 下中文会变 '?'）
#include <ros/ros.h>
#include <std_srvs/Trigger.h>

int main(int argc, char** argv) {
  ros::init(argc, argv, "race_start_client_cpp");
  ros::NodeHandle pnh("~");

  double timeout = 2.0, interval = 0.1;
  std::string service = "/race/start";
  pnh.param("retry_timeout", timeout, 2.0);
  pnh.param("retry_interval", interval, 0.1);
  pnh.param("service", service, std::string("/race/start"));
  if (interval <= 0.0) interval = 0.1;

  // 服务发现：预热已完成时它早就存在，通常一次就成功。
  if (!ros::service::waitForService(service, ros::Duration(5.0))) {
    ROS_ERROR("[race_go] service %s not available. "
              "Is bringup_armed.launch running?", service.c_str());
    return 1;
  }

  ros::ServiceClient client = ros::service::createClient<std_srvs::Trigger>(service);
  std_srvs::Trigger srv;
  // 注意：ros::WallTime 只能与 WallDuration 相加（与 WallTime+Duration 不等价，
  // 后者在编译期就报 no match for operator+）。
  const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(timeout);
  int attempts = 0;
  std::string last = "no attempt";

  while (ros::ok()) {
    ++attempts;
    if (client.call(srv)) {
      if (srv.response.success) {
        ROS_INFO("[race_go] START OK after %d attempt(s): %s",
                 attempts, srv.response.message.c_str());
        return 0;
      }
      last = srv.response.message;
    } else {
      last = "service call failed";
    }
    if (ros::WallTime::now() >= deadline) break;
    ros::WallDuration(interval).sleep();
  }

  ROS_ERROR("[race_go] START FAILED after %d attempt(s): %s",
            attempts, last.c_str());
  return 1;
}
