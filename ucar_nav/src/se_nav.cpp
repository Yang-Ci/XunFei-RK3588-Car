#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <std_srvs/Empty.h>
#include <std_srvs/SetBool.h>
#include <clocale>
#include <string>

namespace {
// 回调和航点流程只在同一线程中通过 spinOnce 调度。
ros::Publisher nav_pub, sim_pub, audio_pub, waypoint_pub, light_pub, vel_pub;
ros::ServiceClient clear_costmaps, enable_line;
std::string nav_result, room, light;
bool awake = false, speech_done = false, sim_done = false, audio_done = false;

void onWakeup(const std_msgs::Bool& msg) { awake = awake || msg.data; }
void onSpeech(const std_msgs::Bool& msg) { speech_done = msg.data; }
void onSimulation(const std_msgs::String& msg) { sim_done = (msg.data == "done"); }
void onRoom(const std_msgs::String& msg) { room = msg.data; }
void onAudio(const std_msgs::Bool& msg) { audio_done = msg.data; }
void onLight(const std_msgs::String& msg) { light = msg.data; }
void onNavigation(const std_msgs::String& msg) { nav_result = msg.data; }

template <typename Predicate>
bool waitFor(Predicate ready, double timeout_seconds = 0.0) {
    const auto start = ros::WallTime::now();
    while (ros::ok()) {
        ros::spinOnce();
        if (ready()) return ros::ok();
        if (timeout_seconds > 0 && (ros::WallTime::now() - start).toSec() >= timeout_seconds)
            return false;
        ros::WallDuration(0.05).sleep();
    }
    return false;
}

bool navigate(int waypoint) {
    std_msgs::String goal;
    goal.data = std::to_string(waypoint);
    for (int attempt = 1; attempt <= 3 && ros::ok(); ++attempt) {
        if (!waitFor([] { return nav_pub.getNumSubscribers() > 0; }, 15.0)) {
            ROS_ERROR("未连接到航点导航服务");
            return false;
        }
        nav_result.clear();
        nav_pub.publish(goal);
        // 运动中的目标由 WaterPlus / move_base 管理，收到结果前不能重发。
        if (!waitFor([] { return !nav_result.empty(); })) return false;
        if (nav_result == "done") {
            std_msgs::Int32 reached;
            reached.data = waypoint;
            waypoint_pub.publish(reached);
            ROS_INFO("到达航点 %d", waypoint);
            return true;
        }
        ROS_WARN("航点 %d 导航失败 (%d/3)", waypoint, attempt);
        if (attempt < 3) {
            std_srvs::Empty request;
            if (!clear_costmaps.call(request)) ROS_WARN("清除代价地图失败");
        }
    }
    return false;
}

bool runSimulation(double timeout) {
    sim_done = false;
    room.clear();
    std_msgs::String request;
    request.data = "start";
    sim_pub.publish(request);
    if (!waitFor([] { return sim_done; }, timeout)) {
        ROS_ERROR("等待 /simulation_done 超时，终止任务");
        return false;
    }
    // 房间和仿真结束来自不同话题，允许房间消息稍晚到达。
    if (!waitFor([] { return !room.empty(); }, 2.0)) {
        ROS_WARN("未收到房间反馈，跳过房间播报");
        return ros::ok();
    }
    audio_done = false;
    request.data = room;
    audio_pub.publish(request);
    if (!waitFor([] { return audio_done; }, timeout)) {
        ROS_ERROR("等待房间播报超时，终止任务");
        return false;
    }
    return true;
}

void adjustView(int attempt) {
    geometry_msgs::Twist cmd;
    switch (attempt % 4) {
        case 0: cmd.linear.x = 0.1; break;
        case 1: cmd.linear.x = -0.1; break;
        case 2: cmd.angular.z = 0.15; break;
        case 3: cmd.angular.z = -0.15; break;
    }
    vel_pub.publish(cmd);
    ros::WallDuration(0.4).sleep();
    vel_pub.publish(geometry_msgs::Twist());
    ros::WallDuration(0.2).sleep();
}

bool greenLight() {
    std_msgs::Bool start;
    start.data = true;
    for (int attempt = 0; attempt <= 5 && ros::ok(); ++attempt) {
        light.clear();
        light_pub.publish(start);
        if (!waitFor([] { return !light.empty(); }, 8.0)) {
            start.data = false;
            light_pub.publish(start);
            ROS_WARN("红绿灯检测超时，按红灯处理");
            return false;
        }
        if (light == "Green") return true;
        if (light == "Red") return false;
        if (attempt < 5) adjustView(attempt);
    }
    return false;
}

bool runMission(double timeout) {
    int waypoint = 1;
    while (ros::ok() && navigate(waypoint)) {
        switch (waypoint) {
            case 2:
                if (!waitFor([] { return speech_done; }, timeout)) {
                    ROS_ERROR("等待二维码播报超时，终止任务");
                    return false;
                }
                break;
            case 6:
                if (!runSimulation(timeout)) return false;
                break;
            case 7:
                waypoint = greenLight() ? 9 : 8;
                continue;
            case 8:
                // 红灯时原地复查，不重复发送移动目标或发布到达事件。
                while (ros::ok() && !greenLight()) ros::WallDuration(1.0).sleep();
                waypoint = 10;
                continue;
            case 9:
            case 10: {
                // 服务调用前同步传递入口，避免异步航点消息与巡线激活顺序不确定。
                ros::param::set("/line_follower/entry_waypoint", waypoint);
                std_srvs::SetBool enable;
                enable.request.data = true;
                if (!enable_line.call(enable) || !enable.response.success) {
                    ROS_ERROR("无法启动巡线，请检查 /line_follower/enable");
                    return false;
                }
                ROS_INFO("已切换至巡线");
                return true;
            }
        }
        ++waypoint;
    }
    return false;
}
}  // namespace

int main(int argc, char** argv) {
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "se_nav");
    ros::NodeHandle n, priv("~");
    bool wait_for_wakeup;
    double timeout;
    priv.param("wait_for_wakeup", wait_for_wakeup, true);
    priv.param("task_timeout", timeout, 120.0);
    if (!(timeout > 0.0)) {
        ROS_ERROR("task_timeout 必须为正数");
        return 1;
    }

    nav_pub = n.advertise<std_msgs::String>("/waterplus/navi_waypoint", 10);
    sim_pub = n.advertise<std_msgs::String>("/start_simulation", 10, true);
    audio_pub = n.advertise<std_msgs::String>("/play_audio_command", 10, true);
    waypoint_pub = n.advertise<std_msgs::Int32>("/current_waypoint", 10);
    light_pub = n.advertise<std_msgs::Bool>("/start_traffic_light_detection", 1);
    vel_pub = n.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
    auto wake_sub = n.subscribe("/wakeup_event", 1, onWakeup);
    auto light_sub = n.subscribe("/traffic_light_feedback", 1, onLight);
    auto nav_sub = n.subscribe("/waterplus/navi_result", 10, onNavigation);
    auto speech_sub = n.subscribe("/speech_done", 1, onSpeech);
    auto sim_sub = n.subscribe("/simulation_done", 1, onSimulation);
    auto room_sub = n.subscribe("/room_feedback", 1, onRoom);
    auto audio_sub = n.subscribe("/audio_played_done", 1, onAudio);
    clear_costmaps = n.serviceClient<std_srvs::Empty>("/move_base/clear_costmaps");
    enable_line = n.serviceClient<std_srvs::SetBool>("/line_follower/enable");

    if (wait_for_wakeup) {
        ROS_INFO("等待 /wakeup_event 唤醒");
        if (!waitFor([] { return awake; })) return 0;
    }
    return runMission(timeout) || !ros::ok() ? 0 : 1;
}
