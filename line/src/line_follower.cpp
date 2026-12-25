#include "lane_tracker.hpp"
#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <std_srvs/SetBool.h>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>

class LineFollower {
    ros::NodeHandle nh_, priv_{"~"};
    image_transport::ImageTransport it_{nh_};
    image_transport::Subscriber image_sub_;
    image_transport::Publisher debug_pub_;
    ros::Subscriber odom_sub_;
    ros::Publisher vel_, status_;
    ros::ServiceServer enable_;
    ros::WallTimer watchdog_;

    lane::Tracker tracker_;
    lane::Route route_;
    bool active_ = false, have_odom_ = false;
    std::string entry_, waypoint9_, waypoint10_, status_text_;
    double x_ = 0, y_ = 0, kp_, ki_, kd_, speed_, max_turn_, timeout_;
    int min_value_, max_sat_;
    double filtered_ = 0, integral_ = 0, last_turn_ = 0;
    ros::WallTime last_image_, last_odom_, last_pair_, last_control_;

    void status(const std::string& value) {
        if (value == status_text_) return;
        status_text_ = value;
        std_msgs::String msg;
        msg.data = value;
        status_.publish(msg);
        ROS_INFO("line_follower: %s", value.c_str());
    }

    void stop(const std::string& reason) {
        vel_.publish(geometry_msgs::Twist());
        integral_ = filtered_ = last_turn_ = 0;
        last_control_ = ros::WallTime();
        status(reason);
    }

    void start(const std::string& side) {
        tracker_.reset();
        route_.reset();
        route_.entry = side == "right" ? 1 : -1;
        active_ = true;
        have_odom_ = false;
        last_odom_ = last_pair_ = last_image_ = ros::WallTime();
        stop("acquiring");
        ROS_INFO("巡线入口 %s", side.c_str());
    }

    bool enable(std_srvs::SetBool::Request& req, std_srvs::SetBool::Response& res) {
        if (req.data && !active_) {
            int waypoint = 0;
            if (entry_ == "auto" && (!nh_.getParam("/line_follower/entry_waypoint", waypoint)
                                      || (waypoint != 9 && waypoint != 10))) {
                res.success = false;
                res.message = "expected entry waypoint 9 or 10";
                return true;
            }
            start(waypoint == 9 ? waypoint9_ : waypoint == 10 ? waypoint10_ : entry_);
        } else if (!req.data && active_) {
            active_ = false;
            stop("paused");
        }
        res.success = true;
        res.message = status_text_;
        return true;
    }

    void odom(const nav_msgs::Odometry::ConstPtr& msg) {
        if (!active_) return;
        const auto& q = msg->pose.pose.orientation;
        const auto& p = msg->pose.pose.position;
        double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
        if (!std::isfinite(yaw) || !std::isfinite(p.x) || !std::isfinite(p.y)) return;
        double ds = have_odom_ ? std::hypot(p.x - x_, p.y - y_) : 0;
        x_ = p.x;
        y_ = p.y;
        if (ds > 0.5) {
            active_ = false;
            stop("odom_jump");
            return;
        }
        have_odom_ = true;
        last_odom_ = ros::WallTime::now();
        route_.odometry(ds, yaw);
    }

    void checkTimeout(const ros::WallTimerEvent&) {
        if (!active_) return;
        const auto now = ros::WallTime::now();
        if ((now - last_image_).toSec() > timeout_ || (now - last_odom_).toSec() > timeout_) {
            stop("sensor_timeout");
            tracker_.reset();
        }
    }

    void control(const lane::Estimate& e, const ros::WallTime& now) {
        const bool fresh = last_control_.isZero();
        const double dt = fresh ? 0.033 : lane::clamp((now - last_control_).toSec(), 0.01, 0.15);
        last_control_ = now;
        const double previous = filtered_;
        filtered_ = fresh ? e.error : previous + (e.error - previous) * dt / (0.06 + dt);
        const double derivative = fresh ? 0 : (filtered_ - previous) / dt;
        integral_ = lane::clamp(integral_ + filtered_ * dt, -0.45, 0.45);
        const double turn = kp_ * filtered_ + ki_ * integral_ + kd_ * derivative;
        last_turn_ = lane::clamp(turn, -max_turn_, max_turn_);

        geometry_msgs::Twist cmd;
        cmd.angular.z = last_turn_;
        double scale = 1.0 - 0.65 * std::abs(last_turn_) / max_turn_;
        if (e.fork || e.paired < 4 || route_.stage == lane::Stage::Circle)
            scale = std::min(scale, 0.55);
        cmd.linear.x = speed_ * scale;
        vel_.publish(cmd);
    }

    void image(const sensor_msgs::ImageConstPtr& msg) {
        // 未接管时不能向 /cmd_vel 发送任何指令，包括零速度。
        if (!active_) return;
        const auto now = ros::WallTime::now();
        last_image_ = now;
        if (!have_odom_ || (now - last_odom_).toSec() > timeout_) {
            stop("waiting_odom");
            return;
        }
        cv::Mat hsv, mask;
        try {
            auto frame = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
            cv::cvtColor(frame->image, hsv, cv::COLOR_BGR2HSV);
            cv::inRange(hsv, cv::Scalar(0, 0, min_value_), cv::Scalar(180, max_sat_, 255), mask);
            cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat());
        } catch (const std::exception& ex) {
            ROS_ERROR_THROTTLE(1, "巡线图像无效: %s", ex.what());
            stop("image_error");
            return;
        }

        if (debug_pub_.getNumSubscribers() > 0)
            debug_pub_.publish(cv_bridge::CvImage(msg->header, sensor_msgs::image_encodings::MONO8, mask).toImageMsg());
        const auto e = tracker_.track(mask.data, mask.cols, mask.rows, int(mask.step[0]), route_.branch());
        route_.observe(e);
        if (route_.stage == lane::Stage::Finished || route_.stage == lane::Stage::Fault) {
            active_ = false;
            stop(route_.stage == lane::Stage::Finished ? "finished" : "ring_fault");
            return;
        }
        if (e.valid && e.paired >= 3) last_pair_ = now;
        const double age = (now - last_pair_).toSec();
        if (last_pair_.isZero() || age > 0.55) {
            tracker_.reset();
            stop("lost");
            return;
        }
        if (!e.valid) {
            // 全丢线只允许短时减速保持转向，随后停车，等待重新捕获双线。
            if (age <= 0.15 && !last_control_.isZero() && !e.stop_bar) {
                geometry_msgs::Twist slow;
                slow.linear.x = 0.25 * speed_;
                slow.angular.z = last_turn_;
                vel_.publish(slow);
            } else {
                stop("lost");
            }
            return;
        }
        if (route_.checkingFinish()) {
            stop("checking_finish");
            return;
        }
        status(route_.stage == lane::Stage::Circle ? "circle" :
               route_.stage == lane::Stage::Exit ? "exit" : "tracking");
        control(e, now);
    }

public:
    LineFollower() {
        std::string course;
        bool auto_start;
        priv_.param<std::string>("course", course, "province");
        priv_.param<std::string>("entry", entry_, "right");
        priv_.param<std::string>("waypoint_9", waypoint9_, "right");
        priv_.param<std::string>("waypoint_10", waypoint10_, "left");
        priv_.param("auto_start", auto_start, true);
        priv_.param("pid/kp", kp_, 1.8);
        priv_.param("pid/ki", ki_, 0.0);
        priv_.param("pid/kd", kd_, 0.04);
        priv_.param("speed/linear", speed_, 0.3);
        priv_.param("speed/angular_max", max_turn_, 1.0);
        priv_.param("vision/white_min", min_value_, 150);
        priv_.param("vision/saturation_max", max_sat_, 85);
        priv_.param("vision/near_width", tracker_.near_width, 0.58);
        priv_.param("vision/far_width", tracker_.far_width, 0.23);
        priv_.param("vision/top", tracker_.top, 0.40);
        priv_.param("vision/bottom", tracker_.bottom, 0.90);
        priv_.param("sensor_timeout_s", timeout_, 0.35);
        priv_.param("ring/start_m", route_.ring_start, 0.6);
        priv_.param("ring/exit_min_deg", route_.exit_min, 300.0);
        priv_.param("ring/target_deg", route_.exit_target, 360.0);
        priv_.param("finish_min_m", route_.finish_min, 1.0);
        route_.national = course == "national";
        if (entry_ != "left" && entry_ != "right" && (entry_ != "auto" || auto_start))
            throw std::invalid_argument("auto 入口仅用于航点接管模式");
        for (const auto& side : {waypoint9_, waypoint10_})
            if (side != "left" && side != "right") throw std::invalid_argument("入口应为 left 或 right");
        if ((!route_.national && course != "province") || !(max_turn_ > 0 && speed_ > 0 &&
            timeout_ > 0 && tracker_.top > 0 && tracker_.top < tracker_.bottom && tracker_.bottom < 1 &&
            tracker_.far_width > 0 && tracker_.near_width >= tracker_.far_width && tracker_.near_width < 1 &&
            route_.ring_start >= 0 && route_.finish_min >= 0 && route_.exit_min > 0 &&
            route_.exit_min <= route_.exit_target)) throw std::invalid_argument("巡线参数无效");

        vel_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        status_ = nh_.advertise<std_msgs::String>("/line_follower/status", 1, true);
        debug_pub_ = it_.advertise("/line_follower/debug_image", 1);
        enable_ = nh_.advertiseService("/line_follower/enable", &LineFollower::enable, this);
        odom_sub_ = nh_.subscribe("/odom", 10, &LineFollower::odom, this);
        image_sub_ = it_.subscribe("/usb_cam/image_raw", 1, &LineFollower::image, this);
        watchdog_ = nh_.createWallTimer(ros::WallDuration(0.05), &LineFollower::checkTimeout, this);
        if (auto_start) start(entry_);
        else status("paused");
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "line_follower_node");
    LineFollower follower;
    ros::spin();
    return 0;
}
