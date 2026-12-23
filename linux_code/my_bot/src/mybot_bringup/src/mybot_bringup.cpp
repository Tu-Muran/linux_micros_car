#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <cmath>

class OdomTfNode : public rclcpp::Node
{
public:
    OdomTfNode() : Node("mybot_bringup")
    {
        odom_subscribe_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", rclcpp::SensorDataQoS(),
            std::bind(&OdomTfNode::odom_callback, this, std::placeholders::_1));

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    }

private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscribe_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // ---- 1. 时间戳：用 odom 消息自带的时间，不用 now() ----
        rclcpp::Time stamp(msg->header.stamp);
        if (stamp.nanoseconds() == 0)
        {
            // micro-ROS 没跟主机同步时间时 stamp 会是 0，退回本机时间并提醒
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "/odom 时间戳为 0（micro-ROS 时间未同步），TF 暂用本机时间");
            stamp = this->now();
        }

        // ---- 2. 四元数校验，非法就丢掉这条，绝不广播坏 TF ----
        const auto &q = msg->pose.pose.orientation;
        const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (norm < 1e-6)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "收到非法四元数，跳过该帧 TF");
            return;
        }

        // ---- 3. 收到一条 odom，立刻发一条同时间戳的 TF ----
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_footprint";

        t.transform.translation.x = msg->pose.pose.position.x;
        t.transform.translation.y = msg->pose.pose.position.y;
        t.transform.translation.z = msg->pose.pose.position.z;

        t.transform.rotation.x = q.x / norm;
        t.transform.rotation.y = q.y / norm;
        t.transform.rotation.z = q.z / norm;
        t.transform.rotation.w = q.w / norm;

        tf_broadcaster_->sendTransform(t);

        RCLCPP_DEBUG(this->get_logger(), "odom->base_footprint (%.3f, %.3f)",
                     msg->pose.pose.position.x, msg->pose.pose.position.y);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomTfNode>()); // 只等回调，没有 20Hz 循环
    rclcpp::shutdown();
    return 0;
}