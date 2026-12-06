#include <cmath>
#include <string>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

class LidarToMavrosNode {
public:
  LidarToMavrosNode() : nh_(), pnh_("~"), has_odom_(false) {
    pnh_.param<std::string>("odom_topic", odom_topic_, "/Odometry");
    pnh_.param<std::string>("vision_pose_topic", vision_pose_topic_, "/mavros/vision_pose/pose");
    pnh_.param<std::string>("frame_id", frame_id_, "map");
    pnh_.param<double>("publish_rate", publish_rate_, 30.0);
    pnh_.param<double>("yaw_offset_deg", yaw_offset_deg_, 0.0);

    const double yaw_rad = yaw_offset_deg_ * M_PI / 180.0;
    yaw_offset_q_.setRPY(0.0, 0.0, yaw_rad);

    pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(vision_pose_topic_, 10);
    odom_sub_ = nh_.subscribe(odom_topic_, 10, &LidarToMavrosNode::odomCallback, this);

    ROS_INFO("lidar_to_mavros: %s -> %s (frame=%s, rate=%.1f Hz, yaw_offset=%.1f deg)",
             odom_topic_.c_str(), vision_pose_topic_.c_str(),
             frame_id_.c_str(), publish_rate_, yaw_offset_deg_);
  }

  void spin() {
    if (publish_rate_ <= 0.0) {
      ros::spin();
      return;
    }

    ros::Rate rate(publish_rate_);
    while (ros::ok()) {
      ros::spinOnce();
      if (has_odom_) {
        latest_pose_.header.stamp = ros::Time::now();
        pose_pub_.publish(latest_pose_);
      }
      rate.sleep();
    }
  }

private:
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
    pose.header.frame_id = frame_id_;
    pose.pose.position = msg->pose.pose.position;

    tf2::Quaternion q_in;
    tf2::fromMsg(msg->pose.pose.orientation, q_in);
    tf2::Quaternion q_out = yaw_offset_q_ * q_in;
    q_out.normalize();
    pose.pose.orientation = tf2::toMsg(q_out);

    latest_pose_ = pose;
    has_odom_ = true;

    if (publish_rate_ <= 0.0) {
      pose_pub_.publish(latest_pose_);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber odom_sub_;
  ros::Publisher pose_pub_;

  std::string odom_topic_;
  std::string vision_pose_topic_;
  std::string frame_id_;
  double publish_rate_;
  double yaw_offset_deg_;
  tf2::Quaternion yaw_offset_q_;

  geometry_msgs::PoseStamped latest_pose_;
  bool has_odom_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "lidar_to_mavros");
  LidarToMavrosNode node;
  node.spin();
  return 0;
}
