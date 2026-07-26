
#include <ros/ros.h>
#include "geom_inertia_estimator.h"
#include <cmath>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <mavros_msgs/RCOut.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <std_msgs/Header.h>
#include <geom_inertia_estimator/MotorRPM.h>


ros::Publisher pose_pub, imu_pub, rpm_pub;
double default_pose_position_covariance = 1.0e-6;
double default_pose_orientation_covariance = 1.0e-4;

void sanitizePoseCovariance(boost::array<double, 36>& covariance) {
  bool has_nonfinite = false;
  for (const double value : covariance) {
    if (!std::isfinite(value)) {
      has_nonfinite = true;
      break;
    }
  }

  if (!has_nonfinite) {
    return;
  }

  covariance.assign(0.0);
  covariance[0] = default_pose_position_covariance;
  covariance[7] = default_pose_position_covariance;
  covariance[14] = default_pose_position_covariance;
  covariance[21] = default_pose_orientation_covariance;
  covariance[28] = default_pose_orientation_covariance;
  covariance[35] = default_pose_orientation_covariance;
}

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  geometry_msgs::PoseWithCovarianceStamped pose_msg;
  pose_msg.header = msg->header;
  pose_msg.pose = msg->pose;
  sanitizePoseCovariance(pose_msg.pose.covariance);
  pose_pub.publish(pose_msg);
}

void imuCallback(const sensor_msgs::Imu::ConstPtr& msg) {
  imu_pub.publish(*msg);
}

void rpmInputCallback(const geom_inertia_estimator::MotorRPM::ConstPtr& msg) {
  rpm_pub.publish(*msg);
}

void rcOutCallback(const mavros_msgs::RCOut::ConstPtr& msg) {
  if (msg->channels.size() < 4) {
    ROS_WARN_THROTTLE(5.0, "Ignoring RCOut with %zu channels; expected at least 4", msg->channels.size());
    return;
  }

  auto channelToRpm = [](uint16_t pwm) -> uint32_t {
    if (pwm < 1000) {
      return 0;
    }
    return static_cast<uint32_t>(((static_cast<float>(pwm - 1000) / 1000.0f) * 1000.0f) + 100.0f);
  };

  geom_inertia_estimator::MotorRPM rpm_msg;
  rpm_msg.header = msg->header;
  rpm_msg.rpm[0] = channelToRpm(msg->channels[0]);
  rpm_msg.rpm[1] = channelToRpm(msg->channels[1]);
  rpm_msg.rpm[2] = channelToRpm(msg->channels[2]);
  rpm_msg.rpm[3] = channelToRpm(msg->channels[3]);
  rpm_pub.publish(rpm_msg);
}

int main(int argc, char *argv[]) {
  ros::init(argc, argv, "geom_inertia_estimator");
  ros::NodeHandle nh("~");

  std::string odom_topic;
  std::string imu_topic;
  std::string actuator_topic;
  std::string actuator_msg_type;
  nh.param<std::string>("odom_topic", odom_topic, "/mavros/odometry/in");
  nh.param<std::string>("imu_topic", imu_topic, "/mavros/imu/data_raw");
  nh.param<std::string>("actuator_topic", actuator_topic, "/mavros/rc/out");
  nh.param<std::string>("actuator_msg_type", actuator_msg_type, "rcout");
  nh.param<double>("default_pose_position_covariance", default_pose_position_covariance, 1.0e-6);
  nh.param<double>("default_pose_orientation_covariance", default_pose_orientation_covariance, 1.0e-4);

  // 发布原有估计器输入话题
  pose_pub = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("pose", 10);
  imu_pub = nh.advertise<sensor_msgs::Imu>("imu", 10);
  rpm_pub = nh.advertise<geom_inertia_estimator::MotorRPM>("rpm", 10);

  // 订阅 MAVROS 话题并桥接
  ros::NodeHandle nh_global;
  ros::Subscriber odom_sub = nh_global.subscribe(odom_topic, 10, odomCallback);
  ros::Subscriber imu_sub = nh_global.subscribe(imu_topic, 10, imuCallback);
  ros::Subscriber actuator_sub;
  if (actuator_msg_type == "rpm") {
    actuator_sub = nh_global.subscribe(actuator_topic, 10, rpmInputCallback);
    ROS_INFO("Subscribing to actuator MotorRPM topic: %s", actuator_topic.c_str());
  } else {
    actuator_sub = nh_global.subscribe(actuator_topic, 10, rcOutCallback);
    ROS_INFO("Subscribing to actuator RCOut topic: %s", actuator_topic.c_str());
  }

  // 原有估计器
  InertiaEstimator estimator;
  estimator.onInit(nh);
  estimator.sub_rpm_  = nh.subscribe("rpm",  10, &InertiaEstimator::rpm_callback,  &estimator);
  estimator.sub_odom_ = nh.subscribe("pose", 10, &InertiaEstimator::pose_callback, &estimator);
  estimator.sub_imu_  = nh.subscribe("imu",  10, &InertiaEstimator::imu_callback,  &estimator);

  estimator.pub_estimates_ = nh.advertise<geom_inertia_estimator::ParameterEstimates>("param_estimates", 10);

  ros::spin();
  return 0;
}
