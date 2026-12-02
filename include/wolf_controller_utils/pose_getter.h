#ifndef WOLF_CONTROLLER_UTILS_POSE_GETTER_H
#define WOLF_CONTROLLER_UTILS_POSE_GETTER_H

  #include <rclcpp/rclcpp.hpp>
  #include <geometry_msgs/msg/pose.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#if __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.hpp>
#elif __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.h>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.h>
#elif __has_include(<tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen.hpp>
#else
  #include <tf2_eigen/tf2_eigen.h>
#endif
#include <Eigen/Core>
#include <Eigen/Dense>

namespace wolf_controller_utils
{

class PoseGetter
{
public:
  using Ptr = std::shared_ptr<PoseGetter>;

  PoseGetter();

  geometry_msgs::msg::Pose getPose(const std::string& base_link, const std::string& distal_link);

  Eigen::Affine3d getAffine3d(const std::string& base_link, const std::string& distal_link);

private:
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};

} // namespace wolf_controller_utils

#endif // WOLF_CONTROLLER_UTILS_POSE_GETTER_H
