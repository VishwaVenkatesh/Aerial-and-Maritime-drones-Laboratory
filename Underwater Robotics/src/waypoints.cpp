#include "waypoints.h"

#include <rclcpp/rclcpp.hpp>
#include <exception>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

using namespace geometry_msgs::msg;
using namespace std::chrono_literals;

class Control : public rclcpp::Node
{
public:
  Control() : Node("waypoints")
  {
    set_parameter(rclcpp::Parameter("use_sim_time", true));

    // load waypoints and thresholds
    Waypoint::load(waypoints, position_thr, orientation_thr);

    pose_cmd.header.frame_id = "world";
    pub = create_publisher<PoseStamped>("/bluerov2/cmd_pose", 1);

    static auto timer{create_wall_timer(10ms, [&]()
      {
        if(!buffer.canTransform("world", "bluerov2/base_link", tf2::TimePointZero))
          return;
        const auto transform{buffer.lookupTransform("world", "bluerov2/base_link", tf2::TimePointZero)};
        trackWaypoint(transform.transform);
      })};
  }

private:

  std::vector<Waypoint> waypoints;
  double position_thr, orientation_thr;

  tf2_ros::Buffer buffer{get_clock()};
  tf2_ros::TransformListener tl{buffer};

  PoseStamped pose_cmd;
  rclcpp::Publisher<PoseStamped>::SharedPtr pub;

  int cur_wp = 0; // Defined as a private index instead (not necessary, just for testing purposes)
  void trackWaypoint(const Transform &pose)
  {
    double xError = pose.translation.x - waypoints[cur_wp].x;
    double yError = pose.translation.y - waypoints[cur_wp].y;
    double zError = pose.translation.z - waypoints[cur_wp].z;
    // double normalizedTheta;
    // normalizedTheta = std::remainder(waypoints[cur_wp].theta, 3.14);
    // normalizedTheta = std::remainder((normalizedTheta + 3.14), 3.14);
    // if (normalizedTheta > 1.57)
    //   normalizedTheta -= 3.14;
    double thetaError = std::atan2(pose.rotation.z, pose.rotation.w)*2 - waypoints[cur_wp].theta;
    double normError = std::sqrt(std::pow(xError,2) + std::pow(yError,2) + std::pow(zError,2));

    // TODO update cur_wp to cycle through the waypoints when the current one is reached
    if (normError < position_thr && std::abs(thetaError) < orientation_thr)
      cur_wp ++;
    if (cur_wp >= waypoints.size())
      cur_wp = 0;
  
    waypoints[cur_wp].write(pose_cmd);
    pose_cmd.header.stamp = get_clock()->now();
    pub->publish(pose_cmd);
  }
};



int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Control>());
  rclcpp::shutdown();
  return 0;
}
