/*
writing a static transform broadcaster
similar to dynamic transform broadcaster, difference is that it changes all the time

atof() converts ascii 
*/

// includes header files for ROS2, tf2, and geometry msgs
#include <memory>

// acces the TransformStamped message type, used to publish the transformation tree
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

// tf2::Quaternion, a class for a quaternion, provides functions to convert between Euler angles and quaternions
#include "tf2/LinearMath/Quaternion.h"

// tf2_ros::StaticTransformBroadcaster, a class for broadcasting static transforms
#include "tf2_ros/static_transform_broadcaster.h"

// class constructor initializes the node with the name "static_turtle_tf2_broadcaster" and creates a shared pointer to a StaticTransformBroadcaster object
class StaticFramePublisher : public rclcpp::Node
{
public:
  explicit StaticFramePublisher(char * transformation[])
  : Node("static_turtle_tf2_broadcaster")
  {
    tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    // Publish static transforms once at startup
    this->make_transforms(transformation);

  }

private:
  void make_transforms(char * transformation[])
  {
    /* 
    creates a TransformStamped object, will send over once populated
    before passing, we give it metadata
    - current time, this -> get_clock() -> now()
    - parent frame id, in this case, 'world'
    - child frame id, in this case, the name of the turtle passed as a parameter
    */

    // defines a TransformStamped message 
    geometry_msgs::msg::TransformStamped t;

    // populates the header of TransformStamped message with the current time, parent frame id and child frame id
    //timestamp 
    t.header.stamp = this->get_clock()->now();
    // parent frame id
    t.header.frame_id = "world";
    // child frame id
    t.child_frame_id = transformation[1];

    // populates the transformation data, translation and rotation
    // translation is given by x,y,z coords
    // passed as parameters and converted to float using atof()
    t.transform.translation.x = atof(transformation[2]);
    t.transform.translation.y = atof(transformation[3]);
    t.transform.translation.z = atof(transformation[4]);

    // rotation is given by roll, pitch and yaw angles
    tf2::Quaternion q;
    // converts roll, pitch and yaw angles to a quaternion using setRPY(), a function of tf2::Quaternion class
    q.setRPY(
      atof(transformation[5]),  // roll
      atof(transformation[6]),  // pitch
      atof(transformation[7])); // yaw
    // populates the rotation part of the TransformStamped message with quaternion values
    // q.x(), q.y(), q.z() are vector parts, sine of half the angle
    // q.w() is scalar part of the quaternion, cosine of half the angle
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z(); 
    t.transform.rotation.w = q.w(); 
    
    // broadcasts static transformation with sendTransform(), taking TransformStamped message as an argument
    tf_static_broadcaster_->sendTransform(t);

    RCLCPP_INFO(this->get_logger(), "Published static transform from world to %s", transformation[1]);
  }
  
  // shared pointer to a StaticTransformBroadcaster object, used to broadcast the static transformation
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
};

// argc: total no of argumemts, including program name
// argv: array of strings, where argv[0] is program name

int main(int argc, char * argv[])
{
  auto logger = rclcpp::get_logger("logger");

  // Obtain parameters from command line arguments
  if (argc != 8) {
    RCLCPP_INFO(
      logger, "Invalid number of parameters\nusage: "
      "$ ros2 run learning_tf2_cpp static_turtle_tf2_broadcaster "
      "child_frame_name x y z roll pitch yaw");
    return 1;
  }

  // As the parent frame of the transform is `world`, it is
  // necessary to check that the frame name passed is different
  if (strcmp(argv[1], "world") == 0) {
    RCLCPP_INFO(logger, "Your static turtle name cannot be 'world'");
    return 2;
  }

  // Pass parameters and initialize node
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StaticFramePublisher>(argv));
  rclcpp::shutdown();
  return 0;
}

/*
program invoked as:
$ ros2 run learning_tf2_cpp static_turtle_tf2_broadcaster turtle1 1 2 3 0.1 0.2 0.3

argc = 8

argv[0] = "static_turtle_tf2_broadcaster"
argv[1] = "turtle1" (child frame name)
argv[2] = "1" (x)
argv[3] = "2" (y)
argv[4] = "3" (z)
argv[5] = "0.1" (roll)
argv[6] = "0.2" (pitch)
argv[7] = "0.3" (yaw)

may consider using launch files with parameters for better readability and maintainance
*/