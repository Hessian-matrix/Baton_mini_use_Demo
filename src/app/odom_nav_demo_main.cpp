#include "control/baton_mini_simple_controller.h"
#include "io/ros_interface.h"

int main(int argc, char** argv) {
  baton_mini_use_demo::ROS_IO::init(argc, argv, "baton_mini_odom_nav_demo");

  baton_mini_use_demo::BatonMiniSimpleController node;
  if (!node.init()) {
    baton_mini_use_demo::ROS_IO::fatal("[baton_mini_odom_nav_demo] init failed");
    return 1;
  }

  node.run();
  baton_mini_use_demo::ROS_IO::shutdown();
  return 0;
}
