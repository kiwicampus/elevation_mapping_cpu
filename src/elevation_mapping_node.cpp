/*
 * elevation_map_node.cpp
 *
 *  Created on: Oct 3, 2013
 *      Author: Péter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */ 

#include <rclcpp/rclcpp.hpp>
#include "elevation_mapping/ElevationMapping.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
     
  auto nodeHandle = rclcpp::Node::make_shared("elevation_mapping");

  nodeHandle->declare_parameter("postprocessor_num_threads", 1);

  elevation_mapping::ElevationMapping elevationMap(nodeHandle);  

  // Spin. Single-threaded: the subscriptions, timers and most services share the node's mutually exclusive
  // default group, so extra executor threads ran nothing in parallel and only contended on the wait set
  // (about 5 % of a core per mapper on the robot). Postprocessing has its own thread pool.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nodeHandle);
  executor.spin();
  //rclcpp::spin(nodeHandle);
  rclcpp::shutdown();  
  return 0;
}
