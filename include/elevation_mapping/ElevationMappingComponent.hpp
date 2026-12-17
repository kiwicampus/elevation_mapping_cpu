#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "elevation_mapping/ElevationMapping.hpp"

namespace elevation_mapping {

/*!
 * Loadable wrapper around ElevationMapping, so the mapper can share a component container (and a process) with
 * the nodes that consume its maps. The standalone executable runs the same class.
 */
class ElevationMappingComponent {
 public:
  explicit ElevationMappingComponent(const rclcpp::NodeOptions& options);

  //! What rclcpp_components needs to add the node to the container's executor.
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

 private:
  //! Declared before the mapper: the mapper holds the node and is destroyed first.
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<ElevationMapping> elevationMapping_;
};

}  // namespace elevation_mapping
