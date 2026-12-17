#include "elevation_mapping/ElevationMappingComponent.hpp"

#include <rclcpp_components/register_node_macro.hpp>

namespace elevation_mapping {

ElevationMappingComponent::ElevationMappingComponent(const rclcpp::NodeOptions& options)
    : node_(std::make_shared<rclcpp::Node>("elevation_mapping", options)) {
  node_->declare_parameter("postprocessor_num_threads", 1);
  elevationMapping_ = std::make_unique<ElevationMapping>(node_);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr ElevationMappingComponent::get_node_base_interface() const {
  return node_->get_node_base_interface();
}

}  // namespace elevation_mapping

RCLCPP_COMPONENTS_REGISTER_NODE(elevation_mapping::ElevationMappingComponent)
