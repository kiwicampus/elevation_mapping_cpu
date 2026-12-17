/*
 * PostprocessingPipelineFunctor.cpp
 *
 *  Created on: Sep. 14, 2020
 *      Author: Magnus Gärtner
 *   Institute: ETH Zurich, ANYbotics
 *
 *  Note. Large parts are adopted from grid_map_demos/FiltersDemo.cpp.
 */

#include "elevation_mapping/postprocessing/PostprocessingPipelineFunctor.hpp"

#include <algorithm>
#include <grid_map_ros/grid_map_ros.hpp>

namespace elevation_mapping {

PostprocessingPipelineFunctor::PostprocessingPipelineFunctor(std::shared_ptr<rclcpp::Node> nodeHandle)
    : nodeHandle_(nodeHandle), filterChain_("grid_map::GridMap"), filterChainConfigured_(false) {
  // TODO (magnus) Add logic when setting up failed. What happens actually if it is not configured?
  if (!nodeHandle->has_parameter("filterChainParametersName_")){
    nodeHandle_->declare_parameter("filterChainParametersName_", std::string("postprocessor_pipeline"));
  }
 
  readParameters();

  publisher_ = nodeHandle_->create_publisher<grid_map_msgs::msg::GridMap>(outputTopic_, 1);

  // Setup filter chain.  
  if (!nodeHandle->has_parameter("filterChainParametersName_") ||
      !filterChain_.configure(filterChainParametersName_, nodeHandle_->get_node_logging_interface(), nodeHandle_->get_node_parameters_interface())) {
    RCLCPP_WARN(nodeHandle_->get_logger(), "Could not configure the filter chain. Will publish the raw elevation map without postprocessing!");
    return;
  }
  
  filterChainConfigured_ = true;
}

PostprocessingPipelineFunctor::~PostprocessingPipelineFunctor() = default;

void PostprocessingPipelineFunctor::readParameters() { 
  nodeHandle_->get_parameter("output_topic", outputTopic_);
  nodeHandle_->get_parameter("postprocessor_pipeline_name", filterChainParametersName_);
  nodeHandle_->get_parameter("postprocessor_output_layers", outputLayers_);
}

std::vector<std::string> selectExistingLayers(const grid_map::GridMap& gridMap, const std::vector<std::string>& requested) {
  std::vector<std::string> layers;
  layers.reserve(requested.size());
  for (const auto& layer : requested) {
    if (gridMap.exists(layer)) {
      layers.push_back(layer);
    }
  }
  return layers;
}

std::unique_ptr<grid_map_msgs::msg::GridMap> toOutputMessage(const grid_map::GridMap& gridMap,
                                                             const std::vector<std::string>& outputLayers) {
  if (outputLayers.empty()) {
    return grid_map::GridMapRosConverter::toMessage(gridMap);
  }
  auto message = grid_map::GridMapRosConverter::toMessage(gridMap, selectExistingLayers(gridMap, outputLayers));
  auto& basic = message->basic_layers;
  const auto& layers = message->layers;
  basic.erase(std::remove_if(basic.begin(), basic.end(),
                             [&layers](const std::string& layer) {
                               return std::find(layers.begin(), layers.end(), layer) == layers.end();
                             }),
              basic.end());
  return message;
}

grid_map::GridMap PostprocessingPipelineFunctor::operator()(GridMap& inputMap) {
  // The raw map is a circular buffer that rotates as the robot moves. Consumers that index
  // the message data directly, like the costmap's elevation_grid_layer, assume it starts at
  // index (0, 0), as traversability_estimation's get_raw_submap copies did. Unrotated, every
  // path below (and every filter output, which copies its input) publishes it that way.
  inputMap.convertToDefaultStartIndex();
  if (not filterChainConfigured_) {
    RCLCPP_WARN_ONCE(nodeHandle_->get_logger(), "No postprocessing pipeline was configured. Forwarding the raw elevation map!");
    return inputMap;
  }
  // InpaintFilter (cv::inpaint) crashes on small/empty maps - skip postprocessing.
  const grid_map::Index size = inputMap.getSize();
  if (size(0) < 3 || size(1) < 3 || !inputMap.exists("elevation")) {
    RCLCPP_DEBUG(nodeHandle_->get_logger(), "Skipping postprocessing: map too small or missing elevation layer.");
    return inputMap;
  }
  // RCLCPP_INFO(nodeHandle_->get_logger(), "[postprocess] About to run filter chain: size=%dx%d resolution=%.4f",
  //             size(0), size(1), inputMap.getResolution());
  grid_map::GridMap outputMap;
  if (not filterChain_.update(inputMap, outputMap)) {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "Could not perform the grid map filter chain! Forwarding the raw elevation map!");
    return inputMap;
  }

  // grid_map::FilterChain::update constructs a fresh outputMap whose header is unset.
  // Copy frame_id and timestamp from the input so downstream consumers (traversability)
  // don't reject the message for empty frame_id.
  outputMap.setFrameId(inputMap.getFrameId());
  outputMap.setTimestamp(inputMap.getTimestamp());

  return outputMap;
}

void PostprocessingPipelineFunctor::publish(const GridMap& gridMap) const {
  // Publish filtered output grid map.
  // Serializing only the layers consumers read keeps the message small: the raw map has
  // ~12 layers and the filters add more.
  publisher_->publish(toOutputMessage(gridMap, outputLayers_));
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Elevation map raw has been published.");
}

bool PostprocessingPipelineFunctor::hasSubscribers() const {
  return publisher_->get_subscription_count() > 0;
}

}  // namespace elevation_mapping
