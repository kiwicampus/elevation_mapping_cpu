/*
 * PostprocessingPipelineFunctorTest.cpp
 *
 * The postprocessed map must leave with the default start index: the costmap's
 * elevation_grid_layer reads the message data assuming it starts at (0, 0).
 */

#include <gtest/gtest.h>

#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <rclcpp/rclcpp.hpp>

#include "elevation_mapping/postprocessing/PostprocessingPipelineFunctor.hpp"

namespace {

class PostprocessingPipelineFunctorTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    node_ = std::make_shared<rclcpp::Node>("postprocessing_functor_test");
    node_->declare_parameter("output_topic", std::string("postprocessed"));
    // No such filter chain: the functor forwards the map unfiltered.
    node_->declare_parameter("postprocessor_pipeline_name", std::string("no_pipeline"));
    node_->declare_parameter("postprocessor_output_layers", std::vector<std::string>{});
  }

  // 2 x 1.5 m map whose elevation encodes the cell position, moved so its buffer wraps.
  static grid_map::GridMap movedMap() {
    grid_map::GridMap map({"elevation"});
    map.setFrameId("odom");
    map.setGeometry(grid_map::Length(2.0, 1.5), 0.1, grid_map::Position(0.0, 0.0));
    map.move(grid_map::Position(0.73, -0.41));
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      grid_map::Position p;
      map.getPosition(*it, p);
      map.at("elevation", *it) = static_cast<float>(10.0 * p.x() + p.y());
    }
    return map;
  }

  rclcpp::Node::SharedPtr node_;
};

}  // namespace

TEST_F(PostprocessingPipelineFunctorTest, OutputHasDefaultStartIndexAndSameValues) {
  elevation_mapping::PostprocessingPipelineFunctor functor(node_);
  grid_map::GridMap input = movedMap();
  const grid_map::GridMap reference = input;
  ASSERT_FALSE(input.isDefaultStartIndex());

  const grid_map::GridMap output = functor(input);

  EXPECT_TRUE(output.isDefaultStartIndex());
  for (grid_map::GridMapIterator it(reference); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    reference.getPosition(*it, p);
    EXPECT_FLOAT_EQ(output.atPosition("elevation", p), reference.at("elevation", *it));
  }

  const auto message = grid_map::GridMapRosConverter::toMessage(output);
  EXPECT_EQ(message->outer_start_index, 0u);
  EXPECT_EQ(message->inner_start_index, 0u);
}

// RViz's GridMap display calls isValid on every cell, which looks up each basic layer: a basic layer missing from
// the message made it throw and close RViz.
TEST_F(PostprocessingPipelineFunctorTest, OutputMessageKeepsOnlyThePublishedBasicLayers) {
  grid_map::GridMap map({"elevation", "variance", "traversability_slope"});
  map.setFrameId("odom");
  map.setGeometry(grid_map::Length(1.0, 1.0), 0.1);
  map.setBasicLayers({"elevation", "variance"});
  map["elevation"].setConstant(0.5f);
  map["variance"].setConstant(0.01f);
  map["traversability_slope"].setConstant(1.0f);

  const auto message = elevation_mapping::toOutputMessage(map, {"elevation", "traversability_slope"});

  EXPECT_EQ(message->layers, (std::vector<std::string>{"elevation", "traversability_slope"}));
  EXPECT_EQ(message->basic_layers, (std::vector<std::string>{"elevation"}));
  grid_map::GridMap received;
  ASSERT_TRUE(grid_map::GridMapRosConverter::fromMessage(*message, received));
  EXPECT_NO_THROW(EXPECT_TRUE(received.isValid(grid_map::Index(0, 0))));
}

TEST_F(PostprocessingPipelineFunctorTest, OutputMessageWithoutSelectionKeepsEverything) {
  grid_map::GridMap map({"elevation", "variance"});
  map.setGeometry(grid_map::Length(1.0, 1.0), 0.1);
  map.setBasicLayers({"elevation", "variance"});

  const auto message = elevation_mapping::toOutputMessage(map, {});

  EXPECT_EQ(message->layers, (std::vector<std::string>{"elevation", "variance"}));
  EXPECT_EQ(message->basic_layers, (std::vector<std::string>{"elevation", "variance"}));
}
