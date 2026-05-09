/*
 * Copyright 2017 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer/mapping/map_builder.h"
#include "cartographer_ros/offline_node.h"
#include "cartographer_ros/ros_log_sink.h"
#include "gflags/gflags.h"
#include <rclcpp/rclcpp.hpp>

DEFINE_bool(collect_metrics, false,
      "Activates the collection of runtime metrics. If activated, the "
      "metrics can be accessed via a ROS service.");
DEFINE_string(configuration_directory, "",
        "First directory in which configuration files are searched, "
        "second is always the Cartographer installation to allow "
        "including files from there.");
DEFINE_string(
  configuration_basenames, "",
  "Comma-separated list of basenames, i.e. not containing any "
  "directory prefix, of the configuration files for each trajectory. "
  "The first configuration file will be used for node options. "
  "If less configuration files are specified than trajectories, the "
  "first file will be used the remaining trajectories.");
DEFINE_string(
  bag_filenames, "",
  "Comma-separated list of bags to process. One bag per trajectory. "
  "Any combination of simultaneous and sequential bags is supported.");
DEFINE_string(urdf_filenames, "",
        "Comma-separated list of one or more URDF files that contain "
        "static links for the sensor configuration(s).");
DEFINE_bool(use_bag_transforms, true,
      "Whether to read, use and republish transforms from bags.");
DEFINE_string(load_state_filename, "",
        "If non-empty, filename of a .pbstream file to load, containing "
        "a saved SLAM state.");
DEFINE_bool(load_frozen_state, true,
      "Load the saved state as frozen (non-optimized) trajectories.");
DEFINE_string(save_state_filename, "",
        "Explicit name of the file to which the serialized state will be "
        "written before shutdown. If left empty, the filename will be "
        "inferred from the first bagfile's name as: "
        "<bag_filenames[0]>.pbstream");
DEFINE_bool(keep_running, false,
      "Keep running the offline node after all messages from the bag "
      "have been processed.");
DEFINE_double(skip_seconds, 0,
        "Optional amount of seconds to skip from the beginning "
        "(i.e. when the earliest bag starts.). ");

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  google::AllowCommandLineReparsing();
  google::InitGoogleLogging(argv[0]);
  google::ParseCommandLineFlags(&argc, &argv, false);

  cartographer_ros::ScopedRosLogSink ros_log_sink;

  const cartographer_ros::MapBuilderFactory map_builder_factory = [](
      const ::cartographer::mapping::proto::MapBuilderOptions&
          map_builder_options) {
    return ::cartographer::mapping::CreateMapBuilder(map_builder_options);
  };

  rclcpp::Node::SharedPtr cartographer_offline_node =
      rclcpp::Node::make_shared("cartographer_offline_node");
  cartographer_ros::RunOfflineNode(map_builder_factory, cartographer_offline_node);

  rclcpp::shutdown();
}
