#include "robot_bringup/map_utils.hpp"
#include <fstream>
#include <sys/wait.h>
#include <unistd.h>
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/io/submap_painter.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/3d/submap_3d.h"
#include "cartographer_ros/ros_map.h"
namespace robot_bringup {
/**
 * @brief 获取当前地图ID
 *
 * 创建一个客户端节点，用于请求当前地图ID的服务，并将获取到的地图ID返回。
 *
 * @param map_id 引用参数，用于存储获取到的地图ID
 *
 * @return 如果成功获取到地图ID，则返回true；否则返回false
 */
bool GetCurrentMapId(uint32_t &map_id) {
  auto node = rclcpp::Node::make_shared("get_current_map_id_client", rclcpp::NodeOptions().use_global_arguments(false));
  auto get_current_map_id_client =
      node->create_client<aid_robot_msgs::srv::GetCurrentMap>(
          "get_current_map_id");
  auto request =
      std::make_shared<aid_robot_msgs::srv::GetCurrentMap ::Request>();

  if (!get_current_map_id_client->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_INFO(rclcpp::get_logger("get_current_map_id"),
                "service get_current_map_id not available");
    return false;
  }

  auto result = get_current_map_id_client->async_send_request(request);
  // Wait for the result.
  if (rclcpp::spin_until_future_complete(node, result,
                                         std::chrono::seconds(5)) ==
      rclcpp::FutureReturnCode::SUCCESS) {
    auto get_res = result.get();
    if (get_res->success == true) {
      map_id = get_res->map_id;
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("get_current_map_id"),
                   "Call service get_forbidden_client,return false");
      return false;
    }

  } else {
    RCLCPP_ERROR(rclcpp::get_logger("get_current_map_id"),
                 "Failed to call service get_current_map_id");
    return false;
  }
  return true;
}

/**
 * @brief 获取当前地图路径
 *
 * 从服务中获取当前地图的路径，并将其存储在传入的字符串中。
 *
 * @param map_file_path 用于存储获取到的地图文件路径的字符串引用
 *
 * @return 如果成功获取到地图路径，则返回true；否则返回false
 */
bool GetCurrentMapPath(std::string &map_file_path) {
  auto node = rclcpp::Node::make_shared("get_current_map_id_client", rclcpp::NodeOptions().use_global_arguments(false));
  auto get_current_map_id_client =
      node->create_client<aid_robot_msgs::srv::GetCurrentMap>(
          "get_current_map_id");
  auto request =
      std::make_shared<aid_robot_msgs::srv::GetCurrentMap ::Request>();

  if (!get_current_map_id_client->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_INFO(rclcpp::get_logger("get_current_map_id"),
                "service get_current_map_id not available");
    return false;
  }

  auto result = get_current_map_id_client->async_send_request(request);
  // Wait for the result.
  if (rclcpp::spin_until_future_complete(node, result,
                                         std::chrono::seconds(5)) ==
      rclcpp::FutureReturnCode::SUCCESS) {
    auto get_res = result.get();
    RCLCPP_INFO_STREAM(rclcpp::get_logger("get_current_map_id"),
                       "message:" << get_res->success <<" map path:"<<get_res->map_file);
    if (get_res->success == true) {
      map_file_path = get_res->map_file;

    } else {
      RCLCPP_ERROR(rclcpp::get_logger("get_current_map_id"),
                   "Call service get_forbidden_client,return false");
      return false;
    }

  } else {
    RCLCPP_ERROR(rclcpp::get_logger("get_current_map_id"),
                 "Failed to call service get_current_map_id");
    return false;
  }
  return true;
}

/**
 * @brief 获取地图文件路径
 *
 * 根据给定的地图 ID，获取对应的地图文件路径。
 *
 * @param map_id 地图 ID
 * @param map_file_path 存储地图文件路径的字符串引用
 *
 * @return 成功返回 true，失败返回 false
 */
bool GetMapFilePath(int map_id, std::string &map_file_path) {
  auto node = rclcpp::Node::make_shared("get_map_file_path_client");
  auto get_2d_map_client =
      node->create_client<aid_robot_msgs::srv::MapImage>("get_map_image");
  auto request = std::make_shared<aid_robot_msgs::srv::MapImage::Request>();
  request->id = map_id;
  if (false == get_2d_map_client->wait_for_service(std::chrono::seconds(2))) {
    RCLCPP_INFO(
        rclcpp::get_logger("get_2d_map_client"),
        "Wait finish_trajectory failed,service not available, return ...");
    return false;
  }
  auto result = get_2d_map_client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, result,
                                         std::chrono::seconds(5)) ==
      rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_INFO_STREAM(rclcpp::get_logger("get_2d_map_client"),
                       "message:success");
    auto get_data = result.get();

    // current_map_ = get_data->map;
    map_file_path = get_data->map_file;

  } else {
    RCLCPP_ERROR(rclcpp::get_logger("get_2d_map_client"),
                 "Failed to call service get_current_map_idp");
    return false;
  }
  return true;
}

/**
 * @brief 将Cartographer的pbstream文件转换为ROS地图格式
 *
 * 该函数读取指定的pbstream文件，提取其中的子地图数据，并将其转换为ROS地图格式（PGM和YAML文件）。
 *
 * @param pbstream_filename 输入的pbstream文件路径
 * @param map_filestem 输出的地图文件前缀（不包含扩展名）
 * @param resolution 地图的分辨率
 *
 * @return 如果转换成功，返回true；否则返回false
 */

bool PbstreamToRosMap(const std::string& pbstream_filename, const std::string& map_filestem,
         const double resolution) {

  // Run the conversion in a child process. Continue-mapping pbstreams can
  // trigger a glog CHECK failure (abort) inside cartographer's
  // ProtoStreamDeserializer due to trajectory/builder-options count mismatch.
  // Forking isolates that so the main robot_status_manager process survives.
  pid_t pid = fork();
  if (pid == 0) {
    // Child process: do the actual conversion.
    try {

    cartographer::io::ProtoStreamReader reader(pbstream_filename);
    cartographer::io::ProtoStreamDeserializer deserializer(&reader);

    std::map<::cartographer::mapping::SubmapId, ::cartographer::io::SubmapSlice>
        submap_slices;
    ::cartographer::mapping::ValueConversionTables conversion_tables;
    ::cartographer::io::DeserializeAndFillSubmapSlices(
        &deserializer, &submap_slices, &conversion_tables);
    if(reader.eof()==false){
        RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"),
                  "Failed to read entire pbstream file: %s", pbstream_filename.c_str());
        _exit(1);
    }
    if(submap_slices.empty()) {
        RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"), "No submaps in pbstream! Please move the robot enought distance to create submaps.");
        _exit(1);
    }

    auto result =
        ::cartographer::io::PaintSubmapSlices(submap_slices, resolution);
    if (!result.surface) {
        RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"),
                    "PaintSubmapSlices returned empty surface!");
        _exit(1);
    }

    ::cartographer::io::StreamFileWriter pgm_writer(map_filestem + ".pgm");

    ::cartographer::io::Image image(std::move(result.surface));
    cartographer_ros::WritePgm(image, resolution, &pgm_writer);

    const Eigen::Vector2d origin(
        -result.origin.x() * resolution,
        (result.origin.y() - image.height()) * resolution);

    ::cartographer::io::StreamFileWriter yaml_writer(map_filestem + ".yaml");
    cartographer_ros::WriteYaml(resolution, origin, pgm_writer.GetFilename(), &yaml_writer);
    
    // 追加 mode: trinary 参数，确保未知区域被正确处理
    std::ofstream yaml_append(map_filestem + ".yaml", std::ios::app);
    if (yaml_append.is_open()) {
      yaml_append << "mode: trinary" << std::endl;
      yaml_append.close();
      RCLCPP_INFO(rclcpp::get_logger("PbstreamToRosMap"),
                  "Added mode: trinary to yaml file");
    }
    } catch (const std::runtime_error& e) {
      RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"),
                   "Exception caught while converting pbstream to ROS map: %s", e.what());
      _exit(1);
    }
    _exit(0);
  }

  // Parent process: wait for child to finish.
  if (pid < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"), "fork() failed");
    return false;
  }

  int status = 0;
  if (waitpid(pid, &status, 0) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"), "waitpid() failed");
    return false;
  }

  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    if (WIFSIGNALED(status)) {
      RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"),
                   "pbstream conversion child crashed with signal %d (likely cartographer CHECK failure)",
                   WTERMSIG(status));
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("PbstreamToRosMap"),
                   "pbstream conversion child exited with status %d",
                   WEXITSTATUS(status));
    }
    return false;
  }

  return true;
}


}  // end namespace robot_bringup