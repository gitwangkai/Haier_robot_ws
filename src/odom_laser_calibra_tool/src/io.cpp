#include <io.h>
#include <utils.h>

#include <rosbag2_cpp/reader.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

messageIO::messageIO()
{
  // RCLCPP_INFO(rclcpp::get_logger("messageIO"), "Initing IO...");
}

void messageIO::readDataFromBag(const std::string &bag_name, const std::string &laser_topic_name, const std::string &odom_topic_name,
          std::vector<odometerData> &odom_data, std::vector<laserScanData> &laser_data)
{
  rosbag2_cpp::Reader reader;
  std::cout << colouredString("Opening bag...", YELLOW, REGULAR) << std::endl;

  try {
    reader.open(bag_name);
  }
  catch (const std::exception &e) {
    std::cout << colouredString("ERROR!", RED, BOLD) << " " << e.what() << std::endl;
    return;
  }

  std::cout << colouredString("DONE!", GREEN, REGULAR) << std::endl;
  std::cout << colouredString("Quering topics bag...", YELLOW, REGULAR) << std::endl;

  rclcpp::Serialization<sensor_msgs::msg::LaserScan> laser_serialization;
  rclcpp::Serialization<geometry_msgs::msg::Vector3Stamped> odom_serialization;

  // std::cout << colouredString("Reading bag data...", YELLOW, REGULAR) << std::endl;

  while (reader.has_next()) {
    auto bag_message = reader.read_next();

    if (bag_message->topic_name == laser_topic_name) {
      rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
      sensor_msgs::msg::LaserScan scan;
      laser_serialization.deserialize_message(&serialized_msg, &scan);

      laserScanData tmp;
      tmp.ranges = scan.ranges;
      tmp.scan_time = scan.scan_time;
      tmp.time_increment = scan.time_increment;
      tmp.timestamp = rclcpp::Time(scan.header.stamp);
      tmp.angle_increment = scan.angle_increment;
      tmp.max_angle = scan.angle_max;
      tmp.min_angle = scan.angle_min;
      tmp.max_range = scan.range_max;
      tmp.min_range = scan.range_min;
      laser_data.push_back(tmp);
    }

    if (bag_message->topic_name == odom_topic_name) {
      rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
      geometry_msgs::msg::Vector3Stamped odom;
      odom_serialization.deserialize_message(&serialized_msg, &odom);

      odometerData tmp;
      tmp.timestamp = rclcpp::Time(odom.header.stamp);
      tmp.v_l = odom.vector.x;
      tmp.v_r = odom.vector.y;
      odom_data.push_back(tmp);
    }
  }

  // std::cout << "laser size: " << laser_data.size() << '\n' << "odom size: " << odom_data.size() << std::endl;

  std::cout << colouredString("Data reading finished!", GREEN, REGULAR) << std::endl;

  return;

}
