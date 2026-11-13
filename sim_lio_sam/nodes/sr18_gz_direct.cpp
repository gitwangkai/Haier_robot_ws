// SR18 direct gz-subscription node.
//
// ros_gz_bridge truncates gz.msgs.LaserScan (600x18 ring-major = 10800
// ranges) down to the 600 horizontal samples in sensor_msgs/msg/LaserScan,
// discarding the 18 vertical rings. This node subscribes DIRECTLY to the gz
// transport topic (bypassing the bridge), reconstructs the 3D point cloud
// from the full ranges array, and publishes an Ouster-layout PointCloud2
// (x,y,z f32 @0/4/8, ring u8 @12, pad 3, t u32 @16) to /sr18/points_adapted,
// which LIO-SAM's Ouster path consumes.
//
// Layout verified empirically (ring-major): idx = ring * count + az_index
//   x = r*cos(elev)*cos(az),  y = r*cos(elev)*sin(az),  z = r*sin(elev)

#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <limits>
#include <limits>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <gz/msgs/laserscan.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/SubscribeOptions.hh>

namespace {

// 20-byte Ouster point layout
struct Pt20 {
  float x, y, z;              // 0..11
  std::uint8_t ring;                 // 12
  std::uint8_t pad[3];               // 13..15
  std::uint32_t t_ns;                // 16..19
};

static_assert(sizeof(Pt20) == 20, "Pt20 must be exactly 20 bytes");
static_assert(offsetof(Pt20, ring) == 12, "ring at byte 12");
static_assert(offsetof(Pt20, t_ns) == 16, "t at byte 16");

builtin_interfaces::msg::Time toRosStamp(const gz::msgs::Time &gz_t) {
  builtin_interfaces::msg::Time ros;
  ros.sec = static_cast<std::uint32_t>(gz_t.sec());
  ros.nanosec = static_cast<std::uint32_t>(gz_t.nsec());
  return ros;
}

} // namespace

class Sr18GzDirect : public rclcpp::Node {
public:
  Sr18GzDirect()
      : rclcpp::Node("sr18_gz_direct") {
    std::string gz_topic = declare_parameter<std::string>(
        "gz_topic", "/sr18/points");
    std::string out_topic = declare_parameter<std::string>(
        "out_topic", "/sr18/points_adapted");
    double scan_rate_hz = declare_parameter<double>("scan_rate_hz", 5.0);

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(out_topic, 5);

    bool ok = gz_node_.Subscribe(
        gz_topic,
        std::function<void(const gz::msgs::LaserScan &)>(
            [this](const gz::msgs::LaserScan & msg) { onScan(msg); }),
        gz::transport::SubscribeOptions());

    scan_period_ns_ = static_cast<double>(1e9 / scan_rate_hz);
    RCLCPP_INFO(
        get_logger(),
        "SR18 direct gz subscriber ready: gz_topic=%s -> %s rate=%.2fHz (%s)",
        gz_topic.c_str(), out_topic.c_str(), scan_rate_hz,
        ok ? "subscribed" : "FAILED");
  }

private:
  void onScan(const gz::msgs::LaserScan & msg) {
    const int count = static_cast<int>(msg.count());
    const int vcount = static_cast<int>(msg.vertical_count());
    if (count <= 0 || vcount <= 0) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "bad scan: count=%d vertical_count=%d", count, vcount);
      return;
    }
    const int total = count * vcount;
    if (msg.ranges_size() < total) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "short scan: ranges=%d need=%d", msg.ranges_size(), total);
      return;
    }

    const double az_min = msg.angle_min();
    const double az_step = msg.angle_step();
    const double va_min = msg.vertical_angle_min();
    const double va_step = msg.vertical_angle_step();
    const double rmin = msg.range_min();
    const double rmax = msg.range_max();

    std::vector<Pt20> pts;
    pts.reserve(static_cast<std::size_t>(total));

    for (int ring = 0; ring < vcount; ++ring) {
      const double elev = va_min + static_cast<double>(ring) * va_step;
      const double c_elev = std::cos(elev);
      const double s_elev = std::sin(elev);
      for (int j = 0; j < count; ++j) {
        const std::size_t idx =
            static_cast<std::size_t>(ring) * static_cast<std::size_t>(count)
            + static_cast<std::size_t>(j);
        const double r = msg.ranges(static_cast<int>(idx));

        const double az = az_min + static_cast<double>(j) * az_step;
        const double c_az = std::cos(az);
        const double s_az = std::sin(az);

        Pt20 p{};
        if (std::isfinite(r) && r >= rmin && r <= rmax) {
          p.x = static_cast<float>(r * c_elev * c_az);
          p.y = static_cast<float>(r * c_elev * s_az);
          p.z = static_cast<float>(r * s_elev);
        }
        p.ring = static_cast<std::uint8_t>(ring);
        // per-horizontal-sample acquisition offset within the scan period
        std::uint32_t tt = static_cast<std::uint32_t>(
            std::lround((static_cast<double>(j) / static_cast<double>(count))
                        * scan_period_ns_));
        if (tt > std::numeric_limits<std::uint32_t>::max()) tt = 0;
        p.t_ns = tt;
        pts.push_back(p);
      }
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = toRosStamp(msg.header().stamp());
    cloud.header.frame_id = msg.frame();
    cloud.height = 1;
    cloud.width = static_cast<std::uint32_t>(pts.size());
    {
      sensor_msgs::msg::PointField f{};
      f.name = "x";
      f.offset = 0;
      f.datatype = sensor_msgs::msg::PointField::FLOAT32;
      f.count = 1;
      cloud.fields.push_back(f);

      f.name = "y";
      f.offset = 4;
      cloud.fields.push_back(f);

      f.name = "z";
      f.offset = 8;
      cloud.fields.push_back(f);

      f.name = "ring";
      f.offset = 12;
      f.datatype = sensor_msgs::msg::PointField::UINT8;
      cloud.fields.push_back(f);

      f.name = "t";
      f.offset = 16;
      f.datatype = sensor_msgs::msg::PointField::UINT32;
      cloud.fields.push_back(f);
    }
    cloud.is_bigendian = false;
    cloud.point_step = static_cast<std::uint32_t>(sizeof(Pt20));
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.data.assign(
        reinterpret_cast<const std::uint8_t *>(pts.data()),
        reinterpret_cast<const std::uint8_t *>(pts.data())
        + pts.size() * sizeof(Pt20));
    cloud.is_dense = true;

    pub_->publish(cloud);
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "published %u points (rings=%d x %d)", cloud.width, vcount, count);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  gz::transport::Node gz_node_;
  double scan_period_ns_ = 2e8;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Sr18GzDirect>());
  rclcpp::shutdown();
  return 0;
}
