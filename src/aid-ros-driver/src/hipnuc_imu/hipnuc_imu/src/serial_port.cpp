#include <iostream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <chrono>
#include <sensor_msgs/msg/imu.hpp>
#include "std_srvs/srv/trigger.hpp"
#include "rclcpp/rclcpp.hpp"

#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <cstring>
#include <cmath>
#include <asm/termbits.h>
#include <sys/ioctl.h>
#include <memory>

#include "hipnuc_imu/at_query.hpp"
#include "hipnuc_imu/firmware_transaction.hpp"
#include "hipnuc_imu/serial_link.hpp"

#ifdef __cplusplus
extern "C"{
#endif
#include <poll.h>

#include "hipnuc_lib_package/hipnuc_dec.h"

#define GRA_ACC     (9.8)
#define DEG_TO_RAD  (0.01745329)
#define BUF_SIZE    (1024)
#ifdef __cplusplus
}
#endif



namespace hipnuc_driver
{
	using namespace std::chrono_literals;
	using namespace std;
	static hipnuc_raw_t raw;

	class IMUPublisher : public rclcpp::Node
	{
		public:
			uint8_t buf[BUF_SIZE] = {0};
			IMUPublisher(const rclcpp::NodeOptions &options) : Node("IMU_publisher", options)	
			{
				this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
				this->declare_parameter<int>("baud_rate", 115200);
				this->declare_parameter<std::string>("frame_id", "base_link");
				this->declare_parameter<std::string>("imu_topic", "/IMU_data");

				this->get_parameter("serial_port", serial_port);
				this->get_parameter("baud_rate", baud_rate);
				this->get_parameter("frame_id", frame_id);
				this->get_parameter("imu_topic", imu_topic);

				RCLCPP_INFO(this->get_logger(),"serial_port: %s\r\n", serial_port.c_str());
				RCLCPP_INFO(this->get_logger(), "baud_rate: %d\r\n", baud_rate);
				RCLCPP_INFO(this->get_logger(), "frame_id: %s\r\n", frame_id.c_str());
				RCLCPP_INFO(this->get_logger(), "imu_topic: %s\r\n", imu_topic.c_str());
				
				imu_pub = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic, 20);

				// All opens belong to readLoop, including the first one, so output
				// recovery is not skipped when the device already exists at startup.
				hipnuc_driver::SerialLinkConfig link_cfg;
				link_cfg.device = serial_port;
				link_cfg.baud = baud_rate;
				link_ = std::make_unique<hipnuc_driver::SerialLink>(link_cfg);

				// Firmware version service
				firmware_version_srv_ = this->create_service<std_srvs::srv::Trigger>(
					"firmware_version/imu",
					std::bind(&IMUPublisher::firmwareVersionCallback, this,
						std::placeholders::_1, std::placeholders::_2));

				// 启动读取线程替代原来的while(1)死循环
				read_thread_ = std::thread(&IMUPublisher::readLoop, this);
			}

			~IMUPublisher()
			{
				stop_thread_ = true;
				if (link_) {
					link_->request_stop();
				}
				if (read_thread_.joinable()) read_thread_.join();
				link_.reset();
			}

		private: 
			bool is_quaternion_valid(double w, double x, double y, double z) const
			{
				if (!std::isfinite(w) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
				{
					return false;
				}

				const double norm = std::sqrt(w * w + x * x + y * y + z * z);
				return norm > 1e-6 && std::abs(norm - 1.0) < 1e-2;
			}

			void set_orientation_unavailable(sensor_msgs::msg::Imu &imu_msg) const
			{
				imu_msg.orientation.w = 1.0;
				imu_msg.orientation.x = 0.0;
				imu_msg.orientation.y = 0.0;
				imu_msg.orientation.z = 0.0;
				imu_msg.orientation_covariance[0] = -1.0;
			}

			// Returns false only when the link died and was marked broken.
			bool imu_read(void)
			{
				if (!link_ || !link_->connected()) {
					return false;
				}

				struct pollfd p;
				p.fd = link_->fd();
				p.events = POLLIN;
				p.revents = 0;

				const int rpoll = poll(&p, 1, kPollTimeoutMs);

				if (rpoll == 0) {
					return true;   // idle, not an error
				}
				if (rpoll < 0) {
					if (errno == EINTR) {
						return true;
					}
					const int saved = errno;
					link_->mark_broken(strerror(saved));
					RCLCPP_ERROR(this->get_logger(), "IMU poll failed: %s", strerror(saved));
					return false;
				}
				if ((p.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
					link_->mark_broken("poll reported hangup/error");
					RCLCPP_WARN(this->get_logger(),
						"IMU serial %s hung up (revents=0x%x); reconnecting",
						serial_port.c_str(), p.revents);
					return false;
				}

				const ssize_t n = read(link_->fd(), buf, sizeof(buf));
				if (n < 0) {
					if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
						return true;
					}
					const int saved = errno;
					link_->mark_broken(strerror(saved));
					RCLCPP_WARN(this->get_logger(),
						"IMU read failed on %s: %s; reconnecting",
						serial_port.c_str(), strerror(saved));
					return false;
				}
				if (n == 0) {
					return true;
				}

				for(int i = 0; i < n; i++)
				{
					// The AT parser owns its buffers and, like every other byte
					// source, is only ever touched from this thread.
					if (at_query_.active()) {
						at_query_.feed(buf[i]);
						continue;
					}

					int rev = hipnuc_input(&raw, buf[i]);
					
                    if(rev)
                    {
                        auto imu_msg = std::make_unique<sensor_msgs::msg::Imu>();
						bool has_valid_quaternion = false;
                        if (raw.hi83.tag == 0x83)
                        {
                            uint32_t bm = raw.hi83.data_bitmap;
                            if (bm & HI83_BMAP_QUAT)
                            {
                                imu_msg->orientation.w = raw.hi83.quat[0];
                                imu_msg->orientation.x = raw.hi83.quat[1];
                                imu_msg->orientation.y = raw.hi83.quat[2];
                                imu_msg->orientation.z = raw.hi83.quat[3];
                            }
                            if (bm & HI83_BMAP_GYR_B)
                            {
                                imu_msg->angular_velocity.x = raw.hi83.gyr_b[0];
                                imu_msg->angular_velocity.y = raw.hi83.gyr_b[1];
                                imu_msg->angular_velocity.z = raw.hi83.gyr_b[2];
                            }
                            if (bm & HI83_BMAP_ACC_B)
                            {
                                imu_msg->linear_acceleration.x = raw.hi83.acc_b[0];
                                imu_msg->linear_acceleration.y = raw.hi83.acc_b[1];
                                imu_msg->linear_acceleration.z = raw.hi83.acc_b[2];
                            }
                        }
                        else if (raw.hi91.tag == 0x91)
                        {
							imu_msg->orientation.w = raw.hi91.quat[0];
							imu_msg->orientation.x = raw.hi91.quat[1]; 
                            imu_msg->orientation.y = raw.hi91.quat[2];
                            imu_msg->orientation.z = raw.hi91.quat[3];
                            imu_msg->angular_velocity.x = raw.hi91.gyr[0] * DEG_TO_RAD;
                            imu_msg->angular_velocity.y = raw.hi91.gyr[1] * DEG_TO_RAD;
                            imu_msg->angular_velocity.z = raw.hi91.gyr[2] * DEG_TO_RAD;
                            imu_msg->linear_acceleration.x = raw.hi91.acc[0] * GRA_ACC;
                            imu_msg->linear_acceleration.y = raw.hi91.acc[1] * GRA_ACC;
                            imu_msg->linear_acceleration.z = raw.hi91.acc[2] * GRA_ACC;
                        }
						has_valid_quaternion = is_quaternion_valid(
							imu_msg->orientation.w, imu_msg->orientation.x, imu_msg->orientation.y, imu_msg->orientation.z);

						if (!has_valid_quaternion)
						{
							// set_orientation_unavailable(*imu_msg);
							RCLCPP_WARN_THROTTLE(
								this->get_logger(),
								*this->get_clock(),
								5000,
								"Received invalid or missing quaternion, publishing IMU message without orientation.");
							return true;
						}
                        imu_msg->header.frame_id = frame_id;
                        imu_msg->header.stamp = rclcpp::Clock().now();
                        imu_pub->publish(std::move(imu_msg));
                    }
				}

				memset(buf,0,sizeof(buf));
				return true;
			}

			std::string serial_port;
			int baud_rate;
			std::string frame_id;
			std::string imu_topic;

			rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
			rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr firmware_version_srv_;

			static constexpr int kPollTimeoutMs = 100;
			std::unique_ptr<hipnuc_driver::SerialLink> link_;

			int fd() const {return link_ ? link_->fd() : -1;}

			// 读取线程
			std::thread read_thread_;
			std::atomic<bool> stop_thread_{false};

			void readLoop()
			{
				while (rclcpp::ok() && !stop_thread_) {
					if (!link_) {
						return;
					}
					if (!link_->connected()) {
						if (!link_->try_open()) {
							RCLCPP_WARN_THROTTLE(
								this->get_logger(), *this->get_clock(), 10000,
								"IMU serial %s still unavailable after %d attempt(s): %s",
								serial_port.c_str(), link_->open_attempts(),
								link_->last_error().c_str());
							if (!link_->wait_backoff()) {
								return;
							}
							continue;
						}
						RCLCPP_INFO(this->get_logger(),
							"IMU serial %s opened after %d attempt(s)",
							serial_port.c_str(), link_->open_attempts());
						// A failed firmware query may have stopped device output.
						// Only this IO owner restores it on the newly opened link.
						if (!hipnuc_driver::resume_streaming(*link_, stop_thread_)) {
							RCLCPP_ERROR(this->get_logger(), "IMU streaming recovery failed");
							if (!link_->wait_backoff()) {return;}
							continue;
						}
					}
					if (take_firmware_request()) {
						run_firmware_query();
						continue;
					}
					if (!imu_read()) {
						if (link_->connected()) {
							link_->mark_broken("read loop detected an unusable link");
						}
						if (!link_->wait_backoff()) {
							return;
						}
					}
				}
			}

			// Firmware query: the service thread only queues a request and
			// waits; every byte on the wire is handled by the read thread, so
			// the descriptor cannot be closed/reopened underneath a write.
			std::mutex fw_mutex_;
			std::condition_variable fw_done_cv_;
			bool fw_requested_{false};
			bool fw_done_{false};
			bool fw_ok_{false};
			std::string fw_text_;
			hipnuc_driver::AtQuery at_query_;

			bool take_firmware_request()
			{
				std::lock_guard<std::mutex> lock(fw_mutex_);
				if (!fw_requested_) {
					return false;
				}
				fw_requested_ = false;
				return true;
			}

			void publish_firmware_result(bool ok, std::string text)
			{
				{
					std::lock_guard<std::mutex> lock(fw_mutex_);
					fw_ok_ = ok;
					fw_text_ = std::move(text);
					fw_done_ = true;
				}
				fw_done_cv_.notify_all();
			}

			// The transaction itself lives in a unit that can be driven against
			// a pty in tests; this wrapper only adapts the node's read pump.
			void run_firmware_query()
			{
				if (!link_) {
					publish_firmware_result(false, "serial link down");
					return;
				}
				const hipnuc_driver::FirmwareResult result =
					hipnuc_driver::run_firmware_transaction(
						*link_, at_query_, stop_thread_,
						[this]() {return this->imu_read();});
				publish_firmware_result(result.ok, result.text);
			}

			void firmwareVersionCallback(
				const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
				std::shared_ptr<std_srvs::srv::Trigger::Response> response)
			{
				std::unique_lock<std::mutex> lock(fw_mutex_);

				if (!link_ || !link_->connected()) {
					response->success = false;
					response->message = "Serial port not open";
					return;
				}
				if (fw_requested_) {
					response->success = false;
					response->message = "IMU: firmware query already in progress";
					return;
				}

				fw_requested_ = true;
				fw_done_ = false;
				fw_ok_ = false;
				fw_text_.clear();

				const bool completed = fw_done_cv_.wait_for(
					lock, std::chrono::seconds(5),
					[this]() {return fw_done_ || stop_thread_.load();});

				if (!completed || !fw_done_) {
					response->success = false;
					response->message = "IMU: no AT+INFO response within timeout";
					return;
				}
				if (!fw_ok_) {
					response->success = false;
					response->message = fw_text_.empty() ?
						"IMU: firmware query failed" : fw_text_;
					return;
				}

				std::string text = fw_text_;
				lock.unlock();
				while (!text.empty() && text.back() == ' ') {
					text.pop_back();
				}
				response->success = true;
				response->message = text;
			}
	};
};


int main(int argc, const char * argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::NodeOptions options;
	options.use_intra_process_comms(true);
	rclcpp::spin(std::make_shared<hipnuc_driver::IMUPublisher>(options));
	rclcpp::shutdown();

	return 0;
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(hipnuc_driver::IMUPublisher)
