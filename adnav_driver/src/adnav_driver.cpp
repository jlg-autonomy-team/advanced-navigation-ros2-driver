/****************************************************************/
/*                                                              */
/*                       Advanced Navigation                    */
/*         					  ROS2 Driver			  			*/
/*          Copyright 2024, Advanced Navigation Pty Ltd         */
/*                                                              */
/****************************************************************/
/*
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 * OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#include "adnav_driver.h"
#include "orientation_conversion.hpp"

#include <cstddef>
#include <limits>
#include <thread>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/exceptions.h>

namespace adnav {

namespace {

void setAnppHeader(adnav_interfaces::msg::ANPPHeader &header,
                   const an_packet_t *packet) {
  header.header_lrc = packet->header[0];
  header.id = packet->id;
  header.length = packet->length;
  header.crc = packet->header[3] | (packet->header[4] << 8);
}

bool standardDeviationToVariance(double standard_deviation, double &variance) {
  if (!std::isfinite(standard_deviation) || standard_deviation < 0.0 ||
      standard_deviation > std::sqrt(std::numeric_limits<double>::max())) {
    return false;
  }
  variance = standard_deviation * standard_deviation;
  return std::isfinite(variance);
}

} // namespace
/**
 * @brief Constructor for the Advanced Navigation Driver node
 *
 * This will create a Driver instance. Declare node parameters, setup threading
 * groups and callbacks. Initialize the log file, and open the communications to
 * the device.
 */
Driver::Driver() : rclcpp::Node("adnav_driver") {
  an_decoder_initialise(&receive_decoder_);

  // ~~~~~~~~~~ Create the callback groups
  // Callback group only for reading ANPP Packets
  reading_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // Multithreaded group for publishing ROS messages
  publishing_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  // Group for completing incoming services.
  service_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // Setup parameters for the node
  setupParamService();

  // Get the name of the node
  node_name_ = this->get_name();
  RCLCPP_INFO(this->get_logger(), "\nNamespace: %s\n", node_name_.c_str());

  // Create timers for callbacks
  publish_timer_ = this->create_wall_timer(
      publish_timer_interval_, std::bind(&Driver::publishTimerCallback, this),
      publishing_group_);

  read_timer_ = this->create_wall_timer(
      read_timer_interval_, std::bind(&Driver::recievePackets, this),
      reading_group_);

  // Setup Services for the node
  createServices();

  // Open a new ANPP Log file for data logging
  anpp_logger_.openFile("Log_", ".anpp", log_path_);

  // Open Communications with the device
  communicator_ = std::make_unique<adnav::Communicator>(comms_data_);
  communicator_->open();

  // Request device info with Packet 1 and 3
  waitForDevicePacket();

  // Create Publishers for the node
  createPublishers();
  createSubscriptions();
  // No ANPP packet currently provides angular-rate or linear-acceleration
  // standard deviations. ROS Imu uses a -1 diagonal entry to indicate that a
  // covariance is unavailable; leaving the default zero array would incorrectly
  // claim perfect certainty to robot_localization.
  imu_msg_.angular_velocity_covariance.fill(-1.0);
  imu_msg_.linear_acceleration_covariance.fill(-1.0);
  imu_msg_.orientation_covariance.fill(-1.0);
  imu_raw_msg_.angular_velocity_covariance.fill(-1.0);
  imu_raw_msg_.linear_acceleration_covariance.fill(-1.0);
  imu_raw_msg_.orientation_covariance.fill(-1.0);

  // Send current setup of timer period, and packet periods to the device.
  deviceSetup();

  RCLCPP_INFO(this->get_logger(),
              "Your Advanced Navigation ROS driver is currently running\nPress "
              "Ctrl-C to interrupt\n");
}

/**
 * @brief Deconstructor for the Node
 *
 * Closes the Logfiles and gives name to the user. Shutsdown the communication method
 */
Driver::~Driver() {
	RCLCPP_INFO(this->get_logger(), "Destructing Adnav_Driver node");

	anpp_logger_.closeFile();

	// if the Ntrip client is initialised and running or the logger is open.
	if (ntrip_client_.get() != nullptr && (ntrip_client_->service_running() || rtcm_logger_.is_open())) {
		ntrip_client_->stop();

		// Close the logfile
		rtcm_logger_.closeFile();
	}

	communicator_->close();
}

/**
 * @brief Function to ask for device information from a Advanced navigation device and wait for its response.
 *
 * ADV-153: bounded with a timeout + backoff instead of spinning forever. Confirmed on real
 * hardware that a baud-rate/cabling mismatch left this looping at ~100% CPU indefinitely with
 * no diagnostic, since the device never responds. Now: (1) sleeps briefly when no bytes are
 * available instead of tight-looping the read() call, (2) only re-sends the request packet
 * periodically instead of every single iteration, (3) throws after DEVICE_HANDSHAKE_TIMEOUT_SEC
 * with a clear error so the caller (the constructor) fails fast and loud instead of hanging.
 */
void Driver::waitForDevicePacket() {
	auto &an_decoder = receive_decoder_;
	an_packet_t *an_packet;
	bool recieved = false;
	int bytes_received;

	RCLCPP_DEBUG(this->get_logger(), "Requesting Device Info");

	const auto handshake_start = std::chrono::steady_clock::now();
	// ADV-153: initialise to "now - interval" (not time_point::min()) so the very first loop
	// iteration's `now - last_request_time >= interval` check is guaranteed to be true and
	// actually fire the first request. Using time_point::min() here overflowed the duration
	// subtraction (undefined behaviour) and silently made the check false forever, so
	// requestDeviceInfo() was never called - confirmed on hardware: a manual, correctly-framed
	// ANPP request via a raw serial connection got an immediate response, but this loop's own
	// request was never actually sent.
	auto last_request_time = handshake_start - std::chrono::milliseconds(DEVICE_HANDSHAKE_REQUEST_INTERVAL_MS);

	while(recieved == false && rclcpp::ok()) {
		const auto now = std::chrono::steady_clock::now();

		if (now - handshake_start >= std::chrono::seconds(DEVICE_HANDSHAKE_TIMEOUT_SEC)) {
			RCLCPP_ERROR(this->get_logger(),
				"Timed out after %d seconds waiting for a Device Information Packet (ANPP.3) response. "
				"Check that the device is powered, the cable/port (%s) is correct, and that baud_rate "
				"(%d) matches the device's actual configured baud rate.",
				DEVICE_HANDSHAKE_TIMEOUT_SEC, comms_data_.com_port.c_str(), comms_data_.baud_rate);
			throw std::runtime_error("Timed out waiting for device handshake (Device Information Packet)");
		}

		// Only re-send the request packet periodically rather than every loop iteration -
		// the device only needs to see it once per interval, not hundreds of times per second.
		if (now - last_request_time >= std::chrono::milliseconds(DEVICE_HANDSHAKE_REQUEST_INTERVAL_MS)) {
			requestDeviceInfo();
			last_request_time = now;
		}

		// Read in some data from the connection.
		bytes_received = communicator_->read(an_decoder_pointer(&an_decoder), an_decoder_size(&an_decoder));

		// Decode all data and act on only the device info data.
		if (bytes_received > 0)
		 {
			anpp_logger_.writeAndIncrement((char*) an_decoder_pointer(&an_decoder), bytes_received);

			// Increment the decode buffer length by the number of bytes received
			an_decoder_increment(&an_decoder, bytes_received);

			while ((an_packet = an_packet_decode(&an_decoder)) != NULL)
			 {
				RCLCPP_DEBUG(this->get_logger(), "[WaitForDevicePacket]ID: %d", an_packet->id);

				if(an_packet->id == packet_id_device_information) {
					RCLCPP_DEBUG(this->get_logger(), "Received Device Information Packet (ANPP.3)");
					deviceInfoDecoder(an_packet);
					recieved = true;

				}

				// Ensure that you free the an_packet when your done with it or you will leak memory
				an_packet_free(&an_packet);
			}
		} else {
			// No data available yet - avoid busy-spinning the CPU while waiting.
			std::this_thread::sleep_for(std::chrono::milliseconds(DEVICE_HANDSHAKE_POLL_SLEEP_MS));
		}
	}
}

/**
 * @brief Function to request a Advanced Navigation Devices info using ANPP.
 */
void Driver::requestDeviceInfo() {
	an_packet_t* an_packet;

	an_packet = encode_request_packet(packet_id_device_information);
	encodeAndSend(an_packet);
}

/**
 * @brief Function to declare topics and publishers for the adnav_driver node.
 */
void Driver::createPublishers() {
	// Creating the ROS2 Publishers
	imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(std::string(node_name_ + "/imu"), 10);
	imu_raw_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(std::string(node_name_ + "/imu_raw"), 10);
	nav_sat_fix_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>(std::string(node_name_ + "/nav_sat_fix"), 10);
	magnetic_field_pub_ = this->create_publisher<sensor_msgs::msg::MagneticField>(std::string(node_name_ + "/magnetic_field"), 10);
	barometric_pressure_pub_ = this->create_publisher<sensor_msgs::msg::FluidPressure>(std::string(node_name_ + "/barometric_pressure"), 10);
	temperature_pub_ = this->create_publisher<sensor_msgs::msg::Temperature>(std::string(node_name_ + "/temperature"), 10);
	// ADV-153: Packet-20 twist source consumed by atlas_ins_odom_bridge.
	twist_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(std::string(node_name_ + "/twist"), 10);
	pose_pub_ = this->create_publisher<geometry_msgs::msg::Pose>(std::string(node_name_ + "/pose"), 10);
        system_status_pub_ =
            this->create_publisher<adnav_interfaces::msg::SystemStatus>(
                std::string(node_name_ + "/system_status"), 10);
        filter_status_pub_ =
            this->create_publisher<adnav_interfaces::msg::FilterStatus>(
                std::string(node_name_ + "/filter_status"), 10);
        status_pub_ =
            this->create_publisher<adnav_interfaces::msg::StatusPacket>(
                std::string(node_name_ + "/status"), 10);

        // ADV-153 Phase 3: lightweight per-packet raw topics (packets
        // 24/25/26/35/38/39/40/42/43)
        position_std_dev_pub_ =
            this->create_publisher<adnav_interfaces::msg::PositionStdDev>(
                std::string(node_name_ + "/position_std_dev"), 10);
        velocity_std_dev_pub_ =
            this->create_publisher<adnav_interfaces::msg::VelocityStdDev>(
                std::string(node_name_ + "/velocity_std_dev"), 10);
        odometer_state_pub_ =
            this->create_publisher<adnav_interfaces::msg::OdometerState>(
                std::string(node_name_ + "/odometer_state"), 10);
        ned_velocity_pub_ =
            this->create_publisher<adnav_interfaces::msg::NedVelocity>(
                std::string(node_name_ + "/ned_velocity"), 10);
        quaternion_std_dev_pub_ =
            this->create_publisher<adnav_interfaces::msg::QuaternionStdDev>(
                std::string(node_name_ + "/quaternion_std_dev"), 10);
        euler_std_dev_pub_ =
            this->create_publisher<adnav_interfaces::msg::EulerStdDev>(
                std::string(node_name_ + "/euler_std_dev"), 10);
        body_velocity_pub_ =
            this->create_publisher<adnav_interfaces::msg::BodyVelocity>(
                std::string(node_name_ + "/body_velocity"), 10);
        body_acceleration_pub_ =
            this->create_publisher<adnav_interfaces::msg::BodyAcceleration>(
                std::string(node_name_ + "/body_acceleration"), 10);
        quaternion_orientation_pub_ = this->create_publisher<
            adnav_interfaces::msg::QuaternionOrientation>(
            std::string(node_name_ + "/quaternion_orientation"), 10);
        euler_orientation_pub_ =
            this->create_publisher<adnav_interfaces::msg::EulerOrientation>(
                std::string(node_name_ + "/euler_orientation"), 10);
        angular_velocity_pub_ =
            this->create_publisher<adnav_interfaces::msg::AngularVelocity>(
                std::string(node_name_ + "/angular_velocity"), 10);
        angular_acceleration_pub_ =
            this->create_publisher<adnav_interfaces::msg::AngularAcceleration>(
                std::string(node_name_ + "/angular_acceleration"), 10);
}

/**
 * @brief Function to subscribe to wheel odometry and forward it to the device.
 *
 * Set wheel_odom_enabled to true to enable forwarding; an empty wheel_odom_topic also disables it.
 */
void Driver::createSubscriptions() {
  rcl_interfaces::msg::ParameterDescriptor enable_description;
  enable_description.description =
      "When true, forward wheel odometry to the INS as external odometer packets.";
  this->declare_parameter<bool>("wheel_odom_enabled", false, enable_description);
  const bool wheel_odom_enabled = this->get_parameter("wheel_odom_enabled").as_bool();

  rcl_interfaces::msg::ParameterDescriptor topic_description;
  topic_description.description =
      "Odometry topic forwarded to the INS as external odometer packets. Empty disables.";
  this->declare_parameter<std::string>("wheel_odom_topic", "odometry/wheel", topic_description);
  const std::string topic = this->get_parameter("wheel_odom_topic").as_string();

  // Wheel forwarding is opt-in and independent of the local velocity aiding set up below.
  const bool forward_wheel_odom = wheel_odom_enabled && !topic.empty();
  if (!forward_wheel_odom) {
    RCLCPP_INFO(this->get_logger(),
                "INS wheel odometry aiding is disabled (wheel_odom_enabled=%s, wheel_odom_topic=\"%s\")",
                wheel_odom_enabled ? "true" : "false", topic.c_str());
  }
  // Shares the service group so device writes are serialized with service writes.
  rclcpp::SubscriptionOptions options;
  options.callback_group = service_group_;
  if (forward_wheel_odom) {
    wheel_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        topic, 10,
        std::bind(&Driver::wheelOdomCallback, this, std::placeholders::_1),
        options);
  }
  rcl_interfaces::msg::ParameterDescriptor local_velocity_descriptor;
  local_velocity_descriptor.read_only = true;
  const auto local_topic = this->declare_parameter<std::string>(
      "local_velocity_odom_topic", "", local_velocity_descriptor);
  local_velocity_sensor_frame_ =
      this->declare_parameter<std::string>(
          "local_velocity_sensor_frame", "imu_link", local_velocity_descriptor);
  local_velocity_maximum_age_s_ =
      this->declare_parameter<double>("local_velocity_maximum_age_s", 0.2, local_velocity_descriptor);
  local_velocity_minimum_standard_deviation_m_s_ = this->declare_parameter<double>(
      "local_velocity_minimum_standard_deviation_m_s", 0.1, local_velocity_descriptor);
  local_velocity_standard_deviation_scale_ =
      this->declare_parameter<double>(
          "local_velocity_standard_deviation_scale", 1.0, local_velocity_descriptor);
  if (local_velocity_sensor_frame_.empty() ||
      !std::isfinite(local_velocity_maximum_age_s_) || local_velocity_maximum_age_s_ <= 0.0 ||
      !std::isfinite(local_velocity_minimum_standard_deviation_m_s_) ||
      local_velocity_minimum_standard_deviation_m_s_ <= 0.0 ||
      !std::isfinite(local_velocity_standard_deviation_scale_) ||
      local_velocity_standard_deviation_scale_ < 1.0) {
    throw std::invalid_argument("Invalid local velocity aiding parameters");
  }
  if (!local_topic.empty()) {
    local_velocity_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    local_velocity_tf_listener_ =
        std::make_unique<tf2_ros::TransformListener>(*local_velocity_tf_buffer_);
    local_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        local_topic, 10,
        std::bind(&Driver::localOdomCallback, this, std::placeholders::_1), options);
  }
}

/**
 * @brief Encode a wheel odometry message as an ANPP external odometer packet (67).
 *
 * @param msg Odometry whose twist linear.x is the forward speed in m/s.
 */
void Driver::wheelOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  const rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());
  const rclcpp::Time now = this->get_clock()->now();
  const double speed = msg->twist.twist.linear.x;
  if (!isValidWheelSample(
          speed, stamp.nanoseconds(), last_wheel_stamp_.nanoseconds(),
          have_last_wheel_stamp_)) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Ignoring wheel odometry sample with invalid speed or timestamp.");
    return;
  }
  const double delay = std::max(0.0, (now - stamp).seconds());

  if (have_last_wheel_stamp_ && stamp > last_wheel_stamp_) {
    wheel_distance_m_ += std::abs(speed) * (stamp - last_wheel_stamp_).seconds();
  }
  last_wheel_stamp_ = stamp;
  have_last_wheel_stamp_ = true;

  odometer_packet_t odometer{};
  odometer.delay = static_cast<float>(delay);
  odometer.speed = static_cast<float>(speed);
  odometer.distance_travelled = static_cast<float>(wheel_distance_m_);
  // Signed speed is sent as-is, so the device must treat negative speed as reverse.
  odometer.flags.r = 0;
  odometer.flags.b.reverse_detection_supported = 1;

  an_packet_t* an_packet = encode_external_odometer_packet(&odometer);
  if (an_packet == nullptr) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Failed to allocate external odometer packet");
    return;
  }
  encodeAndSend(an_packet);
}

void Driver::localOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  const rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());
  const double age_s = (this->get_clock()->now() - stamp).seconds();
  if (stamp.nanoseconds() <= 0 || !std::isfinite(age_s) || age_s < 0.0 ||
      age_s > local_velocity_maximum_age_s_ ||
      (have_last_local_velocity_stamp_ && stamp <= last_local_velocity_stamp_) ||
      msg->child_frame_id.empty()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Local velocity aiding rejected an invalid, stale or repeated odometry stamp or frame");
    return;
  }
  const auto &twist = msg->twist.twist;
  const double components[6] = {twist.linear.x, twist.linear.y, twist.linear.z,
                                twist.angular.x, twist.angular.y, twist.angular.z};
  for (const double component : components) {
    if (!std::isfinite(component)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Local velocity aiding rejected nonfinite twist");
      return;
    }
  }
  const auto &covariance = msg->twist.covariance;
  for (int row = 0; row < 6; ++row) {
    if (!std::isfinite(covariance[row * 6 + row]) || covariance[row * 6 + row] <= 0.0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Local velocity aiding requires positive finite twist variances");
      return;
    }
    for (int column = 0; column < 6; ++column) {
      if (!std::isfinite(covariance[row * 6 + column]) ||
          std::abs(covariance[row * 6 + column] - covariance[column * 6 + row]) > 1e-8) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Local velocity aiding rejected invalid twist covariance");
        return;
      }
    }
    double covariance_factor[6][6]{};
    for (int row = 0; row < 6; ++row) {
      for (int column = 0; column <= row; ++column) {
        double value = covariance[row * 6 + column];
        for (int index = 0; index < column; ++index) {
          value -= covariance_factor[row][index] * covariance_factor[column][index];
        }
        if (!std::isfinite(value) || (row == column && value <= 0.0)) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                               "Local velocity aiding requires positive-definite twist covariance");
          return;
        }
        covariance_factor[row][column] = row == column ? std::sqrt(value) :
            value / covariance_factor[column][column];
      }
    }
  }
  geometry_msgs::msg::TransformStamped sensor_from_odometry_child;
  try {
    sensor_from_odometry_child = local_velocity_tf_buffer_->lookupTransform(
        local_velocity_sensor_frame_, msg->child_frame_id, stamp);
  } catch (const tf2::TransformException &error) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Local velocity aiding cannot transform odometry twist: %s", error.what());
    return;
  }
  const auto &transform = sensor_from_odometry_child.transform;
  const tf2::Quaternion rotation(transform.rotation.x, transform.rotation.y,
                                 transform.rotation.z, transform.rotation.w);
  const tf2::Vector3 sensor_to_child_m(transform.translation.x, transform.translation.y,
                                       transform.translation.z);
  if (!std::isfinite(rotation.length2()) || std::abs(rotation.length2() - 1.0) > 1e-3 ||
      !std::isfinite(sensor_to_child_m.x()) || !std::isfinite(sensor_to_child_m.y()) ||
      !std::isfinite(sensor_to_child_m.z())) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Local velocity aiding rejected an invalid transform");
    return;
  }
  const tf2::Matrix3x3 sensor_from_child(rotation);
  double jacobian[3][6]{};
  for (int axis = 0; axis < 3; ++axis) {
    tf2::Vector3 basis(0.0, 0.0, 0.0);
    basis[axis] = 1.0;
    const auto rotated = sensor_from_child * basis;
    const auto angular_contribution = -rotated.cross(sensor_to_child_m);
    for (int row = 0; row < 3; ++row) {
      jacobian[row][axis] = rotated[row];
      jacobian[row][axis + 3] = angular_contribution[row];
    }
  }
  double velocity_sensor[3]{};
  double velocity_covariance_sensor[3][3]{};
  for (int row = 0; row < 3; ++row) {
    for (int axis = 0; axis < 6; ++axis) {
      velocity_sensor[row] += jacobian[row][axis] * components[axis];
      for (int column = 0; column < 3; ++column) {
        for (int other_axis = 0; other_axis < 6; ++other_axis) {
          velocity_covariance_sensor[row][column] += jacobian[row][axis] *
              covariance[axis * 6 + other_axis] * jacobian[column][other_axis];
        }
      }
    }
  }
  double variance_upper_bound = 0.0;
  for (int row = 0; row < 3; ++row) {
    double row_sum = 0.0;
    for (int column = 0; column < 3; ++column) {
      if (!std::isfinite(velocity_covariance_sensor[row][column])) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Local velocity aiding rejected invalid transformed covariance");
        return;
      }
      row_sum += std::abs(velocity_covariance_sensor[row][column]);
    }
    variance_upper_bound = std::max(variance_upper_bound, row_sum);
  }
  const double standard_deviation_m_s = std::max(
      local_velocity_minimum_standard_deviation_m_s_,
      std::sqrt(variance_upper_bound) * local_velocity_standard_deviation_scale_);
  if (!std::isfinite(standard_deviation_m_s) ||
      standard_deviation_m_s > std::numeric_limits<float>::max()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Local velocity aiding rejected invalid transformed covariance");
    return;
  }
  external_body_velocity_packet_t packet{};
  for (int axis = 0; axis < 3; ++axis) {
    const double velocity_m_s = axis == 0 ? velocity_sensor[axis] : -velocity_sensor[axis];
    if (!std::isfinite(velocity_m_s) || std::abs(velocity_m_s) > std::numeric_limits<float>::max()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Local velocity aiding rejected out-of-range transformed velocity");
      return;
    }
    packet.velocity[axis] = static_cast<float>(velocity_m_s);
  }
  packet.standard_deviation = static_cast<float>(standard_deviation_m_s);
  an_packet_t *an_packet = encode_external_body_velocity_packet(&packet);
  if (an_packet == nullptr) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Failed to allocate external body velocity packet");
    return;
  }
  encodeAndSend(an_packet);
  last_local_velocity_stamp_ = stamp;
  have_last_local_velocity_stamp_ = true;
}

/**
 * @brief Function to declare and assign callbacks to services for the adnav_driver node.
 */
void Driver::createServices() {
	packet_period_srv_ = this->create_service<adnav_interfaces::srv::PacketPeriods>(
		(node_name_ + "/packet_periods"),
		std::bind(
			&Driver::srvPacketPeriods,
			this,
			std::placeholders::_1,
			std::placeholders::_2),
		rmw_qos_profile_services_default,
		service_group_);

	packet_period_timer_srv_ = this->create_service<adnav_interfaces::srv::PacketTimerPeriod>(
		(node_name_ + "/packet_timer_period"),
		std::bind(
			&Driver::srvPacketTimerPeriod,
			this,
			std::placeholders::_1,
			std::placeholders::_2),
		rmw_qos_profile_services_default,
		service_group_);

	request_packet_srv_ = this->create_service<adnav_interfaces::srv::RequestPackets>(
		(node_name_ + "/request_packet"),
		std::bind(
			&Driver::srvRequestPackets,
			this,
			std::placeholders::_1,
			std::placeholders::_2),
		rmw_qos_profile_services_default,
		service_group_);

	ntrip_srv_ = this->create_service<adnav_interfaces::srv::Ntrip>(
		(node_name_ + "/ntrip"),
		std::bind(
			&Driver::srvNtrip,
			this,
			std::placeholders::_1,
			std::placeholders::_2),
		rmw_qos_profile_services_default,
		service_group_);

}


/**
 * @brief Method to push requested configuration to the device.
 *
 * This method will take stored data on the configurationand form configuration packets which
 * will then be pushed to the device.
 */
void Driver::deviceSetup() {
	RCLCPP_INFO(this->get_logger(), "Sending requested configuration to device:");

	// Create and send a Packet Timer Period Packet.
	AcknowledgeIdentity timer_request{};
	if (sendPacketTimer(packet_timer_period_, true, true, timer_request)) {
		pumpAndLogAcknowledge("Packet Timer Period", timer_request);
	}

	// Create and fill a periods format.
	std::vector<adnav_interfaces::msg::PacketPeriod> packet_periods;
	for(uint64_t i = 0; (i+i) < packet_request_.size(); i++) {
		adnav_interfaces::msg::PacketPeriod period;
		period.packet_id = packet_request_[i+i];
		period.packet_period = packet_request_[i+i+1];
		packet_periods.push_back(period);
	}

	AcknowledgeIdentity periods_request{};
	if (sendPacketPeriods(packet_periods, true, true, periods_request)) {
		pumpAndLogAcknowledge("Packet Periods", periods_request);
	}

	// ADV-153: Dual Antenna Configuration (ANPP 196) - see dual_antenna_configuration_enabled_'s
	// declare_parameter comment above for why this is opt-in and startup-only rather than a
	// runtime service.
	if (dual_antenna_configuration_enabled_) {
		AcknowledgeIdentity dual_antenna_request{};
		if (sendDualAntennaConfiguration(
				dual_antenna_automatic_offset_enabled_, dual_antenna_automatic_offset_orientation_,
				dual_antenna_manual_offset_, dual_antenna_configuration_permanent_,
				dual_antenna_request)) {
			pumpAndLogAcknowledge("Dual Antenna Configuration", dual_antenna_request);
		}
	}

	// ADV-153: when enabled, read Packet 185 and replace only the primary GNSS antenna lever arm.
	// The device-stored alignment DCM and other offsets remain unchanged.
	if (gnss_antenna_offset_configuration_enabled_) {
		AcknowledgeIdentity gnss_offset_request{};
		if (sendGnssAntennaOffset(gnss_antenna_offset_configuration_permanent_, gnss_offset_request)) {
			pumpAndLogAcknowledge("GNSS Antenna Offset (Installation Alignment)", gnss_offset_request);
		}
	}
}

/**
 * @brief Manually pump a short, bounded read/decode loop to catch and log the real Acknowledge
 * Packet result for a config packet just sent from deviceSetup().
 *
 * Needed only for the deviceSetup() call site: it runs synchronously in the constructor, before
 * the executor (and therefore read_timer_'s callback) starts spinning, so there is nothing else
 * pumping communicator_->read()/decodePackets() to receive the device's response during that
 * window. Reuses decodePackets() (which dispatches Acknowledge Packets to acknowledgeDecoder())
 * so the check-and-log logic here doesn't have to duplicate any ANPP parsing.
 *
 * @param label human-readable name of the config just sent, for the log message.
 * @param expected encoded request identity echoed by the Acknowledge Packet.
 */
void Driver::pumpAndLogAcknowledge(const std::string& label,
                                   const AcknowledgeIdentity& expected) {
	auto &an_decoder = receive_decoder_;
	acknowledge_packet_t acknowledgement{};
	bool received = takeAcknowledgement(expected, acknowledgement);

	const auto start = std::chrono::steady_clock::now();
	while (!received &&
	       std::chrono::steady_clock::now() - start < std::chrono::milliseconds(500)) {
		int bytes_received = communicator_->read(an_decoder_pointer(&an_decoder), an_decoder_size(&an_decoder));
		if (bytes_received > 0) {
			decodePackets(an_decoder, bytes_received);
		} else {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
		received = takeAcknowledgement(expected, acknowledgement);
	}

	if (!received) {
		std::unique_lock<std::mutex> lock(acknowledge_mutex_);
		auto matched = received_acknowledgements_.find(expected);
		if (matched != received_acknowledgements_.end()) {
			acknowledgement = matched->second;
			received_acknowledgements_.erase(matched);
			pending_acknowledgements_.erase(expected);
			received = true;
		} else {
			startup_acknowledgements_awaiting_late_reply_[expected] = label;
		}
	}

	if (!received) {
		RCLCPP_WARN(this->get_logger(), "%s: no Acknowledge Packet received within 500ms of sending. "
			"The driver will log its result if it arrives later.", label.c_str());
		return;
	}
	if (acknowledgement.acknowledge_result == acknowledge_success) {
		RCLCPP_INFO(this->get_logger(), "%s: accepted by device.", label.c_str());
	} else {
		RCLCPP_ERROR(this->get_logger(),
			"%s: REJECTED by device (Acknowledge result=%d - see acknowledge_result_e in "
			"ins_packets.h, e.g. 3=failure_range means a requested value is out of range for this "
			"specific unit even if within the generic ANPP-documented bounds). The device is still "
			"running its previous, last-successfully-accepted configuration.",
			label.c_str(), acknowledgement.acknowledge_result);
	}
}

/**
 * @brief Method to setup node parameters, callbacks and event handlers
 *
 * This method will initialize the event handlers and callbacks for parameter updates,
 * as well as declaring, describing, and assigning values to node parameters.
 * Will assign a default value if one is not provided already.
 */
void Driver::setupParamService() {

	// Setup and validate launch parameters.
	setupParams();

	// Register the callback for parameter changes.
	// Will be called whenever a parameter is update is requested.
	param_set_cb_ = this->add_on_set_parameters_callback(
            std::bind(&Driver::ParamSetCallback,
					this,
					std::placeholders::_1));
	// Set Parameter Event Handler will call attached callbacks when verification is completed.
	param_handler_ = std::make_shared<rclcpp::ParameterEventHandler>(this);

	// publish period updater callback
	publish_us_cb_ = param_handler_->add_parameter_callback("publish_us",
			std::bind(&Driver::updatePublishUs,
					this,
					std::placeholders::_1));

	// read period updater callback
	read_us_cb_ = param_handler_->add_parameter_callback("read_us",
			std::bind(&Driver::updateReadUs,
					this,
					std::placeholders::_1));

	// packet request updater callback
	packet_request_cb_ = param_handler_->add_parameter_callback("packet_request",
			std::bind(&Driver::updatePacketRequest,
					this,
					std::placeholders::_1));

	// packet timer updater callback
	packet_timer_cb_ = param_handler_->add_parameter_callback("packet_timer_period",
			std::bind(&Driver::updatePacketTimer,
					this,
					std::placeholders::_1));
}

/**
 * @brief Method to setup node parameters.
 *
 * This method will declare, describe, and assign values to node parameters
 * Will assign a default value if one is not provided already, or a provided value fails verification.
 */
void Driver::setupParams() {
	std::stringstream ss;

	// Baud Rate - Read only
	rcl_interfaces::msg::ParameterDescriptor baud_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"Baud rate for communication with AdvancedNavigation Device\n" <<
			"Default: " << DEFAULT_BAUD_RATE;
	baud_description.description = ss.str();
	ss.str(""); // empty the stream
	baud_description.name = "baud_rate";
	baud_description.read_only = true;
	baud_description.additional_constraints = "\n\tSupported Baud Rates:\n\t  2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 576000, 921600, 1000000, 2000000";
	this->declare_parameter<int>("baud_rate", DEFAULT_BAUD_RATE, baud_description);
	if( validateBaudRate( this->get_parameter("baud_rate") ).successful ) { // Check that it is valid and save
		comms_data_.baud_rate = (int) this->get_parameter("baud_rate").as_int();
	}else {// If invalid save default.
		RCLCPP_ERROR(this->get_logger(), "Invalid baud rate. Setting to default: %d", DEFAULT_BAUD_RATE);
		this->set_parameter(rclcpp::Parameter("baud_rate", DEFAULT_BAUD_RATE));
		comms_data_.baud_rate = DEFAULT_BAUD_RATE;
	}

	// Com_port - Read only
	rcl_interfaces::msg::ParameterDescriptor com_port_description = rcl_interfaces::msg::ParameterDescriptor();
	com_port_description.description = "Communications port for serial operation\n  Default: \"/dev/ttyUSB0\"";
	com_port_description.name = "com_port";
	com_port_description.read_only = true;
	this->declare_parameter<std::string>("com_port", DEFAULT_COM_PORT, com_port_description);
	if( validateComPort( this->get_parameter("com_port") ).successful ) { // Check that it is valid and save
		comms_data_.com_port = this->get_parameter("com_port").as_string();
	}else { // If invalid save default.
		RCLCPP_ERROR(this->get_logger(), "Invalid com port. Setting to default: %s", DEFAULT_COM_PORT);
		this->set_parameter(rclcpp::Parameter("com_port", DEFAULT_COM_PORT));
		comms_data_.com_port = DEFAULT_COM_PORT;
	}

	rcl_interfaces::msg::IntegerRange intervalRange;
	intervalRange.from_value = 1000;
	intervalRange.to_value   = 1000000;
	intervalRange.step 		 = 1;

	// Read timer interval
	rcl_interfaces::msg::ParameterDescriptor read_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"Parameter for controlling sensor serial polling period in microseconds (μs)\n" <<
			"  Default: " << DEFAULT_TIMER_PERIOD << "μs";
	read_description.name = "read_us";
	read_description.description = ss.str();
	ss.str(""); // empty the stream
	read_description.integer_range.push_back(intervalRange);
	this->declare_parameter<int>("read_us", DEFAULT_TIMER_PERIOD, read_description);
	if( validateReadUs( this->get_parameter("read_us") ).successful ) { // Check that it is valid and save
		read_timer_interval_ = std::chrono::microseconds(this->get_parameter("read_us").as_int());
	}else { // If invalid save default.
		RCLCPP_ERROR(this->get_logger(), "Invalid period. Setting to default: %d", DEFAULT_TIMER_PERIOD);
		this->set_parameter(rclcpp::Parameter("read_us", DEFAULT_TIMER_PERIOD));
		read_timer_interval_ = std::chrono::microseconds(DEFAULT_TIMER_PERIOD);
	}

	// Publish timer interval
	rcl_interfaces::msg::ParameterDescriptor publish_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"Parameter for controlling ROS publishing period in microseconds (μs)\n" <<
			"  Default: " << DEFAULT_TIMER_PERIOD << "μs";
	publish_description.description = ss.str();
	ss.str(""); // empty the stream
	publish_description.name = "publish_us";
	publish_description.integer_range.push_back(intervalRange);
	publish_description.additional_constraints = "Value must be greater than read_us";
	this->declare_parameter<int>("publish_us", DEFAULT_TIMER_PERIOD, publish_description);
	if( validatePublishUs( this->get_parameter("publish_us") ).successful ) { // Check that it is valid and save
		publish_timer_interval_ = std::chrono::microseconds(this->get_parameter("publish_us").as_int());
	}else { // If invalid save default.
		// Is the current read_us higher than the default set it to read_us
		if(DEFAULT_TIMER_PERIOD < this->get_parameter("read_us").as_int()) {
			RCLCPP_ERROR(this->get_logger(), "Invalid period. Setting to read_us: %ld", this->get_parameter("read_us").as_int());
			this->set_parameter(rclcpp::Parameter("publish_us", this->get_parameter("read_us").as_int()));
			publish_timer_interval_ = std::chrono::microseconds(this->get_parameter("read_us").as_int());
		}else { // otherwise set to default.
			RCLCPP_ERROR(this->get_logger(), "Invalid period. Setting to default: %d", DEFAULT_TIMER_PERIOD);
			this->set_parameter(rclcpp::Parameter("publish_us", DEFAULT_TIMER_PERIOD));
			publish_timer_interval_ = std::chrono::microseconds(DEFAULT_TIMER_PERIOD);
		}
	}



	// Request packet array
	rcl_interfaces::msg::ParameterDescriptor packet_request_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"\tInteger Vector for Requested Packet ID's and their Period\n" <<
			"\t\tSee ANPP Documentation for more information on packets and IDs and Periods\n" <<
			"  Usage: [ID1, Period1, ID2, Period2, ...]\n" <<
			"  Default: [20, 10, 28, 10]";
	packet_request_description.description = ss.str();
	ss.str(""); // empty the stream
	packet_request_description.name = "packet_request";
	ss << 	"Must contain a minimum of 1 packet, every packet ID must have a corresponding rate.\n"<<
			"\tFor IDs:\n" <<
			"\t  Status Packets: [0-" << end_system_packets-1 << "]\n" <<
			"\t  State Packets: [" << START_STATE_PACKETS << "-" << end_state_packets-1 << "]\n" <<
			"\t  Configuration Packets: [" << START_CONFIGURATION_PACKETS << "-" << end_configuration_packets-1 << "]\n" <<
			"\tFor Periods:\n" <<
			"\t  Min value: " << MIN_PACKET_PERIOD << "\n" <<
			"\t  Max value: " << MAX_PACKET_PERIOD << "\n" <<
			"\t  Step: " << 1;
	packet_request_description.additional_constraints = ss.str();
	ss.str(""); // empty the stream
	std::vector<int64_t> default_vector(DEFAULT_PACKET_REQUEST, DEFAULT_PACKET_REQUEST + (sizeof(DEFAULT_PACKET_REQUEST)/sizeof(DEFAULT_PACKET_REQUEST[0])));
	this->declare_parameter("packet_request", rclcpp::ParameterValue(default_vector), packet_request_description);
	if( validatePacketRequest( this->get_parameter("packet_request") ).successful ) { // Check that it is valid and save
		packet_request_ = this->get_parameter("packet_request").as_integer_array();
	}else { // If invalid save default.
		RCLCPP_ERROR(this->get_logger(), "Invalid packet request. Setting to default: %s", DEFAULT_PACKET_REQUEST_STR);
		this->set_parameter(rclcpp::Parameter("packet_request", default_vector));
		packet_request_ = default_vector;
	}

	// Packet Timer Period
	rcl_interfaces::msg::ParameterDescriptor packet_timer_period_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"\tInteger value for Packet Timing Period in μs\n"<<
			"\t\tSee ANPP Documentation for more information on Packets and IDs\n" <<
			"  Default: 10,000";
	packet_timer_period_description.description = ss.str();
	ss.str(""); // empty the stream
	packet_timer_period_description.name = "packet_timer_period";
	rcl_interfaces::msg::IntegerRange ptpdRange;
	ptpdRange.from_value = MIN_TIMER_PERIOD;
	ptpdRange.to_value   = MAX_TIMER_PERIOD;
	ptpdRange.step 		 = 1;
	packet_timer_period_description.integer_range.push_back(ptpdRange);
	this->declare_parameter<int>("packet_timer_period", 10000, packet_timer_period_description);
	if( validatePacketTimer(this->get_parameter("packet_timer_period") ).successful) { // Check that it is valid and save
		packet_timer_period_ = (int) this->get_parameter("packet_timer_period").as_int();
	}else {// If invalid save default.
		RCLCPP_ERROR(this->get_logger(), "Invalid packet timer period. Setting to default: %d", DEFAULT_PACKET_TIMER_PERIOD);
		this->set_parameter(rclcpp::Parameter("packet_timer_period", DEFAULT_PACKET_TIMER_PERIOD));
		packet_timer_period_ = DEFAULT_PACKET_TIMER_PERIOD;
	}

	// ADV-153: Dual Antenna Configuration (ANPP 196) - describes a fixed physical antenna
	// mounting, so it's read from YAML params and sent once in deviceSetup(), not exposed as a
	// runtime service. Disabled by default so single-antenna platforms are unaffected.
	dual_antenna_configuration_enabled_ =
		this->declare_parameter<bool>("dual_antenna_configuration_enabled", false);
	dual_antenna_automatic_offset_enabled_ =
		this->declare_parameter<bool>("dual_antenna_automatic_offset_enabled", false);
	// Automatic mode only needs this coarse front/rear/left/right relationship - not exact
	// antenna separation - so mismatched/unequal baseline distances (e.g. an overhanging front
	// mount much closer to the unit than the rear mount) are fine; the device solves the exact
	// baseline vector itself from GNSS over time.
	const std::string dual_antenna_automatic_offset_orientation_param =
		this->declare_parameter<std::string>(
			"dual_antenna_automatic_offset_orientation", "primary_front_secondary_rear");
	if (dual_antenna_automatic_offset_orientation_param == "primary_front_secondary_rear") {
		dual_antenna_automatic_offset_orientation_ =
			dual_antenna_automatic_offset_primary_front_secondary_rear;
	} else if (dual_antenna_automatic_offset_orientation_param == "primary_rear_secondary_front") {
		dual_antenna_automatic_offset_orientation_ =
			dual_antenna_automatic_offset_primary_rear_secondary_front;
	} else if (dual_antenna_automatic_offset_orientation_param == "primary_right_secondary_left") {
		dual_antenna_automatic_offset_orientation_ =
			dual_antenna_automatic_offset_primary_right_secondary_left;
	} else if (dual_antenna_automatic_offset_orientation_param == "primary_left_secondary_right") {
		dual_antenna_automatic_offset_orientation_ =
			dual_antenna_automatic_offset_primary_left_secondary_right;
	} else {
		RCLCPP_ERROR(this->get_logger(),
			"Invalid dual_antenna_automatic_offset_orientation '%s' - must be one of "
			"primary_front_secondary_rear, primary_rear_secondary_front, "
			"primary_right_secondary_left, primary_left_secondary_right. Defaulting to "
			"primary_front_secondary_rear.", dual_antenna_automatic_offset_orientation_param.c_str());
		dual_antenna_automatic_offset_orientation_ =
			dual_antenna_automatic_offset_primary_front_secondary_rear;
	}
	// Only used when dual_antenna_automatic_offset_enabled is false: the offset from the secondary
	// antenna to the primary, in metres, in the device's own body frame (FRD, X-forward).
	const auto dual_antenna_manual_offset_param = this->declare_parameter<std::vector<double>>(
		"dual_antenna_manual_offset", std::vector<double>{0.0, 0.0, 0.0});
	if (dual_antenna_manual_offset_param.size() == 3) {
		dual_antenna_manual_offset_[0] = static_cast<float>(dual_antenna_manual_offset_param[0]);
		dual_antenna_manual_offset_[1] = static_cast<float>(dual_antenna_manual_offset_param[1]);
		dual_antenna_manual_offset_[2] = static_cast<float>(dual_antenna_manual_offset_param[2]);
	} else {
		RCLCPP_ERROR(this->get_logger(),
			"Invalid dual_antenna_manual_offset - must have exactly 3 entries [x, y, z] metres. "
			"Defaulting to [0, 0, 0].");
	}
	dual_antenna_configuration_permanent_ =
		this->declare_parameter<bool>("dual_antenna_configuration_permanent", true);

	// ADV-153: primary GNSS antenna's lever arm offset from the IMU, in metres, in the device's
	// own body frame (FRD, X-forward). Used only when startup YAML configuration is enabled.
	const auto gnss_antenna_offset_param = this->declare_parameter<std::vector<double>>(
		"gnss_antenna_offset", std::vector<double>{0.0, 0.0, 0.0});
	if (gnss_antenna_offset_param.size() == 3) {
		gnss_antenna_offset_[0] = static_cast<float>(gnss_antenna_offset_param[0]);
		gnss_antenna_offset_[1] = static_cast<float>(gnss_antenna_offset_param[1]);
		gnss_antenna_offset_[2] = static_cast<float>(gnss_antenna_offset_param[2]);
	} else {
		RCLCPP_ERROR(this->get_logger(),
			"Invalid gnss_antenna_offset - must have exactly 3 entries [x, y, z] metres. "
			"Defaulting to [0, 0, 0].");
	}
	gnss_antenna_offset_configuration_enabled_ =
		this->declare_parameter<bool>("gnss_antenna_offset_configuration_enabled", false);
	gnss_antenna_offset_configuration_permanent_ =
		this->declare_parameter<bool>("gnss_antenna_offset_configuration_permanent", false);

	// IP Address - Read only
	rcl_interfaces::msg::ParameterDescriptor ip_address_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"IPv4 address to connect to the device on.\n"<<
			"  Default: 0.0.0.0";
	ip_address_description.description = ss.str();
	ss.str(""); // empty the stream
	ip_address_description.name = "ip_address";
	ip_address_description.read_only = true;
	this->declare_parameter<std::string>("ip_address", DEFAULT_IP_ADDRESS, ip_address_description);
	comms_data_.ip_address = this->get_parameter("ip_address").as_string();

	// Port - Read only
	rcl_interfaces::msg::ParameterDescriptor ip_port_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"Port to connect to the Advanced Navigation device on\n"<<
			"  Default: 0";
	ip_port_description.description = ss.str();
	ss.str(""); // empty the stream
	ip_port_description.name = "port";
	ip_port_description.read_only = true;
	rcl_interfaces::msg::IntegerRange portRange;
	portRange.from_value = MIN_PORT;
	portRange.to_value   = MAX_PORT;
	portRange.step 		 = 1;
	ip_port_description.integer_range.push_back(portRange);
	this->declare_parameter<int>("port", 0, ip_port_description);
	comms_data_.port = (int) this->get_parameter("port").as_int();

	// Logging Path - Read Only
	rcl_interfaces::msg::ParameterDescriptor log_path_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << "Path for all logfiles to be placed. Default '~/.ros/log/'\n";
	log_path_description.description = ss.str();
	ss.str("");
	log_path_description.name = "log_path";
	log_path_description.read_only = true;
	this->declare_parameter<std::string>("log_path", "~/.ros/log/", log_path_description);
	log_path_ = this->get_parameter("log_path").as_string();


	// Comms Select - Read only
	rcl_interfaces::msg::ParameterDescriptor comms_select_description = rcl_interfaces::msg::ParameterDescriptor();
	ss << 	"What method will be used to communicate with the device.\n"<<
			"  Default: 0: Serial\n" <<
			"  1: TCP Client\n" <<
			"  2: TCP Server\n" <<
			"  3: UDP\n" <<
			"  4: CAN\n";
	comms_select_description.description = ss.str();
	ss.str(""); // empty the stream
	comms_select_description.name = "comm_select";
	comms_select_description.read_only = true;
	rcl_interfaces::msg::IntegerRange commRange;
	commRange.from_value = 0;
	commRange.to_value   = 4;
	commRange.step 		 = 1;
	comms_select_description.integer_range.push_back(commRange);
	this->declare_parameter<int>("comm_select", adnav::CONNECTION_SERIAL, comms_select_description);
	comms_data_.method = (int) this->get_parameter("comm_select").as_int();
}

//~~~~~~ Control Functions

/**
 * @brief Function to receive ANPP Packets from the COMPORT as specified in user input.
 *
 * Uses the ANPP SDK to decode the packets and call the relevant ROS decoder.
 *
 * This Function will also create a log file session and log incoming data to it.
 */
void Driver::recievePackets() {
	auto &an_decoder = receive_decoder_;
	int bytes_received;

	// get the bytes from the communication method, and load them into the decoder
	bytes_received = communicator_->read(an_decoder_pointer(&an_decoder), an_decoder_size(&an_decoder));

	decodePackets(an_decoder, bytes_received);
}

rclcpp::Time Driver::receiptTime() {
  const auto now = this->get_clock()->now();
  if (now.nanoseconds() == 0) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "ROS time is zero; configure /clock when use_sim_time is enabled. "
        "Decoded packet timestamps cannot be nonzero until ROS time advances.");
  }
  return now;
}

rclcpp::Time Driver::packet20Time(const system_state_packet_t &packet,
                                  const rclcpp::Time &receipt) {
  const int64_t timestamp = packet20StampNanoseconds(
      packet.unix_time_seconds, packet.microseconds,
      packet.filter_status.b.utc_time_initialised, receipt.nanoseconds());
  if (timestamp != receipt.nanoseconds()) {
    return rclcpp::Time(timestamp, this->get_clock()->get_clock_type());
  }
  return receipt;
}

void Driver::stampHeader(std_msgs::msg::Header &header,
                         const rclcpp::Time &stamp) {
  rclcpp::Time effective = stamp;
  if (effective.nanoseconds() == 0) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Decoded packet has a zero ROS timestamp; waiting for "
                         "ROS time to advance.");
  }
  const rclcpp::Time previous(header.stamp,
                              this->get_clock()->get_clock_type());
  const int64_t monotonic_timestamp = monotonicStampNanoseconds(
      effective.nanoseconds(), previous.nanoseconds());
  if (monotonic_timestamp != effective.nanoseconds()) {
    effective =
        rclcpp::Time(monotonic_timestamp, this->get_clock()->get_clock_type());
  }
  header.stamp = effective;
  header.frame_id = frame_id_;
}

void Driver::stampImuMessage(const rclcpp::Time &receipt) {
  if (have_packet20_stamp_) {
    imu_msg_.header.stamp = latest_packet20_stamp_;
    imu_msg_.header.frame_id = frame_id_;
    return;
  }
  stampHeader(imu_msg_.header, receipt);
}

void Driver::markUpdate(uint32_t update) { pending_updates_ |= update; }

/**
 * @brief Periodic callback for publishing ROS messages.
 *
 * This function accesses in a thread safe manner the class stored ROS messages, and publishes them to their respective topics.
 * Awaits a signal from a ROS Decoder method before publishing and accessing shared data.
 */
void Driver::publishTimerCallback() {
	std::unique_lock<std::mutex> lock(messages_mutex_);
        const uint32_t updates = pending_updates_;
        pending_updates_ = 0;

        if (updates & kPacket20Update) {
          nav_sat_fix_pub_->publish(nav_fix_msg_);
          twist_pub_->publish(twist_msg_);
        }
        if (updates & kPacket23Update) {
          system_status_pub_->publish(system_status_msg_);
          filter_status_pub_->publish(filter_status_msg_);
          status_pub_->publish(status_packet_msg_);
        }
        if (updates & kPacket24Update) {
          position_std_dev_pub_->publish(position_std_dev_msg_);
        }
        if (updates & kPacket25Update) {
          velocity_std_dev_pub_->publish(velocity_std_dev_msg_);
        }
        if (updates & kPacket26Update) {
          euler_std_dev_pub_->publish(euler_std_dev_msg_);
        }
        if (updates & kPacket27Update) {
          quaternion_std_dev_pub_->publish(quaternion_std_dev_msg_);
        }
        if (updates & kPacket28Update) {
          imu_raw_pub_->publish(imu_raw_msg_);
          magnetic_field_pub_->publish(mag_field_msg_);
          barometric_pressure_pub_->publish(baro_msg_);
          temperature_pub_->publish(temp_msg_);
        }
        if (updates & kPacket33Update) {
          if (have_ecef_position_) {
            pose_pub_->publish(pose_msg_);
          }
        }
        if (updates & kPacket35Update) {
          ned_velocity_pub_->publish(ned_velocity_msg_);
        }
        if (updates & kPacket36Update) {
          body_velocity_pub_->publish(body_velocity_msg_);
        }
        if (updates & kPacket38Update) {
          body_acceleration_pub_->publish(body_acceleration_msg_);
        }
        if (updates & kPacket39Update) {
          euler_orientation_pub_->publish(euler_orientation_msg_);
        }
        if (updates & kPacket40Update) {
          quaternion_orientation_pub_->publish(quaternion_orientation_msg_);
        }
        if (updates & kPacket42Update) {
          angular_velocity_pub_->publish(angular_velocity_msg_);
        }
        if (updates & kPacket43Update) {
          angular_acceleration_pub_->publish(angular_acceleration_msg_);
        }
        if (updates & kPacket51Update) {
          odometer_state_pub_->publish(odometer_state_msg_);
        }
        if (shouldPublishImu(updates, have_euler_orientation_)) {
          imu_pub_->publish(imu_msg_);
        }

        RCLCPP_DEBUG(this->get_logger(), "Published updates 0x%08x", updates);
}

/**
 * @brief Function to cancel and restart the Publisher timer.
 */
void Driver::RestartPublisher() {
	RCLCPP_INFO(this->get_logger(), "Restart Publisher Timer");

	// Cancel old timer to stop callbacks from triggering while remaking timer.
	publish_timer_->cancel();

	// Reset the timer using the class stored interval.
	publish_timer_ = this->create_wall_timer(
      	publish_timer_interval_ , std::bind(&Driver::publishTimerCallback, this), publishing_group_);
}

/**
 * @brief Function to cancel and restart the Reader timer.
 */
void Driver::RestartReader() {
	RCLCPP_INFO(this->get_logger(), "Restarting Reader Timer");

	// Cancel old timer to stop callbacks from triggering while remaking timer.
	read_timer_->cancel();

	// Reset the timer using the class stored interval.
	read_timer_ = this->create_wall_timer(
		read_timer_interval_, std::bind(&Driver::recievePackets, this), reading_group_);
}

//~~~~~~ Service Functions

/**
 * @brief Service to update the Packet Periods from the device.
 *
 * Communicates to the device and receives an acknowledgement packet.
 *
 * @param request Const shared pointer to a PacketPeriods request.
 * @param response Shared pointer to a PacketPeriods response.
 */
void Driver::srvPacketPeriods(const std::shared_ptr<adnav_interfaces::srv::PacketPeriods::Request> request,
		std::shared_ptr<adnav_interfaces::srv::PacketPeriods::Response> response) {

	response->acknowledgement =
	    SendPacketPeriods(request->periods, request->clear_existing_periods);

	// notify of result.
	char buf[15];
	snprintf(buf, sizeof(buf)/sizeof(buf[0]), "%s%d%s", "Failure: ", response->acknowledgement.result, "\n");
	RCLCPP_INFO(this->get_logger(), "Received Update acknowledgement:\nID: %d\tCRC: %d\nOutcome: %s", response->acknowledgement.id,
            response->acknowledgement.crc, (response->acknowledgement.result == 0) ? "Success\n":buf);
}

/**
 * @brief Service to request a change of Packet Timer Period from the device.
 *
 * @param request Const shared pointer to a PacketTimerPeriod Request msg
 * @param response Shared pointer to a PacketTimerPeriod Response.
 */
void Driver::srvPacketTimerPeriod(const std::shared_ptr<adnav_interfaces::srv::PacketTimerPeriod::Request> request,
		std::shared_ptr<adnav_interfaces::srv::PacketTimerPeriod::Response> response) {

	response->acknowledgement = SendPacketTimer(
	    request->packet_timer_period, request->utc_synchronisation,
	    request->permanent);

	// notify of result.
	char buf[15];
	snprintf(buf, sizeof(buf)/sizeof(buf[0]), "%s%d%s", "Failure: ", response->acknowledgement.result, "\n");
	RCLCPP_INFO(this->get_logger(), "Received Update acknowledgement:\nID: %d\tCRC: %d\nOutcome: %s", response->acknowledgement.id,
            response->acknowledgement.crc, (response->acknowledgement.result == 0) ? "Success\n":buf);
}

/**
 * @brief Service to request a series of packets from the device.
 *
 * @param request Const shared pointer to a RequestPackets Request msg
 * @param response Shared pointer to a RequestPackets Response.
 */
void Driver::srvRequestPackets(const std::shared_ptr<adnav_interfaces::srv::RequestPackets::Request> request,
		std::shared_ptr<adnav_interfaces::srv::RequestPackets::Response> response) {

	an_packet_t *an_packet;

	RCLCPP_INFO(this->get_logger(), "Incoming Packet Request:");

	for(auto& i : request->packet_ids) {
		RCLCPP_INFO(this->get_logger(), "Requesting ID: %d", i);
		an_packet = encode_request_packet(i);
		encodeAndSend(an_packet);
	}

	response->success = true;
}

void Driver::srvNtrip(const std::shared_ptr<adnav_interfaces::srv::Ntrip::Request> request,
		std::shared_ptr<adnav_interfaces::srv::Ntrip::Response> response) {
	std::stringstream dbg_ss;
	dbg_ss << "NTRIP Service Called:\n\tEnable: " << request->enable << "\n\tUsername: " << request->username <<
		"\n\tPassword: " << request->password << "\n\tHost: " << request->host << "\n\tMountpoint: " << request->mountpoint << "\n";
	RCLCPP_DEBUG(this->get_logger(), "%s", dbg_ss.str().c_str());

	// Reset the state
	ntrip_state_ = {};

	// Fill out data from request
	ntrip_state_.en = request->enable;

	if (ntrip_state_.en) {
		ntrip_state_.username = request->username;
		ntrip_state_.password = request->password;
		ntrip_state_.mountpoint = request->mountpoint;
		// Decode the host str into IP and Port.
		getDataFromHostStr(request->host);

	} else {
		if(ntrip_client_.get() != nullptr && ntrip_client_->service_running()) ntrip_client_->stop();
		if(rtcm_logger_.is_open()) rtcm_logger_.closeFile();
		response->reason = std::string("Successfully disabled NTRIP Client.");
		response->success = true;
		return;
	}

	// Update the client
	updateNTRIPClientService();

	// If no mountpoint has been specified print out the sourcetable.
	if (ntrip_state_.mountpoint.empty()) {
		if (ntrip_client_->retrieve_sourcetable()) {
			response->success = true;
			response->reason = std::string("Successfully Requested Sourcetable");
		} else {
			response->success = false;
			switch (ntrip_client_->service_failure())
			 {
			case adnav::ntrip::NTRIP_CONNECTION_TIMEOUT_FAILURE:
				response->reason = std::string("NTRIP Response Timeout.");
				break;
			case adnav::ntrip::NTRIP_UNRECOGNIZED_RETURN:
				response->reason = std::string("Unrecognized Sourcetable Header");
				break;
			default:
				response->reason = std::string("Sourcetable Retieval Failure.");
				break;
			}
		}
		return;
	}

	// Start the service
	if(!ntrip_client_->run()) {
		ntrip_client_->stop();
		rtcm_logger_.closeFile();
	}

	// If the client is initialized
	if (ntrip_client_.get() != nullptr) {
		int attempts = 0;

		// While the ntrip service is not what is requested and hasn't failed
		while(ntrip_client_->service_running() != ntrip_state_.en &&
				ntrip_client_->service_failure() == adnav::ntrip::NTRIP_NO_FAIL) {
			attempts++;
			std::this_thread::sleep_for(std::chrono::seconds(1));
			if(attempts > NTRIP_TIMEOUT_PERIOD + 1) {
				response->success = false;
				response->reason = std::string("NTRIP Client Failure");
				if(ntrip_state_.he == nullptr) response->reason.append(": Bad Host");
				return;
			}
		}

		// if the service fails.
		if(ntrip_client_->service_failure() != adnav::ntrip::NTRIP_NO_FAIL) {
			response->success = false;
			std::stringstream ss;
			switch (ntrip_client_->service_failure())
			 {
			case adnav::ntrip::NTRIP_CONNECTION_TIMEOUT_FAILURE:
				ss << "NTRIP Connection Timeout.\n";
				break;
			case adnav::ntrip::NTRIP_CREATE_SOCK_FAILURE:
				ss << "NTRIP Socket Creation Failure.\n";
				break;
			case adnav::ntrip::NTRIP_REMOTE_CLOSE:
				ss << "NTRIP Remote Socket Closed.\n";
				break;
			case adnav::ntrip::NTRIP_REMOTE_SOCKET_FAILURE:
				ss << "NTRIP Remote Socket Failure.\n";
				break;
			case adnav::ntrip::NTRIP_CASTER_CONNECTION_FAILURE:
				ss << "NTRIP Caster Connection Failure.\n";
				if(ntrip_state_.he == nullptr) ss << ":Bad Host";
				break;
			case adnav::ntrip::NTRIP_SEND_GPGGA_FAILURE:
				ss << "NTRIP SEND GPGGA FAILURE.\n";
				break;
			case adnav::ntrip::NTRIP_UNAUTHORIZED:
				ss << "NTRIP Caster Access Authorisation Failure.\n";
				break;
			case adnav::ntrip::NTRIP_FORBIDDEN:
				ss << "NTRIP Caster returned HTTP 403 Forbidden.\n";
				break;
			case adnav::ntrip::NTRIP_NOT_FOUND:
				ss << "NTRIP Caster returned HTTP 404 Not Found. Perhaps a bad mountpoint or host was supplied?\n";
				break;
			case adnav::ntrip::NTRIP_UNRECOGNIZED_RETURN:
				ss << "NTRIP Caster returned an unknown HTTP header.\n";
				break;
			default:
				ss << "Unknown NTRIP Error.\n";
				break;
			}
			response->reason = ss.str();
			RCLCPP_ERROR(this->get_logger(), "%s", ss.str().c_str());
			rtcm_logger_.closeFile();
			return;
		}
	}

	// it is uninitialized and request is to enable ntrip
	else if (ntrip_state_.en == true) {
		RCLCPP_ERROR(this->get_logger(), "Unable to enable NTRIP service");
		response->success = false;
		response->reason = std::string("Unable to enable NTRIP service");
		return;
	}

	// Successful result reached
	response->success = true;
	if(ntrip_state_.en == true) response->reason = std::string("Successfuly enabled NTRIP client.");
	else response->reason = std::string("Successfully disabled NTRIP client.");

}

//~~~~~~ Parameter Functions

/**
 * @brief Callback to handle dynamic reconfiguration of node parameters.
 *
 * @param Params Vector of changed parameters
 * @return Result class for success/failure of parameter settings
 */
rcl_interfaces::msg::SetParametersResult Driver::ParamSetCallback(const std::vector<rclcpp::Parameter> &Params) {
	rcl_interfaces::msg::SetParametersResult result;
	result.successful = true;
	result.reason = "";

	// For every parameter in the vector
	for (const auto &parameter : Params) {

		RCLCPP_INFO(this->get_logger(), "Received Param Update Request\n\tname:\t%s\n\ttype:\t%s\n\tvalue:\t%s\n", parameter.get_name().c_str(),
					parameter.get_type_name().c_str(), parameter.value_to_string().c_str());

		// Validation of parameters
		// Only if they require validation
		// Baud rate
		if (parameter.get_name() == "baud_rate") result.reason += validateBaudRate(parameter).reason;
		// comport
		else if (parameter.get_name() == "com_port") result.reason += validateComPort(parameter).reason;
		// Publisher Interval Duration
		else if (parameter.get_name() == "publish_us") result.reason += validatePublishUs(parameter).reason;
		// Sensor Polling Interval Duration
		else if (parameter.get_name() == "read_us") result.reason += validateReadUs(parameter).reason;
		// Packet IDs and Rates
		else if (parameter.get_name() == "packet_request") result.reason += validatePacketRequest(parameter).reason;
		// Packet Timer Period
		else if (parameter.get_name() == "packet_timer_period") result.reason += validatePacketTimer(parameter).reason;
	} // for each parameter

	if(result.reason != "") {
		result.successful = false;
	}
	return result;
}

/**
 * @brief Function to validate the proposed parameter change to the Baud Rate parameter.
 *
 * @param parameter const rclcpp::Parameter. proposed change to the Baud Rate parameter.
 * @return returns a SetParametersResult message containing a success value and a string descriptor.
 */
rcl_interfaces::msg::SetParametersResult Driver::validateBaudRate(const rclcpp::Parameter& parameter) {
	rcl_interfaces::msg::SetParametersResult result;
	result.reason = "";
	result.successful = true;

	// Stringstream to stream in faults.
	std::stringstream ss;

	// Guard for parameter type
	if(parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
		result.successful = false;
		ss << "\n[Error] Passed parameter is not of Integer Type.\n";
	}

	// test for valid baudrate
	switch(parameter.as_int())
	 {
		case    2400 : 	break;
		case    4800 : 	break;
		case    9600 : 	break;
		case   19200 : 	break;
		case   38400 : 	break;
		case   57600 : 	break;
		case  115200 : 	break;
		case  230400 : 	break;
		case  460800 : 	break;
		case  500000 : 	break;
		case  576000 : 	break;
		case  921600 : 	break;
		case 1000000 : 	break;
		case 2000000 : 	break;
		default      : 	result.successful = false;
						ss << "\n[Error] Invalid Baud Rate\n";
					   	break;
	}

	if(!result.successful)	 {
		result.reason = ss.str();
	}
	return result;
}

/**
 * @brief Function to validate the proposed parameter change to the Com Port parameter.
 *
 * @param parameter const rclcpp::Parameter. proposed change to the Com Port parameter.
 * @return returns a SetParametersResult message containing a success value and a string descriptor.
 */
rcl_interfaces::msg::SetParametersResult Driver::validateComPort(const rclcpp::Parameter& parameter) {
	rcl_interfaces::msg::SetParametersResult result;
	result.reason = "";
	result.successful = true;

	// Stringstream to stream in faults.
	std::stringstream ss;

	// Guard for parameter type
	if(parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
		result.successful = false;
		ss << "\n[Error] Passed parameter is not of String Type.\n";
	}

	if(!result.successful)	 {
		result.reason = ss.str();
	}
	return result;
}

/**
 * @brief Function to validate the proposed parameter change to the Publish us parameter.
 *
 * @param parameter const rclcpp::Parameter. proposed change to the Publish us parameter.
 * @return returns a SetParametersResult message containing a success value and a string descriptor.
 */
rcl_interfaces::msg::SetParametersResult Driver::validatePublishUs(const rclcpp::Parameter& parameter) {
	rcl_interfaces::msg::SetParametersResult result;
	result.reason = "";
	result.successful = true;

	// Stringstream to stream in faults.
	std::stringstream ss;

	// Guard for parameter type
	if(parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
		result.successful = false;
		ss << "\n[Error] Passed parameter is not of Integer Type.\n";
	}

	// Guard for less than read_us
	if(parameter.as_int() < this->get_parameter("read_us").as_int()) {
		result.successful = false;
		ss << "\n[Error] Publish period must be greater than or equal to read period\n";
	}

	// Guard for timer range
	if(parameter.as_int() < 1000 || parameter.as_int() > 1000000) {
		result.successful = false;
		ss << "\n[Error] Publish Period " << parameter.as_int() << " is invalid. Out of range.";
		result.reason = ss.str();
	}

	if(!result.successful)	 {
		result.reason = ss.str();
	}
	return result;
}

/**
 * @brief Function to Update the Publish us parameter, create temporary service client and update the node using services.
 *
 * @param parameter const rclcpp::Parameter. updated Publish us parameter
 */
void Driver::updatePublishUs(const rclcpp::Parameter& parameter) {
	publish_timer_interval_ = std::chrono::microseconds(parameter.as_int());

	RestartPublisher();
}

/**
 * @brief Function to validate the proposed parameter change to the Read us parameter.
 *
 * @param parameter const rclcpp::Parameter. proposed change to the Read us parameter.
 * @return returns a SetParametersResult message containing a success value and a string descriptor.
 */
rcl_interfaces::msg::SetParametersResult Driver::validateReadUs(const rclcpp::Parameter& parameter) {
	rcl_interfaces::msg::SetParametersResult result;
	result.reason = "";
	result.successful = true;

	// Stringstream to stream in faults.
	std::stringstream ss;

	// Guard for parameter type
	if(parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
		result.successful = false;
		ss << "\n[Error] Passed parameter is not of Integer Type.\n";
	}

	// Guard for timer range
	if(parameter.as_int() < 1000 || parameter.as_int() > 1000000) {
		result.successful = false;
		ss << "\n[Error] Read Period " << parameter.as_int() << " is invalid. Out of range.";
	}

	// Ensure that the publish timer is not lower than the new read period.
	try
	 {
		if(parameter.as_int() > this->get_parameter("publish_us").as_int()) {
			result.successful = false;
			ss << "[Error] Publish Period (" << this->get_parameter("publish_us").as_int() <<
				") is less than requested read period (" << parameter.as_int() << ").\n";
		}
	} // This catch will be thrown on startup as read is initialized period to publish.
	catch(const rclcpp::exceptions::ParameterNotDeclaredException& e) {}

	if(!result.successful)	 {
		result.reason = ss.str();
	}
	return result;
}

/**
 * @brief Function to Update the Read us parameter, create temporary service client and update node timer using service
 *
 * @param parameter const rclcpp::Parameter. updated Read us parameter
 */
void Driver::updateReadUs(const rclcpp::Parameter& parameter) {
	read_timer_interval_ = std::chrono::microseconds(parameter.as_int());

	RestartReader();
}

/**
 * @brief Function to validate the proposed parameter change to the Packet Request parameter.
 *
 * @param parameter const rclcpp::Parameter. proposed change to the Packet Request parameter.
 * @return returns a SetParametersResult message containing a success value and a string descriptor.
 */
rcl_interfaces::msg::SetParametersResult Driver::validatePacketRequest(const rclcpp::Parameter& parameter) {
	rcl_interfaces::msg::SetParametersResult result;
	result.reason = "";
	result.successful = true;

	// Stringstream to stream in faults.
	std::stringstream ss;

	// Guard for parameter type
	if(parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
		result.successful = false;
		ss << "\n[Error] Passed parameter is not of Integer Array Type.\n";
	}

	// Guard to ensure that a packet is included in the array
	if(parameter.as_integer_array().size() < 2) {
		result.successful = false;
		ss << "\n[Error] ID Array must contain one or more requested packet\n" <<
			"Usage: [ID1, Rate1, ID2, Rate2, ...]\n";
	}

	// Guard to ensure that there is even entries
	if(parameter.as_integer_array().size() % 2 != 0) {
		result.successful = false;
		ss << "\n[Error] ID Array must contain an even number of entries\n"<<
			"Usage: [ID1, Rate1, ID2, Rate2, ...]\n";
	}

	// Check all elements of the request array
	for(unsigned int i = 0; i < parameter.as_integer_array().size(); i++) {
		// if even (ID)
		int64_t element = parameter.as_integer_array().at(i);
		if(i%2 == 0) {
			// Check for valid ID
			if( element < 0 || 	// below range
			(element >= end_system_packets && element < START_STATE_PACKETS) || // system-state gap
			(element >= end_state_packets && element < START_CONFIGURATION_PACKETS) || // state-config gap
			element >= end_configuration_packets) { // above range
				result.successful = false;
				ss << "\n[Error] ID: " << element << "\t isn't a valid packet.\n";
                        } else if (!isRosDriverPacketId(element)) {
                          result.successful = false;
                          ss << "\n[Error] ID: " << element
                             << " isn't supported by the ROS driver's packet "
                                "definitions.\n";
                        }
                } else { // If odd (Period)
                  if (element < MIN_PACKET_PERIOD ||
                      element > MAX_PACKET_PERIOD) {
                    result.successful = false;
                    ss << "\n[Error] Period: " << element
                       << "\t isn't a valid period.\n";
                  }
                }
        }

        if (!result.successful) {
          result.reason = ss.str();
        }
        return result;
}

/**
 * @brief Function to Update the Packet Request parameter, create temporary service client and update the device using service
 *
 * @param parameter const rclcpp::Parameter. updated Packet Request parameter
 */
void Driver::updatePacketRequest(const rclcpp::Parameter& parameter) {

	packet_request_ = parameter.as_integer_array();

	// Create and fill a periods format.
	std::vector<adnav_interfaces::msg::PacketPeriod> packet_periods;
	for(uint64_t i = 0; (i+i) < packet_request_.size(); i++) {
		adnav_interfaces::msg::PacketPeriod period;
		period.packet_id = packet_request_[i+i];
		period.packet_period = packet_request_[i+i+1];
		packet_periods.push_back(period);
	}

	(void) SendPacketPeriods(packet_periods);
}

/**
 * @brief Function to validate the proposed parameter change to the Packet Timer parameter.
 *
 * @param parameter const rclcpp::Parameter. proposed change to the Packet Timer parameter.
 * @return returns a SetParametersResult message containing a success value and a string descriptor.
 */
rcl_interfaces::msg::SetParametersResult Driver::validatePacketTimer(const rclcpp::Parameter& parameter) {
	rcl_interfaces::msg::SetParametersResult result;
	result.reason = "";
	result.successful = true;

	// Stringstream to stream in faults.
	std::stringstream ss;

	// Guard for parameter type
	if(parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
		result.successful = false;
		ss << "\n[Error] Passed parameter is not of Integer Type.\n";
	}

	// Guard for timer range
	if(parameter.as_int() < MIN_TIMER_PERIOD || parameter.as_int() > MAX_TIMER_PERIOD) {
		result.successful = false;
		ss << "\n[Error] Packet Timer Period " << parameter.as_int() << " is invalid.";
		result.reason = ss.str();
	}

	if(!result.successful)	 {
		result.reason = ss.str();
	}
	return result;
}

/**
 * @brief Function to Update the PacketTimer parameter, then call for it to be sent to the device.
 *
 * @param parameter const rclcpp::Parameter. updated PacketTimer parameter
 */
void Driver::updatePacketTimer(const rclcpp::Parameter& parameter) {
	packet_timer_period_ = (int) parameter.as_int();

	// Send to the device.
	(void) SendPacketTimer(packet_timer_period_);
}

//~~~~~~ NTRIP Functions

/**
 * @brief Function to Update the NTRIP service with new parameters.
 */
void Driver::updateNTRIPClientService() {
	// check if the service is running, if so stop it
	if (ntrip_client_.get() != nullptr && ntrip_client_->service_running()) {
		ntrip_client_->stop();
	}

	if (rtcm_logger_.is_open()) rtcm_logger_.closeFile();

	// Guard to stop execution if request enable is false.
	if (ntrip_state_.en == false) return;

	// create new client instance with new parameters. Deletes old instance.
	ntrip_client_ = std::make_unique<adnav::ntrip::Client>(ntrip_state_.ip,
		ntrip_state_.port,
		ntrip_state_.username,
		ntrip_state_.password,
		ntrip_state_.mountpoint,
		[this](const std::string& msg) { RCLCPP_INFO(this->get_logger(), "%s", msg.c_str()); },
		[this](const std::string& msg) { RCLCPP_ERROR(this->get_logger(), "%s", msg.c_str()); },
		"NTRIP AdNavRos/2.0");

	ntrip_client_->OnReceived(std::bind(
			&Driver::NtripReceiveFunction,
			this,
			std::placeholders::_1,
			std::placeholders::_2));

	ntrip_client_->set_report_interval(DEFAULT_GPGGA_REPORT_PERIOD);
	ntrip_client_->set_location(llh_.latitude, llh_.longitude, llh_.height);

	// Guard to stop bad hostend return.
	if(ntrip_state_.he != nullptr) {
		rtcm_logger_.openFile((std::string("Log_") + std::string(ntrip_state_.he->h_name)), ".rtcm", log_path_);
	}
}

/**
 * @brief Function to decode the host string and place relevant data into struct.
 *
 * @param host string containing host or ip followed by port
 */
void Driver::getDataFromHostStr(const std::string& host) {
	// split the string using the ':' character
	std::vector<std::string> split_string = adnav::utils::splitStr(host, ':');

	// if the string is invalid.
	if(split_string.size() != 2) {
		RCLCPP_ERROR(this->get_logger(), "Invalid Host String");
		this->set_parameter(rclcpp::Parameter("ntrip_enable", false));
	}

	struct in_addr addr;
	// Get the IP from the string.
	if(adnav::utils::validateIP(split_string.front()) == true) {
		if(inet_pton(AF_INET, split_string.front().c_str(), &addr) == 0) {
			RCLCPP_ERROR(this->get_logger(), "Invalid Address.");
			return;
		}
		ntrip_state_.he = gethostbyaddr((char*) &addr, sizeof(addr), AF_INET);
		if(ntrip_state_.he == nullptr) {
			ntrip_state_.he = gethostbyname(split_string.front().c_str());
		}
	} else {
		ntrip_state_.he = gethostbyname(split_string.front().c_str());
	}

	if(ntrip_state_.he == nullptr) return;

	char ip[INET_ADDRSTRLEN];
	inet_ntop(AF_INET, (struct in_addr*) ntrip_state_.he->h_addr_list[0], ip, INET_ADDRSTRLEN);

	ntrip_state_.ip = std::string(ip);


	// Get the Port from the string
	ntrip_state_.port = atoi(split_string.back().c_str());

	return;
}

/**
 * @brief Function to take the incoming buffer from the NTRIP client, place it into ANPP Packet 55
 * (RTCM Corrections Packet) and send it to the device.
 *
 * @param buffer the character buffer containing RTCM data.
 * @param size size of the RTCM corrections buffer.
 */
void Driver::NtripReceiveFunction(const char* buffer, int size) {
	std::stringstream ss;
	an_packet_t* an_packet;
	rtcm_corrections_packet_t rtcm_corrections_packet;
	std::string received(buffer, size);

	// Write to the logfile.
	rtcm_logger_.writeAndIncrement(buffer, size);

	ss << "Recieved [" << size << "]:\n";
	// for each byte in the buffer
	int buffer_idx = 0;
	int number_of_full_size_anpp = floor(size / 255);
	int size_of_last_packet = size % 255;
	for (int i = 0; i < number_of_full_size_anpp; ++i) {
		// Write to the debug string
		char buf[10];
		sprintf(buf, "%02X ", static_cast<uint8_t>(buffer[buffer_idx]));
		ss << buf;

		rtcm_corrections_packet.packet_data = (uint8_t*)(&buffer[buffer_idx]);
		// The packet is full send it to the device.
		an_packet = encode_rtcm_corrections_packet(&rtcm_corrections_packet, 255);
		RCLCPP_DEBUG(this->get_logger(), "Sending RTCM Corrections Packet with %d bytes", an_packet->length);
		encodeAndSend(an_packet);
		buffer_idx += 255;
	}

	// Send the final partially filled packet only when data remains. An exact multiple
	// of 255 bytes was already sent above; emitting a zero-length packet can confuse the
	// device's RTCM input.
	if (size_of_last_packet > 0) {
		rtcm_corrections_packet.packet_data = (uint8_t*)(&buffer[buffer_idx]);
		an_packet = encode_rtcm_corrections_packet(&rtcm_corrections_packet, size_of_last_packet);
		RCLCPP_DEBUG(this->get_logger(), "Sending RTCM Corrections Packet with %d bytes", an_packet->length);
		encodeAndSend(an_packet);
	}

	ss << std::endl << std::endl;
	RCLCPP_DEBUG(this->get_logger(), "%s", ss.str().c_str());
}

//~~~~~~ Device Communication Functions

/**
 * @brief Function to encode a ANPP packet with a header CRC and LRC, and send it over the open communications method
 *
 * @param an_packet a pointer to an an_packet_t object which will be encoded and send to the device
 */
bool Driver::encodeAndSend(
    an_packet_t* an_packet,
    AcknowledgeIdentity* expected_acknowledgement) {
	if (an_packet == nullptr) {
		RCLCPP_ERROR(this->get_logger(), "Failed to encode ANPP packet");
		return false;
	}
	an_packet_encode(an_packet);
	if (expected_acknowledgement != nullptr) {
		*expected_acknowledgement = {
		    an_packet->id, static_cast<uint16_t>(an_packet_crc(an_packet))};
		std::unique_lock<std::mutex> lock(acknowledge_mutex_);
		pending_acknowledgements_.insert(*expected_acknowledgement);
		received_acknowledgements_.erase(*expected_acknowledgement);
		startup_acknowledgements_awaiting_late_reply_.erase(
		    *expected_acknowledgement);
	}
	// Send encoded packet through the selected communication medium
	const auto packet_size = an_packet_size(an_packet);
	bool complete_write = false;
	{
		std::lock_guard<std::mutex> lock(communicator_write_mutex_);
		const int bytes_written = communicator_->write(an_packet_pointer(an_packet), packet_size);
		if (bytes_written < 0 || static_cast<std::size_t>(bytes_written) != packet_size) {
			RCLCPP_ERROR(this->get_logger(), "Failed to write a complete ANPP packet");
		} else {
			complete_write = true;
		}
	}
	if (!complete_write && expected_acknowledgement != nullptr) {
		std::unique_lock<std::mutex> lock(acknowledge_mutex_);
		pending_acknowledgements_.erase(*expected_acknowledgement);
		received_acknowledgements_.erase(*expected_acknowledgement);
		startup_acknowledgements_awaiting_late_reply_.erase(
		    *expected_acknowledgement);
	}
	// Free the packet to avoid memory leaks
	an_packet_free(&an_packet);
	return complete_write;
}

/**
 * @brief Function to handle the acknowledgement of configuration from a device in a thread safe manner.
 *
 * Needs to interact with the reading thread to receive the packet. Uses a conditional variable to flag when a
 * packet has been received.
 *
 * @return Raw Acknowledge Message
 */
adnav_interfaces::msg::RawAcknowledge Driver::AcknowledgeHandler(
    const AcknowledgeIdentity& expected) {
	// make acknowledgement data structure
	adnav_interfaces::msg::RawAcknowledge msg;

	// Wait for an acknowledge packet to be received.
	std::unique_lock<std::mutex> lock(acknowledge_mutex_);
	const bool received = srv_cv_.wait_for(
	    lock, std::chrono::seconds(DEFAULT_TIMEOUT), [&] {
		    return received_acknowledgements_.find(expected) !=
		           received_acknowledgements_.end();
	    });
	if (!received) {
		pending_acknowledgements_.erase(expected);
		startup_acknowledgements_awaiting_late_reply_.erase(expected);
		RCLCPP_ERROR(this->get_logger(),
		             "Acknowledgement timeout for packet ID %u CRC %u",
		             static_cast<unsigned int>(expected.packet_id),
		             static_cast<unsigned int>(expected.packet_crc));
		msg.result = 1;
		return msg;
	}

	const auto acknowledgement = received_acknowledgements_.find(expected);
	if (acknowledgement == received_acknowledgements_.end()) {
		pending_acknowledgements_.erase(expected);
		startup_acknowledgements_awaiting_late_reply_.erase(expected);
		RCLCPP_ERROR(this->get_logger(),
		             "Acknowledgement state missing for packet ID %u CRC %u",
		             static_cast<unsigned int>(expected.packet_id),
		             static_cast<unsigned int>(expected.packet_crc));
		msg.result = 1;
		return msg;
	}
	msg.id = acknowledgement->second.packet_id;
	msg.crc = acknowledgement->second.packet_crc;
	msg.result = acknowledgement->second.acknowledge_result;
	received_acknowledgements_.erase(acknowledgement);
	pending_acknowledgements_.erase(expected);
	startup_acknowledgements_awaiting_late_reply_.erase(expected);

	return msg;
}

bool Driver::takeAcknowledgement(const AcknowledgeIdentity& expected,
                                 acknowledge_packet_t& acknowledgement) {
	std::unique_lock<std::mutex> lock(acknowledge_mutex_);
	auto matched = received_acknowledgements_.find(expected);
	if (matched == received_acknowledgements_.end()) {
		return false;
	}
	acknowledgement = matched->second;
	received_acknowledgements_.erase(matched);
	pending_acknowledgements_.erase(expected);
	startup_acknowledgements_awaiting_late_reply_.erase(expected);
	return true;
}

/**
 * @brief Function to send the packet Timer to the device and await the acknowledgement.
 *
 * @param packet_timer_period Period for the packet rates in microseconds.
 * @param utc_sync Synchronize with UTC time. True by default.
 * @param permanent Is this a permanent change. True by default.
 * @return acknowledgement Message
 */
bool Driver::sendPacketTimer(int packet_timer_period, bool utc_sync,
                             bool permanent, AcknowledgeIdentity& expected) {
	RCLCPP_DEBUG_STREAM(this->get_logger(), "Incoming Packet Timer Request:\nUTC Sync: " <<
		(utc_sync ? "True\n":"False\n") <<
		"\tPermanent: " << (permanent ? "True\n":"False\n") <<
		"\tPeriod (μs): " << packet_timer_period << "\n");

	// Create a periods packet.
	packet_timer_period_packet_t packet_timer_period_packet;
	an_packet_t *an_packet;

	// set packet to 0
	memset(&packet_timer_period_packet, 0, sizeof(packet_timer_period_packet));

	// Fill the packet
	packet_timer_period_packet.permanent = permanent;
	packet_timer_period_packet.utc_synchronisation = utc_sync;
	packet_timer_period_packet.packet_timer_period = packet_timer_period;

	// Send the packet.
	RCLCPP_INFO(this->get_logger(), "Sending Packet Timer Request to device.");
	an_packet = encode_packet_timer_period_packet(&packet_timer_period_packet);
	return encodeAndSend(an_packet, &expected);
}

adnav_interfaces::msg::RawAcknowledge Driver::SendPacketTimer(
    int packet_timer_period, bool utc_sync, bool permanent) {
	std::lock_guard<std::mutex> request_lock(acknowledge_request_mutex_);
	AcknowledgeIdentity expected{};
	if (!sendPacketTimer(packet_timer_period, utc_sync, permanent, expected)) {
		adnav_interfaces::msg::RawAcknowledge failure;
		failure.result = 1;
		return failure;
	}
	return AcknowledgeHandler(expected);
}

/**
 * @brief Function to send the packet Timer to the device and await the acknowledgement.
 *
 * @param periods Vector of packet periods to be sent to the device.
 * @param clear_existing Boolean value for overwriting existing packet periods. Default = True.
 * @param permanent Boolean value for overwriting configuration memory. Default = True.
 * @return acknowledgement Message
 */
bool Driver::sendPacketPeriods(
    const std::vector<adnav_interfaces::msg::PacketPeriod>& periods,
    bool clear_existing, bool permanent, AcknowledgeIdentity& expected) {
	std::stringstream ss;
	ss << "incoming Packet Request:\nClear: " << (clear_existing ? "True\n":"False\n") <<
		"Permanent: " << (permanent ? "True\n":"False\n") <<
		"Number Requested: " << periods.size() << std::endl;

	// Create a periods packet.
	packet_periods_packet_t packet_periods_packet;
	an_packet_t *an_packet;

	// Set contents of packet to 0
	memset(&packet_periods_packet, 0, sizeof(packet_periods_packet));

	// Fill in the packet
	packet_periods_packet.permanent = permanent;
	packet_periods_packet.clear_existing_packets = clear_existing;

	int j = 0;
	for(adnav_interfaces::msg::PacketPeriod i : periods) {
		ss << "\tID: " << (int)i.packet_id << "\tPeriod: "<< i.packet_period << std::endl;
		packet_periods_packet.packet_periods[j].packet_id = i.packet_id;
		packet_periods_packet.packet_periods[j].period = i.packet_period;
		j++;
	}

	RCLCPP_DEBUG(this->get_logger(), "%s", ss.str().c_str());

	RCLCPP_INFO(this->get_logger(), "Sending Packet Periods Request to device.");
	an_packet = encode_packet_periods_packet(&packet_periods_packet);
	return encodeAndSend(an_packet, &expected);
}

/**
 * @brief Read ANPP 185, replace only the primary GNSS antenna lever arm, and send the complete
 * packet. Fields not changed here remain as stored on the device.
 *
 * @return false if the current packet could not be read (nothing is written, so device-stored
 * offsets are not overwritten) or the write failed; true once the write is pending acknowledgement.
 */
bool Driver::sendGnssAntennaOffset(bool permanent, AcknowledgeIdentity& expected) {
	installation_alignment_packet_t installation_alignment_packet{};
	if (!readInstallationAlignmentPacket(installation_alignment_packet)) {
		RCLCPP_ERROR(this->get_logger(),
			"Timed out reading Installation Alignment Packet (ANPP 185); skipping the YAML GNSS "
			"antenna offset write so device-stored offsets are not overwritten.");
		return false;
	}

	RCLCPP_INFO(this->get_logger(),
		"Sending GNSS antenna offset [%f, %f, %f] to device (permanent=%d).",
		gnss_antenna_offset_[0], gnss_antenna_offset_[1], gnss_antenna_offset_[2], permanent);
	installation_alignment_packet.permanent = permanent;
	for (std::size_t axis = 0; axis < gnss_antenna_offset_.size(); ++axis) {
		installation_alignment_packet.gnss_antenna_offset[axis] = gnss_antenna_offset_[axis];
	}

	an_packet_t *an_packet = encode_installation_alignment_packet(&installation_alignment_packet);
	return encodeAndSend(an_packet, &expected);
}

/**
 * @brief Request ANPP 185 and wait for the device's reply by pumping the shared receive decoder.
 *
 * Only valid during startup, before the executor spins the read timer, so nothing else is
 * consuming the communicator.
 */
bool Driver::readInstallationAlignmentPacket(installation_alignment_packet_t &packet) {
	{
		std::lock_guard<std::mutex> lock(installation_alignment_mutex_);
		installation_alignment_received_ = false;
	}

	if (!encodeAndSend(encode_request_packet(packet_id_installation_alignment))) {
		return false;
	}

	auto &an_decoder = receive_decoder_;
	const auto deadline = std::chrono::steady_clock::now() +
		std::chrono::seconds(DEFAULT_TIMEOUT);

	while (std::chrono::steady_clock::now() < deadline) {
		const int bytes_received = communicator_->read(
			an_decoder_pointer(&an_decoder), an_decoder_size(&an_decoder));
		if (bytes_received > 0) {
			decodePackets(an_decoder, bytes_received);
		}

		{
			std::lock_guard<std::mutex> lock(installation_alignment_mutex_);
			if (installation_alignment_received_) {
				packet = installation_alignment_packet_;
				return true;
			}
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	return false;
}

/**
 * @brief Function to send a Dual Antenna Configuration Packet (ANPP 196) to the device.
 *
 * ADV-153: describes the fixed, physical mounting relationship between the primary and secondary
 * GNSS antennas so the device can resolve heading from their baseline (independent of RTK). In
 * automatic mode, only the coarse front/rear/left/right relationship is needed - the device
 * solves the exact baseline vector itself from GNSS over time, so mismatched/unequal antenna
 * separation distances (e.g. one overhanging mount much closer to the unit than the other) don't
 * need to be measured or match. Manual mode instead requires precisely measuring the offset by
 * hand.
 *
 * @param automatic_offset_enabled True to let the device solve the baseline itself (only
 * automatic_offset_orientation is used); false to use the precise manual_offset vector instead.
 * @param automatic_offset_orientation One of dual_antenna_automatic_offset_orientation_e - only
 * used when automatic_offset_enabled is true.
 * @param manual_offset Offset from the secondary to the primary antenna in metres, in the
 * device's own body frame (FRD, X-forward) - only used when automatic_offset_enabled is false.
 * @param permanent Boolean value for overwriting configuration memory.
 * @param expected Receives the identity of the Acknowledge Packet to wait for.
 * @return true if the packet was written to the device.
 */
bool Driver::sendDualAntennaConfiguration(
    bool automatic_offset_enabled, uint8_t automatic_offset_orientation,
    const std::array<float, 3>& manual_offset, bool permanent,
    AcknowledgeIdentity& expected) {
	RCLCPP_INFO(this->get_logger(),
		"Sending Dual Antenna Configuration Request to device (automatic_offset_enabled=%d, "
		"automatic_offset_orientation=%d, manual_offset=[%f, %f, %f], permanent=%d).",
		automatic_offset_enabled, automatic_offset_orientation,
		manual_offset[0], manual_offset[1], manual_offset[2], permanent);

	dual_antenna_configuration_packet_t dual_antenna_configuration_packet;
	an_packet_t *an_packet;

	memset(&dual_antenna_configuration_packet, 0, sizeof(dual_antenna_configuration_packet));
	dual_antenna_configuration_packet.permanent = permanent;
	dual_antenna_configuration_packet.options.b.automatic_offset_enabled = automatic_offset_enabled;
	dual_antenna_configuration_packet.automatic_offset_orientation = automatic_offset_orientation;
	dual_antenna_configuration_packet.manual_offset[0] = manual_offset[0];
	dual_antenna_configuration_packet.manual_offset[1] = manual_offset[1];
	dual_antenna_configuration_packet.manual_offset[2] = manual_offset[2];

	an_packet = encode_dual_antenna_configuration_packet(&dual_antenna_configuration_packet);
	return encodeAndSend(an_packet, &expected);
}

adnav_interfaces::msg::RawAcknowledge Driver::SendPacketPeriods(
    const std::vector<adnav_interfaces::msg::PacketPeriod>& periods,
    bool clear_existing, bool permanent) {
	std::lock_guard<std::mutex> request_lock(acknowledge_request_mutex_);
	AcknowledgeIdentity expected{};
	if (!sendPacketPeriods(periods, clear_existing, permanent, expected)) {
		adnav_interfaces::msg::RawAcknowledge failure;
		failure.result = 1;
		return failure;
	}
	return AcknowledgeHandler(expected);
}

//~~~~~~ Decoders

/**
 * @brief Function to decode packets in the decoder and fill out ROS messages
 *
 * @param an_decoder instance of the decoder loaded with data to be decoded.
 * @param bytes number of bytes within the decoders buffer.
 */
void Driver::decodePackets(an_decoder_t &an_decoder, const int &bytes) {
	// If there are bytes to be decoded.
	an_packet_t* an_packet;
	if (bytes > 0) {

		anpp_logger_.writeAndIncrement(reinterpret_cast<char*>(an_decoder_pointer(&an_decoder)), bytes);
		// Increment the decode buffer length by the number of bytes received
		an_decoder_increment(&an_decoder, bytes);

		// Decode all the packets in the buffer
		while ((an_packet = an_packet_decode(&an_decoder)) != NULL)
		 {
			RCLCPP_DEBUG(this->get_logger(), "ID: %d", an_packet->id);

			switch (an_packet->id) {
			case packet_id_device_information:
				deviceInfoDecoder(an_packet);
				break;
			case packet_id_acknowledge:
				acknowledgeDecoder(an_packet);
				break;
			case packet_id_installation_alignment:
				installationAlignmentDecoder(an_packet);
				break;
			case packet_id_system_state:
				systemStateRosDecoder(an_packet);
				break;
			case packet_id_quaternion_orientation_standard_deviation:
				quartOrientSDRosDriver(an_packet);
				break;
			case packet_id_euler_orientation_standard_deviation:
				eulerStdDevRosDecoder(an_packet);
				break;
			case packet_id_raw_sensors:
				rawSensorsRosDecoder(an_packet);
				break;
			case packet_id_raw_gnss:
				rawGnssDecoder(an_packet);
				break;
			case packet_id_status:
				statusRosDecoder(an_packet);
				break;
			case packet_id_position_standard_deviation:
				positionStdDevRosDecoder(an_packet);
				break;
			case packet_id_velocity_standard_deviation:
				velocityStdDevRosDecoder(an_packet);
				break;
			case packet_id_odometer_state:
				odometerStateRosDecoder(an_packet);
				break;
			case packet_id_ned_velocity:
				nedVelocityRosDecoder(an_packet);
				break;
			case packet_id_ecef_position:
				ecefPosRosDecoder(an_packet);
				break;
			case packet_id_body_velocity:
				bodyVelocityRosDecoder(an_packet);
				break;
			case packet_id_body_acceleration:
				bodyAccelRosDecoder(an_packet);
				break;
			case packet_id_euler_orientation:
				eulerOrientationRosDecoder(an_packet);
				break;
			case packet_id_quaternion_orientation:
				quaternionOrientRosDecoder(an_packet);
				break;
			case packet_id_angular_velocity:
				angularVelRosDecoder(an_packet);
				break;
			case packet_id_angular_acceleration:
				angularAccelRosDecoder(an_packet);
				break;
			default:
				if (isRosDriverPacketId(an_packet->id)) {
					RCLCPP_ERROR(
						this->get_logger(),
						"ROS driver packet definition is missing a decoder case for PACKET_ID: %d",
						an_packet->id);
				} else {
					RCLCPP_DEBUG(
						this->get_logger(),
						"Ignoring packet not handled by the ROS driver. PACKET_ID: %d",
						an_packet->id);
				}
				break;
			}
			an_packet_free(&an_packet);
		} // while an_packet != NULL
	}// if bytes > 0
}

/**
 * @brief Function to decode a acknowledgement packet and notify relevant services.
 *
 * @param an_packet pointer to a an_packet_t object from which to decode the information.
 */
void Driver::acknowledgeDecoder(an_packet_t* an_packet) {
	acknowledge_packet_t acknowledgement{};
	if (decode_acknowledge_packet(&acknowledgement, an_packet) != 0) {
		RCLCPP_WARN(this->get_logger(), "Error decoding Acknowledge Packet");
		return;
	}

	RCLCPP_DEBUG(this->get_logger(), "acknowledgement received.\nID: %d\nResult: %d\n",
		acknowledgement.packet_id, acknowledgement.acknowledge_result);

	const AcknowledgeIdentity identity{acknowledgement.packet_id,
	                                   acknowledgement.packet_crc};
	std::unique_lock<std::mutex> lock(acknowledge_mutex_);
	auto pending = pending_acknowledgements_.find(identity);
	if (pending == pending_acknowledgements_.end() ||
	    !acknowledgementMatches(*pending, acknowledgement)) {
		RCLCPP_DEBUG(this->get_logger(),
		             "Ignoring unmatched Acknowledge Packet (ID: %u, CRC: %u)",
		             static_cast<unsigned int>(acknowledgement.packet_id),
		             static_cast<unsigned int>(acknowledgement.packet_crc));
		return;
	}

	// Report a startup config whose matching reply arrived after its wait.
	auto late_reply =
	    startup_acknowledgements_awaiting_late_reply_.find(identity);
	if (late_reply != startup_acknowledgements_awaiting_late_reply_.end()) {
		if (acknowledgement.acknowledge_result == acknowledge_success) {
			RCLCPP_INFO(this->get_logger(),
				"%s: Acknowledge Packet arrived after the startup wait and was accepted by device.",
				late_reply->second.c_str());
		} else {
			RCLCPP_ERROR(this->get_logger(),
				"%s: Acknowledge Packet arrived after the startup wait and was REJECTED by device "
				"(Acknowledge result=%d - see acknowledge_result_e in ins_packets.h).",
				late_reply->second.c_str(), acknowledgement.acknowledge_result);
		}
		startup_acknowledgements_awaiting_late_reply_.erase(late_reply);
		pending_acknowledgements_.erase(pending);
		return;
	}

	received_acknowledgements_[identity] = acknowledgement;
	lock.unlock();
	srv_cv_.notify_all();
}

void Driver::installationAlignmentDecoder(an_packet_t* an_packet) {
	installation_alignment_packet_t packet{};
	if (decode_installation_alignment_packet(&packet, an_packet) != 0) {
		RCLCPP_WARN(this->get_logger(), "Error decoding Installation Alignment Packet");
		return;
	}

	{
		std::lock_guard<std::mutex> lock(installation_alignment_mutex_);
		installation_alignment_packet_ = packet;
		installation_alignment_received_ = true;
	}
}

/**
 * @brief Function to decode a device information packet and output its contents to the ROS logger
 *
 * @param an_packet pointer to a an_packet_t object from which to decode the information.
 */
void Driver::deviceInfoDecoder(an_packet_t* an_packet) {
	// Decode packet and warn if error.
	if(decode_device_information_packet(&device_information_packet_, an_packet))
	 {
		RCLCPP_WARN(this->get_logger(), "Error decoding device information Packet");
	}
	// since multiple packets may be requested before the device responds. ensure only one gets printed per second.
	RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Device Information:\n"
			<< "Device ID: " <<	device_information_packet_.device_id <<
			"\nVersion:" <<
			"\n  Software: " << device_information_packet_.software_version <<
			"\n  Hardware: " << device_information_packet_.hardware_revision <<
			"\nSerial Number: " << std::hex << device_information_packet_.serial_number[0] <<
				device_information_packet_.serial_number[1] << device_information_packet_.serial_number[2]
			<< std::endl
			);

}

/**
 * @brief Function to decode the System State ANPP Packet (ANPP.20).
 *
 * This function accesses in a thread safe manner the class stored ROS messages, placed relevant information into them,
 * then using the publishing control variable, requests a publisher thread to publish the message.
 *
 * @param an_packet a pointer to an an_packet_t object which will be decoded.
 */
void Driver::systemStateRosDecoder(an_packet_t* an_packet) {
  const auto receipt = receiptTime();
  system_state_packet_t packet;
  if (decode_system_state_packet(&packet, an_packet) != 0) {
    return;
  }

  std::unique_lock<std::mutex> lock(messages_mutex_);
  const auto packet20_candidate = packet20Time(packet, receipt);
  const int64_t previous_stamp = std::max(
      rclcpp::Time(nav_fix_msg_.header.stamp,
                   this->get_clock()->get_clock_type())
          .nanoseconds(),
      rclcpp::Time(imu_msg_.header.stamp,
                   this->get_clock()->get_clock_type())
          .nanoseconds());
  const int64_t monotonic_stamp = monotonicStampNanoseconds(
      packet20_candidate.nanoseconds(), previous_stamp);
  const rclcpp::Time stamp(monotonic_stamp,
                           this->get_clock()->get_clock_type());
  stampHeader(nav_fix_msg_.header, stamp);
  latest_packet20_stamp_ = rclcpp::Time(
      nav_fix_msg_.header.stamp, this->get_clock()->get_clock_type());
  have_packet20_stamp_ = true;
  stampImuMessage(receipt);
  switch (packet.filter_status.b.gnss_fix_type) {
  case gnss_fix_2d:
  case gnss_fix_3d:
    nav_fix_msg_.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    break;
  case gnss_fix_sbas:
  case gnss_fix_omnistar:
    nav_fix_msg_.status.status =
        sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX;
    break;
  case gnss_fix_differential:
  case gnss_fix_rtk_float:
  case gnss_fix_rtk_fixed:
    nav_fix_msg_.status.status =
        sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    break;
  default:
    nav_fix_msg_.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    break;
  }
  nav_fix_msg_.latitude = packet.latitude * RADIANS_TO_DEGREES;
  nav_fix_msg_.longitude = packet.longitude * RADIANS_TO_DEGREES;
  nav_fix_msg_.altitude = packet.height;

  double east_variance = 0.0;
  double north_variance = 0.0;
  double up_variance = 0.0;
  if (standardDeviationToVariance(packet.standard_deviation[1],
                                  east_variance) &&
      standardDeviationToVariance(packet.standard_deviation[0],
                                  north_variance) &&
      standardDeviationToVariance(packet.standard_deviation[2], up_variance)) {
    nav_fix_msg_.position_covariance = {east_variance,  0.0, 0.0, 0.0,
                                        north_variance, 0.0, 0.0, 0.0,
                                        up_variance};
    nav_fix_msg_.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  } else {
    nav_fix_msg_.position_covariance.fill(0.0);
    nav_fix_msg_.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  }

  llh_.latitude = nav_fix_msg_.latitude;
  llh_.longitude = nav_fix_msg_.longitude;
  llh_.height = nav_fix_msg_.altitude;
  if (ntrip_client_ != nullptr) {
    ntrip_client_->set_location(llh_.latitude, llh_.longitude, llh_.height);
  }

  twist_msg_.linear.x = packet.velocity[0];
  twist_msg_.linear.y = packet.velocity[1];
  twist_msg_.linear.z = packet.velocity[2];
  twist_msg_.angular.x = packet.angular_velocity[0];
  twist_msg_.angular.y = packet.angular_velocity[1];
  twist_msg_.angular.z = packet.angular_velocity[2];
  markUpdate(kPacket20Update);
}

void Driver::ecefPosRosDecoder(an_packet_t* an_packet) {
  ecef_position_packet_t packet;
  if (decode_ecef_position_packet(&packet, an_packet) != 0) {
    return;
  }
  std::unique_lock<std::mutex> lock(messages_mutex_);
  pose_msg_.position.x = packet.position[0];
  pose_msg_.position.y = packet.position[1];
  pose_msg_.position.z = packet.position[2];
  have_ecef_position_ = true;
  markUpdate(kPacket33Update);
}

void Driver::quartOrientSDRosDriver(an_packet_t* an_packet) {
  quaternion_orientation_standard_deviation_packet_t packet;
  if (decode_quaternion_orientation_standard_deviation_packet(&packet,
                                                              an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(quaternion_std_dev_msg_.header, stamp);
  setAnppHeader(quaternion_std_dev_msg_.anpp_header, an_packet);
  quaternion_std_dev_msg_.standard_deviation.w = packet.standard_deviation[0];
  quaternion_std_dev_msg_.standard_deviation.x = packet.standard_deviation[1];
  quaternion_std_dev_msg_.standard_deviation.y = packet.standard_deviation[2];
  quaternion_std_dev_msg_.standard_deviation.z = packet.standard_deviation[3];
  markUpdate(kPacket27Update);
}

void Driver::rawSensorsRosDecoder(an_packet_t* an_packet) {
  raw_sensors_packet_t packet;
  if (decode_raw_sensors_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);

  stampHeader(mag_field_msg_.header, stamp);
  mag_field_msg_.magnetic_field.x = packet.magnetometers[0];
  mag_field_msg_.magnetic_field.y = packet.magnetometers[1];
  mag_field_msg_.magnetic_field.z = packet.magnetometers[2];

  stampHeader(imu_raw_msg_.header, stamp);
  imu_raw_msg_.orientation_covariance.fill(-1.0);
  imu_raw_msg_.angular_velocity_covariance.fill(-1.0);
  imu_raw_msg_.linear_acceleration_covariance.fill(-1.0);
  // Packet 28 is native FRD; publish the state-estimation IMU vectors in FLU.
  const auto acceleration_flu = frdToFlu(tf2::Vector3(
      packet.accelerometers[0], packet.accelerometers[1], packet.accelerometers[2]));
  const auto angular_velocity_flu = frdToFlu(tf2::Vector3(
      packet.gyroscopes[0], packet.gyroscopes[1], packet.gyroscopes[2]));
  imu_raw_msg_.linear_acceleration.x = acceleration_flu.x();
  imu_raw_msg_.linear_acceleration.y = acceleration_flu.y();
  imu_raw_msg_.linear_acceleration.z = acceleration_flu.z();
  imu_raw_msg_.angular_velocity.x = angular_velocity_flu.x();
  imu_raw_msg_.angular_velocity.y = angular_velocity_flu.y();
  imu_raw_msg_.angular_velocity.z = angular_velocity_flu.z();

  stampHeader(baro_msg_.header, stamp);
  baro_msg_.fluid_pressure = packet.pressure;
  stampHeader(temp_msg_.header, stamp);
  temp_msg_.temperature = packet.pressure_temperature;
  if (have_euler_orientation_) {
    stampImuMessage(stamp);
  }
  markUpdate(kPacket28Update);
}

void Driver::rawGnssDecoder(an_packet_t* an_packet) {
  raw_gnss_packet_t packet{};
  if (decode_raw_gnss_packet(&packet, an_packet) != 0) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Failed to decode ANPP Raw GNSS Packet 29 (length=%u).",
        static_cast<unsigned int>(an_packet->length));
    return;
  }

  const auto fix_type = static_cast<uint8_t>(packet.flags.b.fix_type);
  const char* fix_type_name = "unknown";
  switch (fix_type) {
  case gnss_fix_none:
    fix_type_name = "no_fix";
    break;
  case gnss_fix_2d:
    fix_type_name = "2D";
    break;
  case gnss_fix_3d:
    fix_type_name = "3D";
    break;
  case gnss_fix_sbas:
    fix_type_name = "SBAS";
    break;
  case gnss_fix_differential:
    fix_type_name = "differential";
    break;
  case gnss_fix_omnistar:
    fix_type_name = "PPP/OmniSTAR";
    break;
  case gnss_fix_rtk_float:
    fix_type_name = "RTK_float";
    break;
  case gnss_fix_rtk_fixed:
    fix_type_name = "RTK_fixed";
    break;
  }

  const auto has_status_bit = [&packet](unsigned int bit) {
    return (packet.flags.r & (1u << bit)) != 0;
  };
  const bool antenna1_disconnected = has_status_bit(10);
  const bool antenna2_disconnected = has_status_bit(11);
  const bool antenna1_short = has_status_bit(12);
  const bool antenna2_short = has_status_bit(13);
  const bool gnss1_failure = has_status_bit(14);
  const bool gnss2_failure = has_status_bit(15);
  const bool has_receiver_fault =
      antenna1_disconnected || antenna2_disconnected || antenna1_short ||
      antenna2_short || gnss1_failure || gnss2_failure;

  const auto yes_no = [](bool value) { return value ? "yes" : "no"; };
  RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "ANPP Packet 29 raw GNSS (receiver point; not lever-arm corrected): "
      "fix=%s(%u), time=%u.%06u (valid=%s), "
      "position=(lat=%.8f deg, lon=%.8f deg, height=%.3f m), "
      "position_std=(lat=%.3f m, lon=%.3f m, height=%.3f m), "
      "velocity_NED=(N=%.3f, E=%.3f, D=%.3f m/s; valid=%s), "
      "external_gnss=%s, dual_antenna=(tilt_valid=%s, tilt=%.2f deg +/- "
      "%.2f deg; heading_valid=%s, heading=%.2f deg +/- %.2f deg; "
      "floating_ambiguity=%s), antenna1_disconnected=%s, "
      "antenna2_disconnected=%s, antenna1_short=%s, antenna2_short=%s, "
      "gnss1_failure=%s, gnss2_failure=%s, raw_status=0x%04X",
      fix_type_name, static_cast<unsigned int>(fix_type),
      static_cast<unsigned int>(packet.unix_time_seconds),
      static_cast<unsigned int>(packet.microseconds),
      yes_no(packet.flags.b.time_valid),
      packet.position[0] * RADIANS_TO_DEGREES,
      packet.position[1] * RADIANS_TO_DEGREES, packet.position[2],
      packet.position_standard_deviation[0],
      packet.position_standard_deviation[1],
      packet.position_standard_deviation[2], packet.velocity[0],
      packet.velocity[1], packet.velocity[2],
      yes_no(packet.flags.b.velocity_valid),
      yes_no(packet.flags.b.external_gnss), yes_no(packet.flags.b.tilt_valid),
      packet.tilt * RADIANS_TO_DEGREES,
      packet.tilt_standard_deviation * RADIANS_TO_DEGREES,
      yes_no(packet.flags.b.heading_valid),
      packet.heading * RADIANS_TO_DEGREES,
      packet.heading_standard_deviation * RADIANS_TO_DEGREES,
      yes_no(has_status_bit(8)), yes_no(antenna1_disconnected),
      yes_no(antenna2_disconnected), yes_no(antenna1_short),
      yes_no(antenna2_short), yes_no(gnss1_failure), yes_no(gnss2_failure),
      static_cast<unsigned int>(packet.flags.r));

  if (fix_type == gnss_fix_none || has_receiver_fault) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "ANPP Packet 29 reports GNSS issue: fix=%s(%u), "
        "antenna1_disconnected=%s, antenna2_disconnected=%s, "
        "antenna1_short=%s, antenna2_short=%s, gnss1_failure=%s, "
        "gnss2_failure=%s. Check antenna 1/2 connections and confirm how "
        "those ports map to the physical antennas.",
        fix_type_name, static_cast<unsigned int>(fix_type),
        yes_no(antenna1_disconnected), yes_no(antenna2_disconnected),
        yes_no(antenna1_short), yes_no(antenna2_short), yes_no(gnss1_failure),
        yes_no(gnss2_failure));
  }
}

void Driver::statusRosDecoder(an_packet_t* an_packet) {
  status_packet_t packet;
  if (decode_status_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);

  stampHeader(status_packet_msg_.header, stamp);
  setAnppHeader(status_packet_msg_.anpp_header, an_packet);
  status_packet_msg_.system_status.system_failure =
      packet.system_status.b.system_failure;
  status_packet_msg_.system_status.accelerometer_sensor_failure =
      packet.system_status.b.accelerometer_sensor_failure;
  status_packet_msg_.system_status.gyroscope_sensor_failure =
      packet.system_status.b.gyroscope_sensor_failure;
  status_packet_msg_.system_status.magnetometer_sensor_failure =
      packet.system_status.b.magnetometer_sensor_failure;
  status_packet_msg_.system_status.pressure_sensor_failure =
      packet.system_status.b.pressure_sensor_failure;
  status_packet_msg_.system_status.gnss_failure =
      packet.system_status.b.gnss_failure;
  status_packet_msg_.system_status.accelerometer_over_range =
      packet.system_status.b.accelerometer_over_range;
  status_packet_msg_.system_status.gyroscope_over_range =
      packet.system_status.b.gyroscope_over_range;
  status_packet_msg_.system_status.magnetometer_over_range =
      packet.system_status.b.magnetometer_over_range;
  status_packet_msg_.system_status.pressure_over_range =
      packet.system_status.b.pressure_over_range;
  status_packet_msg_.system_status.minimum_temperature_alarm =
      packet.system_status.b.minimum_temperature_alarm;
  status_packet_msg_.system_status.maximum_temperature_alarm =
      packet.system_status.b.maximum_temperature_alarm;
  status_packet_msg_.system_status.internal_data_logging_error =
      packet.system_status.b.internal_data_logging_error;
  status_packet_msg_.system_status.high_voltage_alarm =
      packet.system_status.b.high_voltage_alarm;
  status_packet_msg_.system_status.gnss_antenna_fault =
      packet.system_status.b.gnss_antenna_disconnected;
  status_packet_msg_.system_status.serial_port_overflow_alarm =
      packet.system_status.b.serial_port_overflow_alarm;

  status_packet_msg_.filter_status.orientation_filter_initialised =
      packet.filter_status.b.orientation_filter_initialised;
  status_packet_msg_.filter_status.ins_filter_initialised =
      packet.filter_status.b.ins_filter_initialised;
  status_packet_msg_.filter_status.heading_initialised =
      packet.filter_status.b.heading_initialised;
  status_packet_msg_.filter_status.utc_time_initialised =
      packet.filter_status.b.utc_time_initialised;
  status_packet_msg_.filter_status.gnss_fix_status.gnss_fix_type =
      packet.filter_status.b.gnss_fix_type;
  status_packet_msg_.filter_status.event1_flag =
      packet.filter_status.b.event1_flag;
  status_packet_msg_.filter_status.event2_flag =
      packet.filter_status.b.event2_flag;
  status_packet_msg_.filter_status.internal_gnss_enabled =
      packet.filter_status.b.internal_gnss_enabled;
  status_packet_msg_.filter_status.dual_antenna_heading_active =
      packet.filter_status.b.dual_antenna_heading_active;
  status_packet_msg_.filter_status.velocity_heading_enabled =
      packet.filter_status.b.velocity_heading_enabled;
  status_packet_msg_.filter_status.atmospheric_altitude_enabled =
      packet.filter_status.b.atmospheric_altitude_enabled;
  status_packet_msg_.filter_status.external_position_active =
      packet.filter_status.b.external_position_active;
  status_packet_msg_.filter_status.external_velocity_active =
      packet.filter_status.b.external_velocity_active;
  status_packet_msg_.filter_status.external_heading_active =
      packet.filter_status.b.external_heading_active;

  system_status_msg_ = status_packet_msg_.system_status;
  filter_status_msg_ = status_packet_msg_.filter_status;
  if (status_packet_msg_.system_status.system_failure ||
      status_packet_msg_.system_status.gnss_failure) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Packet 23 reports a system or GNSS failure.");
  }
  markUpdate(kPacket23Update);
}

void Driver::positionStdDevRosDecoder(an_packet_t* an_packet) {
  position_standard_deviation_packet_t packet;
  if (decode_position_standard_deviation_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(position_std_dev_msg_.header, stamp);
  setAnppHeader(position_std_dev_msg_.anpp_header, an_packet);
  position_std_dev_msg_.standard_deviation.latitude =
      packet.standard_deviation[0];
  position_std_dev_msg_.standard_deviation.longitude =
      packet.standard_deviation[1];
  position_std_dev_msg_.standard_deviation.height =
      packet.standard_deviation[2];
  markUpdate(kPacket24Update);
}

void Driver::velocityStdDevRosDecoder(an_packet_t* an_packet) {
  velocity_standard_deviation_packet_t packet;
  if (decode_velocity_standard_deviation_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(velocity_std_dev_msg_.header, stamp);
  setAnppHeader(velocity_std_dev_msg_.anpp_header, an_packet);
  velocity_std_dev_msg_.standard_deviation.north = packet.standard_deviation[0];
  velocity_std_dev_msg_.standard_deviation.east = packet.standard_deviation[1];
  velocity_std_dev_msg_.standard_deviation.down = packet.standard_deviation[2];
  markUpdate(kPacket25Update);
}

void Driver::odometerStateRosDecoder(an_packet_t* an_packet) {
  odometer_state_packet_t packet;
  if (decode_odometer_state_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(odometer_state_msg_.header, stamp);
  setAnppHeader(odometer_state_msg_.anpp_header, an_packet);
  odometer_state_msg_.pulse_count = packet.pulse_count;
  odometer_state_msg_.distance = packet.distance;
  odometer_state_msg_.speed = packet.speed;
  odometer_state_msg_.slip = packet.slip;
  odometer_state_msg_.active = packet.active != 0;
  markUpdate(kPacket51Update);
}

void Driver::eulerStdDevRosDecoder(an_packet_t* an_packet) {
  euler_orientation_standard_deviation_packet_t packet;
  if (decode_euler_orientation_standard_deviation_packet(&packet, an_packet) !=
      0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(euler_std_dev_msg_.header, stamp);
  setAnppHeader(euler_std_dev_msg_.anpp_header, an_packet);
  euler_std_dev_msg_.standard_deviation.roll = packet.standard_deviation[0];
  euler_std_dev_msg_.standard_deviation.pitch = packet.standard_deviation[1];
  euler_std_dev_msg_.standard_deviation.heading = packet.standard_deviation[2];

  double roll_variance = 0.0;
  double pitch_variance = 0.0;
  double heading_variance = 0.0;
  if (standardDeviationToVariance(packet.standard_deviation[0],
                                  roll_variance) &&
      standardDeviationToVariance(packet.standard_deviation[1],
                                  pitch_variance) &&
      standardDeviationToVariance(packet.standard_deviation[2],
                                  heading_variance)) {
    imu_msg_.orientation_covariance.fill(0.0);
    imu_msg_.orientation_covariance[0] = roll_variance;
    imu_msg_.orientation_covariance[4] = pitch_variance;
    imu_msg_.orientation_covariance[8] = heading_variance;
  } else {
    imu_msg_.orientation_covariance.fill(-1.0);
  }
  markUpdate(kPacket26Update);
}

void Driver::nedVelocityRosDecoder(an_packet_t* an_packet) {
  ned_velocity_packet_t packet;
  if (decode_ned_velocity_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(ned_velocity_msg_.header, stamp);
  setAnppHeader(ned_velocity_msg_.anpp_header, an_packet);
  ned_velocity_msg_.velocity.north = packet.velocity[0];
  ned_velocity_msg_.velocity.east = packet.velocity[1];
  ned_velocity_msg_.velocity.down = packet.velocity[2];
  markUpdate(kPacket35Update);
}

void Driver::bodyVelocityRosDecoder(an_packet_t* an_packet) {
  body_velocity_packet_t packet;
  if (decode_body_velocity_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(body_velocity_msg_.header, stamp);
  setAnppHeader(body_velocity_msg_.anpp_header, an_packet);
  body_velocity_msg_.velocity.x = packet.velocity[0];
  body_velocity_msg_.velocity.y = packet.velocity[1];
  body_velocity_msg_.velocity.z = packet.velocity[2];
  markUpdate(kPacket36Update);
}

void Driver::bodyAccelRosDecoder(an_packet_t* an_packet) {
  body_acceleration_packet_t packet;
  if (decode_body_acceleration_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(body_acceleration_msg_.header, stamp);
  setAnppHeader(body_acceleration_msg_.anpp_header, an_packet);
  body_acceleration_msg_.body_acceleration.x = packet.acceleration[0];
  body_acceleration_msg_.body_acceleration.y = packet.acceleration[1];
  body_acceleration_msg_.body_acceleration.z = packet.acceleration[2];
  body_acceleration_msg_.g_force = packet.g_force;
  markUpdate(kPacket38Update);
}

void Driver::eulerOrientationRosDecoder(an_packet_t* an_packet) {
  euler_orientation_packet_t packet;
  if (decode_euler_orientation_packet(&packet, an_packet) != 0) {
    return;
  }
  if (!std::isfinite(packet.orientation[0]) ||
      !std::isfinite(packet.orientation[1]) ||
      !std::isfinite(packet.orientation[2])) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Packet 39 orientation contains a non-finite value.");
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(euler_orientation_msg_.header, stamp);
  setAnppHeader(euler_orientation_msg_.anpp_header, an_packet);
  euler_orientation_msg_.orientation.roll = packet.orientation[0];
  euler_orientation_msg_.orientation.pitch = packet.orientation[1];
  euler_orientation_msg_.orientation.heading = packet.orientation[2];

  // ANPP orientation is NED/FRD; ROS state estimation expects ENU/FLU.
  orientation_ = nedFrdToEnuFlu(packet.orientation[0], packet.orientation[1],
                                 packet.orientation[2]);
  if (!std::isfinite(orientation_.x()) || !std::isfinite(orientation_.y()) ||
      !std::isfinite(orientation_.z()) || !std::isfinite(orientation_.w()) ||
      orientation_.length2() <= 1.0e-12) {
    return;
  }
  orientation_.normalize();
  stampImuMessage(stamp);
  imu_msg_.orientation.x = orientation_.x();
  imu_msg_.orientation.y = orientation_.y();
  imu_msg_.orientation.z = orientation_.z();
  imu_msg_.orientation.w = orientation_.w();
  pose_msg_.orientation.x = orientation_.x();
  pose_msg_.orientation.y = orientation_.y();
  pose_msg_.orientation.z = orientation_.z();
  pose_msg_.orientation.w = orientation_.w();
  have_euler_orientation_ = true;
  markUpdate(kPacket39Update);
}

void Driver::quaternionOrientRosDecoder(an_packet_t* an_packet) {
  quaternion_orientation_packet_t packet;
  if (decode_quaternion_orientation_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(quaternion_orientation_msg_.header, stamp);
  setAnppHeader(quaternion_orientation_msg_.anpp_header, an_packet);
  quaternion_orientation_msg_.orientation.w = packet.orientation[0];
  quaternion_orientation_msg_.orientation.x = packet.orientation[1];
  quaternion_orientation_msg_.orientation.y = packet.orientation[2];
  quaternion_orientation_msg_.orientation.z = packet.orientation[3];
  markUpdate(kPacket40Update);
}

void Driver::angularVelRosDecoder(an_packet_t* an_packet) {
  angular_velocity_packet_t packet;
  if (decode_angular_velocity_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(angular_velocity_msg_.header, stamp);
  setAnppHeader(angular_velocity_msg_.anpp_header, an_packet);
  angular_velocity_msg_.angular_velocity.x = packet.angular_velocity[0];
  angular_velocity_msg_.angular_velocity.y = packet.angular_velocity[1];
  angular_velocity_msg_.angular_velocity.z = packet.angular_velocity[2];
  stampImuMessage(stamp);
  const auto angular_velocity_flu = frdToFlu(tf2::Vector3(
      packet.angular_velocity[0], packet.angular_velocity[1],
      packet.angular_velocity[2]));
  imu_msg_.angular_velocity.x = angular_velocity_flu.x();
  imu_msg_.angular_velocity.y = angular_velocity_flu.y();
  imu_msg_.angular_velocity.z = angular_velocity_flu.z();
  markUpdate(kPacket42Update);
}

void Driver::angularAccelRosDecoder(an_packet_t* an_packet) {
  angular_acceleration_packet_t packet;
  if (decode_angular_acceleration_packet(&packet, an_packet) != 0) {
    return;
  }
  const auto stamp = receiptTime();
  std::unique_lock<std::mutex> lock(messages_mutex_);
  stampHeader(angular_acceleration_msg_.header, stamp);
  setAnppHeader(angular_acceleration_msg_.anpp_header, an_packet);
  angular_acceleration_msg_.angular_acceleration.x =
      packet.angular_acceleration[0];
  angular_acceleration_msg_.angular_acceleration.y =
      packet.angular_acceleration[1];
  angular_acceleration_msg_.angular_acceleration.z =
      packet.angular_acceleration[2];
  markUpdate(kPacket43Update);
}

} // namespace adnav
