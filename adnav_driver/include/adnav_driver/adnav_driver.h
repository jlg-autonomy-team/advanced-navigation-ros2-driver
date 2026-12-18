/****************************************************************/
/*                                                              */
/*                       Advanced Navigation                    */
/*         				Device Communications		  			*/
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

#ifndef ADVANCED_NAVIGATION_DRIVER_H
#define ADVANCED_NAVIGATION_DRIVER_H

// C System Headers
#include <stdio.h>      // FILE
#include <sstream>      // Stringstream
#include <fstream>

// C++ System Headers
#include <algorithm>    // std::max
#include <array>        // std::array
#include <chrono>       // Time, std::chrono
#include <functional>   // std::placeholder
#include <memory>       // smart pointers
#include <set>          // std::set
#include <vector>       // std::vector
#include <string>       // std::string
#include <map>           // std::map
#include <mutex>        // std::mutex, std:unique_lock
#include <condition_variable>   // std::condition_variable

#include "packet_contract.hpp"
#include <adnav_comms.h>
#include <adnav_logger.h>
#include <adnav_ntrip.h>
#include <adnav_utils.h>
#include <an_packet_protocol.h>
#include <ins_packets.h>
#include <rs232.h>

// Adnav_interfaces
#include <adnav_interfaces/msg/angular_acceleration.hpp>
#include <adnav_interfaces/msg/angular_velocity.hpp>
#include <adnav_interfaces/msg/body_acceleration.hpp>
#include <adnav_interfaces/msg/body_velocity.hpp>
#include <adnav_interfaces/msg/euler_orientation.hpp>
#include <adnav_interfaces/msg/euler_std_dev.hpp>
#include <adnav_interfaces/msg/filter_status.hpp>
#include <adnav_interfaces/msg/llh.hpp>
#include <adnav_interfaces/msg/ned_velocity.hpp>
#include <adnav_interfaces/msg/odometer_state.hpp>
#include <adnav_interfaces/msg/position_std_dev.hpp>
#include <adnav_interfaces/msg/quaternion_orientation.hpp>
#include <adnav_interfaces/msg/quaternion_std_dev.hpp>
#include <adnav_interfaces/msg/status_packet.hpp>
#include <adnav_interfaces/msg/system_status.hpp>
#include <adnav_interfaces/msg/velocity_std_dev.hpp>
#include <adnav_interfaces/srv/ntrip.hpp>
#include <adnav_interfaces/srv/packet_periods.hpp>
#include <adnav_interfaces/srv/packet_timer_period.hpp>
#include <adnav_interfaces/srv/request_packets.hpp>

// ROS2 Packages, Services, Messages
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#if defined(WIN32) || defined(_WIN32)
    #pragma comment(lib, "ws2_32.lib")  // Winsock Library
    #pragma comment(lib, "iphlpapi.lib")  // IP Help API Library
    #include<winsock2.h>
    #include<iphlpapi.h>
    #include<netioapi.h>
    #include<WS2tcpip.h>
#else
    #include <unistd.h>
    #include <netdb.h>
    #include <ifaddrs.h>
    #include <sys/socket.h>
    #include <arpa/inet.h>
#endif

#define _USE_MATH_DEFINES
#include <math.h>
#include <cmath>


namespace adnav {

constexpr const double RADIANS_TO_DEGREES = (180.0/M_PI);
constexpr const int    DEFAULT_BAUD_RATE = 115200;
constexpr const int    DEFAULT_TIMER_PERIOD = 20000;
constexpr const int    DEFAULT_PACKET_TIMER_PERIOD = 10000;
constexpr const char * DEFAULT_COM_PORT = "ttyUSB0";
constexpr const int DEFAULT_PACKET_REQUEST[16] = {
    20, 10, 23, 10, 24, 10, 25, 10, 26, 10, 28, 10, 39, 10, 42, 10};
constexpr const char *DEFAULT_PACKET_REQUEST_STR =
    "20, 10, 23, 10, 24, 10, 25, 10, 26, 10, 28, 10, 39, 10, 42, 10";
constexpr const char * DEFAULT_IP_ADDRESS = "0.0.0.0";
constexpr const bool   DEFAULT_NTRIP_STATE = false;
constexpr const int    DEFAULT_GPGGA_REPORT_PERIOD = 1;  // Second(s)
constexpr const int    DEFAULT_TIMEOUT = 5;
constexpr const int    MAX_TIMER_PERIOD = 65535;
constexpr const int    MIN_TIMER_PERIOD = 1000;
constexpr const int    MIN_PACKET_PERIOD = 1;
// ADV-153: waitForDevicePacket() previously busy-spun forever (near 100% CPU) if the device
// never responded (e.g. wrong baud rate, bad cable, unplugged device) - confirmed on real
// hardware. These bound that wait with a clear failure instead of an infinite loop.
constexpr const int    DEVICE_HANDSHAKE_TIMEOUT_SEC = 10;
constexpr const int    DEVICE_HANDSHAKE_REQUEST_INTERVAL_MS = 500;
constexpr const int    DEVICE_HANDSHAKE_POLL_SLEEP_MS = 10;
constexpr const int    MAX_PACKET_PERIOD = 65535;
constexpr const int    MIN_PORT = 0;
constexpr const int    MAX_PORT = 65535;

typedef struct {
    bool en;
    std::string ip;
    int port;
    struct hostent *he;
    std::string username;
    std::string password;
    std::string mountpoint;
}ntrip_client_state_t;

class Driver : public rclcpp::Node  // Inheriting gives every "this->" as a pointer to the node.
{
 public:
    // ~~~~ Constructors
    Driver();
    ~Driver();

 private:
    an_decoder_t receive_decoder_{};

    // Defines what communication method to use, refer to adnav_driver_connection_e.
    int communication_state_;

    // String to hold frame_id
    std::string frame_id_ = "imu_link";

    // String to hold node name.
    std::string node_name_;

    // device communication settings
    std::unique_ptr<adnav::Communicator> communicator_;
    std::mutex communicator_write_mutex_;
    adnav_connections_data_t comms_data_;

    // Packet settings;
    std::vector<int64_t> packet_request_;
    int packet_timer_period_;

    // ADV-153: Dual Antenna Configuration (ANPP 196) - sent once at startup from YAML params
    // (not a runtime service) since it describes a fixed physical antenna mounting, same as
    // frame_id_. Disabled by default so single-antenna platforms are unaffected.
    bool dual_antenna_configuration_enabled_ = false;
    bool dual_antenna_automatic_offset_enabled_ = false;
    uint8_t dual_antenna_automatic_offset_orientation_ = 0;
    std::array<float, 3> dual_antenna_manual_offset_ = {0.0f, 0.0f, 0.0f};
    bool dual_antenna_configuration_permanent_ = true;

    // ADV-153: primary GNSS antenna's lever arm offset from the IMU reference point, in metres,
    // FRD body frame - written at startup only when enabled. Packet 185 is read-modify-written so
    // other device-stored alignment and offset fields are preserved.
    std::array<float, 3> gnss_antenna_offset_ = {0.0f, 0.0f, 0.0f};
    bool gnss_antenna_offset_configuration_enabled_ = false;
    // Defaults to non-permanent so YAML offset updates apply for the current session only.
    // Packet 185 read-modify-write preserves the device's existing alignment DCM and other offsets.
    bool gnss_antenna_offset_configuration_permanent_ = false;

    // Log files.
    std::string log_path_;
    adnav::Logger anpp_logger_;
    adnav::Logger rtcm_logger_;

    // ANPP Packet variables
    device_information_packet_t device_information_packet_;

    // Msgs. Only access with protection of messages_mutex_
    tf2::Quaternion                 orientation_;
    sensor_msgs::msg::Imu           imu_msg_;
    sensor_msgs::msg::Imu           imu_raw_msg_;
    sensor_msgs::msg::MagneticField mag_field_msg_;
    sensor_msgs::msg::NavSatFix     nav_fix_msg_;
    sensor_msgs::msg::FluidPressure baro_msg_;
    sensor_msgs::msg::Temperature   temp_msg_;
    // ADV-153: Packet-20 linear and angular velocity source for the bridge's /ins/twist topic.
    geometry_msgs::msg::Twist       twist_msg_;
    geometry_msgs::msg::Pose        pose_msg_;
    adnav_interfaces::msg::SystemStatus system_status_msg_;
    adnav_interfaces::msg::FilterStatus filter_status_msg_;
    adnav_interfaces::msg::StatusPacket status_packet_msg_;

    // ADV-153 Phase 3: lightweight per-packet raw messages.
    adnav_interfaces::msg::PositionStdDev          position_std_dev_msg_;
    adnav_interfaces::msg::VelocityStdDev          velocity_std_dev_msg_;
    adnav_interfaces::msg::OdometerState           odometer_state_msg_;
    adnav_interfaces::msg::QuaternionStdDev         quaternion_std_dev_msg_;
    adnav_interfaces::msg::EulerStdDev              euler_std_dev_msg_;
    adnav_interfaces::msg::BodyVelocity             body_velocity_msg_;
    adnav_interfaces::msg::BodyAcceleration        body_acceleration_msg_;
    adnav_interfaces::msg::QuaternionOrientation    quaternion_orientation_msg_;
    adnav_interfaces::msg::EulerOrientation         euler_orientation_msg_;
    adnav_interfaces::msg::AngularVelocity         angular_velocity_msg_;
    adnav_interfaces::msg::NedVelocity             ned_velocity_msg_;
    adnav_interfaces::msg::AngularAcceleration     angular_acceleration_msg_;
    bool have_ecef_position_ = false;
    rclcpp::Time latest_packet20_stamp_;
    bool have_packet20_stamp_ = false;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr             		imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr             		imu_raw_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr       		nav_sat_fix_pub_;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr 			magnetic_field_pub_;
    rclcpp::Publisher<sensor_msgs::msg::FluidPressure>::SharedPtr 			barometric_pressure_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr 			temperature_pub_;
    // ADV-153: consumed by atlas_ins_odom_bridge for /ins/twist.
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr 				twist_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr 					pose_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::SystemStatus>::SharedPtr
        system_status_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::FilterStatus>::SharedPtr
        filter_status_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::StatusPacket>::SharedPtr
        status_pub_;

    // ADV-153 Phase 3: lightweight per-packet raw topic publishers
    rclcpp::Publisher<adnav_interfaces::msg::PositionStdDev>::SharedPtr        position_std_dev_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::VelocityStdDev>::SharedPtr        velocity_std_dev_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::OdometerState>::SharedPtr         odometer_state_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::NedVelocity>::SharedPtr           ned_velocity_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::QuaternionStdDev>::SharedPtr      quaternion_std_dev_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::EulerStdDev>::SharedPtr
        euler_std_dev_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::BodyVelocity>::SharedPtr          body_velocity_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::BodyAcceleration>::SharedPtr      body_acceleration_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::QuaternionOrientation>::SharedPtr quaternion_orientation_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::EulerOrientation>::SharedPtr
        euler_orientation_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::AngularVelocity>::SharedPtr       angular_velocity_pub_;
    rclcpp::Publisher<adnav_interfaces::msg::AngularAcceleration>::SharedPtr   angular_acceleration_pub_;

    // ~~~~~~~~~~~~~~~ Callback handles and parameters
    // Callback groups Allows the callbacks to be processed on a different thread by
    // the Multithread executor.
    rclcpp::CallbackGroup::SharedPtr publishing_group_;
    rclcpp::CallbackGroup::SharedPtr reading_group_;
    rclcpp::CallbackGroup::SharedPtr service_group_;

    // Parameter callbacks and handlers
    OnSetParametersCallbackHandle::SharedPtr param_set_cb_;
    std::shared_ptr<rclcpp::ParameterEventHandler> param_handler_;
    std::shared_ptr<rclcpp::ParameterCallbackHandle> publish_us_cb_;
    std::shared_ptr<rclcpp::ParameterCallbackHandle> read_us_cb_;
    std::shared_ptr<rclcpp::ParameterCallbackHandle> packet_request_cb_;
    std::shared_ptr<rclcpp::ParameterCallbackHandle> packet_timer_cb_;

    // Wheel odometry forwarded to the INS as external odometer packets (ANPP 67)
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
    double wheel_distance_m_ = 0.0;
    bool have_last_wheel_stamp_ = false;
    rclcpp::Time last_wheel_stamp_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr local_odom_sub_;
    std::unique_ptr<tf2_ros::Buffer> local_velocity_tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> local_velocity_tf_listener_;
    std::string local_velocity_sensor_frame_;
    double local_velocity_maximum_age_s_ = 0.2;
    double local_velocity_minimum_standard_deviation_m_s_ = 0.0;
    double local_velocity_standard_deviation_scale_ = 1.0;
    bool have_last_local_velocity_stamp_ = false;
    rclcpp::Time last_local_velocity_stamp_;

    // Timers
    rclcpp::TimerBase::SharedPtr publish_timer_;
    rclcpp::TimerBase::SharedPtr read_timer_;
    // Timer intervals
    std::chrono::microseconds publish_timer_interval_;
    std::chrono::microseconds read_timer_interval_;

    // Service Handlers
    rclcpp::Service<adnav_interfaces::srv::PacketPeriods>::SharedPtr packet_period_srv_;
    rclcpp::Service<adnav_interfaces::srv::PacketTimerPeriod>::SharedPtr packet_period_timer_srv_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr restart_pub_srv_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr restart_read_srv_;
    rclcpp::Service<adnav_interfaces::srv::RequestPackets>::SharedPtr request_packet_srv_;
    rclcpp::Service<adnav_interfaces::srv::Ntrip>::SharedPtr ntrip_srv_;

    // Threading variables
    std::mutex messages_mutex_;
    uint32_t pending_updates_ = 0;
    bool have_euler_orientation_ = false;

    std::mutex acknowledge_request_mutex_;
    std::mutex acknowledge_mutex_;
    std::condition_variable srv_cv_;
    std::set<AcknowledgeIdentity> pending_acknowledgements_;
    std::map<AcknowledgeIdentity, acknowledge_packet_t> received_acknowledgements_;
    // Startup replies that missed their wait, keyed by the echoed packet ID and CRC.
    // Only access with protection of acknowledge_mutex_.
    std::map<AcknowledgeIdentity, std::string> startup_acknowledgements_awaiting_late_reply_;

    std::mutex installation_alignment_mutex_;
    installation_alignment_packet_t installation_alignment_packet_{};
    bool installation_alignment_received_ = false;

    // NTRIP Variables
    std::unique_ptr<adnav::ntrip::Client> ntrip_client_;
    ntrip_client_state_t ntrip_state_;
    adnav_interfaces::msg::LLH llh_;
    std::ofstream rtcm_log_file_;
    char rtcm_filename_[200];

    //~~~~~~~~~~~~~~~~~~~~~ Private Methods.

    //~~~~~~ Setup Functions
    void waitForDevicePacket();
    void requestDeviceInfo();
    void createPublishers();
    void createSubscriptions();
    void createServices();
    void deviceSetup();
    void pumpAndLogAcknowledge(const std::string& label,
                               const AcknowledgeIdentity& expected);
    void setupParamService();
    void setupParams();

    //~~~~~~ Control Functions
    void recievePackets();
    void publishTimerCallback();
    void wheelOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void localOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void RestartPublisher();
    void RestartReader();

    //~~~~~~ Logging Functions
    void openLogFile();
    rclcpp::Time receiptTime();
    rclcpp::Time packet20Time(const system_state_packet_t &packet,
                              const rclcpp::Time &receipt);
    void stampHeader(std_msgs::msg::Header &header, const rclcpp::Time &stamp);
    void stampImuMessage(const rclcpp::Time &receipt);
    void markUpdate(uint32_t update);

    //~~~~~~ ROS Services
    void srvPacketPeriods(const std::shared_ptr<adnav_interfaces::srv::PacketPeriods::Request> request,
            std::shared_ptr<adnav_interfaces::srv::PacketPeriods::Response> response);
    void srvPacketTimerPeriod(const std::shared_ptr<adnav_interfaces::srv::PacketTimerPeriod::Request> request,
            std::shared_ptr<adnav_interfaces::srv::PacketTimerPeriod::Response> response);
    void srvRequestPackets(const std::shared_ptr<adnav_interfaces::srv::RequestPackets::Request> request,
        std::shared_ptr<adnav_interfaces::srv::RequestPackets::Response> response);
    void srvNtrip(const std::shared_ptr<adnav_interfaces::srv::Ntrip::Request> request,
        std::shared_ptr<adnav_interfaces::srv::Ntrip::Response> response);

    //~~~~~~ Parameter Functions
    rcl_interfaces::msg::SetParametersResult ParamSetCallback(const std::vector<rclcpp::Parameter>& Params);
    rcl_interfaces::msg::SetParametersResult validateBaudRate(const rclcpp::Parameter& parameter);
    rcl_interfaces::msg::SetParametersResult validateComPort(const rclcpp::Parameter& parameter);
    rcl_interfaces::msg::SetParametersResult validatePublishUs(const rclcpp::Parameter& parameter);
    void updatePublishUs(const rclcpp::Parameter& parameter);
    rcl_interfaces::msg::SetParametersResult validateReadUs(const rclcpp::Parameter& parameter);
    void updateReadUs(const rclcpp::Parameter& parameter);
    rcl_interfaces::msg::SetParametersResult validatePacketRequest(const rclcpp::Parameter& parameter);
    void updatePacketRequest(const rclcpp::Parameter& parameter);
    rcl_interfaces::msg::SetParametersResult validatePacketTimer(const rclcpp::Parameter& parameter);
    void updatePacketTimer(const rclcpp::Parameter& parameter);
    void validateAndSaveIPAddress(const rclcpp::Parameter& parameter);

    //~~~~~~ NTRIP Functions
    void updateNTRIPClientService();
    void getDataFromHostStr(const std::string& host);
    void NtripReceiveFunction(const char* buffer, int size);


    //~~~~~~ Device Communication Functions
    bool encodeAndSend(an_packet_t* an_packet,
                       AcknowledgeIdentity* expected_acknowledgement = nullptr);
    bool takeAcknowledgement(const AcknowledgeIdentity& expected,
                             acknowledge_packet_t& acknowledgement);
    adnav_interfaces::msg::RawAcknowledge AcknowledgeHandler(
        const AcknowledgeIdentity& expected);
    bool sendPacketTimer(int packet_timer_period, bool utc_sync,
                         bool permanent, AcknowledgeIdentity& expected);
    bool sendPacketPeriods(
        const std::vector<adnav_interfaces::msg::PacketPeriod>& periods,
        bool clear_existing, bool permanent, AcknowledgeIdentity& expected);
    adnav_interfaces::msg::RawAcknowledge SendPacketTimer(int packet_timer_period, bool utc_sync = true , bool permanent = true);
    adnav_interfaces::msg::RawAcknowledge SendPacketPeriods(const std::vector<adnav_interfaces::msg::PacketPeriod>& periods,
        bool clear_existing = true, bool permanent = true);
    // ADV-153: reads ANPP 185 (startup only, pumping the shared decoder), replaces only the
    // primary GNSS antenna lever arm, and sends the complete packet so other device-stored
    // alignment and offset fields are preserved.
    bool sendGnssAntennaOffset(bool permanent, AcknowledgeIdentity& expected);
    bool readInstallationAlignmentPacket(installation_alignment_packet_t &packet);
    // ADV-153: sends a Dual Antenna Configuration Packet (ANPP 196) built from the
    // dual_antenna_* parameters - see deviceSetup().
    bool sendDualAntennaConfiguration(
        bool automatic_offset_enabled, uint8_t automatic_offset_orientation,
        const std::array<float, 3>& manual_offset, bool permanent,
        AcknowledgeIdentity& expected);

    //~~~~~~ Decoders
    void decodePackets(an_decoder_t &an_decoder, const int &bytes_received);
    void acknowledgeDecoder(an_packet_t* an_packet);
    void installationAlignmentDecoder(an_packet_t* an_packet);
    void deviceInfoDecoder(an_packet_t* an_packet);
    void systemStateRosDecoder(an_packet_t* an_packet);
    void quartOrientSDRosDriver(an_packet_t* an_packet);
    void rawSensorsRosDecoder(an_packet_t* an_packet);
    void rawGnssDecoder(an_packet_t* an_packet);

    // ADV-153 Phase 3: decoders for packets 23/24/25/26/27/29/35/38/39/40/42/43
    void statusRosDecoder(an_packet_t* an_packet);
    void positionStdDevRosDecoder(an_packet_t* an_packet);
    void velocityStdDevRosDecoder(an_packet_t* an_packet);
    void odometerStateRosDecoder(an_packet_t* an_packet);
    void bodyVelocityRosDecoder(an_packet_t* an_packet);
    void bodyAccelRosDecoder(an_packet_t* an_packet);
    void quaternionOrientRosDecoder(an_packet_t* an_packet);
    void angularVelRosDecoder(an_packet_t* an_packet);
    void angularAccelRosDecoder(an_packet_t* an_packet);
    void eulerStdDevRosDecoder(an_packet_t* an_packet);
    void eulerOrientationRosDecoder(an_packet_t* an_packet);
    void ecefPosRosDecoder(an_packet_t* an_packet);
    void nedVelocityRosDecoder(an_packet_t* an_packet);
};

}  // namespace adnav

#endif  // ADVANCED_NAVIGATION_DRIVER_H
