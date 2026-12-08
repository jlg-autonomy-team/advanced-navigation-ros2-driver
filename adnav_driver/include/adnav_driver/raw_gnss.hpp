#ifndef ADNAV_DRIVER_RAW_GNSS_HPP_
#define ADNAV_DRIVER_RAW_GNSS_HPP_

#include <adnav_interfaces/msg/raw_gnss.hpp>
#include <ins_packets.h>

namespace adnav {

inline bool decodeRawGnss(an_packet_t *an_packet,
                          adnav_interfaces::msg::RawGnss &message) {
  raw_gnss_packet_t packet{};
  if (decode_raw_gnss_packet(&packet, an_packet) != 0) {
    return false;
  }
  message.unix_time_seconds = packet.unix_time_seconds;
  message.microseconds = packet.microseconds;
  for (size_t i = 0; i < 3; ++i) {
    message.position[i] = packet.position[i];
    message.velocity[i] = packet.velocity[i];
    message.position_standard_deviation[i] = packet.position_standard_deviation[i];
  }
  message.tilt = packet.tilt;
  message.heading = packet.heading;
  message.tilt_standard_deviation = packet.tilt_standard_deviation;
  message.heading_standard_deviation = packet.heading_standard_deviation;
  message.flags = packet.flags.r;
  message.fix_type = packet.flags.b.fix_type;
  message.velocity_valid = packet.flags.b.velocity_valid;
  message.time_valid = packet.flags.b.time_valid;
  message.external_gnss = packet.flags.b.external_gnss;
  message.tilt_valid = packet.flags.b.tilt_valid;
  message.heading_valid = packet.flags.b.heading_valid;
  message.floating_ambiguity_heading = (packet.flags.r & (1u << 8)) != 0;
  message.antenna_1_disconnected = (packet.flags.r & (1u << 10)) != 0;
  message.antenna_2_disconnected = (packet.flags.r & (1u << 11)) != 0;
  message.antenna_1_short = (packet.flags.r & (1u << 12)) != 0;
  message.antenna_2_short = (packet.flags.r & (1u << 13)) != 0;
  message.gnss_1_failure = (packet.flags.r & (1u << 14)) != 0;
  message.gnss_2_failure = (packet.flags.r & (1u << 15)) != 0;
  return true;
}

}  // namespace adnav

#endif  // ADNAV_DRIVER_RAW_GNSS_HPP_
