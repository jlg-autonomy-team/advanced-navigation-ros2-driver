#include <gtest/gtest.h>

#include "raw_gnss.hpp"

namespace adnav {
namespace {

TEST(RawGnss, DecodesFieldsAndValidityFlags) {
  raw_gnss_packet_t input{};
  input.unix_time_seconds = 123456;
  input.microseconds = 345;
  input.position[0] = 0.4;
  input.position[1] = -1.2;
  input.position[2] = 150.0;
  input.velocity[0] = 1.25f;
  input.velocity[1] = -2.5f;
  input.velocity[2] = 3.75f;
  input.position_standard_deviation[0] = 0.1f;
  input.position_standard_deviation[1] = 0.2f;
  input.position_standard_deviation[2] = 0.3f;
  input.tilt = 0.4f;
  input.heading = 0.5f;
  input.tilt_standard_deviation = 0.6f;
  input.heading_standard_deviation = 0.7f;
  input.flags.r = (1u << 8) | (1u << 10) | (1u << 13) | (1u << 15);
  input.flags.b.fix_type = 5;
  input.flags.b.velocity_valid = 1;
  input.flags.b.time_valid = 1;
  input.flags.b.heading_valid = 1;

  auto *packet = encode_raw_gnss_packet(&input);
  ASSERT_NE(packet, nullptr);
  adnav_interfaces::msg::RawGnss message;
  ASSERT_TRUE(decodeRawGnss(packet, message));
  an_packet_free(&packet);

  EXPECT_EQ(message.unix_time_seconds, input.unix_time_seconds);
  EXPECT_EQ(message.microseconds, input.microseconds);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(message.position[i], input.position[i]);
    EXPECT_FLOAT_EQ(message.velocity[i], input.velocity[i]);
    EXPECT_FLOAT_EQ(message.position_standard_deviation[i], input.position_standard_deviation[i]);
  }
  EXPECT_FLOAT_EQ(message.tilt, input.tilt);
  EXPECT_FLOAT_EQ(message.heading, input.heading);
  EXPECT_FLOAT_EQ(message.tilt_standard_deviation, input.tilt_standard_deviation);
  EXPECT_FLOAT_EQ(message.heading_standard_deviation, input.heading_standard_deviation);
  EXPECT_EQ(message.flags, input.flags.r);
  EXPECT_EQ(message.fix_type, 5);
  EXPECT_TRUE(message.velocity_valid);
  EXPECT_TRUE(message.time_valid);
  EXPECT_FALSE(message.external_gnss);
  EXPECT_FALSE(message.tilt_valid);
  EXPECT_TRUE(message.heading_valid);
  EXPECT_TRUE(message.floating_ambiguity_heading);
  EXPECT_TRUE(message.antenna_1_disconnected);
  EXPECT_FALSE(message.antenna_2_disconnected);
  EXPECT_FALSE(message.antenna_1_short);
  EXPECT_TRUE(message.antenna_2_short);
  EXPECT_FALSE(message.gnss_1_failure);
  EXPECT_TRUE(message.gnss_2_failure);
}

TEST(RawGnss, RejectsWrongPacketOrLengthWithoutChangingMessage) {
  adnav_interfaces::msg::RawGnss message;
  message.heading = 3.0f;
  auto *packet = an_packet_allocate(74, packet_id_status);
  ASSERT_NE(packet, nullptr);
  EXPECT_FALSE(decodeRawGnss(packet, message));
  packet->id = packet_id_raw_gnss;
  packet->length = 73;
  EXPECT_FALSE(decodeRawGnss(packet, message));
  EXPECT_FLOAT_EQ(message.heading, 3.0f);
  an_packet_free(&packet);
}

}  // namespace
}  // namespace adnav
