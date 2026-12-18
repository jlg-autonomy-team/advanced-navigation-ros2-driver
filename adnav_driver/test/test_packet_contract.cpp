#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "orientation_conversion.hpp"
#include "packet_contract.hpp"

namespace adnav {
namespace {

TEST(PacketDefinition, Packet39IsAcceptedAndMappedToOrientationUpdate) {
  EXPECT_TRUE(isRosDriverPacketId(packet_id_euler_orientation));
  EXPECT_EQ(rosDriverPendingUpdateForPacket(packet_id_euler_orientation),
            kPacket39Update);
}

TEST(Packet39, ConvertsNedFrdAttitudeToEnuFlu) {
  constexpr double kHalfPi = 1.5707963267948966;
  const auto facing_east = nedFrdToEnuFlu(0.0, 0.0, kHalfPi);
  EXPECT_NEAR(facing_east.x(), 0.0, 1.0e-6);
  EXPECT_NEAR(facing_east.y(), 0.0, 1.0e-6);
  EXPECT_NEAR(facing_east.z(), 0.0, 1.0e-6);
  EXPECT_NEAR(std::abs(facing_east.w()), 1.0, 1.0e-6);

  const auto facing_north = nedFrdToEnuFlu(0.0, 0.0, 0.0);
  EXPECT_NEAR(facing_north.x(), 0.0, 1.0e-6);
  EXPECT_NEAR(facing_north.y(), 0.0, 1.0e-6);
  EXPECT_NEAR(std::abs(facing_north.z()), 0.70710678, 1.0e-6);
  EXPECT_NEAR(std::abs(facing_north.w()), 0.70710678, 1.0e-6);

  const auto vector_flu = frdToFlu(tf2::Vector3(1.0, 2.0, 3.0));
  EXPECT_NEAR(vector_flu.x(), 1.0, 1.0e-6);
  EXPECT_NEAR(vector_flu.y(), -2.0, 1.0e-6);
  EXPECT_NEAR(vector_flu.z(), -3.0, 1.0e-6);
}

TEST(PacketDefinition, EcefPacketIsHandledByTheDecoder) {
  EXPECT_TRUE(isRosDriverPacketId(packet_id_ecef_position));
  EXPECT_EQ(rosDriverPendingUpdateForPacket(packet_id_ecef_position),
            kPacket33Update);
}

TEST(PacketDefinition, RawGnssPacketIsAcceptedForDiagnosticsOnly) {
  EXPECT_TRUE(isRosDriverPacketId(packet_id_raw_gnss));
  EXPECT_EQ(rosDriverPendingUpdateForPacket(packet_id_raw_gnss), 0u);
}

TEST(PacketDefinition, UnknownPacketIsNotAccepted) {
  EXPECT_FALSE(isRosDriverPacketId(179));
  EXPECT_EQ(rosDriverPendingUpdateForPacket(179), 0u);
}

TEST(PacketDefinition, ConfiguredPacket39RequestIsAccepted) {
  const std::vector<int64_t> request{20, 10, 23, 10, 24, 10, 25, 10,
                                     26, 10, 28, 10, 29, 10, 39, 10, 42, 10};
  EXPECT_TRUE(isRosDriverPacketRequest(request, 1, 65535));
}

TEST(PacketTimestamp, ZeroOrInvalidUtcUsesReceiptTime) {
  constexpr int64_t receipt = 9876543210LL;
  EXPECT_EQ(packet20StampNanoseconds(0, 12, true, receipt), receipt);
  EXPECT_EQ(packet20StampNanoseconds(1700000000, 1000000, true, receipt),
            receipt);
  EXPECT_EQ(packet20StampNanoseconds(1700000000, 12, false, receipt), receipt);
}

TEST(PacketTimestamp, ValidUtcIsUsed) {
  EXPECT_EQ(packet20StampNanoseconds(1700000000, 123456, true, 1),
            1700000000123456000LL);
}

TEST(PublicationUpdates, UnrelatedPacketsDoNotSetOtherSources) {
  EXPECT_EQ(rosDriverPendingUpdateForPacket(packet_id_raw_sensors),
            kPacket28Update);
  EXPECT_EQ(rosDriverPendingUpdateForPacket(packet_id_status), kPacket23Update);
  EXPECT_EQ(rosDriverPendingUpdateForPacket(packet_id_euler_orientation),
            kPacket39Update);
  EXPECT_EQ(kPacket28Update & kPacket23Update, 0u);
}

TEST(PacketTimestamp, MonotonicAdjustmentOnlyMovesBackwardsOrEqualValues) {
  EXPECT_EQ(monotonicStampNanoseconds(100, 0), 100);
  EXPECT_EQ(monotonicStampNanoseconds(100, 100), 101);
  EXPECT_EQ(monotonicStampNanoseconds(99, 100), 101);
  EXPECT_EQ(monotonicStampNanoseconds(0, 100), 101);
  EXPECT_EQ(monotonicStampNanoseconds(-1, 100), 101);
  EXPECT_EQ(monotonicStampNanoseconds(0, 0), 0);
}

TEST(Acknowledgement, MatchesPacketIdAndCrc) {
  const AcknowledgeIdentity expected{packet_id_packet_timer_period, 0x1234};
  acknowledge_packet_t actual{};
  actual.packet_id = packet_id_packet_timer_period;
  actual.packet_crc = 0x1234;
  EXPECT_TRUE(acknowledgementMatches(expected, actual));

  actual.packet_id = packet_id_packet_periods;
  EXPECT_FALSE(acknowledgementMatches(expected, actual));
  actual.packet_id = packet_id_packet_timer_period;
  actual.packet_crc++;
  EXPECT_FALSE(acknowledgementMatches(expected, actual));
}

TEST(WheelSample, RejectsInvalidSpeedAndTimestamps) {
  constexpr int64_t previous_stamp = 1000000000;
  EXPECT_TRUE(isValidWheelSample(1.25, previous_stamp + 1, previous_stamp,
                                 true));
  EXPECT_FALSE(isValidWheelSample(
      std::numeric_limits<double>::infinity(), previous_stamp + 1,
      previous_stamp, true));
  EXPECT_FALSE(isValidWheelSample(
      std::numeric_limits<double>::quiet_NaN(), previous_stamp + 1,
      previous_stamp, true));
  EXPECT_FALSE(isValidWheelSample(
      static_cast<double>(std::numeric_limits<float>::max()) * 2.0,
      previous_stamp + 1, previous_stamp, true));
  EXPECT_FALSE(isValidWheelSample(1.0, 0, previous_stamp, true));
  EXPECT_FALSE(
      isValidWheelSample(1.0, previous_stamp, previous_stamp, true));
  EXPECT_FALSE(
      isValidWheelSample(1.0, previous_stamp - 1, previous_stamp, true));
  EXPECT_TRUE(isValidWheelSample(1.0, previous_stamp, 0, false));
}

TEST(PublicationUpdates, ImuPublishesOnceForEitherOrBothDataSources) {
  EXPECT_FALSE(shouldPublishImu(kPacket39Update, false));
  EXPECT_TRUE(shouldPublishImu(kPacket39Update, true));
  EXPECT_TRUE(shouldPublishImu(kPacket42Update, true));
  EXPECT_TRUE(shouldPublishImu(kPacket39Update | kPacket42Update, true));
  EXPECT_FALSE(shouldPublishImu(kPacket20Update, true));
}

} // namespace
} // namespace adnav
