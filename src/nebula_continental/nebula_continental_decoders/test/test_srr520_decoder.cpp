// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "nebula_continental_decoders/decoders/continental_srr520_decoder.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace nebula::drivers::continental_srr520
{

namespace
{

using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

class RecordingLogger : public loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string &) override {}
  void error(const std::string & message) override { errors.push_back(message); }
  std::shared_ptr<loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<RecordingLogger>();
  }

  bool has_error(const std::string & part) const
  {
    return std::any_of(errors.begin(), errors.end(), [&](const std::string & e) {
      return e.find(part) != std::string::npos;
    });
  }

  std::vector<std::string> errors;
};

using PacketPtr = std::unique_ptr<nebula_msgs::msg::NebulaPacket>;

/// Independent CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final xor)
uint16_t crc16(const uint8_t * begin, const uint8_t * end, uint16_t crc = 0xFFFF)
{
  for (const uint8_t * p = begin; p != end; ++p) {
    crc ^= static_cast<uint16_t>(*p) << 8;
    for (int i = 0; i < 8; ++i) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : (crc << 1);
    }
  }
  return crc;
}

/// Writes `value` into `nbits` bits starting at bit `start` (MSB first, big endian bit order)
void put_bits(uint8_t * data, int start, int nbits, uint64_t value)
{
  for (int i = 0; i < nbits; ++i) {
    const int bit = start + i;
    const bool one = (value >> (nbits - 1 - i)) & 1;
    uint8_t & byte = data[bit / 8];
    const uint8_t mask = 0x80 >> (bit % 8);
    byte = one ? (byte | mask) : (byte & ~mask);
  }
}

PacketPtr can_packet(
  uint32_t can_id, const void * payload, size_t size, uint32_t sec = 0, uint32_t nanosec = 0)
{
  auto packet = std::make_unique<nebula_msgs::msg::NebulaPacket>();
  packet->stamp.sec = sec;
  packet->stamp.nanosec = nanosec;
  packet->data = {
    static_cast<uint8_t>(can_id >> 24), static_cast<uint8_t>(can_id >> 16),
    static_cast<uint8_t>(can_id >> 8), static_cast<uint8_t>(can_id)};
  const auto * bytes = static_cast<const uint8_t *>(payload);
  packet->data.insert(packet->data.end(), bytes, bytes + size);
  return packet;
}

template <typename T, typename = std::enable_if_t<std::is_class_v<T>>>
PacketPtr can_packet(uint32_t can_id, const T & payload, uint32_t sec = 0, uint32_t nanosec = 0)
{
  return can_packet(can_id, &payload, sizeof(T), sec, nanosec);
}

ScanHeaderPacket make_scan_header(
  uint8_t sync_status, uint8_t sequence, uint16_t number_of_detections)
{
  ScanHeaderPacket h{};
  h.u_time_stamp = 123456;
  h.u_global_time_stamp_sec = 1000;
  h.u_global_time_stamp_nsec = 2000;
  h.u_global_time_stamp_sync_status = sync_status;
  h.u_signal_status = 5;
  h.u_sequence_counter = sequence;
  h.u_cycle_counter = 70000;
  h.u_v_ambiguous = 1000;
  h.u_max_range = 1500;
  h.u_number_of_detections = number_of_detections;
  return h;
}

DetectionPacket make_detection_packet(
  uint8_t sequence, uint8_t message_counter, const std::vector<std::array<uint8_t, 6>> & fragments)
{
  DetectionPacket p{};
  p.u_sequence_counter = sequence;
  p.u_message_counter = message_counter;
  for (size_t i = 0; i < fragments.size(); ++i) {
    std::memcpy(p.fragments[i].data, fragments[i].data(), 6);
  }
  return p;
}

std::array<uint8_t, 6> make_detection_fragment(
  uint16_t range, uint16_t azimuth, uint16_t range_rate, uint8_t rcs, uint8_t pdh_bits, uint8_t snr)
{
  std::array<uint8_t, 6> d{};
  put_bits(d.data(), 0, 12, range);
  put_bits(d.data(), 12, 9, azimuth);
  put_bits(d.data(), 21, 11, range_rate);
  put_bits(d.data(), 32, 7, rcs);
  put_bits(d.data(), 39, 5, pdh_bits);  // pdh00..pdh04, MSB first
  put_bits(d.data(), 44, 4, snr);
  return d;
}

ObjectHeaderPacket make_object_header(uint8_t sync_status, uint8_t sequence, uint8_t objects)
{
  ObjectHeaderPacket h{};
  h.u_time_stamp = 99;
  h.u_global_time_stamp_sec = 7;
  h.u_global_time_stamp_nsec = 8;
  h.u_global_time_stamp_sync_status = sync_status;
  h.u_signal_status = 3;
  h.u_sequence_counter = sequence;
  h.u_cycle_counter = 12;
  h.u_ego_vx = 40000;
  h.u_ego_yaw_rate = 30000;
  h.u_motion_type = 2;
  h.u_number_of_objects = objects;
  return h;
}

struct ObjectFields
{
  uint8_t id = 0;
  uint16_t dist_x = 0, dist_y = 0;
  uint16_t v_abs_x = 0, v_abs_y = 0;
  uint16_t a_abs_x = 0, a_abs_y = 0;
  uint16_t dist_x_std = 0, dist_y_std = 0;
  uint16_t v_abs_x_std = 0, v_abs_y_std = 0;
  uint16_t a_abs_x_std = 0, a_abs_y_std = 0;
  uint16_t box_length = 0, box_width = 0, orientation = 0, rcs = 0;
  uint8_t score = 0;
  uint16_t life_cycles = 0;
  uint8_t box_valid = 0, status = 0;
};

std::array<uint8_t, 31> make_object_fragment(const ObjectFields & f)
{
  std::array<uint8_t, 31> d{};
  uint8_t * p = d.data();
  put_bits(p, 0, 8, f.id);
  put_bits(p, 8, 16, f.dist_x);
  put_bits(p, 24, 16, f.dist_y);
  put_bits(p, 40, 14, f.v_abs_x);
  put_bits(p, 54, 14, f.v_abs_y);
  put_bits(p, 68, 10, f.a_abs_x);
  put_bits(p, 78, 10, f.a_abs_y);
  put_bits(p, 88, 14, f.dist_x_std);
  put_bits(p, 102, 14, f.dist_y_std);
  put_bits(p, 116, 14, f.v_abs_x_std);
  put_bits(p, 130, 14, f.v_abs_y_std);
  put_bits(p, 144, 14, f.a_abs_x_std);
  put_bits(p, 158, 14, f.a_abs_y_std);
  put_bits(p, 172, 12, f.box_length);
  put_bits(p, 184, 12, f.box_width);
  put_bits(p, 196, 12, f.orientation);
  put_bits(p, 208, 12, f.rcs);
  put_bits(p, 220, 4, f.score);
  put_bits(p, 224, 16, f.life_cycles);
  put_bits(p, 245, 2, f.status);
  put_bits(p, 247, 1, f.box_valid);
  return d;
}

ObjectPacket make_object_packet(
  uint8_t sequence, uint8_t message_counter, const std::vector<std::array<uint8_t, 31>> & fragments)
{
  ObjectPacket p{};
  p.u_sequence_counter = sequence;
  p.u_message_counter = message_counter;
  for (size_t i = 0; i < fragments.size(); ++i) {
    std::memcpy(p.fragments[i].data, fragments[i].data(), 31);
  }
  return p;
}

PacketPtr make_crc_packet(uint8_t crc_id, uint16_t crc)
{
  const uint8_t payload[4] = {crc_id, static_cast<uint8_t>(crc >> 8), static_cast<uint8_t>(crc), 0};
  return can_packet(crc_list_can_message_id, payload, sizeof(payload));
}

}  // namespace

class Srr520DecoderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<RecordingLogger>();
    config_ = std::make_shared<ContinentalSRR520SensorConfiguration>();
    config_->frame_id = "srr_frame";
    config_->base_frame = "base_link";
    decoder_ = std::make_unique<ContinentalSRR520Decoder>(config_, logger_);
    register_callbacks(*decoder_);
  }

  void register_callbacks(ContinentalSRR520Decoder & decoder)
  {
    decoder.register_near_detection_list_callback(
      [this](auto msg) { near_.push_back(std::move(msg)); });
    decoder.register_hrr_detection_list_callback(
      [this](auto msg) { hrr_.push_back(std::move(msg)); });
    decoder.register_object_list_callback([this](auto msg) { objects_.push_back(std::move(msg)); });
    decoder.register_status_callback([this](auto msg) { statuses_.push_back(std::move(msg)); });
    decoder.register_sync_follow_up_callback(
      [this](builtin_interfaces::msg::Time t) { follow_ups_.push_back(t); });
    decoder.register_packets_callback([this](auto msg) { packets_.push_back(std::move(msg)); });
  }

  /// Sends header, `elements` element packets, and the CRC list. Elements beyond the ones in
  /// `element_fragments` are empty.
  void send_scan(
    uint32_t header_id, uint32_t element_id, uint8_t crc_id, int element_count,
    const ScanHeaderPacket & header,
    const std::vector<std::vector<std::array<uint8_t, 6>>> & element_fragments, int crc_delta = 0,
    bool corrupt_crc = false, uint32_t header_stamp_sec = 50)
  {
    std::vector<PacketPtr> sent;
    sent.push_back(can_packet(header_id, header, header_stamp_sec, 9));
    for (int i = 0; i < element_count; ++i) {
      std::vector<std::array<uint8_t, 6>> fragments;
      if (i < static_cast<int>(element_fragments.size())) fragments = element_fragments[i];
      sent.push_back(can_packet(
        element_id, make_detection_packet(header.u_sequence_counter, i, fragments), 51 + i, 0));
    }
    uint16_t crc = 0xFFFF;
    for (const auto & p : sent)
      crc = crc16(p->data.data() + 4, p->data.data() + p->data.size(), crc);
    crc = static_cast<uint16_t>(crc + crc_delta);
    if (corrupt_crc) crc ^= 0x0001;
    sent.push_back(make_crc_packet(crc_id, crc));
    for (auto & p : sent) ASSERT_TRUE(decoder_->process_packet(std::move(p)));
  }

  void send_near(
    const ScanHeaderPacket & header,
    const std::vector<std::vector<std::array<uint8_t, 6>>> & fragments, int elements = 50,
    bool corrupt_crc = false)
  {
    send_scan(
      rdi_near_header_can_message_id, rdi_near_element_can_message_id, near_crc_id, elements,
      header, fragments, 0, corrupt_crc);
  }

  void send_hrr(
    const ScanHeaderPacket & header,
    const std::vector<std::vector<std::array<uint8_t, 6>>> & fragments, int elements = 20,
    bool corrupt_crc = false)
  {
    send_scan(
      rdi_hrr_header_can_message_id, rdi_hrr_element_can_message_id, hrr_crc_id, elements, header,
      fragments, 0, corrupt_crc);
  }

  void send_objects(
    const ObjectHeaderPacket & header,
    const std::vector<std::vector<std::array<uint8_t, 31>>> & fragments, int elements = 20,
    bool corrupt_crc = false)
  {
    std::vector<PacketPtr> sent;
    sent.push_back(can_packet(object_header_can_message_id, header, 60, 11));
    for (int i = 0; i < elements; ++i) {
      std::vector<std::array<uint8_t, 31>> frag;
      if (i < static_cast<int>(fragments.size())) frag = fragments[i];
      sent.push_back(can_packet(
        object_can_message_id, make_object_packet(header.u_sequence_counter, i, frag), 61 + i, 0));
    }
    uint16_t crc = 0xFFFF;
    for (const auto & p : sent)
      crc = crc16(p->data.data() + 4, p->data.data() + p->data.size(), crc);
    if (corrupt_crc) crc ^= 0x0001;
    sent.push_back(make_crc_packet(object_crc_id, crc));
    for (auto & p : sent) ASSERT_TRUE(decoder_->process_packet(std::move(p)));
  }

  std::shared_ptr<RecordingLogger> logger_;
  std::shared_ptr<ContinentalSRR520SensorConfiguration> config_;
  std::unique_ptr<ContinentalSRR520Decoder> decoder_;
  std::vector<std::unique_ptr<continental_msgs::msg::ContinentalSrr520DetectionList>> near_, hrr_;
  std::vector<std::unique_ptr<continental_msgs::msg::ContinentalSrr520ObjectList>> objects_;
  std::vector<std::unique_ptr<diagnostic_msgs::msg::DiagnosticArray>> statuses_;
  std::vector<builtin_interfaces::msg::Time> follow_ups_;
  std::vector<std::unique_ptr<nebula_msgs::msg::NebulaPackets>> packets_;
};

TEST_F(Srr520DecoderTest, CrcHelperMatchesTheStandardCheckValue)
{
  const char * check = "123456789";
  EXPECT_EQ(
    crc16(reinterpret_cast<const uint8_t *>(check), reinterpret_cast<const uint8_t *>(check) + 9),
    0x29B1);
}

TEST_F(Srr520DecoderTest, StatusIsAlwaysOk)
{
  EXPECT_EQ(decoder_->get_status(), Status::OK);
}

TEST_F(Srr520DecoderTest, PacketWithoutFullCanIdIsRejected)
{
  auto packet = std::make_unique<nebula_msgs::msg::NebulaPacket>();
  packet->data = {0, 0, 3};
  EXPECT_FALSE(decoder_->process_packet(std::move(packet)));
  EXPECT_TRUE(logger_->has_error("too short"));
}

TEST_F(Srr520DecoderTest, EachMessageWithAWrongPayloadSizeIsRejected)
{
  const std::map<uint32_t, std::string> ids{
    {rdi_near_header_can_message_id, "rdi_near_header"},
    {rdi_near_element_can_message_id, "rdi_near_element"},
    {rdi_hrr_header_can_message_id, "rdi_hrr_header"},
    {rdi_hrr_element_can_message_id, "rdi_hrr_element"},
    {object_header_can_message_id, "object_header"},
    {object_can_message_id, "object_element"},
    {crc_list_can_message_id, "crc_list"},
    {status_can_message_id, "crc_list"},  // sic: the status message reuses the crc_list text
    {sync_follow_up_can_message_id, "sync_follow_up"},
  };
  for (const auto & [id, text] : ids) {
    logger_->errors.clear();
    const uint8_t payload[3] = {1, 2, 3};
    EXPECT_FALSE(decoder_->process_packet(can_packet(id, payload, sizeof(payload)))) << id;
    ASSERT_EQ(logger_->errors.size(), 1u) << id;
    EXPECT_NE(logger_->errors[0].find(text), std::string::npos) << logger_->errors[0];
    EXPECT_NE(logger_->errors[0].find("invalid size"), std::string::npos) << logger_->errors[0];
  }
  EXPECT_TRUE(packets_.empty());
}

TEST_F(Srr520DecoderTest, UnknownIdIsRejectedAndVehicleDynamicsAndConfigurationAreIgnored)
{
  EXPECT_FALSE(decoder_->process_packet(can_packet(12345, nullptr, 0)));
  EXPECT_TRUE(logger_->has_error("Unrecognized message ID=12345"));

  logger_->errors.clear();
  const uint8_t payload[8] = {};
  EXPECT_TRUE(decoder_->process_packet(can_packet(veh_dyn_can_message_id, payload, 8)));
  EXPECT_TRUE(decoder_->process_packet(can_packet(sensor_config_can_message_id, payload, 16)));
  EXPECT_TRUE(logger_->errors.empty());
  EXPECT_TRUE(packets_.empty());
}

TEST_F(Srr520DecoderTest, NearDetectionListIsDecodedAndForwardedWithItsPackets)
{
  // Bit-exact layout: range 0x123=291, azimuth 138, range rate 1656, rcs 77, pdh 0b01011, snr 12
  const auto a = make_detection_fragment(291, 138, 1656, 77, 0b01011, 12);
  EXPECT_EQ(a[0], 0x12);
  EXPECT_EQ(a[1], 0x34);
  EXPECT_EQ(a[2], 0x56);
  EXPECT_EQ(a[3], 0x78);
  EXPECT_EQ(a[4], 0x9A);
  EXPECT_EQ(a[5], 0xBC);
  const auto b = make_detection_fragment(0, 0, 0, 0, 0b10100, 0);
  std::vector<std::array<uint8_t, 6>> first(10, b);
  first[0] = a;
  const auto c = make_detection_fragment(4095, 510, 2046, 126, 0b11111, 15);
  std::vector<std::array<uint8_t, 6>> second{c, a, a};

  send_near(make_scan_header(1, 7, 12), {first, second});

  ASSERT_EQ(near_.size(), 1u);
  const auto & list = *near_[0];
  EXPECT_EQ(list.header.frame_id, "srr_frame");
  // Sync status 1: sensor time
  EXPECT_EQ(list.header.stamp.sec, 1000);
  EXPECT_EQ(list.header.stamp.nanosec, 2000u);
  EXPECT_EQ(list.internal_time_stamp_usec, 123456u);
  EXPECT_EQ(list.global_time_stamp_sync_status, 1);
  EXPECT_EQ(list.signal_status, 5);
  EXPECT_EQ(list.sequence_counter, 7);
  EXPECT_EQ(list.cycle_counter, 70000u);
  EXPECT_NEAR(list.v_ambiguous, 0.003051851f * 1000 - 100.f, 1e-4);
  EXPECT_NEAR(list.max_range, 150.0, 1e-4);

  // The header announces 12 detections although there are 50 elements of 10 fragments
  ASSERT_EQ(list.detections.size(), 12u);
  EXPECT_NEAR(list.detections[0].range, 0.024420024 * 291, 1e-4);
  EXPECT_NEAR(list.detections[0].azimuth_angle, 0.006159986 * 138 - 1.570796327, 1e-4);
  EXPECT_NEAR(list.detections[0].range_rate, 0.014662757 * 1656 - 15.0, 1e-4);
  EXPECT_NEAR(list.detections[0].rcs, 0.476190476 * 77 - 40.0, 1e-4);
  EXPECT_EQ(list.detections[0].pdh00, 0);
  EXPECT_EQ(list.detections[0].pdh01, 100);
  EXPECT_EQ(list.detections[0].pdh02, 0);
  EXPECT_EQ(list.detections[0].pdh03, 100);
  EXPECT_EQ(list.detections[0].pdh04, 100);
  EXPECT_NEAR(list.detections[0].snr, 1.7 * 12 + 11.0, 1e-4);

  EXPECT_NEAR(list.detections[1].range, 0.0, 1e-9);
  EXPECT_NEAR(list.detections[1].azimuth_angle, -1.570796327, 1e-6);
  EXPECT_NEAR(list.detections[1].range_rate, -15.0, 1e-6);
  EXPECT_NEAR(list.detections[1].rcs, -40.0, 1e-6);
  EXPECT_EQ(list.detections[1].pdh00, 100);
  EXPECT_EQ(list.detections[1].pdh01, 0);
  EXPECT_EQ(list.detections[1].pdh02, 100);
  EXPECT_EQ(list.detections[1].pdh03, 0);
  EXPECT_EQ(list.detections[1].pdh04, 0);
  EXPECT_NEAR(list.detections[1].snr, 11.0, 1e-6);

  // Second element packet: only the first two of its three fragments are used
  EXPECT_NEAR(list.detections[10].range, 0.024420024 * 4095, 1e-3);
  EXPECT_NEAR(list.detections[10].azimuth_angle, 0.006159986 * 510 - 1.570796327, 1e-4);
  EXPECT_NEAR(list.detections[10].range_rate, 0.014662757 * 2046 - 15.0, 1e-4);
  EXPECT_NEAR(list.detections[10].rcs, 0.476190476 * 126 - 40.0, 1e-4);
  EXPECT_EQ(list.detections[10].pdh04, 100);
  EXPECT_NEAR(list.detections[10].snr, 1.7 * 15 + 11.0, 1e-4);
  EXPECT_NEAR(list.detections[11].range, 0.024420024 * 291, 1e-4);

  // The packets callback gets the header, 50 elements and the CRC list
  ASSERT_EQ(packets_.size(), 1u);
  EXPECT_EQ(packets_[0]->packets.size(), 52u);
  EXPECT_EQ(packets_[0]->header.frame_id, "srr_frame");
  EXPECT_EQ(packets_[0]->header.stamp.sec, 50);
  EXPECT_EQ(packets_[0]->header.stamp.nanosec, 9u);
  EXPECT_TRUE(near_.size() == 1 && hrr_.empty() && objects_.empty());
}

TEST_F(Srr520DecoderTest, NearDetectionListUsesReceiveTimeUnlessSensorIsSynchronized)
{
  send_near(make_scan_header(2, 1, 0), {});
  ASSERT_EQ(near_.size(), 1u);
  EXPECT_EQ(near_[0]->header.stamp.sec, 50);
  EXPECT_EQ(near_[0]->header.stamp.nanosec, 9u);
  EXPECT_EQ(near_[0]->global_time_stamp_sync_status, 2);
  EXPECT_TRUE(near_[0]->detections.empty());

  send_near(make_scan_header(3, 2, 0), {});
  ASSERT_EQ(near_.size(), 2u);
  EXPECT_EQ(near_[1]->header.stamp.sec, 50);
  EXPECT_EQ(near_[1]->sequence_counter, 2);
}

TEST_F(Srr520DecoderTest, NearCrcMismatchDropsTheScan)
{
  send_near(make_scan_header(1, 1, 0), {}, 50, true);
  EXPECT_TRUE(near_.empty());
  EXPECT_TRUE(packets_.empty());
  EXPECT_TRUE(logger_->has_error("RDI Near: Transmitted CRC list does not coincide"));

  // The decoder recovers with the next complete scan, and does not carry over any detections
  logger_->errors.clear();
  const auto d = make_detection_fragment(10, 10, 10, 10, 0, 1);
  send_near(make_scan_header(1, 2, 1), {{d}});
  ASSERT_EQ(near_.size(), 1u);
  EXPECT_EQ(near_[0]->detections.size(), 1u);
  EXPECT_TRUE(logger_->errors.empty());
}

TEST_F(Srr520DecoderTest, NearScanWithMissingElementsIsDropped)
{
  send_near(make_scan_header(1, 1, 0), {}, 49);
  EXPECT_TRUE(near_.empty());
  EXPECT_TRUE(packets_.empty());
  EXPECT_TRUE(logger_->has_error("Incorrect number of RDI Near elements before CRC list"));
}

TEST_F(Srr520DecoderTest, NearElementsAndCrcBeforeAnyHeaderAreSilentlyIgnoredAtStartup)
{
  const auto d = make_detection_fragment(1, 1, 1, 1, 0, 1);
  ASSERT_TRUE(decoder_->process_packet(
    can_packet(rdi_near_element_can_message_id, make_detection_packet(1, 0, {d}))));
  ASSERT_TRUE(decoder_->process_packet(make_crc_packet(near_crc_id, 0)));
  EXPECT_TRUE(logger_->errors.empty());
  EXPECT_TRUE(near_.empty());
}

TEST_F(Srr520DecoderTest, NearElementWithoutHeaderIsReportedOnceTheFirstHeaderWasSeen)
{
  send_near(make_scan_header(1, 1, 0), {});
  ASSERT_TRUE(logger_->errors.empty());
  const auto d = make_detection_fragment(1, 1, 1, 1, 0, 1);
  ASSERT_TRUE(decoder_->process_packet(
    can_packet(rdi_near_element_can_message_id, make_detection_packet(1, 0, {d}))));
  EXPECT_TRUE(logger_->has_error("Near element before header"));

  logger_->errors.clear();
  ASSERT_TRUE(decoder_->process_packet(make_crc_packet(near_crc_id, 0)));
  EXPECT_TRUE(logger_->has_error("Incorrect number of RDI Near elements before CRC list"));
}

TEST_F(Srr520DecoderTest, HrrDetectionListIsDecoded)
{
  const auto a = make_detection_fragment(291, 138, 1656, 77, 0b01011, 12);
  send_hrr(make_scan_header(1, 4, 11), {{a}, {a}});

  ASSERT_EQ(hrr_.size(), 1u);
  const auto & list = *hrr_[0];
  EXPECT_EQ(list.header.frame_id, "srr_frame");
  EXPECT_EQ(list.header.stamp.sec, 1000);
  EXPECT_EQ(list.header.stamp.nanosec, 2000u);
  EXPECT_EQ(list.sequence_counter, 4);
  EXPECT_EQ(list.cycle_counter, 70000u);
  EXPECT_EQ(list.internal_time_stamp_usec, 123456u);
  EXPECT_EQ(list.signal_status, 5);
  EXPECT_NEAR(list.v_ambiguous, 0.003051851f * 1000 - 100.f, 1e-4);
  EXPECT_NEAR(list.max_range, 150.0, 1e-4);
  // 11 announced: 10 fragments of the first packet (the rest zero) and the first of the second
  ASSERT_EQ(list.detections.size(), 11u);
  EXPECT_NEAR(list.detections[1].range, 0.0, 1e-9);
  EXPECT_NEAR(list.detections[10].range, 0.024420024 * 291, 1e-4);
  EXPECT_NEAR(list.detections[10].azimuth_angle, 0.006159986 * 138 - 1.570796327, 1e-4);
  EXPECT_NEAR(list.detections[10].range_rate, 0.014662757 * 1656 - 15.0, 1e-4);
  EXPECT_NEAR(list.detections[10].rcs, 0.476190476 * 77 - 40.0, 1e-4);
  EXPECT_EQ(list.detections[10].pdh01, 100);
  EXPECT_NEAR(list.detections[10].snr, 1.7f * 12 + 11.f, 1e-4);

  ASSERT_EQ(packets_.size(), 1u);
  EXPECT_EQ(packets_[0]->packets.size(), 22u);
  EXPECT_EQ(packets_[0]->header.frame_id, "srr_frame");
}

TEST_F(Srr520DecoderTest, HrrFullListAndUnsyncedTime)
{
  std::vector<std::array<uint8_t, 6>> full(10, make_detection_fragment(100, 100, 100, 100, 0, 3));
  std::vector<std::vector<std::array<uint8_t, 6>>> all(20, full);
  send_hrr(make_scan_header(3, 4, 200), all);
  ASSERT_EQ(hrr_.size(), 1u);
  EXPECT_EQ(hrr_[0]->detections.size(), 200u);
  EXPECT_EQ(hrr_[0]->header.stamp.sec, 50);
  EXPECT_EQ(hrr_[0]->header.stamp.nanosec, 9u);
}

TEST_F(Srr520DecoderTest, HrrErrorsMirrorTheNearOnes)
{
  send_hrr(make_scan_header(1, 1, 0), {}, 20, true);
  EXPECT_TRUE(hrr_.empty());
  EXPECT_TRUE(logger_->has_error("RDI HRR: Transmitted CRC list does not coincide"));

  logger_->errors.clear();
  send_hrr(make_scan_header(1, 1, 0), {}, 19);
  EXPECT_TRUE(hrr_.empty());
  EXPECT_TRUE(logger_->has_error("Incorrect number of RDI HRR elements before CRC list"));

  logger_->errors.clear();
  const auto d = make_detection_fragment(1, 1, 1, 1, 0, 1);
  ASSERT_TRUE(decoder_->process_packet(
    can_packet(rdi_hrr_element_can_message_id, make_detection_packet(1, 0, {d}))));
  EXPECT_TRUE(logger_->has_error("HRR element before header"));
}

TEST_F(Srr520DecoderTest, HrrElementsAndCrcBeforeAnyHeaderAreSilentlyIgnoredAtStartup)
{
  const auto d = make_detection_fragment(1, 1, 1, 1, 0, 1);
  ASSERT_TRUE(decoder_->process_packet(
    can_packet(rdi_hrr_element_can_message_id, make_detection_packet(1, 0, {d}))));
  ASSERT_TRUE(decoder_->process_packet(make_crc_packet(hrr_crc_id, 0)));
  EXPECT_TRUE(logger_->errors.empty());
}

TEST_F(Srr520DecoderTest, ObjectListIsDecoded)
{
  ObjectFields f;
  f.id = 17;
  f.dist_x = 40000;
  f.dist_y = 20000;
  f.v_abs_x = 10000;
  f.v_abs_y = 12000;
  f.a_abs_x = 500;
  f.a_abs_y = 600;
  f.dist_x_std = 1000;
  f.dist_y_std = 2000;
  f.v_abs_x_std = 3000;  // multiple of 4, see the characterization test below
  f.v_abs_y_std = 4000;
  f.a_abs_x_std = 5000;
  f.a_abs_y_std = 6000;
  f.box_length = 600;
  f.box_width = 300;
  f.orientation = 2000;
  f.rcs = 1000;
  f.score = 9;
  f.life_cycles = 54321;
  f.box_valid = 1;
  f.status = 2;
  ObjectFields g;  // all zero except the id
  g.id = 18;

  // 3 objects announced, the second packet holds the third
  send_objects(
    make_object_header(1, 3, 3),
    {{make_object_fragment(f), make_object_fragment(g)}, {make_object_fragment(f)}});

  ASSERT_EQ(objects_.size(), 1u);
  const auto & list = *objects_[0];
  EXPECT_EQ(list.header.frame_id, "base_link");
  EXPECT_EQ(list.header.stamp.sec, 7);
  EXPECT_EQ(list.header.stamp.nanosec, 8u);
  EXPECT_EQ(list.internal_time_stamp_usec, 99u);
  EXPECT_EQ(list.global_time_stamp_sync_status, 1);
  EXPECT_EQ(list.signal_status, 3);
  EXPECT_EQ(list.sequence_counter, 3);
  EXPECT_EQ(list.cycle_counter, 12u);
  EXPECT_NEAR(list.ego_vx, 0.003051851 * 40000 - 100.0, 1e-3);
  EXPECT_NEAR(list.ego_yaw_rate, 9.58766e-05 * 30000 - 3.14159, 1e-4);
  EXPECT_EQ(list.motion_type, 2);

  ASSERT_EQ(list.objects.size(), 3u);
  const auto & o = list.objects[0];
  EXPECT_EQ(o.object_id, 17);
  EXPECT_NEAR(o.dist_x, 0.009155553 * 40000 - 300.0, 1e-3);
  EXPECT_NEAR(o.dist_y, 0.009155553 * 20000 - 300.0, 1e-3);
  EXPECT_NEAR(o.v_abs_x, 0.009156391 * 10000 - 75.0, 1e-3);
  EXPECT_NEAR(o.v_abs_y, 0.009156391 * 12000 - 75.0, 1e-3);
  EXPECT_NEAR(o.a_abs_x, 0.019569472 * 500 - 10.0, 1e-3);
  EXPECT_NEAR(o.a_abs_y, 0.019569472 * 600 - 10.0, 1e-3);
  EXPECT_NEAR(o.dist_x_std, 0.001831166 * 1000, 1e-4);
  EXPECT_NEAR(o.dist_y_std, 0.001831166 * 2000, 1e-4);
  EXPECT_NEAR(o.v_abs_x_std, 0.001831166 * 3000, 1e-4);
  EXPECT_NEAR(o.v_abs_y_std, 0.001831166 * 4000, 1e-4);
  EXPECT_NEAR(o.a_abs_x_std, 0.001831166 * 5000, 1e-4);
  EXPECT_NEAR(o.a_abs_y_std, 0.001831166 * 6000, 1e-4);
  EXPECT_NEAR(o.box_length, 0.007326007 * 600, 1e-4);
  EXPECT_NEAR(o.box_width, 0.007326007 * 300, 1e-4);
  EXPECT_NEAR(o.orientation, 0.001534729 * 2000 - 3.14159, 1e-4);
  EXPECT_NEAR(o.rcs, 0.024425989 * 1000 - 50.0, 1e-3);
  EXPECT_NEAR(o.score, 6.666666667 * 9, 1e-4);
  EXPECT_EQ(o.life_cycles, 54321);
  EXPECT_TRUE(o.box_valid);
  EXPECT_EQ(o.object_status, 2);

  EXPECT_EQ(list.objects[1].object_id, 18);
  EXPECT_NEAR(list.objects[1].dist_x, -300.0, 1e-6);
  EXPECT_NEAR(list.objects[1].v_abs_x, -75.0, 1e-6);
  EXPECT_FALSE(list.objects[1].box_valid);
  EXPECT_EQ(list.objects[1].object_status, 0);
  EXPECT_EQ(list.objects[2].object_id, 17);

  ASSERT_EQ(packets_.size(), 1u);
  EXPECT_EQ(packets_[0]->packets.size(), 22u);
  EXPECT_EQ(packets_[0]->header.frame_id, "base_link");
  EXPECT_EQ(packets_[0]->header.stamp.sec, 60);
}

TEST_F(Srr520DecoderTest, ObjectStatusAndBoxValidBitsAreIndependent)
{
  ObjectFields a;
  a.box_valid = 1;
  a.status = 0;
  ObjectFields b;
  b.box_valid = 0;
  b.status = 3;
  ObjectFields c;
  c.box_valid = 1;
  c.status = 1;
  send_objects(
    make_object_header(2, 1, 3),
    {{make_object_fragment(a), make_object_fragment(b)}, {make_object_fragment(c)}});
  ASSERT_EQ(objects_.size(), 1u);
  const auto & objs = objects_[0]->objects;
  ASSERT_EQ(objs.size(), 3u);
  EXPECT_TRUE(objs[0].box_valid);
  EXPECT_EQ(objs[0].object_status, 0);
  EXPECT_FALSE(objs[1].box_valid);
  EXPECT_EQ(objs[1].object_status, 3);
  EXPECT_TRUE(objs[2].box_valid);
  EXPECT_EQ(objs[2].object_status, 1);
  // Unsynchronized sensor: receive time of the header packet
  EXPECT_EQ(objects_[0]->header.stamp.sec, 60);
  EXPECT_EQ(objects_[0]->header.stamp.nanosec, 11u);
}

TEST_F(Srr520DecoderTest, CharacterizeVAbsXStdIgnoresItsTwoLowestBits)
{
  // Characterization of a suspected bug: the 14 bit field v_abs_x_std is assembled from
  // data[14] (4 bits), data[15] (8 bits) and `(data[15] & 0x03) >> 6`, which is always 0. The last
  // two bits presumably should come from the top of data[16], so the two lowest bits of the value
  // are always lost.
  ObjectFields f;
  f.v_abs_x_std = 0x3FFF;
  send_objects(make_object_header(1, 1, 1), {{make_object_fragment(f)}});
  ASSERT_EQ(objects_.size(), 1u);
  EXPECT_NEAR(objects_[0]->objects[0].v_abs_x_std, 0.001831166 * 0x3FFC, 1e-4);

  ObjectFields g;
  g.v_abs_x_std = 3;
  send_objects(make_object_header(1, 2, 1), {{make_object_fragment(g)}});
  ASSERT_EQ(objects_.size(), 2u);
  EXPECT_NEAR(objects_[1]->objects[0].v_abs_x_std, 0.0, 1e-9);
}

TEST_F(Srr520DecoderTest, ObjectErrors)
{
  send_objects(make_object_header(1, 1, 0), {}, 20, true);
  EXPECT_TRUE(objects_.empty());
  EXPECT_TRUE(logger_->has_error("Object: Transmitted CRC list does not coincide"));

  logger_->errors.clear();
  send_objects(make_object_header(1, 1, 0), {}, 19);
  EXPECT_TRUE(objects_.empty());
  EXPECT_TRUE(logger_->has_error("Incorrect number of object packages before CRC list"));

  logger_->errors.clear();
  ASSERT_TRUE(
    decoder_->process_packet(can_packet(object_can_message_id, make_object_packet(1, 0, {}))));
  EXPECT_TRUE(logger_->has_error("Object element before header"));
}

TEST_F(Srr520DecoderTest, ObjectElementsAndCrcBeforeAnyHeaderAreSilentlyIgnoredAtStartup)
{
  ASSERT_TRUE(
    decoder_->process_packet(can_packet(object_can_message_id, make_object_packet(1, 0, {}))));
  ASSERT_TRUE(decoder_->process_packet(make_crc_packet(object_crc_id, 0)));
  EXPECT_TRUE(logger_->errors.empty());
}

TEST_F(Srr520DecoderTest, UnknownCrcListIdIsReported)
{
  ASSERT_TRUE(decoder_->process_packet(make_crc_packet(9, 0)));
  EXPECT_TRUE(logger_->has_error("Unrecognized CRC id=9"));
}

TEST_F(Srr520DecoderTest, ScansAreProcessedWithoutCallbacks)
{
  ContinentalSRR520Decoder bare(config_, logger_);
  auto run = [&](std::vector<PacketPtr> packets) {
    for (auto & p : packets) EXPECT_TRUE(bare.process_packet(std::move(p)));
  };

  std::vector<PacketPtr> near_scan, hrr_scan, object_scan;
  uint16_t crc = 0xFFFF;
  near_scan.push_back(can_packet(rdi_near_header_can_message_id, make_scan_header(1, 1, 0)));
  for (int i = 0; i < 50; ++i) {
    near_scan.push_back(
      can_packet(rdi_near_element_can_message_id, make_detection_packet(1, i, {})));
  }
  for (auto & p : near_scan) crc = crc16(p->data.data() + 4, p->data.data() + p->data.size(), crc);
  near_scan.push_back(make_crc_packet(near_crc_id, crc));
  run(std::move(near_scan));

  crc = 0xFFFF;
  hrr_scan.push_back(can_packet(rdi_hrr_header_can_message_id, make_scan_header(1, 1, 0)));
  for (int i = 0; i < 20; ++i) {
    hrr_scan.push_back(can_packet(rdi_hrr_element_can_message_id, make_detection_packet(1, i, {})));
  }
  for (auto & p : hrr_scan) crc = crc16(p->data.data() + 4, p->data.data() + p->data.size(), crc);
  hrr_scan.push_back(make_crc_packet(hrr_crc_id, crc));
  run(std::move(hrr_scan));

  crc = 0xFFFF;
  object_scan.push_back(can_packet(object_header_can_message_id, make_object_header(1, 1, 0)));
  for (int i = 0; i < 20; ++i) {
    object_scan.push_back(can_packet(object_can_message_id, make_object_packet(1, i, {})));
  }
  for (auto & p : object_scan)
    crc = crc16(p->data.data() + 4, p->data.data() + p->data.size(), crc);
  object_scan.push_back(make_crc_packet(object_crc_id, crc));
  run(std::move(object_scan));

  const StatusPacket status{};
  EXPECT_TRUE(bare.process_packet(can_packet(status_can_message_id, status)));
  const uint8_t follow_up[8] = {};
  EXPECT_TRUE(bare.process_packet(can_packet(sync_follow_up_can_message_id, follow_up, 8)));
  EXPECT_TRUE(logger_->errors.empty());
}

TEST_F(Srr520DecoderTest, SyncFollowUpForwardsTheReceiveTimeAndThePacket)
{
  const uint8_t follow_up[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  ASSERT_TRUE(
    decoder_->process_packet(can_packet(sync_follow_up_can_message_id, follow_up, 8, 77, 88)));
  ASSERT_EQ(follow_ups_.size(), 1u);
  EXPECT_EQ(follow_ups_[0].sec, 77);
  EXPECT_EQ(follow_ups_[0].nanosec, 88u);
  ASSERT_EQ(packets_.size(), 1u);
  EXPECT_EQ(packets_[0]->header.frame_id, "srr_frame");
  EXPECT_EQ(packets_[0]->header.stamp.sec, 77);
  ASSERT_EQ(packets_[0]->packets.size(), 1u);
  EXPECT_EQ(packets_[0]->packets[0].data.size(), 12u);
}

namespace
{
StatusPacket make_status()
{
  StatusPacket s{};
  s.u_time_stamp = 111;
  s.u_global_time_stamp_sec = 222;
  s.u_global_time_stamp_nsec = 333;
  s.u_global_time_stamp_sync_status = 1;
  s.u_sw_version_major = 1;
  s.u_sw_version_minor = 2;
  s.u_sw_version_patch = 3;
  s.u_sensor_id = 4;
  s.u_long_pos = 32767 + 1000;
  s.u_lat_pos = 32767 - 500;
  s.u_vert_pos = 32767;
  s.u_long_pos_cog = 33000;
  s.u_wheelbase = 2500;
  s.u_yaw_angle = 7;
  s.u_cover_damping = 32768;
  s.u_plug_orientation = 0;
  s.u_aln_status_azimuth_available = 0b00000111;
  s.u_aln_current_azimuth_std = 1000;
  s.u_aln_current_azimuth = 10;
  s.u_aln_current_delta = 20;
  s.u_crc = 0xBEEF;
  s.u_sequence_counter = 9;
  return s;
}

std::map<std::string, std::string> as_map(const diagnostic_msgs::msg::DiagnosticStatus & status)
{
  std::map<std::string, std::string> m;
  for (const auto & kv : status.values) m[kv.key] = kv.value;
  return m;
}
}  // namespace

TEST_F(Srr520DecoderTest, StatusIsDecodedIntoDiagnostics)
{
  auto packet = can_packet(status_can_message_id, make_status(), 5, 6);
  const auto & data = packet->data;
  const uint16_t expected_crc = crc16(data.data() + 4, data.data() + data.size() - 3);
  ASSERT_TRUE(decoder_->process_packet(std::move(packet)));

  ASSERT_EQ(statuses_.size(), 1u);
  const auto & array = *statuses_[0];
  EXPECT_EQ(array.header.frame_id, "srr_frame");
  EXPECT_EQ(array.header.stamp.sec, 5);
  EXPECT_EQ(array.header.stamp.nanosec, 6u);
  ASSERT_EQ(array.status.size(), 1u);
  const auto & status = array.status[0];
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.name, "SRR");
  EXPECT_EQ(status.hardware_id, "SRR");
  EXPECT_EQ(status.message, "Sensor diagnostics for the SRR520");
  EXPECT_EQ(status.values.size(), 33u);

  const auto m = as_map(status);
  EXPECT_EQ(m.at("time_stamp"), "111");
  EXPECT_EQ(m.at("global_time_stamp_sec"), "222");
  EXPECT_EQ(m.at("global_time_stamp_nsec"), "333");
  EXPECT_EQ(m.at("global_time_stamp_sync_status"), "1");
  EXPECT_EQ(m.at("sw_version_patch"), "1.2.3");  // sic: the key holds the whole version
  EXPECT_EQ(m.at("sensor_id"), "4");
  EXPECT_EQ(m.at("long_pos"), std::to_string(1e-3f * 33767 - 32.767f));
  EXPECT_EQ(m.at("lat_pos"), std::to_string(1e-3f * 32267 - 32.767f));
  EXPECT_EQ(m.at("vert_pos"), std::to_string(1e-3f * 32767 - 32.767f));
  EXPECT_EQ(m.at("long_pos_cog"), std::to_string(1e-3f * 33000 - 32.767f));
  EXPECT_EQ(m.at("wheelbase"), std::to_string(1e-3f * 2500));
  EXPECT_EQ(m.at("cover_damping"), std::to_string(1e-3f * 32768 - 32.767f));
  EXPECT_EQ(m.at("plug_orientation"), "0:PLUG_BOTTOM");
  EXPECT_EQ(m.at("defective"), "Ok");
  EXPECT_EQ(m.at("supply_voltage_limit"), "Ok");
  EXPECT_EQ(m.at("sensor_off_temp"), "Ok");
  EXPECT_EQ(m.at("long_vel_invalid"), "Ok");
  EXPECT_EQ(m.at("long_accel_invalid"), "Ok");
  EXPECT_EQ(m.at("lat_accel_invalid"), "Ok");
  EXPECT_EQ(m.at("long_dir_invalid"), "Ok");
  EXPECT_EQ(m.at("yaw_rate_invalid"), "Ok");
  EXPECT_EQ(m.at("ext_disturbed"), "Ok");
  EXPECT_EQ(m.at("com_error"), "Ok");
  EXPECT_EQ(m.at("sw_error"), "Ok");
  EXPECT_EQ(m.at("aln_status_driving"), "Driving conditions met");
  EXPECT_EQ(m.at("aln_status_sensor"), "Sensor is adjusted");
  EXPECT_EQ(m.at("aln_azimuth_available"), "1");
  EXPECT_EQ(m.at("aln_current_azimuth_std"), std::to_string(1.52593e-05 * 1000));
  EXPECT_EQ(m.at("crc_check"), std::to_string(0xBEEF) + "|" + std::to_string(expected_crc));
  EXPECT_EQ(m.at("sequence_counter"), "9");

  // Characterization of a suspected bug: the angle resolution is 9.58766 (not 9.58766e-05 as for
  // the object yaw rate), so the angles are far outside of the range of an angle in radians.
  EXPECT_EQ(m.at("yaw_angle"), std::to_string(9.58766f * 7 - 3.14159f));
  EXPECT_EQ(m.at("aln_current_azimuth"), std::to_string(9.58766f * 10 - 3.14159f));
  EXPECT_EQ(m.at("aln_current_delta"), std::to_string(9.58766f * 20 - 3.14159f));

  // The raw packet is forwarded as well
  ASSERT_EQ(packets_.size(), 1u);
  EXPECT_EQ(packets_[0]->packets.size(), 1u);
  EXPECT_EQ(packets_[0]->header.frame_id, "srr_frame");
}

TEST_F(Srr520DecoderTest, StatusFlagsAreListedAndSetTheLevel)
{
  auto run = [&](const StatusPacket & s) {
    EXPECT_TRUE(decoder_->process_packet(can_packet(status_can_message_id, s)));
    return std::make_pair(as_map(statuses_.back()->status[0]), statuses_.back()->status[0].level);
  };

  auto s = make_status();
  s.u_global_time_stamp_sync_status = 2;
  auto [m, level] = run(s);
  EXPECT_EQ(level, DiagnosticStatus::WARN);

  s = make_status();
  s.u_defective = 0xFF;
  std::tie(m, level) = run(s);
  EXPECT_EQ(level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    m.at("defective"),
    "Current Near Scan RF Error, Near Scan RF this OPC, Current HRR Scan RF Error, HRR Scan RF "
    "this OPC, Current RF HW Error, RF HW Error this OPC, Current HW Error, HW Error this OPC");

  s = make_status();
  s.u_defective = 0x04;
  std::tie(m, level) = run(s);
  EXPECT_EQ(m.at("defective"), "Current HRR Scan RF Error");

  s = make_status();
  s.u_supply_voltage_limit = 0x0F;
  std::tie(m, level) = run(s);
  EXPECT_EQ(level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    m.at("supply_voltage_limit"),
    "Current Overvoltage Error, Overvoltage Error this OPC, Current Undervoltage Error, "
    "Undervoltage Error this OPC");

  s = make_status();
  s.u_sensor_off_temp = 0x0F;
  std::tie(m, level) = run(s);
  EXPECT_EQ(level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    m.at("sensor_off_temp"),
    "Current Overtemperature Error, Overtemperature Error this OPC, Current Undertemperature "
    "Error, Undertemperature Error this OPC");

  s = make_status();
  s.u_ext_disturbed = 0xFF;
  std::tie(m, level) = run(s);
  EXPECT_EQ(level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    m.at("ext_disturbed"),
    "Current Near Scan RF Error, Near Scan RF this OPC, Current HRR Scan RF Error, HRR Scan RF "
    "this OPC, Current RF HW Error, RF HW Error this OPC, Current HW Error, HW Error this OPC");

  s = make_status();
  s.u_com_error = 1;
  std::tie(m, level) = run(s);
  EXPECT_EQ(level, DiagnosticStatus::ERROR);
  EXPECT_EQ(m.at("com_error"), "Current error");
  s.u_com_error = 2;
  std::tie(m, level) = run(s);
  EXPECT_EQ(m.at("com_error"), "Error this OPC");
  s.u_com_error = 3;
  std::tie(m, level) = run(s);
  EXPECT_EQ(m.at("com_error"), "Current error, Error this OPC");
  s.u_com_error = 4;
  std::tie(m, level) = run(s);
  EXPECT_EQ(m.at("com_error"), "Invalid value");
}

TEST_F(Srr520DecoderTest, VehicleDynamicsFlagsAreSplitIntoFields)
{
  auto run = [&](const StatusPacket & s) {
    EXPECT_TRUE(decoder_->process_packet(can_packet(status_can_message_id, s)));
    return std::make_pair(as_map(statuses_.back()->status[0]), statuses_.back()->status[0].level);
  };

  auto s = make_status();
  s.u_dynamics_invalid0 = 0b11100100;  // vel 0, accel 1, lat accel 2, dir 3
  auto [m, level] = run(s);
  EXPECT_EQ(m.at("long_vel_invalid"), "Ok");
  EXPECT_EQ(m.at("long_accel_invalid"), "Current error");
  EXPECT_EQ(m.at("lat_accel_invalid"), "Error this OPC");
  EXPECT_EQ(m.at("long_dir_invalid"), "Current error, Error this OPC");
  EXPECT_EQ(m.at("yaw_rate_invalid"), "Ok");
  EXPECT_EQ(level, DiagnosticStatus::WARN);

  s = make_status();
  s.u_dynamics_invalid0 = 0b00000001;
  std::tie(m, level) = run(s);
  EXPECT_EQ(m.at("long_vel_invalid"), "Current error");
  EXPECT_EQ(level, DiagnosticStatus::WARN);

  s = make_status();
  s.u_dynamics_invalid1 = 0b00000010;
  std::tie(m, level) = run(s);
  EXPECT_EQ(m.at("yaw_rate_invalid"), "Error this OPC");
  EXPECT_EQ(m.at("long_vel_invalid"), "Ok");
  EXPECT_EQ(level, DiagnosticStatus::WARN);
}

TEST_F(Srr520DecoderTest, SoftwareErrorBitsAndLevel)
{
  auto run = [&](uint16_t sw_error) {
    auto s = make_status();
    s.u_sw_error = sw_error;
    EXPECT_TRUE(decoder_->process_packet(can_packet(status_can_message_id, s)));
    return std::make_pair(as_map(statuses_.back()->status[0]), statuses_.back()->status[0].level);
  };

  auto [m, level] = run(0x00FF);
  EXPECT_EQ(level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    m.at("sw_error"),
    "Current Internal SW Error, Internal SW Error this OPC, Reset Error, Current Nvm Integrity, "
    "Nvm Integrity Error this OPC, RF HW Error this OPC, Runtime Error, Last Sensor Config "
    "Message Rejected Upper");

  // Only the lowest four bits (current errors) raise the level; the others are listed only
  std::tie(m, level) = run(0x00F0);
  EXPECT_EQ(level, DiagnosticStatus::OK);
  EXPECT_NE(m.at("sw_error"), "Ok");

  std::tie(m, level) = run(0x0001);
  EXPECT_EQ(level, DiagnosticStatus::ERROR);
  EXPECT_EQ(m.at("sw_error"), "Current Internal SW Error");

  // The upper byte of the 16 bit field is dropped
  std::tie(m, level) = run(0xFF00);
  EXPECT_EQ(m.at("sw_error"), "Ok");
  EXPECT_EQ(level, DiagnosticStatus::OK);
}

TEST_F(Srr520DecoderTest, PlugAndAlignmentFlags)
{
  auto s = make_status();
  s.u_plug_orientation = 0xFF;  // only the lowest bit counts
  s.u_aln_status_azimuth_available = 0b00000000;
  EXPECT_TRUE(decoder_->process_packet(can_packet(status_can_message_id, s)));
  auto m = as_map(statuses_.back()->status[0]);
  EXPECT_EQ(m.at("plug_orientation"), "1:PLUG_TOP");
  EXPECT_EQ(m.at("aln_status_driving"), "Driving conditions NOT met");
  EXPECT_EQ(m.at("aln_status_sensor"), "Sensor is not adjusted");
  EXPECT_EQ(m.at("aln_azimuth_available"), "0");

  s.u_aln_status_azimuth_available = 0b00000010;
  EXPECT_TRUE(decoder_->process_packet(can_packet(status_can_message_id, s)));
  m = as_map(statuses_.back()->status[0]);
  EXPECT_EQ(m.at("aln_status_driving"), "Driving conditions NOT met");
  EXPECT_EQ(m.at("aln_status_sensor"), "Sensor is adjusted");
  EXPECT_EQ(m.at("aln_azimuth_available"), "0");

  s.u_aln_status_azimuth_available = 0b00000100;
  EXPECT_TRUE(decoder_->process_packet(can_packet(status_can_message_id, s)));
  m = as_map(statuses_.back()->status[0]);
  EXPECT_EQ(m.at("aln_status_driving"), "Driving conditions NOT met");
  EXPECT_EQ(m.at("aln_azimuth_available"), "1");
}

}  // namespace nebula::drivers::continental_srr520
