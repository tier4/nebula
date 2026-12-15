// Copyright 2026 TIER IV, Inc.

#include "nebula_core_hw_interfaces/connections/can.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace nebula::drivers::connections
{

using std::chrono_literals::operator""ms;

class TestCan : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Create an AF_UNIX datagram socketpair to seamlessly mock a bidirectional CAN bus
    // fds_[0] represents the interface seen by the CanSocket (the "receiver/listener")
    // fds_[1] represents the other end of the fake bus (the "sender/publisher")
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, fds_) == -1) {
      FAIL() << "Failed to create socketpair";
    }
  }

  void TearDown() override
  {
    if (fds_[0] != -1) close(fds_[0]);
    if (fds_[1] != -1) close(fds_[1]);
  }

  // Gives the file descriptor for the "node" simulating the ROS driver
  std::string get_receiver_interface() const { return "mock_fd:" + std::to_string(fds_[0]); }
  // Gives the file descriptor for the "node" simulating the external hardware sending data
  std::string get_sender_interface() const { return "mock_fd:" + std::to_string(fds_[1]); }

  // The raw end of the fake bus, to inject arbitrary (also malformed) datagrams
  int sender_fd() const { return fds_[1]; }

  void close_sender()
  {
    close(fds_[1]);
    fds_[1] = -1;
  }

  void write_raw(const void * data, size_t size) const
  {
    ASSERT_EQ(::write(fds_[1], data, size), static_cast<ssize_t>(size));
  }

private:
  int fds_[2]{-1, -1};
};

TEST_F(TestCan, TestBuilderInvalidInterface)
{
  ASSERT_THROW(CanSocket::Builder("invalid_can").bind(), SocketError);
}

TEST_F(TestCan, TestLifecycle)
{
  auto sock = CanSocket::Builder(get_receiver_interface()).bind();
  sock.subscribe([](const auto &, const auto &) {});
  sock.unsubscribe();
}

TEST_F(TestCan, TestSendReceive)
{
  auto sender = CanSocket::Builder(get_sender_interface()).bind();
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();

  std::atomic_bool received{false};
  can_frame sent_frame{};
  sent_frame.can_id = 0x123;
  sent_frame.can_dlc = 4;
  sent_frame.data[0] = 0xDE;
  sent_frame.data[1] = 0xAD;
  sent_frame.data[2] = 0xBE;
  sent_frame.data[3] = 0xEF;

  receiver.subscribe([&](const canfd_frame & frame, const auto &) {
    if (
      frame.can_id == sent_frame.can_id && frame.len == sent_frame.can_dlc &&
      std::memcmp(frame.data, sent_frame.data, frame.len) == 0) {
      received = true;
    }
  });

  sender.send(sent_frame);

  for (int i = 0; i < 20; ++i) {
    if (received) break;
    std::this_thread::sleep_for(50ms);
  }

  ASSERT_TRUE(received);
}

TEST_F(TestCan, TestSendReceiveFD)
{
  auto sender = CanSocket::Builder(get_sender_interface()).bind();
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();

  sender.set_fd_mode(true);
  receiver.set_fd_mode(true);

  canfd_frame sent_frame{};
  sent_frame.can_id = 0x456;
  sent_frame.len = 12;
  // Set some data (0..11)
  for (int i = 0; i < 12; ++i) sent_frame.data[i] = i;

  std::thread sender_thread([&]() {
    std::this_thread::sleep_for(100ms);
    sender.send_fd(sent_frame);
  });

  canfd_frame recv_frame{};
  bool success = receiver.receive_fd(recv_frame, 1000ms);
  sender_thread.join();

  ASSERT_TRUE(success);
  ASSERT_EQ(recv_frame.can_id, sent_frame.can_id);
  ASSERT_EQ(recv_frame.len, sent_frame.len);
  ASSERT_EQ(std::memcmp(recv_frame.data, sent_frame.data, sent_frame.len), 0);
}

TEST_F(TestCan, TestBuilderSetPollingInterval)
{
  auto sock = CanSocket::Builder(get_receiver_interface()).set_polling_interval(50).bind();
  (void)sock;
}

TEST_F(TestCan, TestIsSubscribed)
{
  auto sock = CanSocket::Builder(get_receiver_interface()).bind();
  ASSERT_FALSE(sock.is_subscribed());
  sock.subscribe([](const auto &, const auto &) {});
  ASSERT_TRUE(sock.is_subscribed());
  sock.unsubscribe();
  ASSERT_FALSE(sock.is_subscribed());
}

TEST_F(TestCan, TestSetTimestamping)
{
  auto sock = CanSocket::Builder(get_receiver_interface()).bind();
  ASSERT_NO_THROW(sock.set_timestamping(true));
  ASSERT_NO_THROW(sock.set_timestamping(false));
}

TEST_F(TestCan, TestAsyncTimestamp)
{
  auto sender = CanSocket::Builder(get_sender_interface()).bind();
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();

  receiver.set_timestamping(true);

  std::atomic_bool received{false};
  uint64_t received_ts{0};

  receiver.subscribe([&](const canfd_frame &, const CanSocket::RxMetadata & metadata) {
    if (metadata.timestamp_ns.has_value()) {
      received_ts = metadata.timestamp_ns.value();
    }
    received = true;
  });

  can_frame frame{};
  frame.can_id = 0x100;
  frame.can_dlc = 1;
  frame.data[0] = 0x01;

  sender.send(frame);

  for (int i = 0; i < 20; ++i) {
    if (received) break;
    std::this_thread::sleep_for(50ms);
  }

  ASSERT_TRUE(received);
  EXPECT_GT(received_ts, 0u);
  // The kernel timestamp is wall clock time in nanoseconds
  timespec now{};
  clock_gettime(CLOCK_REALTIME, &now);
  const auto now_ns = static_cast<uint64_t>(now.tv_sec) * 1000000000ULL + now.tv_nsec;
  EXPECT_LE(received_ts, now_ns);
  EXPECT_GT(received_ts + 10'000'000'000ULL, now_ns);
}

TEST_F(TestCan, TestSetFilters)
{
  auto sock = CanSocket::Builder(get_receiver_interface()).bind();
  std::vector<can_filter> filters;
  can_filter filter{};
  filter.can_id = 0x123;
  filter.can_mask = CAN_SFF_MASK;
  filters.push_back(filter);
  ASSERT_NO_THROW(sock.set_filters(filters));
}

TEST_F(TestCan, TestReceiveFdWithMetadata)
{
  auto sender = CanSocket::Builder(get_sender_interface()).bind();
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();

  sender.set_fd_mode(true);
  receiver.set_fd_mode(true);
  receiver.set_timestamping(true);

  canfd_frame sent_frame{};
  sent_frame.can_id = 0x789;
  sent_frame.len = 8;
  for (int i = 0; i < 8; ++i) sent_frame.data[i] = i;

  std::thread sender_thread([&]() {
    std::this_thread::sleep_for(100ms);
    sender.send_fd(sent_frame);
  });

  canfd_frame recv_frame{};
  CanSocket::RxMetadata metadata{};
  bool success = receiver.receive_fd(recv_frame, 1000ms, metadata);
  sender_thread.join();

  ASSERT_TRUE(success);
  ASSERT_EQ(recv_frame.can_id, sent_frame.can_id);
  // Timestamp should be present when timestamping is enabled
  EXPECT_TRUE(metadata.timestamp_ns.has_value());
}

TEST_F(TestCan, TestReceiveFdTimeout)
{
  auto sock = CanSocket::Builder(get_receiver_interface()).bind();
  sock.set_fd_mode(true);

  canfd_frame frame{};
  // Should timeout since nobody is sending
  bool success = sock.receive_fd(frame, 50ms);
  ASSERT_FALSE(success);
}

TEST_F(TestCan, TestBindToAnInterfaceThatIsNotCanFails)
{
  // `lo` exists, but is no CAN interface, so binding the CAN socket to it fails
  EXPECT_THROW(CanSocket::Builder("lo").bind(), SocketError);
}

TEST_F(TestCan, TestReceiverSkipsDatagramsOfInvalidSize)
{
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();

  std::mutex mutex;
  std::vector<canfd_frame> frames;
  receiver.subscribe([&](const canfd_frame & frame, const auto &) {
    std::lock_guard lock(mutex);
    frames.push_back(frame);
  });

  testing::internal::CaptureStderr();

  // 5 bytes are neither a CAN (16 B) nor a CAN FD (72 B) frame, and neither is an empty datagram
  const uint8_t junk[5] = {1, 2, 3, 4, 5};
  write_raw(junk, sizeof(junk));
  write_raw(junk, 0);

  // A CAN FD frame follows, including its flags
  canfd_frame fd_frame{};
  fd_frame.can_id = 0x1ABCDEF | CAN_EFF_FLAG;
  fd_frame.len = 12;
  fd_frame.flags = CANFD_BRS;
  for (int i = 0; i < 12; ++i) fd_frame.data[i] = static_cast<uint8_t>(0xA0 + i);
  write_raw(&fd_frame, sizeof(fd_frame));

  // And a CAN frame, which is widened to a CAN FD frame without flags
  can_frame can_frame_in{};
  can_frame_in.can_id = 0x123;
  can_frame_in.can_dlc = 2;
  can_frame_in.data[0] = 0x11;
  can_frame_in.data[1] = 0x22;
  write_raw(&can_frame_in, sizeof(can_frame_in));

  for (int i = 0; i < 100; ++i) {
    {
      std::lock_guard lock(mutex);
      if (frames.size() >= 2) break;
    }
    std::this_thread::sleep_for(20ms);
  }
  receiver.unsubscribe();
  const std::string log = testing::internal::GetCapturedStderr();

  EXPECT_NE(
    log.find("Warning: Incomplete or invalid CAN frame received (size: 5)"), std::string::npos);
  EXPECT_NE(
    log.find("Warning: Incomplete or invalid CAN frame received (size: 0)"), std::string::npos);
  EXPECT_EQ(log.find("CanSocket receiver error"), std::string::npos);

  std::lock_guard lock(mutex);
  ASSERT_EQ(frames.size(), 2U);

  EXPECT_EQ(frames[0].can_id, fd_frame.can_id);
  EXPECT_EQ(frames[0].len, 12);
  EXPECT_EQ(frames[0].flags, CANFD_BRS);
  EXPECT_EQ(std::memcmp(frames[0].data, fd_frame.data, 12), 0);

  EXPECT_EQ(frames[1].can_id, 0x123U);
  EXPECT_EQ(frames[1].len, 2);
  EXPECT_EQ(frames[1].flags, 0);
  EXPECT_EQ(frames[1].data[0], 0x11);
  EXPECT_EQ(frames[1].data[1], 0x22);
}

TEST_F(TestCan, TestReceiverSurvivesSocketErrors)
{
  // A pipe is pollable but not a socket, so `recvmsg` fails with ENOTSOCK on every attempt
  int pipe_fds[2];
  ASSERT_EQ(pipe(pipe_fds), 0);
  const uint8_t byte = 0;
  ASSERT_EQ(::write(pipe_fds[1], &byte, 1), 1);

  auto receiver = CanSocket::Builder("mock_fd:" + std::to_string(pipe_fds[0])).bind();
  std::atomic_int n_frames{0};

  testing::internal::CaptureStderr();
  receiver.subscribe([&](const auto &, const auto &) { ++n_frames; });
  std::this_thread::sleep_for(100ms);
  // The receiver keeps running after errors, until it is stopped
  EXPECT_TRUE(receiver.is_subscribed());
  receiver.unsubscribe();
  const std::string log = testing::internal::GetCapturedStderr();

  EXPECT_NE(log.find("CanSocket receiver error: "), std::string::npos);
  EXPECT_EQ(n_frames, 0);

  close(pipe_fds[0]);
  close(pipe_fds[1]);
}

TEST_F(TestCan, TestReceiveFdAcceptsStandardAndShortFrames)
{
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();

  // A 16 byte standard CAN frame has the same layout as the start of a CAN FD frame
  can_frame standard{};
  standard.can_id = 0x321;
  standard.can_dlc = 3;
  standard.data[0] = 7;
  standard.data[1] = 8;
  standard.data[2] = 9;
  write_raw(&standard, sizeof(standard));

  canfd_frame frame{};
  ASSERT_TRUE(receiver.receive_fd(frame, 500ms));
  EXPECT_EQ(frame.can_id, 0x321U);
  EXPECT_EQ(frame.len, 3);
  EXPECT_EQ(frame.data[2], 9);

  // A CAN FD frame with the maximum payload is accepted
  canfd_frame full{};
  full.can_id = 0x55;
  full.len = CANFD_MAX_DLEN;
  write_raw(&full, sizeof(full));
  ASSERT_TRUE(receiver.receive_fd(frame, 500ms));
  EXPECT_EQ(frame.len, CANFD_MAX_DLEN);
}

TEST_F(TestCan, TestReceiveFdRejectsMalformedFrames)
{
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();
  canfd_frame frame{};

  // Shorter than the id and length fields
  const uint8_t junk[3] = {1, 2, 3};
  write_raw(junk, sizeof(junk));
  try {
    receiver.receive_fd(frame, 500ms);
    FAIL() << "expected an exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Corrupted CAN frame received");
  }

  // Exactly the id and length fields (5 bytes) are enough to read the header, but no data follows
  const uint8_t header_only[5] = {1, 0, 0, 0, 0};
  write_raw(header_only, sizeof(header_only));
  try {
    receiver.receive_fd(frame, 500ms);
    FAIL() << "expected an exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Incomplete CAN FD frame received");
  }

  // Declared payload longer than the CAN FD maximum
  canfd_frame too_long{};
  too_long.can_id = 1;
  too_long.len = CANFD_MAX_DLEN + 1;
  write_raw(&too_long, sizeof(too_long));
  try {
    receiver.receive_fd(frame, 500ms);
    FAIL() << "expected an exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Frame length is larger than max allowed CAN FD payload length");
  }

  // Declared payload longer than the data that arrived: header (8 B) + 5 data bytes for 10
  uint8_t incomplete[8 + 5] = {};
  incomplete[4] = 10;
  write_raw(incomplete, sizeof(incomplete));
  try {
    receiver.receive_fd(frame, 500ms);
    FAIL() << "expected an exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Incomplete CAN FD frame received");
  }

  // The socket is still usable afterwards
  canfd_frame ok{};
  ok.can_id = 2;
  ok.len = 1;
  write_raw(&ok, sizeof(ok));
  EXPECT_TRUE(receiver.receive_fd(frame, 500ms));
  EXPECT_EQ(frame.can_id, 2U);
}

TEST_F(TestCan, TestSendFailsWhenThePeerIsGone)
{
  auto sock = CanSocket::Builder(get_receiver_interface()).bind();
  close_sender();

  can_frame frame{};
  frame.can_id = 1;
  EXPECT_THROW(sock.send(frame), SocketError);

  canfd_frame fd_frame{};
  fd_frame.can_id = 1;
  EXPECT_THROW(sock.send_fd(fd_frame), SocketError);
}

TEST_F(TestCan, TestMovedSocketKeepsReceiving)
{
  auto sender = CanSocket::Builder(get_sender_interface()).bind();
  auto original = CanSocket::Builder(get_receiver_interface()).bind();

  std::atomic_int n_received{0};
  original.subscribe([&](const auto &, const auto &) { ++n_received; });

  // The receiver thread is stopped on the old object and restarted on the new one with the same
  // callback
  CanSocket moved(std::move(original));
  EXPECT_FALSE(original.is_subscribed());
  EXPECT_TRUE(moved.is_subscribed());

  can_frame frame{};
  frame.can_id = 0x10;
  frame.can_dlc = 1;
  sender.send(frame);

  for (int i = 0; i < 100 && n_received == 0; ++i) {
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(n_received, 1);
}

TEST_F(TestCan, TestSubscribingAgainReplacesTheCallback)
{
  auto sender = CanSocket::Builder(get_sender_interface()).bind();
  auto receiver = CanSocket::Builder(get_receiver_interface()).bind();

  std::atomic_int first{0};
  std::atomic_int second{0};
  receiver.subscribe([&](const auto &, const auto &) { ++first; });
  receiver.subscribe([&](const auto &, const auto &) { ++second; });

  can_frame frame{};
  frame.can_id = 0x10;
  frame.can_dlc = 1;
  sender.send(frame);

  for (int i = 0; i < 100 && second == 0; ++i) {
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(first, 0);
  EXPECT_EQ(second, 1);
}

TEST(TestCanFilters, ParseCanFilters)
{
  EXPECT_TRUE(parse_can_filters("").empty());

  // Without a mask, the mask depends on the id range: standard (11 bit) or extended (29 bit)
  const auto filters = parse_can_filters("0x123, 0x1FFFFFF ,0x456:0x7F0");
  ASSERT_EQ(filters.size(), 3U);
  EXPECT_EQ(filters[0].can_id, 0x123U);
  EXPECT_EQ(filters[0].can_mask, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG);
  EXPECT_EQ(filters[1].can_id, 0x1FFFFFFU | CAN_EFF_FLAG);
  EXPECT_EQ(filters[1].can_mask, CAN_EFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG);
  EXPECT_EQ(filters[2].can_id, 0x456U);
  EXPECT_EQ(filters[2].can_mask, 0x7F0U);

  // 0x7FF is the highest standard id
  EXPECT_EQ(parse_can_filters("0x7FF")[0].can_mask, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG);
  EXPECT_EQ(parse_can_filters("0x800")[0].can_id, 0x800U | CAN_EFF_FLAG);

  // Decimal and octal notation are understood too
  EXPECT_EQ(parse_can_filters("291")[0].can_id, 0x123U);
  EXPECT_EQ(parse_can_filters("0443")[0].can_id, 0x123U);
}

TEST(TestCanFilters, ParseCanFiltersSkipsInvalidEntries)
{
  testing::internal::CaptureStderr();
  const auto filters = parse_can_filters("abc, 0x10:xyz,,  ,0x20");
  const std::string log = testing::internal::GetCapturedStderr();

  ASSERT_EQ(filters.size(), 1U);
  EXPECT_EQ(filters[0].can_id, 0x20U);
  EXPECT_NE(log.find("Invalid CAN filter entry 'abc'"), std::string::npos);
  EXPECT_NE(log.find("Invalid CAN filter entry '0x10:xyz'"), std::string::npos);
}

}  // namespace nebula::drivers::connections

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
