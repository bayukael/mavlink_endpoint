#include <byte_transport/Registry.h>
#include <byte_transport/Transport.h>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <future>
#include <gtest/gtest.h>
#include <mavlink.h>
#include <mavlink_endpoint/MavlinkEndpoint.h>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <vector>

using MavlinkEndpoint = pendarlab::lib::comm::MavlinkEndpoint;
using MavlinkEndpointState = pendarlab::lib::comm::MavlinkEndpointState;
using MavlinkEndpointToken = pendarlab::lib::comm::MavlinkEndpointToken;
using MavlinkEndpointPacket = pendarlab::lib::comm::MavlinkEndpointPacket;
using ByteTransport = pendarlab::lib::comm::byte_transport::Transport;
using ConfigParseResult = pendarlab::lib::comm::byte_transport::ConfigParseResult;
using Config = pendarlab::lib::comm::byte_transport::Config;
using TransportDefinition = pendarlab::lib::comm::byte_transport::TransportDefinition;
using ByteTransportRegistry = pendarlab::lib::comm::byte_transport::Registry;

// The public setter takes std::chrono::microseconds, so coarser units must
// convert implicitly and losslessly while finer units must be rejected at
// compile time (narrowing). These assertions pin that contract down: they would
// fail to compile if the parameter/return type were changed to a bare integer
// or if the unit changed.
static_assert(std::is_convertible<std::chrono::milliseconds, std::chrono::microseconds>::value,
              "Coarser durations such as milliseconds must convert implicitly to microseconds.");
static_assert(std::is_convertible<std::chrono::seconds, std::chrono::microseconds>::value,
              "Coarser durations such as seconds must convert implicitly to microseconds.");
static_assert(!std::is_convertible<std::chrono::nanoseconds, std::chrono::microseconds>::value,
              "Sub-microsecond durations such as nanoseconds must not convert implicitly; use std::chrono::ceil<std::chrono::microseconds>(...) to opt in.");
// Negative-compile check: the following must NOT compile because a
// std::chrono::nanoseconds does not implicitly convert to std::chrono::microseconds.
// mav_ep_->setNoDataReadDelay(std::chrono::nanoseconds(500));
// The supported explicit form is:
// mav_ep_->setNoDataReadDelay(std::chrono::ceil<std::chrono::microseconds>(std::chrono::nanoseconds(500)));

class MockByteTransport : public ByteTransport
{
public:
  MockByteTransport() = default;
  ~MockByteTransport() = default;
  static std::unique_ptr<ByteTransport> create(const std::unordered_map<std::string, std::string>& cfg);
  static ConfigParseResult validateConfig(const std::unordered_map<std::string, std::string>&);
  int read(unsigned char* buf, unsigned int buf_size) override;
  int write(const unsigned char* buf, unsigned int length) override;
};

std::unique_ptr<ByteTransport> MockByteTransport::create(const std::unordered_map<std::string, std::string>& cfg)
{
  return std::make_unique<MockByteTransport>();
}

ConfigParseResult MockByteTransport::validateConfig(const std::unordered_map<std::string, std::string>&)
{
  ConfigParseResult res;
  res.config = std::make_unique<Config>();
  return res;
}

int MockByteTransport::read(unsigned char* buf, unsigned int buf_size)
{
  auto time_to_wake_up = std::chrono::steady_clock::now() + std::chrono::milliseconds(1);
  mavlink_heartbeat_t heartbeat_msg = { 0 };
  mavlink_message_t msg;
  mavlink_msg_heartbeat_encode(1, 1, &msg, &heartbeat_msg);
  unsigned int len = mavlink_msg_to_send_buffer(buf, &msg); // 12 bytes of packet header + 9 bytes of heartbeat payload = 21 bytes
  std::this_thread::sleep_until(time_to_wake_up);

  return len;
}

int MockByteTransport::write(const unsigned char* buf, unsigned int length)
{
  return length;
}

class MockByteTransportDefinition : public TransportDefinition
{
  std::unique_ptr<ByteTransport> create(const Config& cfg) const override;
  ConfigParseResult parseConfig(const std::unordered_map<std::string, std::string>&) const override;
};

std::unique_ptr<ByteTransport> MockByteTransportDefinition::create(const Config& cfg) const
{
  return std::make_unique<MockByteTransport>();
}

ConfigParseResult MockByteTransportDefinition::parseConfig(const std::unordered_map<std::string, std::string>&) const
{
  ConfigParseResult res;
  res.config = std::make_unique<Config>();
  return res;
}

// A transport whose read() always fails by returning a negative value, used to
// exercise the guard in MavlinkEndpointImpl::listeningRoutine(). Before the fix,
// a negative read() return was implicitly converted to a huge size_t and drove
// the byte-processing loop out of bounds (segfault). This transport lets a test
// prove that a failed read no longer crashes the endpoint.
class NegativeReadByteTransport : public ByteTransport
{
public:
  NegativeReadByteTransport() = default;
  ~NegativeReadByteTransport() = default;
  int read(unsigned char* buf, unsigned int buf_size) override { return -1; }
  int write(const unsigned char* buf, unsigned int length) override { return -1; }
};

class NegativeReadByteTransportDefinition : public TransportDefinition
{
  std::unique_ptr<ByteTransport> create(const Config& cfg) const override
  {
    return std::make_unique<NegativeReadByteTransport>();
  }
  ConfigParseResult parseConfig(const std::unordered_map<std::string, std::string>&) const override
  {
    ConfigParseResult res;
    res.config = std::make_unique<Config>();
    return res;
  }
};

static NegativeReadByteTransportDefinition g_negative_read_transport_def;

static MockByteTransportDefinition g_mock_transport_def;

// A transport whose read() always fails (negative return) and which counts how
// many times read() was called. It is used to observe the no-data read delay:
// with a non-zero delay the listening thread backs off between failed reads, so
// the number of reads within a fixed window stays small. Without the delay the
// warning-free busy-spin would perform orders of magnitude more reads.
class CountingNegativeReadByteTransport : public ByteTransport
{
public:
  CountingNegativeReadByteTransport() = default;
  ~CountingNegativeReadByteTransport() = default;
  int read(unsigned char* buf, unsigned int buf_size) override
  {
    read_count_.fetch_add(1);
    return -1;
  }
  int write(const unsigned char* buf, unsigned int length) override { return -1; }

  static void resetReadCount() { read_count_.store(0); }
  static int readCount() { return read_count_.load(); }

private:
  static std::atomic<int> read_count_;
};

std::atomic<int> CountingNegativeReadByteTransport::read_count_{ 0 };

class CountingNegativeReadByteTransportDefinition : public TransportDefinition
{
  std::unique_ptr<ByteTransport> create(const Config& cfg) const override
  {
    return std::make_unique<CountingNegativeReadByteTransport>();
  }
  ConfigParseResult parseConfig(const std::unordered_map<std::string, std::string>&) const override
  {
    ConfigParseResult res;
    res.config = std::make_unique<Config>();
    return res;
  }
};

static CountingNegativeReadByteTransportDefinition g_counting_negative_read_transport_def;

class MockCallback : public std::enable_shared_from_this<MockCallback>
{
public:
  static std::shared_ptr<MockCallback> create();
  static void theCallback(std::weak_ptr<MockCallback> worker, const MavlinkEndpointPacket& packet);
  static void listeningCallback(std::weak_ptr<MockCallback> worker, const MavlinkEndpointPacket& packet);
  bool isHasBeenCalled();
  MavlinkEndpointPacket latestPacket();

private:
  MockCallback();
  bool has_been_called_;
  MavlinkEndpointPacket latest_packet_;
};

std::shared_ptr<MockCallback> MockCallback::create()
{
  return std::make_shared<MockCallback>(MockCallback());
}

MockCallback::MockCallback() : has_been_called_(false), latest_packet_{ 0 }
{
}

void MockCallback::theCallback(std::weak_ptr<MockCallback> worker, const MavlinkEndpointPacket& packet)
{
  auto self = worker.lock();
  if (self) {
    self->has_been_called_ = true;
  }
}

void MockCallback::listeningCallback(std::weak_ptr<MockCallback> worker, const MavlinkEndpointPacket& packet)
{
  auto self = worker.lock();
  if (self) {
    self->latest_packet_ = packet;
  }
}

bool MockCallback::isHasBeenCalled()
{
  return has_been_called_;
}

MavlinkEndpointPacket MockCallback::latestPacket()
{
  return latest_packet_;
}

class MavlinkEndpointTestSetup
{
public:
  MavlinkEndpointTestSetup() : type("mock_transport")
  {
    registry.addTransportDefinition(type, g_mock_transport_def);
    mav_ep_ = MavlinkEndpoint::create(registry);
  }
  std::string type;

protected:
  ByteTransportRegistry registry;
  std::shared_ptr<MavlinkEndpoint> mav_ep_;
};

class MavlinkEndpointInitialTest : public testing::Test, public MavlinkEndpointTestSetup
{
protected:
  void SetUp() override {}
  void TearDown() override {}
};

TEST_F(MavlinkEndpointInitialTest, InitialStateShouldBeDisconnected)
{
  EXPECT_EQ(mav_ep_->getState(), MavlinkEndpointState::DISCONNECTED);
}

TEST_F(MavlinkEndpointInitialTest, InitialListenerShouldBeZero)
{
  EXPECT_EQ(mav_ep_->getNumOfListener(), 0);
  auto listeners_id = mav_ep_->getListenersID();
  EXPECT_EQ(listeners_id.empty(), true);
}

TEST_F(MavlinkEndpointInitialTest, ValidateConfigReturnsTrueForExistingType)
{
  ASSERT_NE(registry[type], nullptr);
  std::unordered_map<std::string, std::string> empty_config;
  auto parsed_config = registry[type]->parseConfig(empty_config);
  EXPECT_EQ(parsed_config.ok(), true);
}

TEST_F(MavlinkEndpointInitialTest, ValidateConfigReturnsFalseForNonExistantType)
{
  EXPECT_EQ(registry["NonExistantTransport"], nullptr);
}

TEST_F(MavlinkEndpointInitialTest, DefaultNoDataReadDelayShouldBeOneMillisecond)
{
  EXPECT_EQ(mav_ep_->getNoDataReadDelay(), std::chrono::microseconds(1000));
}

class MavlinkEndpointConnectionTest : public testing::Test, public MavlinkEndpointTestSetup
{
protected:
  void SetUp() override { connect_result_ = mav_ep_->connect(type, std::unordered_map<std::string, std::string>()); }
  void TearDown() override {}

  bool connect_result_;
};

TEST_F(MavlinkEndpointConnectionTest, ConnectShouldChangeStateToConnected)
{
  ASSERT_EQ(connect_result_, true);
  EXPECT_EQ(mav_ep_->getState(), MavlinkEndpointState::CONNECTED);
}

TEST_F(MavlinkEndpointConnectionTest, DisconnectShouldChangeStateToDisconnected)
{
  mav_ep_->disconnect();
  EXPECT_EQ(mav_ep_->getState(), MavlinkEndpointState::DISCONNECTED);
}

TEST_F(MavlinkEndpointConnectionTest, ConnectWhenConnectedReturnsFalse)
{
  bool connect_result = mav_ep_->connect(type, std::unordered_map<std::string, std::string>());
  EXPECT_EQ(connect_result, false);
}

class MavlinkEndpointCallbackAndTokenTest : public testing::Test, public MavlinkEndpointTestSetup
{
protected:
  void SetUp() override
  {
    for (size_t i = 0; i < num_of_cb_; i++) {
      v_mock_callback_.push_back(MockCallback::create());
    }
    for (size_t i = 0; i < num_of_cb_; i++) {
      auto token = mav_ep_->createListener(std::bind(&MockCallback::theCallback, v_mock_callback_[i], std::placeholders::_1));
      v_token_.push_back(std::move(token));
    }
  }
  void TearDown() override {}

  std::vector<std::shared_ptr<MockCallback>> v_mock_callback_;
  std::vector<std::unique_ptr<MavlinkEndpointToken>> v_token_;
  const size_t num_of_cb_ = 20;
};

TEST_F(MavlinkEndpointCallbackAndTokenTest, NoRegisteredCallbackShouldBeInvokedWhenDisconnected)
{
  std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // Wait for 1 s
  for (size_t i = 0; i < num_of_cb_; i++) {
    EXPECT_EQ(v_mock_callback_[i]->isHasBeenCalled(), false);
  }
}

TEST_F(MavlinkEndpointCallbackAndTokenTest, AllRegisteredCallbacksShouldBeInvokedWhenConnected)
{
  mav_ep_->connect(type, std::unordered_map<std::string, std::string>());
  std::this_thread::sleep_for(std::chrono::milliseconds(5)); // Wait for 5 ms
  for (size_t i = 0; i < num_of_cb_; i++) {
    EXPECT_EQ(v_mock_callback_[i]->isHasBeenCalled(), true);
  }
}

TEST_F(MavlinkEndpointCallbackAndTokenTest, RegisterCallbackWhenConnectedShouldWork)
{
  mav_ep_->connect(type, std::unordered_map<std::string, std::string>());
  v_mock_callback_.push_back(MockCallback::create());
  ASSERT_EQ(mav_ep_->getState(), MavlinkEndpointState::CONNECTED);
  auto token = mav_ep_->createListener(std::bind(&MockCallback::theCallback, v_mock_callback_[num_of_cb_], std::placeholders::_1));
  v_token_.push_back(std::move(token));
  EXPECT_EQ(mav_ep_->getNumOfListener(), num_of_cb_ + 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(5)); // Wait for 5 ms
  EXPECT_EQ(v_mock_callback_[num_of_cb_]->isHasBeenCalled(), true);
}

TEST_F(MavlinkEndpointCallbackAndTokenTest, UnregisterCallbackWhenDisconnectedShouldWork)
{
  ASSERT_EQ(mav_ep_->getNumOfListener(), num_of_cb_);
  auto token = std::move(v_token_.back());
  token->release();
  EXPECT_EQ(mav_ep_->getNumOfListener(), num_of_cb_ - 1);
}

TEST_F(MavlinkEndpointCallbackAndTokenTest, UnregisterCallbackWhenConnectedShouldWork)
{
  ASSERT_EQ(mav_ep_->getNumOfListener(), num_of_cb_);
  mav_ep_->connect(type, std::unordered_map<std::string, std::string>());
  auto token = std::move(v_token_.back());
  token->release();
  EXPECT_EQ(mav_ep_->getNumOfListener(), num_of_cb_ - 1);
}

TEST_F(MavlinkEndpointCallbackAndTokenTest, DeletingTokenShouldUnregisterAssociatedCallback)
{
  ASSERT_EQ(mav_ep_->getNumOfListener(), num_of_cb_);
  int token_id = v_token_.back()->getID();
  v_token_.pop_back();
  size_t current_num_of_cb = num_of_cb_ - 1;
  EXPECT_EQ(mav_ep_->getNumOfListener(), current_num_of_cb);
  for (size_t i = 0; i < current_num_of_cb; i++) {
    EXPECT_NE(v_token_[i]->getID(), token_id);
  }
}

class MavlinkEndpointTransmissionTest : public testing::Test, public MavlinkEndpointTestSetup
{
protected:
  void SetUp() override
  {
    mock_callback_ = MockCallback::create();
    mav_ep_->connect(type, std::unordered_map<std::string, std::string>());
    ASSERT_EQ(mav_ep_->getState(), MavlinkEndpointState::CONNECTED);
  }
  void TearDown() override {}

  std::shared_ptr<MockCallback> mock_callback_;
  std::unique_ptr<MavlinkEndpointToken> token_;
};

TEST_F(MavlinkEndpointTransmissionTest, IncomingHeartbeatMessageShouldBeParsedProperly)
{
  EXPECT_EQ(mock_callback_->latestPacket().msg.msgid, 0);
  EXPECT_EQ(mock_callback_->latestPacket().msg.sysid, 0);
  mock_callback_ = MockCallback::create();
  token_ = mav_ep_->createListener(std::bind(&MockCallback::listeningCallback, mock_callback_, std::placeholders::_1));
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  EXPECT_EQ(mock_callback_->latestPacket().msg.msgid, MAVLINK_MSG_ID_HEARTBEAT);
  EXPECT_EQ(mock_callback_->latestPacket().msg.sysid, 1);
}

TEST_F(MavlinkEndpointTransmissionTest, SendingHeartbeatMessageWhenDisconnectedShouldReturnNegativeOne)
{
  mav_ep_->disconnect();
  ASSERT_EQ(mav_ep_->getState(), MavlinkEndpointState::DISCONNECTED);

  mavlink_heartbeat_t heartbeat_msg = { 0 };
  mavlink_message_t msg;
  mavlink_msg_heartbeat_encode(1, 1, &msg, &heartbeat_msg);

  int write_result = mav_ep_->writeMessage(msg);
  EXPECT_EQ(write_result, -1);
}

TEST_F(MavlinkEndpointTransmissionTest, SendingHeartbeatMessageWhenConnectedShouldReturn21)
{
  mavlink_heartbeat_t heartbeat_msg = { 0 };
  mavlink_message_t msg;
  mavlink_msg_heartbeat_encode(1, 1, &msg, &heartbeat_msg);

  int write_result = mav_ep_->writeMessage(msg);
  EXPECT_EQ(write_result, 21); // 21 is the number of bytes encoded in a mavlink heartbeat message
}

// Regression test: a transport that fails every read() with a negative return
// must not drive the listening routine's byte-processing loop out of bounds
// (which previously segfaulted). The endpoint is connected with a registered
// listener so the listening routine actually runs; reaching the assertions
// (i.e. not crashing) is what verifies the guard.
class MavlinkEndpointNegativeReadTest : public testing::Test, public MavlinkEndpointTestSetup
{
protected:
  MavlinkEndpointNegativeReadTest() : MavlinkEndpointTestSetup()
  {
    registry.addTransportDefinition(negative_type, g_negative_read_transport_def);
  }

  void SetUp() override
  {
    mock_callback_ = MockCallback::create();
    token_ = mav_ep_->createListener(std::bind(&MockCallback::theCallback, mock_callback_, std::placeholders::_1));
  }
  void TearDown() override {}

  const std::string negative_type = "negative_read_transport";
  std::shared_ptr<MockCallback> mock_callback_;
  std::unique_ptr<MavlinkEndpointToken> token_;
};

TEST_F(MavlinkEndpointNegativeReadTest, NegativeReadReturnShouldNotSegfault)
{
  ASSERT_EQ(mav_ep_->connect(negative_type, std::unordered_map<std::string, std::string>()), true);
  ASSERT_EQ(mav_ep_->getState(), MavlinkEndpointState::CONNECTED);

  // Let the listening routine attempt reads (all failing) and then keep running
  // without crashing. If the guard were missing, the loop would index out of
  // bounds on -1 and the process would segfault before reaching this point.
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  // The failed reads must not have produced any packets for the listener.
  EXPECT_EQ(mock_callback_->isHasBeenCalled(), false);
  EXPECT_EQ(mav_ep_->getState(), MavlinkEndpointState::CONNECTED);

  mav_ep_->disconnect();
  EXPECT_EQ(mav_ep_->getState(), MavlinkEndpointState::DISCONNECTED);
}

// Tests for the configurable no-data read delay. The counting transport lets a
// test observe that the listening thread actually backs off instead of
// busy-spinning when read() keeps returning no data.
class MavlinkEndpointNoDataReadDelayTest : public testing::Test, public MavlinkEndpointTestSetup
{
protected:
  MavlinkEndpointNoDataReadDelayTest() : MavlinkEndpointTestSetup()
  {
    registry.addTransportDefinition(counting_type, g_counting_negative_read_transport_def);
  }

  void SetUp() override
  {
    mock_callback_ = MockCallback::create();
    token_ = mav_ep_->createListener(std::bind(&MockCallback::theCallback, mock_callback_, std::placeholders::_1));
    CountingNegativeReadByteTransport::resetReadCount();
  }

  void TearDown() override { mav_ep_->disconnect(); }

  const std::string counting_type = "counting_negative_read_transport";
  std::shared_ptr<MockCallback> mock_callback_;
  std::unique_ptr<MavlinkEndpointToken> token_;
};

TEST_F(MavlinkEndpointNoDataReadDelayTest, SetNoDataReadDelayShouldRoundTrip)
{
  mav_ep_->setNoDataReadDelay(std::chrono::microseconds(12345));
  EXPECT_EQ(mav_ep_->getNoDataReadDelay(), std::chrono::microseconds(12345));
}

TEST_F(MavlinkEndpointNoDataReadDelayTest, ZeroNoDataReadDelayShouldBeAcceptedAsNoDelay)
{
  mav_ep_->setNoDataReadDelay(std::chrono::microseconds(0));
  EXPECT_EQ(mav_ep_->getNoDataReadDelay(), std::chrono::microseconds(0));
}

TEST_F(MavlinkEndpointNoDataReadDelayTest, NegativeNoDataReadDelayShouldClampToZero)
{
  mav_ep_->setNoDataReadDelay(std::chrono::microseconds(-500));
  EXPECT_EQ(mav_ep_->getNoDataReadDelay(), std::chrono::microseconds(0));
}

TEST_F(MavlinkEndpointNoDataReadDelayTest, MillisecondsShouldConvertToMicroseconds)
{
  mav_ep_->setNoDataReadDelay(std::chrono::milliseconds(20));
  EXPECT_EQ(mav_ep_->getNoDataReadDelay(), std::chrono::microseconds(20000));
}

TEST_F(MavlinkEndpointNoDataReadDelayTest, NoDataReadDelayShouldThrottleListeningThread)
{
  // With a 20 ms back-off per failed read, a 100 ms window allows only a handful
  // of reads. A busy-spinning loop would perform orders of magnitude more.
  mav_ep_->setNoDataReadDelay(std::chrono::milliseconds(20));
  ASSERT_EQ(mav_ep_->connect(counting_type, std::unordered_map<std::string, std::string>()), true);
  ASSERT_EQ(mav_ep_->getState(), MavlinkEndpointState::CONNECTED);
  CountingNegativeReadByteTransport::resetReadCount();

  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const int read_count = CountingNegativeReadByteTransport::readCount();
  EXPECT_GT(read_count, 0) << "The listening thread should still attempt reads.";
  EXPECT_LT(read_count, 50) << "The no-data read delay should throttle the listening thread; "
                               "a much larger count means it is busy-spinning.";
  EXPECT_EQ(mav_ep_->getNoDataReadDelay(), std::chrono::microseconds(20000));
}

// Regression tests for listener removal. A listener callback runs on the
// endpoint's listening thread, while removeListener() (and therefore
// MavlinkEndpointToken destruction/release()) runs on the caller's thread. If
// removal only erases the registry entry, a callback that was already copied or
// is in flight keeps running after the token is gone, and everything the
// callback captured (for example an agent's report) may already be destroyed:
// the use-after-free that crashes mavlink_hub on shutdown while presence
// monitor agents are receiving traffic. These tests pin down the post-removal
// invariant that removeListener() only returns once no callback for that
// listener is running or can start.
class MavlinkEndpointListenerRemovalTest : public testing::Test, public MavlinkEndpointTestSetup
{
};

// Polls @p flag until it becomes true or @p timeout elapses. Used as a bounded
// wait for the cross-thread events in these tests without pulling a mutex or a
// condition variable into the test itself.
static bool waitForFlag(const std::atomic<bool>& flag, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (flag.load(std::memory_order_acquire)) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return flag.load(std::memory_order_acquire);
}

TEST_F(MavlinkEndpointListenerRemovalTest, RemovingListenerShouldWaitForInFlightCallback)
{
  std::atomic<bool> callback_started{ false };
  std::atomic<bool> callback_finished{ false };
  std::promise<void> allow_callback_to_finish;
  std::shared_future<void> allow = allow_callback_to_finish.get_future().share();

  auto token = mav_ep_->createListener([&](const MavlinkEndpointPacket&) {
    callback_started.store(true, std::memory_order_release);
    // Block until the test decides the callback may return. While the callback
    // is blocked here it is unambiguously in flight.
    allow.wait();
    callback_finished.store(true, std::memory_order_release);
  });
  ASSERT_TRUE(mav_ep_->connect(type, std::unordered_map<std::string, std::string>()));
  ASSERT_TRUE(waitForFlag(callback_started, std::chrono::seconds(5)))
      << "The listening thread never invoked the listener callback.";

  std::atomic<bool> remove_returned{ false };
  std::atomic<bool> callback_was_finished_when_remove_returned{ false };
  std::thread remover([&] {
    token->release();
    callback_was_finished_when_remove_returned.store(callback_finished.load(std::memory_order_acquire),
                                                     std::memory_order_release);
    remove_returned.store(true, std::memory_order_release);
  });

  // Give the remover a generous window to (incorrectly) return while the
  // callback is still blocked. On a correct implementation the remover is still
  // waiting here, so this wait simply times out.
  const bool removal_returned_while_callback_running = waitForFlag(remove_returned, std::chrono::seconds(1));
  allow_callback_to_finish.set_value();
  remover.join();

  EXPECT_FALSE(removal_returned_while_callback_running)
      << "removeListener()/release() returned while the listener callback was still running.";
  EXPECT_TRUE(callback_finished.load());
  EXPECT_TRUE(remove_returned.load());
  EXPECT_TRUE(callback_was_finished_when_remove_returned.load())
      << "The callback had not finished when removeListener()/release() returned.";
  EXPECT_EQ(mav_ep_->getNumOfListener(), 0u);
}

TEST_F(MavlinkEndpointListenerRemovalTest, RemovingOwnListenerFromItsCallbackShouldNotDeadlock)
{
  std::atomic<bool> callback_returned{ false };
  std::atomic<int> invocation_count{ 0 };
  std::unique_ptr<MavlinkEndpointToken> token;

  token = mav_ep_->createListener([&](const MavlinkEndpointPacket&) {
    if (invocation_count.fetch_add(1) == 0) {
      // Self-removal: the callback releases the very listener it is running on.
      // Waiting for the callback to become quiescent here would wait for this
      // thread, so removal must return without waiting.
      token->release();
    }
    callback_returned.store(true, std::memory_order_release);
  });
  ASSERT_TRUE(mav_ep_->connect(type, std::unordered_map<std::string, std::string>()));

  if (!waitForFlag(callback_returned, std::chrono::seconds(5))) {
    // If self-removal deadlocked, the callback never returns and endpoint
    // teardown (which joins the listening thread) would hang forever. Fail fast
    // instead of wedging the test run.
    ADD_FAILURE() << "The listener callback did not return: self-removal deadlocked.";
    std::_Exit(EXIT_FAILURE);
  }
  EXPECT_EQ(mav_ep_->getNumOfListener(), 0u);
}

TEST_F(MavlinkEndpointListenerRemovalTest, NoCallbackShouldRunAfterRemovalReturns)
{
  std::atomic<bool> invoked{ false };
  std::atomic<int> invocation_count{ 0 };

  auto token = mav_ep_->createListener([&](const MavlinkEndpointPacket&) {
    invocation_count.fetch_add(1);
    invoked.store(true, std::memory_order_release);
  });
  ASSERT_TRUE(mav_ep_->connect(type, std::unordered_map<std::string, std::string>()));
  ASSERT_TRUE(waitForFlag(invoked, std::chrono::seconds(5)))
      << "The listening thread never invoked the listener callback.";

  token->release();
  const int count_at_removal = invocation_count.load();

  // Traffic keeps flowing on the mock transport, but the listener is gone: no
  // further callback may be invoked after removal returned.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(invocation_count.load(), count_at_removal);
  EXPECT_EQ(mav_ep_->getNumOfListener(), 0u);
}

TEST_F(MavlinkEndpointListenerRemovalTest, RepeatedReleaseShouldBeIdempotent)
{
  auto token = mav_ep_->createListener([](const MavlinkEndpointPacket&) {});
  ASSERT_EQ(mav_ep_->getNumOfListener(), 1u);

  token->release();
  EXPECT_EQ(mav_ep_->getNumOfListener(), 0u);
  // A second release (and the final token destruction) must not misbehave.
  token->release();
  EXPECT_EQ(mav_ep_->getNumOfListener(), 0u);
}

TEST_F(MavlinkEndpointListenerRemovalTest, ConcurrentRemovalOfDistinctListenersShouldNotDeadlock)
{
  constexpr size_t num_of_listeners = 8;
  std::atomic<int> invocation_count{ 0 };
  std::vector<std::unique_ptr<MavlinkEndpointToken>> tokens;
  for (size_t i = 0; i < num_of_listeners; i++) {
    tokens.push_back(mav_ep_->createListener([&](const MavlinkEndpointPacket&) { invocation_count.fetch_add(1); }));
  }
  ASSERT_EQ(mav_ep_->getNumOfListener(), num_of_listeners);
  ASSERT_TRUE(mav_ep_->connect(type, std::unordered_map<std::string, std::string>()));

  std::vector<std::thread> removers;
  removers.reserve(tokens.size());
  for (auto& token : tokens) {
    removers.emplace_back([&token] { token->release(); });
  }
  for (auto& remover : removers) {
    remover.join();
  }

  EXPECT_EQ(mav_ep_->getNumOfListener(), 0u);
  EXPECT_GE(invocation_count.load(), 0);
}

TEST_F(MavlinkEndpointListenerRemovalTest, DestroyingEndpointWithActiveListenerShouldNotDeadlock)
{
  std::atomic<int> invocation_count{ 0 };
  auto token = mav_ep_->createListener([&](const MavlinkEndpointPacket&) { invocation_count.fetch_add(1); });
  ASSERT_TRUE(mav_ep_->connect(type, std::unordered_map<std::string, std::string>()));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (invocation_count.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_GT(invocation_count.load(), 0) << "The listening thread never invoked the listener callback.";

  // Destroying the endpoint stops and joins the listening thread; it must not
  // deadlock even with an active listener. The token may outlive the endpoint:
  // releasing it later is a safe no-op.
  mav_ep_.reset();
  token->release();
  EXPECT_GT(invocation_count.load(), 0);
}

int main(int argc, char* argv[])
{
  testing::InitGoogleTest(&argc, argv);
  int test_result = RUN_ALL_TESTS();
  return test_result;
}