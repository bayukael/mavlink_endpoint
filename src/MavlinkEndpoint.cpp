#include "mavlink_endpoint/MavlinkEndpoint.h"

#include <algorithm>
#include <atomic>
#include <byte_transport/Transport.h>
#include <chrono>
#include <condition_variable>
#include <mavlink_endpoint/MavlinkEndpointPacket.h>
#include <mavlink_endpoint/MavlinkEndpointState.h>
#include <mavlink_endpoint/MavlinkEndpointToken.h>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <unordered_map>

namespace pendarlab::lib::comm
{
  using ByteTransport = byte_transport::Transport;
  using RegistryUserAccess = byte_transport::RegistryUserAccess;

  struct TripleLock {
    std::unique_lock<std::mutex> lk1_;
    std::unique_lock<std::mutex> lk2_;
    std::unique_lock<std::mutex> lk3_;

    TripleLock(std::mutex& m1, std::mutex& m2, std::mutex& m3);
    void lock();
    void unlock();
  };

  /// Per-listener state shared between the listening thread and removeListener().
  ///
  /// The listening thread takes a snapshot of the registry (shared_ptr copies of
  /// these records) under registry_mtx and only invokes the callback while the
  /// record is not removed, counting the call as active for its duration.
  /// removeListener() erases the record from the registry, marks it removed and
  /// waits until no call is active, so that after it returns no callback for the
  /// listener is running or can start. The shared_ptr snapshot is what keeps the
  /// record itself alive until the listening thread drops it.
  struct ListenerRecord {
    std::function<void(const MavlinkEndpointPacket&)> callback;
    std::mutex mtx;
    std::condition_variable cv;
    bool removed = false;
    int active = 0;
  };

  /// Record whose callback is currently running on this thread, if any. Used to
  /// avoid waiting for itself when a callback removes its own listener. Internal
  /// linkage: this is an implementation detail of this translation unit.
  static thread_local const ListenerRecord* tls_current_listener = nullptr;

  /// Runs a listener callback under the "active call" accounting of @p record.
  ///
  /// Does nothing if the listener has already been removed. If it runs, the call
  /// is counted as active until the callback returns, even if it throws: the
  /// guard's destructor restores the thread-local marker and decrements active.
  class ListenerCallGuard
  {
  public:
    explicit ListenerCallGuard(const std::shared_ptr<ListenerRecord>& record) :
        record_(record),
        previous_(tls_current_listener)
    {
      std::lock_guard lock(record_->mtx);
      if (record_->removed) {
        return;
      }
      ++record_->active;
      tls_current_listener = record_.get();
      started_ = true;
    }

    ~ListenerCallGuard()
    {
      if (!started_) {
        return;
      }
      tls_current_listener = previous_;
      std::lock_guard lock(record_->mtx);
      --record_->active;
      if (record_->active == 0) {
        record_->cv.notify_all();
      }
    }

    ListenerCallGuard(const ListenerCallGuard&) = delete;
    ListenerCallGuard& operator=(const ListenerCallGuard&) = delete;

    bool started() const { return started_; }

  private:
    std::shared_ptr<ListenerRecord> record_;
    const ListenerRecord* previous_;
    bool started_ = false;
  };

  TripleLock::TripleLock(std::mutex& m1, std::mutex& m2, std::mutex& m3) :
      lk1_(m1, std::defer_lock), lk2_(m2, std::defer_lock), lk3_(m3, std::defer_lock)
  {
    std::lock(lk1_, lk2_, lk3_);
  }

  void TripleLock::lock()
  {
    std::lock(lk1_, lk2_, lk3_);
  }

  void TripleLock::unlock()
  {
    lk1_.unlock();
    lk2_.unlock();
    lk3_.unlock();
  }

  struct MavlinkEndpoint::MavlinkEndpointImpl {
    MavlinkEndpointImpl(const RegistryUserAccess& reg);
    MavlinkEndpointImpl(MavlinkEndpointImpl&&) = default;
    MavlinkEndpointImpl& operator=(MavlinkEndpointImpl&&) = default;
    ~MavlinkEndpointImpl();

    void waitForConnectionAndListener();
    void listeningRoutine();
    std::optional<MavlinkEndpointPacket> processMavlinkMsgByte(uint8_t c);
    void setState(const MavlinkEndpointState& s);
    bool keepRunning();

    const RegistryUserAccess& registry;
    std::mutex running_mtx;
    bool keep_running;
    std::condition_variable_any listening_thread_cv;
    std::mutex registry_mtx;
    std::unordered_map<int, std::shared_ptr<ListenerRecord>> listener_cb_registry;
    std::mutex connection_mtx;
    std::shared_ptr<ByteTransport> byte_transport;
    mavlink_message_t msg_buffer;
    mavlink_status_t stat_buffer;
    // How long the listening thread waits when a transport read yields no data
    // (bytes_read <= 0). Stored as the microsecond rep so it can be read and
    // written from different threads without a lock. 0 means no delay.
    std::atomic<std::chrono::microseconds::rep> no_data_read_delay{ std::chrono::microseconds(1000).count() };
    std::mutex state_mtx;
    MavlinkEndpointState state;
    std::thread listening_thread;
  };

  MavlinkEndpoint::MavlinkEndpointImpl::MavlinkEndpointImpl(const RegistryUserAccess& reg) :
      registry(reg),
      keep_running(true),
      listening_thread(&MavlinkEndpointImpl::listeningRoutine, this),
      state(MavlinkEndpointState::DISCONNECTED),
      msg_buffer{ 0 },
      stat_buffer{ 0 }
  {
  }

  MavlinkEndpoint::MavlinkEndpointImpl::~MavlinkEndpointImpl()
  {
    {
      std::unique_lock lock(running_mtx);
      keep_running = false;
    }
    listening_thread_cv.notify_one();
    if (listening_thread.joinable()) {
      listening_thread.join();
    }
  }

  void MavlinkEndpoint::MavlinkEndpointImpl::waitForConnectionAndListener()
  {
    TripleLock lock(registry_mtx, connection_mtx, running_mtx);
    listening_thread_cv.wait(lock, [&] { return (!keep_running || (!listener_cb_registry.empty() && byte_transport != nullptr)); });
  }

  void MavlinkEndpoint::MavlinkEndpointImpl::listeningRoutine()
  {
    while (keepRunning()) {
      waitForConnectionAndListener();

      while (true) {
        std::shared_ptr<ByteTransport> transport;
        std::unordered_map<int, std::shared_ptr<ListenerRecord>> cb_registry;
        {
          std::lock_guard lock(connection_mtx);
          transport = byte_transport;
        }
        {
          std::lock_guard lock(registry_mtx);
          cb_registry = listener_cb_registry;
        }
        if (!keepRunning() || !transport || cb_registry.empty()) { // If transport does not exist or registry is empty
          break;
        }

        const size_t buf_size = 300; // A Mavlink message might contain maximum 280 bytes. We put 300 because this is SPARTAAA.
        uint8_t buf[buf_size];
        int bytes_read = transport->read(buf, buf_size);

        // If read() failed (negative return) it would become a huge value when
        // implicitly converted to size_t, driving the loop out of bounds. Only
        // process bytes when at least one was actually read.
        if (bytes_read <= 0) {
          // Nothing to process: either the transport has no data available (0)
          // or the read failed (< 0). Back off instead of busy-spinning so an
          // idle link does not burn a CPU core. A negative delay is clamped to
          // zero by the setter, so this is never a negative (wrapped) sleep.
          std::this_thread::sleep_for(std::chrono::microseconds{ no_data_read_delay.load() });
          continue;
        }

        for (size_t i = 0; i < static_cast<size_t>(bytes_read); i++) {
          auto process_result = processMavlinkMsgByte(buf[i]);
          if (process_result.has_value()) {
            for (auto& [id, record] : cb_registry) { // Call all callbacks
              ListenerCallGuard call(record);
              if (call.started()) {
                record->callback(process_result.value());
              }
            }
          }
        }
      }
    }
  }

  std::optional<MavlinkEndpointPacket> MavlinkEndpoint::MavlinkEndpointImpl::processMavlinkMsgByte(uint8_t c)
  {
    mavlink_message_t msg;
    mavlink_status_t status;

    uint8_t mavlink_message_received = mavlink_frame_char_buffer(&msg_buffer, &stat_buffer, c, &msg, &status);
    if (mavlink_message_received == MAVLINK_FRAMING_BAD_CRC || mavlink_message_received == MAVLINK_FRAMING_BAD_SIGNATURE) {
      _mav_parse_error(&stat_buffer);
      stat_buffer.msg_received = MAVLINK_FRAMING_INCOMPLETE;
      stat_buffer.parse_state = MAVLINK_PARSE_STATE_IDLE;
      if (c == MAVLINK_STX) {
        stat_buffer.parse_state = MAVLINK_PARSE_STATE_GOT_STX;
        msg_buffer.len = 0;
        mavlink_start_checksum(&msg_buffer);
      }
      mavlink_message_received = 0;
    }

    if (mavlink_message_received == 1) {
      MavlinkEndpointPacket result;
      result.msg = msg;
      result.status = status;
      return result;
    }
    return std::nullopt;
  }

  void MavlinkEndpoint::MavlinkEndpointImpl::setState(const MavlinkEndpointState& s)
  {
    std::lock_guard lock(state_mtx);
    state = s;
  }

  bool MavlinkEndpoint::MavlinkEndpointImpl::keepRunning()
  {
    std::lock_guard lock(running_mtx);
    return keep_running;
  }

  std::shared_ptr<MavlinkEndpoint> MavlinkEndpoint::create(const RegistryUserAccess& reg)
  {
    return std::make_shared<MavlinkEndpoint>(MavlinkEndpoint(reg));
  }

  MavlinkEndpoint::MavlinkEndpoint(MavlinkEndpoint&&) noexcept = default;
  MavlinkEndpoint& MavlinkEndpoint::operator=(MavlinkEndpoint&&) noexcept = default;
  MavlinkEndpoint::~MavlinkEndpoint() = default;

  MavlinkEndpoint::MavlinkEndpoint(const RegistryUserAccess& reg) : d(std::make_unique<MavlinkEndpointImpl>(reg))
  {
  }

  std::unique_ptr<MavlinkEndpointToken> MavlinkEndpoint::createListener(std::function<void(const MavlinkEndpointPacket&)> listener_cb)
  {
    auto token = MavlinkEndpointToken::create(shared_from_this());
    auto record = std::make_shared<ListenerRecord>();
    record->callback = std::move(listener_cb);
    {
      std::lock_guard lock(d->registry_mtx);
      d->listener_cb_registry[token->getID()] = std::move(record);
    }
    d->listening_thread_cv.notify_one();
    return token;
  }

  int MavlinkEndpoint::writeMessage(const mavlink_message_t& msg)
  {
    uint8_t write_buffer[300]; // A Mavlink message might contain maximum 280 bytes. We put 300 because this is SPARTAAA.
    unsigned int len = mavlink_msg_to_send_buffer(write_buffer, &msg);
    std::shared_ptr<ByteTransport> transport;
    {
      std::lock_guard lock(d->connection_mtx);
      transport = d->byte_transport;
    }
    if (!transport) {
      return -1;
    }
    int bytes_written = transport->write(write_buffer, len);
    return bytes_written;
  }

  bool MavlinkEndpoint::connect(const std::string& type, const std::unordered_map<std::string, std::string>& cfg)
  {
    if (getState() != MavlinkEndpointState::DISCONNECTED) { // Connection process happens only if it is disconnected
      return false;
    }
    d->setState(MavlinkEndpointState::CONNECTING);

    auto transport_def = d->registry[type];
    if(!transport_def){
      d->setState(MavlinkEndpointState::DISCONNECTED);
      return false;
    }

    auto parse_result = transport_def->parseConfig(cfg);
    if(!parse_result.ok()){
      d->setState(MavlinkEndpointState::DISCONNECTED);
      return false;
    }

    auto transport = transport_def->create(*parse_result.config);
    if(!transport){
      d->setState(MavlinkEndpointState::DISCONNECTED);
      return false;
    }

    {
      std::lock_guard lock(d->connection_mtx);
      d->byte_transport = std::move(transport);
    }
    d->setState(MavlinkEndpointState::CONNECTED);
    d->listening_thread_cv.notify_one();

    return true;
  }

  bool MavlinkEndpoint::disconnect()
  {
    auto state = getState();
    switch (state) {
      case MavlinkEndpointState::CONNECTING: return false;

      case MavlinkEndpointState::CONNECTED:
        d->setState(MavlinkEndpointState::DISCONNECTING);
        {
          std::lock_guard lock(d->connection_mtx);
          d->byte_transport = nullptr;
        }
        d->setState(MavlinkEndpointState::DISCONNECTED);

      default: break;
    }
    return true;
  }

  std::vector<unsigned int> MavlinkEndpoint::getListenersID()
  {
    std::vector<unsigned int> listenerID_list;
    std::lock_guard lock(d->registry_mtx);
    for (auto& [id, record] : d->listener_cb_registry) {
      listenerID_list.push_back(id);
    }
    return listenerID_list;
  }

  size_t MavlinkEndpoint::getNumOfListener()
  {
    size_t num_of_listener;
    {
      std::lock_guard lock(d->registry_mtx);
      num_of_listener = d->listener_cb_registry.size();
    }
    return num_of_listener;
  }

  MavlinkEndpointState MavlinkEndpoint::getState()
  {
    std::lock_guard lock(d->state_mtx);
    return d->state;
  }

  void MavlinkEndpoint::setNoDataReadDelay(std::chrono::microseconds delay)
  {
    // A negative delay is meaningless and would wrap into a huge sleep if
    // applied as-is. Clamp to zero, which means "no delay" (explicit busy-spin).
    auto clamped = std::max(delay, std::chrono::microseconds::zero());
    d->no_data_read_delay.store(clamped.count());
  }

  std::chrono::microseconds MavlinkEndpoint::getNoDataReadDelay() const
  {
    return std::chrono::microseconds{ d->no_data_read_delay.load() };
  }

  bool MavlinkEndpoint::removeListener(const int& token_id)
  {
    std::shared_ptr<ListenerRecord> record;
    {
      std::lock_guard lock(d->registry_mtx);
      auto it = d->listener_cb_registry.find(token_id);
      if (it == d->listener_cb_registry.end()) {
        return false;
      }
      record = std::move(it->second);
      d->listener_cb_registry.erase(it);
    }

    // The listener is out of the registry, so no new call can start from a
    // future registry snapshot. A snapshot taken before the erase may still
    // hold the record, but the removed flag below (checked under the record
    // mutex) prevents it from starting the callback. Wait for calls that are
    // already running so the caller may safely destroy everything the callback
    // captured as soon as this returns.
    std::unique_lock lock(record->mtx);
    record->removed = true;
    if (tls_current_listener == record.get()) {
      // A callback removed its own listener. It cannot wait for itself, and no
      // other call can be active concurrently (callbacks run on the single
      // listening thread), so returning now is safe. The current call is still
      // running; once it returns, the record reports active == 0 and is freed
      // with the snapshot that holds it.
      return true;
    }
    record->cv.wait(lock, [&record] { return record->active == 0; });
    return true;
  }

} // namespace pendarlab::lib::comm