#pragma once
#include "mavlink_endpoint/MavlinkEndpointPacket.h"
#include "mavlink_endpoint/MavlinkEndpointState.h"
#include "mavlink_endpoint/MavlinkEndpointToken.h"

#include <byte_transport/RegistryUserAccess.h>
#include <chrono>
#include <functional>
#include <mavlink/common/mavlink.h>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace pendarlab::lib::comm
{
  /**
   * @brief A MAVLink endpoint that talks to the outside world over a byte transport.
   *
   * The endpoint decodes incoming bytes into MAVLink messages on a background
   * listening thread and forwards each parsed message to every registered listener
   * callback. Outgoing messages are serialized and written through the underlying
   * byte transport.
   *
   * An endpoint is created via create() and is always owned by a shared_ptr.
   * It starts DISCONNECTED with no listeners. Use connect() to attach a transport
   * and createListener() to receive parsed messages.
   *
   * @note Methods are thread-safe; listeners are invoked on the internal listening
   *       thread, not on the caller's thread.
   */
  class MavlinkEndpoint : public std::enable_shared_from_this<MavlinkEndpoint>
  {
  public:
    /// Result of a configuration validation: overall success flag and human-readable messages.
    struct ValidationResult {
      bool ok;
      std::vector<std::string> msg;
    };

    /**
     * @brief Create a new endpoint.
     *
     * Returns an endpoint in the DISCONNECTED state with no listeners. Always
     * instantiate through this factory so the endpoint is owned by a shared_ptr
     * (required by its internal listener/state machinery).
     *
     * @param reg Registry giving read-only access to the registered transport
     *            definitions that connect() may use.
     * @return The newly created endpoint.
     */
    static std::shared_ptr<MavlinkEndpoint> create(const byte_transport::RegistryUserAccess& reg); // To always create MavlinkEndpoint with make_shared

    MavlinkEndpoint(MavlinkEndpoint&&) noexcept;            // Declare move constructor which will be defined as default
    MavlinkEndpoint& operator=(MavlinkEndpoint&&) noexcept; // Declare move assignment which will be defined as default
    ~MavlinkEndpoint();

    /**
     * @brief Register a listener callback for incoming MAVLink messages.
     *
     * The callback is invoked on the internal listening thread for every MAVLink
     * message successfully parsed from the connected transport. It remains
     * registered until the returned token is destroyed or its release() is called.
     *
     * Removal is quiescent: once the token is destroyed or release() returns, no
     * call to this callback is running or can start. destroy/release may therefore
     * block until an in-flight callback returns. This lets the caller destroy
     * state the callback references immediately after removal.
     *
     * A callback may release its own token (self-removal) from inside the
     * callback. That is supported without deadlock: removal returns immediately
     * instead of waiting for the call that is executing it, so the current call
     * finishes after release() has returned. As a consequence, a callback that
     * removes itself must not destroy or reuse state that the same call still
     * accesses after release() returns; the "no callback running after removal"
     * guarantee then only applies to calls from other threads.
     *
     * @param listener_cb Callback invoked with each parsed packet. It must remain
     *                    valid until removal has completed (see above).
     * @return A token identifying the registration; destroying it (or calling its
     *         release()) unregisters the callback.
     */
    std::unique_ptr<MavlinkEndpointToken> createListener(std::function<void(const MavlinkEndpointPacket&)> listener_cb);
    /**
     * @brief Serialize and write a MAVLink message through the connected transport.
     *
     * @param msg The message to send.
     * @return The number of bytes written on success, or -1 if the endpoint is not
     *         connected (no transport is attached).
     */
    int writeMessage(const mavlink_message_t& msg);
    /**
     * @brief Establish a connection using a registered transport type.
     *
     * Looks up @p type in the registry, parses @p cfg, creates the transport, and
     * transitions the endpoint to CONNECTED. The connection attempt only proceeds if
     * the endpoint is currently DISCONNECTED.
     *
     * @param type Registration key of the transport definition to use.
     * @param cfg  Transport-specific configuration, validated by the transport's
     *             parseConfig().
     * @return true if the connection was established, false if the endpoint was not
     *         DISCONNECTED, the type is unregistered, or configuration/creation failed
     *         (the endpoint is left DISCONNECTED in those cases).
     */
    bool connect(const std::string& type, const std::unordered_map<std::string, std::string>& cfg);
    /**
     * @brief Tear down the current connection.
     *
     * Detaches the transport and returns the endpoint to DISCONNECTED. No-op
     * (returns true) when already DISCONNECTED or DISCONNECTING.
     *
     * @return true on success, or false if the endpoint is currently CONNECTING.
     */
    bool disconnect();
    /// IDs of all currently registered listeners.
    std::vector<unsigned int> getListenersID();
    /// Number of currently registered listeners.
    size_t getNumOfListener();
    /// Current state of the endpoint.
    MavlinkEndpointState getState();
    /**
     * @brief Set how long the listening thread waits after a read returns no data.
     *
     * When the underlying transport's read() returns 0 (no data available) or a
     * negative value (read failure), the listening thread sleeps for this delay
     * before attempting the next read, instead of busy-spinning. The delay is
     * applied only on that no-data/failed-read path; a successful read
     * (bytes_read > 0) is processed immediately without any extra wait.
     *
     * The value is in microseconds. The default is 1000 microseconds
     * (1 millisecond).
     *
     * @note 0 microseconds is valid and means "no delay" (explicit busy-spin).
     * @note A negative delay is invalid input and is clamped to 0 microseconds.
     * @note The parameter is a std::chrono::microseconds, so coarser durations
     *       (std::chrono::milliseconds, std::chrono::seconds) convert implicitly
     *       and losslessly. A finer duration (e.g. std::chrono::nanoseconds)
     *       does not convert implicitly because that would narrow; pass
     *       std::chrono::ceil<std::chrono::microseconds>(...), or another
     *       explicit conversion, to opt in.
     * @note A large delay also delays teardown: the listening thread only
     *       notices that it should stop after the current sleep finishes, so
     *       destroying or disconnecting the endpoint may block for up to the
     *       configured delay. The 1 ms default keeps that overhead negligible.
     *
     * @param delay The delay to apply, in microseconds.
     */
    void setNoDataReadDelay(std::chrono::microseconds delay);
    /**
     * @brief Get how long the listening thread waits after a read returns no data.
     *
     * See setNoDataReadDelay() for the semantics.
     *
     * @return The current no-data read delay, in microseconds.
     */
    std::chrono::microseconds getNoDataReadDelay() const;

  private:
    MavlinkEndpoint(const byte_transport::RegistryUserAccess&); // Hide this to ensure the instantiation of MavlinkEndpoint is done through MavlinkEndpoint::create()
    friend class MavlinkEndpointToken;
    bool removeListener(const int& token_id);
    struct MavlinkEndpointImpl;
    std::unique_ptr<MavlinkEndpointImpl> d;
  };
} // namespace pendarlab::lib::comm