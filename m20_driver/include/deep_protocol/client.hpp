// The connection to the robot's protocol server: one I/O thread that connects (and reconnects),
// sends the heartbeat, cuts the status reports out of the stream and answers the calls.
//
// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
//
// The robot pushes its status reports to the client that sends the heartbeat (at least 1 Hz;
// after 2 s without one it stops). The link counts as up while reports arrive: no report for
// `link_timeout` drops the connection and the thread connects again.
#ifndef DEEP_PROTOCOL__CLIENT_HPP_
#define DEEP_PROTOCOL__CLIENT_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "deep_protocol/frame.hpp"
#include "deep_protocol/messages.hpp"
#include "deep_protocol/state.hpp"
#include "deep_protocol/transport.hpp"

namespace deep_protocol
{

struct ClientConfig
{
  TransportConfig transport;
  Dialect dialect{Dialect::kV1};  // the protocol's codes (messages.hpp)
  double heartbeat_period{0.5};   // s (the robot needs 1 Hz or more)
  double link_timeout{1.0};       // s without a status report: link lost
  double reconnect_period{1.0};   // s between connection attempts
};

struct CallResult
{
  bool ok{false};
  int error_code{-1};   // the robot's ErrorCode; -1 no answer
  std::string message;  // why not ok, or the robot's text
};

class Client
{
public:
  using Clock = std::chrono::steady_clock;

  // Called on the I/O thread: keep them short.
  struct Callbacks
  {
    std::function<void(Report, const RobotState &)> on_report;
    // Link up (true) or down (false), with the reason; also once for the first failed attempt.
    std::function<void(bool, const std::string &)> on_link;
  };

  explicit Client(ClientConfig config, Callbacks callbacks = {});
  ~Client();
  Client(const Client &) = delete;
  Client & operator=(const Client &) = delete;

  void start();
  // Sends what is queued (a last zero velocity), closes and joins the thread.
  void stop();

  // Status reports are arriving.
  bool linked() const {return linked_;}
  RobotState state() const;
  std::string stream_description() const;

  // Queues a request without waiting for its answer; false when the link is down.
  bool send(const Request & request);
  // Sends a request and waits for the robot's call status response. A request that gets no
  // response (expects_response false, every request of the M20) is only sent: ok when queued.
  CallResult call(const Request & request, double timeout);

  const Protocol & protocol() const {return protocol_;}

  uint64_t messages_received() const {return messages_received_;}
  uint64_t reconnects() const {return reconnects_;}

private:
  struct Pending
  {
    uint32_t type{0};
    uint32_t command{0};
    bool done{false};
    CallResult result;
  };

  void run();
  bool connect_once(std::string & error);
  void drop(const std::string & reason);
  uint16_t enqueue(const Request & request);
  bool flush(std::string & error);
  void handle_body(const std::string & body);
  void wake();
  void fail_pending(const std::string & reason);
  void set_link(bool up, const std::string & reason);

  ClientConfig config_;
  const Protocol & protocol_;
  Callbacks callbacks_;

  std::thread thread_;
  std::atomic<bool> running_{false};
  int wake_pipe_[2]{-1, -1};

  std::unique_ptr<Stream> stream_;  // I/O thread only
  FrameParser parser_;
  MessageAssembler assembler_;
  Clock::time_point last_report_{};
  Clock::time_point last_heartbeat_{};

  mutable std::mutex mutex_;  // guards everything below
  std::condition_variable pending_cv_;
  RobotState state_;
  std::deque<std::vector<uint8_t>> outgoing_;
  std::map<uint16_t, Pending> pending_;
  uint16_t next_id_{0};
  bool connected_{false};  // the socket is up (linked_ needs reports as well)
  std::string description_;
  bool reported_failure_{false};

  std::atomic<bool> linked_{false};
  std::atomic<uint64_t> messages_received_{0};
  std::atomic<uint64_t> reconnects_{0};
};

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__CLIENT_HPP_
