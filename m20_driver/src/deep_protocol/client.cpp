// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include "deep_protocol/client.hpp"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <utility>

namespace deep_protocol
{

namespace
{

double seconds_since(Client::Clock::time_point then, Client::Clock::time_point now)
{
  return std::chrono::duration<double>(now - then).count();
}

std::string format_seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", value);
  return text;
}

}  // namespace

Client::Client(ClientConfig config, Callbacks callbacks)
: config_(std::move(config)), protocol_(deep_protocol::protocol(config_.dialect)),
  callbacks_(std::move(callbacks))
{
}

Client::~Client()
{
  stop();
}

void Client::start()
{
  if (running_) {
    return;
  }
  // A write to a socket the robot closed must not kill the process (TLS writes use write()).
  std::signal(SIGPIPE, SIG_IGN);
  if (pipe2(wake_pipe_, O_NONBLOCK | O_CLOEXEC) != 0) {
    wake_pipe_[0] = wake_pipe_[1] = -1;
  }
  running_ = true;
  thread_ = std::thread([this] {run();});
}

void Client::stop()
{
  if (!running_.exchange(false)) {
    return;
  }
  wake();
  if (thread_.joinable()) {
    thread_.join();
  }
  for (int & fd : wake_pipe_) {
    if (fd >= 0) {
      close(fd);
      fd = -1;
    }
  }
}

RobotState Client::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Client::stream_description() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return description_;
}

bool Client::send(const Request & request)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!linked_ || !connected_) {
      return false;
    }
    enqueue(request);
  }
  wake();
  return true;
}

CallResult Client::call(const Request & request, double timeout)
{
  if (!request.expects_response) {
    return send(request) ? CallResult{true, 0, "sent (the robot does not answer this request)"} :
           CallResult{false, -1, "no link to the robot"};
  }
  std::unique_lock<std::mutex> lock(mutex_);
  if (!linked_ || !connected_) {
    return {false, -1, "no link to the robot"};
  }
  const uint16_t id = enqueue(request);
  Pending & entry = pending_[id];
  entry = Pending{};
  entry.type = request.type;
  entry.command = request.command;
  lock.unlock();
  wake();
  lock.lock();
  const bool answered = pending_cv_.wait_for(
    lock, std::chrono::duration<double>(timeout), [&] {return pending_[id].done;});
  CallResult result = answered ? pending_[id].result :
    CallResult{false, -1, "no answer from the robot in " + format_seconds(timeout)};
  pending_.erase(id);
  return result;
}

uint16_t Client::enqueue(const Request & request)
{
  const uint16_t id = next_id_++;
  outgoing_.push_back(encode_request(id, request, protocol_));
  return id;
}

void Client::wake()
{
  if (wake_pipe_[1] >= 0) {
    const char byte = 1;
    [[maybe_unused]] const auto ignored = write(wake_pipe_[1], &byte, 1);
  }
}

bool Client::flush(std::string & error)
{
  std::deque<std::vector<uint8_t>> frames;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    frames.swap(outgoing_);
  }
  for (const auto & bytes : frames) {
    if (!stream_->write_all(bytes.data(), bytes.size(), error)) {
      return false;
    }
  }
  return true;
}

void Client::fail_pending(const std::string & reason)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & item : pending_) {
    if (!item.second.done) {
      item.second.done = true;
      item.second.result = {false, -1, reason};
    }
  }
  pending_cv_.notify_all();
}

void Client::set_link(bool up, const std::string & reason)
{
  if (linked_.exchange(up) == up) {
    return;
  }
  if (up) {
    reported_failure_ = false;
  }
  if (callbacks_.on_link) {
    callbacks_.on_link(up, reason);
  }
}

bool Client::connect_once(std::string & error)
{
  auto stream = connect_stream(config_.transport, error);
  if (!stream) {
    return false;
  }
  stream_ = std::move(stream);
  parser_.reset();
  assembler_.reset();
  const auto now = Clock::now();
  last_report_ = now;  // the first report comes after the first heartbeat
  last_heartbeat_ = Clock::time_point{};
  std::lock_guard<std::mutex> lock(mutex_);
  outgoing_.clear();
  connected_ = true;
  description_ = stream_->describe();
  return true;
}

void Client::drop(const std::string & reason)
{
  stream_.reset();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    connected_ = false;
    outgoing_.clear();
  }
  fail_pending(reason);
  if (linked_) {
    set_link(false, reason);
    reported_failure_ = true;  // the failed reconnects that follow are not reported again
  } else if (!reported_failure_) {
    reported_failure_ = true;
    if (callbacks_.on_link) {
      callbacks_.on_link(false, reason);
    }
  }
}

void Client::handle_body(const std::string & body)
{
  const auto message = parse_message(body);
  if (!message) {
    return;
  }
  ++messages_received_;
  if (const auto response = as_response(*message, protocol_)) {
    std::lock_guard<std::mutex> lock(mutex_);
    // The response carries the request's Type and Command: it answers the oldest open call of
    // that Type and Command (one call per kind is open at a time in the driver).
    Pending * match = nullptr;
    for (auto & item : pending_) {
      auto & p = item.second;
      if (!p.done && p.type == response->type && p.command == response->command) {
        match = &p;
        break;
      }
    }
    if (match != nullptr) {
      match->done = true;
      match->result.ok = response->error_code == 0;
      match->result.error_code = response->error_code;
      match->result.message = response->error_message.empty() ?
        error_code_text(response->error_code) : response->error_message;
      pending_cv_.notify_all();
    }
    return;
  }
  RobotState copy;
  Report report;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    report = apply_report(*message, protocol_, state_);
    if (report == Report::kNone) {
      return;
    }
    copy = state_;
  }
  last_report_ = Clock::now();
  if (!linked_) {
    set_link(true, "linked over " + stream_description());
  }
  if (callbacks_.on_report) {
    callbacks_.on_report(report, copy);
  }
}

void Client::run()
{
  const auto heartbeat_period = std::chrono::duration<double>(config_.heartbeat_period);
  std::vector<uint8_t> buffer(kHeaderSize + kMaxMessageBody);  // a whole M20 frame or datagram
  while (running_) {
    if (!stream_) {
      std::string error;
      if (connect_once(error)) {
        ++reconnects_;
        continue;
      }
      drop(
        "cannot reach " + config_.transport.host + ":" +
        std::to_string(config_.transport.port) + ": " + error);
      pollfd pfd{wake_pipe_[0], POLLIN, 0};
      poll(
        &pfd, wake_pipe_[0] >= 0 ? 1 : 0,
        static_cast<int>(config_.reconnect_period * 1000.0));
      char sink[64];
      while (wake_pipe_[0] >= 0 && read(wake_pipe_[0], sink, sizeof(sink)) > 0) {
      }
      continue;
    }

    const auto now = Clock::now();
    if (now - last_heartbeat_ >= heartbeat_period) {
      std::lock_guard<std::mutex> lock(mutex_);
      enqueue(heartbeat(protocol_));
      last_heartbeat_ = now;
    }
    std::string error;
    if (!flush(error)) {
      drop(error);
      continue;
    }

    pollfd fds[2] = {{stream_->fd(), POLLIN, 0}, {wake_pipe_[0], POLLIN, 0}};
    const int count = wake_pipe_[0] >= 0 ? 2 : 1;
    poll(fds, count, stream_->has_buffered() ? 0 : 20);
    if (count == 2 && (fds[1].revents & POLLIN)) {
      char sink[64];
      while (read(wake_pipe_[0], sink, sizeof(sink)) > 0) {
      }
    }
    if ((fds[0].revents & (POLLIN | POLLHUP | POLLERR)) || stream_->has_buffered()) {
      bool failed = false;
      for (int i = 0; i < 64; ++i) {
        const long got = stream_->read_some(buffer.data(), buffer.size(), error);
        if (got < 0) {
          failed = true;
          break;
        }
        if (got == 0) {
          break;
        }
        if (stream_->datagrams()) {
          parser_.reset();  // a datagram holds whole frames: no partial frame carries over
        }
        parser_.feed(buffer.data(), static_cast<std::size_t>(got));
        if (!stream_->has_buffered()) {
          break;
        }
      }
      Frame frame;
      std::string body;
      while (parser_.next(frame)) {
        if (assembler_.add(frame, body)) {
          handle_body(body);
        }
      }
      if (failed) {
        drop(error);
        continue;
      }
    }
    const double silent = seconds_since(last_report_, Clock::now());
    if (silent > config_.link_timeout) {
      drop("no status report for " + format_seconds(silent));
    }
  }
  if (stream_) {
    std::string error;
    flush(error);  // the last zero velocity
    stream_.reset();
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    connected_ = false;
  }
  fail_pending("driver stopping");
  linked_ = false;
}

}  // namespace deep_protocol
