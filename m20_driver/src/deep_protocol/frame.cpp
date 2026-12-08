// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include "deep_protocol/frame.hpp"

#include <algorithm>

#include <nlohmann/json.hpp>

namespace deep_protocol
{

std::vector<uint8_t> encode_frame(const Frame & frame, FrameLayout layout)
{
  const std::size_t size = std::min(frame.body.size(), kMaxMessageBody);
  std::vector<uint8_t> out;
  out.reserve(kHeaderSize + size);
  out.insert(out.end(), kSync.begin(), kSync.end());
  out.push_back(static_cast<uint8_t>(size & 0xFF));
  out.push_back(static_cast<uint8_t>((size >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>(frame.message_id & 0xFF));
  out.push_back(static_cast<uint8_t>((frame.message_id >> 8) & 0xFF));
  out.push_back(frame.format);
  if (layout == FrameLayout::kSingle) {
    out.insert(out.end(), 7, 0x00);
  } else {
    out.push_back(frame.sequence);
    out.push_back(frame.version);
    out.insert(out.end(), 5, 0x00);
  }
  out.insert(out.end(), frame.body.begin(), frame.body.begin() + static_cast<long>(size));
  return out;
}

std::vector<uint8_t> encode_message(
  uint16_t message_id, const std::string & body, uint8_t format, FrameLayout layout)
{
  if (layout == FrameLayout::kSingle) {
    Frame frame;
    frame.message_id = message_id;
    frame.format = format;
    frame.body = body;
    return encode_frame(frame, layout);
  }
  std::vector<uint8_t> out;
  std::size_t offset = 0;
  uint8_t sequence = 0;
  do {
    Frame frame;
    frame.message_id = message_id;
    frame.format = format;
    frame.sequence = sequence++;
    frame.body = body.substr(offset, kMaxPacketBody);
    offset += frame.body.size();
    const auto bytes = encode_frame(frame);
    out.insert(out.end(), bytes.begin(), bytes.end());
  } while (offset < body.size() && offset < kMaxMessageBody);
  return out;
}

void FrameParser::feed(const uint8_t * data, std::size_t size)
{
  buffer_.insert(buffer_.end(), data, data + size);
}

bool FrameParser::next(Frame & out)
{
  while (true) {
    // Find the sync word.
    auto it = std::search(buffer_.begin(), buffer_.end(), kSync.begin(), kSync.end());
    if (it == buffer_.end()) {
      // Keep up to 3 bytes: they may be the start of a sync word.
      const std::size_t keep = std::min<std::size_t>(buffer_.size(), kSync.size() - 1);
      skipped_ += buffer_.size() - keep;
      buffer_.erase(buffer_.begin(), buffer_.end() - static_cast<long>(keep));
      return false;
    }
    if (it != buffer_.begin()) {
      skipped_ += static_cast<std::size_t>(it - buffer_.begin());
      buffer_.erase(buffer_.begin(), it);
    }
    if (buffer_.size() < kHeaderSize) {
      return false;
    }
    const std::size_t length = static_cast<std::size_t>(buffer_[4]) |
      (static_cast<std::size_t>(buffer_[5]) << 8);
    if (buffer_.size() < kHeaderSize + length) {
      return false;
    }
    out.message_id = static_cast<uint16_t>(buffer_[6] | (buffer_[7] << 8));
    out.format = buffer_[8];
    out.sequence = buffer_[9];
    out.version = buffer_[10];
    out.body.assign(
      reinterpret_cast<const char *>(buffer_.data() + kHeaderSize), length);
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(kHeaderSize + length));
    return true;
  }
}

void FrameParser::reset()
{
  buffer_.clear();
}

bool MessageAssembler::add(const Frame & frame, std::string & body)
{
  if (frame.sequence == 0) {
    active_ = true;
    message_id_ = frame.message_id;
    joined_ = frame.body;
  } else if (active_ && frame.message_id == message_id_ && frame.sequence == next_sequence_) {
    joined_ += frame.body;
  } else {
    reset();  // a sub-packet out of order: drop the message
    return false;
  }
  next_sequence_ = static_cast<uint8_t>(frame.sequence + 1);
  if (nlohmann::json::accept(joined_)) {
    body.swap(joined_);
    reset();
    return true;
  }
  if (joined_.size() > kMaxMessageBody || next_sequence_ == 0) {
    reset();
  }
  return false;
}

void MessageAssembler::reset()
{
  active_ = false;
  next_sequence_ = 0;
  joined_.clear();
}

}  // namespace deep_protocol
