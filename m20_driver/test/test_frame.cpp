// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "deep_protocol/frame.hpp"
#include "deep_protocol/messages.hpp"

using deep_protocol::encode_frame;
using deep_protocol::encode_message;
using deep_protocol::Frame;
using deep_protocol::FrameParser;
using deep_protocol::MessageAssembler;

namespace
{

const char kHeartbeat[] =
  R"({"PatrolDevice":{"Type":1048676,"Command":5,"Time":"2026-01-01 00:00:00.000","Items":{}}})";

std::vector<Frame> parse_all(FrameParser & parser)
{
  std::vector<Frame> frames;
  Frame frame;
  while (parser.next(frame)) {
    frames.push_back(frame);
  }
  return frames;
}

}  // namespace

TEST(Frame, HeaderBytesFollowTheDocument)
{
  Frame frame;
  frame.message_id = 0x1234;
  frame.sequence = 0;
  frame.body = kHeartbeat;
  const auto bytes = encode_frame(frame);
  ASSERT_EQ(bytes.size(), 16u + frame.body.size());
  const std::vector<uint8_t> header(bytes.begin(), bytes.begin() + 16);
  const auto length = frame.body.size();
  const std::vector<uint8_t> expected = {
    0xEB, 0x91, 0xEB, 0x90,                        // sync
    static_cast<uint8_t>(length & 0xFF), static_cast<uint8_t>(length >> 8),  // LE length
    0x34, 0x12,                                    // message ID, LE
    0x01,                                          // JSON
    0x00,                                          // packet sequence
    0x01,                                          // protocol version
    0x00, 0x00, 0x00, 0x00, 0x00};                 // reserved
  EXPECT_EQ(header, expected);
  EXPECT_EQ(std::string(bytes.begin() + 16, bytes.end()), kHeartbeat);
}

TEST(Frame, RoundTripByteByByte)
{
  const auto bytes = encode_message(7, kHeartbeat);
  FrameParser parser;
  std::vector<Frame> frames;
  for (uint8_t byte : bytes) {
    parser.feed(&byte, 1);
    for (const auto & f : parse_all(parser)) {
      frames.push_back(f);
    }
  }
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].message_id, 7);
  EXPECT_EQ(frames[0].format, deep_protocol::kFormatJson);
  EXPECT_EQ(frames[0].version, deep_protocol::kVersion);
  EXPECT_EQ(frames[0].body, kHeartbeat);
}

TEST(Frame, SkipsGarbageAndFindsTwoFrames)
{
  std::vector<uint8_t> stream = {0x00, 0xEB, 0x91, 0x13, 0xEB};  // noise, a broken sync
  const auto a = encode_message(1, "{\"a\":1}");
  const auto b = encode_message(2, "{\"b\":2}");
  stream.insert(stream.end(), a.begin(), a.end());
  stream.insert(stream.end(), b.begin(), b.end());
  FrameParser parser;
  parser.feed(stream.data(), stream.size());
  const auto frames = parse_all(parser);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].body, "{\"a\":1}");
  EXPECT_EQ(frames[1].message_id, 2);
  EXPECT_EQ(parser.skipped_bytes(), 5u);
}

TEST(Frame, WaitsForTheWholeBody)
{
  const auto bytes = encode_message(3, kHeartbeat);
  FrameParser parser;
  parser.feed(bytes.data(), bytes.size() - 1);
  Frame frame;
  EXPECT_FALSE(parser.next(frame));
  parser.feed(&bytes.back(), 1);
  EXPECT_TRUE(parser.next(frame));
}

TEST(Frame, LongMessageSplitsAndJoins)
{
  nlohmann::json body;
  body["PatrolDevice"]["Items"]["Text"] = std::string(2500, 'x');
  const auto text = body.dump();
  const auto bytes = encode_message(9, text);
  FrameParser parser;
  parser.feed(bytes.data(), bytes.size());
  const auto frames = parse_all(parser);
  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[0].body.size(), deep_protocol::kMaxPacketBody);
  EXPECT_EQ(frames[2].sequence, 2);
  MessageAssembler assembler;
  std::string joined;
  EXPECT_FALSE(assembler.add(frames[0], joined));
  EXPECT_FALSE(assembler.add(frames[1], joined));
  EXPECT_TRUE(assembler.add(frames[2], joined));
  EXPECT_EQ(joined, text);
}

TEST(Frame, AssemblerDropsOutOfOrderPackets)
{
  nlohmann::json body;
  body["x"] = std::string(1500, 'y');
  const auto bytes = encode_message(4, body.dump());
  FrameParser parser;
  parser.feed(bytes.data(), bytes.size());
  const auto frames = parse_all(parser);
  ASSERT_EQ(frames.size(), 2u);
  MessageAssembler assembler;
  std::string joined;
  EXPECT_FALSE(assembler.add(frames[1], joined));  // no packet 0 before it
  EXPECT_FALSE(assembler.add(frames[0], joined));
  EXPECT_TRUE(assembler.add(frames[1], joined));
  // A single-packet message right after.
  Frame single;
  single.body = kHeartbeat;
  EXPECT_TRUE(assembler.add(single, joined));
  EXPECT_EQ(joined, kHeartbeat);
}

TEST(Frame, SingleLayoutKeepsALongBodyInOneFrame)
{
  const std::string body =
    R"({"PatrolDevice":{"Type":1002,"Command":5,"Items":{"s":")" + std::string(3000, 'x') +
    R"("}}})";
  const auto bytes = encode_message(
    9, body, deep_protocol::kFormatJson,
    deep_protocol::FrameLayout::kSingle);
  ASSERT_EQ(bytes.size(), deep_protocol::kHeaderSize + body.size());
  EXPECT_EQ(bytes[4] | (bytes[5] << 8), static_cast<int>(body.size()));
  for (std::size_t i = 9; i < deep_protocol::kHeaderSize; ++i) {
    EXPECT_EQ(bytes[i], 0) << i;
  }
  FrameParser parser;
  parser.feed(bytes.data(), bytes.size());
  const auto frames = parse_all(parser);
  ASSERT_EQ(frames.size(), 1u);
  MessageAssembler assembler;
  std::string joined;
  EXPECT_TRUE(assembler.add(frames[0], joined));
  EXPECT_EQ(joined, body);
}
