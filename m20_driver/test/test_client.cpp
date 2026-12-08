// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
//
// The client against a fake robot on 127.0.0.1: plain TCP, TLS (a self-signed certificate
// made at test time) and UDP; the kV1 dialect (S10, M20 S) and the M20's kLegacy dialect; the
// heartbeat, the status reports, calls, link loss and reconnection.
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <openssl/ec.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/ssl.h>
#include <openssl/x509v3.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "deep_protocol/client.hpp"
#include "deep_protocol/frame.hpp"
#include "deep_protocol/messages.hpp"

namespace dp = deep_protocol;
using namespace std::chrono_literals;

namespace
{

bool wait_for(const std::function<bool()> & done, std::chrono::milliseconds timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) {
      return true;
    }
    std::this_thread::sleep_for(10ms);
  }
  return done();
}

// A self-signed certificate for 127.0.0.1, written to a PEM file for tls_ca_file.
struct Certificate
{
  EVP_PKEY * key{nullptr};
  X509 * cert{nullptr};
  std::string pem_path;

  Certificate()
  {
    // EC P-256 key; this API works with OpenSSL 1.1 (Ubuntu 20.04) and 3.
    EVP_PKEY_CTX * pctx = EVP_PKEY_CTX_new_id(EVP_PKEY_EC, nullptr);
    EVP_PKEY_keygen_init(pctx);
    EVP_PKEY_CTX_set_ec_paramgen_curve_nid(pctx, NID_X9_62_prime256v1);
    EVP_PKEY_keygen(pctx, &key);
    EVP_PKEY_CTX_free(pctx);
    cert = X509_new();
    ASN1_INTEGER_set(X509_get_serialNumber(cert), 1);
    X509_gmtime_adj(X509_getm_notBefore(cert), -60);
    X509_gmtime_adj(X509_getm_notAfter(cert), 3600);
    X509_set_pubkey(cert, key);
    X509_NAME * name = X509_get_subject_name(cert);
    X509_NAME_add_entry_by_txt(
      name, "CN", MBSTRING_ASC, reinterpret_cast<const unsigned char *>("robot"), -1, -1, 0);
    X509_set_issuer_name(cert, name);
    X509V3_CTX ctx;
    X509V3_set_ctx_nodb(&ctx);
    X509V3_set_ctx(&ctx, cert, cert, nullptr, nullptr, 0);
    for (const auto & ext : {std::pair<int, const char *>{NID_subject_alt_name, "IP:127.0.0.1"},
        std::pair<int, const char *>{NID_basic_constraints, "critical,CA:TRUE"}})
    {
      X509_EXTENSION * e = X509V3_EXT_conf_nid(nullptr, &ctx, ext.first, ext.second);
      X509_add_ext(cert, e, -1);
      X509_EXTENSION_free(e);
    }
    X509_sign(cert, key, EVP_sha256());
    char path[] = "/tmp/deep_protocol_test_XXXXXX.pem";
    const int fd = mkstemps(path, 4);
    FILE * file = fdopen(fd, "w");
    PEM_write_X509(file, cert);
    fclose(file);
    pem_path = path;
  }

  ~Certificate()
  {
    std::remove(pem_path.c_str());
    X509_free(cert);
    EVP_PKEY_free(key);
  }
};

const dp::Protocol & v1 = dp::protocol_v1();
const dp::Protocol & m20 = dp::protocol_legacy();

// One client at a time. kV1: answers every request but the velocity command. kLegacy (the
// M20): answers nothing. Pushes the status reports after each heartbeat while `push_reports` is
// set. `udp`: one datagram socket instead of a TCP listener.
class FakeRobot
{
public:
  explicit FakeRobot(
    const Certificate * tls, const dp::Protocol & protocol = dp::protocol_v1(), bool udp = false)
  : tls_(tls), p_(protocol), udp_(udp)
  {
    listen_fd_ = socket(AF_INET, udp ? SOCK_DGRAM : SOCK_STREAM, 0);
    int one = 1;
    setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
    socklen_t len = sizeof(addr);
    getsockname(listen_fd_, reinterpret_cast<sockaddr *>(&addr), &len);
    port_ = ntohs(addr.sin_port);
    if (!udp_) {
      listen(listen_fd_, 4);
    }
    if (tls_) {
      ctx_ = SSL_CTX_new(TLS_server_method());
      SSL_CTX_use_certificate(ctx_, tls_->cert);
      SSL_CTX_use_PrivateKey(ctx_, tls_->key);
    }
    thread_ = std::thread([this] {udp_ ? serve_udp() : serve();});
  }

  ~FakeRobot()
  {
    running_ = false;
    thread_.join();
    close(listen_fd_);
    if (ctx_) {
      SSL_CTX_free(ctx_);
    }
  }

  int port() const {return port_;}

  int count(const dp::Code & code)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    int n = 0;
    for (const auto & m : received_) {
      n += m.code() == code ? 1 : 0;
    }
    return n;
  }

  std::optional<dp::Message> last(const dp::Code & code)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = received_.rbegin(); it != received_.rend(); ++it) {
      if (it->code() == code) {
        return *it;
      }
    }
    return std::nullopt;
  }

  // The header bytes 9..15 of every frame received were zero (the M20's reserved bytes).
  bool reserved_zero() const {return reserved_zero_;}

  std::atomic<bool> push_reports{true};
  std::atomic<bool> answer{true};
  std::atomic<int> error_code{0};
  std::atomic<int> accepted{0};

private:
  bool write_bytes(SSL * ssl, int fd, const std::vector<uint8_t> & bytes)
  {
    if (udp_) {
      return sendto(
        fd, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr *>(&peer_),
        sizeof(peer_)) == static_cast<ssize_t>(bytes.size());
    }
    if (ssl) {
      return SSL_write(ssl, bytes.data(), static_cast<int>(bytes.size())) > 0;
    }
    return send(fd, bytes.data(), bytes.size(), MSG_NOSIGNAL) ==
           static_cast<ssize_t>(bytes.size());
  }

  bool push(SSL * ssl, int fd, uint16_t id, const std::string & body)
  {
    return write_bytes(ssl, fd, dp::encode_message(id, body, dp::kFormatJson, p_.layout));
  }

  bool handle(SSL * ssl, int fd, uint16_t id, const dp::Message & m)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      received_.push_back(m);
    }
    if (m.code() == p_.velocity || m.code() == p_.axis) {
      return true;  // no response frame
    }
    if (answer && p_.command_responses) {
      nlohmann::json body;
      body["PatrolDevice"] = {{"Type", m.type}, {"Command", m.command},
        {"Time", "2026-01-01 00:00:00.000"},
        {"Items", {{"ErrorCode", m.code() == p_.heartbeat ? 0 : error_code.load()},
            {"ErrorMessage", error_code == 0 ? "Success" : "No operation permission"}}}};
      if (!push(ssl, fd, id, body.dump())) {
        return false;
      }
    }
    if (m.code() == p_.heartbeat && push_reports) {
      nlohmann::json basic;
      basic["PatrolDevice"] = {{"Type", p_.report_basic.type},
        {"Command", p_.report_basic.command}, {"Time", "2026-01-01 00:00:00"},
        {"Items", {{"BasicStatus", {{"MotionState", 17}, {"Gait", 12290}, {"HES", 0},
              {"ControlUsageMode", 1}, {"PowerManagement", 0}, {"Sleep", 0},
              {"Version", "STD"}, {"Charge", 0}}}}}};
      if (p_.dialect == dp::Dialect::kV1) {
        basic["PatrolDevice"]["Items"]["BasicStatus"]["Model"] = "CD1";
      }
      nlohmann::json device;
      device["PatrolDevice"] = {{"Type", p_.report_device.type},
        {"Command", p_.report_device.command}, {"Time", "2026-01-01 00:00:00.000"},
        {"Items", {{"BatteryList", {{{"Voltage", 76.0}, {"BatteryLevel", 55},
              {"battery_temperature", 30.0}, {"charge", false},
              {"serial", std::string(1500, 'S')}}}}}}};  // > 1000 bytes: kV1 sub-packets
      return push(ssl, fd, 900, basic.dump()) && push(ssl, fd, 901, device.dump());
    }
    return true;
  }

  void take(
    SSL * ssl, int fd, dp::FrameParser & parser, dp::MessageAssembler & assembler,
    bool & open)
  {
    dp::Frame frame;
    std::string body;
    while (open && parser.next(frame)) {
      if (frame.sequence != 0 || frame.version != 0) {
        reserved_zero_ = false;
      }
      if (assembler.add(frame, body)) {
        if (const auto m = dp::parse_message(body)) {
          open = handle(ssl, fd, frame.message_id, *m);
        }
      }
    }
  }

  void serve_udp()
  {
    std::vector<uint8_t> buffer(70000);
    while (running_) {
      pollfd pfd{listen_fd_, POLLIN, 0};
      if (poll(&pfd, 1, 50) != 1) {
        continue;
      }
      socklen_t len = sizeof(peer_);
      const ssize_t got = recvfrom(
        listen_fd_, buffer.data(), buffer.size(), 0, reinterpret_cast<sockaddr *>(&peer_), &len);
      if (got <= 0) {
        continue;
      }
      dp::FrameParser parser;
      dp::MessageAssembler assembler;
      parser.feed(buffer.data(), static_cast<std::size_t>(got));
      bool open = true;
      take(nullptr, listen_fd_, parser, assembler, open);
    }
  }

  void serve()
  {
    while (running_) {
      pollfd pfd{listen_fd_, POLLIN, 0};
      if (poll(&pfd, 1, 50) != 1) {
        continue;
      }
      const int fd = accept(listen_fd_, nullptr, nullptr);
      if (fd < 0) {
        continue;
      }
      ++accepted;
      SSL * ssl = nullptr;
      if (ctx_) {
        ssl = SSL_new(ctx_);
        SSL_set_fd(ssl, fd);
        if (SSL_accept(ssl) != 1) {
          ERR_clear_error();
          SSL_free(ssl);
          close(fd);
          continue;
        }
      }
      dp::FrameParser parser;
      dp::MessageAssembler assembler;
      std::vector<uint8_t> buffer(8192);
      bool open = true;
      while (running_ && open) {
        pollfd cfd{fd, POLLIN, 0};
        if (!(ssl && SSL_pending(ssl) > 0) && poll(&cfd, 1, 50) != 1) {
          continue;
        }
        const long got = ssl ? SSL_read(ssl, buffer.data(), static_cast<int>(buffer.size())) :
          recv(fd, buffer.data(), buffer.size(), 0);
        if (got <= 0) {
          break;
        }
        parser.feed(buffer.data(), static_cast<std::size_t>(got));
        take(ssl, fd, parser, assembler, open);
      }
      if (ssl) {
        SSL_free(ssl);
      }
      close(fd);
    }
  }

  const Certificate * tls_;
  const dp::Protocol & p_;
  bool udp_{false};
  sockaddr_in peer_{};
  std::atomic<bool> reserved_zero_{true};
  SSL_CTX * ctx_{nullptr};
  int listen_fd_{-1};
  int port_{0};
  std::atomic<bool> running_{true};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<dp::Message> received_;
};

dp::ClientConfig config_for(
  int port, dp::TransportKind kind, dp::Dialect dialect = dp::Dialect::kV1)
{
  dp::ClientConfig config;
  config.dialect = dialect;
  config.transport.host = "127.0.0.1";
  config.transport.port = port;
  config.transport.kind = kind;
  config.transport.connect_timeout = 0.5;
  config.heartbeat_period = 0.1;
  config.link_timeout = 0.5;
  config.reconnect_period = 0.1;
  return config;
}

struct LinkLog
{
  std::mutex mutex;
  std::vector<std::pair<bool, std::string>> events;

  dp::Client::Callbacks callbacks()
  {
    dp::Client::Callbacks c;
    c.on_link = [this](bool up, const std::string & why) {
        std::lock_guard<std::mutex> lock(mutex);
        events.emplace_back(up, why);
      };
    return c;
  }

  std::size_t size()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return events.size();
  }
};

}  // namespace

TEST(Client, PlainTcpStateCallsAndVelocity)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), dp::TransportKind::kTcp));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_EQ(client.stream_description(), "TCP");
  ASSERT_TRUE(wait_for([&] {return client.state().have_device;}, 2000ms));
  const auto state = client.state();
  EXPECT_EQ(state.model, "CD1");
  EXPECT_EQ(state.usage_mode, 1);
  ASSERT_EQ(state.batteries.size(), 1u);
  EXPECT_DOUBLE_EQ(state.batteries[0].level, 55.0);
  EXPECT_EQ(state.batteries[0].serial.size(), 1500u);  // joined from two sub-packets

  const auto ok = client.call(dp::set_usage_mode(v1, dp::usage_mode::kNavigation), 2.0);
  EXPECT_TRUE(ok.ok) << ok.message;
  EXPECT_EQ(ok.error_code, 0);
  const auto mode = robot.last(v1.usage_mode);
  ASSERT_TRUE(mode.has_value());
  EXPECT_EQ(mode->items["Mode"], 1);

  robot.error_code = 0xE007;
  const auto denied = client.call(dp::set_motion_state(v1, 1), 2.0);
  EXPECT_FALSE(denied.ok);
  EXPECT_EQ(denied.error_code, 0xE007);

  EXPECT_TRUE(client.send(dp::velocity(v1, 0.2, 0.0, 0.1)));
  ASSERT_TRUE(
    wait_for(
      [&] {return robot.count(v1.velocity) == 1;}, 2000ms));
  EXPECT_DOUBLE_EQ(robot.last(v1.velocity)->items["X"], 0.2);
  EXPECT_GE(robot.count(v1.heartbeat), 1);
  client.stop();
}

TEST(Client, CallWithoutAnswerTimesOut)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), dp::TransportKind::kTcp));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  robot.answer = false;
  const auto start = std::chrono::steady_clock::now();
  const auto r = client.call(dp::set_gait(v1, dp::gait::kFlatNavigation), 0.3);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error_code, -1);
  EXPECT_NE(r.message.find("no answer"), std::string::npos) << r.message;
  EXPECT_LT(std::chrono::steady_clock::now() - start, 2s);
}

TEST(Client, StartWithoutRobotWaitsAndLogsOnce)
{
  int port = 0;
  {
    FakeRobot probe(nullptr);  // a port that is free once the probe is gone
    port = probe.port();
  }
  LinkLog log;
  dp::Client client(config_for(port, dp::TransportKind::kTcp), log.callbacks());
  client.start();
  std::this_thread::sleep_for(700ms);  // several attempts
  EXPECT_FALSE(client.linked());
  EXPECT_EQ(log.size(), 1u);
  EXPECT_FALSE(client.send(dp::velocity(v1, 0.1, 0.0, 0.0)));
  const auto r = client.call(dp::set_motion_state(v1, 1), 0.2);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.message, "no link to the robot");
  client.stop();
}

TEST(Client, LinkLossAndReconnect)
{
  FakeRobot robot(nullptr);
  LinkLog log;
  dp::Client client(config_for(robot.port(), dp::TransportKind::kTcp), log.callbacks());
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  robot.push_reports = false;  // the robot stops reporting: link lost after link_timeout
  ASSERT_TRUE(wait_for([&] {return !client.linked();}, 3000ms));
  {
    std::lock_guard<std::mutex> lock(log.mutex);
    ASSERT_GE(log.events.size(), 2u);
    EXPECT_FALSE(log.events[1].first);
    EXPECT_NE(log.events[1].second.find("no status report"), std::string::npos);
  }
  robot.push_reports = true;
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_GE(robot.accepted.load(), 2);
  EXPECT_GE(client.reconnects(), 2u);
}

TEST(Client, StopSendsWhatIsQueued)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), dp::TransportKind::kTcp));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_TRUE(client.send(dp::velocity(v1, 0.0, 0.0, 0.0)));
  client.stop();
  EXPECT_FALSE(client.linked());
  EXPECT_TRUE(
    wait_for(
      [&] {return robot.count(v1.velocity) == 1;}, 2000ms));
}

TEST(Client, TlsWithoutVerification)
{
  Certificate cert;
  FakeRobot robot(&cert);
  dp::Client client(config_for(robot.port(), dp::TransportKind::kTls));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_NE(client.stream_description().find("TLS"), std::string::npos) <<
    client.stream_description();
  EXPECT_TRUE(client.call(dp::set_usage_mode(v1, 1), 2.0).ok);
}

TEST(Client, TlsVerifiedWithTheRobotCertificate)
{
  Certificate cert;
  FakeRobot robot(&cert);
  auto config = config_for(robot.port(), dp::TransportKind::kTls);
  config.transport.tls_verify = true;
  config.transport.tls_ca_file = cert.pem_path;
  dp::Client client(config);
  client.start();
  EXPECT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
}

TEST(Client, TlsVerificationRejectsAnUnknownCertificate)
{
  Certificate cert;
  FakeRobot robot(&cert);
  auto config = config_for(robot.port(), dp::TransportKind::kTls);
  config.transport.tls_verify = true;  // system CAs only: the self-signed certificate fails
  LinkLog log;
  dp::Client client(config, log.callbacks());
  client.start();
  ASSERT_TRUE(wait_for([&] {return log.size() == 1;}, 3000ms));
  EXPECT_FALSE(client.linked());
  std::lock_guard<std::mutex> lock(log.mutex);
  EXPECT_NE(log.events[0].second.find("TLS handshake"), std::string::npos) <<
    log.events[0].second;
}

// ---- Lynx M20 (kLegacy): plain TCP and UDP, decimal codes, no answers ----

TEST(ClientM20, TcpReportsAndRequestsWithoutAnswers)
{
  FakeRobot robot(nullptr, m20);
  dp::Client client(config_for(robot.port(), dp::TransportKind::kTcp, dp::Dialect::kLegacy));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_EQ(client.stream_description(), "TCP");
  ASSERT_TRUE(wait_for([&] {return client.state().have_device;}, 2000ms));
  const auto state = client.state();
  EXPECT_EQ(state.motion_state, 17);
  EXPECT_EQ(state.usage_mode, 1);
  EXPECT_TRUE(state.model.empty());
  ASSERT_EQ(state.batteries.size(), 1u);
  EXPECT_EQ(state.batteries[0].serial.size(), 1500u);  // one frame, no sub-packets

  const auto start = std::chrono::steady_clock::now();
  const auto r = client.call(dp::set_usage_mode(m20, dp::usage_mode::kNavigation), 2.0);
  EXPECT_TRUE(r.ok) << r.message;  // only sent: the M20 does not answer
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
  ASSERT_TRUE(wait_for([&] {return robot.count(m20.usage_mode) == 1;}, 2000ms));
  EXPECT_EQ(robot.last(m20.usage_mode)->items["Mode"], 1);

  EXPECT_TRUE(client.send(dp::axis(m20, 0.5, 0.0, -0.25)));
  ASSERT_TRUE(wait_for([&] {return robot.count(m20.axis) == 1;}, 2000ms));
  EXPECT_DOUBLE_EQ(robot.last(m20.axis)->items["Yaw"], -0.25);
  EXPECT_GE(robot.count(m20.heartbeat), 1);
  const auto heartbeat = robot.last(m20.heartbeat);
  EXPECT_EQ(heartbeat->time.size(), 19u) << heartbeat->time;
  EXPECT_TRUE(robot.reserved_zero());
  client.stop();
}

TEST(ClientM20, UdpLinkLossAndReconnect)
{
  FakeRobot robot(nullptr, m20, true);
  LinkLog log;
  dp::Client client(
    config_for(robot.port(), dp::TransportKind::kUdp, dp::Dialect::kLegacy), log.callbacks());
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_EQ(client.stream_description(), "UDP");
  ASSERT_TRUE(wait_for([&] {return client.state().have_device;}, 2000ms));
  EXPECT_TRUE(client.send(dp::axis(m20, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(wait_for([&] {return robot.count(m20.axis) == 1;}, 2000ms));

  robot.push_reports = false;
  ASSERT_TRUE(wait_for([&] {return !client.linked();}, 3000ms));
  robot.push_reports = true;
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_GE(client.reconnects(), 2u);
  client.stop();
}

TEST(ClientM20, UdpStartWithoutRobot)
{
  int port = 0;
  {
    FakeRobot probe(nullptr, m20, true);
    port = probe.port();
  }
  LinkLog log;
  dp::Client client(
    config_for(port, dp::TransportKind::kUdp, dp::Dialect::kLegacy), log.callbacks());
  client.start();
  std::this_thread::sleep_for(1500ms);  // no reports: link_timeout, reconnect, again
  EXPECT_FALSE(client.linked());
  EXPECT_EQ(log.size(), 1u);
  EXPECT_FALSE(client.send(dp::axis(m20, 0.1, 0.0, 0.0)));
  client.stop();
}
