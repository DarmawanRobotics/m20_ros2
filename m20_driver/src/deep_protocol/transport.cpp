// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include "deep_protocol/transport.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <openssl/err.h>
#include <openssl/ssl.h>
#include <openssl/x509v3.h>

#include <cerrno>
#include <cstring>
#include <string>

namespace deep_protocol
{

namespace
{

std::string ssl_error_text()
{
  std::string out;
  unsigned long code = 0;
  while ((code = ERR_get_error()) != 0) {
    char text[256];
    ERR_error_string_n(code, text, sizeof(text));
    if (!out.empty()) {
      out += "; ";
    }
    out += text;
  }
  return out.empty() ? std::string(std::strerror(errno)) : out;
}

void set_timeouts(int fd, double seconds)
{
  timeval tv{};
  tv.tv_sec = static_cast<long>(seconds);
  tv.tv_usec = static_cast<long>((seconds - static_cast<double>(tv.tv_sec)) * 1e6);
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

// TCP connect with a timeout; the socket ends up blocking with I/O timeouts.
int tcp_connect(const TransportConfig & config, std::string & error)
{
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo * found = nullptr;
  const auto port = std::to_string(config.port);
  const int rc = getaddrinfo(config.host.c_str(), port.c_str(), &hints, &found);
  if (rc != 0 || found == nullptr) {
    error = std::string("cannot resolve ") + config.host + ": " + gai_strerror(rc);
    return -1;
  }
  int fd = -1;
  for (addrinfo * ai = found; ai != nullptr; ai = ai->ai_next) {
    fd = socket(ai->ai_family, ai->ai_socktype | SOCK_CLOEXEC, ai->ai_protocol);
    if (fd < 0) {
      continue;
    }
    const int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int result = connect(fd, ai->ai_addr, ai->ai_addrlen);
    if (result < 0 && errno == EINPROGRESS) {
      pollfd pfd{fd, POLLOUT, 0};
      result = poll(&pfd, 1, static_cast<int>(config.connect_timeout * 1000.0));
      if (result == 1) {
        int so_error = 0;
        socklen_t len = sizeof(so_error);
        getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_error, &len);
        result = so_error == 0 ? 0 : -1;
        errno = so_error;
      } else {
        if (result == 0) {
          errno = ETIMEDOUT;
        }
        result = -1;
      }
    }
    if (result == 0) {
      fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);
      set_timeouts(fd, config.io_timeout);
      int one = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      break;
    }
    error = std::string("cannot connect: ") + std::strerror(errno);
    close(fd);
    fd = -1;
  }
  freeaddrinfo(found);
  return fd;
}

// A connected UDP socket: send() and recv() reach the robot's port only.
int udp_connect(const TransportConfig & config, std::string & error)
{
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_DGRAM;
  addrinfo * found = nullptr;
  const auto port = std::to_string(config.port);
  const int rc = getaddrinfo(config.host.c_str(), port.c_str(), &hints, &found);
  if (rc != 0 || found == nullptr) {
    error = std::string("cannot resolve ") + config.host + ": " + gai_strerror(rc);
    return -1;
  }
  int fd = -1;
  for (addrinfo * ai = found; ai != nullptr; ai = ai->ai_next) {
    fd = socket(ai->ai_family, ai->ai_socktype | SOCK_CLOEXEC, ai->ai_protocol);
    if (fd < 0) {
      continue;
    }
    if (connect(fd, ai->ai_addr, ai->ai_addrlen) == 0) {
      set_timeouts(fd, config.io_timeout);
      int size = 1 << 20;  // status reports come in bursts
      setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
      break;
    }
    error = std::string("cannot connect: ") + std::strerror(errno);
    close(fd);
    fd = -1;
  }
  freeaddrinfo(found);
  return fd;
}

class UdpStream : public Stream
{
public:
  explicit UdpStream(int fd)
  : fd_(fd) {}
  ~UdpStream() override {close(fd_);}

  bool write_all(const uint8_t * data, std::size_t size, std::string & error) override
  {
    while (true) {
      const ssize_t sent = send(fd_, data, size, MSG_NOSIGNAL);
      if (sent >= 0) {
        return true;
      }
      if (errno == EINTR) {
        continue;
      }
      error = std::string("send: ") + std::strerror(errno);
      return false;
    }
  }

  long read_some(uint8_t * data, std::size_t size, std::string & error) override
  {
    const ssize_t got = recv(fd_, data, size, MSG_DONTWAIT);
    if (got > 0) {
      return static_cast<long>(got);
    }
    if (got == 0 || errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;  // an empty datagram, or nothing yet
    }
    if (errno == ECONNREFUSED) {
      return 0;  // an ICMP "port unreachable": the link timeout decides
    }
    error = std::string("recv: ") + std::strerror(errno);
    return -1;
  }

  int fd() const override {return fd_;}
  bool datagrams() const override {return true;}
  std::string describe() const override {return "UDP";}

private:
  int fd_;
};

class TcpStream : public Stream
{
public:
  explicit TcpStream(int fd)
  : fd_(fd) {}
  ~TcpStream() override
  {
    shutdown(fd_, SHUT_RDWR);
    close(fd_);
  }

  bool write_all(const uint8_t * data, std::size_t size, std::string & error) override
  {
    while (size > 0) {
      const ssize_t sent = send(fd_, data, size, MSG_NOSIGNAL);
      if (sent < 0) {
        if (errno == EINTR) {
          continue;
        }
        error = std::string("send: ") + std::strerror(errno);
        return false;
      }
      data += sent;
      size -= static_cast<std::size_t>(sent);
    }
    return true;
  }

  long read_some(uint8_t * data, std::size_t size, std::string & error) override
  {
    const ssize_t got = recv(fd_, data, size, MSG_DONTWAIT);
    if (got > 0) {
      return static_cast<long>(got);
    }
    if (got == 0) {
      error = "closed by the robot";
      return -1;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;
    }
    error = std::string("recv: ") + std::strerror(errno);
    return -1;
  }

  int fd() const override {return fd_;}
  std::string describe() const override {return "TCP";}

private:
  int fd_;
};

class TlsStream : public Stream
{
public:
  TlsStream(int fd, SSL_CTX * ctx, SSL * ssl)
  : fd_(fd), ctx_(ctx), ssl_(ssl) {}
  ~TlsStream() override
  {
    SSL_shutdown(ssl_);  // close_notify, no wait for the answer
    SSL_free(ssl_);
    SSL_CTX_free(ctx_);
    shutdown(fd_, SHUT_RDWR);
    close(fd_);
  }

  bool write_all(const uint8_t * data, std::size_t size, std::string & error) override
  {
    while (size > 0) {
      const int sent = SSL_write(ssl_, data, static_cast<int>(size));
      if (sent <= 0) {
        const int code = SSL_get_error(ssl_, sent);
        if (code == SSL_ERROR_WANT_WRITE || code == SSL_ERROR_WANT_READ) {
          continue;
        }
        error = "TLS write: " + ssl_error_text();
        return false;
      }
      data += sent;
      size -= static_cast<std::size_t>(sent);
    }
    return true;
  }

  long read_some(uint8_t * data, std::size_t size, std::string & error) override
  {
    const int got = SSL_read(ssl_, data, static_cast<int>(size));
    if (got > 0) {
      return got;
    }
    const int code = SSL_get_error(ssl_, got);
    if (code == SSL_ERROR_WANT_READ || code == SSL_ERROR_WANT_WRITE) {
      return 0;
    }
    if (code == SSL_ERROR_SYSCALL && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      return 0;
    }
    error = code == SSL_ERROR_ZERO_RETURN ? "closed by the robot" : "TLS read: " +
      ssl_error_text();
    return -1;
  }

  bool has_buffered() const override {return SSL_pending(ssl_) > 0;}
  int fd() const override {return fd_;}
  std::string describe() const override
  {
    return std::string(SSL_get_version(ssl_)) + " " + SSL_get_cipher_name(ssl_);
  }

private:
  int fd_;
  SSL_CTX * ctx_;
  SSL * ssl_;
};

bool is_ip_address(const std::string & host)
{
  in6_addr buffer{};
  return inet_pton(AF_INET, host.c_str(), &buffer) == 1 ||
         inet_pton(AF_INET6, host.c_str(), &buffer) == 1;
}

std::unique_ptr<Stream> tls_handshake(int fd, const TransportConfig & config, std::string & error)
{
  SSL_CTX * ctx = SSL_CTX_new(TLS_client_method());
  if (ctx == nullptr) {
    error = "TLS context: " + ssl_error_text();
    close(fd);
    return nullptr;
  }
  if (config.tls_verify) {
    SSL_CTX_set_verify(ctx, SSL_VERIFY_PEER, nullptr);
    const bool loaded = config.tls_ca_file.empty() ?
      SSL_CTX_set_default_verify_paths(ctx) == 1 :
      SSL_CTX_load_verify_locations(ctx, config.tls_ca_file.c_str(), nullptr) == 1;
    if (!loaded) {
      error = "TLS CA file " + config.tls_ca_file + ": " + ssl_error_text();
      SSL_CTX_free(ctx);
      close(fd);
      return nullptr;
    }
  } else {
    SSL_CTX_set_verify(ctx, SSL_VERIFY_NONE, nullptr);
  }
  SSL * ssl = SSL_new(ctx);
  SSL_set_fd(ssl, fd);
  if (is_ip_address(config.host)) {
    if (config.tls_verify) {
      X509_VERIFY_PARAM_set1_ip_asc(SSL_get0_param(ssl), config.host.c_str());
    }
  } else {
    SSL_set_tlsext_host_name(ssl, config.host.c_str());
    if (config.tls_verify) {
      SSL_set1_host(ssl, config.host.c_str());
    }
  }
  if (SSL_connect(ssl) != 1) {
    const long verify = SSL_get_verify_result(ssl);
    error = "TLS handshake: " + ssl_error_text();
    if (config.tls_verify && verify != X509_V_OK) {
      error += std::string(" (certificate: ") + X509_verify_cert_error_string(verify) + ")";
    }
    SSL_free(ssl);
    SSL_CTX_free(ctx);
    close(fd);
    return nullptr;
  }
  return std::make_unique<TlsStream>(fd, ctx, ssl);
}

}  // namespace

bool parse_transport(const std::string & text, TransportKind & kind)
{
  if (text == "tcp") {
    kind = TransportKind::kTcp;
  } else if (text == "udp") {
    kind = TransportKind::kUdp;
  } else if (text == "tls") {
    kind = TransportKind::kTls;
  } else {
    return false;
  }
  return true;
}

std::string transport_name(TransportKind kind)
{
  switch (kind) {
    case TransportKind::kUdp: return "udp";
    case TransportKind::kTls: return "tls";
    default: return "tcp";
  }
}

std::unique_ptr<Stream> connect_stream(const TransportConfig & config, std::string & error)
{
  if (config.kind == TransportKind::kUdp) {
    const int fd = udp_connect(config, error);
    if (fd < 0) {
      return nullptr;
    }
    return std::make_unique<UdpStream>(fd);
  }
  ERR_clear_error();
  const int fd = tcp_connect(config, error);
  if (fd < 0) {
    return nullptr;
  }
  if (config.kind == TransportKind::kTcp) {
    return std::make_unique<TcpStream>(fd);
  }
  return tls_handshake(fd, config, error);
}

}  // namespace deep_protocol
