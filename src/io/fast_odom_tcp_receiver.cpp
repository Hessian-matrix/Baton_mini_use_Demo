#include "io/fast_odom_tcp_receiver.h"

#include <arpa/inet.h>
#include <errno.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>

namespace baton_mini_use_demo {

FastOdomTcpReceiver::FastOdomTcpReceiver(const std::string& server_ip, int server_port, Callback cb)
    : server_ip_(server_ip),
      server_port_(server_port),
      callback_(std::move(cb)),
      running_(false),
      sock_fd_(-1) {}

FastOdomTcpReceiver::~FastOdomTcpReceiver() { stop(); }

void FastOdomTcpReceiver::start() {
  if (running_.exchange(true)) {
    return;
  }
  worker_ = std::thread(&FastOdomTcpReceiver::recvLoop, this);
}

void FastOdomTcpReceiver::stop() {
  running_.store(false);
  closeSocket();
  if (worker_.joinable()) {
    worker_.join();
  }
}

void FastOdomTcpReceiver::recvLoop() {
  while (running_.load()) {
    if (!ensureConnected()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      continue;
    }

    uint8_t frame[kFrameLen];
    if (!recvExact(frame, sizeof(frame))) {
      closeSocket();
      continue;
    }

    FastOdomPacket odom;
    if (!parseFrame(frame, odom)) {
      continue;
    }

    if (callback_) {
      callback_(odom);
    }
  }
}

bool FastOdomTcpReceiver::ensureConnected() {
  if (sock_fd_ >= 0) {
    return true;
  }

  sock_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (sock_fd_ < 0) {
    return false;
  }

  struct timeval tv;
  tv.tv_sec = 1;
  tv.tv_usec = 0;
  setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  struct sockaddr_in addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(server_port_);

  if (::inet_pton(AF_INET, server_ip_.c_str(), &addr.sin_addr) <= 0) {
    closeSocket();
    return false;
  }

  if (::connect(sock_fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
    closeSocket();
    return false;
  }

  return true;
}

bool FastOdomTcpReceiver::recvExact(uint8_t* buf, size_t len) {
  size_t recved = 0;
  while (running_.load() && recved < len) {
    const ssize_t n = ::recv(sock_fd_, reinterpret_cast<char*>(buf + recved), len - recved, 0);
    if (n > 0) {
      recved += static_cast<size_t>(n);
      continue;
    }
    if (n == 0) {
      return false;
    }
    if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
      continue;
    }
    return false;
  }
  return running_.load() && recved == len;
}

bool FastOdomTcpReceiver::parseFrame(const uint8_t* frame, FastOdomPacket& odom) {
  if (!frame) {
    return false;
  }

  if (frame[0] != 0x66 || frame[1] != 0x10 || frame[kFrameLen - 2] != 0x55 ||
      frame[kFrameLen - 1] != 0x99) {
    return false;
  }

  uint8_t checksum = 0;
  for (int i = 2; i < kFrameLen - 3; ++i) {
    checksum += frame[i];
  }
  if (checksum != frame[kFrameLen - 3]) {
    return false;
  }

  std::memcpy(&odom.px, frame + 2, sizeof(float));
  std::memcpy(&odom.py, frame + 6, sizeof(float));
  std::memcpy(&odom.pz, frame + 10, sizeof(float));
  std::memcpy(&odom.qx, frame + 14, sizeof(float));
  std::memcpy(&odom.qy, frame + 18, sizeof(float));
  std::memcpy(&odom.qz, frame + 22, sizeof(float));
  std::memcpy(&odom.qw, frame + 26, sizeof(float));

  std::memcpy(&odom.lx, frame + 30, sizeof(float));
  std::memcpy(&odom.ly, frame + 34, sizeof(float));
  std::memcpy(&odom.lz, frame + 38, sizeof(float));
  std::memcpy(&odom.ax, frame + 42, sizeof(float));
  std::memcpy(&odom.ay, frame + 46, sizeof(float));
  std::memcpy(&odom.az, frame + 50, sizeof(float));

  std::memcpy(&odom.t_s, frame + 54, sizeof(double));
  return true;
}

void FastOdomTcpReceiver::closeSocket() {
  if (sock_fd_ >= 0) {
    ::shutdown(sock_fd_, SHUT_RDWR);
    ::close(sock_fd_);
    sock_fd_ = -1;
  }
}

}  // namespace baton_mini_use_demo
