#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <thread>

namespace baton_mini_use_demo {

struct FastOdomPacket {
  float px;
  float py;
  float pz;
  float qx;
  float qy;
  float qz;
  float qw;

  float lx;
  float ly;
  float lz;
  float ax;
  float ay;
  float az;

  double t_s;
};

class FastOdomTcpReceiver {
public:
  using Callback = std::function<void(const FastOdomPacket&)>;

  FastOdomTcpReceiver(const std::string& server_ip, int server_port, Callback cb);
  ~FastOdomTcpReceiver();

  void start();
  void stop();

private:
  void recvLoop();
  bool ensureConnected();
  bool recvExact(uint8_t* buf, size_t len);
  static bool parseFrame(const uint8_t* frame, FastOdomPacket& odom);
  void closeSocket();

private:
  static const int kFrameLen = 65;

  std::string server_ip_;
  int server_port_;
  Callback callback_;

  std::atomic<bool> running_;
  int sock_fd_;
  std::thread worker_;
};

}  // namespace baton_mini_use_demo

