#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>

namespace baton_mini_use_demo {

class AsyncFileLogger {
public:
  enum Channel {
    kChannelBatonPose = 0,
    kChannelWheelOdom = 1,
    kChannelControlTrace = 2,
    kChannelCmdVel = 3,
    kChannelCalibrationTrace = 4,
    kChannelCount = 5,
  };

  AsyncFileLogger();
  ~AsyncFileLogger();

  bool open(Channel channel,
            const std::string& path,
            const std::string& header,
            std::string& err_msg);
  void start();
  void stop();
  bool isOpen(Channel channel) const;
  void enqueue(Channel channel, const std::string& line);

private:
  struct PendingLine {
    Channel channel;
    std::string line;
  };

  void workerLoop();
  bool channelValid(Channel channel) const;

private:
  std::array<std::ofstream, kChannelCount> files_;
  mutable std::mutex files_mutex_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<PendingLine> pending_lines_;
  std::thread worker_;
  std::atomic<bool> running_;
  bool stop_requested_;
};

}  // namespace baton_mini_use_demo
