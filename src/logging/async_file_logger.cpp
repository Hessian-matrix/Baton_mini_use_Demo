#include "logging/async_file_logger.h"

#include <utility>

namespace baton_mini_use_demo {

AsyncFileLogger::AsyncFileLogger() : running_(false), stop_requested_(false) {}

AsyncFileLogger::~AsyncFileLogger() { stop(); }

bool AsyncFileLogger::open(Channel channel,
                           const std::string& path,
                           const std::string& header,
                           std::string& err_msg) {
  if (!channelValid(channel)) {
    err_msg = "invalid log channel";
    return false;
  }

  std::lock_guard<std::mutex> lock(files_mutex_);
  std::ofstream& file = files_[static_cast<size_t>(channel)];
  file.open(path.c_str(), std::ios::out | std::ios::trunc);
  if (!file.is_open()) {
    err_msg = "open failed: " + path;
    return false;
  }

  if (!header.empty()) {
    file << header;
    if (!header.empty() && header[header.size() - 1] != '\n') {
      file << '\n';
    }
  }
  if (!file.good()) {
    err_msg = "write header failed: " + path;
    file.close();
    return false;
  }

  err_msg.clear();
  return true;
}

void AsyncFileLogger::start() {
  if (running_.exchange(true)) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stop_requested_ = false;
  }
  worker_ = std::thread(&AsyncFileLogger::workerLoop, this);
}

void AsyncFileLogger::stop() {
  if (!running_.exchange(false)) {
    std::lock_guard<std::mutex> files_lock(files_mutex_);
    for (size_t i = 0; i < files_.size(); ++i) {
      if (files_[i].is_open()) {
        files_[i].close();
      }
    }
    return;
  }

  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stop_requested_ = true;
  }
  queue_cv_.notify_all();

  if (worker_.joinable()) {
    worker_.join();
  }

  std::lock_guard<std::mutex> files_lock(files_mutex_);
  for (size_t i = 0; i < files_.size(); ++i) {
    if (files_[i].is_open()) {
      files_[i].flush();
      files_[i].close();
    }
  }
}

bool AsyncFileLogger::isOpen(Channel channel) const {
  if (!channelValid(channel)) {
    return false;
  }

  std::lock_guard<std::mutex> lock(files_mutex_);
  return files_[static_cast<size_t>(channel)].is_open();
}

void AsyncFileLogger::enqueue(Channel channel, const std::string& line) {
  if (!running_.load() || !channelValid(channel) || line.empty()) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (stop_requested_) {
      return;
    }
    PendingLine pending;
    pending.channel = channel;
    pending.line = line;
    pending_lines_.push_back(std::move(pending));
  }
  queue_cv_.notify_one();
}

void AsyncFileLogger::workerLoop() {
  while (true) {
    PendingLine item;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_cv_.wait(lock, [this]() { return stop_requested_ || !pending_lines_.empty(); });
      if (pending_lines_.empty()) {
        if (stop_requested_) {
          break;
        }
        continue;
      }
      item = std::move(pending_lines_.front());
      pending_lines_.pop_front();
    }

    std::lock_guard<std::mutex> files_lock(files_mutex_);
    std::ofstream& file = files_[static_cast<size_t>(item.channel)];
    if (!file.is_open()) {
      continue;
    }
    file << item.line;
  }
}

bool AsyncFileLogger::channelValid(Channel channel) const {
  const int index = static_cast<int>(channel);
  return index >= 0 && index < kChannelCount;
}

}  // namespace baton_mini_use_demo
