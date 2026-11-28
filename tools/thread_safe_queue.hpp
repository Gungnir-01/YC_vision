// tools/thread_safe_queue.hpp — 线程安全队列
//
// PopWhenFull = true 时，队列满则丢弃最旧数据（相机“丢旧留新”）。
#ifndef TOOLS__THREAD_SAFE_QUEUE_HPP
#define TOOLS__THREAD_SAFE_QUEUE_HPP

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <queue>
#include <utility>

namespace tools
{
template <typename T, bool PopWhenFull = false>
class ThreadSafeQueue
{
public:
  explicit ThreadSafeQueue(
    std::size_t max_size = 1, std::function<void()> full_handler = [] {})
  : max_size_(max_size), full_handler_(std::move(full_handler))
  {
  }

  void push(const T & value)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (queue_.size() >= max_size_) {
      if constexpr (PopWhenFull) {
        queue_.pop();
      } else {
        full_handler_();
        return;
      }
    }
    queue_.push(value);
    not_empty_.notify_one();
  }

  void push(T && value)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (queue_.size() >= max_size_) {
      if constexpr (PopWhenFull) {
        queue_.pop();
      } else {
        full_handler_();
        return;
      }
    }
    queue_.push(std::move(value));
    not_empty_.notify_one();
  }

  void pop(T & value)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    not_empty_.wait(lock, [this] { return !queue_.empty(); });
    value = std::move(queue_.front());
    queue_.pop();
  }

  T pop()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    not_empty_.wait(lock, [this] { return !queue_.empty(); });
    T value = std::move(queue_.front());
    queue_.pop();
    return value;
  }

  bool try_pop(T & value, std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!not_empty_.wait_for(lock, timeout, [this] { return !queue_.empty(); })) {
      return false;
    }
    value = std::move(queue_.front());
    queue_.pop();
    return true;
  }

  T front()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    not_empty_.wait(lock, [this] { return !queue_.empty(); });
    return queue_.front();
  }

  bool empty() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.empty();
  }

  std::size_t size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    while (!queue_.empty()) queue_.pop();
  }

private:
  std::queue<T> queue_;
  std::size_t max_size_;
  mutable std::mutex mutex_;
  std::condition_variable not_empty_;
  std::function<void()> full_handler_;
};
}  // namespace tools

#endif  // TOOLS__THREAD_SAFE_QUEUE_HPP
