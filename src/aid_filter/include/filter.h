#ifndef COMMON_aidlux_FILTER_INCLUDE_FILTER_H
#define COMMON_aidlux_FILTER_INCLUDE_FILTER_H

#include <deque>
#include <algorithm>
#include <stdexcept>
#include <mutex>

namespace aidlux {

// 抽象滤波基类
class Filter {
 public:
  Filter(size_t window_size);
  virtual ~Filter() = default;
  // 添加新数据
  virtual void push(double value) = 0;
  // 计算滤波结果
  virtual double apply() const = 0;
  // 获取当前数据量
  size_t size() const noexcept;

 protected:
  // 数据队列（双端队列）
  std::deque<double> data_buf_;
  // 窗口最大长度
  const size_t window_size_;
  mutable std::mutex data_mutex_;
};

} // namespace aidlux

#endif