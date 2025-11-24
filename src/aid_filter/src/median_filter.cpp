#include "median_filter.h"
#include <numeric>
#include <vector>

namespace aidlux {

MedianFilter::MedianFilter(size_t window_size) : Filter(window_size) {}

void MedianFilter::push(double value) {
  if (data_buf_.size() >= window_size_) {
    data_buf_.pop_front();
  }
  data_buf_.push_back(value);
}

double MedianFilter::apply() const {
  std::deque<double> data_copy;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    data_copy = data_buf_;
  }

  if (data_copy.empty()) {
    throw std::runtime_error("No data");
  }
  
  auto mid = data_copy.begin() + data_copy.size() / 2;
  // O(n)部分排序
  std::nth_element(data_copy.begin(), mid, data_copy.end());
  
  if (data_copy.size() % 2 == 1) {
    return *mid;
  } else {
    return (*mid + *std::min_element(mid + 1, data_copy.end())) / 2.0;
  }
}

} // namespace aidlux