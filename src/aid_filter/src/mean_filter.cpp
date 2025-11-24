#include "mean_filter.h"
#include <numeric>
#include <vector>

namespace aidlux {

MeanFilter::MeanFilter(size_t window_size) : Filter(window_size) {}

void MeanFilter::push(double value) {
  if (data_buf_.size() >= window_size_) {
    data_buf_.pop_front();
  }
  data_buf_.push_back(value);
}

double MeanFilter::apply() const {
  std::deque<double> data_copy;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    data_copy = data_buf_;
  }
  if (data_copy.empty()) {
    throw std::runtime_error("No data_buf_");
  }
  return std::accumulate(data_copy.begin(), data_copy.end(), 0.0) /
      data_copy.size();
}

} // namespace aidlux