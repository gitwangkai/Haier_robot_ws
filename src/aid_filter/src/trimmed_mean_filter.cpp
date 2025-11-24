#include "trimmed_mean_filter.h"
#include <numeric>
#include <vector>

namespace aidlux {

TrimmedMeanFilter::TrimmedMeanFilter(size_t window_size) : Filter(window_size) {}

void TrimmedMeanFilter::push(double value) {
  if (data_buf_.size() >= window_size_) {
    data_buf_.pop_front();
  }
  data_buf_.push_back(value);
}

double TrimmedMeanFilter::apply() const {
  std::deque<double> data_copy;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    data_copy = data_buf_;
  }

  if (data_copy.size() < 3) {
    return std::accumulate(data_copy.begin(), data_copy.end(), 0.0) /
        data_copy.size();
  }
  
  auto min_it = std::min_element(data_copy.begin(), data_copy.end());
  auto max_it = std::max_element(data_copy.begin(), data_copy.end());
  double sum = std::accumulate(data_copy.begin(), data_copy.end(), 0.0) -
      *min_it - *max_it;
  return sum / (data_copy.size() - 2);
}

} // namespace aidlux