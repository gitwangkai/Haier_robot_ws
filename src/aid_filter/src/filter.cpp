#include "filter.h"
#include <numeric>
#include <vector>

namespace aidlux {

Filter::Filter(size_t window_size) : window_size_(window_size) {
  if (window_size == 0) {
    throw std::invalid_argument("Window size must be > 0");
  }
}

size_t Filter::size() const noexcept {
  return data_buf_.size();
}

} // namespace aidlux