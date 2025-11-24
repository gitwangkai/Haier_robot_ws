#include "filter_factory.h"

namespace aidlux {

// 工厂函数封装对象创建
std::unique_ptr<Filter> createFilter(
    const FilterStrategy type, const int window_size) {
  switch ((int)type)
  {
   case (int)FilterStrategy::MEAN:
    return std::make_unique<MeanFilter>(window_size);
    break;
   case (int)FilterStrategy::MEDIAN:
    return std::make_unique<MedianFilter>(window_size);
    break;
   case (int)FilterStrategy::TRIMMED_MEAN:
    return std::make_unique<TrimmedMeanFilter>(window_size);
    break;
  
   default:
    throw std::invalid_argument("Unknown filter type");
    break;
  }
}

} // namespace aidlux