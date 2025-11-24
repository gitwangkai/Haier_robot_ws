#ifndef COMMON_aidlux_FILTER_INCLUDE_FILTER_FACTORY_H
#define COMMON_aidlux_FILTER_INCLUDE_FILTER_FACTORY_H

#include "mean_filter.h"
#include "median_filter.h"
#include "trimmed_mean_filter.h"
#include <memory>

namespace aidlux {

enum class FilterStrategy {
  // 均值滤波
  MEAN,
  // 中值滤波
  MEDIAN,
  // 去极值平均
  TRIMMED_MEAN
};

// 工厂函数封装对象创建
std::unique_ptr<Filter> createFilter(
    const FilterStrategy type, const int window_size);

} // namespace aidlux

#endif