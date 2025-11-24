#ifndef COMMON_aidlux_FILTER_INCLUDE_MEDIAN_FILTER_H
#define COMMON_aidlux_FILTER_INCLUDE_MEDIAN_FILTER_H

#include "filter.h"

namespace aidlux {

// 中值滤波子类（优化部分排序）
class MedianFilter : public Filter {
public:
    MedianFilter(std::size_t window_size);
    void push(double value) override;
    double apply() const override;
};

} // namespace aidlux

#endif