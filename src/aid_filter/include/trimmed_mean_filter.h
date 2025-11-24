#ifndef COMMON_aidlux_FILTER_INCLUDE_TRIMMED_MEAN_FILTER_H
#define COMMON_aidlux_FILTER_INCLUDE_TRIMMED_MEAN_FILTER_H

#include "filter.h"

namespace aidlux {

// 去极值平均滤波子类
class TrimmedMeanFilter : public Filter {
public:
    TrimmedMeanFilter(std::size_t window_size);
    void push(double value) override;
    double apply() const override;
};

} // namespace aidlux

#endif