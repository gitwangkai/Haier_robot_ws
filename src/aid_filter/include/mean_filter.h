#ifndef COMMON_aidlux_FILTER_INCLUDE_MEAN_FILTER_H
#define COMMON_aidlux_FILTER_INCLUDE_MEAN_FILTER_H

#include "filter.h"

namespace aidlux {

// 均值滤波子类
class MeanFilter : public Filter {
public:
    MeanFilter(std::size_t window_size);
    void push(double value) override;
    double apply() const override;
};

} // namespace aidlux

#endif