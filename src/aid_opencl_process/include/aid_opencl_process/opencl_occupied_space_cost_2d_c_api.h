#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct AidOpenClOccupiedSpaceCost2DHandle
    AidOpenClOccupiedSpaceCost2DHandle;

AidOpenClOccupiedSpaceCost2DHandle* aid_opencl_create_occupied_space_cost_2d(
    const float* points_xy,
    size_t point_count,
    const float* grid_values,
    int num_x_cells,
    int num_y_cells,
    double resolution,
    double max_x,
    double max_y,
    float max_correspondence_cost,
    double scaling_factor);

int aid_opencl_evaluate_occupied_space_cost_2d(
    AidOpenClOccupiedSpaceCost2DHandle* handle,
    double translation_x,
    double translation_y,
    double rotation,
    double* residuals,
    double* dresidual_dworld_x,
    double* dresidual_dworld_y);

void aid_opencl_destroy_occupied_space_cost_2d(
    AidOpenClOccupiedSpaceCost2DHandle* handle);

#ifdef __cplusplus
}
#endif