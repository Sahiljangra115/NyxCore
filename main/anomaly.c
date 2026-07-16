#include "anomaly.h"
#include <math.h>

// Computes: sqrt( (x - mean)^T * inv_cov * (x - mean) )
float mahalanobis_distance(const mahalanobis_model_t *model, const float features[4])
{
    float diff[4];
    for (int i = 0; i < 4; i++) {
        diff[i] = features[i] - model->mean[i];
    }

    float result = 0.0f;
    for (int i = 0; i < 4; i++) {
        float row_sum = 0.0f;
        for (int j = 0; j < 4; j++) {
            row_sum += model->inv_cov[i][j] * diff[j];
        }
        result += diff[i] * row_sum;
    }

    // Guard against small negative results from float rounding.
    return sqrtf(result > 0.0f ? result : 0.0f);
}

// Maps distance to classification level: 0 = OK, 1 = WARN, 2 = ERROR
int anomaly_level(const mahalanobis_model_t *model, float distance)
{
    if (distance >= model->error_threshold) return 2;
    if (distance >= model->warn_threshold) return 1;
    return 0;
}
