#include "anomaly.h"
#include <math.h>

// Computes: sqrt( (x - mean)^T * inv_cov * (x - mean) )
float mahalanobis_distance(const mahalanobis_model_t *model, const float features[4])
{
    float diff[4];

    // TODO 1: Compute the difference vector (diff = features - mean)
    // For each index i from 0 to 3:
    //     diff[i] = features[i] - model->mean[i]
    for (int i = 0; i < 4; i++) {
        diff[i] = features[i] - model->mean[i];
    }

    float result = 0.0f;

    // TODO 2: Perform the matrix multiplication (diff^T * inv_cov * diff)
    // To do this in C without allocating extra arrays:
    // 1. Loop i from 0 to 3:
    //        Create a temporary float (e.g. row_sum = 0.0f)
    //        2. Loop j from 0 to 3:
    //               Add (model->inv_cov[i][j] * diff[j]) to row_sum
    //        3. Add (diff[i] * row_sum) to result
    for (int i = 0; i < 4; i++) {
        float row_sum = 0.0f;
        for (int j = 0; j < 4; j++) {
            row_sum += model->inv_cov[i][j] * diff[j];
        }
        result += diff[i] * row_sum;
    }

    // TODO 3: Return the square root of the result.
    // (Hint: Use sqrtf(). Guard against negative floating-point results by returning 
    //  sqrtf(result > 0.0f ? result : 0.0f);)
    return sqrtf(result > 0.0f ? result : 0.0f);
}

// Maps distance to classification level
int anomaly_level(const mahalanobis_model_t *model, float distance)
{
    // TODO 4: Compare distance to the thresholds:
    //   - If distance >= model->error_threshold, return 2 (ERROR)
    //   - If distance >= model->warn_threshold, return 1 (WARN)
    //   - Otherwise, return 0 (OK)
    if (distance >= model->error_threshold) return 2;
    if (distance >= model->warn_threshold) return 1;
    return 0;
}
