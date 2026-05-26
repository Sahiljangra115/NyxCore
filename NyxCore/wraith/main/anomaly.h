#ifndef ANOMALY_H
#define ANOMALY_H

// Struct representing the precomputed Mahalanobis model constants
typedef struct {
    float mean[4];             // Mean vector of the 4 features
    float inv_cov[4][4];       // 4x4 Inverse Covariance Matrix
    float warn_threshold;      // 3-sigma distance threshold
    float error_threshold;     // 5-sigma distance threshold
} mahalanobis_model_t;

// Computes the Mahalanobis distance of a 4-feature sample vector
float mahalanobis_distance(const mahalanobis_model_t *model, const float features[4]);

// Maps distance to classification level: 0 = OK, 1 = WARN, 2 = ERROR
int anomaly_level(const mahalanobis_model_t *model, float distance);

#endif // ANOMALY_H
