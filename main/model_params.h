#ifndef MODEL_PARAMS_H
#define MODEL_PARAMS_H

#include "anomaly.h"
#include "autoencoder.h"

// Per-topic Mahalanobis models + autoencoder normalization bounds.
//
// GENERATED FILE -- do not hand-edit.
// Source of truth: scripts/model_params.json
// Regenerate with:  python3 scripts/compute_mahalanobis.py

static const mahalanobis_model_t cmd_vel_model = {
    .mean = {20.000000f, 1.500000f, 0.000000f, 0.000000f},
    .inv_cov = {
        {1.000000f, 0.000000f, 0.000000f, 0.000000f},
        {0.000000f, 0.250000f, 0.000000f, 0.000000f},
        {0.000000f, 0.000000f, 0.010000f, 0.000000f},
        {0.000000f, 0.000000f, 0.000000f, 100.000000f},
    },
    .warn_threshold = 3.0000f,
    .error_threshold = 5.0000f,
};

static const ae_norm_t cmd_vel_ae_norm = {
    .norm_min = {0.000000f, 0.000000f, 0.000000f, 0.000000f},
    .norm_range = {40.000000f, 20.000000f, 1000.000000f, 1.000000f},
};

static const mahalanobis_model_t scan_model = {
    .mean = {10.000000f, 2.000000f, 0.000000f, 0.000000f},
    .inv_cov = {
        {1.000000f, 0.000000f, 0.000000f, 0.000000f},
        {0.000000f, 0.250000f, 0.000000f, 0.000000f},
        {0.000000f, 0.000000f, 0.010000f, 0.000000f},
        {0.000000f, 0.000000f, 0.000000f, 100.000000f},
    },
    .warn_threshold = 3.0000f,
    .error_threshold = 5.0000f,
};

static const ae_norm_t scan_ae_norm = {
    .norm_min = {0.000000f, 0.000000f, 0.000000f, 0.000000f},
    .norm_range = {20.000000f, 20.000000f, 1000.000000f, 1.000000f},
};

static const mahalanobis_model_t odom_model = {
    .mean = {50.000000f, 0.500000f, 0.000000f, 0.000000f},
    .inv_cov = {
        {1.000000f, 0.000000f, 0.000000f, 0.000000f},
        {0.000000f, 0.250000f, 0.000000f, 0.000000f},
        {0.000000f, 0.000000f, 0.010000f, 0.000000f},
        {0.000000f, 0.000000f, 0.000000f, 100.000000f},
    },
    .warn_threshold = 3.0000f,
    .error_threshold = 5.0000f,
};

static const ae_norm_t odom_ae_norm = {
    .norm_min = {0.000000f, 0.000000f, 0.000000f, 0.000000f},
    .norm_range = {100.000000f, 20.000000f, 1000.000000f, 1.000000f},
};

#endif // MODEL_PARAMS_H
