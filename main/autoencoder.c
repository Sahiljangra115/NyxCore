// Stage B: tiny autoencoder (4 -> 3 -> 4, tanh bottleneck), hand-written
// float32 forward pass, no inference framework. Weights are shared across
// topics; normalization is per-topic (see ae_norm_t in autoencoder.h).

#include "autoencoder.h"
#include "ae_params.h"
#include <math.h>

float autoencoder_score(const float features[4], const ae_norm_t *norm)
{
    // Normalize incoming features to [0, 1] with per-topic bounds.
    float input[4];
    for (int i = 0; i < 4; i++) {
        // NaN slips through both clamp comparisons and would propagate a NaN
        // score; return NaN explicitly so autoencoder_level() can escalate.
        if (isnan(features[i])) return NAN;
        float val = (features[i] - norm->norm_min[i]) / norm->norm_range[i];
        if (val < 0.0f) val = 0.0f;
        if (val > 1.0f) val = 1.0f;
        input[i] = val;
    }

    // Encoder: hidden = tanh(W_enc * input + b_enc)
    float hidden[3];
    for (int i = 0; i < 3; i++) {
        float sum = enc_bias[i];
        for (int j = 0; j < 4; j++) {
            sum += enc_weights[i][j] * input[j];
        }
        hidden[i] = tanhf(sum);
    }

    // Decoder: output = W_dec * hidden + b_dec (linear)
    float output[4];
    for (int i = 0; i < 4; i++) {
        float sum = dec_bias[i];
        for (int j = 0; j < 3; j++) {
            sum += dec_weights[i][j] * hidden[j];
        }
        output[i] = sum;
    }

    // Anomaly score = sum of squared reconstruction errors.
    float error = 0.0f;
    for (int i = 0; i < 4; i++) {
        float diff = input[i] - output[i];
        error += diff * diff;
    }
    return error;
}

// Maps reconstruction error to classification level: 0 = OK, 1 = WARN, 2 = ERROR
int autoencoder_level(float score)
{
    // NaN fails every >= comparison; without this it would fall through to 0.
    if (isnan(score)) return 2;
    if (score >= AE_ERROR_THRESHOLD) return 2;
    if (score >= AE_WARN_THRESHOLD) return 1;
    return 0;
}
