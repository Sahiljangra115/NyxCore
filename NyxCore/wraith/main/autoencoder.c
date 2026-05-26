#include "autoencoder.h"
#include <math.h>

// ========== TRAINED MODEL CONSTANTS ==========
static const float norm_min[4] = {0.000000f, 0.000000f, 0.000000f, 0.000000f};
static const float norm_range[4] = {40.000000f, 20.000000f, 1000.000000f, 1.000000f};

static const float enc_weights[3][4] = {
    {-0.644980f, 0.237093f, 0.207535f, -0.266281f},
    {-0.175836f, -0.330293f, 0.183678f, 0.358405f},
    {0.267053f, 0.062360f, 0.312296f, 0.453631f},
};
static const float enc_bias[3] = {-0.525121f, -0.478903f, -0.023518f};

static const float dec_weights[4][3] = {
    {-0.680519f, -0.545555f, -0.148472f},
    {-0.159786f, 0.178561f, 0.016624f},
    {0.172769f, -0.201931f, 0.359315f},
    {-0.640382f, 0.367240f, -0.211682f},
};
static const float dec_bias[4] = {-0.235773f, 0.059210f, -0.030713f, -0.216515f};

static const float AE_WARN_THRESHOLD = 0.010000f;
static const float AE_ERROR_THRESHOLD = 0.030000f;
// =============================================

float autoencoder_score(const float features[4])
{
    float input[4];

    // TODO 1: Normalize incoming features to [0.0, 1.0] using norm_min and norm_range
    // Format: input[i] = (features[i] - norm_min[i]) / norm_range[i]
    // Ensure you clamp values to [0.0, 1.0] to guard against out-of-bounds metrics.
    for (int i = 0; i < 4; i++) {
        float val = (features[i] - norm_min[i]) / norm_range[i];
        if (val < 0.0f) {
            val = 0.0f;
        }
        if (val > 1.0f) {
            val = 1.0f;
        }
        input[i] = val;
    }

    // TODO 2: Encoder pass — compute 3 hidden bottleneck neurons
    // Formula: hidden[i] = tanhf( (W_enc[i] * input) + bias_enc[i] )
    float hidden[3];
    for (int i = 0; i < 3; i++) {
        float sum = enc_bias[i];
        for (int j = 0; j < 4; j++) {
            sum += enc_weights[i][j] * input[j];
        }
        hidden[i] = tanhf(sum);
    }

    // TODO 3: Decoder pass — compute 4 reconstructed outputs
    // Formula: output[i] = (W_dec[i] * hidden) + bias_dec[i]
    float output[4];
    for (int i = 0; i < 4; i++) {
        float sum = dec_bias[i];
        for (int j = 0; j < 3; j++) {
            sum += dec_weights[i][j] * hidden[j];
        }
        output[i] = sum;
    }

    // TODO 4: Compute Reconstruction Error
    // Sum of squared differences between normalized input and reconstructed output:
    // Error = Sum( (input[i] - output[i])^2 )
    float error = 0.0f;
    for (int i = 0; i < 4; i++) {
        float diff = input[i] - output[i];
        error += diff * diff;
    }

    return error;
}

int autoencoder_level(float score)
{
    // TODO 5: Classify reconstruction error score using thresholds:
    // - If score >= AE_ERROR_THRESHOLD, return 2 (ERROR)
    // - If score >= AE_WARN_THRESHOLD, return 1 (WARN)
    // - Otherwise, return 0 (OK)
    if (score >= AE_ERROR_THRESHOLD) {
        return 2;
    }
    if (score >= AE_WARN_THRESHOLD) {
        return 1;
    }
    return 0;
}
